/*
 * fw_harness.c — host-side reference for the web app tests.
 *
 * Built twice by run-tests.js with the firmware's own headers:
 *   -I releases/119_MLRws_Mono   (1.3.x: mlr.h + adpcm.h, 6-bit ADPCM 'MLR6')
 *   -I releases/117_MLRws_Stereo  -DMLR_V2  (2.0: mlr.h + pcm12.h, 'MLRP'),
 *        once per card size (-DMLR_FLASH_BYTES: 2 MB default, 16 MB)
 *
 * Commands:
 *   layout                       print struct offsets/sizes and limits (key=value)
 *   encode <in.s16> <out> [ch]   build a track blob the way the firmware records
 *                                one: header sector (0xFF + mlr_track_header_t)
 *                                + packed audio. in.s16 = raw int16 LE samples
 *                                (interleaved frames for ch = 2, V2 only).
 *   decode <blob> <out.s16>      decode a track blob with the firmware decoder
 *                                (adpcm_decode / pcm12_at) to raw int16 LE.
 *
 * The packing loop mirrors rec_push16 / rec_flush_partial in mlr.c (which
 * can't be built on a host); the codec math comes from the real headers.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>

#include "mlr.h"

static uint8_t *read_file(const char *path, size_t *len)
{
	FILE *f = fopen(path, "rb");
	if (!f) { perror(path); exit(2); }
	fseek(f, 0, SEEK_END);
	long n = ftell(f);
	fseek(f, 0, SEEK_SET);
	uint8_t *buf = malloc(n > 0 ? (size_t)n : 1u);
	if (n > 0 && fread(buf, 1, (size_t)n, f) != (size_t)n) { perror(path); exit(2); }
	fclose(f);
	*len = (size_t)n;
	return buf;
}

static void write_file(const char *path, const void *data, size_t len)
{
	FILE *f = fopen(path, "wb");
	if (!f || fwrite(data, 1, len, f) != len) { perror(path); exit(2); }
	fclose(f);
}

#define P(name, val) printf("%s=%lu\n", name, (unsigned long)(val))

static void layout(void)
{
	P("MLR_MAGIC", MLR_MAGIC);
	P("MLR_HEADER_SIZE", MLR_HEADER_SIZE);
	P("MLR_TRACK_FLASH_SIZE", MLR_TRACK_FLASH_SIZE);
	P("MLR_AUDIO_SIZE", MLR_AUDIO_SIZE);
	P("MLR_MAX_SAMPLES", MLR_MAX_SAMPLES);
	P("MLR_SAMPLE_RATE_HZ", MLR_SAMPLE_RATE_HZ);
#ifdef MLR_V2
	P("MLR_MAX_CHANNELS", MLR_MAX_CHANNELS);
#else
	P("MLR_NUM_CHANNELS", MLR_NUM_CHANNELS);
#endif
	P("MLR_RATE_MARK_24K", MLR_RATE_MARK_24K);
	P("MLR_CV1_PITCH_DISABLED_MODE", MLR_CV1_PITCH_DISABLED_MODE);
	P("sizeof", sizeof(mlr_track_header_t));
	P("off_magic", offsetof(mlr_track_header_t, magic));
	P("off_sample_count", offsetof(mlr_track_header_t, sample_count));
	P("off_record_speed_shift", offsetof(mlr_track_header_t, record_speed_shift));
	P("off_recorded_channel", offsetof(mlr_track_header_t, recorded_channel));
	P("off_rate_mark", offsetof(mlr_track_header_t, rate_mark));
	P("off_cv1_pitch_mode", offsetof(mlr_track_header_t, cv1_pitch_mode));
#ifdef MLR_V2
	P("off_audio_bytes", offsetof(mlr_track_header_t, audio_bytes));
	P("off_channels", offsetof(mlr_track_header_t, channels));
	P("size_channels", sizeof(((mlr_track_header_t *)0)->channels));
	P("off_slot_track", offsetof(mlr_track_header_t, slot_track));
	P("off_seq", offsetof(mlr_track_header_t, seq));
	P("off_check", offsetof(mlr_track_header_t, check));
	P("MLR_FLASH_BYTES", MLR_FLASH_BYTES);
	P("MLR_NUM_SLOTS", MLR_NUM_SLOTS);
#else
	P("off_adpcm_bytes", offsetof(mlr_track_header_t, adpcm_bytes));
	P("off_num_keyframes", offsetof(mlr_track_header_t, num_keyframes));
	P("off_keyframes", offsetof(mlr_track_header_t, keyframes));
	P("sizeof_keyframe", sizeof(mlr_keyframe_channels_t));
	P("off_kf_predictor", offsetof(mlr_keyframe_t, predictor));
	P("off_kf_step_index", offsetof(mlr_keyframe_t, step_index));
	P("MLR_KEYFRAME_INTERVAL", MLR_KEYFRAME_INTERVAL);
	P("MLR_MAX_KEYFRAMES", MLR_MAX_KEYFRAMES);
#endif
}

/* rec_push16's byte packer: codes go into an accumulator LSB first. */
typedef struct { uint8_t *out; uint32_t n; uint32_t acc; uint32_t nb; } packer_t;

static void pack(packer_t *p, uint32_t code, uint32_t bits)
{
	p->acc |= code << p->nb;
	p->nb += bits;
	while (p->nb >= 8) {
		p->out[p->n++] = (uint8_t)p->acc;
		p->acc >>= 8;
		p->nb -= 8;
	}
}

static void pack_flush(packer_t *p)
{
	if (p->nb) p->out[p->n++] = (uint8_t)p->acc;
	p->acc = 0;
	p->nb = 0;
}

static void encode(const char *in, const char *outp, uint32_t channels)
{
	size_t len;
	uint8_t *raw = read_file(in, &len);
	uint32_t total = (uint32_t)(len / 2);
	int16_t *s = malloc((total ? total : 1) * sizeof(int16_t));
	for (uint32_t i = 0; i < total; i++)
		s[i] = (int16_t)(raw[2 * i] | (raw[2 * i + 1] << 8));

	static uint8_t blob[MLR_TRACK_FLASH_SIZE];
	memset(blob, 0xFF, MLR_HEADER_SIZE);
	memset(blob + MLR_HEADER_SIZE, 0, sizeof(blob) - MLR_HEADER_SIZE);
	mlr_track_header_t *hdr = (mlr_track_header_t *)blob;
	packer_t p = { blob + MLR_HEADER_SIZE, 0, 0, 0 };

#ifdef MLR_V2
	uint32_t frames = total / channels;
	if (frames > MLR_MAX_SAMPLES / channels) { fprintf(stderr, "too long\n"); exit(2); }
	for (uint32_t i = 0; i < frames * channels; i++)
		pack(&p, pcm12_from16(s[i]), PCM12_BITS);
	pack_flush(&p);
	hdr->magic = MLR_MAGIC;
	hdr->sample_count = frames;
	hdr->audio_bytes = mlr_audio_bytes(frames, channels);
	hdr->channels = channels;
	if (p.n != hdr->audio_bytes) { fprintf(stderr, "byte count mismatch\n"); exit(2); }
#else
	(void)channels;
	if (total > MLR_MAX_SAMPLES) { fprintf(stderr, "too long\n"); exit(2); }
	/* rec_keyframes is static (zeroed), so the pad byte is 0 */
	static mlr_keyframe_channels_t kf[MLR_MAX_KEYFRAMES];
	uint32_t nkf = 1;
	adpcm_state_t st = { 0, 0 };
	for (uint32_t i = 0; i < total; i++) {
		pack(&p, adpcm_encode(s[i], &st), ADPCM_CODE_BITS);
		if (((i + 1) % MLR_KEYFRAME_INTERVAL) == 0 && nkf < MLR_MAX_KEYFRAMES) {
			kf[nkf].ch[0].predictor = st.predictor;
			kf[nkf].ch[0].step_index = st.step_index;
			nkf++;
		}
	}
	pack_flush(&p);
	memcpy(hdr->keyframes, kf, nkf * sizeof(mlr_keyframe_channels_t));
	hdr->magic = MLR_MAGIC;
	hdr->sample_count = total;
	hdr->adpcm_bytes = adpcm_bytes_for(total);
	hdr->num_keyframes = nkf;
	if (p.n != hdr->adpcm_bytes) { fprintf(stderr, "byte count mismatch\n"); exit(2); }
#endif
	/* the metadata the tests ask the app for */
	hdr->record_speed_shift = -2;
	hdr->recorded_channel = 1;
	hdr->rate_mark = MLR_RATE_MARK_24K;
	hdr->cv1_pitch_mode = MLR_CV1_PITCH_DISABLED_MODE;

	write_file(outp, blob, MLR_HEADER_SIZE + p.n);
	free(raw);
	free(s);
}

static void decode(const char *in, const char *outp)
{
	size_t len;
	uint8_t *blob = read_file(in, &len);
	/* firmware reads from flash, where the bytes past the track are 0xFF */
	uint8_t *buf = malloc(len + 4);
	memcpy(buf, blob, len);
	memset(buf + len, 0xFF, 4);
	const mlr_track_header_t *hdr = (const mlr_track_header_t *)buf;
	if (hdr->magic != MLR_MAGIC) { fprintf(stderr, "bad magic\n"); exit(2); }
	const uint8_t *audio = buf + MLR_HEADER_SIZE;
#ifdef MLR_V2
	uint32_t n = hdr->sample_count * hdr->channels;
	int16_t *out = malloc((n ? n : 1) * sizeof(int16_t));
	for (uint32_t i = 0; i < n; i++) out[i] = pcm12_at(audio, i);
#else
	uint32_t n = hdr->sample_count;
	int16_t *out = malloc((n ? n : 1) * sizeof(int16_t));
	adpcm_state_t st = { hdr->keyframes[0].ch[0].predictor, hdr->keyframes[0].ch[0].step_index };
	for (uint32_t i = 0; i < n; i++) out[i] = adpcm_decode(adpcm_code_at(audio, i), &st);
#endif
	write_file(outp, out, n * sizeof(int16_t));
	free(blob);
	free(buf);
	free(out);
}

int main(int argc, char **argv)
{
	if (argc >= 2 && !strcmp(argv[1], "layout")) { layout(); return 0; }
	if (argc >= 4 && !strcmp(argv[1], "encode")) {
		encode(argv[2], argv[3], argc >= 5 ? (uint32_t)atoi(argv[4]) : 1u);
		return 0;
	}
	if (argc >= 4 && !strcmp(argv[1], "decode")) { decode(argv[2], argv[3]); return 0; }
	fprintf(stderr, "usage: %s layout | encode <in.s16> <out> [channels] | decode <blob> <out.s16>\n", argv[0]);
	return 1;
}
