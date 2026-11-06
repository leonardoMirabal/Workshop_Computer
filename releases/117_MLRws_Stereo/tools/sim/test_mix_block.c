/*
 * Host test for the block mixer kernel (mix_block.c): compares it, bit for
 * bit, with a per-sample scalar reference written the way mlr.c does it
 * (mlr_play_mix_dual_sum's accumulator path, the volume glide and
 * mix_track_route), extended to stereo by running the ladder per channel
 * with one shared cutoff glide and balance.
 *
 *   make -f mix_block.mk test     (or: test_mix_block [cases] [seed])
 *
 * Each case plays a random track (mono or stereo, filter slot or glide,
 * speed 0.25x..4x, the playhead forward or backward (the ring is always
 * read forward: mlr.c's core 1 fills it in play order), loop wraps with a
 * fade the caller applies, short rings that underrun, volume and balance
 * glides) in blocks of 1, 16 or 32 frames the way the mixer would: the
 * fast mb_render() when the block is steady, otherwise mb_read(), the fade
 * on the read frames, then mb_route().
 *
 * The rings are raw 12-bit PCM bytes as pcm12.h stores them (sizes 2..1024
 * frames, powers of two or not, any byte alignment); the reference reads
 * the same ring unpacked to int16 (pcm12_at). A second test drives
 * mb_read() alone, call by call (wraps anywhere in the ring, underruns, 1x
 * and fractional speeds, volume glides), against a scalar read of the
 * unpacked ring, and wants the same frames, info and track state.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mix_block.h"
#include "pcm12.h"

#define RATE 32000
#define FADE_SAMPLES (RATE / 400)
#define LPF_GLIDE_SAMPLES (RATE / 2)
#define PAN_GLIDE_SAMPLES (RATE / 10)
#define PAN_STEPS 6
#define RING_FRAMES 1024u

static uint32_t rng_state;
static uint32_t rnd(void)
{
	rng_state ^= rng_state << 13; rng_state ^= rng_state >> 17; rng_state ^= rng_state << 5;
	return rng_state;
}
static uint32_t rnd_n(uint32_t n) { return rnd() % n; }

/* ------------------------------------------------------------------ */
/* Reference: mlr.c's per-sample engine, copied as written             */
/* ------------------------------------------------------------------ */

static const uint16_t lpf_coef[5] = { 1864, 4316, 9750, 16571, 32768 };
static const int16_t lpf_tanh[129] = {
	0, 512, 1024, 1535, 2045, 2555, 3063, 3570, 4075, 4578, 5079, 5577,
	6073, 6566, 7056, 7542, 8025, 8505, 8980, 9452, 9919, 10382, 10840, 11294,
	11742, 12186, 12625, 13058, 13486, 13908, 14325, 14737, 15142, 15542, 15936, 16324,
	16706, 17081, 17451, 17815, 18173, 18524, 18869, 19208, 19541, 19868, 20189, 20503,
	20812, 21114, 21411, 21701, 21986, 22264, 22537, 22804, 23065, 23320, 23570, 23815,
	24053, 24287, 24515, 24738, 24955, 25168, 25375, 25578, 25775, 25968, 26156, 26339,
	26518, 26693, 26863, 27029, 27190, 27348, 27501, 27650, 27796, 27937, 28075, 28210,
	28340, 28468, 28592, 28712, 28829, 28943, 29054, 29162, 29267, 29369, 29469, 29565,
	29659, 29750, 29839, 29925, 30009, 30090, 30169, 30246, 30321, 30393, 30464, 30532,
	30599, 30663, 30726, 30787, 30846, 30903, 30959, 31013, 31066, 31117, 31166, 31215,
	31261, 31306, 31350, 31393, 31435, 31475, 31514, 31552, 31588
};
static const uint16_t pan_gain_out1[2 * PAN_STEPS + 1] = {
	32768, 32488, 31651, 30274, 28378, 25997, 23170, 19948, 16384, 12540, 8481, 4277, 0,
};

typedef struct {
	const int16_t *buf; uint32_t size, r; int dir; int stereo;  /* dir: playhead */
	uint16_t speed_frac, speed_accum;
	int16_t last_pcm[2];
	uint16_t volume_frac, volume_target;
	uint16_t lpf_g, lpf_g4, lpf_r, lpf_g4r, lpf_c[4];
	uint32_t lpf_pos, lpf_target, lpf_step;
	int32_t lpf_s[2][4];
	uint16_t pan_gl, pan_gr, pan_gl_cur, pan_gr_cur;
	int32_t pan_pos, pan_target, pan_cv_q8;
	/* loop and caller state */
	uint32_t playhead, wrap_start, wrap_end, avail;
	int fade_out_count;
} ref_t;

static inline int16_t clamp16_interp(int32_t v)
{
	if (v > 32767) return 32767;
	if (v < -32768) return -32768;
	return (int16_t)v;
}

static inline int16_t linear_interp_q8(int16_t x0, int16_t x1, uint8_t frac)
{
	if (frac == 0) return x0;
	int32_t y = (int32_t)x0 + ((((int32_t)x1 - (int32_t)x0) * (int32_t)frac + 128) >> 8);
	return clamp16_interp(y);
}

static inline int32_t lpf_mul(int32_t d, int32_t g)
{
	return (((d >> 8) * g) >> 7) + (((d & 255) * g) >> 15);
}

/* mlr.c's ladder overflow guard */
#define LPF_S_SMALL  (1 << 20)
#define LPF_S_MAX    ((1 << 23) - 1)
static int lpf_states_small(const int32_t *st)
{
	for (int k = 0; k < 4; k++)
		if ((uint32_t)(st[k] + LPF_S_SMALL) >= 2u * LPF_S_SMALL) return 0;
	return 1;
}
static inline int32_t lpf_mulq(int32_t q, int32_t c)
{
	int32_t p = (q >> 8) * c;
	return (p >> 7) + ((((p & 127) << 8) + (q & 255) * c) >> 15);
}
static inline int32_t lpf_pan_mul(int32_t s, int32_t g)
{
	return (uint32_t)(s + 65536) < 131072u ? (s * g) >> 15 : lpf_mulq(s, g);
}

static void lpf_set_coef(ref_t *tr, uint16_t g)
{
	uint32_t g2 = ((uint32_t)g * g) >> 15;
	uint32_t g3 = (g2 * g) >> 15;
	uint32_t g4 = (g2 * g2) >> 15;
	tr->lpf_g = g;
	tr->lpf_g4 = (uint16_t)(g4 > 32768u ? 32768u : g4);
	tr->lpf_r = (uint16_t)((1u << 30) / (32768u + tr->lpf_g4));
	uint32_t omg = 32768u - g, r = tr->lpf_r;
	tr->lpf_g4r = (uint16_t)(((uint32_t)tr->lpf_g4 * r) >> 15);
	tr->lpf_c[3] = (uint16_t)((omg * r) >> 15);
	tr->lpf_c[2] = (uint16_t)((((omg * g) >> 15) * r) >> 15);
	tr->lpf_c[1] = (uint16_t)((((omg * g2) >> 15) * r) >> 15);
	tr->lpf_c[0] = (uint16_t)((((omg * g3) >> 15) * r) >> 15);
}

static inline uint16_t lpf_coef_at(uint32_t pos)
{
	uint32_t i = pos >> 20;
	if (i >= 4) return lpf_coef[4];
	uint32_t f = (pos >> 12) & 255u;
	int32_t a = lpf_coef[i], b = lpf_coef[i + 1];
	return (uint16_t)(a + (((b - a) * (int32_t)f) >> 8));
}

static inline uint16_t pan_gain_interp(int x)
{
	if (x <= 0) return pan_gain_out1[0];
	if (x >= 2 * PAN_STEPS * 256) return pan_gain_out1[2 * PAN_STEPS];
	int i = x >> 8, f = x & 255;
	int a = pan_gain_out1[i], b = pan_gain_out1[i + 1];
	return (uint16_t)(a + (((b - a) * f) >> 8));
}

/* mlr.c's pan_update_gains for a panned track (pan_effective_q8 inlined);
 * shared with the kernel through its hook, ctx = &pan_cv_q8. */
static void pan_gains(void *ctx, int32_t pan_pos, uint16_t *gl, uint16_t *gr)
{
	int e = (int)(pan_pos >> 12) + *(int32_t *)ctx;
	if (e < -PAN_STEPS * 256) e = -PAN_STEPS * 256;
	if (e >  PAN_STEPS * 256) e =  PAN_STEPS * 256;
	*gl = pan_gain_interp(e + PAN_STEPS * 256);
	*gr = pan_gain_interp(PAN_STEPS * 256 - e);
}

static inline uint16_t pan_slew(uint16_t cur, uint16_t target)
{
	if (cur < target) return (uint16_t)((uint32_t)(target - cur) > 64u ? cur + 64u : target);
	return (uint16_t)((uint32_t)(cur - target) > 64u ? cur - 64u : target);
}

/* mix_track_route's ladder for one channel's states, as written */
static int32_t ref_ladder(ref_t *tr, int32_t *lpf_s, int32_t s)
{
	uint16_t G = tr->lpf_g;
	if (G >= 32768u) {
		int32_t q = s * 16;
		lpf_s[0] = lpf_s[1] = lpf_s[2] = lpf_s[3] = q;
	} else {
		int guarded = !lpf_states_small(lpf_s);
		int32_t g = (int32_t)G;
		int32_t y4 = guarded
			? ((s * (int32_t)tr->lpf_g4r) >> 15) +
			  lpf_mulq(lpf_s[0] >> 4, tr->lpf_c[0]) + lpf_mulq(lpf_s[1] >> 4, tr->lpf_c[1]) +
			  lpf_mulq(lpf_s[2] >> 4, tr->lpf_c[2]) + lpf_mulq(lpf_s[3] >> 4, tr->lpf_c[3])
			: ((s * (int32_t)tr->lpf_g4r) >> 15) +
		             (((lpf_s[0] >> 4) * (int32_t)tr->lpf_c[0]) >> 15) +
		             (((lpf_s[1] >> 4) * (int32_t)tr->lpf_c[1]) >> 15) +
		             (((lpf_s[2] >> 4) * (int32_t)tr->lpf_c[2]) >> 15) +
		             (((lpf_s[3] >> 4) * (int32_t)tr->lpf_c[3]) >> 15);
		int32_t xin = s - y4;
		uint32_t m = (uint32_t)(xin < 0 ? -xin : xin);
		int32_t x;
		if (m >= 65536u) {
			x = lpf_tanh[128];
		} else {
			uint32_t i = m >> 9, f = m & 511u;
			x = lpf_tanh[i] + (((lpf_tanh[i + 1] - lpf_tanh[i]) * (int32_t)f) >> 9);
		}
		int32_t in = (xin < 0 ? -x : x) * 16;
		for (int k = 0; k < 4; k++) {
			int32_t v = lpf_mul(in - lpf_s[k], g);
			int32_t y = v + lpf_s[k];
			lpf_s[k] = y + v;
			if (guarded && lpf_s[k] > LPF_S_MAX) lpf_s[k] = LPF_S_MAX;
			if (guarded && lpf_s[k] < -LPF_S_MAX) lpf_s[k] = -LPF_S_MAX;
			in = y;
		}
		s = in >> 3;
	}
	return s;
}

static void ref_route(ref_t *tr, int32_t sl, int32_t sr, int32_t *mixL, int32_t *mixR)
{
	if (tr->lpf_pos != tr->lpf_target) {
		uint32_t pos = tr->lpf_pos, target = tr->lpf_target, step = tr->lpf_step;
		if (pos < target) pos = (target - pos > step) ? pos + step : target;
		else              pos = (pos - target > step) ? pos - step : target;
		tr->lpf_pos = pos;
		lpf_set_coef(tr, lpf_coef_at(pos));
	}
	sl = ref_ladder(tr, tr->lpf_s[0], sl);
	if (tr->stereo) sr = ref_ladder(tr, tr->lpf_s[1], sr);
	else            sr = sl;

	int32_t pan_target = tr->pan_target;
	if (tr->pan_pos != pan_target) {
		const int32_t step = (int32_t)((1u << 20) / PAN_GLIDE_SAMPLES);
		int32_t d = pan_target - tr->pan_pos;
		tr->pan_pos = (d > step) ? tr->pan_pos + step : (d < -step) ? tr->pan_pos - step : pan_target;
		pan_gains(&tr->pan_cv_q8, tr->pan_pos, &tr->pan_gl, &tr->pan_gr);
	}
	uint16_t gl = tr->pan_gl_cur, gr = tr->pan_gr_cur;
	if (gl != tr->pan_gl) tr->pan_gl_cur = gl = pan_slew(gl, tr->pan_gl);
	if (gr != tr->pan_gr) tr->pan_gr_cur = gr = pan_slew(gr, tr->pan_gr);
	if (gl) *mixL += (gl == 32768u) ? sl : lpf_pan_mul(sl, gl);
	if (gr) *mixR += (gr == 32768u) ? sr : lpf_pan_mul(sr, gr);
}

/* One output sample: mlr_play_mix_dual_sum's accumulator path (ring read
 * forward, the playhead in the track's direction), the wrap fade (MLR_TRANS_FADE fade-out only), the
 * volume glide and the route. */
static void ref_sample(ref_t *tr, int muted, int32_t *mixL, int32_t *mixR, uint32_t *underruns)
{
	int wrapped = 0;
	tr->speed_accum += tr->speed_frac;
	while (tr->speed_accum >= 256) {
		tr->speed_accum -= 256;
		if (tr->avail > 0) {
			uint32_t p = tr->r % tr->size;
			if (tr->stereo) {
				tr->last_pcm[0] = tr->buf[2 * p];
				tr->last_pcm[1] = tr->buf[2 * p + 1];
			} else {
				tr->last_pcm[0] = tr->buf[p];
			}
			tr->r++;
			tr->avail--;
			if (tr->dir < 0) {
				if (tr->playhead <= tr->wrap_start) {
					tr->playhead = tr->wrap_end > 0 ? tr->wrap_end - 1 : 0;
					wrapped = 1;
				} else {
					tr->playhead--;
				}
			} else {
				tr->playhead++;
				if (tr->playhead >= tr->wrap_end) {
					tr->playhead = tr->wrap_start;
					wrapped = 1;
				}
			}
		} else {
			(*underruns)++;
		}
	}
	if (wrapped) tr->fade_out_count = FADE_SAMPLES;
	int32_t sl, sr = 0;
	uint8_t frac = (uint8_t)tr->speed_accum;
	uint32_t p = tr->r % tr->size;
	{
		int16_t x0 = tr->last_pcm[0], x1 = x0;
		if (frac && tr->avail > 0) x1 = tr->buf[tr->stereo ? 2 * p : p];
		sl = linear_interp_q8(x0, x1, frac);
	}
	if (tr->stereo) {
		int16_t x0 = tr->last_pcm[1], x1 = x0;
		if (frac && tr->avail > 0) x1 = tr->buf[2 * p + 1];
		sr = linear_interp_q8(x0, x1, frac);
	}
	if (tr->volume_frac != tr->volume_target) {
		if (tr->volume_frac < tr->volume_target) {
			tr->volume_frac += 4;
			if (tr->volume_frac > tr->volume_target)
				tr->volume_frac = tr->volume_target;
		} else {
			if (tr->volume_frac < 4)
				tr->volume_frac = tr->volume_target;
			else
				tr->volume_frac -= 4;
			if (tr->volume_frac < tr->volume_target)
				tr->volume_frac = tr->volume_target;
		}
	}
	if (tr->volume_frac != 256) {
		sl = (sl * (int32_t)tr->volume_frac) >> 8;
		sr = (sr * (int32_t)tr->volume_frac) >> 8;
	}
	if (tr->fade_out_count > 0) {  /* fade-out after a wrap (simplified V-fade) */
		tr->fade_out_count--;
		sl = (sl * tr->fade_out_count) / FADE_SAMPLES;
		sr = (sr * tr->fade_out_count) / FADE_SAMPLES;
	}
	if (!muted) ref_route(tr, sl, sr, mixL, mixR);
}

/* ------------------------------------------------------------------ */
/* Kernel driver: what the block mixer would do per block              */
/* ------------------------------------------------------------------ */

typedef struct {
	mb_track_t t;
	int rev;                /* playhead backward */
	int32_t pan_cv_q8;
	uint32_t playhead, wrap_start, wrap_end, avail;
	int fade_out_count;
	uint32_t underruns, wraps;
	uint32_t fast_blocks, split_blocks;
} drv_t;

static uint32_t drv_wrap_k(const drv_t *d)
{
	if (d->rev)
		return d->playhead <= d->wrap_start ? 1u : d->playhead - d->wrap_start + 1u;
	return d->playhead >= d->wrap_end ? 1u : d->wrap_end - d->playhead;
}

/* playhead after `consumed` consumptions, given whether the last frame wrapped */
static void drv_advance(drv_t *d, uint32_t consumed, uint32_t wrap_k, bool wrapped)
{
	if (!wrapped) {
		if (d->rev) d->playhead -= consumed;
		else              d->playhead += consumed;
	} else {
		uint32_t after = consumed - wrap_k;
		if (d->rev) d->playhead = (d->wrap_end > 0 ? d->wrap_end - 1 : 0) - after;
		else              d->playhead = d->wrap_start + after;
	}
	d->avail -= consumed;
}

static void drv_block(drv_t *d, int muted, int32_t *mixL, int32_t *mixR, uint32_t n)
{
	uint32_t wrap_k = drv_wrap_k(d);
	if (!muted && d->fade_out_count == 0) {
		uint32_t consumed;
		if (mb_render(&d->t, mixL, mixR, n, d->avail, wrap_k, &consumed) == n) {
			drv_advance(d, consumed, wrap_k, false);
			d->fast_blocks++;
			return;
		}
	}
	d->split_blocks++;
	uint32_t done = 0;
	while (done < n) {
		int32_t bl[MB_MAX_BLOCK], br[MB_MAX_BLOCK] = {0};  /* br: not written for mono */
		mb_read_info_t info;
		wrap_k = drv_wrap_k(d);
		uint32_t k = mb_read(&d->t, bl, br, n - done, d->avail, wrap_k, &info);
		d->underruns += info.underruns;
		drv_advance(d, info.consumed, wrap_k, info.wrapped);
		if (info.wrapped) d->wraps++;
		for (uint32_t i = 0; i < k; i++) {
			if (info.wrapped && i == k - 1) d->fade_out_count = FADE_SAMPLES;
			if (d->fade_out_count > 0) {
				d->fade_out_count--;
				bl[i] = (bl[i] * d->fade_out_count) / FADE_SAMPLES;
				br[i] = (br[i] * d->fade_out_count) / FADE_SAMPLES;
			}
		}
		if (!muted) mb_route(&d->t, bl, br, mixL + done, mixR + done, k);
		done += k;
	}
}

/* ------------------------------------------------------------------ */
/* Cases                                                              */
/* ------------------------------------------------------------------ */

static int16_t ring[2 * RING_FRAMES] __attribute__((aligned(4)));

/* Packed copy of a ring, in a heap block of just its size plus a random
 * start offset of 0..3 bytes (any alignment; a build with
 * -fsanitize=address catches a read past the ring), and the same ring
 * unpacked back to int16 (what the reference reads). */
static uint8_t *pk_store;
static int16_t ring_unpacked[2 * RING_FRAMES] __attribute__((aligned(4)));

static void pcm12_put(uint8_t *data, uint32_t n, uint32_t code)
{
	uint8_t *p = data + pcm12_byte_of(n);
	if (n & 1u) {
		p[0] = (uint8_t)((p[0] & 0x0Fu) | ((code & 0x0Fu) << 4));
		p[1] = (uint8_t)(code >> 4);
	} else {
		p[0] = (uint8_t)code;
		p[1] = (uint8_t)((p[1] & 0xF0u) | (code >> 8));
	}
}

/* Packs the first `frames` frames of ring[] (12-bit codes, plus random
 * codes now and then so every bit pattern turns up) at a random offset in
 * pk_store; fills ring_unpacked from it with pcm12_at(). */
static const uint8_t *pack_ring(uint32_t frames, int stereo)
{
	uint32_t samples = frames * (stereo ? 2u : 1u);
	uint32_t off = rnd_n(4), bytes = pcm12_bytes_for(samples);
	free(pk_store);
	pk_store = malloc(off + bytes);
	if (!pk_store) { printf("out of memory\n"); exit(1); }
	memset(pk_store, 0xA5, off + bytes);
	uint8_t *data = pk_store + off;
	for (uint32_t i = 0; i < samples; i++)
		pcm12_put(data, i, rnd_n(8) ? pcm12_from16(ring[i]) : (rnd() & 0xFFFu));
	for (uint32_t i = 0; i < samples; i++) ring_unpacked[i] = pcm12_at(data, i);
	return data;
}

static void fill_ring(void)
{
	uint32_t kind = rnd_n(4);
	int32_t ph = 0, inc = 50 + rnd_n(4000);
	for (uint32_t i = 0; i < 2 * RING_FRAMES; i++) {
		int32_t v;
		switch (kind) {
		case 0: v = (int32_t)(rnd() & 0xFFFF) - 32768; break;              /* full-scale noise */
		case 1: v = ((i / (2 + rnd_n(3)) / 7) & 1) ? 32767 : -32768; break; /* square, rails */
		case 2: ph += inc; v = ((ph >> 8) & 0xFFFF) - 32768; break;        /* saw */
		default: v = (int32_t)(rnd() & 0x0FFF) - 2048; break;              /* quiet noise */
		}
		ring[i] = (int16_t)v;
	}
}

static const uint16_t vol_slots[] = { 362, 256, 128, 64, 0 };

static uint16_t pick_speed(void)
{
	static const uint16_t fixed[] = { 64, 128, 192, 256, 300, 384, 512, 768, 1024, 255, 257 };
	if (rnd_n(2)) return fixed[rnd_n(sizeof(fixed) / sizeof(fixed[0]))];
	return (uint16_t)(64 + rnd_n(1024 - 64 + 1));
}

static int compare(const ref_t *ref, const drv_t *d, const int32_t *rl, const int32_t *rr,
                   const int32_t *kl, const int32_t *kr, uint32_t n, int cs, uint32_t frame)
{
	for (uint32_t i = 0; i < n; i++) {
		if (rl[i] != kl[i] || rr[i] != kr[i]) {
			printf("case %d frame %u: ref %d %d kernel %d %d\n", cs, frame + i, rl[i], rr[i], kl[i], kr[i]);
			return 1;
		}
	}
	const mb_track_t *t = &d->t;
	int bad = 0;
	bad |= ref->r % ref->size != t->pos || ref->speed_accum != t->acc;
	bad |= ref->last_pcm[0] != t->x0[0] || (ref->stereo && ref->last_pcm[1] != t->x0[1]);
	bad |= ref->volume_frac != t->vol || ref->lpf_pos != t->lpf_pos || ref->lpf_g != t->lpf_g;
	bad |= memcmp(ref->lpf_s[0], t->lpf_s[0], sizeof(t->lpf_s[0])) != 0;
	bad |= ref->stereo && memcmp(ref->lpf_s[1], t->lpf_s[1], sizeof(t->lpf_s[1])) != 0;
	bad |= ref->pan_pos != t->pan_pos || ref->pan_gl != t->pan_gl || ref->pan_gr != t->pan_gr;
	bad |= ref->pan_gl_cur != t->pan_gl_cur || ref->pan_gr_cur != t->pan_gr_cur;
	bad |= ref->playhead != d->playhead || ref->avail != d->avail || ref->fade_out_count != d->fade_out_count;
	if (bad) {
		printf("case %d frame %u: state differs (pos %u/%u acc %u/%u ph %u/%u avail %u/%u)\n", cs, frame + n,
		       ref->r % ref->size, t->pos, ref->speed_accum, t->acc, ref->playhead, d->playhead, ref->avail, d->avail);
		return 1;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* mb_read alone vs a scalar read of the ring unpacked to int16         */
/* ------------------------------------------------------------------ */

typedef struct {
	const int16_t *buf; uint32_t size, r; int stereo;
	uint16_t speed, acc, vol, vol_target;
	int16_t x0[2];
} rd_t;

/* The read as the per-sample engine does it (and as the kernel's int16
 * read did): consume, underrun, interpolate, volume glide, stop after the
 * frame that reaches wrap_k. */
static uint32_t ref_read(rd_t *a, int32_t *outL, int32_t *outR, uint32_t n, uint32_t avail,
                         uint32_t wrap_k, mb_read_info_t *info)
{
	uint32_t cons = 0, under = 0, i = 0, acc = a->acc, vol = a->vol;
	int32_t xl = a->x0[0], xr = a->x0[1];
	bool wrapped = false;
	while (i < n) {
		acc += a->speed;
		uint32_t k = acc >> 8;
		acc &= 255u;
		while (k) {
			k--;
			if (!avail) { under++; continue; }
			uint32_t p = a->r % a->size;
			xl = a->buf[a->stereo ? 2 * p : p];
			if (a->stereo) xr = a->buf[2 * p + 1];
			a->r++; avail--; cons++;
		}
		int32_t l = xl, rr = xr;
		if (acc && avail) {
			uint32_t p = a->r % a->size;
			l = xl + (((a->buf[a->stereo ? 2 * p : p] - xl) * (int32_t)acc + 128) >> 8);
			if (a->stereo) rr = xr + (((a->buf[2 * p + 1] - xr) * (int32_t)acc + 128) >> 8);
		}
		if (vol != a->vol_target) {
			if (vol < a->vol_target) {
				vol += 4;
				if (vol > a->vol_target) vol = a->vol_target;
			} else {
				if (vol < 4) vol = a->vol_target;
				else         vol -= 4;
				if (vol < a->vol_target) vol = a->vol_target;
			}
		}
		outL[i] = (l * (int32_t)vol) >> 8;
		if (a->stereo) outR[i] = (rr * (int32_t)vol) >> 8;
		i++;
		if (cons >= wrap_k) { wrapped = true; break; }
	}
	a->acc = (uint16_t)acc; a->vol = (uint16_t)vol;
	a->x0[0] = (int16_t)xl; a->x0[1] = (int16_t)xr;
	info->consumed = cons; info->underruns = under; info->wrapped = wrapped;
	return i;
}

static uint64_t pr_frames, pr_calls, pr_1x, pr_wraps, pr_under;

/* Ring sizes, powers of two or not (mlr.c's rings hold 4864 stereo or
 * 9728 mono frames); a mono ring is whole 3-byte groups (even). */
static uint32_t pick_ring_frames(int stereo)
{
	static const uint32_t sizes[] = { 2, 3, 4, 6, 8, 10, 64, 96, 250, 256, 768, 1000, 1023, 1024 };
	uint32_t f = sizes[rnd_n(sizeof(sizes) / sizeof(sizes[0]))];
	if (!stereo && (f & 1u)) f++;
	if (f > RING_FRAMES) f = RING_FRAMES;
	return f;
}

static int test_packed_read(int cases)
{
	int fails = 0;
	for (int cs = 0; cs < cases && fails < 5; cs++) {
		fill_ring();
		int stereo = (int)rnd_n(2);
		uint32_t frames = rnd_n(2) ? 2u << rnd_n(10) : pick_ring_frames(stereo);
		const uint8_t *pk = pack_ring(frames, stereo);

		rd_t a;          /* the scalar reference, on the unpacked ring */
		mb_track_t b;    /* the kernel, on the packed ring */
		memset(&a, 0, sizeof(a));
		memset(&b, 0, sizeof(b));
		a.buf = ring_unpacked; a.size = frames; a.stereo = stereo;
		/* start anywhere, often a few frames before the end of the ring, on
		 * either nibble */
		a.r = rnd_n(2) ? rnd() >> 1 : (frames - 1u - rnd_n(frames < 4 ? frames : 4)) + frames * rnd_n(100);
		int one_x = rnd_n(3) == 0;  /* 1x, no fraction: the unpack-only path */
		a.speed = one_x ? 256 : pick_speed();
		a.acc = one_x || rnd_n(2) ? 0 : (uint16_t)rnd_n(256);
		a.x0[0] = pcm12_at(pk, rnd_n(frames)); a.x0[1] = stereo ? pcm12_at(pk, rnd_n(2 * frames)) : 0;
		a.vol = a.vol_target = vol_slots[rnd_n(5)];
		b.pbuf = pk; b.size = frames; b.pos = a.r % frames; b.stereo = (uint8_t)stereo;
		b.speed = a.speed; b.acc = a.acc;
		b.x0[0] = a.x0[0]; b.x0[1] = a.x0[1]; b.vol = a.vol; b.vol_target = a.vol_target;

		uint32_t avail = rnd_n(3) ? 1u << 30 : rnd_n(200);
		uint32_t wrap_k = rnd_n(3) ? UINT32_MAX : 1u + rnd_n(150);
		uint32_t calls = 1 + rnd_n(60);
		for (uint32_t c = 0; c < calls; c++) {
			static const uint32_t blocks[] = { 1, 16, 32 };
			uint32_t n = rnd_n(4) ? blocks[rnd_n(3)] : rnd_n(MB_MAX_BLOCK + 1);
			if (rnd_n(one_x ? 40 : 8) == 0) a.speed = b.speed = pick_speed();
			if (rnd_n(10) == 0) a.vol_target = b.vol_target = vol_slots[rnd_n(5)];
			if (rnd_n(10) == 0) avail += rnd_n(100);
			if (rnd_n(10) == 0) wrap_k = 1u + rnd_n(150);
			int32_t al[MB_MAX_BLOCK], ar[MB_MAX_BLOCK], bl[MB_MAX_BLOCK], br[MB_MAX_BLOCK];
			for (uint32_t i = 0; i < MB_MAX_BLOCK; i++) al[i] = ar[i] = bl[i] = br[i] = 0x5A5A5A5A;
			mb_read_info_t ia, ib;
			memset(&ia, 0, sizeof(ia)); memset(&ib, 0, sizeof(ib));
			if (b.speed == 256 && b.acc == 0 && b.vol == b.vol_target) pr_1x++;
			uint32_t ka = ref_read(&a, al, ar, n, avail, wrap_k, &ia);
			uint32_t kb = mb_read(&b, bl, br, n, avail, wrap_k, &ib);
			int bad = ka != kb || ia.consumed != ib.consumed || ia.underruns != ib.underruns ||
			          ia.wrapped != ib.wrapped;
			bad |= a.r % frames != b.pos || a.acc != b.acc || a.vol != b.vol || a.x0[0] != b.x0[0] ||
			       (stereo && a.x0[1] != b.x0[1]);
			for (uint32_t i = 0; i < MB_MAX_BLOCK; i++)
				bad |= al[i] != bl[i] || (stereo && ar[i] != br[i]);
			if (bad) {
				printf("packed read case %d call %u: stereo %d ring %u speed %u n %u avail %u wrap_k %u\n",
				       cs, c, stereo, frames, b.speed, n, avail, wrap_k);
				printf("  ret %u/%u cons %u/%u under %u/%u wrapped %d/%d pos %u/%u acc %u/%u x0 %d,%d/%d,%d\n",
				       ka, kb, ia.consumed, ib.consumed, ia.underruns, ib.underruns, ia.wrapped, ib.wrapped,
				       a.r % frames, b.pos, a.acc, b.acc, a.x0[0], a.x0[1], b.x0[0], b.x0[1]);
				fails++;
				break;
			}
			pr_calls++; pr_frames += ka; pr_under += ia.underruns; pr_wraps += ia.wrapped;
			avail -= ia.consumed;
			if (ia.wrapped) wrap_k = rnd_n(3) ? UINT32_MAX : 1u + rnd_n(150);
			else if (wrap_k != UINT32_MAX) wrap_k -= ia.consumed;
		}
	}
	return fails;
}

int main(int argc, char **argv)
{
	int cases = argc > 1 ? atoi(argv[1]) : 3000;
	rng_state = argc > 2 ? (uint32_t)strtoul(argv[2], NULL, 0) : 0x1234567u;
	if (!rng_state) rng_state = 1;

	for (int i = 0; i < 5; i++) {
		if (mb_lpf_coef[i] != lpf_coef[i]) { printf("lpf_coef table differs (MLR_SAMPLE_RATE_HZ?)\n"); return 1; }
	}

	uint64_t frames_total = 0, fast_total = 0, split_total = 0, under_total = 0, wraps = 0;
	int fails = 0;
	for (int cs = 0; cs < cases && fails < 5; cs++) {
		fill_ring();
		static const uint32_t blocks[] = { 1, 16, 32 };
		uint32_t block = blocks[cs % 3];
		int stereo = (cs / 3) & 1;
		uint32_t ring_frames = rnd_n(2) ? RING_FRAMES : pick_ring_frames(stereo);
		const uint8_t *pk = pack_ring(ring_frames, stereo);

		ref_t ref; drv_t d;
		memset(&ref, 0, sizeof(ref)); memset(&d, 0, sizeof(d));
		ref.buf = ring_unpacked; ref.size = ring_frames; ref.stereo = stereo;
		ref.dir = rnd_n(2) ? -1 : 1;
		ref.r = rnd() >> 1;  /* no 2^32 wrap: the ring size need not divide it */
		ref.speed_frac = pick_speed();
		ref.speed_accum = rnd_n(3) ? 0 : (uint16_t)rnd_n(256);
		ref.last_pcm[0] = (int16_t)rnd(); ref.last_pcm[1] = (int16_t)rnd();
		ref.volume_frac = ref.volume_target = vol_slots[rnd_n(5)];
		if (rnd_n(4) == 0) ref.volume_target = vol_slots[rnd_n(5)];
		uint32_t slot = rnd_n(5);
		ref.lpf_pos = ref.lpf_target = slot << 20;
		lpf_set_coef(&ref, lpf_coef[slot]);
		if (rnd_n(4) == 0) {  /* between the last key and open (CV): the ladder's overflow guard */
			ref.lpf_pos = ref.lpf_target = (3u << 20) + rnd_n(1u << 20);
			lpf_set_coef(&ref, lpf_coef_at(ref.lpf_pos));
		}
		ref.lpf_step = (1u << 20) / LPF_GLIDE_SAMPLES;
		if (rnd_n(4) == 0) {  /* glide, sometimes fast to cross several slots */
			ref.lpf_target = rnd_n(5) << 20;
			if (rnd_n(2)) ref.lpf_step = 1u + rnd_n(1u << 16);
		}
		for (int c = 0; c < 2; c++)
			for (int k = 0; k < 4; k++) ref.lpf_s[c][k] = (int32_t)(rnd() % 1048576u) - 524288;
		if (rnd_n(4) == 0)  /* states grown past 2x full scale (overflow guard) */
			for (int c = 0; c < 2; c++)
				for (int k = 0; k < 4; k++) ref.lpf_s[c][k] = (int32_t)(rnd() % (1u << 24)) - (1 << 23);
		ref.pan_cv_q8 = rnd_n(3) ? 0 : (int32_t)rnd_n(2 * 6 * 256 + 1) - 6 * 256;
		ref.pan_pos = ref.pan_target = ((int32_t)rnd_n(13) - 6) * (1 << 20);
		pan_gains(&ref.pan_cv_q8, ref.pan_pos, &ref.pan_gl, &ref.pan_gr);
		ref.pan_gl_cur = ref.pan_gl; ref.pan_gr_cur = ref.pan_gr;
		if (rnd_n(4) == 0) ref.pan_target = ((int32_t)rnd_n(13) - 6) * (1 << 20);
		if (rnd_n(5) == 0) { ref.pan_gl_cur = (uint16_t)rnd_n(32769); ref.pan_gr_cur = (uint16_t)rnd_n(32769); }
		uint32_t len = 8 + rnd_n(rnd_n(2) ? 64 : 4000);
		ref.wrap_start = rnd_n(1000);
		ref.wrap_end = ref.wrap_start + len;
		ref.playhead = ref.wrap_start + rnd_n(len);
		ref.avail = rnd_n(4) ? 100000u : rnd_n(300);
		int muted = rnd_n(10) == 0;

		mb_track_t *t = &d.t;
		t->pbuf = pk; t->size = ring_frames; t->pos = ref.r % ring_frames;
		t->acc = ref.speed_accum; t->speed = ref.speed_frac;
		t->stereo = (uint8_t)stereo; d.rev = ref.dir < 0;
		t->x0[0] = ref.last_pcm[0]; t->x0[1] = ref.last_pcm[1];
		t->vol = ref.volume_frac; t->vol_target = ref.volume_target;
		t->lpf_pos = ref.lpf_pos; t->lpf_target = ref.lpf_target; t->lpf_step = ref.lpf_step;
		mb_lpf_set_coef(t, mb_lpf_coef_at(ref.lpf_pos));
		memcpy(t->lpf_s, ref.lpf_s, sizeof(t->lpf_s));
		d.pan_cv_q8 = ref.pan_cv_q8;
		t->pan_pos = ref.pan_pos; t->pan_target = ref.pan_target;
		t->pan_step = (int32_t)((1u << 20) / PAN_GLIDE_SAMPLES);
		t->pan_gl = ref.pan_gl; t->pan_gr = ref.pan_gr;
		t->pan_gl_cur = ref.pan_gl_cur; t->pan_gr_cur = ref.pan_gr_cur;
		t->pan_update = pan_gains; t->pan_ctx = &d.pan_cv_q8;
		d.playhead = ref.playhead; d.wrap_start = ref.wrap_start; d.wrap_end = ref.wrap_end;
		d.avail = ref.avail;

		uint32_t frames = 64 + rnd_n(3000);
		uint32_t ref_under = 0;
		for (uint32_t f = 0; f < frames; f += block) {
			uint32_t n = frames - f < block ? frames - f : block;
			/* events at block boundaries */
			if (rnd_n(40) == 0) { t->speed = ref.speed_frac = pick_speed(); }
			if (rnd_n(60) == 0) { t->vol_target = ref.volume_target = vol_slots[rnd_n(5)]; }
			if (rnd_n(60) == 0) { t->lpf_target = ref.lpf_target = rnd_n(5) << 20; }
			if (rnd_n(60) == 0) { t->pan_target = ref.pan_target = ((int32_t)rnd_n(13) - 6) * (1 << 20); }
			if (rnd_n(50) == 0) { uint32_t add = rnd_n(200); ref.avail += add; d.avail += add; }

			int32_t rl[MB_MAX_BLOCK] = {0}, rr[MB_MAX_BLOCK] = {0};
			int32_t kl[MB_MAX_BLOCK] = {0}, kr[MB_MAX_BLOCK] = {0};
			for (uint32_t i = 0; i < n; i++)
				ref_sample(&ref, muted, &rl[i], &rr[i], &ref_under);
			drv_block(&d, muted, kl, kr, n);
			if (compare(&ref, &d, rl, rr, kl, kr, n, cs, f)) {
				printf("  stereo %d ring %u dir %d speed %u block %u slot %u muted %d len %u\n",
				       stereo, ring_frames, ref.dir, ref.speed_frac, block, slot, muted, len);
				fails++;
				break;
			}
		}
		if (ref_under != d.underruns) { printf("case %d: underruns %u vs %u\n", cs, ref_under, d.underruns); fails++; }
		frames_total += frames; fast_total += d.fast_blocks; split_total += d.split_blocks;
		under_total += ref_under; wraps += d.wraps;
	}
	printf("%d cases, %llu frames: %llu fast blocks, %llu split blocks, %llu wraps, %llu underruns\n",
	       cases, (unsigned long long)frames_total, (unsigned long long)fast_total,
	       (unsigned long long)split_total, (unsigned long long)wraps, (unsigned long long)under_total);
	if (fails) { printf("FAIL\n"); return 1; }
	printf("PASS: block kernel bit-exact with the per-sample reference\n");

	fails = test_packed_read(cases);
	printf("%d packed read cases: %llu calls (%llu at 1x), %llu frames, %llu wraps, %llu underruns\n",
	       cases, (unsigned long long)pr_calls, (unsigned long long)pr_1x, (unsigned long long)pr_frames,
	       (unsigned long long)pr_wraps, (unsigned long long)pr_under);
	if (fails) { printf("FAIL\n"); return 1; }
	printf("PASS: packed-ring reads bit-exact with a scalar read of the unpacked ring\n");
	return 0;
}
