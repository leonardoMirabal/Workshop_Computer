/*
 * Host simulator for the MLRws engine (mlr.c): the flash chip is a RAM
 * array, core 1's mlr_io_task() runs between output samples, and the
 * whole thing is single-threaded and deterministic. Used to compare the
 * engine before and after a change, sample by sample, without a card.
 *
 *   sim <scenario> <in.raw> <out.raw>
 *   in.raw: int16 mono input at MLR_SAMPLE_RATE_HZ, 16-bit scale
 *   out.raw: int16 L/R pairs, the 12-bit DAC values
 *
 * After the run it checks track 1's audio in flash against what it should
 * hold (the input's ADPCM codes and keyframes, or those after the overdub
 * passes; adpcm_model.h) and prints the counters; the exit status is 3 if
 * anything is off.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hardware/flash.h"
#include "pico/time.h"
#include "mlr.h"
#include "sim_counters.h"
#include "adpcm_model.h"

uint8_t sim_flash[SIM_FLASH_BYTES];
static uint64_t sim_us_x1000;  /* simulated time, ns */

uint32_t mlr_sim_pcm_underruns[6];
uint32_t mlr_sim_rec_page_drops;
uint32_t mlr_sim_wrap_fades;
int (*mlr_sim_preview_hold)(int t);
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;

uint32_t time_us_32(void) { return (uint32_t)(sim_us_x1000 / 1000u); }

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad erase %u %zu\n", off, count); exit(2);
	}
	memset(&sim_flash[off], 0xFF, count);
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad program %u %zu\n", off, count); exit(2);
	}
	for (size_t i = 0; i < count; i++) sim_flash[off + i] &= data[i];  /* program clears bits only */
}

extern volatile bool mlr_flushing;
extern volatile bool mlr_pan_enabled;

/* main.cpp's hook for pattern playback (CV and pulse outputs): nothing here */
void mlr_event_playback_hook(const mlr_event_t *e) { (void)e; }

static int io_per_sample = 4;

static void tick(void)
{
	sim_us_x1000 += 1000000000ull / MLR_SAMPLE_RATE_HZ;
	for (int i = 0; i < io_per_sample; i++) mlr_io_task();
}

static void settle(int samples)
{
	for (int i = 0; i < samples; i++) tick();
}

/* Overdub input for stored sample p: a 330 Hz tone, 12-bit scale. */
static int16_t od_in(long p)
{
	static const int16_t tri[16] = { 0, 600, 1120, 1480, 1600, 1480, 1120, 600,
	                                 0, -600, -1120, -1480, -1600, -1480, -1120, -600 };
	return tri[(p * 16 * 330 / (long)MLR_SAMPLE_RATE_HZ) & 15];
}

/* wraps: track 1 loops a short stretch (columns a..b), then the whole take,
 * then plays it with a cut every 2500 frames, at each speed, both
 * directions, filter open; out.raw gets the output, checked for clicks by
 * tools/sim/wraps.py. One condition per WRAPS_FRAMES, listed on stderr
 * ("cond <first frame> <speed> <reverse> <a> <b>", a = -1: the cuts). */
/* wrapslate: the same with core 1 late to the wrap previews: it gets to
 * one only in the first ms of every WRAPS_LATE_MS (preview_hold). The
 * preview of a short loop then often isn't ready when the wrap comes,
 * which fades out and in (mlr.c wrap_fade_check) instead of crossfading.
 * Prints the wraps faded so on stdout. */
#define WRAPS_LATE_MS 200u
static int wraps_preview_hold(int t)
{
	(void)t;
	return (time_us_32() / 1000u) % WRAPS_LATE_MS != 0;
}

#define WRAPS_FRAMES (MLR_SAMPLE_RATE_HZ * 6u / 10u)
static int scenario_wraps(FILE *fo)
{
	static const uint16_t speeds[] = { 256, 512, 1024, 384, 128, 64, 300, 200 };
	/* { -1, -1 }: no loop, a cut every 2500 frames */
	/* { 3, 3 }: a one-column loop is refused here (two columns at least),
	 * so 8-9 plays on and the speed and direction change without a seek
	 * (the playhead keeps its phase against the step) */
	static const int loops[][2] = { { 8, 9 }, { 3, 3 }, { 0, 15 }, { -1, -1 } };
	mlr_set_lpf_pos(0, (uint32_t)MLR_LPF_OPEN << 20);
	bool dbg = getenv("WRAPS_DBG") != NULL;  /* jumps and crossfades on stderr */
	long at = 0;
	for (size_t l = 0; l < sizeof loops / sizeof loops[0]; l++)
		for (int rev = 0; rev < 2; rev++)
			for (size_t s = 0; s < sizeof speeds / sizeof speeds[0]; s++) {
				mlr_set_speed_frac_nondeclick(0, speeds[s]);
				mlr_set_reverse(0, rev != 0);
				if (loops[l][0] < 0 || (loops[l][0] == 0 && loops[l][1] == 15)) mlr_clear_loop(0);
				else mlr_set_loop(0, loops[l][0], loops[l][1]);
				fprintf(stderr, "cond %ld %u %d %d %d\n", at, speeds[s], rev, loops[l][0], loops[l][1]);
				for (uint32_t i = 0; i < WRAPS_FRAMES; i++, at++) {
					if (loops[l][0] < 0 && i % 2500u == 1250u) mlr_cut(0, (int)((i / 2500u) * 7u % 16u));
					uint32_t ph0 = mlr_tracks[0].playhead;
					bool xf0 = mlr_tracks[0].seek_xfade_active;
					int16_t r, lft = mlr_play_mix_dual(&r);
					if (dbg && (xf0 != mlr_tracks[0].seek_xfade_active ||
					    (int32_t)(mlr_tracks[0].playhead - ph0) > 8 || (int32_t)(mlr_tracks[0].playhead - ph0) < -8))
						fprintf(stderr, "dbg %u ph %u->%u xf %d->%d ready %d avail %u\n", i, ph0, mlr_tracks[0].playhead,
						        xf0, mlr_tracks[0].seek_xfade_active, mlr_tracks[0].wrap_preview_ready,
						        mlr_tracks[0].pcm.w - mlr_tracks[0].pcm.r);
					int16_t lr[2] = { lft, r };
					fwrite(lr, 2, 2, fo);
					tick();
				}
			}
	fclose(fo);
	printf("wrap fades %u, underruns %u\n", mlr_sim_wrap_fades, mlr_sim_pcm_underruns[0]);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc < 4) { fprintf(stderr, "usage: sim <scenario> <in.raw> <out.raw>\n"); return 1; }
	const char *scenario = argv[1];
	FILE *fi = fopen(argv[2], "rb");
	if (!fi) { perror("in"); return 1; }
	fseek(fi, 0, SEEK_END); long n = ftell(fi) / 2; fseek(fi, 0, SEEK_SET);
	int16_t *in = malloc(n * 2);
	if (fread(in, 2, n, fi) != (size_t)n) return 1;
	fclose(fi);
	FILE *fo = fopen(argv[3], "wb");
	bool od = !strcmp(scenario, "overdub"), odj = !strcmp(scenario, "odjunction");
	bool ods = !strcmp(scenario, "odstall");
	/* lane scenarios: the arm key's lane (recorded_channel) must route the
	 * output. lane: picked on the empty track before the take; lanemid:
	 * switched halfway through the take; odlane: switched as an overdub of a
	 * lane-1 track starts (else as overdub); odlanearm: picked on the
	 * lane-1 track just before its overdub starts (the arm key);
	 * odlaneab: an A+B track overdubbed on lane 1; odpankeep: lane 2
	 * picked, then the pan set to centre before the overdub (the pan
	 * wins); odsame: a centred track overdubbed on its own lane (keeps
	 * centre). */
	bool lane = !strcmp(scenario, "lane"), lanemid = !strcmp(scenario, "lanemid");
	bool odl = !strcmp(scenario, "odlane"), odlab = !strcmp(scenario, "odlaneab");
	bool odla = !strcmp(scenario, "odlanearm"), odpk = !strcmp(scenario, "odpankeep");
	bool odsm = !strcmp(scenario, "odsame");
	if (odl || odlab || odla || odpk || odsm) od = true;
	bool anyod = od || odj || ods;
	bool anylane = lane || lanemid || odl || odlab || odla || odpk || odsm;

	memset(sim_flash, 0xFF, sizeof(sim_flash));
	mlr_init();
	mlr_pan_enabled = true;
	settle(1000);

	/* every scenario records the input onto track 1 first */
	int lane_armed_pan = MLR_PAN_STEPS;  /* lane: the empty track's pan once its lane is picked (the monitor follows it) */
	if (lane) { mlr_set_recorded_channel(0, MLR_CH_B); lane_armed_pan = mlr_tracks[0].pan; }
	if (odlab) mlr_set_recorded_channel(0, MLR_CH_AB);
	mlr_start_record(0);
	for (long i = 0; i < n; i++) {
		if (lanemid && i == n / 2) mlr_set_recorded_channel(0, MLR_CH_B);
		mlr_record_sample16(in[i]); tick();
	}
	mlr_stop_record();
	while (mlr_flushing) tick();
	settle(2000);

	if (!strcmp(scenario, "wrapslate")) mlr_sim_preview_hold = wraps_preview_hold;
	if (!strcmp(scenario, "wraps") || !strcmp(scenario, "wrapslate")) return scenario_wraps(fo);

	/* expected track audio: the input's ADPCM codes and keyframes */
	static amodel_t expect;
	amodel_alloc(&expect);
	amodel_take(&expect, in, (uint32_t)n);

	/* open, revopen: filter open (no glide), so playback is the stored audio */
	if (!strcmp(scenario, "open") || !strcmp(scenario, "revopen")) mlr_set_lpf_pos(0, (uint32_t)MLR_LPF_OPEN << 20);
	if (!strcmp(scenario, "revopen")) mlr_set_reverse(0, true);

	/* overdub: two passes of input, then a finishing pass (input muted).
	 * odjunction: one pass, the record stop halfway through the second and
	 * a cut a quarter later, which commits early (old audio after it, the
	 * commit point in the middle of a byte).
	 * odstall: core 1 stops in the middle of the first pass, so the page
	 * ring overflows and the pass commits early while still mixing input. */
	int od_phase = 0;
	long od_stop_at = -1, od_junction_at = -1;
	long stall_at = getenv("SIM_STALL") ? atol(getenv("SIM_STALL")) : 1;  /* odstall: samples after n / 2 */
	long out_n = anyod ? n * 5 : n * 2;
	double lane_e[2] = { 0, 0 };  /* Out 1 / Out 2 energy over the last third */
	for (long i = 0; i < out_n; i++) {
		if (!strcmp(scenario, "cuts") && i % 4000 == 2000) mlr_cut(0, (int)((i / 4000) * 5 % 16));
		if (!strcmp(scenario, "speed") && i == out_n / 3) mlr_set_speed_frac(0, 300);
		if (!strcmp(scenario, "reverse") && i == out_n / 3) mlr_set_reverse(0, true);
		uint32_t p = mlr_tracks[0].playhead;
		if (anyod && od_phase == 0 && i == n / 3) {
			if (odla || odpk) mlr_set_recorded_channel(0, MLR_CH_B);
			if (odpk || odsm) mlr_set_pan(0, 0);
			if (!mlr_overdub_start(0)) { fprintf(stderr, "overdub refused\n"); return 3; }
			if (odl) mlr_set_recorded_channel(0, MLR_CH_B);
			if (odlab) mlr_set_recorded_channel(0, MLR_CH_A);
			od_phase = 1;
		}
		if (od && od_phase == 1 && mlr_sim_overdub_passes == 2) {
			mlr_stop_record();
			od_phase = 2;
		}
		if (odj && od_phase == 1 && mlr_sim_overdub_passes == 1 && p == (uint32_t)n / 2) {
			mlr_stop_record();
			od_stop_at = p;
			od_phase = 2;
		}
		if (odj && od_phase == 2 && p == (uint32_t)(n * 3 / 4) + 1u) {  /* odd: splits a byte */
			od_junction_at = mlr_get_rec_progress();
			mlr_cut(0, 0);
			od_phase = 3;
		}
		if (ods && od_phase == 1 && mlr_od_state == MLR_OD_ACTIVE && p == (uint32_t)(n / 2 + stall_at)) {
			io_per_sample = 0;
			od_phase = 2;
		}
		mlr_od_input = od_in(p);
		int16_t r, l = mlr_play_mix_dual(&r);
		if (ods && od_phase == 2 && mlr_od_state == MLR_OD_IDLE) {
			od_stop_at = od_junction_at = p;  /* sample p didn't fit: the pass ends before it */
			io_per_sample = 4;
			od_phase = 3;
		}
		if (i >= out_n * 2 / 3) { lane_e[0] += (double)l * l; lane_e[1] += (double)r * r; }
		int16_t lr[2] = { l, r };
		fwrite(lr, 2, 2, fo);
		tick();
	}
	fclose(fo);
	while (mlr_flushing) tick();

	int bad = 0;
	if (anyod) {
		/* the passes: overdub two with input and the finishing one (input
		 * muted); odjunction one, then input up to the stop and muted up to
		 * the junction; odstall input up to the junction */
		static apass_t pass;
		int full = od ? 3 : odj ? 1 : 0;
		for (int k = 0; k <= full; k++) {
			uint32_t mix_end = (uint32_t)n, end = (uint32_t)n;
			if (k == full) {
				if (od) break;
				mix_end = (uint32_t)od_stop_at;
				end = (uint32_t)od_junction_at;
			} else if (od && k == 2) {
				mix_end = 0;
			}
			apass_begin(&pass, &expect);
			for (uint32_t q = 0; q < end && q < (uint32_t)n; q++) {
				int16_t old = apass_old(&pass, &expect, q);
				apass_put(&pass, &expect, q, q < mix_end ? amodel_od_mix(old, od_in(q), mlr_dub_q8) : old);
			}
			apass_end(&pass, &expect);
		}
		if (mlr_sim_overdub_commits + mlr_sim_overdub_junctions != 1 ||
		    (!od && mlr_sim_overdub_junctions != 1) ||
		    mlr_sim_overdub_overflows != (ods ? 1u : 0u)) bad = 1;
	}

	const mlr_track_t *tr = &mlr_tracks[0];
	const uint8_t *audio = &sim_flash[MLR_TRACK_OFFSET(0) + MLR_HEADER_SIZE];
	const mlr_track_header_t *hdr = (const mlr_track_header_t *)&sim_flash[MLR_TRACK_OFFSET(0)];
	uint32_t first_u = 0;
	long mism = amodel_compare(&expect, hdr, audio, &first_u), first = mism ? (long)first_u : -1;
	if (hdr->num_keyframes != expect.nkf) mism = -1;
	uint32_t ur = 0;
	for (int t = 0; t < 6; t++) ur += mlr_sim_pcm_underruns[t];
	if (tr->length_samples != (uint32_t)n || tr->length_bytes != adpcm_bytes_for((uint32_t)n) ||
	    mism || ur || mlr_sim_rec_page_drops != (ods ? 1u : 0u) || mlr_sim_overdub_starves)
		bad = 1;

	if (mism < 0)
		printf("track 1: %u samples, %u bytes; keyframes differ (%u stored, %u expected, first at %ld)",
		       tr->length_samples, tr->length_bytes, hdr->num_keyframes, expect.nkf, first);
	else
		printf("track 1: %u samples, %u bytes; stored vs expected: %ld codes differ",
		       tr->length_samples, tr->length_bytes, mism);
	if (mism > 0) printf(" (first at %ld)", first);
	printf("\nunderruns %u, page drops %u", ur, mlr_sim_rec_page_drops);
	if (anyod)
		printf(", overdub passes %u commits %u junctions %u (at %ld) starves %u overflows %u erase holds %u",
		       mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions, od_stop_at,
		       mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds);
	if (anylane) {
		/* lane 2 (Out 2) for lane, lanemid, odlane and odlanearm, lane 1
		 * (Out 1) for odlaneab: the other output silent, the pan hard to
		 * that side. odpankeep, odsame: centre, both outputs equal. */
		bool centre = odpk || odsm;
		int side = odlab ? 0 : 1;
		int want_pan = centre ? 0 : side ? MLR_PAN_STEPS : -MLR_PAN_STEPS;
		bool lane_ok = centre
			? (lane_e[0] > 0 && lane_e[0] == lane_e[1] && tr->pan == 0)
			: (lane_e[side] > 0 && lane_e[side ^ 1] <= lane_e[side] * 1e-6 && tr->pan == want_pan &&
			   (!lane || lane_armed_pan == want_pan));
		printf("\nlane: pan %d (want %d), armed pan %d, out 1 / out 2 energy %.3g / %.3g",
		       tr->pan, want_pan, lane_armed_pan, lane_e[0], lane_e[1]);
		if (!lane_ok) bad = 1;
	}
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}
