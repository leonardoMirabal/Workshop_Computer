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
void (*mlr_sim_fill_hook)(int t, uint32_t i);
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;

uint32_t time_us_32(void) { return (uint32_t)(sim_us_x1000 / 1000u); }

/* Flash latency (odrush; 0 elsewhere): core 1 blocked for each sector erase
 * and page program (SIM_ERASE_US, SIM_PROG_US: the card chip's 45 ms and
 * 0.7 ms unless set, as the monkey's model). */
static uint64_t erase_ns, prog_ns;
static uint64_t c1_busy_ns, loop_ns, fill_ns;
static void hdr_erase_note(uint32_t off);
static void (*prog_hook)(uint32_t off);

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad erase %u %zu\n", off, count); exit(2);
	}
	hdr_erase_note(off);
	memset(&sim_flash[off], 0xFF, count);
	c1_busy_ns += erase_ns * (count / FLASH_SECTOR_SIZE);
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad program %u %zu\n", off, count); exit(2);
	}
	for (size_t i = 0; i < count; i++) sim_flash[off + i] &= data[i];  /* program clears bits only */
	c1_busy_ns += prog_ns * (count / FLASH_PAGE_SIZE);
	if (prog_hook) prog_hook(off);
}

extern volatile bool mlr_flushing;
extern volatile bool mlr_pan_enabled;

/* main.cpp's hook for pattern playback (CV and pulse outputs): nothing here */
void mlr_event_playback_hook(const mlr_event_t *e) { (void)e; }

static int io_per_sample = 4;

/* Core 1 timing (the seek scenarios; 0 = instant, as everywhere else):
 * each frame a ring fill decodes takes fill_ns (the hook), and core 1's
 * loop outside mlr_io_task (USB, grid) loop_ns per call; core 0 runs on
 * meanwhile. */
static void (*fill_also)(int t, uint32_t i);
static void timed_fill_hook(int t, uint32_t i)
{
	c1_busy_ns += fill_ns;
	if (fill_also) fill_also(t, i);
}

static void tick(void)
{
	uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	sim_us_x1000 += dt;
	if (c1_busy_ns) { c1_busy_ns = c1_busy_ns > dt ? c1_busy_ns - dt : 0; return; }
	for (int i = 0; i < io_per_sample && !c1_busy_ns; i++) {
		mlr_io_task();
		c1_busy_ns += loop_ns;
	}
}

static void play_tick(void)
{
	int16_t r;
	(void)mlr_play_mix_dual(&r);
	tick();
}

/* Underruns since the last call: print them (scenario, step) and say so. */
static int new_underruns(uint32_t *last, const char *what, long step)
{
	int bad = 0;
	for (int t = 0; t < 6; t++) {
		if (mlr_sim_pcm_underruns[t] == last[t]) continue;
		const mlr_track_t *tr = &mlr_tracks[t];
		printf("%s +%ld: track %d underruns +%u (ph %u len %u spd %u rev %d loop %d ring %u..%u "
		       "seek %d hand %d xf %d stop %d)\n", what, step, t + 1,
		       mlr_sim_pcm_underruns[t] - last[t], tr->playhead, tr->length_samples, tr->speed_frac,
		       tr->reverse, tr->loop_active, tr->pcm.r, tr->pcm.w, tr->fill_seek_pending,
		       tr->seek_handoff_pending, tr->seek_xfade_active, tr->stop_pending);
		last[t] = mlr_sim_pcm_underruns[t];
		bad = 1;
	}
	return bad;
}

static void settle(int samples);
static uint32_t rcl_rng = 1;
static uint32_t rcl_rand(uint32_t n)
{
	rcl_rng = rcl_rng * 1664525u + 1013904223u;
	return (rcl_rng >> 8) % n;
}

/* Takes on tracks 2-6 (the input each, track 1 already holds it). */
static void record_others(const int16_t *in, long n)
{
	for (int t = 1; t < 6; t++) {
		while (mlr_flushing) tick();
		mlr_start_record(t);
		for (long i = 0; i < n; i++) { mlr_record_sample16(in[i]); tick(); }
		mlr_stop_record();
		while (mlr_flushing) tick();
	}
	settle(2000);
}

/* seekrush: tracks 1-6 hold takes and play at 4x, 4x reversed, 3/2, 2x
 * reversed, 4x and 3/2; then for 8 s, every 15-60 ms on track 2: a cut, a
 * loop, the loop cleared, a direction change or a speed change (2x, 4x);
 * every 250 ms a cut on another track; at 1 s a 2 s take on track 6.
 * Core 1 takes SIM_FILL_NS a decoded frame (1000 unless set) and its loop
 * outside mlr_io_task SIM_LOOP_US (500 us unless set). No underrun. */
static int scenario_rush(const int16_t *in, long n)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 7u;
	record_others(in, n);
	fill_ns = getenv("SIM_FILL_NS") ? (uint64_t)atol(getenv("SIM_FILL_NS")) : 1000u;
	loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 500u);
	mlr_sim_fill_hook = timed_fill_hook;
	static const uint16_t spd[6] = { 1024, 1024, 384, 512, 1024, 384 };
	for (int t = 0; t < 6; t++) {
		mlr_set_speed_frac(t, spd[t]);
		mlr_set_reverse(t, t == 1 || t == 3);
		mlr_cut(t, (int)rcl_rand(16));
	}
	settle(MLR_SAMPLE_RATE_HZ / 4);
	uint32_t last[6];
	memcpy(last, mlr_sim_pcm_underruns, sizeof last);
	long total = (long)MLR_SAMPLE_RATE_HZ * 8, next = 0, next_other = MLR_SAMPLE_RATE_HZ / 4;
	long rec_at = MLR_SAMPLE_RATE_HZ, rec_end = -1, rk = 0;
	int bad = 0, ops = 0, takes = 0;
	for (long k = 0; k < total && !bad; k++) {
		if (k == next) {
			uint32_t r = rcl_rand(100);
			if (r < 60) mlr_cut(1, (int)rcl_rand(16));
			else if (r < 75) mlr_set_loop(1, (int)rcl_rand(16), (int)rcl_rand(16));
			else if (r < 85) mlr_clear_loop(1);
			else if (r < 95) mlr_set_reverse(1, !mlr_get_reverse(1));
			else mlr_set_speed_frac(1, rcl_rand(2) ? 1024 : 512);
			ops++;
			next = k + (long)MLR_SAMPLE_RATE_HZ * (15 + (long)rcl_rand(46)) / 1000;
		}
		if (k == next_other) {
			int t = (int)rcl_rand(5);
			if (t >= 1) t++;
			if (t != mlr_rec_track) mlr_cut(t, (int)rcl_rand(16));
			next_other += MLR_SAMPLE_RATE_HZ / 4;
		}
		if (k == rec_at) {
			if (mlr_rec_track < 0 && !mlr_flushing) {
				mlr_start_record(5);
				rec_end = k + (long)MLR_SAMPLE_RATE_HZ * 2;
				takes++;
			} else {
				rec_at++;
			}
		}
		if (mlr_rec_track == 5) {
			if (k >= rec_end) mlr_stop_record();
			else mlr_record_sample16(in[rk++ % n]);
		}
		play_tick();
		bad |= new_underruns(last, "rush", k);
	}
	mlr_sim_fill_hook = NULL;
	if (!takes || mlr_sim_rec_page_drops) bad = 1;
	printf("%d changes on track 2, %d takes, page drops %u\n%s\n", ops, takes, mlr_sim_rec_page_drops,
	       bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* replayrush: a pattern replaying recalls: bursts of speed, direction,
 * balance, filter, volume, loop and cut events on every track, one a
 * millisecond (the pattern tick), so a cut comes in every few ms while
 * core 1 is still priming the one before it. Core 0 runs on while core 1
 * decodes a ring fill or a cut's prime (conc_hook: frame by frame), as on
 * the card. Six takes play at 4x, 4x reversed, 3/2, 2x reversed, 4x (a
 * loop of columns 1-2) and 1x; then for 8 s, every 40-200 ms a burst of
 * three recalls in a row (each track's speed among 1x-4x, direction,
 * balance, filter, volume, loop, cut; track 5 keeps its tiny loop), and
 * every 15-60 ms a cut on track 3. Core 1 takes SIM_FILL_NS a decoded frame
 * (1000 unless set) and its loop outside mlr_io_task SIM_LOOP_US (2 ms
 * unless set). No underrun, and no mlr_io_task call longer than
 * IO_CALL_MAX_MS. */
#define IO_CALL_MAX_MS 40u
static uint64_t conc_ns;  /* core 1's time in this mlr_io_task call core 0 hasn't run yet */
static void (*conc_c0)(void);
static void conc_hook(int t, uint32_t i)
{
	(void)t; (void)i;
	conc_ns += fill_ns;
	uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	while (conc_ns >= dt) {
		conc_ns -= dt;
		conc_c0();
	}
}

static uint64_t conc_io_max_ns, conc_io_ns;
/* Core 1 after one output sample: busy, or one mlr_io_task call (core 0
 * running on inside it). */
static void conc_c1(void)
{
	uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	if (c1_busy_ns) { c1_busy_ns = c1_busy_ns > dt ? c1_busy_ns - dt : 0; return; }
	uint64_t t0 = sim_us_x1000;
	conc_ns = 0;
	mlr_io_task();
	uint64_t call = sim_us_x1000 - t0 + conc_ns;
	if (call > conc_io_max_ns) conc_io_max_ns = call;
	conc_io_ns += call;
	c1_busy_ns += conc_ns + loop_ns;
	conc_ns = 0;
}

static long rp_k, rp_next_burst, rp_next_cut, rp_bursts, rp_cuts;
static int rp_step = -1, rp_bad, rp_on;
static uint32_t rp_last[6];
static void rp_c0(void)
{
	sim_us_x1000 += 1000000000ull / MLR_SAMPLE_RATE_HZ;
	if (rp_on && rp_k % (MLR_SAMPLE_RATE_HZ / 1000) == 0) {
		if (rp_step < 0 && rp_k >= rp_next_burst) { rp_step = 0; rp_bursts++; }
		if (rp_step >= 0) {
			int t = rp_step / 7 % 6;
			switch (rp_step % 7) {
			case 0: mlr_set_speed(t, (int)rcl_rand(4)); break;  /* 1x, 3/2, 2x, 4x */
			case 1: mlr_set_reverse(t, rcl_rand(2)); break;
			case 2: mlr_set_pan(t, (int)rcl_rand(15) - 7); break;
			case 3: mlr_set_lpf(t, (int)rcl_rand(8)); break;
			case 4: mlr_set_volume(t, 1 + (int)rcl_rand(2)); break;
			case 5:
				if (t == 4) mlr_set_loop(t, 1, 2);
				else if (rcl_rand(2)) mlr_set_loop(t, (int)rcl_rand(16), (int)rcl_rand(16));
				else mlr_clear_loop(t);
				break;
			default: mlr_cut(t, (int)rcl_rand(16)); break;
			}
			if (++rp_step == 7 * 6 * 3) {
				rp_step = -1;
				rp_next_burst = rp_k + (long)MLR_SAMPLE_RATE_HZ * (40 + (long)rcl_rand(161)) / 1000;
			}
		}
	}
	if (rp_on && rp_k >= rp_next_cut) {
		mlr_cut(2, (int)rcl_rand(16));
		rp_cuts++;
		rp_next_cut = rp_k + (long)MLR_SAMPLE_RATE_HZ * (15 + (long)rcl_rand(46)) / 1000;
	}
	int16_t r;
	(void)mlr_play_mix_dual(&r);
	if (rp_on) rp_bad |= new_underruns(rp_last, "replay", rp_k);
	rp_k++;
}

static int scenario_replay(const int16_t *in, long n)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 5u;
	record_others(in, n);
	fill_ns = getenv("SIM_FILL_NS") ? (uint64_t)atol(getenv("SIM_FILL_NS")) : 1000u;
	loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 2000u);
	static const uint16_t spd[6] = { 1024, 1024, 384, 512, 1024, 256 };
	for (int t = 0; t < 6; t++) {
		mlr_set_speed_frac(t, spd[t]);
		mlr_set_reverse(t, t == 1 || t == 3);
		mlr_cut(t, (int)rcl_rand(16));
	}
	mlr_set_loop(4, 1, 2);
	conc_c0 = rp_c0;
	mlr_sim_fill_hook = conc_hook;
	for (long k = 0; k < (long)MLR_SAMPLE_RATE_HZ / 4; k++) { rp_c0(); conc_c1(); }
	memcpy(rp_last, mlr_sim_pcm_underruns, sizeof rp_last);
	conc_io_max_ns = conc_io_ns = 0;
	long t_start = rp_k;
	rp_on = 1;
	rp_next_burst = rp_k;
	rp_next_cut = rp_k + MLR_SAMPLE_RATE_HZ / 100;
	long end = rp_k + (long)MLR_SAMPLE_RATE_HZ * 8;
	while (rp_k < end && !rp_bad) { rp_c0(); conc_c1(); }
	mlr_sim_fill_hook = NULL;
	int bad = rp_bad;
	if (conc_io_max_ns > IO_CALL_MAX_MS * 1000000ull) bad = 1;
	printf("%ld bursts, %ld cuts on track 3, core 1 in mlr_io_task %.0f%%, longest call %.1f ms\n%s\n",
	       rp_bursts, rp_cuts, 100.0 * conc_io_ns / ((rp_k - t_start) * (1e9 / MLR_SAMPLE_RATE_HZ)),
	       conc_io_max_ns / 1e6, bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* odrush: an overdub on track 1 while the other tracks play and get cut
 * (the Stereo card's sixth monkey run overflowed its page ring so). Tracks
 * 2-6 play at 4x, 1/2 (looped), 4x reversed, 1/4 and 4x; track 1 takes an
 * overdub, OD_RUSH_PASSES passes, then the record stop. Meanwhile, every
 * 100-400 ms (SIM_GAP_MS, SIM_GAP_RANGE_MS) on one of tracks 2-6: a cut, a
 * loop, the loop cleared or a direction change. Flash latency on (45 ms a
 * sector erase, 0.7 ms a page), core 1 takes SIM_FILL_NS a decoded frame
 * (1000) and SIM_LOOP_US outside mlr_io_task (150). No page drop,
 * overdub overflow, starve or underrun; the overdub commits once. */
#define OD_RUSH_PASSES 6u
static int16_t od_in(long p);
static int scenario_odrush(const int16_t *in, long n)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 11u;
	record_others(in, n);
	erase_ns = 1000ull * (getenv("SIM_ERASE_US") ? (uint64_t)atol(getenv("SIM_ERASE_US")) : 45000u);
	prog_ns = 1000ull * (getenv("SIM_PROG_US") ? (uint64_t)atol(getenv("SIM_PROG_US")) : 700u);
	fill_ns = getenv("SIM_FILL_NS") ? (uint64_t)atol(getenv("SIM_FILL_NS")) : 1000u;
	loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 150u);
	mlr_sim_fill_hook = timed_fill_hook;
	static const uint16_t spd[6] = { 256, 1024, 128, 1024, 64, 1024 };
	for (int t = 0; t < 6; t++) {
		mlr_set_speed_frac(t, spd[t]);
		mlr_set_reverse(t, t == 3);
		if (t) mlr_cut(t, (int)rcl_rand(16));
	}
	mlr_set_loop(2, 2, 15);
	mlr_cut(0, 0);
	settle(MLR_SAMPLE_RATE_HZ / 4);
	uint32_t last[6];
	memcpy(last, mlr_sim_pcm_underruns, sizeof last);
	while (!mlr_overdub_start(0)) play_tick();
	long len = (long)mlr_tracks[0].length_samples;
	long total = len * (long)(OD_RUSH_PASSES + 3u), next = 0;
	int bad = 0, ops = 0, stopped = 0;
	long gmin = getenv("SIM_GAP_MS") ? atol(getenv("SIM_GAP_MS")) : 100;
	long grange = getenv("SIM_GAP_RANGE_MS") ? atol(getenv("SIM_GAP_RANGE_MS")) : 300;
	for (long k = 0; k < total && !bad; k++) {
		if (k == next) {
			int t = 1 + (int)rcl_rand(5);
			uint32_t r = rcl_rand(100);
			if (r < 60) mlr_cut(t, (int)rcl_rand(16));
			else if (r < 75) mlr_set_loop(t, (int)rcl_rand(16), (int)rcl_rand(16));
			else if (r < 90) mlr_clear_loop(t);
			else mlr_set_reverse(t, !mlr_get_reverse(t));
			ops++;
			next = k + (long)MLR_SAMPLE_RATE_HZ * (gmin + (long)rcl_rand((uint32_t)grange)) / 1000;
		}
		if (!stopped && mlr_sim_overdub_passes >= OD_RUSH_PASSES) {
			mlr_stop_record();  /* the finishing pass, then the commit */
			stopped = 1;
		}
		mlr_od_input = od_in(mlr_tracks[0].playhead);
		play_tick();
		bad |= new_underruns(last, "odrush", k);
	}
	while (mlr_flushing) tick();
	mlr_sim_fill_hook = NULL;
	if (!stopped || mlr_sim_rec_page_drops || mlr_sim_overdub_overflows || mlr_sim_overdub_starves ||
	    mlr_sim_overdub_junctions || mlr_sim_overdub_commits != 1) bad = 1;
	printf("%d changes on tracks 2-6, overdub passes %u commits %u junctions %u overflows %u starves %u "
	       "erase holds %u, page drops %u\n%s\n",
	       ops, mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions,
	       mlr_sim_overdub_overflows, mlr_sim_overdub_starves, mlr_sim_overdub_erase_holds,
	       mlr_sim_rec_page_drops, bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* odhdr: the header write after an overdub commit. Tracks 2, 4 and 6 play
 * at 4x, 3 and 5 at 1/2; track 1 takes one overdub pass, then the record
 * stop (the finishing pass) and the commit, whose header write erases a
 * sector and programs 4 KB. Flash latency on (SIM_ERASE_US 45000 a sector
 * erase, SIM_PROG_US 700 a page), core 1 SIM_FILL_NS a decoded frame (1000)
 * and SIM_LOOP_US outside mlr_io_task (150). Six commits, the other tracks
 * cut to other places each time, each played on 0.3 s past its header.
 * Done back to back, the header's erase and program (~56 ms) outlasted the
 * 50 ms erase guard: the 4x rings ran dry. Programmed a page per
 * mlr_io_task call, the refills in between, no underrun. Prints, per
 * commit, the least ring time (ms at its speed) when the header's erase
 * began and the least from the commit on. */
static uint32_t hdr_erase_min_ms10 = ~0u;  /* least ring time at the last header erase, 0.1 ms */
static bool hdr_watch;
static uint32_t ring_min_ms10(void)
{
	uint32_t m = ~0u;
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (!tr->has_content || !tr->playing) continue;
		uint32_t r = (tr->seek_handoff_pending || tr->seek_xfade_active) ? tr->seek_handoff_r : tr->pcm.r;
		uint32_t v = (uint32_t)((uint64_t)(tr->pcm.w - r) * 256u * 10000u / tr->speed_frac / MLR_SAMPLE_RATE_HZ);
		if (v < m) m = v;
	}
	return m;
}
static void hdr_erase_note(uint32_t off)
{
	if (!hdr_watch) return;
	for (int t = 0; t < 6; t++)
		if (off == MLR_TRACK_OFFSET(t)) hdr_erase_min_ms10 = ring_min_ms10();
}

static int scenario_odhdr(const int16_t *in, long n)
{
	record_others(in, n);
	erase_ns = 1000ull * (getenv("SIM_ERASE_US") ? (uint64_t)atol(getenv("SIM_ERASE_US")) : 45000u);
	prog_ns = 1000ull * (getenv("SIM_PROG_US") ? (uint64_t)atol(getenv("SIM_PROG_US")) : 700u);
	loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 150u);
	fill_ns = getenv("SIM_FILL_NS") ? (uint64_t)atol(getenv("SIM_FILL_NS")) : 1000u;
	mlr_sim_fill_hook = timed_fill_hook;
	int bad = 0, trials = 0, dry = 0;
	for (int trial = 0; trial < 6; trial++) {
		for (int t = 0; t < 6; t++) {
			mlr_set_speed_frac(t, (t & 1) ? 1024 : t ? 128 : 256);
			mlr_cut(t, (t * 5 + trial * 3) & 15);
		}
		for (int i = 0; i < MLR_SAMPLE_RATE_HZ / 2; i++) play_tick();
		uint32_t last[6];
		memcpy(last, mlr_sim_pcm_underruns, sizeof last);
		uint32_t commits = mlr_sim_overdub_commits, passes = mlr_sim_overdub_passes;
		while (!mlr_overdub_start(0)) play_tick();
		long len = (long)mlr_tracks[0].length_samples;
		bool stopped = false;
		uint32_t run_min = ~0u;
		long k, after = MLR_SAMPLE_RATE_HZ * 3 / 10;  /* played on once the header is written */
		for (k = 0; k < len * 4 && after; k++) {
			if (stopped && !mlr_flushing && mlr_sim_overdub_commits != commits) after--;
			if (!stopped && mlr_sim_overdub_passes > passes && mlr_od_state == MLR_OD_ACTIVE) {
				mlr_stop_record();
				stopped = true;
			}
			hdr_watch = stopped;
			mlr_od_input = od_in(mlr_tracks[0].playhead);
			play_tick();
			if (stopped && mlr_sim_overdub_commits != commits) {
				uint32_t m = ring_min_ms10();
				if (m < run_min) run_min = m;
			}
		}
		hdr_watch = false;
		int u = new_underruns(last, "odhdr", k);
		dry += u;
		bool ok = !u && !after && mlr_sim_overdub_commits == commits + 1u && !mlr_flushing;
		printf("%s commit %d: ring %.1f ms when the header erase began, least %.1f ms from the commit on\n",
		       ok ? "ok  " : "FAIL", trial + 1, hdr_erase_min_ms10 / 10.0, run_min / 10.0);
		bad |= !ok;
		trials++;
		hdr_erase_min_ms10 = ~0u;
	}
	mlr_sim_fill_hook = NULL;
	printf("%d commits, %d ran a ring dry, page drops %u\n%s\n", trials, dry, mlr_sim_rec_page_drops,
	       bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* copyhdr: a track copy's header write. Tracks 2 and 4 play at 4x, 3 at
 * 1/2; track 1 is copied to track 5 (cleared first), four times. The copy
 * erases and programs the target's audio a sector / page per call, then
 * its header: an erase and 4 KB, which went back to back (~56 ms at
 * SIM_ERASE_US 45000 and SIM_PROG_US 700, core 1 at SIM_FILL_NS 1000 a
 * decoded frame), while the erase guard asks the rings for 50 ms. As the
 * copy's last audio page goes in, the 4x tracks are cut (their rings hold
 * only the cut's prime, so the header's erase starts as they reach the
 * guard): before, a 4x ring ran dry after every copy. Now through the
 * header write's steps (a page per mlr_io_task call). No underrun; the
 * copy's header and audio must match track 1's. */
static uint32_t copy_last_page;
static int copy_cut_col;
static void copy_prog_hook(uint32_t off)
{
	if (off != copy_last_page) return;
	mlr_cut(1, copy_cut_col);
	mlr_cut(3, (copy_cut_col + 7) & 15);
}

static int scenario_copyhdr(const int16_t *in, long n)
{
	record_others(in, n);
	erase_ns = 1000ull * (getenv("SIM_ERASE_US") ? (uint64_t)atol(getenv("SIM_ERASE_US")) : 45000u);
	prog_ns = 1000ull * (getenv("SIM_PROG_US") ? (uint64_t)atol(getenv("SIM_PROG_US")) : 700u);
	loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 150u);
	fill_ns = getenv("SIM_FILL_NS") ? (uint64_t)atol(getenv("SIM_FILL_NS")) : 1000u;
	mlr_sim_fill_hook = timed_fill_hook;
	int bad = 0, dry = 0;
	for (int trial = 0; trial < 4 && !bad; trial++) {
		mlr_clear_track(4);
		mlr_stop_track(5);
		while (mlr_flushing) play_tick();
		for (int t = 0; t < 4; t++) {
			mlr_set_speed_frac(t, t == 1 || t == 3 ? 1024 : t == 2 ? 128 : 256);
			mlr_cut(t, (t * 5 + trial * 3) & 15);
		}
		for (int i = 0; i < MLR_SAMPLE_RATE_HZ / 2; i++) play_tick();
		uint32_t last[6];
		memcpy(last, mlr_sim_pcm_underruns, sizeof last);
		copy_last_page = MLR_TRACK_OFFSET(4) + MLR_HEADER_SIZE +
		                 ((mlr_tracks[0].length_bytes - 1u) & ~(uint32_t)(MLR_PAGE_SIZE - 1u));
		copy_cut_col = (trial * 5 + 2) & 15;
		prog_hook = copy_prog_hook;
		if (mlr_copy_track_mask(0, 1u << 4) != (1u << 4)) { printf("copy %d refused\n", trial + 1); bad = 1; break; }
		long k = 0, after = MLR_SAMPLE_RATE_HZ * 3 / 10;
		while (after && k < MLR_SAMPLE_RATE_HZ * 20) {
			if (!mlr_flushing) after--;
			play_tick();
			k++;
		}
		prog_hook = NULL;
		int u = new_underruns(last, "copyhdr", k);
		dry += u;
		const mlr_track_header_t *h0 = (const mlr_track_header_t *)&sim_flash[MLR_TRACK_OFFSET(0)];
		const mlr_track_header_t *h4 = (const mlr_track_header_t *)&sim_flash[MLR_TRACK_OFFSET(4)];
		bool same = h4->magic == MLR_MAGIC && h4->sample_count == h0->sample_count &&
		            h4->num_keyframes == h0->num_keyframes &&
		            !memcmp(h4->keyframes, h0->keyframes, h0->num_keyframes * sizeof h0->keyframes[0]) &&
		            !memcmp(&sim_flash[MLR_TRACK_OFFSET(4) + MLR_HEADER_SIZE], &sim_flash[MLR_TRACK_OFFSET(0) + MLR_HEADER_SIZE],
		                    h0->adpcm_bytes) &&
		            mlr_tracks[4].has_content && mlr_tracks[4].length_samples == mlr_tracks[0].length_samples;
		bool ok = !u && !after && same;
		printf("%s copy %d: %.0f ms, header and audio %s\n", ok ? "ok  " : "FAIL", trial + 1,
		       k * 1000.0 / MLR_SAMPLE_RATE_HZ, same ? "as track 1's" : "DIFFER");
		bad |= !ok;
	}
	mlr_sim_fill_hook = NULL;
	printf("%d copies ran a ring dry\n%s\n", dry, bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* seekrace: a cut that comes in while core 1 hands the one before it over
 * (on the card core 0 runs on meanwhile). Track 1 plays at 4x; a cut, then,
 * 64 frames into that cut's prime fill (mlr_sim_fill_hook), another one.
 * The first must not be handed over: its prime was cut short, so it would
 * play the few frames it got and run dry until core 1 serves the second.
 * The second must land. Ten times, core 1 taking SIM_FILL_NS a decoded
 * frame (1000 unless set) and its loop outside mlr_io_task SIM_LOOP_US
 * (2 ms unless set). */
static int race_armed, race_col, race_fired;
static void race_hook(int t, uint32_t i)
{
	if (t != 0 || !race_armed || i != 64) return;
	race_armed = 0;
	race_fired++;
	mlr_cut(0, race_col);
}

static int scenario_race(void)
{
	fill_ns = getenv("SIM_FILL_NS") ? (uint64_t)atol(getenv("SIM_FILL_NS")) : 1000u;
	loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 2000u);
	mlr_sim_fill_hook = timed_fill_hook;
	mlr_set_speed_frac(0, 1024);
	mlr_cut(0, 0);
	for (int k = 0; k < MLR_SAMPLE_RATE_HZ / 4; k++) play_tick();
	fill_also = race_hook;
	uint32_t last[6];
	memcpy(last, mlr_sim_pcm_underruns, sizeof last);
	int bad = 0, off = 0;
	uint32_t len = mlr_tracks[0].length_samples;
	for (int round = 0; round < 10; round++) {
		race_col = (round * 7 + 3) % 16;
		race_armed = 1;
		mlr_cut(0, (round * 5 + 11) % 16);
		long k;
		for (k = 0; k < (long)MLR_SAMPLE_RATE_HZ / 10; k++) {
			play_tick();
			bad |= new_underruns(last, "race", k);
		}
		/* about 100 ms at 4x after the second cut's place */
		uint32_t want = ((uint32_t)race_col * len / 16u + 4u * (uint32_t)k) % len;
		uint32_t ph = mlr_tracks[0].playhead;
		uint32_t d = ph > want ? ph - want : want - ph;
		if (d > len / 2) d = len - d;
		if (d > (uint32_t)MLR_SAMPLE_RATE_HZ / 10u) {  /* the second cut lost, or the first one landed after it */
			printf("round %d: playhead %u, the second cut's place %u\n", round, ph, want);
			off++;
			bad = 1;
		}
	}
	fill_also = NULL;
	mlr_sim_fill_hook = NULL;
	if (race_fired != 10) bad = 1;
	printf("%d races, %d landed elsewhere\n%s\n", race_fired, off, bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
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
 * Prints the wraps faded so on stdout.
 * seamcuts: short loops (columns 8-9, 3-4) at each speed, both directions,
 * cut (to the loop's last column) each time the old place comes within k
 * output frames of its seam, k sweeping 100-249 from cut to cut, with core
 * 1 slow to come back (SIM_LOOP_US 1.5 ms outside mlr_io_task, SIM_FILL_NS
 * 1000 a decoded frame), so the old place crosses its seam inside some of
 * the cuts' crossfades (counted on stdout: seam crossfades).
 * wrapsfade: the same as wraps with no wrap preview at all (core 1 never
 * gets to one), so every wrap fades out to the seam and back in, whatever
 * core 1's timing; more speeds (0.75x, 0.3125x), 1.2 s each. At a slow
 * reverse speed the wrap lands several output frames after the fade-out
 * has ended (the frames from the seam's last frame towards the next one):
 * no full fade-out may restart there. */
#define WRAPS_LATE_MS 200u
/* revxfade: a direction change asked for during a cut's crossfade lands
 * where playback is once the crossfade has handed over (the cut's place),
 * not where the old place was when it was asked for. Track 1, no loop, at
 * 1x, 2x, 1/2x and 1.5x, each way: cut to column 12 (or 4 in reverse), the
 * direction flipped halfway through the crossfade, then 0.1 s: the
 * playhead must be within 0.15 s (at the speed) of the cut's place. Then
 * the same with the direction flipped right after the cut, before core 1
 * has served it: the cut keeps its place. Then, at 1x, the direction
 * flipped and flipped back before core 1 serves the first change: the
 * track must play on in its first direction; a cut asked for with a
 * change pending lands in the tapped column as the new direction plays it;
 * a cut that starts a stopped track, then a change before core 1 has
 * primed it: the track starts, in the new direction, at the cut's place. */
static int scenario_revxfade(void)
{
	static const uint16_t speeds[] = { 256, 512, 128, 384 };
	mlr_track_t *tr = &mlr_tracks[0];
	uint32_t len = tr->length_samples;
	int bad = 0;
	for (int at_once = 0; at_once < 2; at_once++)
	for (int rev = 0; rev < 2; rev++)
		for (size_t s = 0; s < sizeof speeds / sizeof speeds[0]; s++) {
			mlr_set_speed_frac_nondeclick(0, speeds[s]);
			mlr_set_reverse(0, rev != 0);
			int from = rev ? 13 : 2, to = rev ? 4 : 12;
			mlr_cut(0, from);
			for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 5; i++) play_tick();
			uint32_t old_ph = tr->playhead;
			mlr_cut(0, to);
			uint32_t cut_at = (uint32_t)to * len / MLR_GRID_COLS + (rev ? len / MLR_GRID_COLS - 1u : 0u);
			int waited = 0;
			while (!at_once && !(tr->seek_xfade_active && tr->seek_xfade_pos >= MLR_SEEK_PREVIEW_SAMPLES / 2) &&
			       waited < 4000) {
				play_tick(); waited++;
			}
			bool in_xfade = at_once ? tr->fill_seek_pending : tr->seek_xfade_active;
			uint32_t asked_ph = tr->playhead;
			mlr_set_reverse(0, rev == 0);
			for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 10; i++) play_tick();
			uint32_t ph = tr->playhead;
			uint32_t lim = (uint32_t)((uint64_t)MLR_SAMPLE_RATE_HZ * 15u / 100u * speeds[s] >> 8);
			uint32_t dist = ph > cut_at ? ph - cut_at : cut_at - ph;
			bool ok = in_xfade && dist <= lim && tr->reverse == (rev == 0) && !tr->fill_seek_pending;
			printf("%s %.3fx %s: cut from %u to %u, flipped at %u (%s), now %u %s, %u from the cut's place (limit %u)\n",
			       ok ? "ok  " : "FAIL", speeds[s] / 256.0, rev ? "rev" : "fwd", old_ph, cut_at, asked_ph,
			       at_once ? (in_xfade ? "cut pending" : "cut served") : in_xfade ? "in the crossfade" : "no crossfade",
			       ph, tr->reverse ? "rev" : "fwd", dist, lim);
			bad |= !ok;
		}
	/* flipped and flipped back before core 1 serves the first change */
	for (int rev = 0; rev < 2; rev++) {
		mlr_set_speed_frac_nondeclick(0, 256);
		mlr_set_reverse(0, rev != 0);
		mlr_cut(0, 8);
		for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 5; i++) play_tick();
		uint32_t ph0 = tr->playhead;
		mlr_set_reverse(0, rev == 0);
		mlr_set_reverse(0, rev != 0);
		for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 10; i++) play_tick();
		uint32_t ph = tr->playhead;
		bool moved_on = rev ? ph < ph0 : ph > ph0;
		bool ok = tr->reverse == (rev != 0) && mlr_get_reverse(0) == (rev != 0) && moved_on && !tr->fill_seek_pending;
		printf("%s flip and flip back, %s: playhead %u, then %u, now %s\n", ok ? "ok  " : "FAIL",
		       rev ? "rev" : "fwd", ph0, ph, tr->reverse ? "rev" : "fwd");
		bad |= !ok;
	}
	/* a cut with a direction change pending: reversed, at the column's
	 * end, so 50 ms on (a quarter of a column) the playhead is still in it */
	uint32_t col_len = len / MLR_GRID_COLS;
	for (int rev = 0; rev < 2; rev++) {
		mlr_set_speed_frac_nondeclick(0, 256);
		mlr_set_reverse(0, rev != 0);
		mlr_cut(0, 2);
		for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 5; i++) play_tick();
		mlr_set_reverse(0, rev == 0);
		mlr_cut(0, 9);
		for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 20; i++) play_tick();
		uint32_t ph = tr->playhead;
		bool ok = tr->reverse == (rev == 0) && ph / col_len == 9u;
		printf("%s cut to column 10 with a change to %s pending: playhead %u, column %u, now %s\n", ok ? "ok  " : "FAIL",
		       rev ? "fwd" : "rev", ph, ph / col_len + 1u, tr->reverse ? "rev" : "fwd");
		bad |= !ok;
	}
	/* a cut that starts a stopped track, then a direction change before
	 * core 1 has primed it */
	for (int rev = 0; rev < 2; rev++) {
		mlr_set_reverse(0, rev != 0);
		mlr_stop_track(0);
		for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 10; i++) play_tick();
		bool stopped = !tr->playing;
		mlr_cut(0, 6);
		mlr_set_reverse(0, rev == 0);
		for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 10; i++) play_tick();
		uint32_t at = rev ? 7u * len / MLR_GRID_COLS - 1u : 6u * len / MLR_GRID_COLS;  /* the cut's place */
		uint32_t d = tr->playhead > at ? tr->playhead - at : at - tr->playhead;
		bool ok = stopped && tr->playing && tr->reverse == (rev == 0) && !tr->fill_seek_pending &&
		          d <= (uint32_t)MLR_SAMPLE_RATE_HZ * 15u / 100u;
		printf("%s start by a cut, then a change to %s: playing %d, playhead %u (%u from the cut's place), now %s\n",
		       ok ? "ok  " : "FAIL", rev ? "fwd" : "rev", tr->playing, tr->playhead, d, tr->reverse ? "rev" : "fwd");
		bad |= !ok;
	}
	printf("underruns %u\n%s\n", mlr_sim_pcm_underruns[0], bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

static int wraps_preview_hold(int t)
{
	(void)t;
	return (time_us_32() / 1000u) % WRAPS_LATE_MS != 0;
}
static int wraps_preview_never(int t)
{
	return t == 0;
}

#define WRAPS_FRAMES (MLR_SAMPLE_RATE_HZ * 6u / 10u)
static int scenario_wraps(FILE *fo, bool seam, bool more_speeds)
{
	static const uint16_t speeds[] = { 256, 512, 1024, 384, 128, 64, 300, 200, 192, 80 };
	size_t nspeeds = more_speeds ? 10u : 8u;
	uint32_t frames = more_speeds ? 2u * WRAPS_FRAMES : WRAPS_FRAMES;  /* a wrap of 8-9 at 0.25x */
	/* { -1, -1 }: no loop, a cut every 2500 frames */
	/* { 3, 3 }: a one-column loop is refused here (two columns at least),
	 * so 8-9 plays on and the speed and direction change without a seek
	 * (the playhead keeps its phase against the step) */
	static const int loops[][2] = { { 8, 9 }, { 3, 3 }, { 0, 15 }, { -1, -1 } };
	static const int seam_loops[][2] = { { 8, 9 }, { 3, 4 } };
	size_t nloops = seam ? sizeof seam_loops / sizeof seam_loops[0] : sizeof loops / sizeof loops[0];
	mlr_set_lpf_pos(0, (uint32_t)MLR_LPF_OPEN << 20);
	bool dbg = getenv("WRAPS_DBG") != NULL;  /* jumps and crossfades on stderr */
	mlr_track_t *tr = &mlr_tracks[0];
	long at = 0;
	uint32_t k = 100, seam_xfades = 0, cuts = 0;
	for (size_t l = 0; l < nloops; l++)
		for (int rev = 0; rev < 2; rev++)
			for (size_t s = 0; s < nspeeds; s++) {
				int a = seam ? seam_loops[l][0] : loops[l][0], b = seam ? seam_loops[l][1] : loops[l][1];
				mlr_set_speed_frac_nondeclick(0, speeds[s]);
				mlr_set_reverse(0, rev != 0);
				if (a < 0 || (a == 0 && b == 15)) mlr_clear_loop(0);
				else mlr_set_loop(0, a, b);
				fprintf(stderr, "cond %ld %u %d %d %d\n", at, speeds[s], rev, a, b);
				uint32_t cool = 0;
				bool was_xfade = false, xfade_seam = false;
				uint32_t ph_x = tr->playhead;
				for (uint32_t i = 0; i < frames; i++, at++) {
					if (!seam && a < 0 && i % 2500u == 1250u) mlr_cut(0, (int)((i / 2500u) * 7u % 16u));
					if (seam) {
						/* output frames before the old place reaches its seam */
						uint32_t ws = tr->loop_start_sample, we = tr->loop_end_sample, ph = tr->playhead;
						uint32_t d = rev ? (ph > ws ? ph - ws : 0u) : (ph < we ? we - ph : 0u);
						uint32_t left = (d << 8) / speeds[s];
						if (cool) cool--;
						else if (i > 2000u && tr->loop_active && !tr->fill_seek_pending &&
						         !tr->seek_handoff_pending && left <= k) {
							mlr_cut(0, b);
							cuts++;
							k = 100u + (k - 100u + 7u) % 150u;
							cool = 1500u;
						}
						/* a cut's crossfade during which the old place wrapped */
						bool x = tr->seek_xfade_active;
						if (x && !was_xfade) { xfade_seam = false; ph_x = tr->playhead; }
						if (x && (rev ? tr->playhead > ph_x : tr->playhead < ph_x)) xfade_seam = true;
						if (x) ph_x = tr->playhead;
						if (!x && was_xfade && xfade_seam) seam_xfades++;
						was_xfade = x;
					}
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
	printf("wrap fades %u, underruns %u", mlr_sim_wrap_fades, mlr_sim_pcm_underruns[0]);
	if (seam) printf(", cuts %u, seam crossfades %u", cuts, seam_xfades);
	printf("\n");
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

	if (!strcmp(scenario, "seekrace")) return scenario_race();
	if (!strcmp(scenario, "seekrush")) return scenario_rush(in, n);
	if (!strcmp(scenario, "replayrush")) return scenario_replay(in, n);
	if (!strcmp(scenario, "odrush")) return scenario_odrush(in, n);
	if (!strcmp(scenario, "odhdr")) return scenario_odhdr(in, n);
	if (!strcmp(scenario, "copyhdr")) return scenario_copyhdr(in, n);
	if (!strcmp(scenario, "wrapslate")) mlr_sim_preview_hold = wraps_preview_hold;
	if (!strcmp(scenario, "wraps") || !strcmp(scenario, "wrapslate")) return scenario_wraps(fo, false, false);
	if (!strcmp(scenario, "wrapsfade")) {
		mlr_sim_preview_hold = wraps_preview_never;
		return scenario_wraps(fo, false, true);
	}
	if (!strcmp(scenario, "revxfade")) return scenario_revxfade();
	if (!strcmp(scenario, "seamcuts")) {
		fill_ns = getenv("SIM_FILL_NS") ? (uint64_t)atol(getenv("SIM_FILL_NS")) : 1000u;
		loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 1500u);
		mlr_sim_fill_hook = timed_fill_hook;
		return scenario_wraps(fo, true, false);
	}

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
