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
 * hold (the input rounded to 12 bits, or that plus the overdub passes) and
 * prints the counters; the exit status is 3 if anything is off.
 *
 * The stereo* scenarios record a stereo take: L = the input, R = the input
 * 37 samples later, inverted (stereo_r), so each channel is checked on its
 * own. stereolat runs core 1 with flash latency (each page program and
 * sector erase blocks it for a time drawn from the chip's range,
 * sim_timing.h, or SIM_PROG_US / SIM_ERASE_US if set; each refill and
 * blank check for its flash reads), to see the take's 96 KB/s keep up
 * (page drops 0). SIM_READ_NS sets a refill's read time per byte, SIM_LOOP_US
 * what core 1's loop takes outside mlr_io_task.
 *
 * Overdub: overdub and stereood record two passes, then stop (one every
 * loop, stereo too). The *lat ones do it with flash latency (with
 * MLR_ERASE_SUSPEND 1 the background erase runs in 2 ms slices of a
 * 50-58 ms 4 KB / 150-175 ms 32 KB / 230-245 ms 64 KB erase, sim_timing.h,
 * each resume after a 3-14 us suspend), the *worst ones with slow page
 * programs (2.5 ms mono; 1.2 ms stereo, 1.5x the card's slowest: at
 * 2.5 ms 375 pages a second leave no time for the erase), od4x with tracks 2-6 playing stereo takes at 4x, the
 * *short ones on a 2 s track (the shortest that takes an overdub). The
 * passes must land one by one (lands = passes + junctions).
 *
 * Every loop is a pass: from the first pass on, each wrap of the track
 * must end one (passes = wraps, no skipped wrap). The *long ones record
 * eight passes with flash latency, the *now ones start the overdub right
 * after the take's flush, its old slot (the next spare) not yet erased.
 *
 * odjump, stereoodjump: four passes while a 1x mono track jumps to 4x at
 * the start of a flash block, four times (see the scenario).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hardware/flash.h"
#include "pico/time.h"
#include "mlr.h"
#include "sim_counters.h"

uint8_t sim_flash[SIM_FLASH_BYTES];
static uint64_t sim_us_x1000;  /* simulated time, ns */

uint32_t mlr_sim_pcm_underruns[6];
void (*mlr_sim_fill_hook)(int t, uint32_t i);
int (*mlr_sim_preview_hold)(int t);
uint32_t mlr_sim_seek_waits[6], mlr_sim_seek_wait_episodes, mlr_sim_seek_wait_max, mlr_sim_seek_wait_run[6];
uint32_t mlr_sim_rec_page_drops;
uint32_t mlr_sim_seek_yields, mlr_sim_wrap_fades;
uint32_t mlr_sim_erase_forced;
uint32_t mlr_sim_takes_behind;
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;
uint32_t mlr_sim_overdub_skips, mlr_sim_overdub_erase_waits, mlr_sim_overdub_lands;
uint32_t mlr_sim_overdub_pds_pages;
uint32_t mlr_sim_flash_last_us;

uint32_t time_us_32(void) { return (uint32_t)(sim_us_x1000 / 1000u); }

#include "sim_timing.h"

/* Flash latency (the *lat scenarios and those after them): 0 = instant;
 * else each erase and program takes the card chip's time (sim_timing.h),
 * or a fixed time (SIM_ERASE_US, SIM_PROG_US; the *worst ones: 2.5 ms
 * page programs). */
static int lat;
static uint64_t prog_ns, erase_ns;  /* fixed times, 0 = drawn from the chip's range */
static uint64_t c1_busy_ns;         /* core 1 blocked in a flash write */
static uint64_t loop_ns;            /* core 1's loop outside mlr_io_task (USB, grid), per call */

static uint64_t read_ns = SIM_READ_NS_PER_BYTE;  /* SIM_READ_NS: a slower refill */
static int conc;  /* replayrush: core 0 runs on while core 1 reads a ring fill (conc_hook) */
void mlr_sim_xip_read(uint32_t bytes) { if (lat && !conc) c1_busy_ns += (uint64_t)bytes * read_ns; }
void mlr_sim_xip_scan(uint32_t bytes) { if (lat) c1_busy_ns += (uint64_t)bytes * SIM_SCAN_NS_PER_BYTE; }

#if MLR_ERASE_SUSPEND
#include "flash_sus.h"
#define SUS_IN_FLIGHT() (flash_sus_state() != FLASH_SUS_IDLE)
/* (a page program in an erase suspend: sim_flash_sus.h, flash_sus_program_page) */
static int sim_sus_pds;
#else
#define SUS_IN_FLIGHT() 0
static int sim_sus_pds;
#endif

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad erase %u %zu\n", off, count); exit(2);
	}
	if (SUS_IN_FLIGHT()) { fprintf(stderr, "erase %u with a background erase in flight\n", off); exit(2); }
	memset(&sim_flash[off], 0xFF, count);
	uint64_t ns = !lat ? 0 : erase_ns ? erase_ns * (count / FLASH_SECTOR_SIZE)
	                                  : 1000ull * sim_t_erase_us((uint32_t)count);
	c1_busy_ns += ns;
	mlr_sim_flash_last_us = (uint32_t)(ns / 1000u);
}

static void hdr_prog_note(uint32_t off);
void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	hdr_prog_note(off);
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad program %u %zu\n", off, count); exit(2);
	}
	if (SUS_IN_FLIGHT() && !sim_sus_pds) { fprintf(stderr, "program %u with a background erase in flight\n", off); exit(2); }
	for (size_t i = 0; i < count; i++) sim_flash[off + i] &= data[i];  /* program clears bits only */
	uint64_t ns = !lat ? 0 : prog_ns ? prog_ns * (count / FLASH_PAGE_SIZE)
	                                 : 1000ull * sim_t_prog_us((uint32_t)count);
	c1_busy_ns += ns;
	mlr_sim_flash_last_us = (uint32_t)(ns / 1000u);
}

#if MLR_ERASE_SUSPEND
#define SUS_FAIL(kind, ...) do { fprintf(stderr, kind ": " __VA_ARGS__); fprintf(stderr, "\n"); exit(2); } while (0)
#define SUS_CUT() 0
#define SUS_TEAR(off, len) do { (void)(off); (void)(len); } while (0)
#define SUS_UNWIND() do { } while (0)
#define SUS_WROTE() do { } while (0)
#define SUS_LAT lat
#define SUS_BUSY(ns) (c1_busy_ns += (ns))
#define SUS_AREA_LO MLR_SCENE_OFFSET
#define SUS_AREA_HI MLR_SLOT_OFFSET(MLR_NUM_SLOTS)
#include "sim_flash_sus.h"
#endif

extern volatile bool mlr_flushing;
extern volatile bool mlr_pan_enabled;

/* main.cpp's hook for pattern playback (CV and pulse outputs): nothing here */
void mlr_event_playback_hook(const mlr_event_t *e) { (void)e; }

static int io_per_sample = 4;

/* odjump: track 2 to 4x when core 1 starts a flash block this long (a
 * plain erase; with the background erase, a slice or a run of them), back
 * to 1x JUMP_BACK_MS later, then not again for JUMP_REST_MS (its ring at
 * 1x drains to where the refill left it). */
#define JUMPS          4u
#define JUMP_BACK_MS   200u
#define JUMP_REST_MS   450u
#if MLR_ERASE_SUSPEND
#define JUMP_BUSY_NS   2000000ull
#else
#define JUMP_BUSY_NS   40000000ull
#endif

/* A cut whose old audio would run out before core 1 hands it over fades
 * out and waits silent (mlr.c seek_wait_check): allowed, up to this long
 * (the V-fade's bottom; longer is a gap you hear). */
#define SEEK_WAIT_MAX_MS 20u
static int seek_wait_report(void)
{
	uint32_t f = 0;
	for (int t = 0; t < 6; t++) f += mlr_sim_seek_waits[t];
	printf(", seek waits %u (%u frames, longest %u)", mlr_sim_seek_wait_episodes, f, mlr_sim_seek_wait_max);
	return mlr_sim_seek_wait_max > SEEK_WAIT_MAX_MS * MLR_SAMPLE_RATE_HZ / 1000u;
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

static void settle(int samples)
{
	for (int i = 0; i < samples; i++) tick();
}

/* What overdub writes for one stored sample: mlr.c's od_step, then 12-bit
 * rounding (pcm12_from16). */
static int16_t od_mix(int16_t old, int16_t in12)
{
	int32_t v = ((old * (int32_t)mlr_dub_q8) >> 8) + ((int32_t)in12 << 4);
	if (v >  (2047 << 4)) v =  (2047 << 4);
	if (v < -(2048 << 4)) v = -(2048 << 4);
	return (int16_t)((int32_t)(pcm12_from16(v) << 20) >> 16);
}

/* Overdub input for stored sample p: a 330 Hz tone, 12-bit scale. */
static int16_t od_in(long p)
{
	static const int16_t tri[16] = { 0, 600, 1120, 1480, 1600, 1480, 1120, 600,
	                                 0, -600, -1120, -1480, -1600, -1480, -1120, -600 };
	return tri[(p * 16 * 330 / (long)MLR_SAMPLE_RATE_HZ) & 15];
}

/* R of a stereo overdub: the tone, inverted and a little later. */
static int16_t od_in_r(long p) { return (int16_t)-od_in(p + 5); }

/* R of a stereo take: the input 37 samples later, inverted. */
static int16_t stereo_r(const int16_t *in, long i)
{
	int16_t v = i >= 37 ? in[i - 37] : 0;
	return v == -32768 ? (int16_t)32767 : (int16_t)-v;
}

static int16_t q12(int16_t x) { return (int16_t)((int32_t)(pcm12_from16(x) << 20) >> 16); }

/* takes, stereotakes: takes back to back, like the card test's flash
 * stage. The slots other than track 1's hold old data first (the take
 * length each, no header: earlier sessions' audio), and the card boots
 * again. Then tracks 2-6, two rounds: a take (6.2 s, or what the 2 MB
 * slot holds), the record stop, and TAKE_GAP_MS later the next record
 * start, tried every sample until the engine takes it (it may write behind
 * the spare's erase: mlr.c take_admit). That wait must stay under
 * TAKE_WAIT_MS (mono). A stereo take writes faster than a 4 KB erase
 * clears (~60 KB/s in the background, less with five tracks playing and
 * its own pages programmed), so it waits until most of the old take is
 * erased (64 KB blocks, ~230 KB/s): TAKE_WAIT_STEREO_MS; with plain 4 KB
 * erases for nearly all of it: TAKE_WAIT_PLAIN_STEREO_MS. Every landed
 * take plays on at 1x; no underrun, no page drop, and each take's audio
 * must be in flash as recorded. */
#define TAKE_GAP_MS  500u
#define TAKE_WAIT_MS 2000u
#define TAKE_WAIT_STEREO_MS 3000u
#define TAKE_WAIT_PLAIN_STEREO_MS 9000u
/* mlr_take_soon to mlr_take_ready: the erase block in flight (64 KB:
 * ~290 ms on the card, as the sim times it less) */
#define TAKE_SOON_MS 400u
static int scenario_takes(const char *scenario, const int16_t *in, long n, uint32_t ch)
{
	(void)scenario;
	long len = (long)MLR_SAMPLE_RATE_HZ * 62 / 10;
	if (len > (long)mlr_max_frames(ch) * 9 / 10) len = (long)mlr_max_frames(ch) * 9 / 10;
	uint32_t old = MLR_HEADER_SIZE + mlr_audio_bytes((uint32_t)len, ch);
	for (int s = 0; s < MLR_NUM_SLOTS; s++)
		if (s != mlr_slot_of[0]) memset(&sim_flash[MLR_SLOT_OFFSET(s) + MLR_HEADER_SIZE], 0x55, old - MLR_HEADER_SIZE);
	mlr_init();
	uint64_t t0 = sim_us_x1000;
	while (!mlr_spare_ready()) tick();
	printf("boot: spare ready after %u ms\n", (unsigned)((sim_us_x1000 - t0) / 1000000u));
	uint32_t wait_max = 0, waits = 0, soon_max = 0;
	int bad = 0;
	for (int round = 0; round < 2; round++) {
		for (int t = 1; t < 6; t++) {
			uint64_t w0 = sim_us_x1000, s0 = 0;
			long k = 0;
			while (mlr_rec_track != t) {
				if (sim_us_x1000 - w0 > 60000000000ull) { printf("take on track %d never started\n", t + 1); return 3; }
				if (!s0 && !mlr_flushing && mlr_take_soon(ch)) s0 = sim_us_x1000;
				if (s0 && !mlr_take_soon(ch)) { printf("track %d: mlr_take_soon went false again\n", t + 1); bad = 1; }
				if (!mlr_flushing) mlr_start_record_ch(t, ch);
				if (mlr_rec_track == t) break;
				int16_t r;
				(void)mlr_play_mix_dual(&r);
				tick();
			}
			uint32_t w = (uint32_t)((sim_us_x1000 - w0) / 1000000u);
			if (w > wait_max) wait_max = w;
			waits += w;
			uint32_t ws = s0 ? (uint32_t)((sim_us_x1000 - s0) / 1000000u) : 0u;
			if (ws > soon_max) soon_max = ws;
			if (ws > TAKE_SOON_MS) bad = 1;
			printf("round %d track %d: started after %u ms (%u after mlr_take_soon)\n", round + 1, t + 1, w, ws);
			if (w > (ch == 1u ? TAKE_WAIT_MS : MLR_ERASE_SUSPEND ? TAKE_WAIT_STEREO_MS : TAKE_WAIT_PLAIN_STEREO_MS)) bad = 1;
			long gap = (long)MLR_SAMPLE_RATE_HZ * TAKE_GAP_MS / 1000;
			for (k = 0; k < len + gap; k++) {
				if (k < len) {
					long q = (k + t * 977) % n;
					if (ch > 1u) mlr_record_frame16(in[q], stereo_r(in, q));
					else mlr_record_sample16(in[q]);
				} else if (k == len) {
					mlr_stop_record();
				}
				int16_t r;
				(void)mlr_play_mix_dual(&r);
				tick();
			}
		}
	}
	while (mlr_flushing) tick();
	/* each track holds its take */
	long mism = 0;
	for (int t = 1; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (tr->length_samples != (uint32_t)len || tr->channels != ch) {
			printf("track %d: %u frames, %u channels\n", t + 1, tr->length_samples, tr->channels);
			bad = 1;
			continue;
		}
		const uint8_t *audio = &sim_flash[mlr_track_flash_offset(t) + MLR_HEADER_SIZE];
		for (long f = 0; f < len; f++) {
			long q = (f + t * 977) % n;
			if (pcm12_at(audio, (uint32_t)(f * ch)) != q12(in[q])) mism++;
			if (ch > 1u && pcm12_at(audio, (uint32_t)(f * ch + 1)) != q12(stereo_r(in, q))) mism++;
		}
	}
	uint32_t ur = 0;
	for (int t = 0; t < 6; t++) ur += mlr_sim_pcm_underruns[t];
	if (mism || ur || mlr_sim_rec_page_drops) bad = 1;
	printf("takes of %ld %s frames: start wait max %u ms (after mlr_take_soon %u), total %u ms (%u behind the erase); "
	       "%ld mismatches, underruns %u, page drops %u", len, ch > 1u ? "stereo" : "mono", wait_max, soon_max, waits,
	       mlr_sim_takes_behind,
	       mism, ur, mlr_sim_rec_page_drops);
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* recalls, stereorecalls: what failed on the card's second monkey run. All
 * six tracks hold takes; then, every 50-500 ms, a recall: for each track
 * in turn its speed, direction, pan, filter, volume, loop (or none) and a
 * cut (or a stop), one change per sample, the way mlr_recall_task applies
 * a recall's events. Every 10th recall a scene save, every 15th a header
 * rewrite, about every 30th a 1.5 s take on track 6 (once the engine takes
 * it; left out of the recalls while it records; its old slot is erased
 * meanwhile). Core 1 reads a
 * refill at SIM_READ_SLOW_NS_PER_BYTE (the second card run: 9 KB took up
 * to 2.8 ms with the background erase running). No underrun allowed. */
static uint32_t rcl_rng = 1;
static uint32_t rcl_rand(uint32_t n)
{
	rcl_rng = rcl_rng * 1664525u + 1013904223u;
	return (rcl_rng >> 8) % n;
}

static const int16_t *rcl_in;
static long rcl_n, rcl_k;

static void play_tick(void)
{
	if (mlr_rec_track == 5) {
		long q = rcl_k++ % rcl_n;
		if (mlr_tracks[5].channels > 1u) mlr_record_frame16(rcl_in[q], stereo_r(rcl_in, q));
		else mlr_record_sample16(rcl_in[q]);
	}
	int16_t r;
	(void)mlr_play_mix_dual(&r);
	tick();
}

static int scenario_recalls(const int16_t *in, long n, uint32_t ch)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 1u;
	int rounds = getenv("SIM_ROUNDS") ? atoi(getenv("SIM_ROUNDS")) : 300;
	if (!getenv("SIM_READ_NS")) read_ns = SIM_READ_SLOW_NS_PER_BYTE;
	rcl_in = in;
	rcl_n = n;
	uint32_t last[6] = { 0 };
	long rec_until = -1, takes = 0, now = 0;
	int bad = 0;
	for (int round = 0; round < rounds && !bad; round++) {
		if (round % 10 == 9) mlr_scene_save_start();
		if (round % 15 == 14) {
			int t = (int)rcl_rand(5);
			mlr_set_recorded_channel(t, (uint8_t)rcl_rand(3));
			mlr_rewrite_track_header(t);
		}
		if (round >= 30 * (takes + 1) - 1 && mlr_rec_track < 0 && !mlr_flushing && mlr_take_ready(ch)) {
			rcl_k = 0;
			mlr_start_record_ch(5, ch);
			rec_until = now + (long)MLR_SAMPLE_RATE_HZ * 3 / 2;
			takes++;
		}
		for (int t = 0; t < 6; t++) {
			if (t == mlr_rec_track) continue;
			int a = (int)rcl_rand(16), b = (int)rcl_rand(16);
			bool loop = rcl_rand(2) && a != b, stop = rcl_rand(5) == 0;
			mlr_set_speed(t, (int)rcl_rand(7) - 3);  play_tick();
			mlr_set_reverse(t, rcl_rand(2));         play_tick();
			mlr_set_pan(t, (int)rcl_rand(15) - 7);   play_tick();
			mlr_set_lpf(t, (int)rcl_rand(8));        play_tick();
			mlr_set_volume(t, (int)rcl_rand(3));     play_tick();
			if (loop) mlr_set_loop(t, a, b);
			else mlr_clear_loop(t);
			play_tick();
			if (stop) mlr_stop_track(t);
			else mlr_cut(t, (int)rcl_rand(16));
			play_tick();
			now += 7;
		}
		long wait = (long)MLR_SAMPLE_RATE_HZ * (50 + (long)rcl_rand(450)) / 1000;
		for (long k = 0; k < wait; k++, now++) {
			if (mlr_rec_track == 5 && now >= rec_until) mlr_stop_record();
			play_tick();
			for (int t = 0; t < 6; t++) {
				if (mlr_sim_pcm_underruns[t] == last[t]) continue;
				const mlr_track_t *tr = &mlr_tracks[t];
				printf("round %d +%ld: track %d underruns +%u (ph %u len %u spd %u rev %d loop %d ring %u..%u "
				       "seek %d hand %d xf %d stop %d ch %u)\n", round, k, t + 1,
				       mlr_sim_pcm_underruns[t] - last[t], tr->playhead, tr->length_samples, tr->speed_frac,
				       tr->reverse, tr->loop_active, tr->pcm.r, tr->pcm.w, tr->fill_seek_pending,
				       tr->seek_handoff_pending, tr->seek_xfade_active, tr->stop_pending, tr->channels);
				last[t] = mlr_sim_pcm_underruns[t];
				bad = 1;
			}
		}
	}
	if (!takes || mlr_sim_rec_page_drops) bad = 1;
	printf("%d recalls, %ld takes, page drops %u", rounds, takes, mlr_sim_rec_page_drops);
	if (seek_wait_report()) bad = 1;
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}


/* Underruns since the last call: print them (scenario, step) and say so. */
static int new_underruns(uint32_t *last, const char *what, long step)
{
	int bad = 0;
	for (int t = 0; t < 6; t++) {
		if (mlr_sim_pcm_underruns[t] == last[t]) continue;
		const mlr_track_t *tr = &mlr_tracks[t];
		printf("%s +%ld: track %d underruns +%u (ph %u len %u spd %u rev %d loop %d ring %u..%u "
		       "seek %d hand %d xf %d stop %d ch %u)\n", what, step, t + 1,
		       mlr_sim_pcm_underruns[t] - last[t], tr->playhead, tr->length_samples, tr->speed_frac,
		       tr->reverse, tr->loop_active, tr->pcm.r, tr->pcm.w, tr->fill_seek_pending,
		       tr->seek_handoff_pending, tr->seek_xfade_active, tr->stop_pending, tr->channels);
		last[t] = mlr_sim_pcm_underruns[t];
		bad = 1;
	}
	return bad;
}

/* seekrush, stereoseekrush: what the card's fourth monkey run failed on (a
 * cut's old audio ran dry before core 1 got to it: underruns with the seek
 * pending). Tracks 1-6 hold takes and play at 4x, 4x reversed, 3/2, 2x
 * reversed, 4x and 3/2; then for 8 s, every 15-60 ms on track 2: a cut, a
 * loop, the loop cleared, a direction change or a speed change (2x, 4x);
 * every 250 ms a cut on another track; at 1 s a 2 s take on track 6 (its
 * old slot erased meanwhile). Core 1 reads a refill at
 * SIM_READ_SLOW_NS_PER_BYTE and its loop outside mlr_io_task takes
 * SIM_LOOP_US (500 us here unless set). No underrun allowed; a cut may
 * fade out and wait silent for core 1 (seek waits), up to SEEK_WAIT_MAX_MS. */
static int scenario_rush(const int16_t *in, long n, uint32_t ch)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 7u;
	if (!getenv("SIM_READ_NS")) read_ns = SIM_READ_SLOW_NS_PER_BYTE;
	if (!getenv("SIM_LOOP_US")) loop_ns = 500000u;
	rcl_in = in;
	rcl_n = n;
	rcl_k = 0;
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
	long rec_at = MLR_SAMPLE_RATE_HZ, rec_end = -1;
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
			if (mlr_rec_track < 0 && !mlr_flushing && mlr_take_ready(ch)) {
				rcl_k = 0;
				mlr_start_record_ch(5, ch);
				rec_end = k + (long)MLR_SAMPLE_RATE_HZ * 2;
				takes++;
			} else {
				rec_at++;
			}
		}
		if (mlr_rec_track == 5 && k >= rec_end) mlr_stop_record();
		play_tick();
		bad |= new_underruns(last, "rush", k);
	}
	if (!takes || mlr_sim_rec_page_drops) bad = 1;
	printf("%d changes on track 2, %d takes, page drops %u", ops, takes, mlr_sim_rec_page_drops);
	if (seek_wait_report()) bad = 1;
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* odrush, stereoodrush: what the card's sixth monkey run failed on (a
 * stereo overdub's page ring overflowed behind the spare's erase while
 * cuts and a loop on the other tracks kept their rings low). Tracks 2-6
 * hold stereo takes and play as the card's did: 4x, 1/2 (looped), 4x
 * reversed, 1/8 and 4x; track 1 takes an overdub, OD_RUSH_PASSES passes
 * (each into the spare, behind its erase), then the record stop.
 * Meanwhile, every 100-400 ms (SIM_GAP_MS, SIM_GAP_RANGE_MS) on one of
 * tracks 2-6: a cut, a loop, the loop cleared or a direction change. Core
 * 1's loop outside mlr_io_task takes SIM_LOOP_US (150 us here unless set).
 * No page drop, overdub overflow, starve or underrun allowed; every pass
 * lands. Before the deadline slices (bg_service) a stereo pass overflowed
 * here (this seed, 11: the sixth pass). Much busier (cuts every 15-40 ms,
 * or a 200 us loop) core 1 is over its budget either way. */
#define OD_RUSH_PASSES 6u
#define OD_RUSH_GAP_MIN_MS   100
#define OD_RUSH_GAP_RANGE_MS 300
#define OD_RUSH_LOOP_US  150u   /* (main: the takes before it too) */
static int scenario_odrush(void)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 11u;
	/* the card's tracks then: 4x, 1/2 (a loop), 4x reversed, 1/8, 4x */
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
	if (!mlr_overdub_start(0)) { fprintf(stderr, "odrush: overdub refused\n"); return 3; }
	long len = (long)mlr_tracks[0].length_samples;
	long total = len * (long)(OD_RUSH_PASSES + 3u), next = 0;
	int bad = 0, ops = 0, stopped = 0;
	long gmin = getenv("SIM_GAP_MS") ? atol(getenv("SIM_GAP_MS")) : OD_RUSH_GAP_MIN_MS;
	long grange = getenv("SIM_GAP_RANGE_MS") ? atol(getenv("SIM_GAP_RANGE_MS")) : OD_RUSH_GAP_RANGE_MS;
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
		uint32_t p = mlr_tracks[0].playhead;
		mlr_od_input = od_in(p);
		mlr_od_input_r = od_in_r(p);
		play_tick();
		bad |= new_underruns(last, "odrush", k);
	}
	while (mlr_flushing) tick();
	if (!stopped || mlr_sim_rec_page_drops || mlr_sim_overdub_overflows || mlr_sim_overdub_starves ||
	    mlr_sim_overdub_junctions || mlr_sim_overdub_commits != 1 ||
	    mlr_sim_overdub_lands != mlr_sim_overdub_passes) bad = 1;
	printf("%d changes on tracks 2-6, overdub passes %u commits %u junctions %u overflows %u starves %u "
	       "lands %u erase waits %u, page drops %u",
	       ops, mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions,
	       mlr_sim_overdub_overflows, mlr_sim_overdub_starves, mlr_sim_overdub_lands,
	       mlr_sim_overdub_erase_waits, mlr_sim_rec_page_drops);
	if (seek_wait_report()) bad = 1;
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* seekrace: a cut that comes in while core 1 hands the one before it over
 * (on the card core 0 runs on meanwhile). Track 1 plays at 4x; a cut, then,
 * 64 frames into that cut's prime fill (mlr_sim_fill_hook), another one.
 * The first must not be handed over: its prime was cut short, so it would
 * play the few frames it got and run dry until core 1 serves the second.
 * The second must land. Ten times, with the latency model on and core 1's
 * loop outside mlr_io_task taking SIM_LOOP_US (2 ms here unless set). */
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
	if (!getenv("SIM_READ_NS")) read_ns = SIM_READ_SLOW_NS_PER_BYTE;
	if (!getenv("SIM_LOOP_US")) loop_ns = 2000000u;  /* core 1 slow to come back, as on the card */
	mlr_set_speed_frac(0, 1024);
	mlr_cut(0, 0);
	settle(MLR_SAMPLE_RATE_HZ / 4);
	mlr_sim_fill_hook = race_hook;
	uint32_t last[6];
	memcpy(last, mlr_sim_pcm_underruns, sizeof last);
	int bad = 0, off = 0;
	uint32_t len = mlr_tracks[0].length_samples;
	for (int round = 0; round < 10 && !bad; round++) {
		race_col = (round * 7 + 3) % 16;
		race_armed = 1;
		mlr_cut(0, (round * 5 + 11) % 16);
		long k;
		for (k = 0; k < (long)MLR_SAMPLE_RATE_HZ / 10; k++) {
			int16_t r;
			(void)mlr_play_mix_dual(&r);
			tick();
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
	mlr_sim_fill_hook = NULL;
	if (race_fired != 10) bad = 1;
	printf("%d races, %d landed elsewhere", race_fired, off);
	if (seek_wait_report()) bad = 1;
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* replayrush, stereoreplayrush: what the card's fifth monkey run failed on.
 * A pattern replayed recalls: bursts of speed, direction, balance, filter,
 * volume, loop and cut events on every track, one a millisecond (the
 * pattern tick), so a cut came in every few ms while core 1 was still
 * priming the one before it. serve_seeks served each at once, before any
 * refill, so core 1 stayed 118 ms in one mlr_io_task call priming cuts and
 * the rings of tracks no cut was pending on ran dry (underruns, none of
 * them seek underruns).
 * The other scenarios run mlr_io_task between two output samples, so a
 * cut never comes in during one. Here core 0 runs on while core 1 reads a
 * ring fill or a cut's prime (conc_hook: frame by frame), as on the card.
 * Six takes play at 4x, 4x reversed, 3/2, 2x reversed, 4x (a loop of
 * columns 1-2) and 1x; then for 8 s, every 40-200 ms a burst of three
 * recalls in a row (126 ms: each track's speed among 1x-4x, direction,
 * balance, filter, volume, loop, cut; track 5 keeps its tiny loop), and
 * every 15-60 ms a cut on track 3. Core 1 reads at 350 ns a byte unless
 * SIM_READ_NS is set (at the card's 300 the sim's calls stay under 50 ms
 * and nothing runs dry; 350 puts core 1 where the card's was) and its loop
 * outside mlr_io_task takes SIM_LOOP_US (2 ms unless set). No underrun
 * allowed, seek waits up to SEEK_WAIT_MAX_MS, and no mlr_io_task call
 * longer than IO_CALL_MAX_MS. */
#define IO_CALL_MAX_MS 40u
static uint64_t conc_ns;  /* core 1's time in this mlr_io_task call core 0 hasn't run yet */
static void (*conc_c0)(void);
static void conc_hook(int t, uint32_t i)
{
	(void)i;
	conc_ns += 3u * mlr_tracks[t].channels * read_ns / 2u;
	uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	while (conc_ns >= dt) {
		conc_ns -= dt;
		conc_c0();
	}
}

static uint64_t conc_io_max_ns, conc_io_ns;
static long conc_io_calls;
/* Core 1 after one output sample: busy, or one mlr_io_task call (core 0
 * running on inside it). */
static void conc_c1(void)
{
	uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	if (c1_busy_ns) { c1_busy_ns = c1_busy_ns > dt ? c1_busy_ns - dt : 0; return; }
	uint64_t t0 = sim_us_x1000;
	conc_ns = 0;
	mlr_io_task();
	uint64_t call = sim_us_x1000 - t0 + conc_ns + c1_busy_ns;  /* + its flash writes */
	if (call > conc_io_max_ns) conc_io_max_ns = call;
	conc_io_ns += call;
	conc_io_calls++;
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

static int scenario_replay(void)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 5u;
	if (!getenv("SIM_READ_NS")) read_ns = 350u;
	if (!getenv("SIM_LOOP_US")) loop_ns = 2000000u;
	long t_start = 0;
	static const uint16_t spd[6] = { 1024, 1024, 384, 512, 1024, 256 };
	for (int t = 0; t < 6; t++) {
		mlr_set_speed_frac(t, spd[t]);
		mlr_set_reverse(t, t == 1 || t == 3);
		mlr_cut(t, (int)rcl_rand(16));
	}
	mlr_set_loop(4, 1, 2);
	conc = 1;
	conc_c0 = rp_c0;
	mlr_sim_fill_hook = conc_hook;
	for (long k = 0; k < (long)MLR_SAMPLE_RATE_HZ / 4; k++) { rp_c0(); conc_c1(); }
	memcpy(rp_last, mlr_sim_pcm_underruns, sizeof rp_last);
	conc_io_max_ns = conc_io_ns = 0;
	t_start = rp_k;
	rp_on = 1;
	rp_next_burst = rp_k;
	rp_next_cut = rp_k + MLR_SAMPLE_RATE_HZ / 100;
	long end = rp_k + (long)MLR_SAMPLE_RATE_HZ * 8;
	while (rp_k < end && !rp_bad) { rp_c0(); conc_c1(); }
	mlr_sim_fill_hook = NULL;
	int bad = rp_bad;
	if (conc_io_max_ns > IO_CALL_MAX_MS * 1000000ull) bad = 1;
	printf("%ld bursts, %ld cuts on track 3, core 1 in mlr_io_task %.0f%%, longest call %.1f ms, seek yields %u",
	       rp_bursts, rp_cuts, 100.0 * conc_io_ns / ((rp_k - t_start) * (1e9 / MLR_SAMPLE_RATE_HZ)),
	       conc_io_max_ns / 1e6, mlr_sim_seek_yields);
	if (seek_wait_report()) bad = 1;
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}


/* wraps: track 1 loops a short stretch (columns a..b), then the whole take,
 * then plays it with a cut every 2500 frames, at each speed, both
 * directions, filter open; out.raw gets the output, checked for clicks by
 * tools/sim/wraps.py. One condition per WRAPS_FRAMES, listed on stderr
 * ("cond <first frame> <speed> <reverse> <a> <b>", a = -1: the cuts).
 * wrapslate: the same with core 1 late to the wrap previews: its loop
 * outside mlr_io_task takes SIM_LOOP_US (5 ms here unless set, the flash
 * latency model on) and it gets to a preview only in the first ms of every
 * WRAPS_LATE_MS (preview_hold). A slower loop all round would underrun the
 * 4x rings first. The preview of a short loop then often isn't ready when
 * the wrap comes, which fades out and in (mlr.c wrap_fade_check) instead
 * of crossfading. Prints the wraps faded so on stdout.
 * seamcuts: short loops (columns 8-9, 3-4, then 3 alone, which keeps 3-4)
 * whose seam isn't on a whole tone cycle, at each speed, both directions,
 * cut (to the loop's last column) each time the old place comes within k
 * output frames of its seam, k sweeping 100-249 from cut to cut, with core
 * 1 slow to come back (SIM_LOOP_US 1.5 ms unless set), so the old place
 * crosses its seam inside some of the cuts' crossfades (counted on stdout:
 * seam crossfades).
 * wrapsfade: the same as wraps with no wrap preview at all (core 1 never
 * gets to one), so every wrap fades out to the seam and back in, whatever
 * core 1's timing; more speeds (0.75x, 0.3125x), 1.2 s each. At a slow reverse speed
 * the wrap lands several output frames after the fade-out has ended (the
 * frames from the seam's last frame towards the next one); it restarted a
 * full fade-out there, a click (0.19 at 0.25x). */
#define WRAPS_LATE_MS 25u

/* stereohdr: header rewrites in place (a metadata change: track 1's
 * recorded lane) while tracks 2-6 play stereo takes at 4x (2x with plain
 * erases: a plain 4 KB erase outlasts a 4x stereo ring), each cut to
 * another column just before, so their rings hold only the cut's prime.
 * HDR_ROUNDS rewrites; each must be in flash and the track playing on
 * 0.3 s later. Page programs take SIM_PROG_US (1200, 1.5x the card chip's
 * slowest, as stereoodworst), a refill reads at SIM_READ_NS (300, the
 * second card run). The header's erase waits until the rings can ride it
 * out; its 16 pages then went back to back with no look at the rings
 * (~19 ms): a ring at 24 ms ran dry behind them (round 20 here; with
 * plain erases round 10). Now a page per mlr_io_task call, each once the
 * rings hold 20 ms. No underrun allowed. Prints the least ring time (ms at
 * its speed) at a header page program (HDR_DBG=1: each). */
#define HDR_ROUNDS 24
static int hdr_watch;
static uint32_t hdr_prog_min_us10 = ~0u, hdr_progs;
static uint32_t ring_min_us10(void)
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
static void hdr_prog_note(uint32_t off)
{
	if (!hdr_watch || off / MLR_SECTOR_SIZE != mlr_track_flash_offset(0) / MLR_SECTOR_SIZE) return;
	uint32_t m = ring_min_us10();
	if (getenv("HDR_DBG")) printf("  hdr program at %.3f ms: least ring %.1f ms\n", sim_us_x1000 / 1e6, m / 10.0);
	if (m < hdr_prog_min_us10) hdr_prog_min_us10 = m;
	hdr_progs++;
}

static int scenario_hdr(void)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 3u;
	uint16_t fast = MLR_ERASE_SUSPEND ? 1024u : 512u;
	for (int t = 1; t < 6; t++) {
		mlr_set_speed_frac(t, fast);
		mlr_cut(t, (int)rcl_rand(16));
	}
	mlr_cut(0, 0);
	settle(MLR_SAMPLE_RATE_HZ / 4);
	uint32_t last[6];
	memcpy(last, mlr_sim_pcm_underruns, sizeof last);
	int bad = 0, done = 0;
	hdr_watch = 1;
	for (int round = 0; round < HDR_ROUNDS && !bad; round++) {
		for (int t = 1; t < 6; t++) mlr_cut(t, (int)rcl_rand(16));
		play_tick();
		uint8_t ch = (uint8_t)(round & 1);
		mlr_set_recorded_channel(0, ch);
		if (!mlr_rewrite_track_header(0)) { printf("round %d: rewrite refused\n", round); bad = 1; break; }
		long k = 0, after = MLR_SAMPLE_RATE_HZ * 3 / 10;
		while (after && k < (long)MLR_SAMPLE_RATE_HZ * 3) {
			if (!mlr_flushing) after--;
			play_tick();
			if (new_underruns(last, "stereohdr", k)) {
				bad = 1;
				printf("  (at %.3f ms)\n", sim_us_x1000 / 1e6);
			}
			k++;
		}
		const mlr_track_header_t *h = (const mlr_track_header_t *)&sim_flash[mlr_track_flash_offset(0)];
		if (after || h->recorded_channel != ch || h->magic != MLR_MAGIC || h->check != mlr_header_check(h) ||
		    !mlr_tracks[0].playing) {
			printf("round %d: header not written (flushing %d, lane %u, magic %08x)\n", round, mlr_flushing,
			       h->recorded_channel, h->magic);
			bad = 1;
		}
		done++;
	}
	hdr_watch = 0;
	printf("%d header rewrites, %u header page programs, least ring at one %.1f ms, page drops %u",
	       done, hdr_progs, hdr_prog_min_us10 / 10.0, mlr_sim_rec_page_drops);
	if (seek_wait_report()) bad = 1;
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* stereoodstress: a stereo overdub on a short loop under more load than
 * stereoodrush. All six tracks hold 2 s stereo takes (OD_STRESS_LEN, the shortest an
 * overdub takes);
 * tracks 2-4 play at 4x, 5 and 6 at 1/2, track 1 takes an overdub,
 * OD_STRESS_PASSES passes (each into the spare, behind its erase), then
 * the record stop. Meanwhile a cut, a loop, the loop cleared or a
 * direction change on one of tracks 2-6 every 100-400 ms, and a scene
 * save asked for every OD_STRESS_SAVE_MS once the first pass runs (core 1
 * holds it until the session is over, then writes it; SIM_SAVE_MS=0: none).
 * Core 1's loop outside mlr_io_task takes
 * OD_RUSH_LOOP_US. No page drop, overdub overflow, starve, junction or
 * underrun allowed; every pass lands. Prints the page ring's peak (of
 * 128 pages), the least ring time of a playing track at its speed, the
 * pages programmed in an erase's suspends and the erase waits. With
 * SIM_READ_NS it finds core 1's limit (the refill's cost a byte); with
 * SIM_NO_PDS=1 (no page program in a suspend) the pass's erase falls
 * behind and the page ring overflows. */
#define OD_STRESS_PASSES  10u
#define OD_STRESS_LEN     MLR_OD_MIN_SAMPLES
#define OD_STRESS_SAVE_MS 1000
static int scenario_odstress(void)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 5u;
	uint16_t spd[6] = { 256, 1024, 1024, 1024, 128, 128 };
	if (getenv("SIM_SPEEDS")) {  /* 8.8 speeds of tracks 2-6, comma separated */
		const char *q = getenv("SIM_SPEEDS");
		for (int t = 1; t < 6 && *q; t++) {
			spd[t] = (uint16_t)strtoul(q, (char **)&q, 10);
			if (*q == ',') q++;
		}
	}
	for (int t = 0; t < 6; t++) {
		mlr_set_speed_frac(t, spd[t]);
		mlr_set_reverse(t, t == 2);
		if (t) mlr_cut(t, (int)rcl_rand(16));
	}
	mlr_cut(0, 0);
	settle(MLR_SAMPLE_RATE_HZ / 4);
	uint32_t last[6];
	memcpy(last, mlr_sim_pcm_underruns, sizeof last);
	if (!mlr_overdub_start(0)) { fprintf(stderr, "odstress: overdub refused\n"); return 3; }
	long len = (long)mlr_tracks[0].length_samples;
	long total = len * (long)(OD_STRESS_PASSES + 3u), next = 0;
	long save_ms = getenv("SIM_SAVE_MS") ? atol(getenv("SIM_SAVE_MS")) : OD_STRESS_SAVE_MS;
	long save = save_ms > 0 ? (long)MLR_SAMPLE_RATE_HZ * save_ms / 1000 : 0x7fffffffL;
	int bad = 0, ops = 0, saves = 0, stopped = 0;
	uint32_t ring_max = 0, least = ~0u;
	for (long k = 0; k < total && !bad; k++) {
		if (k == next) {
			int t = 1 + (int)rcl_rand(5);
			uint32_t r = rcl_rand(100);
			if (r < 60) mlr_cut(t, (int)rcl_rand(16));
			else if (r < 75) mlr_set_loop(t, (int)rcl_rand(16), (int)rcl_rand(16));
			else if (r < 90) mlr_clear_loop(t);
			else mlr_set_reverse(t, !mlr_get_reverse(t));
			ops++;
			next = k + (long)MLR_SAMPLE_RATE_HZ * (100 + (long)rcl_rand(300)) / 1000;
		}
		if (k % save == save - 1 && !stopped && mlr_od_state == MLR_OD_ACTIVE) {
			mlr_scene_save_start();  /* (once the first pass runs: a save at a wrap puts the start off) */
			saves++;
		}
		if (!stopped && mlr_sim_overdub_passes >= OD_STRESS_PASSES) {
			mlr_stop_record();
			stopped = 1;
		}
		uint32_t p = mlr_tracks[0].playhead;
		mlr_od_input = od_in(p);
		mlr_od_input_r = od_in_r(p);
		play_tick();
		uint32_t used = (uint8_t)(mlr_page_ring.w - mlr_page_ring.r);
		if (used > ring_max) ring_max = used;
		if (!(k & 31)) { uint32_t m = ring_min_us10(); if (m < least) least = m; }
		bad |= new_underruns(last, "odstress", k);
	}
	while (mlr_flushing) tick();
	if (!stopped || mlr_sim_rec_page_drops || mlr_sim_overdub_overflows || mlr_sim_overdub_starves ||
	    mlr_sim_overdub_junctions || mlr_sim_overdub_commits != 1 ||
	    mlr_sim_overdub_lands != mlr_sim_overdub_passes) bad = 1;
	printf("%d changes on tracks 2-6, %d scene saves, overdub passes %u commits %u junctions %u overflows %u "
	       "starves %u lands %u erase waits %u, page drops %u, page ring peak %u/128, least ring %.1f ms, "
	       "pages in a suspend %u",
	       ops, saves, mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions,
	       mlr_sim_overdub_overflows, mlr_sim_overdub_starves, mlr_sim_overdub_lands,
	       mlr_sim_overdub_erase_waits, mlr_sim_rec_page_drops, ring_max, least / 10.0,
	       mlr_sim_overdub_pds_pages);
	if (seek_wait_report()) bad = 1;
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* startguard: a start core 1 has primed and handed over, which core 0
 * hasn't taken yet (the track not playing yet), counts for the erase
 * guard (rings_low). Every track stopped; track 2 at 4x, started in the
 * same core-1 call that erases track 1's header sector for a rewrite (its
 * lane changed): with plain erases (sim_plain) the 4 KB erase (50-58 ms)
 * outlasted the 4x stereo prime when the guard skipped the track (MLRws
 * Mono's card monkey seeds 1110, 1020, 1063, 1126, 1163, the same gap).
 * STARTGUARD_ROUNDS starts, no underrun; each rewrite lands. */
#define STARTGUARD_ROUNDS 12
static int scenario_startguard(void)
{
	rcl_rng = getenv("SIM_SEED") ? (uint32_t)atol(getenv("SIM_SEED")) : 9u;
	for (int t = 0; t < 6; t++) mlr_stop_track(t);
	mlr_set_speed_frac(1, 1024);
	settle(MLR_SAMPLE_RATE_HZ / 4);
	uint32_t last[6];
	memcpy(last, mlr_sim_pcm_underruns, sizeof last);
	int bad = 0, done = 0;
	for (int round = 0; round < STARTGUARD_ROUNDS && !bad; round++) {
		mlr_stop_track(1);
		for (long k = 0; k < (long)MLR_SAMPLE_RATE_HZ / 10; k++) play_tick();
		uint8_t ch = (uint8_t)(round & 1);
		mlr_set_recorded_channel(0, ch);
		if (!mlr_rewrite_track_header(0)) { printf("round %d: rewrite refused\n", round); bad = 1; break; }
		mlr_cut(1, (int)rcl_rand(16));
		long k = 0, after = MLR_SAMPLE_RATE_HZ / 10;
		while (after && k < (long)MLR_SAMPLE_RATE_HZ * 3) {
			if (!mlr_flushing) after--;
			play_tick();
			if (new_underruns(last, "startguard", k)) bad = 1;
			k++;
		}
		const mlr_track_header_t *h = (const mlr_track_header_t *)&sim_flash[mlr_track_flash_offset(0)];
		if (after || h->recorded_channel != ch || !mlr_tracks[1].playing) {
			printf("round %d: header not written or track 2 not playing (flushing %d, lane %u)\n", round,
			       mlr_flushing, h->recorded_channel);
			bad = 1;
		}
		done++;
	}
	printf("%d starts at 4x with a header erase, page drops %u", done, mlr_sim_rec_page_drops);
	if (seek_wait_report()) bad = 1;
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}

/* revxfade: a direction change asked for during a cut's crossfade lands
 * where playback is once the crossfade has handed over (the cut's place),
 * not where the old place was when it was asked for. Track 1, no loop, at
 * 1x, 2x, 1/2x and 1.5x, each way: cut to column 12 (or 4 in reverse), the
 * direction flipped halfway through the crossfade, then 0.1 s: the
 * playhead must be within 0.15 s (at the speed) of the cut's place. Then
 * the same with the direction flipped right after the cut, before core 1
 * has served it: the cut keeps its place. Then, at 1x: the direction
 * flipped and flipped back before core 1 serves the first change (the
 * track plays on in its first direction); a cut asked for with a change
 * pending (it lands in the tapped column as the new direction plays it);
 * a cut that starts a stopped track, then a change before core 1 has
 * primed it (the track starts, in the new direction, at the cut's place). */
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
			for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 5; i++) { int16_t r; (void)mlr_play_mix_dual(&r); tick(); }
			uint32_t old_ph = tr->playhead;
			mlr_cut(0, to);
			uint32_t cut_at = (uint32_t)to * len / MLR_GRID_COLS + (rev ? len / MLR_GRID_COLS - 1u : 0u);
			int waited = 0;
			while (!at_once && !(tr->seek_xfade_active && tr->seek_xfade_pos >= MLR_SEEK_PREVIEW_SAMPLES / 2) &&
			       waited < 4000) {
				int16_t r; (void)mlr_play_mix_dual(&r); tick(); waited++;
			}
			bool in_xfade = at_once ? tr->fill_seek_pending : tr->seek_xfade_active;
			uint32_t asked_ph = tr->playhead;
			mlr_set_reverse(0, rev == 0);
			for (int i = 0; i < (int)MLR_SAMPLE_RATE_HZ / 10; i++) { int16_t r; (void)mlr_play_mix_dual(&r); tick(); }
			uint32_t ph = tr->playhead;
			uint32_t lim = (uint32_t)((uint64_t)MLR_SAMPLE_RATE_HZ * 15u / 100u * speeds[s] >> 8);
			uint32_t dist = ph > cut_at ? ph - cut_at : cut_at - ph;
			bool ok = in_xfade && dist <= lim && tr->reverse == (rev == 0) && !tr->fill_seek_pending;
			printf("%s %.3fx %s: cut from %u to %u, flipped at %u (%s), now %u %s, %u from the cut's place (limit %u)\n",
			       ok ? "ok  " : "FAIL", speeds[s] / 256.0, rev ? "rev" : "fwd", old_ph, cut_at, asked_ph,
			       at_once ? (in_xfade ? "cut pending" : "cut served") : in_xfade ? "in the crossfade" : "no crossfade", ph, tr->reverse ? "rev" : "fwd", dist, lim);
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
	/* a cut asked for while a direction change is pending (core 1 not to
	 * it yet) lands in the tapped column as the new direction plays it:
	 * reversed, at the column's end, so 50 ms on (a quarter of a column)
	 * the playhead is still in it */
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
	 * core 1 has primed it: the track starts, in the new direction */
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
	static const uint16_t speeds_all[] = { 256, 512, 1024, 384, 128, 64, 300, 200, 192, 80 };
	const uint16_t *speeds = speeds_all;
	size_t nspeeds = more_speeds ? 10u : 8u;
	uint32_t frames = more_speeds ? 2u * WRAPS_FRAMES : WRAPS_FRAMES;  /* 2+ wraps of 3-3 at 0.25x */
	/* { -1, -1 }: no loop, a cut every 2500 frames */
	static const int loops[][2] = { { 8, 9 }, { 3, 3 }, { 0, 15 }, { -1, -1 } };
	static const int seam_loops[][2] = { { 8, 9 }, { 3, 4 }, { 3, 3 } };
	size_t nloops = seam ? 3 : sizeof loops / sizeof loops[0];
	mlr_set_lpf_pos(0, (uint32_t)MLR_LPF_OPEN << 20);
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
				uint32_t ph0 = tr->playhead;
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
						if (x && !was_xfade) { xfade_seam = false; ph0 = tr->playhead; }
						if (x && (rev ? tr->playhead > ph0 : tr->playhead < ph0)) xfade_seam = true;
						if (x) ph0 = tr->playhead;
						if (!x && was_xfade && xfade_seam) seam_xfades++;
						was_xfade = x;
					}
					int16_t r, lft = mlr_play_mix_dual(&r);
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
	bool st = !strncmp(scenario, "stereo", 6);  /* a stereo take */
	uint32_t ch = st ? 2u : 1u;
	static const char *const od_scen[] = { "overdub", "stereood", "odlat", "stereoodlat", "odworst",
	                                       "stereoodworst", "od4x", "odshort", "stereoodshort", "odlong",
	                                       "stereoodlong", "odnow", "stereoodnow", "odjump", "stereoodjump" };
	bool od = false;
	for (size_t k = 0; k < sizeof od_scen / sizeof od_scen[0]; k++) od |= !strcmp(scenario, od_scen[k]);
	bool odj = !strcmp(scenario, "odjunction");
	bool ods = !strcmp(scenario, "odstall"), anyod = od || odj || ods;
	bool worst = strstr(scenario, "worst") != NULL, od4x = !strcmp(scenario, "od4x");
	bool odlong = strstr(scenario, "long") != NULL, odnow = strstr(scenario, "now") != NULL;
	bool jump = strstr(scenario, "jump") != NULL;
	uint32_t od_npass = odlong ? 8u : jump ? 4u : 2u;  /* full passes before the record stop */
	if ((uint32_t)n > mlr_max_frames(ch)) n = (long)mlr_max_frames(ch);  /* a full slot (2 MB, stereo) */
	if (strstr(scenario, "short")) n = (long)MLR_OD_MIN_SAMPLES;
	if (!strcmp(scenario, "stereoodstress")) n = (long)OD_STRESS_LEN;
	bool cutf = !strcmp(scenario, "cutflurry") || !strcmp(scenario, "stereocutflurry");
	bool takes = !strcmp(scenario, "takes") || !strcmp(scenario, "stereotakes");
	bool rcl = !strcmp(scenario, "recalls") || !strcmp(scenario, "stereorecalls");
	bool rush = !strcmp(scenario, "seekrush") || !strcmp(scenario, "stereoseekrush");
	bool race = !strcmp(scenario, "seekrace");
	bool wlate = !strcmp(scenario, "wrapslate"), seamc = !strcmp(scenario, "seamcuts");
	bool replay = !strcmp(scenario, "replayrush") || !strcmp(scenario, "stereoreplayrush");
	bool odrush = !strcmp(scenario, "odrush") || !strcmp(scenario, "stereoodrush");
	bool hdr = !strcmp(scenario, "stereohdr");
	bool sguard = !strcmp(scenario, "startguard");
	bool odstress = !strcmp(scenario, "stereoodstress");
	if (!strcmp(scenario, "stereolat") || strstr(scenario, "lat") || worst || od4x || strstr(scenario, "short") ||
	    odlong || odnow || cutf || takes || rcl || rush || race || replay || odrush || wlate || seamc || hdr || sguard ||
	    odstress) {
		lat = 1;
		prog_ns = 1000ull * (getenv("SIM_PROG_US") ? (uint64_t)atol(getenv("SIM_PROG_US")) :
		                     worst || hdr ? (st ? 1200u : 2500u) : 0u);
		erase_ns = 1000ull * (getenv("SIM_ERASE_US") ? (uint64_t)atol(getenv("SIM_ERASE_US")) : 0u);
		loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) :
		                      odrush || odstress ? OD_RUSH_LOOP_US : wlate ? 5000u : seamc ? 1500u : 50u);
		if (getenv("SIM_READ_NS")) read_ns = (uint64_t)atol(getenv("SIM_READ_NS"));
		else if (hdr) read_ns = SIM_READ_SLOW_NS_PER_BYTE;
	}
	if (jump) {  /* flash latency, as the *lat ones */
		lat = 1;
		loop_ns = 1000ull * (getenv("SIM_LOOP_US") ? (uint64_t)atol(getenv("SIM_LOOP_US")) : 50u);
	}

	memset(sim_flash, 0xFF, sizeof(sim_flash));
	mlr_init();
	mlr_pan_enabled = true;
	settle(1000);
	while (!mlr_spare_ready()) tick();  /* the spare is erased (blank-checked) at boot */

	/* every scenario records the input onto track 1 first */
	if (st) mlr_start_record_ch(0, 2u);
	else mlr_start_record(0);
	for (long i = 0; i < n; i++) {
		if (st) mlr_record_frame16(in[i], stereo_r(in, i));
		else mlr_record_sample16(in[i]);
		tick();
	}
	mlr_stop_record();
	while (mlr_flushing) tick();
	if (!odnow) settle(2000);

	/* od4x: tracks 2-6 hold 1 s stereo takes of the input, playing at 4x */
	if (od4x) {
		for (int t = 1; t < 6; t++) {
			while (!mlr_spare_ready() || mlr_flushing) tick();
			mlr_start_record_ch(t, 2u);
			for (long i = 0; i < (long)MLR_SAMPLE_RATE_HZ; i++) {
				mlr_record_frame16(in[i], stereo_r(in, i));
				tick();
			}
			mlr_stop_record();
		}
		while (mlr_flushing) tick();
		for (int t = 1; t < 6; t++) {
			mlr_set_speed_frac(t, 1024);
			if (mlr_tracks[t].length_samples != MLR_SAMPLE_RATE_HZ || !mlr_tracks[t].playing) {
				fprintf(stderr, "od4x: track %d holds %u frames, playing %d\n", t + 1,
				        mlr_tracks[t].length_samples, mlr_tracks[t].playing);
				return 3;
			}
		}
		settle(2000);
	}

	/* odjump, stereoodjump: tracks 2-6 hold 1 s mono takes, track 2
	 * playing at 1x, tracks 3-6 at 4x, and track 1 takes an overdub. At
	 * the start of a long core-1 flash block (a plain erase, or a run of
	 * background erase slices) track 2 goes to 4x, as a speed key, the
	 * Main knob or Audio In 2 can take it mid-erase, and back to 1x
	 * JUMP_BACK_MS later, JUMPS times. No underrun allowed: the erase
	 * guard counts a mono ring at 4x, and the refill keeps the 1x ring
	 * full (the full 4x rings, holding less time, won every refill: the
	 * 1x ring was refilled only once down to their 76 ms of 1x audio, 19
	 * at 4x, and a plain erase ran it dry). */
	if (jump) {
		for (int t = 1; t < 6; t++) {
			while (!mlr_spare_ready() || mlr_flushing) tick();
			mlr_start_record_ch(t, 1u);
			for (long i = 0; i < (long)MLR_SAMPLE_RATE_HZ; i++) {
				mlr_record_sample16(in[i]);
				tick();
			}
			mlr_stop_record();
		}
		while (mlr_flushing) tick();
		for (int t = 2; t < 6; t++) mlr_set_speed_frac(t, 1024);
		settle(2000);
	}

	/* cutflurry, stereocutflurry: what failed on the card's monkey. Tracks
	 * 2-6 hold takes of the input too, every track plays at 4x reversed
	 * (where the card's cpu stage left them), then: a flurry of cuts on
	 * track 5, a loop on it, cuts on tracks 1 and 2, a header rewrite on
	 * track 1 (its channel), a settings save, a take on track 6 (its old
	 * slot erased while the rest play on). No underrun allowed. */
	if (race) return scenario_race();
	if (wlate) mlr_sim_preview_hold = wraps_preview_hold;
	if (!strcmp(scenario, "wraps") || wlate) return scenario_wraps(fo, false, false);
	if (!strcmp(scenario, "wrapsfade")) {
		mlr_sim_preview_hold = wraps_preview_never;
		return scenario_wraps(fo, false, true);
	}
	if (!strcmp(scenario, "seamcuts")) return scenario_wraps(fo, true, false);
	if (!strcmp(scenario, "revxfade")) return scenario_revxfade();
	if (cutf || rcl || rush || replay || odrush || hdr || sguard || odstress) {
		for (int t = 1; t < 6; t++) {
			while (!mlr_spare_ready() || mlr_flushing) tick();
			mlr_start_record_ch(t, ch);
			for (long i = 0; i < n; i++) {
				if (st) mlr_record_frame16(in[i], stereo_r(in, i));
				else mlr_record_sample16(in[i]);
				tick();
			}
			mlr_stop_record();
		}
		while (mlr_flushing) tick();
		settle(2000);
		if (rcl) return scenario_recalls(in, n, ch);
		if (rush) return scenario_rush(in, n, ch);
		if (replay) return scenario_replay();
		if (odrush) return scenario_odrush();
		if (hdr) return scenario_hdr();
		if (sguard) return scenario_startguard();
		if (odstress) return scenario_odstress();
		for (int t = 0; t < 6; t++) {
			mlr_set_speed_frac(t, 1024);
			mlr_set_reverse(t, true);
			mlr_stop_track(t);
		}
		settle(MLR_SAMPLE_RATE_HZ / 2);
	}
	if (takes) return scenario_takes(scenario, in, n, ch);

	/* expected track audio: the input rounded to 12 bits (frames of L, R) */
	int16_t *expect = malloc(n * 2 * ch);
	for (long i = 0; i < n; i++) {
		if (st) { expect[2 * i] = q12(in[i]); expect[2 * i + 1] = q12(stereo_r(in, i)); }
		else expect[i] = q12(in[i]);
	}

	/* open, revopen: filter open (no glide), so playback is the stored
	 * audio; stereo*: the same, balance centred (both channels full) */
	if (!strcmp(scenario, "open") || !strcmp(scenario, "revopen") || st)
		mlr_set_lpf_pos(0, (uint32_t)MLR_LPF_OPEN << 20);
	if (!strcmp(scenario, "revopen")) mlr_set_reverse(0, true);

	/* overdub: two passes of input, then a finishing pass (input muted).
	 * odjunction: one pass, the record stop halfway through the second and
	 * a cut a quarter later, which commits early (old audio after it, the
	 * commit point in the middle of a byte).
	 * odstall: core 1 stops in the middle of the first pass, so the page
	 * ring overflows and the pass commits early while still mixing input.
	 * With a page ring longer than the playback ring (128 pages, 32 KB)
	 * the track's playback ring runs dry first: the pass commits on the
	 * starve instead, one underrun, nothing dropped. */
	int od_phase = 0;
	uint32_t od_wraps = 0;  /* wraps from the first pass on */
	bool od_skipped = false;  /* a wrap that didn't end a pass */
	long od_stop_at = -1;
	long stall_at = getenv("SIM_STALL") ? atol(getenv("SIM_STALL")) : 1;  /* odstall: samples after n / 2 */
	uint32_t jumps = 0;
	long jump_at = -1, jump_rest = 0;
	uint32_t jump_least = UINT32_MAX;  /* track 2's ring at the jumps, frames */
	long out_n = anyod ? n * (long)(od_npass + 5u) : cutf ? (long)MLR_SAMPLE_RATE_HZ * 9 : n * 2;
	for (long i = 0; i < out_n; i++) {
		if (!strcmp(scenario, "cuts") && i % 4000 == 2000) mlr_cut(0, (int)((i / 4000) * 5 % 16));
		if (cutf && i % (MLR_SAMPLE_RATE_HZ / 1000) == 0) {
			uint32_t ms = (uint32_t)(i / (MLR_SAMPLE_RATE_HZ / 1000));
			static const uint8_t cols[] = { 6, 5, 7, 13, 1, 10, 7, 3, 7, 0, 3, 13, 8, 2 };
			if (ms >= 100 && ms < 100 + 14 * 70 && (ms - 100) % 70 == 0)  /* track 5: 14 cuts */
				mlr_cut(4, cols[(ms - 100) / 70]);
			if (ms == 1500) mlr_set_loop(4, 2, 14);
			if (ms == 2070) mlr_cut(0, 0);
			if (ms == 2400) { mlr_set_recorded_channel(0, 1); mlr_rewrite_track_header(0); }
			if (ms == 2930) mlr_cut(1, 6);
			if (ms == 3275) mlr_cut(1, 8);
			if (ms == 3300) mlr_cut(2, 4);
			if (ms == 3500) mlr_scene_save_start();
			if (ms == 3600) mlr_cut(3, 11);
			if (ms == 4000) {  /* a take on track 6 (playing, so it stops first) */
				if (!mlr_take_ready(ch) || mlr_flushing) { fprintf(stderr, "cutflurry: take refused\n"); return 3; }
				mlr_start_record_ch(5, ch);
			}
			if (ms == 5250) mlr_stop_record();
			if (ms == 5300) for (int t = 2; t < 5; t++) mlr_cut(t, (int)(ms / 7 + t) % 16);
		}
		if (cutf && mlr_rec_track == 5) {
			if (st) mlr_record_frame16(in[i % n], stereo_r(in, i % n));
			else mlr_record_sample16(in[i % n]);
		}
		if (!strcmp(scenario, "speed") && i == out_n / 3) mlr_set_speed_frac(0, 300);
		if (!strcmp(scenario, "reverse") && i == out_n / 3) mlr_set_reverse(0, true);
		uint32_t p = mlr_tracks[0].playhead;
		if (anyod && od_phase == 0 && i == (odnow ? 0 : n / 3)) {
			if (!mlr_overdub_start(0)) { fprintf(stderr, "overdub refused\n"); return 3; }
			od_phase = 1;
		}
		if (od && od_phase == 1 && mlr_sim_overdub_passes == od_npass) {
			mlr_stop_record();
			od_phase = 2;
		}
		if (odj && od_phase == 1 && mlr_sim_overdub_passes == 1 && p == (uint32_t)n / 2) {
			mlr_stop_record();
			od_stop_at = p;
			od_phase = 2;
		}
		if (odj && od_phase == 2 && p == (uint32_t)(n * 3 / 4) + 1u) {  /* odd: splits a byte */
			mlr_cut(0, 0);
			od_phase = 3;
		}
		if (ods && od_phase == 1 && mlr_od_state == MLR_OD_ACTIVE && p == (uint32_t)(n / 2 + stall_at)) {
			io_per_sample = 0;
			od_phase = 2;
		}
		if (jump && od_phase == 1) {
			if (jump_at < 0 && jumps < JUMPS && i >= jump_rest && c1_busy_ns >= JUMP_BUSY_NS) {
				uint32_t a = mlr_tracks[1].pcm.w - mlr_tracks[1].pcm.r;
				if (a < jump_least) jump_least = a;
				mlr_set_speed_frac(1, 1024);
				jump_at = i;
				jumps++;
			} else if (jump_at >= 0 && i - jump_at >= (long)(JUMP_BACK_MS * MLR_SAMPLE_RATE_HZ / 1000u)) {
				mlr_set_speed_frac(1, 256);
				jump_at = -1;
				jump_rest = i + (long)(JUMP_REST_MS * MLR_SAMPLE_RATE_HZ / 1000u);
			}
		}
		mlr_od_input = od_in(p);
		mlr_od_input_r = od_in_r(p);
		bool od_was_active = mlr_od_state == MLR_OD_ACTIVE;
		int16_t r, l = mlr_play_mix_dual(&r);
		if (od_phase == 1 && od_was_active && mlr_tracks[0].playhead < p) {  /* a wrap */
			od_wraps++;
			if (mlr_sim_overdub_passes != od_wraps) od_skipped = true;
		}
		if (ods && od_phase == 2 && mlr_od_state == MLR_OD_IDLE) {
			od_stop_at = p;  /* sample p didn't fit: the pass ends before it */
			io_per_sample = 4;
			od_phase = 3;
		}
		int16_t lr[2] = { l, r };
		fwrite(lr, 2, 2, fo);
		tick();
	}
	fclose(fo);
	while (mlr_flushing) tick();

	int bad = 0;
	if (anyod) {
		int full = od ? (int)od_npass : odj ? 1 : 0;
		for (long q = 0; q < n; q++) {
			int passes = full + ((odj || ods) && q < od_stop_at);
			for (int k = 0; k < passes; k++) {
				expect[q * ch] = od_mix(expect[q * ch], od_in(q));
				if (st) expect[q * ch + 1] = od_mix(expect[q * ch + 1], od_in_r(q));
			}
		}
		if (mlr_sim_overdub_commits + mlr_sim_overdub_junctions != 1 ||
		    (!od && mlr_sim_overdub_junctions != 1) ||
		    mlr_sim_overdub_overflows + mlr_sim_overdub_starves != (ods ? 1u : 0u) ||
		    mlr_sim_overdub_lands != mlr_sim_overdub_passes + mlr_sim_overdub_junctions || od_skipped ||
		    mlr_sim_overdub_skips) bad = 1;
	}

	const mlr_track_t *tr = &mlr_tracks[0];
	const uint8_t *audio = &sim_flash[mlr_track_flash_offset(0) + MLR_HEADER_SIZE];
	long mism = 0, first = -1;
	for (long q = 0; q < n * (long)ch && q < (long)(tr->length_samples * ch); q++) {
		if (pcm12_at(audio, (uint32_t)q) != expect[q]) { if (first < 0) first = q; mism++; }
	}
	uint32_t ur = 0;
	for (int t = 0; t < 6; t++) ur += mlr_sim_pcm_underruns[t];
	if (tr->length_samples != (uint32_t)n || tr->channels != ch || tr->length_bytes != mlr_audio_bytes(n, ch) ||
	    mism || ur != (ods ? mlr_sim_overdub_starves : 0u) ||
	    mlr_sim_rec_page_drops != (ods ? mlr_sim_overdub_overflows : 0u) || (!ods && mlr_sim_overdub_starves))
		bad = 1;

	printf("track 1: %u %s frames, %u bytes; stored vs expected: %ld mismatches",
	       tr->length_samples, tr->channels > 1u ? "stereo" : "mono", tr->length_bytes, mism);
	if (first >= 0) printf(" (first at %ld)", first);
	printf("\nunderruns %u, page drops %u", ur, mlr_sim_rec_page_drops);
	if (jump) {
		printf(", speed jumps %u (track 2 held at least %u frames, %u ms at 4x)", jumps, jump_least,
		       jump_least / (4u * MLR_SAMPLE_RATE_HZ / 1000u));
		if (jumps < JUMPS) bad = 1;
	}
	if (seek_wait_report()) bad = 1;
	if (anyod)
		printf(", overdub passes %u commits %u junctions %u (at %ld) starves %u overflows %u erase holds %u"
		       "\nlands %u, skipped wraps %u, erase waits %u",
		       mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions, od_stop_at,
		       mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds,
		       mlr_sim_overdub_lands, mlr_sim_overdub_skips, mlr_sim_overdub_erase_waits);
#if MLR_ERASE_SUSPEND
	printf(", background erases %ld (%ld slices)", sim_sus_erases, sim_sus_slices);
#endif
	printf("\n%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}
