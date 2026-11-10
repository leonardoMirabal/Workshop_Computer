/*
 * Monkey (random) test of the MLRws engine (mlr.c) on the host.
 *
 * Like sim.c, the flash chip is a RAM array and core 1's mlr_io_task() runs
 * between output samples, single-threaded and deterministic. Instead of a
 * fixed scenario, a seeded generator drives the public engine API (mlr.h)
 * the way main.cpp does: record/stop (mono takes from either input, stereo
 * takes in the stereo input mode), overdub, cuts, stops, loops, speed,
 * reverse, pan, filter, volume, copy, clear, patterns, recalls, groups,
 * scene save and reboot, sample-manager rescans, random input audio and
 * random core-1 starvation, with random waits in between. A "power" op cuts
 * the power at a random flash erase or program (that one left half done)
 * and boots again from flash.
 *
 * After every op (and some checks after every sample) it checks invariants:
 * playheads and loops inside the track, ring indices sane, output silent
 * when nothing plays, no flash write outside the track/scene area or over
 * unerased bytes, guard bytes intact, counters quiet unless core 1 was
 * starved, RAM track state matching the headers in flash, the audio in
 * flash matching a model of what was recorded (the input rounded to
 * 12 bits, plus overdub passes; each channel of a stereo track), scene
 * save + reboot restoring the state,
 * the slot map (six distinct track slots and a spare; any other header
 * naming a track is older than the track's own and sits in the spare; the
 * spare erased when it says ready). After a power loss: the same, and each
 * track holding what it held, or what the write in progress was making,
 * complete (a clear or an in-place header rewrite may leave it empty; an
 * overdub keeps the last pass that landed whole). With MLR_ERASE_SUSPEND 1
 * the spare's erase runs in the background (sim_flash_sus.h): no other
 * flash write while it is in flight, its block always inside the spare,
 * and a power cut in one of its slices tears that block.
 *
 *   monkey [-s seed] [-n ops] [-o ops.txt] [-r ops.txt] [-l 0|1] [-i kinds] [-q]
 *     -s seed     generator seed (default 1)
 *     -n ops      ops to generate (default 2000)
 *     -o file     write the ops as they run (replayable)
 *     -r file     replay ops from a file instead of generating
 *     -l 0|1      flash latency model off/on (default: picked by the seed)
 *     -i a,b      failure kinds to ignore (counted, reported at the end)
 *     -q          quiet: only the result line
 *
 * Exit status: 0 ok, 3 invariant failure (FAIL line names the kind), other
 * = crash (sanitizer report). Build: make -f monkey.mk (see that file).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <setjmp.h>
#include "hardware/flash.h"
#include "pico/time.h"
#include "mlr.h"
#include "sim_counters.h"

/* ------------------------------------------------------------------ */
/* Engine environment (what sim.c provides)                           */
/* ------------------------------------------------------------------ */

uint8_t sim_flash[SIM_FLASH_BYTES];
uint32_t mlr_sim_pcm_underruns[6];
void (*mlr_sim_fill_hook)(int t, uint32_t i);
uint32_t mlr_sim_seek_waits[6], mlr_sim_seek_wait_episodes, mlr_sim_seek_wait_max, mlr_sim_seek_wait_run[6];
uint32_t mlr_sim_rec_page_drops;
uint32_t mlr_sim_seek_yields, mlr_sim_wrap_fades;
int (*mlr_sim_preview_hold)(int t);
uint32_t mlr_sim_erase_forced;
uint32_t mlr_sim_takes_behind;
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;
uint32_t mlr_sim_overdub_skips, mlr_sim_overdub_erase_waits, mlr_sim_overdub_lands;
uint32_t mlr_sim_overdub_pds_pages;
uint32_t mlr_sim_flash_last_us;

static uint64_t now_ns;
#define SAMPLE_NS (1000000000ull / MLR_SAMPLE_RATE_HZ)
uint32_t time_us_32(void) { return (uint32_t)(now_ns / 1000u); }

void mlr_event_playback_hook(const mlr_event_t *e) { (void)e; }

#define AREA_START  MLR_FIRMWARE_RESERVE              /* scene sectors, then the slots */
#define AREA_END    MLR_SLOT_OFFSET(MLR_NUM_SLOTS)

/* ------------------------------------------------------------------ */
/* Failure reporting                                                  */
/* ------------------------------------------------------------------ */

#define HIST 50
static char hist[HIST][96];
static long hist_n;
static long step_no;
static unsigned long long seed = 1;
static int quiet;
static char ignore_kinds[512];
static long ignored_count;
static char ignored_first[160];
static FILE *dump_f;

static void print_history(void)
{
	long first = hist_n > HIST ? hist_n - HIST : 0;
	fprintf(stderr, "last %ld ops:\n", hist_n - first);
	for (long i = first; i < hist_n; i++)
		fprintf(stderr, "  %6ld  %s\n", i, hist[i % HIST]);
}

static void dump_state(void)
{
	fprintf(stderr, "state: rec_track %d od_track %d od_state %u flushing %d copying %d saving %d flush_track %d page ring %u/%u\n",
	        mlr_rec_track, mlr_od_track, mlr_od_state, mlr_flushing, mlr_copying, mlr_scene_saving,
	        mlr_get_flush_track(), mlr_page_ring.r, mlr_page_ring.w);
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		fprintf(stderr, "  t%d content %d play %d stop_pend %d len %u bytes %u ph %u loop %d [%u,%u) rev %d spd %u ring %u..%u fill %u/%u seek %d flash %d\n",
		        t, tr->has_content, tr->playing, tr->stop_pending, tr->length_samples, tr->length_bytes,
		        tr->playhead, tr->loop_active, tr->loop_start_sample, tr->loop_end_sample, tr->reverse,
		        tr->speed_frac, tr->pcm.r, tr->pcm.w, tr->fill_code_pos, tr->fill_sample_pos,
		        mlr_track_seek_pending(t), mlr_track_flash_pending(t));
	}
}

/* kind: short tag (the runner groups failures by it). */
static void fail(const char *kind, const char *fmt, ...)
{
	char msg[400];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(msg, sizeof msg, fmt, ap);
	va_end(ap);
	char pat[80];
	snprintf(pat, sizeof pat, ",%s,", kind);
	if (strstr(ignore_kinds, pat)) {
		if (!ignored_count) snprintf(ignored_first, sizeof ignored_first, "%s @%ld: %s", kind, step_no, msg);
		ignored_count++;
		return;
	}
	if (dump_f) fflush(dump_f);
	fprintf(stderr, "FAIL kind=%s seed=%llu step=%ld t=%.3fs: %s\n", kind, seed, step_no,
	        now_ns / 1e9, msg);
	print_history();
	dump_state();
	printf("FAIL kind=%s seed=%llu step=%ld: %s\n", kind, seed, step_no, msg);
	fflush(stdout);
	exit(3);
}

/* ------------------------------------------------------------------ */
/* Flash: RAM array with checks, optional latency (core 1 busy)       */
/* ------------------------------------------------------------------ */

#include "sim_timing.h"

static int lat_on;
static uint64_t c1_busy_ns;
static uint64_t erase_end_ns;      /* a plain erase blocks core 1 until then */
static int dbg_er;                 /* MONKEY_ERDBG: log every plain erase */
static uint64_t erase_grace_ns;    /* underruns allowed until then (erase_demand_rose) */

/* Core 1's flash reads (sim_timing.h), with the latency model on. */
static uint64_t read_ns = SIM_READ_NS_PER_BYTE;  /* MONKEY_READ_NS: a slower refill (sim_timing.h) */
void mlr_sim_xip_read(uint32_t bytes) { if (lat_on) c1_busy_ns += (uint64_t)bytes * read_ns; }
void mlr_sim_xip_scan(uint32_t bytes) { if (lat_on) c1_busy_ns += (uint64_t)bytes * SIM_SCAN_NS_PER_BYTE; }
static int flash_dirty = 1;
static uint32_t n_erase, n_program;

#if MLR_ERASE_SUSPEND
#include "flash_sus.h"
#define SUS_IN_FLIGHT() (flash_sus_state() != FLASH_SUS_IDLE)
/* (a page program in an erase suspend: sim_flash_sus.h, flash_sus_program_page) */
static int sim_sus_pds;
#else
#define SUS_IN_FLIGHT() 0
static int sim_sus_pds;
#endif

/* Power loss: "power a b" arms a cut at the a-th flash erase/program from
 * then on; that one is left half done (b seeds how) and the op unwinds to
 * run_op, which boots again from flash. */
static long pl_left;            /* flash ops until the cut (0: not armed) */
static uint64_t pl_rng = 1;
static int pl_in_op;            /* pl_jmp is set */
static jmp_buf pl_jmp;
static long n_power, n_power_torn;

static uint32_t pl_rnd(void)
{
	pl_rng ^= pl_rng << 13; pl_rng ^= pl_rng >> 7; pl_rng ^= pl_rng << 17;
	return (uint32_t)(pl_rng >> 16);
}

static int pl_cut_now(void)
{
	return pl_left > 0 && pl_in_op && --pl_left == 0;
}

/* An erase cut short: the sectors before k erased, sector k partly (bytes
 * or bits going to 1), the rest as they were. */
static void pl_tear_erase(uint32_t off, size_t count)
{
	uint32_t ns = (uint32_t)(count / FLASH_SECTOR_SIZE);
	uint32_t k = pl_rnd() % ns;
	memset(&sim_flash[off], 0xFF, (size_t)k * FLASH_SECTOR_SIZE);
	uint8_t *p = &sim_flash[off + k * FLASH_SECTOR_SIZE];
	uint32_t mode = pl_rnd() % 4, frac = pl_rnd() % 1024;
	for (uint32_t i = 0; i < FLASH_SECTOR_SIZE; i++) {
		if (mode == 1 && pl_rnd() % 1024 < frac) p[i] = 0xFF;
		else if (mode == 2) p[i] |= (uint8_t)(pl_rnd() & pl_rnd());
		else if (mode == 3 && pl_rnd() % 1024 < frac) p[i] |= (uint8_t)pl_rnd();
	}
}

/* A program cut short: the bytes before k programmed, byte k partly, the
 * rest as they were (or, a third of the time, random bits of them too). */
static void pl_tear_program(uint32_t off, const uint8_t *data, size_t count)
{
	uint32_t k = pl_rnd() % (uint32_t)(count + 1);
	int scatter = pl_rnd() % 3 == 0;
	for (uint32_t i = 0; i < count; i++) {
		if (i < k) sim_flash[off + i] &= data[i];
		else if (i == k || scatter) sim_flash[off + i] &= (uint8_t)(data[i] | pl_rnd());
	}
}

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES)
		fail("flash-align", "erase %u +%zu", off, count);
	if (off < AREA_START || off + count > AREA_END)
		fail("flash-oob", "erase %u +%zu outside the scene/slot area [%u, %u)", off, count,
		     (unsigned)AREA_START, (unsigned)AREA_END);
	if (SUS_IN_FLIGHT()) fail("flash-sus", "erase %u +%zu with a background erase in flight", off, count);
	if (pl_cut_now()) { pl_tear_erase(off, count); n_power_torn++; flash_dirty = 1; longjmp(pl_jmp, 1); }
	memset(&sim_flash[off], 0xFF, count);
	flash_dirty = 1;
	n_erase++;
	uint32_t us = lat_on ? sim_t_erase_us((uint32_t)count) : 0;
	c1_busy_ns += 1000ull * us;
	mlr_sim_flash_last_us = us;
	erase_end_ns = now_ns + 1000ull * us;
	if (dbg_er) fprintf(stderr, "ERASE %.6f off %u +%zu %u us\n", now_ns / 1e9, off, count, us);
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES)
		fail("flash-align", "program %u +%zu", off, count);
	if (off < AREA_START || off + count > AREA_END)
		fail("flash-oob", "program %u +%zu outside the scene/slot area", off, count);
	if (SUS_IN_FLIGHT() && !sim_sus_pds) fail("flash-sus", "program %u +%zu with a background erase in flight", off, count);
	for (size_t i = 0; i < count; i++)
		if ((sim_flash[off + i] & data[i]) != data[i])
			fail("flash-overprogram", "program at %u+%zu over unerased byte %02x (new %02x)",
			     off, i, sim_flash[off + i], data[i]);
	if (pl_cut_now()) { pl_tear_program(off, data, count); n_power_torn++; flash_dirty = 1; longjmp(pl_jmp, 1); }
	for (size_t i = 0; i < count; i++) {
		if ((sim_flash[off + i] & data[i]) != data[i])
			fail("flash-overprogram", "program at %u+%zu over unerased byte %02x (new %02x)",
			     off, i, sim_flash[off + i], data[i]);
		sim_flash[off + i] &= data[i];
	}
	flash_dirty = 1;
	n_program++;
	uint32_t us = lat_on ? sim_t_prog_us((uint32_t)count) : 0;
	c1_busy_ns += 1000ull * us;
	mlr_sim_flash_last_us = us;
}

#if MLR_ERASE_SUSPEND
#define SUS_FAIL(kind, ...) fail(kind, __VA_ARGS__)
#define SUS_CUT() pl_cut_now()
#define SUS_TEAR(off, len) do { pl_tear_erase((off), (len)); n_power_torn++; flash_dirty = 1; } while (0)
#define SUS_UNWIND() longjmp(pl_jmp, 1)
#define SUS_WROTE() (flash_dirty = 1)
#define SUS_LAT lat_on
#define SUS_BUSY(ns) (c1_busy_ns += (ns))
#define SUS_AREA_LO MLR_SCENE_OFFSET
#define SUS_AREA_HI MLR_SLOT_OFFSET(MLR_NUM_SLOTS)
#include "sim_flash_sus.h"
#endif

/* The block under a background erase is in the spare (no track reads it). */
static void check_sus_block(void)
{
#if MLR_ERASE_SUSPEND
	if (!SUS_IN_FLIGHT()) return;
	uint32_t a = MLR_SLOT_OFFSET(mlr_spare_slot);
	/* or one 4 KB sector no track plays from: a scene sector, a slot's
	 * header sector (a clear, a header rewrite) */
	int hdr = sim_sus_len == FLASH_SECTOR_SIZE && sim_sus_off >= MLR_SLOT_BASE &&
	          (sim_sus_off - MLR_SLOT_BASE) % MLR_TRACK_FLASH_SIZE == 0;
	int scene = sim_sus_len == FLASH_SECTOR_SIZE && sim_sus_off >= MLR_SCENE_OFFSET && sim_sus_off < MLR_SLOT_BASE;
	if (!hdr && !scene && (sim_sus_off < a || sim_sus_off + sim_sus_len > a + MLR_TRACK_FLASH_SIZE))
		fail("sus-block", "background erase %u +%u outside the spare slot %u [%u, %u)", sim_sus_off,
		     sim_sus_len, mlr_spare_slot, a, a + (uint32_t)MLR_TRACK_FLASH_SIZE);
#endif
}

static uint8_t guard_pat(uint32_t i) { return (uint8_t)(i * 131u + 7u); }

static void guard_fill(void)
{
	for (uint32_t i = 0; i < AREA_START; i++) sim_flash[i] = guard_pat(i);
	for (uint32_t i = AREA_END; i < SIM_FLASH_BYTES; i++) sim_flash[i] = guard_pat(i);
}

static void guard_check(void)
{
	for (uint32_t i = 0; i < AREA_START; i++)
		if (sim_flash[i] != guard_pat(i)) fail("guard", "firmware area byte %u changed", i);
	for (uint32_t i = AREA_END; i < SIM_FLASH_BYTES; i++)
		if (sim_flash[i] != guard_pat(i)) fail("guard", "byte %u after the last slot changed", i);
}

/* ------------------------------------------------------------------ */
/* RNG                                                                */
/* ------------------------------------------------------------------ */

static uint64_t rs;
static uint64_t rnd(void)
{
	uint64_t z = (rs += 0x9E3779B97F4A7C15ull);
	z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
	z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
	return z ^ (z >> 31);
}
static int rn(int n) { return n <= 0 ? 0 : (int)(rnd() % (uint64_t)n); }
static int rr(int a, int b) { return a + rn(b - a + 1); }  /* inclusive */
static int chance(int permille) { return rn(1000) < permille; }

/* ------------------------------------------------------------------ */
/* Input audio                                                        */
/* ------------------------------------------------------------------ */

enum { AU_SILENCE, AU_SINE, AU_NOISE, AU_SQUARE, AU_DC, AU_CLICKS, AU_KINDS };
static int au_kind, au_p1, au_p2;
static uint64_t au_rng = 1;
static double au_phase;
static uint64_t au_n;

static int16_t audio_next(void)
{
	au_n++;
	switch (au_kind) {
	case AU_SINE:
		au_phase += 2.0 * M_PI * au_p1 / MLR_SAMPLE_RATE_HZ;
		if (au_phase > 2.0 * M_PI) au_phase -= 2.0 * M_PI;
		return (int16_t)lrint(au_p2 * sin(au_phase));
	case AU_NOISE: {
		au_rng ^= au_rng << 13; au_rng ^= au_rng >> 7; au_rng ^= au_rng << 17;
		int32_t v = (int32_t)(int16_t)(au_rng >> 40);
		return (int16_t)((v * au_p1) / 32768);
	}
	case AU_SQUARE: {
		uint64_t half = au_p1 > 0 ? (uint64_t)au_p1 : 1u;
		return ((au_n / half) & 1) ? (int16_t)32767 : (int16_t)-32768;
	}
	case AU_DC:
		return (int16_t)au_p1;
	case AU_CLICKS:
		return (au_p1 > 0 && au_n % (uint64_t)au_p1 == 0) ? (int16_t)(au_p2 ? 32767 : -32768) : 0;
	default:
		return 0;
	}
}

/* In 2: In 1 delayed by 37 samples and inverted, so a stereo take has two
 * different channels (a swap or a mono copy shows in the model checks). */
static int16_t au_hist[64];
static int16_t audio_r(int16_t x)
{
	int16_t r = au_hist[(au_n + 64u - 37u) & 63u];
	au_hist[au_n & 63u] = x;
	return r == -32768 ? (int16_t)32767 : (int16_t)-r;
}

static int16_t q12(int16_t x) { return (int16_t)((int32_t)(pcm12_from16(x) << 20) >> 16); }

/* What overdub writes for one stored sample (mlr.c od_step + 12-bit rounding). */
static int16_t od_mix(int16_t old, int16_t in12, uint16_t dub)
{
	int32_t v = ((old * (int32_t)dub) >> 8) + (int32_t)in12 * 16;
	if (v >  (2047 << 4)) v =  (2047 << 4);
	if (v < -(2048 << 4)) v = -(2048 << 4);
	return q12((int16_t)v);
}

/* ------------------------------------------------------------------ */
/* Model of each track's audio                                        */
/* ------------------------------------------------------------------ */

typedef struct {
	int known;      /* 1 = s[0..n * ch) is what flash must hold once idle */
	uint32_t n;     /* frames */
	uint32_t ch;    /* channels: s holds frames of L, R when 2 */
	int16_t *s;
} model_t;
static model_t model[MLR_NUM_TRACKS];
static int16_t *recm;           /* the take being recorded */
static uint32_t recm_n, recm_ch = 1;
static int mono_src;            /* a mono take's input: 0 = In 1, 1 = In 2 */
static long n_stereo_takes;
static int recm_track = -1;
static uint8_t copy_tracks;     /* source + targets of the last copy */
static uint32_t rec_accum;
static long n_takes, n_od_sessions, n_copies, n_reboots, n_full_checks, n_scene_checks;
static long n_od_passes_seen;

static void model_set(int t, const int16_t *s, uint32_t n, uint32_t ch)
{
	model[t].known = 1;
	model[t].n = n;
	model[t].ch = ch;
	memmove(model[t].s, s, (size_t)n * ch * sizeof(int16_t));
}

/* What a track may hold after a power loss: the state checked at the last
 * idle point, plus each state an op since then was making (length and
 * hash of the audio; length 0 = empty). cand_any: anything with a usable
 * header (a model that isn't known). An overdub adds the model at the end
 * of each pass and at a junction (the passes land in order, so only the
 * last few can still be in flight: the list keeps its first entry and
 * drops the oldest after it when full). */
#define NCAND 24
typedef struct { uint32_t n, h; } cand_t;
static cand_t cand[MLR_NUM_TRACKS][NCAND];
static int cand_n[MLR_NUM_TRACKS], cand_any[MLR_NUM_TRACKS];

static uint32_t hash_samples(const int16_t *s, uint32_t n)
{
	uint32_t x = 2166136261u;
	for (uint32_t i = 0; i < n; i++) { x ^= (uint16_t)s[i]; x *= 16777619u; }
	return n ? x : 0;
}

static void cand_add(int t, uint32_t n, uint32_t h)
{
	if (!n) h = 0;
	for (int k = 0; k < cand_n[t]; k++) if (cand[t][k].n == n && cand[t][k].h == h) return;
	if (cand_n[t] == NCAND) {
		memmove(&cand[t][1], &cand[t][2], (NCAND - 2) * sizeof(cand_t));
		cand_n[t]--;
	}
	cand[t][cand_n[t]].n = n; cand[t][cand_n[t]].h = h; cand_n[t]++;
}

static void cand_add_model(int t)
{
	if (model[t].known) cand_add(t, model[t].n, hash_samples(model[t].s, model[t].n * model[t].ch));
	else cand_any[t] = 1;
}

/* An overdub pass ended or committed early (core 0, in the mixer or in an
 * op that commits): the model holds what that pass lands. */
static int cand_od_t = -1;
static uint32_t cand_od_seen;
static void cand_od_note(void)
{
	uint32_t n = mlr_sim_overdub_passes + mlr_sim_overdub_junctions;
	if (n != cand_od_seen && cand_od_t >= 0) cand_add_model(cand_od_t);
	cand_od_seen = n;
}

/* Idle and checked: flash (= the model, when known) is the only state. */
static void cand_reset(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		cand_n[t] = 0;
		cand_any[t] = !model[t].known;
		cand_add_model(t);
	}
}

/* ------------------------------------------------------------------ */
/* Core 1 schedule, starvation                                        */
/* ------------------------------------------------------------------ */

static int io_num = 4, io_den = 1;
static int io_acc;
static uint64_t starve_until_ns;   /* counters may grow until then */
static uint32_t od_ch_last;        /* channels of the overdub session running, or of the last one */
static long dbg_od;                /* MONKEY_ODDBG=1: log overdub packing (=N: also around sample N) */
static int dbg_ur;                 /* MONKEY_URDBG: log every underrun */
static int trace_t = -1;
static int trace_skew;             /* trace t n 1: only ring/playhead skew changes */
static long trace_n;               /* samples left to trace (op "trace t n") */
static int ui_frozen;              /* pattern/recall servicing paused (reboot check) */
static uint32_t pat_counter, clock_ms;

static int starved_now(void) { return io_num == 0 || io_num * 4 < io_den; }

/* ------------------------------------------------------------------ */
/* Per-sample run                                                     */
/* ------------------------------------------------------------------ */

static void do_stop_record(void);
static void check_counters(void);
static void erase_demand_rose(void);

static int track_active(const mlr_track_t *tr) { return tr->has_content && (tr->playing || tr->stop_pending); }
static int any_active(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++) if (track_active(&mlr_tracks[t])) return 1;
	return 0;
}

static void check_sample_invariants(int16_t l, int16_t r, int active_before)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		uint32_t avail = tr->pcm.w - tr->pcm.r;
		if (avail > mlr_ring_size(t))
			fail("ring", "track %d ring avail %u (r %u w %u)", t, avail, tr->pcm.r, tr->pcm.w);
		if (track_active(tr)) {
			if (tr->length_samples == 0)
				fail("zero-length", "track %d plays with length 0", t);
			else if (tr->playhead >= tr->length_samples)
				fail("playhead", "track %d playhead %u >= length %u", t, tr->playhead, tr->length_samples);
		}
		if (tr->loop_active && tr->has_content &&
		    !(tr->loop_start_sample < tr->loop_end_sample && tr->loop_end_sample <= tr->length_samples))
			fail("loop-bounds", "track %d loop [%u,%u) length %u", t, tr->loop_start_sample,
			     tr->loop_end_sample, tr->length_samples);
	}
	if ((uint8_t)(mlr_page_ring.w - mlr_page_ring.r) > MLR_PAGE_RING_COUNT)
		fail("page-ring", "page ring r %u w %u", mlr_page_ring.r, mlr_page_ring.w);
	if (l < -2048 || l > 2047 || r < -2048 || r > 2047)
		fail("output-range", "output %d %d outside 12 bits", l, r);
	/* the mixer renders MLR_BLOCK_FRAMES frames at once, so a track that
	 * stopped inside the block still sounds until the block is handed out */
	static long quiet_frames;
	quiet_frames = (active_before || any_active()) ? 0 : quiet_frames + 1;
	if (quiet_frames > (long)MLR_BLOCK_FRAMES && (l || r))
		fail("output-nonzero", "output %d %d with no track playing", l, r);
}

static void sample_tick(void)
{
	int16_t x = audio_next();
	int16_t xr = audio_r(x);
	int16_t xm = mono_src ? xr : x;  /* a mono take's input */

	/* main.cpp ProcessSample: the take, then the mixer */
	if (mlr_rec_track >= 0 && mlr_rec_track == mlr_od_track) {
		/* a stereo track in the stereo input mode dubs In 1 -> L, In 2 -> R;
		 * otherwise both channels get the mono source */
		int st = mlr_tracks[mlr_od_track].channels > 1u && mlr_input_mode == MLR_INPUT_STEREO;
		mlr_od_input = (int16_t)((st ? x : xm) >> 4);
		mlr_od_input_r = (int16_t)((st ? xr : xm) >> 4);
	} else if (mlr_rec_track >= 0) {
		int t = mlr_rec_track;
		uint16_t spd = mlr_tracks[t].speed_frac;
		if (spd > 256u) spd = 256u;
		rec_accum += spd;
		while (rec_accum >= 256) {
			rec_accum -= 256;
			uint32_t ch = mlr_rec_channels();
			uint32_t p0 = mlr_get_rec_progress();
			if (ch > 1u) mlr_record_frame16(x, xr);
			else mlr_record_sample16(xm);
			uint32_t p1 = mlr_get_rec_progress();
			if (recm_track == t && ch != recm_ch)
				fail("rec-channels", "track %d: take has %u channels, started with %u", t, ch, recm_ch);
			if (p1 == p0 + 1) {
				if (recm_track == t && recm_n < mlr_max_frames(ch) + 2u) {
					if (ch > 1u) { recm[2 * recm_n] = q12(x); recm[2 * recm_n + 1] = q12(xr); }
					else recm[recm_n] = q12(xm);
					recm_n++;
				}
			} else if (p1 != p0) {
				fail("rec-progress", "progress %u -> %u after one frame", p0, p1);
			}
			if (p1 >= mlr_max_frames(ch)) {
				do_stop_record();
				rec_accum = 0;
				break;
			}
		}
	}

	/* overdub bookkeeping around the mixer */
	int odt = mlr_od_track;
	uint8_t st = mlr_od_state;
	uint32_t p0 = 0;
	if (odt >= 0) p0 = mlr_tracks[odt].playhead;
	uint32_t drops0 = mlr_sim_rec_page_drops, starves0 = mlr_sim_overdub_starves;
	uint32_t cj0 = mlr_sim_overdub_commits + mlr_sim_overdub_junctions;
	uint32_t passes0 = mlr_sim_overdub_passes;
	if (odt >= 0) od_ch_last = mlr_tracks[odt].channels;
	int16_t in12 = mlr_od_input, in12_r = mlr_od_input_r;
	uint16_t dub = mlr_dub_q8;
	int16_t ring_old = 0, ring_old_r = 0;

	int act0 = any_active();
	int16_t r, l = mlr_play_mix_dual(&r);

	if (odt >= 0 && st != MLR_OD_IDLE) {
		int began = st == MLR_OD_WAIT &&
		            (mlr_od_state >= MLR_OD_ACTIVE ||
		             (mlr_od_state == MLR_OD_IDLE && mlr_sim_overdub_commits + mlr_sim_overdub_junctions != cj0));
		int od_now = st >= MLR_OD_ACTIVE || began;
		/* od_step consumed exactly one ring frame: the one just behind pcm.r
		 * (a start seek may have moved pcm.r inside this mixer call) */
		mlr_ring_peek(odt, mlr_tracks[odt].pcm.r - 1u, &ring_old, &ring_old_r);
		uint32_t och = model[odt].ch;
		/* a pass begins at sample 0 (od_try_begin), which a start seek may
		 * only have handed over inside this very mixer call */
		if (began) p0 = 0;
		if (dbg_od && (p0 < 2 || p0 + 2 >= model[odt].n || st != mlr_od_state ||
		               (dbg_od > 1 && p0 + 3 >= (uint32_t)dbg_od && p0 <= (uint32_t)dbg_od + 3)))
			fprintf(stderr, "od step %ld t%d p0 %u st %u->%u began %d now %d ph %u in %d dub %u ring_old %d model_old %d drops %u->%u starves %u->%u known %d n %u\n",
			        step_no, odt, p0, st, mlr_od_state, began, od_now, mlr_tracks[odt].playhead, in12, dub, ring_old,
			        p0 < model[odt].n ? model[odt].s[p0 * och] : -99999, drops0,
			        mlr_sim_rec_page_drops, starves0, mlr_sim_overdub_starves, model[odt].known, model[odt].n);
		if (od_now && mlr_od_state >= MLR_OD_ACTIVE && mlr_get_rec_progress() != mlr_tracks[odt].playhead)
			fail("od-sync", "overdub track %d: packer at sample %u, playhead at %u", odt,
			     mlr_get_rec_progress(), mlr_tracks[odt].playhead);
		if (od_now && mlr_sim_overdub_starves == starves0 && mlr_sim_rec_page_drops == drops0 &&
		    model[odt].known) {
			if (p0 >= model[odt].n)
				fail("od-model", "overdub packed sample %u of track %d (model length %u)", p0, odt, model[odt].n);
			else {
				/* no handoff can move an overdub track's read index, so the
				 * ring frame under pcm.r was the one packed */
				int16_t *m = &model[odt].s[p0 * och];
				if (mlr_tracks[odt].channels != och)
					fail("od-channels", "overdub track %d has %u channels, the model %u", odt,
					     mlr_tracks[odt].channels, och);
				if (ring_old != m[0] || (och > 1u && ring_old_r != m[1]))
					fail("od-ring", "overdub track %d frame %u: ring holds %d %d, the track holds %d %d (pass %u)",
					     odt, p0, ring_old, ring_old_r, m[0], och > 1u ? m[1] : 0, mlr_sim_overdub_passes);
				if (st != MLR_OD_FINISH) {
					m[0] = od_mix(m[0], in12, dub);
					if (och > 1u) m[1] = od_mix(m[1], in12_r, dub);
				}
			}
		}
		/* every loop is a pass: once one has begun, each wrap ends one and
		 * the next starts at once (never back to Wait, no wrap let by) */
		if (st >= MLR_OD_ACTIVE && mlr_od_state == MLR_OD_WAIT)
			fail("od-skip", "overdub track %d went back to Wait (pass %u)", odt, mlr_sim_overdub_passes);
		if (st == MLR_OD_ACTIVE && mlr_od_state == MLR_OD_ACTIVE && mlr_tracks[odt].playhead < p0 &&
		    mlr_sim_overdub_passes == passes0)
			fail("od-skip", "overdub track %d wrapped without ending a pass (pass %u)", odt, passes0);
	}
	cand_od_note();

	if (!ui_frozen && (!mlr_flushing || mlr_copying)) {
		mlr_recall_task();
		mlr_recall_check_active_match();
		if (++pat_counter >= MLR_SAMPLE_RATE_HZ / 1000u) {
			pat_counter = 0;
			clock_ms++;
			mlr_clock_set_ms(clock_ms);
			mlr_pattern_tick(clock_ms);
		}
	}

	now_ns += SAMPLE_NS;
	if (starved_now()) starve_until_ns = now_ns + 2000000000ull;

	/* core 1 */
	if (c1_busy_ns > 0) {
		c1_busy_ns = c1_busy_ns > SAMPLE_NS ? c1_busy_ns - SAMPLE_NS : 0;
	} else {
		io_acc += io_num;
		while (io_acc >= io_den) {
			io_acc -= io_den;
			mlr_io_task();
			if (dbg_er && c1_busy_ns > 300000u) fprintf(stderr, "C1 %.6f busy %.3f ms\n", now_ns / 1e9, c1_busy_ns / 1e6);
			if (c1_busy_ns) { io_acc = 0; break; }
		}
	}
	check_sus_block();

	if (trace_n > 0 && trace_t >= 0 && trace_t < MLR_NUM_TRACKS && trace_skew) {
		/* only report changes of the ring/playhead skew (sample under pcm.r minus playhead) */
		const mlr_track_t *tr = &mlr_tracks[trace_t];
		static long last = 1L << 40; static int lastx = -1;
		long sk = (long)tr->fill_sample_pos - (long)(tr->pcm.w - tr->pcm.r) - (long)tr->playhead;
		long L = tr->length_samples ? tr->length_samples : 1;
		while (sk > L / 2) sk -= L;
		while (sk < -L / 2) sk += L;
		int x = tr->playing * 1 + tr->seek_handoff_pending * 2 + tr->seek_xfade_active * 4 + tr->reverse * 8;
		if (sk != last || x != lastx)
			fprintf(stderr, "skew %.6f step %ld t%d skew %ld play %d hand %d xf %d rev %d ph %u spd %u acc %u ring %u..%u fill %u od %u\n",
			        now_ns / 1e9, step_no, trace_t, sk, tr->playing, tr->seek_handoff_pending, tr->seek_xfade_active,
			        tr->reverse, tr->playhead, tr->speed_frac, tr->speed_accum, tr->pcm.r, tr->pcm.w, tr->fill_sample_pos, mlr_od_state);
		last = sk; lastx = x;
	} else if (trace_n > 0 && trace_t >= 0 && trace_t < MLR_NUM_TRACKS) {
		const mlr_track_t *tr = &mlr_tracks[trace_t];
		fprintf(stderr, "trace %.6f t%d play %d sp %d ph %u len %u loop %d [%u,%u) rev %d spd %u acc %u ring %u..%u fill %u/%u seekp %d hand %d xf %d flags %x fo %d/%d fi %d out %d %d lpf g %u pos %u s %d %d %d %d vol %u pan %u/%u\n",
		        now_ns / 1e9, trace_t, tr->playing, tr->stop_pending, tr->playhead, tr->length_samples, tr->loop_active,
		        tr->loop_start_sample, tr->loop_end_sample, tr->reverse, tr->speed_frac, tr->speed_accum, tr->pcm.r, tr->pcm.w,
		        tr->fill_code_pos, tr->fill_sample_pos, tr->fill_seek_pending, tr->seek_handoff_pending,
		        tr->seek_xfade_active, tr->transition_flags, tr->fade_out_active, tr->fade_out_count, tr->fade_in_count, l, r, tr->lpf_g, tr->lpf_pos, tr->lpf_s[0][0], tr->lpf_s[0][1],
		        tr->lpf_s[0][2], tr->lpf_s[0][3], tr->volume_frac, tr->pan_gl_cur, tr->pan_gr_cur);
		trace_n--;
	}
	if (dbg_ur) {
		static uint32_t last[6];
		for (int t = 0; t < 6; t++) if (mlr_sim_pcm_underruns[t] != last[t]) {
			const mlr_track_t *tr = &mlr_tracks[t];
			fprintf(stderr, "underrun %.6f step %ld t%d +%u ph %u len %u spd %u rev %d ring %u..%u fill %u/%u seekp %d hand %d xf %d stop %d starve_left %.3f\n",
			        now_ns / 1e9, step_no, t, mlr_sim_pcm_underruns[t] - last[t], tr->playhead, tr->length_samples, tr->speed_frac,
			        tr->reverse, tr->pcm.r, tr->pcm.w, tr->fill_code_pos, tr->fill_sample_pos, tr->fill_seek_pending,
			        tr->seek_handoff_pending, tr->seek_xfade_active, tr->stop_pending,
			        now_ns < starve_until_ns ? (starve_until_ns - now_ns) / 1e9 : 0.0);
			last[t] = mlr_sim_pcm_underruns[t];
		}
	}
	check_sample_invariants(l, r, act0);
	erase_demand_rose();
	check_counters();  /* per sample, so growth is judged against the starvation window it happened in */
}

static void run_samples(long n)
{
	for (long i = 0; i < n; i++) sample_tick();
}

/* ------------------------------------------------------------------ */
/* State checks                                                       */
/* ------------------------------------------------------------------ */

static int quiescent(void)
{
	if (mlr_flushing || mlr_copying || mlr_scene_saving || mlr_get_flush_track() >= 0 ||
	    mlr_rec_track >= 0 || mlr_od_state != MLR_OD_IDLE || mlr_page_ring.r != mlr_page_ring.w)
		return 0;
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		if (mlr_track_flash_pending(t)) return 0;
	return 1;
}

static int header_ok(const mlr_track_header_t *h)
{
	return h->magic == MLR_MAGIC && (h->channels == 1u || h->channels == 2u) && h->sample_count > 0 &&
	       h->sample_count <= mlr_max_frames(h->channels) &&
	       h->audio_bytes >= mlr_audio_bytes(h->sample_count, h->channels) &&
	       h->audio_bytes <= MLR_AUDIO_SIZE;
}

/* The track slot s's header names (the rule written out here, not taken
 * from mlr.c), with its sequence number; -1: none. */
static int claim_of(int s, uint32_t *seq)
{
	mlr_track_header_t h;
	memcpy(&h, &sim_flash[MLR_SLOT_OFFSET(s)], sizeof h);
	if (!header_ok(&h) || h.slot_track >= MLR_NUM_TRACKS || h.seq == 0xFFFFFFFFu ||
	    h.check != mlr_header_check(&h))
		return -1;
	if (seq) *seq = h.seq;
	return h.slot_track;
}

static int slot_blank(int s)
{
	const uint8_t *p = &sim_flash[MLR_SLOT_OFFSET(s)];
	for (uint32_t i = 0; i < MLR_TRACK_FLASH_SIZE; i++) if (p[i] != 0xFF) return 0;
	return 1;
}

/* Six distinct track slots and a spare that is none of them. */
static void check_map(const char *kind)
{
	uint8_t seen = 0;
	for (int t = 0; t <= MLR_NUM_TRACKS; t++) {
		uint8_t s = t < MLR_NUM_TRACKS ? mlr_slot_of[t] : mlr_spare_slot;
		if (s >= MLR_NUM_SLOTS || (seen & (1u << s)))
			fail(kind, "%s %d has slot %u (map %u %u %u %u %u %u spare %u)",
			     t < MLR_NUM_TRACKS ? "track" : "spare", t, s, mlr_slot_of[0], mlr_slot_of[1], mlr_slot_of[2],
			     mlr_slot_of[3], mlr_slot_of[4], mlr_slot_of[5], mlr_spare_slot);
		seen |= (uint8_t)(1u << s);
	}
}

/* Every header naming a track other than in the track's own slot is older
 * than the one there, and sits in the spare (to be erased). Engine idle,
 * or just booted. */
static void check_claims(const char *kind)
{
	for (int s = 0; s < MLR_NUM_SLOTS; s++) {
		uint32_t q, own = 0;
		int t = claim_of(s, &q);
		if (t < 0 || s == mlr_slot_of[t]) continue;
		if (claim_of(mlr_slot_of[t], &own) != t)
			fail(kind, "slot %d names track %d (seq %u), whose slot %u doesn't (spare %u)", s, t, q,
			     mlr_slot_of[t], mlr_spare_slot);
		if (q >= own)
			fail(kind, "slot %d names track %d with seq %u, the track's slot %u has %u", s, t, q,
			     mlr_slot_of[t], own);
		if (s != mlr_spare_slot)
			fail(kind, "slot %d names track %d (seq %u) but is neither its slot (%u) nor the spare (%u)",
			     s, t, q, mlr_slot_of[t], mlr_spare_slot);
	}
}

static long n_spare_checks;

static void check_spare(const char *kind)
{
	if (!mlr_spare_ready()) return;
	n_spare_checks++;
	if (!slot_blank(mlr_spare_slot)) {
		const uint8_t *p = &sim_flash[MLR_SLOT_OFFSET(mlr_spare_slot)];
		uint32_t i = 0, last = 0;
		while (p[i] == 0xFF) i++;
		for (uint32_t k = i; k < MLR_TRACK_FLASH_SIZE; k++) if (p[k] != 0xFF) last = k;
		fail(kind, "spare slot %u says ready but isn't erased (bytes %u..%u of it)", mlr_spare_slot, i, last);
	}
}

static void check_track_flash(int t)
{
	const mlr_track_t *tr = &mlr_tracks[t];
	mlr_track_header_t h;
	memcpy(&h, &sim_flash[mlr_track_flash_offset(t)], sizeof h);
	int ok = claim_of(mlr_slot_of[t], NULL) == t;
	if (tr->has_content != ok)
		fail("ram-flash", "track %d: RAM has_content %d, flash header %s (magic %08x count %u bytes %u), RAM length %u",
		     t, tr->has_content, ok ? "valid" : "invalid", h.magic, h.sample_count, h.audio_bytes, tr->length_samples);
	if (!ok) return;
	if (h.sample_count != tr->length_samples || h.audio_bytes != tr->length_bytes)
		fail("ram-flash", "track %d: header %u samples %u bytes, RAM %u / %u", t, h.sample_count,
		     h.audio_bytes, tr->length_samples, tr->length_bytes);
	if (!model[t].known) return;
	if (model[t].n != tr->length_samples)
		fail("take-length", "track %d: %u samples stored, %u recorded", t, tr->length_samples, model[t].n);
	if (h.channels != model[t].ch || tr->channels != model[t].ch)
		fail("take-channels", "track %d: header %u channels, RAM %u, recorded %u", t, h.channels,
		     tr->channels, model[t].ch);
	/* a stereo frame is codes 2f (L) and 2f + 1 (R) */
	const uint8_t *audio = &sim_flash[mlr_track_flash_offset(t) + MLR_HEADER_SIZE];
	uint32_t nc = model[t].n * model[t].ch;
	for (uint32_t q = 0; q < nc; q++) {
		int16_t got = pcm12_at(audio, q);
		if (got != model[t].s[q]) {
			uint32_t bad = 0;
			for (uint32_t k = q; k < nc; k++) bad += pcm12_at(audio, k) != model[t].s[k];
			fail("audio", "track %d frame %u ch %u of %u: flash %d, expected %d (%u samples differ)", t,
			     q / model[t].ch, q % model[t].ch, model[t].n, got, model[t].s[q], bad);
		}
	}
}

/* Everything idle: flash and RAM must agree. */
static void check_idle(int force)
{
	if (!quiescent()) return;
	if (!flash_dirty && !force) return;
	flash_dirty = 0;
	n_full_checks++;
	guard_check();
	check_map("slot-map");
	check_claims("slot-claims");
	check_spare("spare");
	for (int t = 0; t < MLR_NUM_TRACKS; t++) check_track_flash(t);
	cand_reset();
}

typedef struct {
	uint32_t ur, drops, starves, overflows, retries, failures;
} ctr_t;
static ctr_t ctr_prev;
static long n_warn;

static ctr_t ctr_now(void)
{
	ctr_t c = { 0 };
	for (int t = 0; t < 6; t++) c.ur += mlr_sim_pcm_underruns[t];
	c.drops = mlr_sim_rec_page_drops;
	c.starves = mlr_sim_overdub_starves;
	c.overflows = mlr_sim_overdub_overflows;
	c.retries = mlr_flash_verify_retries;
	c.failures = mlr_flash_verify_failures;
	return c;
}

/* Plain erases (MLR_ERASE_SUSPEND 0) with the latency model: a track whose
 * whole ring lasts less than a 4 KB erase at its speed (stereo past ~3x)
 * runs dry across every erase, by design (mlr.c "Erase hold-off"). */
static int erase_outlasts_ring(void)
{
#if MLR_ERASE_SUSPEND
	return 0;
#else
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (!tr->has_content || !tr->playing || !tr->speed_frac) continue;
		uint64_t ring_us = (uint64_t)mlr_ring_size(t) * 256u * 1000000u / tr->speed_frac / MLR_SAMPLE_RATE_HZ;
		if (ring_us * 15u / 16u < SIM_E4_MAX_US + 12000u) return 1;  /* mlr.c ERASE_MARGIN_US, the 15/16 cap */
	}
	return 0;
#endif
}

/* Plain erases with the latency model: a stereo overdub session falls
 * behind (the overflow below), its page ring near full the whole time, so
 * its 4 KB erases are urgent, back to back, and it leaves a page ring's
 * worth to flush: the playing rings may run dry while it runs and until
 * its flush is done, by design. */
static int stereo_od_flushing(void)
{
#if MLR_ERASE_SUSPEND
	return 0;
#else
	return od_ch_last > 1u && (mlr_get_flush_track() >= 0 || mlr_od_state >= MLR_OD_ACTIVE);
#endif
}

/* Plain erases with the latency model: the hold-off checks the rings
 * before an erase, for the speeds and playheads of that moment. A track
 * sped up, cut, started or turned round while the erase blocks core 1
 * needs audio the check couldn't know of: it may run dry before the erase
 * ends (by design; the erase suspend build pauses the erase instead). Such
 * a change (or a slow-down out of erase_outlasts_ring with the ring still
 * empty) gives underruns a grace until the erase ends + 150 ms. */
static void erase_demand_rose(void)
{
#if !MLR_ERASE_SUSPEND
	static uint16_t spd[MLR_NUM_TRACKS];
	static uint8_t st[MLR_NUM_TRACKS];
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		uint8_t s = (uint8_t)(tr->playing | tr->reverse << 1 | tr->fill_seek_pending << 2 |
		                      tr->seek_handoff_pending << 3 | tr->loop_active << 4);
		if (lat_on && now_ns < erase_end_ns && (tr->speed_frac != spd[t] || s != st[t]))
			erase_grace_ns = erase_end_ns + 150000000ull;
		spd[t] = tr->speed_frac;
		st[t] = s;
	}
	/* an erase that outlasts a fast ring leaves it empty past its end */
	if (lat_on && now_ns < erase_end_ns && erase_outlasts_ring())
		erase_grace_ns = erase_end_ns + 150000000ull;
	/* a forced erase (held past ERASE_HOLD_MAX_US) runs with a ring low */
	static uint32_t forced;
	if (mlr_sim_erase_forced != forced && lat_on)
		erase_grace_ns = erase_end_ns + 150000000ull;
	forced = mlr_sim_erase_forced;
#endif
}

static void check_counters(void)
{
	ctr_t c = ctr_now();
	if (c.retries != ctr_prev.retries || c.failures != ctr_prev.failures)
		fail("verify", "flash verify retries %u failures %u (no flaky flash in the sim)", c.retries, c.failures);
#if !MLR_ERASE_SUSPEND
	/* Plain 4 KB erases clear 70-80 KB/s at most, less the page programs:
	 * with the latency model a stereo pass (96 KB/s) overflows the page
	 * ring, and the session commits where it got to, by design
	 * (test.py PLAIN_LIMIT). The pages dropped are the overflow's. Or the
	 * urgent erases (the page ring nearly full) run the overdub track's
	 * playback ring dry first: the starve commits it, its one underrun
	 * (counted now or a little later: ur_credit). */
	static uint32_t ur_credit;
	if (lat_on && od_ch_last > 1u && (c.overflows != ctr_prev.overflows || c.starves != ctr_prev.starves) &&
	    c.drops - ctr_prev.drops <= c.overflows - ctr_prev.overflows) {
		if (!n_warn && !quiet)
			fprintf(stderr, "warning (latency model, plain erase) step %ld: stereo overdub overflow\n", step_no);
		n_warn++;
		ur_credit += c.starves - ctr_prev.starves;
		ctr_prev.drops = c.drops;
		ctr_prev.overflows = c.overflows;
		ctr_prev.starves = c.starves;
	}
	if (ur_credit && c.ur != ctr_prev.ur) {
		uint32_t own = c.ur - ctr_prev.ur < ur_credit ? c.ur - ctr_prev.ur : ur_credit;
		ctr_prev.ur += own;
		ur_credit -= own;
	}
#endif
	int grew = c.ur != ctr_prev.ur || c.drops != ctr_prev.drops || c.starves != ctr_prev.starves ||
	           c.overflows != ctr_prev.overflows;
	if (grew && now_ns >= starve_until_ns) {
		char m[200];
		snprintf(m, sizeof m, "underruns +%u, page drops +%u, overdub starves +%u overflows +%u without starvation",
		         c.ur - ctr_prev.ur, c.drops - ctr_prev.drops, c.starves - ctr_prev.starves,
		         c.overflows - ctr_prev.overflows);
		if (lat_on && c.drops == ctr_prev.drops && c.overflows == ctr_prev.overflows &&
		    c.starves == ctr_prev.starves &&
		    (erase_outlasts_ring() || now_ns < erase_grace_ns || stereo_od_flushing())) {
			/* plain erases longer than a fast stereo ring: by design */
			if (!n_warn && !quiet) fprintf(stderr, "warning (latency model, plain erase) step %ld: %s\n", step_no, m);
			n_warn++;
		} else {
			fail("counters", "%s", m);
		}
	}
	ctr_prev = c;
}

static void check_bounded_state(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		for (int k = 0; k < 4; k++)
			/* lpf_mul() is written for |in - state| < 2^23 */
			if (tr->lpf_s[0][k] >= (1 << 23) || tr->lpf_s[0][k] <= -(1 << 23) ||
			    tr->lpf_s[1][k] >= (1 << 23) || tr->lpf_s[1][k] <= -(1 << 23))
				fail("filter-range", "track %d ladder state %d = %d (lpf_mul range is 2^23), cutoff pos %u G %u",
				     t, k, tr->lpf_s[0][k], tr->lpf_pos, tr->lpf_g);
		if (tr->has_content && tr->playing && tr->fill_code_pos > tr->length_samples)
			fail("fill-pos", "track %d fill reader at %u past length %u", t, tr->fill_code_pos, tr->length_samples);
		if (tr->volume_frac > 1024 || tr->volume_target > 1024)
			fail("volume", "track %d volume %u -> %u", t, tr->volume_frac, tr->volume_target);
	}
}

static int wait_quiescent(long max_samples)
{
	for (long i = 0; i < max_samples; i++) {
		if (quiescent()) return 1;
		sample_tick();
	}
	return quiescent();
}

/* ------------------------------------------------------------------ */
/* Scene snapshot (what a save + reboot must bring back)              */
/* ------------------------------------------------------------------ */

typedef struct {
	int8_t speed_shift[6]; uint8_t reverse[6], vol[6], lpf[6], has[6], loop[6];
	int8_t pan[6]; int lc0[6], lc1[6]; uint32_t len[6], bytes[6];
	uint8_t groups[6], gate[6];
	uint16_t master, dub; uint8_t rot, cv2, cv1t, cv2t, mon, flow, od, inmode;
	uint16_t pcount[MLR_NUM_PATTERNS]; uint32_t plen[MLR_NUM_PATTERNS];
	mlr_event_t pev[MLR_NUM_PATTERNS][MLR_PATTERN_MAX_EVENTS];
	uint16_t rcount[MLR_NUM_RECALLS]; uint8_t rhas[MLR_NUM_RECALLS];
	mlr_event_t rev[MLR_NUM_RECALLS][MLR_PATTERN_MAX_EVENTS];
} scene_snap_t;

static void snap(scene_snap_t *s)
{
	memset(s, 0, sizeof *s);
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		s->speed_shift[t] = tr->speed_shift; s->reverse[t] = mlr_get_reverse(t); s->vol[t] = tr->volume_slot;
		s->lpf[t] = tr->lpf_slot; s->pan[t] = tr->pan; s->has[t] = tr->has_content;
		s->len[t] = tr->length_samples; s->bytes[t] = tr->length_bytes;
		s->loop[t] = tr->has_content && tr->loop_active;
		s->lc0[t] = s->loop[t] ? tr->loop_col_start : -1;
		s->lc1[t] = s->loop[t] ? tr->loop_col_end : -1;
		s->groups[t] = mlr_track_groups[t]; s->gate[t] = mlr_gate_mode[t];
	}
	s->master = mlr_master_level_raw; s->dub = mlr_dub_q8; s->rot = mlr_rot_range_pct;
	s->cv2 = mlr_cv2_mode; s->cv1t = mlr_cv1_target; s->cv2t = mlr_cv2_target; s->mon = mlr_monitor_mode;
	s->flow = mlr_rec_flow; s->od = mlr_rec_overdub; s->inmode = mlr_input_mode;
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		/* a pattern still recording (no loop length yet) comes back empty */
		s->pcount[p] = mlr_patterns[p].loop_len_ms ? mlr_patterns[p].count : 0;
		s->plen[p] = s->pcount[p] ? mlr_patterns[p].loop_len_ms : 0;
		memcpy(s->pev[p], mlr_patterns[p].events, s->pcount[p] * sizeof(mlr_event_t));
	}
	for (int q = 0; q < MLR_NUM_RECALLS; q++) {
		s->rcount[q] = mlr_recalls[q].count; s->rhas[q] = mlr_recalls[q].has_data;
		memcpy(s->rev[q], mlr_recalls[q].events, mlr_recalls[q].count * sizeof(mlr_event_t));
	}
}

static void snap_compare(const scene_snap_t *a, const scene_snap_t *b)
{
#define CMP(field, fmt) do { if (a->field != b->field) fail("scene", #field ": before " fmt ", after reboot " fmt, a->field, b->field); } while (0)
	for (int t = 0; t < 6; t++) {
		CMP(has[t], "%u"); CMP(len[t], "%u"); CMP(bytes[t], "%u");
		CMP(speed_shift[t], "%d"); CMP(reverse[t], "%u"); CMP(vol[t], "%u"); CMP(lpf[t], "%u");
		CMP(pan[t], "%d"); CMP(loop[t], "%u"); CMP(lc0[t], "%d"); CMP(lc1[t], "%d");
		CMP(groups[t], "%u"); CMP(gate[t], "%u");
	}
	CMP(master, "%u"); CMP(dub, "%u"); CMP(rot, "%u"); CMP(cv2, "%u"); CMP(cv1t, "%u"); CMP(cv2t, "%u");
	CMP(mon, "%u"); CMP(flow, "%u"); CMP(od, "%u"); CMP(inmode, "%u");
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		CMP(pcount[p], "%u"); CMP(plen[p], "%u");
		if (memcmp(a->pev[p], b->pev[p], a->pcount[p] * sizeof(mlr_event_t)))
			fail("scene", "pattern %d events differ after reboot", p);
	}
	for (int q = 0; q < MLR_NUM_RECALLS; q++) {
		CMP(rcount[q], "%u"); CMP(rhas[q], "%u");
		if (memcmp(a->rev[q], b->rev[q], a->rcount[q] * sizeof(mlr_event_t)))
			fail("scene", "recall %d events differ after reboot", q);
	}
#undef CMP
}

/* ------------------------------------------------------------------ */
/* Ops                                                                */
/* ------------------------------------------------------------------ */

typedef struct { char name[16]; int a, b, c, d; } op_t;

static void do_stop_record(void)
{
	if (mlr_rec_track >= 0 && mlr_od_state == MLR_OD_IDLE) {
		int t = mlr_rec_track;
		uint32_t pushed = mlr_get_rec_progress();
		mlr_stop_record();
		uint32_t stored = mlr_tracks[t].length_samples;
		if (recm_track == t) {
			if (recm_n != pushed)
				fail("rec-model", "track %d: %u samples pushed, progress says %u", t, recm_n, pushed);
			if (stored > recm_n || stored + 1 < recm_n)
				fail("take-length", "track %d: stop stored %u of %u pushed samples", t, stored, recm_n);
			model_set(t, recm, stored, recm_ch);
			cand_add_model(t);
			n_takes++;
			n_stereo_takes += recm_ch > 1u;
		} else {
			cand_any[t] = 1;
		}
		recm_track = -1;
	} else {
		mlr_stop_record();
		cand_od_note();
	}
}

/* Power back on after a cut: boot from flash, then check what came back
 * against what flash says (the boot rule, written out here) and against
 * what each track may hold; adopt it as the model. */
static void power_reload(void)
{
	static long torn_seen;
	n_power++;
	if (!quiet) fprintf(stderr, "power loss at step %ld (t=%.3fs)%s\n", step_no, now_ns / 1e9,
	                    n_power_torn != torn_seen ? " in a flash write or erase" : "");
	torn_seen = n_power_torn;
	pl_left = 0;
	pl_in_op = 0;
	recm_track = -1; rec_accum = 0; ui_frozen = 0; copy_tracks = 0;
	c1_busy_ns = 0; io_acc = 0; erase_end_ns = erase_grace_ns = 0;
#if MLR_ERASE_SUSPEND
	sim_sus_power_off();  /* an erase in flight stops half done */
#endif
	mlr_init();
	starve_until_ns = now_ns + 2000000000ull;
	ctr_prev = ctr_now();
	guard_check();
	check_map("power-map");
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		int win = -1;
		uint32_t wq = 0, q;
		for (int s = 0; s < MLR_NUM_SLOTS; s++)
			if (claim_of(s, &q) == t && (win < 0 || q > wq)) { win = s; wq = q; }
		const mlr_track_t *tr = &mlr_tracks[t];
		if (tr->has_content != (win >= 0))
			fail("power-content", "track %d: has_content %d after the boot, newest header naming it in slot %d",
			     t, tr->has_content, win);
		if (win >= 0 && mlr_slot_of[t] != win)
			fail("power-map", "track %d: slot %u after the boot, its newest header is in slot %d", t,
			     mlr_slot_of[t], win);
		uint32_t n = win >= 0 ? tr->length_samples : 0;
		uint32_t ch = win >= 0 && tr->channels > 1u ? 2u : 1u;
		const uint8_t *audio = &sim_flash[mlr_track_flash_offset(t) + MLR_HEADER_SIZE];
		for (uint32_t i = 0; i < n * ch; i++) model[t].s[i] = pcm12_at(audio, i);
		model[t].known = 1;
		model[t].n = n;
		model[t].ch = ch;
		uint32_t h = hash_samples(model[t].s, n * ch);
		int found = cand_any[t];
		for (int k = 0; k < cand_n[t] && !found; k++) found = cand[t][k].n == n && cand[t][k].h == h;
		if (!found) {
			char m[160];
			int len = snprintf(m, sizeof m, "states allowed:");
			for (int k = 0; k < cand_n[t] && len < (int)sizeof m - 24; k++)
				len += snprintf(m + len, sizeof m - (size_t)len, " %u/%08x", cand[t][k].n, cand[t][k].h);
			fail("power-audio", "track %d holds %u frames (hash %08x) after a power loss; %s", t, n, h, m);
		}
	}
	check_claims("power-claims");
	cand_reset();
	flash_dirty = 1;
	/* the spare: erased, or being erased (it may hold the cut write) */
	for (long i = 0; i < (long)MLR_SAMPLE_RATE_HZ * 120 && !mlr_spare_ready(); i++) sample_tick();
	if (!mlr_spare_ready()) fail("hang", "spare slot %u not erased 120 s after power-up", mlr_spare_slot);
	check_spare("power-spare");
}

static void reboot_check(void)
{
	if (mlr_rec_track >= 0 || mlr_od_state != MLR_OD_IDLE) do_stop_record();
	ui_frozen = 1;
	if (!wait_quiescent((long)MLR_SAMPLE_RATE_HZ * 60))  /* a full-length copy with the latency model and a slow core 1 takes 20-30 s */
		fail("hang", "engine not idle 60 s after the take stopped (reboot)");
	mlr_scene_save_start();
	if (!wait_quiescent((long)MLR_SAMPLE_RATE_HZ * 5))
		fail("hang", "scene save not finished after 5 s");
	check_idle(1);
	static scene_snap_t a, b;
	snap(&a);
	mlr_init();
	snap(&b);
	ui_frozen = 0;
	snap_compare(&a, &b);
	check_idle(1);
	n_reboots++;
	n_scene_checks++;
}

static void dispatch(int type, int t, int a, int b)
{
	mlr_event_t e = { 0, (uint8_t)type, (uint8_t)t, (int8_t)a, (int8_t)b };
	if (type != MLR_EVT_RECALL) mlr_recall_active = -1;
	mlr_pattern_event(&e);
	mlr_recall_event(&e);
	/* the gesture itself (main.cpp acts, then dispatches) */
	switch (type) {
	case MLR_EVT_CUT: if (mlr_gate_mode[t]) { mlr_clear_loop(t); mlr_cut(t, a); } else mlr_choke_group_cut(t, a); break;
	case MLR_EVT_STOP: mlr_group_stop_track(t); break;
	case MLR_EVT_START: mlr_choke_group_resume(t, a); break;
	case MLR_EVT_SPEED: mlr_set_speed(t, a); break;
	case MLR_EVT_REVERSE: mlr_set_reverse(t, a != 0); break;
	case MLR_EVT_LOOP: mlr_choke_group_set_loop(t, a, b); break;
	case MLR_EVT_LOOP_CLR: mlr_clear_loop(t); break;
	case MLR_EVT_VOLUME: mlr_set_volume(t, a); break;
	case MLR_EVT_PAN: mlr_set_pan(t, a); break;
	case MLR_EVT_LPF: mlr_set_lpf(t, a); break;
	case MLR_EVT_PAT_PLAY: if (t < MLR_NUM_PATTERNS && mlr_patterns[t].count) mlr_pattern_play_start(t); break;
	case MLR_EVT_PAT_STOP: if (t < MLR_NUM_PATTERNS) mlr_pattern_play_stop(t); break;
	case MLR_EVT_RECALL: if (t < MLR_NUM_RECALLS) mlr_recall_exec(t); break;
	case MLR_EVT_RECALL_UNDO: mlr_recall_undo(); break;
	case MLR_EVT_MASTER: { uint16_t raw = (uint16_t)(((t & 0xF) << 8) | (uint8_t)a); mlr_master_level_raw = raw > 4095 ? 4095 : raw; break; }
	default: break;
	}
}

static void exec_op(const op_t *o)
{
	const char *n = o->name;
	int a = o->a, b = o->b, c = o->c, d = o->d;
	int t = a;
	int tv = t >= 0 && t < MLR_NUM_TRACKS;   /* valid track index */

	if (!strcmp(n, "wait")) run_samples(a);
	else if (!strcmp(n, "audio")) { au_kind = a % AU_KINDS; au_p1 = b; au_p2 = c; au_rng = (uint64_t)d * 2654435761u + 1u; au_phase = 0; }
	else if (!strcmp(n, "io")) { io_num = a; io_den = b > 0 ? b : 1; io_acc = 0; if (starved_now()) starve_until_ns = now_ns + 2000000000ull; }
	else if (!strcmp(n, "lat")) lat_on = a;
	else if (!strcmp(n, "trace")) { trace_t = a; trace_n = b; trace_skew = c; }
	else if (!strcmp(n, "peek")) {  /* debug: flash vs model at track a, codes b..b+c (L, R for stereo) */
		if (tv) for (int q = b; q <= b + c && q >= 0 && (uint32_t)q < model[t].n * model[t].ch; q++)
			fprintf(stderr, "peek step %ld t%d [%d] flash %d model %d (known %d) od %d/%u flushing %d\n", step_no, t, q,
			        pcm12_at(&sim_flash[mlr_track_flash_offset(t) + MLR_HEADER_SIZE], (uint32_t)q), model[t].s[q],
			        model[t].known, mlr_od_track, mlr_od_state, mlr_flushing);
	}
	else if (!strcmp(n, "rec")) {
		/* main.cpp begin_record. c = 0: straight to mlr_start_record, even
		 * while flushing or copying (it must refuse then); 1: Direct flow /
		 * Pulse In 2 / switch / rig REC_START (they wait for !mlr_flushing).
		 * d: 0 = a mono take from In 1, 1 = from In 2, 2 = a stereo take
		 * (main.cpp: stereo input mode with both inputs plugged). */
		if (c && tv && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE) {
			/* they also wait for the spare slot (the armed key flickers) */
			for (long i = 0; i < (long)MLR_SAMPLE_RATE_HZ * 60 && !mlr_spare_ready(); i++) sample_tick();
		}
		if (tv && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE && (!c || !mlr_flushing)) {
			int copying = mlr_copying;
			if (b && mlr_tracks[t].playing) mlr_stop_track(t);  /* armed track stops first */
			uint32_t ch = d == 2 ? 2u : 1u;
			if (ch > 1u) mlr_start_record_ch(t, 2u);
			else mlr_start_record(t);
			if (mlr_rec_track == t) {
				recm_track = t; recm_n = 0; rec_accum = 0; recm_ch = ch;
				if (d != 2) mono_src = d & 1;
				model[t].known = 0;  /* being rewritten */
				if (copying) {
					/* the copy reads its source and writes its targets while the take runs */
					for (int u = 0; u < MLR_NUM_TRACKS; u++)
						if (copy_tracks & (1u << u)) model[u].known = 0;
					fail("rec-during-copy", "mlr_start_record(%d) accepted while a track copy runs (copy tracks mask %02x)",
					     t, copy_tracks);
				}
			}
		}
	}
	else if (!strcmp(n, "od")) {
		if (tv && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE && !mlr_flushing && !mlr_copying) {
			if (mlr_overdub_start(t)) { n_od_sessions++; cand_od_t = t; cand_add_model(t); }
		}
	}
	else if (!strcmp(n, "recstop")) do_stop_record();
	else if (!strcmp(n, "cut")) mlr_cut(t, b);
	else if (!strcmp(n, "cuts")) { if (tv) mlr_cut_sample(t, (uint32_t)b * (mlr_tracks[t].length_samples + 8u) / 1000u); }
	else if (!strcmp(n, "ccut")) mlr_choke_group_cut(t, b);
	else if (!strcmp(n, "resume")) mlr_choke_group_resume(t, b);
	else if (!strcmp(n, "stop")) mlr_stop_track(t);
	else if (!strcmp(n, "gstop")) mlr_group_stop_track(t);
	else if (!strcmp(n, "loop")) mlr_set_loop(t, b, c);
	else if (!strcmp(n, "cloop")) mlr_choke_group_set_loop(t, b, c);
	else if (!strcmp(n, "clrloop")) mlr_clear_loop(t);
	else if (!strcmp(n, "speed")) mlr_set_speed(t, b);
	else if (!strcmp(n, "speedf")) mlr_set_speed_frac(t, (uint16_t)b);
	else if (!strcmp(n, "speedn")) mlr_set_speed_frac_nondeclick(t, (uint16_t)b);
	else if (!strcmp(n, "rev")) mlr_set_reverse(t, b != 0);
	else if (!strcmp(n, "vol")) mlr_set_volume(t, b);
	else if (!strcmp(n, "pan")) mlr_set_pan(t, b);
	else if (!strcmp(n, "pancv")) mlr_set_pan_cv(t, b);
	else if (!strcmp(n, "lpf")) mlr_set_lpf(t, b);
	else if (!strcmp(n, "lpfpos")) mlr_set_lpf_pos(t, (uint32_t)b);
	else if (!strcmp(n, "lpfmask")) mlr_set_lpf_pos_mask((uint8_t)a, (uint32_t)b);
	else if (!strcmp(n, "chan")) {
		/* main.cpp set_track_recorded_channel: persist a change on a track with audio */
		if (tv) {
			uint8_t ch = mlr_channel_clamp((uint8_t)b);
			int changed = mlr_tracks[t].recorded_channel != ch;
			mlr_set_recorded_channel(t, ch);
			mlr_tracks[t].channel_user_chosen = true;
			if (changed && mlr_tracks[t].has_content) { cand_add(t, 0, 0); mlr_rewrite_track_header(t); }
		}
	}
	else if (!strcmp(n, "clear")) {
		if (tv) {
			mlr_clear_track(t);
			cand_add(t, 0, 0);
			if (recm_track != t) model[t].known = 0;
		}
	}
	else if (!strcmp(n, "rewrite")) { if (tv) cand_add(t, 0, 0); mlr_rewrite_track_header(t); }
	else if (!strcmp(n, "copy")) {
		if (tv) {
			uint8_t acc = mlr_copy_track_mask(t, (uint8_t)b);
			if (acc) { n_copies++; copy_tracks = (uint8_t)(acc | (1u << t)); }
			for (int u = 0; u < MLR_NUM_TRACKS; u++) {
				if (!(acc & (1u << u))) continue;
				if (model[t].known) model_set(u, model[t].s, model[t].n, model[t].ch);
				else model[u].known = 0;
				cand_add_model(u);
			}
		}
	}
	else if (!strcmp(n, "samplemgr")) {
		/* main.cpp run_sample_manager_until_disconnect, at an idle moment */
		if (quiescent()) {
			for (int u = 0; u < MLR_NUM_TRACKS; u++)
				if (mlr_tracks[u].playing) { mlr_tracks[u].playing = false; mlr_tracks[u].pcm.r = mlr_tracks[u].pcm.w; }
			for (int u = 0; u < MLR_NUM_TRACKS; u++) mlr_rescan_track(u);
			check_idle(1);
		}
	}
	else if (!strcmp(n, "save")) mlr_scene_save_start();
	else if (!strcmp(n, "reset")) { mlr_scene_reset_params_to_defaults(); mlr_scene_save_start(); }
	else if (!strcmp(n, "reboot")) reboot_check();
	else if (!strcmp(n, "power")) {
		/* a = 0: now (between flash writes); else at the a-th flash write
		 * or erase from now on, left half done (b seeds how) */
		pl_rng = (uint64_t)(uint32_t)b * 2654435761u + 0x9E3779B9u;
		if (a <= 0) power_reload();
		else pl_left = a;
	}
	else if (!strcmp(n, "quiesce")) {
		if (mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE && !wait_quiescent((long)MLR_SAMPLE_RATE_HZ * 60))
			fail("hang", "engine not idle 60 s after the last take (flushing %d copying %d saving %d flush track %d)",
			     mlr_flushing, mlr_copying, mlr_scene_saving, mlr_get_flush_track());
	}
	else if (!strcmp(n, "pat")) {
		int p = b;
		switch (a) {
		case 0: mlr_pattern_arm(p); break;
		case 1: mlr_pattern_rec_start(p); break;
		case 2: mlr_pattern_rec_stop(p); break;
		case 3: mlr_pattern_play_start(p); break;
		case 4: mlr_pattern_play_stop(p); break;
		case 5: mlr_pattern_clear(p); break;
		}
	}
	else if (!strcmp(n, "recall")) {
		int s = b;
		switch (a) {
		case 0: mlr_recall_arm(s); break;
		case 1: mlr_recall_rec_stop(s); break;
		case 2: mlr_recall_snapshot(s); break;
		case 3: mlr_recall_exec(s); break;
		case 4: mlr_recall_exec_and_record(s); break;
		case 5: mlr_recall_undo(); break;
		case 6: mlr_recall_undo_and_record(); break;
		case 7: mlr_recall_clear(s); break;
		}
	}
	else if (!strcmp(n, "evt")) { if (b >= 0 && b < MLR_NUM_TRACKS) dispatch(a, b, c, d); }
	else if (!strcmp(n, "group")) {
		/* main.cpp group join: members leave their groups, then share the mask */
		uint8_t m = (uint8_t)(a & 0x3F);
		int pc = 0;
		for (int u = 0; u < 6; u++) pc += (m >> u) & 1;
		if (pc >= 2) {
			for (int u = 0; u < 6; u++) if (m & (1u << u)) mlr_leave_group(u);
			for (int u = 0; u < 6; u++) if (m & (1u << u)) mlr_track_groups[u] = m;
		}
	}
	else if (!strcmp(n, "dissolve")) {
		if (tv) { uint8_t old = mlr_track_groups[t]; for (int u = 0; u < 6; u++) if (old & (1u << u)) mlr_track_groups[u] = (uint8_t)(1u << u); }
	}
	else if (!strcmp(n, "leave")) mlr_leave_group(t);
	else if (!strcmp(n, "gate")) { if (tv) mlr_gate_mode[t] = b != 0; }
	else if (!strcmp(n, "splice")) { if (tv) mlr_tracks[t].splice_q16 = (uint16_t)b; }
	else if (!strcmp(n, "panen")) mlr_pan_enabled = a != 0;
	else if (!strcmp(n, "master")) mlr_master_level_raw = (uint16_t)(a & 4095);
	else if (!strcmp(n, "dub")) mlr_dub_q8 = (uint16_t)(a > 256 ? 256 : a < 0 ? 0 : a);
	else if (!strcmp(n, "set")) {
		switch (a) {
		case 0: mlr_rot_range_pct = (uint8_t)(b < 1 ? 1 : b > 100 ? 100 : b); break;
		case 1: mlr_cv2_mode = (uint8_t)(b & 1); break;
		case 2: mlr_cv1_target = (uint8_t)(b & 0x3F); break;
		case 3: mlr_cv2_target = (uint8_t)(b & 0x3F); break;
		case 4: mlr_monitor_mode = b ? MLR_MON_ALWAYS : MLR_MON_OFF; break;
		case 5: mlr_rec_flow = (uint8_t)(b & 1); break;
		case 6: mlr_rec_overdub = (uint8_t)(b & 1); break;
		case 7: mlr_input_mode = (uint8_t)(b & 1); break;
		}
	}
	else {
		fprintf(stderr, "unknown op '%s'\n", n);
		exit(1);
	}
}

/* ------------------------------------------------------------------ */
/* Generator                                                          */
/* ------------------------------------------------------------------ */

static op_t queue[16];
static int q_n, q_i;

static void push(const char *name, int a, int b, int c, int d)
{
	if (q_n >= 16) return;
	op_t *o = &queue[q_n++];
	snprintf(o->name, sizeof o->name, "%s", name);
	o->a = a; o->b = b; o->c = c; o->d = d;
}

static int pick_track(void)
{
	if (chance(15)) return chance(500) ? -1 : MLR_NUM_TRACKS;  /* the API must ignore these */
	int with[6], k = 0;
	for (int t = 0; t < 6; t++) if (mlr_tracks[t].has_content) with[k++] = t;
	if (k && chance(750)) return with[rn(k)];
	return rn(6);
}

static int wait_len(void)
{
	int r = rn(100);
	if (r < 50) return rn(MLR_SAMPLE_RATE_HZ / 10);
	if (r < 85) return rn(MLR_SAMPLE_RATE_HZ);
	return rn(MLR_SAMPLE_RATE_HZ * 4);
}

static void gen_op(void)
{
	q_n = q_i = 0;
	int t = pick_track();
	int recording = mlr_rec_track >= 0;
	struct { const char *n; int w; } W[] = {
		{"rec", recording ? 0 : 45}, {"recstop", recording ? 90 : 4}, {"od", 30},
		{"cut", 120}, {"cuts", 20}, {"ccut", 40}, {"resume", 25}, {"stop", 50}, {"gstop", 15},
		{"loop", 40}, {"cloop", 15}, {"clrloop", 30}, {"speed", 40}, {"speedf", 20}, {"speedn", 15},
		{"rev", 40}, {"vol", 20}, {"pan", 20}, {"pancv", 10}, {"lpf", 20}, {"lpfpos", 15}, {"lpfmask", 8},
		{"chan", 10}, {"clear", 12}, {"rewrite", 5}, {"copy", 15}, {"samplemgr", 3}, {"save", 15},
		{"reset", 2}, {"reboot", 5}, {"pat", 40}, {"evt", 40}, {"recall", 30}, {"group", 10},
		{"dissolve", 5}, {"leave", 5}, {"gate", 6}, {"splice", 15}, {"panen", 3}, {"master", 5},
		{"dub", 15}, {"set", 10}, {"audio", 40}, {"io", 20}, {"quiesce", 15}, {"power", 8},
	};
	int total = 0, nw = (int)(sizeof W / sizeof W[0]);
	for (int i = 0; i < nw; i++) total += W[i].w;
	int r = rn(total), i = 0;
	while (r >= W[i].w) r -= W[i++].w;
	const char *n = W[i].n;
	int col = rn(16);

	if (!strcmp(n, "rec"))  /* stereo takes only in the stereo input mode */
		push("rec", t, rn(2), chance(700), mlr_input_mode == MLR_INPUT_STEREO && chance(600) ? 2 : rn(2));
	else if (!strcmp(n, "od")) {
		if (chance(800)) {  /* make the track eligible first */
			push("clrloop", t, 0, 0, 0); push("speed", t, 0, 0, 0); push("rev", t, 0, 0, 0);
			push("splice", t, 0, 0, 0); push("gate", t, 0, 0, 0);
			push("wait", rr(100, 6000), 0, 0, 0);
		}
		if (chance(300)) push("dub", chance(500) ? 256 : rr(0, 256), 0, 0, 0);
		push("od", t, 0, 0, 0);
	}
	else if (!strcmp(n, "cut") || !strcmp(n, "ccut") || !strcmp(n, "resume")) push(n, t, col, 0, 0);
	else if (!strcmp(n, "cuts")) push(n, t, rn(1001), 0, 0);
	else if (!strcmp(n, "loop") || !strcmp(n, "cloop")) push(n, t, col, rn(16), 0);
	else if (!strcmp(n, "speed")) push(n, t, rr(-4, 4), 0, 0);
	else if (!strcmp(n, "speedf") || !strcmp(n, "speedn")) push(n, t, chance(100) ? rr(0, 2000) : rr(64, 1024), 0, 0);
	else if (!strcmp(n, "rev")) push(n, t, rn(2), 0, 0);
	else if (!strcmp(n, "vol")) push(n, t, rr(-1, 5), 0, 0);
	else if (!strcmp(n, "pan")) push(n, t, rr(-8, 8), 0, 0);
	else if (!strcmp(n, "pancv")) push(n, t, rr(-4000, 4000), 0, 0);
	else if (!strcmp(n, "lpf")) push(n, t, rr(-1, 5), 0, 0);
	else if (!strcmp(n, "lpfpos")) push(n, t, rn(5 << 20), 0, 0);
	else if (!strcmp(n, "lpfmask")) push(n, rn(64), rn(5 << 20), 0, 0);
	else if (!strcmp(n, "chan")) push(n, t, rr(0, 3), 0, 0);
	else if (!strcmp(n, "copy")) push(n, t, rn(64), 0, 0);
	else if (!strcmp(n, "pat")) push(n, rn(6), rr(-1, MLR_NUM_PATTERNS), 0, 0);
	else if (!strcmp(n, "recall")) push(n, rn(8), rr(-1, MLR_NUM_RECALLS), 0, 0);
	else if (!strcmp(n, "evt")) {
		static const int types[] = { MLR_EVT_CUT, MLR_EVT_STOP, MLR_EVT_START, MLR_EVT_SPEED, MLR_EVT_REVERSE,
		                             MLR_EVT_LOOP, MLR_EVT_LOOP_CLR, MLR_EVT_VOLUME, MLR_EVT_PAN, MLR_EVT_LPF,
		                             MLR_EVT_PAT_PLAY, MLR_EVT_PAT_STOP, MLR_EVT_RECALL, MLR_EVT_RECALL_UNDO,
		                             MLR_EVT_MASTER };
		int ty = types[rn((int)(sizeof types / sizeof types[0]))];
		int tt = rn(6), pa = col, pb = rn(16);
		if (ty == MLR_EVT_SPEED) pa = rr(-3, 3);
		else if (ty == MLR_EVT_REVERSE) pa = rn(2);
		else if (ty == MLR_EVT_VOLUME) pa = rn(5);
		else if (ty == MLR_EVT_PAN) pa = rr(-6, 6);
		else if (ty == MLR_EVT_LPF) pa = rn(5);
		else if (ty == MLR_EVT_PAT_PLAY || ty == MLR_EVT_PAT_STOP) tt = rn(MLR_NUM_PATTERNS);
		else if (ty == MLR_EVT_RECALL) tt = rn(MLR_NUM_RECALLS);
		else if (ty == MLR_EVT_MASTER) { tt = rn(16); pa = rn(256) - 128; }
		push(n, ty, tt, pa, pb);
	}
	else if (!strcmp(n, "group")) push(n, rn(64), 0, 0, 0);
	else if (!strcmp(n, "gate") || !strcmp(n, "panen")) push(n, t, rn(2), 0, 0);
	else if (!strcmp(n, "splice")) push(n, t, chance(400) ? 0 : rn(65536), 0, 0);
	else if (!strcmp(n, "master")) push(n, rn(4096), 0, 0, 0);
	else if (!strcmp(n, "dub")) push(n, chance(300) ? 256 : rn(257), 0, 0, 0);
	else if (!strcmp(n, "set")) push(n, rn(8), rn(101), 0, 0);
	else if (!strcmp(n, "power")) push(n, chance(150) ? 0 : chance(500) ? rr(1, 12) : rr(1, 600), rn(1 << 30), 0, 0);
	else if (!strcmp(n, "audio")) {
		int k = rn(AU_KINDS);
		int p1 = 0, p2 = 0;
		if (k == AU_SINE) { p1 = rr(20, 12000); p2 = chance(200) ? 32767 : rn(32768); }
		else if (k == AU_NOISE) p1 = chance(200) ? 32768 : rn(32769);
		else if (k == AU_SQUARE) p1 = rr(1, 400);
		else if (k == AU_DC) p1 = chance(500) ? (chance(500) ? 32767 : -32768) : rr(-32768, 32767);
		else if (k == AU_CLICKS) { p1 = rr(1, 2000); p2 = rn(2); }
		push(n, k, p1, p2, rn(1 << 30));
	}
	else if (!strcmp(n, "io")) {
		int r2 = rn(10);
		if (r2 < 2) push(n, 0, 1, 0, 0);            /* core 1 stalled */
		else if (r2 < 4) push(n, 1, rr(2, 64), 0, 0); /* crawling */
		else push(n, rr(1, 6), 1, 0, 0);
		if (r2 < 4) { push("wait", rn(MLR_SAMPLE_RATE_HZ / 2), 0, 0, 0); push("io", rr(1, 6), 1, 0, 0); }
	}
	else push(n, t, 0, 0, 0);

	if (chance(600)) push("wait", wait_len(), 0, 0, 0);
}

/* ------------------------------------------------------------------ */
/* Main                                                               */
/* ------------------------------------------------------------------ */

static void record_hist(const op_t *o)
{
	snprintf(hist[hist_n % HIST], sizeof hist[0], "%s %d %d %d %d", o->name, o->a, o->b, o->c, o->d);
	hist_n++;
	if (dump_f) fprintf(dump_f, "%s %d %d %d %d\n", o->name, o->a, o->b, o->c, o->d);
}

static void run_op(const op_t *o)
{
	record_hist(o);
	if (setjmp(pl_jmp) == 0) {
		pl_in_op = 1;
		exec_op(o);
		pl_in_op = 0;
		cand_od_note();  /* a cut during Finish commits the overdub */
	} else {
		power_reload();
	}
	check_map("slot-map");
	check_counters();
	check_bounded_state();
	check_idle(0);
	step_no++;
}

int main(int argc, char **argv)
{
	long nops = 2000;
	const char *dump = NULL, *replay = NULL;
	int lat = -1;
	strcpy(ignore_kinds, ",");
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-s") && i + 1 < argc) seed = strtoull(argv[++i], NULL, 0);
		else if (!strcmp(argv[i], "-n") && i + 1 < argc) nops = atol(argv[++i]);
		else if (!strcmp(argv[i], "-o") && i + 1 < argc) dump = argv[++i];
		else if (!strcmp(argv[i], "-r") && i + 1 < argc) replay = argv[++i];
		else if (!strcmp(argv[i], "-l") && i + 1 < argc) lat = atoi(argv[++i]);
		else if (!strcmp(argv[i], "-i") && i + 1 < argc) {
			snprintf(ignore_kinds, sizeof ignore_kinds, ",%s,", argv[++i]);
		}
		else if (!strcmp(argv[i], "-q")) quiet = 1;
		else { fprintf(stderr, "usage: monkey [-s seed] [-n ops] [-o ops.txt] [-r ops.txt] [-l 0|1] [-i kinds] [-a bugs] [-q]\n"); return 1; }
	}
	/* hash the seed: splitmix streams of nearby states overlap */
	rs = seed ^ 0x5DEECE66Dull;
	for (int i = 0; i < 4; i++) rs = rnd() ^ (seed * 0xD1B54A32D192ED03ull);
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		model[t].s = calloc(MLR_MAX_SAMPLES + 8, sizeof(int16_t));
	recm = calloc(MLR_MAX_SAMPLES + 8, sizeof(int16_t));
	if (dump) { dump_f = fopen(dump, "w"); if (!dump_f) { perror(dump); return 1; } }

	dbg_ur = getenv("MONKEY_URDBG") != NULL;
	dbg_er = getenv("MONKEY_ERDBG") != NULL;
	if (getenv("MONKEY_READ_NS")) read_ns = (uint64_t)atol(getenv("MONKEY_READ_NS"));
	dbg_od = getenv("MONKEY_ODDBG") ? atol(getenv("MONKEY_ODDBG")) : 0;
	memset(sim_flash, 0xFF, sizeof sim_flash);
	guard_fill();
	mlr_init();
	mlr_pan_enabled = true;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) { model[t].known = 1; model[t].n = 0; model[t].ch = 1; }  /* empty, no header */
	cand_reset();
	ctr_prev = ctr_now();

	if (replay) {
		FILE *f = fopen(replay, "r");
		if (!f) { perror(replay); return 1; }
		char line[200];
		while (fgets(line, sizeof line, f)) {
			op_t o = { "", 0, 0, 0, 0 };
			if (line[0] == '#' || sscanf(line, "%15s %d %d %d %d", o.name, &o.a, &o.b, &o.c, &o.d) < 1) continue;
			run_op(&o);
		}
		fclose(f);
	} else {
		op_t o = { "lat", 0, 0, 0, 0 };
		o.a = lat >= 0 ? lat : (int)(rnd() & 1);
		run_op(&o);
		while (step_no < nops) {
			gen_op();
			for (q_i = 0; q_i < q_n; q_i++) run_op(&queue[q_i]);
		}
	}

	/* wind down: stop any take, everything must go idle and check out */
	op_t fin = { "quiesce", 0, 0, 0, 0 };
	if (mlr_rec_track >= 0 || mlr_od_state != MLR_OD_IDLE) { op_t s = { "recstop", 0, 0, 0, 0 }; run_op(&s); }
	run_op(&fin);
	check_idle(1);
	if (dump_f) fclose(dump_f);

	ctr_t c = ctr_now();
#if MLR_ERASE_SUSPEND
	long bg_erases = sim_sus_erases;
#else
	long bg_erases = 0;
#endif
	printf("ok seed=%llu steps=%ld sim=%.1fs lat=%d takes=%ld stereo_takes=%ld od_sessions=%ld od_passes=%u commits=%u junctions=%u "
	       "od_lands=%u od_skips=%u copies=%ld reboots=%ld power=%ld torn=%ld full_checks=%ld spare_checks=%ld erases=%u "
	       "bg_erases=%ld programs=%u underruns=%u drops=%u warn=%ld ignored=%ld%s%s\n",
	       seed, step_no, now_ns / 1e9, lat_on, n_takes, n_stereo_takes, n_od_sessions, mlr_sim_overdub_passes,
	       mlr_sim_overdub_commits, mlr_sim_overdub_junctions, mlr_sim_overdub_lands, mlr_sim_overdub_skips,
	       n_copies, n_reboots, n_power, n_power_torn, n_full_checks, n_spare_checks, n_erase, bg_erases,
	       n_program, c.ur, c.drops, n_warn, ignored_count,
	       ignored_count ? " first_ignored=" : "", ignored_count ? ignored_first : "");
	(void)n_od_passes_seen; (void)n_scene_checks;
	return 0;
}
