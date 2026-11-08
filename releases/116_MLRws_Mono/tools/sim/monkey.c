/*
 * Monkey (random) test of the MLRws engine (mlr.c) on the host.
 *
 * Like sim.c, the flash chip is a RAM array and core 1's mlr_io_task() runs
 * between output samples, single-threaded and deterministic. Instead of a
 * fixed scenario, a seeded generator drives the public engine API (mlr.h)
 * the way main.cpp does: record/stop, overdub, cuts, stops, loops, speed,
 * reverse, pan, filter, volume, copy, clear, patterns, recalls, groups,
 * scene save and reboot, sample-manager rescans, random input audio and
 * random core-1 starvation, with random waits in between.
 *
 * After every op (and some checks after every sample) it checks invariants:
 * playheads and loops inside the track, ring indices sane, output silent
 * when nothing plays, no flash write outside the track/scene area or over
 * unerased bytes, guard bytes intact, counters quiet unless core 1 was
 * starved, RAM track state matching the headers in flash, the audio in
 * flash matching a model of what was recorded (the ADPCM codes and
 * keyframes of each take, plus overdub passes; adpcm_model.h), scene
 * save + reboot restoring the state.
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
#include "hardware/flash.h"
#include "pico/time.h"
#include "mlr.h"
#include "sim_counters.h"
#include "adpcm_model.h"

/* ------------------------------------------------------------------ */
/* Engine environment (what sim.c provides)                           */
/* ------------------------------------------------------------------ */

uint8_t sim_flash[SIM_FLASH_BYTES];
uint32_t mlr_sim_pcm_underruns[6];
uint32_t mlr_sim_rec_page_drops;
uint32_t mlr_sim_wrap_fades;
int (*mlr_sim_preview_hold)(int t);
void (*mlr_sim_fill_hook)(int t, uint32_t i);
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;

static uint64_t now_ns;
#define SAMPLE_NS (1000000000ull / MLR_SAMPLE_RATE_HZ)
uint32_t time_us_32(void) { return (uint32_t)(now_ns / 1000u); }

void mlr_event_playback_hook(const mlr_event_t *e) { (void)e; }

#define SCENE_END   (MLR_SCENE_OFFSET + MLR_SCENE_SECTORS * MLR_SECTOR_SIZE)
#define AREA_START  MLR_FIRMWARE_RESERVE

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

static int lat_on;
static uint64_t c1_busy_ns;
static int flash_dirty = 1;
static uint32_t n_erase, n_program;

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES)
		fail("flash-align", "erase %u +%zu", off, count);
	if (off < AREA_START || off + count > SCENE_END)
		fail("flash-oob", "erase %u +%zu outside the track/scene area [%u, %u)", off, count,
		     (unsigned)AREA_START, (unsigned)SCENE_END);
	memset(&sim_flash[off], 0xFF, count);
	flash_dirty = 1;
	n_erase++;
	if (lat_on) c1_busy_ns += 45000000ull * (count / FLASH_SECTOR_SIZE);
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES)
		fail("flash-align", "program %u +%zu", off, count);
	if (off < AREA_START || off + count > SCENE_END)
		fail("flash-oob", "program %u +%zu outside the track/scene area", off, count);
	for (size_t i = 0; i < count; i++) {
		if ((sim_flash[off + i] & data[i]) != data[i])
			fail("flash-overprogram", "program at %u+%zu over unerased byte %02x (new %02x)",
			     off, i, sim_flash[off + i], data[i]);
		sim_flash[off + i] &= data[i];
	}
	flash_dirty = 1;
	n_program++;
	if (lat_on) c1_busy_ns += 700000ull * (count / FLASH_PAGE_SIZE);
}

static uint8_t guard_pat(uint32_t i) { return (uint8_t)(i * 131u + 7u); }

static void guard_fill(void)
{
	for (uint32_t i = 0; i < AREA_START; i++) sim_flash[i] = guard_pat(i);
	for (uint32_t i = SCENE_END; i < SIM_FLASH_BYTES; i++) sim_flash[i] = guard_pat(i);
}

static void guard_check(void)
{
	for (uint32_t i = 0; i < AREA_START; i++)
		if (sim_flash[i] != guard_pat(i)) fail("guard", "firmware area byte %u changed", i);
	for (uint32_t i = SCENE_END; i < SIM_FLASH_BYTES; i++)
		if (sim_flash[i] != guard_pat(i)) fail("guard", "byte %u after the scene changed", i);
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

/* ------------------------------------------------------------------ */
/* Model of each track's audio                                        */
/* ------------------------------------------------------------------ */

typedef struct {
	int known;      /* 1 = m is what flash must hold once idle */
	amodel_t m;
} model_t;
static model_t model[MLR_NUM_TRACKS];
static apass_t od_pass;          /* the overdub pass the model follows */
static int od_pass_t = -1;       /* its track, -1 = none */
static int16_t *recm;           /* the take being recorded (16-bit scale input) */
static uint32_t recm_n;
static int recm_track = -1;
static uint8_t copy_tracks;     /* source + targets of the last copy */
static uint32_t rec_accum;
static long n_takes, n_od_sessions, n_copies, n_reboots, n_full_checks, n_scene_checks;
static long n_od_passes_seen;

static void model_take(int t, const int16_t *s, uint32_t n)
{
	model[t].known = 1;
	amodel_take(&model[t].m, s, n);
}

/* The overdub session the model follows has ended (a commit at the end of
 * a pass, or early): the keyframes the pass reached replace the old ones. */
static void od_model_sync(void)
{
	if (od_pass_t >= 0 && (mlr_od_state < MLR_OD_ACTIVE || mlr_od_track != od_pass_t)) {
		apass_end(&od_pass, &model[od_pass_t].m);
		od_pass_t = -1;
	}
}

/* ------------------------------------------------------------------ */
/* Core 1 schedule, starvation                                        */
/* ------------------------------------------------------------------ */

static int io_num = 4, io_den = 1;
static int io_acc;
static uint64_t starve_until_ns;   /* counters may grow until then */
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
		if (avail > MLR_RING_SAMPLES)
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
	if (!active_before && !any_active() && (l || r))
		fail("output-nonzero", "output %d %d with no track playing", l, r);
}

static void sample_tick(void)
{
	int16_t x = audio_next();

	/* main.cpp ProcessSample: the take, then the mixer */
	if (mlr_rec_track >= 0 && mlr_rec_track == mlr_od_track) {
		int v = x >> 4;
		mlr_od_input = (int16_t)v;
	} else if (mlr_rec_track >= 0) {
		int t = mlr_rec_track;
		uint16_t spd = mlr_tracks[t].speed_frac;
		if (spd > 256u) spd = 256u;
		rec_accum += spd;
		while (rec_accum >= 256) {
			rec_accum -= 256;
			uint32_t p0 = mlr_get_rec_progress();
			mlr_record_sample16(x);
			uint32_t p1 = mlr_get_rec_progress();
			if (p1 == p0 + 1) {
				if (recm_track == t && recm_n < MLR_MAX_SAMPLES + 4) recm[recm_n++] = x;
			} else if (p1 != p0) {
				fail("rec-progress", "progress %u -> %u after one sample", p0, p1);
			}
			if (p1 >= MLR_MAX_SAMPLES) {
				do_stop_record();
				rec_accum = 0;
				break;
			}
		}
	}

	/* overdub bookkeeping around the mixer */
	od_model_sync();
	int odt = mlr_od_track;
	uint8_t st = mlr_od_state;
	uint32_t p0 = 0;
	if (odt >= 0) p0 = mlr_tracks[odt].playhead;
	uint32_t drops0 = mlr_sim_rec_page_drops, starves0 = mlr_sim_overdub_starves;
	uint32_t cj0 = mlr_sim_overdub_commits + mlr_sim_overdub_junctions;
	int16_t in12 = mlr_od_input;
	uint16_t dub = mlr_dub_q8;
	int16_t ring_old = 0;

	int act0 = any_active();
	int16_t r, l = mlr_play_mix_dual(&r);

	if (odt >= 0 && st != MLR_OD_IDLE) {
		int began = st == MLR_OD_WAIT &&
		            (mlr_od_state >= MLR_OD_ACTIVE ||
		             (mlr_od_state == MLR_OD_IDLE && mlr_sim_overdub_commits + mlr_sim_overdub_junctions != cj0));
		int od_now = st >= MLR_OD_ACTIVE || began;
		/* od_step consumed exactly one ring sample: the one just behind pcm.r
		 * (a start seek may have moved pcm.r inside this mixer call) */
		ring_old = mlr_tracks[odt].pcm.buf[((mlr_tracks[odt].pcm.r - 1u) % MLR_RING_SAMPLES) * MLR_NUM_CHANNELS];
		/* a pass begins at sample 0 (od_try_begin), which a start seek may
		 * only have handed over inside this very mixer call */
		if (began) {
			p0 = 0;
			od_pass_t = -1;
			if (model[odt].known) { apass_begin(&od_pass, &model[odt].m); od_pass_t = odt; }
		}
		if (dbg_od && (p0 < 2 || p0 + 2 >= model[odt].m.n || st != mlr_od_state ||
		               (dbg_od > 1 && p0 + 3 >= (uint32_t)dbg_od && p0 <= (uint32_t)dbg_od + 3)))
			fprintf(stderr, "od step %ld t%d p0 %u st %u->%u began %d now %d ph %u in %d dub %u ring_old %d drops %u->%u starves %u->%u known %d n %u\n",
			        step_no, odt, p0, st, mlr_od_state, began, od_now, mlr_tracks[odt].playhead, in12, dub, ring_old,
			        drops0, mlr_sim_rec_page_drops, starves0, mlr_sim_overdub_starves, model[odt].known, model[odt].m.n);
		if (od_now && mlr_od_state >= MLR_OD_ACTIVE && mlr_get_rec_progress() != mlr_tracks[odt].playhead)
			fail("od-sync", "overdub track %d: packer at sample %u, playhead at %u", odt,
			     mlr_get_rec_progress(), mlr_tracks[odt].playhead);
		if (od_now && mlr_sim_overdub_starves == starves0 && mlr_sim_rec_page_drops == drops0 &&
		    model[odt].known && od_pass_t == odt) {
			amodel_t *m = &model[odt].m;
			if (p0 >= m->n)
				fail("od-model", "overdub packed sample %u of track %d (model length %u)", p0, odt, m->n);
			else if (p0 != od_pass.pos)
				fail("od-model", "overdub track %d packed sample %u, the pass is at %u", odt, p0, od_pass.pos);
			else {
				/* no handoff can move an overdub track's read index, so the
				 * ring sample under pcm.r was the one packed */
				int16_t old = apass_old(&od_pass, m, p0);
				if (ring_old != old)
					fail("od-ring", "overdub track %d sample %u: ring holds %d, the track holds %d (pass %u)",
					     odt, p0, ring_old, old, mlr_sim_overdub_passes);
				apass_put(&od_pass, m, p0, st != MLR_OD_FINISH ? amodel_od_mix(old, in12, dub) : old);
				if (p0 + 1 == m->n) {  /* end of pass: the next one starts from keyframe 0 */
					apass_end(&od_pass, m);
					apass_begin(&od_pass, m);
				}
			}
		}
	}
	od_model_sync();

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
			if (c1_busy_ns) { io_acc = 0; break; }
		}
	}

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
		fprintf(stderr, "trace %.6f t%d play %d sp %d ph %u len %u loop %d [%u,%u) rev %d spd %u acc %u ring %u..%u fill %u/%u seekp %d hand %d xf %d flags %x out %d %d lpf g %u pos %u s %d %d %d %d vol %u pan %u/%u\n",
		        now_ns / 1e9, trace_t, tr->playing, tr->stop_pending, tr->playhead, tr->length_samples, tr->loop_active,
		        tr->loop_start_sample, tr->loop_end_sample, tr->reverse, tr->speed_frac, tr->speed_accum, tr->pcm.r, tr->pcm.w,
		        tr->fill_code_pos, tr->fill_sample_pos, tr->fill_seek_pending, tr->seek_handoff_pending,
		        tr->seek_xfade_active, tr->transition_flags, l, r, tr->lpf_g, tr->lpf_pos, tr->lpf_s[0], tr->lpf_s[1],
		        tr->lpf_s[2], tr->lpf_s[3], tr->volume_frac, tr->pan_gl_cur, tr->pan_gr_cur);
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

/* mlr_init's test for a track with audio */
static int header_ok(const mlr_track_header_t *h)
{
	return h->magic == MLR_MAGIC && h->sample_count > 0 && h->sample_count <= MLR_MAX_SAMPLES &&
	       h->num_keyframes <= MLR_MAX_KEYFRAMES;
}

static void check_track_flash(int t)
{
	const mlr_track_t *tr = &mlr_tracks[t];
	const mlr_track_header_t *h = (const mlr_track_header_t *)&sim_flash[MLR_TRACK_OFFSET(t)];
	int ok = header_ok(h);
	if (tr->has_content != ok)
		fail("ram-flash", "track %d: RAM has_content %d, flash header %s (magic %08x count %u bytes %u), RAM length %u",
		     t, tr->has_content, ok ? "valid" : "invalid", h->magic, h->sample_count, h->adpcm_bytes, tr->length_samples);
	if (!ok) return;
	if (h->sample_count != tr->length_samples || h->adpcm_bytes != tr->length_bytes ||
	    h->num_keyframes != tr->num_keyframes)
		fail("ram-flash", "track %d: header %u samples %u bytes %u keyframes, RAM %u / %u / %u", t, h->sample_count,
		     h->adpcm_bytes, h->num_keyframes, tr->length_samples, tr->length_bytes, tr->num_keyframes);
	if (h->adpcm_bytes < adpcm_bytes_for(h->sample_count) || h->adpcm_bytes > MLR_AUDIO_SIZE)
		fail("ram-flash", "track %d: %u samples in %u bytes", t, h->sample_count, h->adpcm_bytes);
	if (!model[t].known) return;
	const amodel_t *m = &model[t].m;
	if (m->n != tr->length_samples)
		fail("take-length", "track %d: %u samples stored, %u recorded", t, tr->length_samples, m->n);
	if (m->nkf != h->num_keyframes)
		fail("audio", "track %d: %u keyframes stored, %u expected", t, h->num_keyframes, m->nkf);
	uint32_t first = 0;
	long bad = amodel_compare(m, h, &sim_flash[MLR_TRACK_OFFSET(t) + MLR_HEADER_SIZE], &first);
	if (bad < 0)
		fail("audio", "track %d keyframe %u: flash %d/%d, expected %d/%d", t, first,
		     h->keyframes[first].ch[0].predictor, h->keyframes[first].ch[0].step_index,
		     m->kf[first].predictor, m->kf[first].step_index);
	if (bad > 0)
		fail("audio", "track %d sample %u of %u: flash code %02x, expected %02x (%ld codes differ)", t, first,
		     m->n, adpcm_code_at(&sim_flash[MLR_TRACK_OFFSET(t) + MLR_HEADER_SIZE], first), m->code[first], bad);
}

/* Everything idle: flash and RAM must agree. */
static void check_idle(int force)
{
	if (!quiescent()) return;
	if (!flash_dirty && !force) return;
	flash_dirty = 0;
	n_full_checks++;
	guard_check();
	for (int t = 0; t < MLR_NUM_TRACKS; t++) check_track_flash(t);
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

static void check_counters(void)
{
	ctr_t c = ctr_now();
	if (c.retries != ctr_prev.retries || c.failures != ctr_prev.failures)
		fail("verify", "flash verify retries %u failures %u (no flaky flash in the sim)", c.retries, c.failures);
	int grew = c.ur != ctr_prev.ur || c.drops != ctr_prev.drops || c.starves != ctr_prev.starves ||
	           c.overflows != ctr_prev.overflows;
	if (grew && now_ns >= starve_until_ns) {
		char m[200];
		snprintf(m, sizeof m, "underruns +%u, page drops +%u, overdub starves +%u overflows +%u without starvation",
		         c.ur - ctr_prev.ur, c.drops - ctr_prev.drops, c.starves - ctr_prev.starves,
		         c.overflows - ctr_prev.overflows);
		if (lat_on) {
			/* with the latency model, core 1 really is busy for 45 ms per erase */
			if (!n_warn && !quiet) fprintf(stderr, "warning (latency model) step %ld: %s\n", step_no, m);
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
			if (tr->lpf_s[k] >= (1 << 23) || tr->lpf_s[k] <= -(1 << 23))
				fail("filter-range", "track %d ladder state %d = %d (lpf_mul range is 2^23), cutoff pos %u G %u",
				     t, k, tr->lpf_s[k], tr->lpf_pos, tr->lpf_g);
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
	uint16_t master, dub; uint8_t rot, cv2, cv1t, cv2t, mon, flow, od;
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
	s->flow = mlr_rec_flow; s->od = mlr_rec_overdub;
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
	CMP(mon, "%u"); CMP(flow, "%u"); CMP(od, "%u");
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
			model_take(t, recm, stored);
			n_takes++;
		}
		recm_track = -1;
	} else {
		mlr_stop_record();
	}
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
	(void)d;
	int t = a;
	int tv = t >= 0 && t < MLR_NUM_TRACKS;   /* valid track index */

	if (!strcmp(n, "wait")) run_samples(a);
	else if (!strcmp(n, "audio")) { au_kind = a % AU_KINDS; au_p1 = b; au_p2 = c; au_rng = (uint64_t)d * 2654435761u + 1u; au_phase = 0; }
	else if (!strcmp(n, "io")) { io_num = a; io_den = b > 0 ? b : 1; io_acc = 0; if (starved_now()) starve_until_ns = now_ns + 2000000000ull; }
	else if (!strcmp(n, "lat")) lat_on = a;
	else if (!strcmp(n, "trace")) { trace_t = a; trace_n = b; trace_skew = c; }
	else if (!strcmp(n, "peek")) {  /* debug: flash vs model at track a, samples b..b+c */
		if (tv) for (int q = b; q <= b + c && q >= 0 && (uint32_t)q < model[t].m.n; q++)
			fprintf(stderr, "peek step %ld t%d [%d] flash code %02x model %02x (known %d) od %d/%u flushing %d\n", step_no, t, q,
			        adpcm_code_at(&sim_flash[MLR_TRACK_OFFSET(t) + MLR_HEADER_SIZE], (uint32_t)q), model[t].m.code[q],
			        model[t].known, mlr_od_track, mlr_od_state, mlr_flushing);
	}
	else if (!strcmp(n, "rec")) {
		/* main.cpp begin_record. c = 0: straight to mlr_start_record, even
		 * while flushing or copying (it must refuse then); 1: Direct flow /
		 * Pulse In 2 / switch / rig REC_START (they wait for !mlr_flushing). */
		if (tv && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE && (!c || !mlr_flushing)) {
			int copying = mlr_copying;
			if (b && mlr_tracks[t].playing) mlr_stop_track(t);  /* armed track stops first */
			mlr_start_record(t);
			if (mlr_rec_track == t) {
				recm_track = t; recm_n = 0; rec_accum = 0;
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
			if (mlr_overdub_start(t)) n_od_sessions++;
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
			if (changed && mlr_tracks[t].has_content) mlr_rewrite_track_header(t);
		}
	}
	else if (!strcmp(n, "clear")) {
		if (tv) {
			mlr_clear_track(t);
			if (recm_track != t) model[t].known = 0;
		}
	}
	else if (!strcmp(n, "rewrite")) mlr_rewrite_track_header(t);
	else if (!strcmp(n, "copy")) {
		if (tv) {
			uint8_t acc = mlr_copy_track_mask(t, (uint8_t)b);
			if (acc) { n_copies++; copy_tracks = (uint8_t)(acc | (1u << t)); }
			for (int u = 0; u < MLR_NUM_TRACKS; u++) {
				if (!(acc & (1u << u))) continue;
				if (model[t].known) { model[u].known = 1; amodel_copy(&model[u].m, &model[t].m); }
				else model[u].known = 0;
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
		case 7: break;  /* (input mode: the stereo firmware only) */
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
		{"dub", 15}, {"set", 10}, {"audio", 40}, {"io", 20}, {"quiesce", 15},
	};
	int total = 0, nw = (int)(sizeof W / sizeof W[0]);
	for (int i = 0; i < nw; i++) total += W[i].w;
	int r = rn(total), i = 0;
	while (r >= W[i].w) r -= W[i++].w;
	const char *n = W[i].n;
	int col = rn(16);

	if (!strcmp(n, "rec")) push("rec", t, rn(2), chance(700), 0);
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
	exec_op(o);
	od_model_sync();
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
		amodel_alloc(&model[t].m);
	recm = calloc(MLR_MAX_SAMPLES + 8, sizeof(int16_t));
	if (dump) { dump_f = fopen(dump, "w"); if (!dump_f) { perror(dump); return 1; } }

	dbg_ur = getenv("MONKEY_URDBG") != NULL;
	dbg_od = getenv("MONKEY_ODDBG") ? atol(getenv("MONKEY_ODDBG")) : 0;
	memset(sim_flash, 0xFF, sizeof sim_flash);
	guard_fill();
	mlr_init();
	mlr_pan_enabled = true;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) model[t].known = 1;  /* empty, no header */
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
	printf("ok seed=%llu steps=%ld sim=%.1fs lat=%d takes=%ld od_sessions=%ld od_passes=%u commits=%u junctions=%u "
	       "copies=%ld reboots=%ld full_checks=%ld erases=%u programs=%u underruns=%u drops=%u warn=%ld ignored=%ld%s%s\n",
	       seed, step_no, now_ns / 1e9, lat_on, n_takes, n_od_sessions, mlr_sim_overdub_passes,
	       mlr_sim_overdub_commits, mlr_sim_overdub_junctions, n_copies, n_reboots, n_full_checks,
	       n_erase, n_program, c.ur, c.drops, n_warn, ignored_count,
	       ignored_count ? " first_ignored=" : "", ignored_count ? ignored_first : "");
	(void)n_od_passes_seen; (void)n_scene_checks;
	return 0;
}
