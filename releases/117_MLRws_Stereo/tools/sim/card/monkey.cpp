/*
 * Card monkey: random grid gestures and module controls through the real
 * main.cpp (MLRCard) around the real engine, on the host card
 * (tools/sim/card: flash chip in RAM with the card's timing, core 1's
 * mlr_io_task between samples, a virtual 16x8 grid).
 *
 * A seeded generator, modelled on the hardware monkey (tools/rig/monkey.py),
 * plays the card: taps, holds, two-key loops, flurries, records (Direct and
 * Switch flow, Pulse In 2 gates, the rig's REC_START), cuts while recording,
 * overdub and flow toggles, overdubs (Overdub mode, either lane's key in
 * dual mono, the dub level keys, the unlit key mid-pass; Replace mode, the
 * other lane's key, refused on a reversed track), page switches, mixer,
 * filter, balance, pan mode
 * (dual mono), reverse, speed, play / gate / group keys, patterns, recalls,
 * DELETE combos (clear, ALT + REC monitor, the 5 s reset), the arm-key copy
 * gesture, the master row, the rig's commands (PLAY, STOP, LOOP, PAN, LPF,
 * OVERDUB, DEFAULTS, CV, SPLICE, TOUCH), and the module: knobs, switch moves,
 * Pulse In 1 / 2, CV In 1 / 2, jacks plugged and pulled, the input tones,
 * clean power cycles (scene round trip), power cuts at random times or in
 * the middle of a flash write, and boots with the switch held Down (input
 * mode swap).
 *
 * A power cycle is a fresh process: each boot is a fork() of the pristine
 * parent, so every static in main.cpp and mlr.c starts as on a real power-up;
 * the flash, the knobs / jacks / switch and the generator state live in a
 * shared mapping. A cut in a flash write leaves it half done (sim_card.c).
 *
 * Checked all the time (exit 3, "FAIL kind=<kind> ..."): no playback
 * underrun (seek waits are counted apart, the longest <= 20 ms), no record
 * page drop, overdub overflow or flash verify retry; no flash write outside
 * the scene / slot area or over unerased bytes; nothing stuck (a flush, a
 * scene save, a copy, an overdub finishing, a REC_START waiting, a Direct
 * arm that hears its input, a cut's seek or fade on a playing track, the
 * grid redraw); row 0's LEDs as the engine state says (flow, record mode,
 * monitor, pattern and recall keys); a refused overdub leaving the track's
 * lane, lane pan bit and pan as before its arm; no pattern playing with
 * loop length 0; the rig's rec_state against what
 * REC_START then does; engine idle: six distinct track slots and a spare,
 * old headers only in the spare, the spare erased when it says ready, each
 * track's RAM state as its header in flash, and a fresh take's audio in
 * flash as main.cpp fed it (mlr_record_frame16, 12-bit); after a clean
 * power cycle the scene as it was saved; after a power cut each track
 * holding what it held or what the write in progress was making, whole.
 *
 *   monkey [-s seed] [-t minutes] [-o file] [-r file] [-q]
 *     -s seed     generator seed (default 1)
 *     -t minutes  simulated minutes (default 5)
 *     -o file     write the ops as they run (replayable)
 *     -r file     replay an ops file instead of generating
 *     -q          quiet: only the result line
 *
 * Exit: 0 ok ("ok seed=..."), 3 invariant failure ("FAIL kind=..."), other:
 * a crash (sanitizer report). Run through monkey.py (seeds, replay, shrink,
 * the ops files in regress/). Half the seeds start in dual mono (a boot with the switch
 * held Down). Environment: MKWATCH=<track 0-5> prints each change of that
 * track's transport state and the main.cpp line whose engine call raised
 * its seek; MKDBG=1 the record starts / stops, clears and copies.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <vector>
#include "host_card.h"

/* main.cpp's calls into the engine that change track audio go through the
 * monkey's model first (defined below). */
static void mon_record_frame16(int16_t l, int16_t r);
static void mon_stop_record(void);
static void mon_stop_record_now(void);
static void mon_start_record(int t);
static void mon_start_record_ch(int t, uint32_t ch);
static void mon_clear_track(int t);
static bool mon_rewrite_track_header(int t);
static uint8_t mon_copy_track_mask(int src, uint8_t mask);
static bool mon_overdub_start(int t);
static void mon_rescan_track(int t);
/* MKWATCH=<track>: name the main.cpp line whose engine call raised the
 * track's seek flag */
#include <type_traits>
static int watch_t = getenv("MKWATCH") ? atoi(getenv("MKWATCH")) : -1;
template <typename F, typename... A> static auto seekw(const char *nm, int line, F f, A... a)
{
	bool f0 = watch_t >= 0 && mlr_tracks[watch_t].fill_seek_pending;
	auto post = [&] {
		if (watch_t >= 0 && !f0 && mlr_tracks[watch_t].fill_seek_pending)
			fprintf(stderr, "  seek t%d raised by %s at main.cpp:%d\n", watch_t, nm, line);
	};
	if constexpr (std::is_void_v<decltype(f(a...))>) { f(a...); post(); }
	else { auto r = f(a...); post(); return r; }
}
#define mlr_cut(...) seekw("mlr_cut", __LINE__, ::mlr_cut, __VA_ARGS__)
#define mlr_choke_group_cut(...) seekw("mlr_choke_group_cut", __LINE__, ::mlr_choke_group_cut, __VA_ARGS__)
#define mlr_choke_group_resume(...) seekw("mlr_choke_group_resume", __LINE__, ::mlr_choke_group_resume, __VA_ARGS__)
#define mlr_choke_group_set_loop(...) seekw("mlr_choke_group_set_loop", __LINE__, ::mlr_choke_group_set_loop, __VA_ARGS__)
#define mlr_set_loop(...) seekw("mlr_set_loop", __LINE__, ::mlr_set_loop, __VA_ARGS__)
#define mlr_clear_loop(...) seekw("mlr_clear_loop", __LINE__, ::mlr_clear_loop, __VA_ARGS__)
#define mlr_set_reverse(...) seekw("mlr_set_reverse", __LINE__, ::mlr_set_reverse, __VA_ARGS__)
#define mlr_pattern_tick(...) seekw("mlr_pattern_tick", __LINE__, ::mlr_pattern_tick, __VA_ARGS__)
#define mlr_recall_task() seekw("mlr_recall_task", __LINE__, ::mlr_recall_task)
#define mlr_set_speed(...) seekw("mlr_set_speed", __LINE__, ::mlr_set_speed, __VA_ARGS__)
#define mlr_record_frame16 mon_record_frame16
#define mlr_stop_record mon_stop_record
#define mlr_stop_record_now mon_stop_record_now
#define mlr_start_record mon_start_record
#define mlr_start_record_ch mon_start_record_ch
#define mlr_clear_track mon_clear_track
#define mlr_rewrite_track_header mon_rewrite_track_header
#define mlr_copy_track_mask mon_copy_track_mask
#define mlr_overdub_start mon_overdub_start
#define mlr_rescan_track mon_rescan_track

#define naked noinline
#define __asm if (0) __asm__
#define main mlr_card_main
#define private public
#include "main.cpp"
#undef private
#undef main
#undef __asm
#undef naked
#undef mlr_record_frame16
#undef mlr_cut
#undef mlr_choke_group_cut
#undef mlr_choke_group_resume
#undef mlr_choke_group_set_loop
#undef mlr_set_loop
#undef mlr_clear_loop
#undef mlr_set_reverse
#undef mlr_pattern_tick
#undef mlr_recall_task
#undef mlr_set_speed
#undef mlr_stop_record
#undef mlr_stop_record_now
#undef mlr_start_record
#undef mlr_start_record_ch
#undef mlr_clear_track
#undef mlr_rewrite_track_header
#undef mlr_copy_track_mask
#undef mlr_overdub_start
#undef mlr_rescan_track
#include "sim_card.h"
#include "sim_counters.h"
#include "pcm12.h"

uint32_t time_us_32(void) { return (uint32_t)(sim_now_ns / 1000u); }

/* ------------------------------------------------------------------ */
/* Ops                                                                */
/* ------------------------------------------------------------------ */

/* One primitive, as written to / read from an ops file:
 *   g name          gesture marker (no action; the shrinker's blocks)
 *   w s             idle s seconds
 *   k x y z         grid key (then 1.5 ms: one UI tick at least)
 *   c op t arg      rig command (rig.cmd: waits for the card to take it)
 *   r t             the rig's REC_START with its rec_state check
 *   n knob v        knob (0 Main, 1 X, 2 Y), 0..4095
 *   s pos           switch: 0 Down, 1 Middle, 2 Up
 *   j in v          jack plugged (1) / pulled (0): 0 In1 1 In2 2 CV1 3 CV2 4 P1 5 P2
 *   p i v           Pulse In i (0, 1) high / low
 *   v i val         CV In i, -2048..2047
 *   a i f amp       tone on audio input i (f 0 = noise, amp 0 = silence)
 *   P k seed        power cut: k = 0 now, else at the k-th flash write
 *   R               clean power cycle (save, then the scene must come back) */
struct Op { char c; char name[20]; double a[4]; };

static const int MAX_OPS = 400000;
static const int HIST = 60;

struct Cand { uint32_t n, ch, h; };
static const int NCAND = 12;

typedef struct {
	int8_t speed_shift[6]; uint8_t reverse[6], vol[6], lpf[6], has[6], loop[6];
	int8_t pan[6]; int lc0[6], lc1[6]; uint32_t len[6], bytes[6], ch[6];
	uint8_t groups[6], gate[6];
	uint16_t master, dub; uint8_t rot, cv2, cv1t, cv2t, mon, flow, od, inmode, takemono, clock_on, clock_bpm, clock_sync, clock_ext, clock_div;
	uint16_t pcount[MLR_NUM_PATTERNS]; uint32_t plen[MLR_NUM_PATTERNS];
	mlr_event_t pev[MLR_NUM_PATTERNS][MLR_PATTERN_MAX_EVENTS];
	uint16_t rcount[MLR_NUM_RECALLS]; uint8_t rhas[MLR_NUM_RECALLS];
	mlr_event_t rev[MLR_NUM_RECALLS][MLR_PATTERN_MAX_EVENTS];
	int full;  /* track params compared too (no pattern playing at the save) */
} scene_snap_t;

/* Across power cycles (shared with every boot's process). */
struct Shared {
	uint8_t flash[SIM_FLASH_BYTES];
	/* generator */
	uint64_t rng;
	unsigned long long seed;
	double mt, dur;          /* monkey time, s (all boots); the run's length */
	int replay;
	long nops, rp;           /* ops (replay: loaded; generate: written), next */
	Op hist[HIST];
	long hist_n;
	/* the module as the player left it (survives a power cycle) */
	int32_t knobs[3];
	int sw;
	bool connected[6];
	int16_t cv[2];
	bool pulse[2];
	double tf[2], ta[2];
	/* boot */
	int boot_kind;           /* 0 first, 1 power cut, 2 clean (scene check) */
	scene_snap_t snap;
	Cand cand[6][NCAND];
	int cand_n[6], cand_any[6];
	long cut_armed;          /* a "P k" still waiting for its flash write */
	/* stats */
	long boots, cuts, torn, cleans, scene_checks, takes, stereo_takes, od_sessions, copies, full_checks,
	     power_checks, rig_starts, rec_state_checks, gestures, led_checks, refusals;
	double dual_s;
	uint32_t seek_wait_max, grid_drops;
	double max_flush_s;
	Op ops[MAX_OPS];
};
static Shared *sh;

static int quiet;
static FILE *ops_out;
static MLRCard *card;
static const char *ops_path;

/* ------------------------------------------------------------------ */
/* Failure                                                            */
/* ------------------------------------------------------------------ */

/* the shortest text that reads back as the same double: an ops file has to
 * replay the run exactly (a wait 0.1 ms off moves every later sample) */
static void dstr(double v, char *b, size_t n)
{
	for (int p = 4; p <= 17; p++) {
		snprintf(b, n, "%.*g", p, v);
		if (strtod(b, nullptr) == v) return;
	}
}

static void op_str(const Op &o, char *b, size_t n)
{
	char x[32], y[32];
	switch (o.c) {
	case 'g': snprintf(b, n, "g %s", o.name); break;
	case 'w': dstr(o.a[0], x, sizeof x); snprintf(b, n, "w %s", x); break;
	case 'R': snprintf(b, n, "R"); break;
	case 'a':
		dstr(o.a[1], x, sizeof x); dstr(o.a[2], y, sizeof y);
		snprintf(b, n, "a %d %s %s", (int)o.a[0], x, y);
		break;
	case 'P': snprintf(b, n, "P %ld %ld", (long)o.a[0], (long)o.a[1]); break;
	case 'r': snprintf(b, n, "r %d", (int)o.a[0]); break;
	case 'k': case 'c': snprintf(b, n, "%c %d %d %d", o.c, (int)o.a[0], (int)o.a[1], (int)o.a[2]); break;
	default: snprintf(b, n, "%c %d %d", o.c, (int)o.a[0], (int)o.a[1]); break;
	}
}

static void dump_state(void)
{
	fprintf(stderr, "state: rec %d armed %d od_track %d od_state %u flushing %d copying %d saving %d flush_track %d "
	        "page ring %u/%u spare %u ready %d flow %u od %u mon %u inmode %u page %d sw %d\n",
	        mlr_rec_track, card ? card->rec_armed_track : -9, mlr_od_track, mlr_od_state, mlr_flushing, mlr_copying,
	        mlr_scene_saving, mlr_get_flush_track(), mlr_page_ring.r, mlr_page_ring.w, mlr_spare_slot,
	        mlr_spare_ready(), mlr_rec_flow, mlr_rec_overdub, mlr_monitor_mode, mlr_input_mode,
	        card ? card->play_page : -1, sh->sw);
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		const mlr_pattern_t *pt = &mlr_patterns[p];
		fprintf(stderr, "  pattern %d state %u count %u len %u ms:", p, pt->state, pt->count, pt->loop_len_ms);
		for (int i = 0; i < pt->count && i < 12; i++)
			fprintf(stderr, " %u:%u/t%u/%d/%d", pt->events[i].timestamp_ms, pt->events[i].type, pt->events[i].track,
			        pt->events[i].param_a, pt->events[i].param_b);
		fprintf(stderr, "\n");
	}
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		fprintf(stderr, "  t%d content %d ch %u play %d stop_pend %d len %u ph %u loop %d [%u,%u) rev %d spd %u vol %u "
		        "fade %d seekp %d hand %d slot %u gate %d grp %02x xf %d serv %d startp %d revp %d ring %u@%u\n",
		        t, tr->has_content, tr->channels, tr->playing, tr->stop_pending, tr->length_samples, tr->playhead,
		        tr->loop_active, tr->loop_start_sample, tr->loop_end_sample, tr->reverse, tr->speed_frac,
		        tr->volume_frac, tr->fade_out_active, tr->fill_seek_pending, tr->seek_handoff_pending,
		        mlr_slot_of[t], mlr_gate_mode[t], mlr_track_groups[t], tr->seek_xfade_active, tr->seek_serving,
		        tr->seek_start_pending, tr->seek_reverse_pending, tr->pcm.w - tr->pcm.r, tr->pcm.r);
	}
}

static void fail(const char *kind, const char *fmt, ...) __attribute__((format(printf, 2, 3), noreturn));
static void fail(const char *kind, const char *fmt, ...)
{
	char m[400];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(m, sizeof m, fmt, ap);
	va_end(ap);
	if (!quiet) {
		long first = sh->hist_n > HIST ? sh->hist_n - HIST : 0;
		fprintf(stderr, "last ops:\n");
		for (long i = first; i < sh->hist_n; i++) {
			char b[64];
			op_str(sh->hist[i % HIST], b, sizeof b);
			fprintf(stderr, "  %6ld  %s\n", i, b);
		}
		dump_state();
	}
	printf("FAIL kind=%s seed=%llu t=%.3f op=%ld boot=%ld: %s\n", kind, sh->seed, sh->mt, sh->rp, sh->boots, m);
	fflush(stdout);
	_exit(3);
}

static void flash_fail_cb(const char *kind, const char *msg) { fail(kind, "%s", msg); }

/* ------------------------------------------------------------------ */
/* Model of the track audio                                           */
/* ------------------------------------------------------------------ */

struct Model { bool known = false; uint32_t n = 0, ch = 1; std::vector<int16_t> s; };
static Model model[6];
static std::vector<int16_t> recm;
static int recm_track = -1;
static uint32_t recm_n, recm_ch = 1;
static long flash_ops_seen = -1;

static int16_t q12(int16_t x) { return (int16_t)((int32_t)(pcm12_from16(x) << 20) >> 16); }

static uint32_t hash_s(const int16_t *s, uint32_t n)
{
	uint32_t h = 2166136261u;
	for (uint32_t i = 0; i < n; i++) { h ^= (uint16_t)s[i]; h *= 16777619u; }
	return h;
}

static void cand_add(int t, uint32_t n, uint32_t ch, uint32_t h)
{
	for (int k = 0; k < sh->cand_n[t]; k++)
		if (sh->cand[t][k].n == n && sh->cand[t][k].h == h) return;
	if (sh->cand_n[t] >= NCAND) { sh->cand_any[t] = 1; return; }
	sh->cand[t][sh->cand_n[t]++] = { n, ch, h };
}

static void cand_add_model(int t)
{
	if (!model[t].known) { sh->cand_any[t] = 1; return; }
	cand_add(t, model[t].n, model[t].ch, model[t].n ? hash_s(model[t].s.data(), model[t].n * model[t].ch) : 0);
}

static void mon_record_frame16(int16_t l, int16_t r)
{
	uint32_t p0 = mlr_get_rec_progress();
	mlr_record_frame16(l, r);
	uint32_t p1 = mlr_get_rec_progress();
	uint32_t ch = mlr_rec_channels();
	if (recm_track >= 0 && recm_track == mlr_rec_track) {
		if (ch != recm_ch) fail("rec-channels", "track %d: take has %u channels, started with %u", recm_track, ch, recm_ch);
		if (p1 == p0 + 1) {
			if (recm.size() < (size_t)(recm_n + 1) * recm_ch) recm.resize((size_t)(recm_n + 1) * recm_ch + 65536);
			recm[recm_n * recm_ch] = q12(l);
			if (recm_ch > 1) recm[recm_n * recm_ch + 1] = q12(r);
			recm_n++;
		} else if (p1 != p0) {
			fail("rec-progress", "progress %u -> %u after one frame", p0, p1);
		}
	}
}

static int dbg = getenv("MKDBG") != nullptr;
static void note_take_start(int t)
{
	if (dbg) fprintf(stderr, "[%.3f] start t%d rec %d od %d\n", sim_now_ns / 1e9, t, mlr_rec_track, mlr_od_track);
	if (mlr_rec_track == t && mlr_od_track != t) {
		recm_track = t; recm_n = 0; recm_ch = mlr_rec_channels();
		if (recm_ch > 1 && mlr_take_mono == MLR_TAKE_MONO)
			fail("take-mono", "track %d: a stereo take with mono takes on", t);
		/* the take lands whole or not at all: the old audio stays a candidate */
		cand_add_model(t);
	}
}
static void mon_start_record(int t) { mlr_start_record(t); note_take_start(t); }
static void mon_start_record_ch(int t, uint32_t ch) { mlr_start_record_ch(t, ch); note_take_start(t); }

static void mon_stop_any(void (*stop)(void))
{
	int t = mlr_rec_track;
	if (dbg) fprintf(stderr, "[%.3f] stop t%d recm %d n %u od %d/%d\n", sim_now_ns / 1e9, t, recm_track, recm_n, mlr_od_track, mlr_od_state);
	if (t >= 0 && recm_track == t && mlr_od_state == MLR_OD_IDLE && mlr_od_track != t) {
		uint32_t pushed = mlr_get_rec_progress();
		stop();
		/* the stop sets the length now; has_content follows the header */
		uint32_t stored = mlr_tracks[t].length_samples;
		if (recm_n != pushed) fail("rec-model", "track %d: %u frames pushed, progress says %u", t, recm_n, pushed);
		if (stored > recm_n || (stored && stored + 1 < recm_n))
			fail("take-length", "track %d: stop stored %u of %u frames pushed", t, stored, recm_n);
		Model &m = model[t];
		m.known = true; m.n = stored; m.ch = recm_ch;
		m.s.assign(recm.begin(), recm.begin() + (size_t)stored * recm_ch);
		/* nothing stored: the track ends empty (the old header goes too) */
		cand_add_model(t);
		if (stored) {
			sh->takes++;
			sh->stereo_takes += recm_ch > 1;
		}
		recm_track = -1;
		return;
	}
	if (t >= 0 && mlr_od_track == t) { sh->cand_any[t] = 1; model[t].known = false; }
	stop();
	recm_track = -1;
}

static void mon_stop_record(void) { mon_stop_any(mlr_stop_record); }
static void mon_stop_record_now(void) { mon_stop_any(mlr_stop_record_now); }

static void mon_clear_track(int t)
{
	mlr_clear_track(t);
	if (dbg) fprintf(stderr, "[%.3f] clear t%d has %d\n", sim_now_ns / 1e9, t, t >= 0 && t < 6 ? mlr_tracks[t].has_content : -1);
	if (t >= 0 && t < 6) {
		cand_add(t, 0, 1, 0);
		model[t].known = !mlr_tracks[t].has_content;
		model[t].n = 0;
		/* a fresh take running on it goes on, and lands at its stop */
		if (recm_track == t && mlr_rec_track != t) recm_track = -1;
	}
}

static bool mon_rewrite_track_header(int t)
{
	bool r = mlr_rewrite_track_header(t);
	if (dbg) fprintf(stderr, "[%.3f] rewrite t%d -> %d\n", sim_now_ns / 1e9, t, r);
	if (t >= 0 && t < 6) cand_add(t, 0, 1, 0);  /* an in-place header rewrite may leave it empty */
	return r;
}

static uint8_t mon_copy_track_mask(int src, uint8_t mask)
{
	uint8_t acc = mlr_copy_track_mask(src, mask);
	if (dbg) fprintf(stderr, "[%.3f] copy %d mask %02x -> %02x\n", sim_now_ns / 1e9, src, mask, acc);
	if (acc) sh->copies++;
	for (int t = 0; t < 6; t++)
		if (acc & (1u << t)) {
			if (model[src].known) {
				model[t] = model[src];
				cand_add_model(t);
			} else {
				sh->cand_any[t] = 1;
				model[t].known = false;
			}
		}
	return acc;
}

static bool mon_overdub_start(int t)
{
	bool ok = mlr_overdub_start(t);
	if (ok) { sh->cand_any[t] = 1; model[t].known = false; sh->od_sessions++; }
	return ok;
}

static void mon_rescan_track(int t) { mlr_rescan_track(t); model[t].known = false; sh->cand_any[t] = 1; }

/* ------------------------------------------------------------------ */
/* Flash checks                                                       */
/* ------------------------------------------------------------------ */

#define AREA_START MLR_SCENE_OFFSET
#define AREA_END   MLR_SLOT_OFFSET(MLR_NUM_SLOTS)
static uint8_t guard_pat(uint32_t i) { return (uint8_t)(i * 131u + 7u); }

static void guard_check(void)
{
	for (uint32_t i = 0; i < AREA_START; i++)
		if (sim_flash[i] != guard_pat(i)) fail("flash-guard", "byte %u below the scene area changed", i);
	for (uint32_t i = AREA_END; i < SIM_FLASH_BYTES; i++)
		if (sim_flash[i] != guard_pat(i)) fail("flash-guard", "byte %u past the slot area changed", i);
}

static int header_ok(const mlr_track_header_t *h)
{
	return h->magic == MLR_MAGIC && (h->channels == 1u || h->channels == 2u) && h->sample_count > 0 &&
	       h->sample_count <= mlr_max_frames(h->channels) &&
	       h->audio_bytes >= mlr_audio_bytes(h->sample_count, h->channels) && h->audio_bytes <= MLR_AUDIO_SIZE;
}

static int claim_of(int s, uint32_t *seq)
{
	mlr_track_header_t h;
	memcpy(&h, &sim_flash[MLR_SLOT_OFFSET(s)], sizeof h);
	if (!header_ok(&h) || h.slot_track >= MLR_NUM_TRACKS || h.seq == 0xFFFFFFFFu || h.check != mlr_header_check(&h))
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

static void check_map(const char *kind)
{
	uint8_t seen = 0;
	for (int t = 0; t <= MLR_NUM_TRACKS; t++) {
		uint8_t s = t < MLR_NUM_TRACKS ? mlr_slot_of[t] : mlr_spare_slot;
		if (s >= MLR_NUM_SLOTS || (seen & (1u << s)))
			fail(kind, "%s %d has slot %u (map %u %u %u %u %u %u spare %u)", t < MLR_NUM_TRACKS ? "track" : "spare", t,
			     s, mlr_slot_of[0], mlr_slot_of[1], mlr_slot_of[2], mlr_slot_of[3], mlr_slot_of[4], mlr_slot_of[5],
			     mlr_spare_slot);
		seen |= (uint8_t)(1u << s);
	}
}

static void check_claims(const char *kind)
{
	for (int s = 0; s < MLR_NUM_SLOTS; s++) {
		uint32_t q, own = 0;
		int t = claim_of(s, &q);
		if (t < 0 || s == mlr_slot_of[t]) continue;
		if (claim_of(mlr_slot_of[t], &own) != t)
			fail(kind, "slot %d names track %d (seq %u), whose slot %u doesn't (spare %u)", s, t, q, mlr_slot_of[t],
			     mlr_spare_slot);
		if (q >= own) fail(kind, "slot %d names track %d with seq %u, the track's slot %u has %u", s, t, q, mlr_slot_of[t], own);
		if (s != mlr_spare_slot)
			fail(kind, "slot %d names track %d (seq %u) but is neither its slot (%u) nor the spare (%u)", s, t, q,
			     mlr_slot_of[t], mlr_spare_slot);
	}
}

static void flash_track(int t, uint32_t *n, uint32_t *ch, uint32_t *h, std::vector<int16_t> *out)
{
	const mlr_track_t *tr = &mlr_tracks[t];
	*n = tr->has_content ? tr->length_samples : 0;
	*ch = tr->has_content && tr->channels > 1u ? 2u : 1u;
	const uint8_t *audio = &sim_flash[mlr_track_flash_offset(t) + MLR_HEADER_SIZE];
	std::vector<int16_t> tmp;
	std::vector<int16_t> &v = out ? *out : tmp;
	v.resize((size_t)*n * *ch);
	for (uint32_t i = 0; i < *n * *ch; i++) v[i] = pcm12_at(audio, i);
	*h = *n ? hash_s(v.data(), *n * *ch) : 0;
}

static bool quiescent(void)
{
	if (mlr_flushing || mlr_copying || mlr_scene_saving || mlr_get_flush_track() >= 0 || mlr_rec_track >= 0 ||
	    mlr_od_state != MLR_OD_IDLE || mlr_page_ring.r != mlr_page_ring.w)
		return false;
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		if (mlr_track_flash_pending(t)) return false;
	return true;
}

/* Engine idle: flash and RAM agree, and the take audio is as fed. */
static void check_idle(void)
{
	sh->full_checks++;
	check_map("slot-map");
	check_claims("slot-claims");
	if (mlr_spare_ready() && !slot_blank(mlr_spare_slot))
		fail("spare", "spare slot %u says ready but isn't erased", mlr_spare_slot);
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		mlr_track_header_t h;
		memcpy(&h, &sim_flash[mlr_track_flash_offset(t)], sizeof h);
		bool ok = claim_of(mlr_slot_of[t], NULL) == t;
		if (tr->has_content != ok)
			fail("ram-flash", "track %d: RAM has_content %d, flash header %s (count %u), RAM length %u", t,
			     tr->has_content, ok ? "valid" : "invalid", h.sample_count, tr->length_samples);
		if (ok && (h.sample_count != tr->length_samples || h.audio_bytes != tr->length_bytes || h.channels != tr->channels))
			fail("ram-flash", "track %d: header %u frames %u bytes %u ch, RAM %u / %u / %u", t, h.sample_count,
			     h.audio_bytes, h.channels, tr->length_samples, tr->length_bytes, tr->channels);
		uint32_t n, ch, hh;
		std::vector<int16_t> v;
		flash_track(t, &n, &ch, &hh, &v);
		Model &m = model[t];
		if (m.known) {
			if (m.n != n) fail("take-length", "track %d: %u frames stored, %u recorded", t, n, m.n);
			if (n && m.ch != ch) fail("take-channels", "track %d: %u channels stored, %u recorded", t, ch, m.ch);
			for (uint32_t q = 0; q < n * ch; q++)
				if (v[q] != m.s[q]) {
					uint32_t bad = 0;
					for (uint32_t k = q; k < n * ch; k++) bad += v[k] != m.s[k];
					fail("audio", "track %d frame %u ch %u of %u: flash %d, fed %d (%u samples differ)", t, q / ch, q % ch,
					     n, v[q], m.s[q], bad);
				}
		} else {
			m.known = true; m.n = n; m.ch = ch; m.s.swap(v);
		}
		sh->cand_n[t] = 0; sh->cand_any[t] = 0;
		cand_add(t, n, ch, hh);
	}
}

/* After a power cut: what came back, by the boot rule written out here. */
static void power_check(void)
{
	sh->power_checks++;
	guard_check();
	check_map("power-map");
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		int win = -1;
		uint32_t wq = 0, q;
		for (int s = 0; s < MLR_NUM_SLOTS; s++)
			if (claim_of(s, &q) == t && (win < 0 || q > wq)) { win = s; wq = q; }
		const mlr_track_t *tr = &mlr_tracks[t];
		if (tr->has_content != (win >= 0))
			fail("power-content", "track %d: has_content %d after the boot, newest header naming it in slot %d", t,
			     tr->has_content, win);
		if (win >= 0 && mlr_slot_of[t] != win)
			fail("power-map", "track %d: slot %u after the boot, its newest header is in slot %d", t, mlr_slot_of[t], win);
		uint32_t n, ch, h;
		flash_track(t, &n, &ch, &h, &model[t].s);
		model[t].known = true; model[t].n = n; model[t].ch = ch;
		bool found = sh->cand_any[t];
		for (int k = 0; k < sh->cand_n[t] && !found; k++) found = sh->cand[t][k].n == n && sh->cand[t][k].h == h;
		if (!found) {
			char m[200];
			int len = snprintf(m, sizeof m, "allowed:");
			for (int k = 0; k < sh->cand_n[t] && len < (int)sizeof m - 24; k++)
				len += snprintf(m + len, sizeof m - (size_t)len, " %u/%08x", sh->cand[t][k].n, sh->cand[t][k].h);
			fail("power-audio", "track %d holds %u frames (hash %08x) after a power cut; %s", t, n, h, m);
		}
		sh->cand_n[t] = 0; sh->cand_any[t] = 0;
		cand_add(t, n, ch, h);
	}
	check_claims("power-claims");
}

/* ------------------------------------------------------------------ */
/* Scene                                                              */
/* ------------------------------------------------------------------ */

static void snap(scene_snap_t *s, int full)
{
	memset(s, 0, sizeof *s);
	s->full = full;
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		s->speed_shift[t] = tr->speed_shift; s->reverse[t] = mlr_get_reverse(t); s->vol[t] = tr->volume_slot;
		s->lpf[t] = tr->lpf_slot; s->pan[t] = tr->pan; s->has[t] = tr->has_content;
		s->len[t] = tr->has_content ? tr->length_samples : 0; s->bytes[t] = tr->has_content ? tr->length_bytes : 0;
		s->ch[t] = tr->has_content ? tr->channels : 0;
		s->loop[t] = tr->has_content && tr->loop_active;
		s->lc0[t] = s->loop[t] ? tr->loop_col_start : -1;
		s->lc1[t] = s->loop[t] ? tr->loop_col_end : -1;
		s->groups[t] = mlr_track_groups[t]; s->gate[t] = mlr_gate_mode[t];
	}
	s->master = mlr_master_level_raw; s->dub = mlr_dub_q8; s->rot = mlr_rot_range_pct;
	s->cv2 = mlr_cv2_mode; s->cv1t = mlr_cv1_target; s->cv2t = mlr_cv2_target; s->mon = mlr_monitor_mode;
	s->flow = mlr_rec_flow; s->od = mlr_rec_overdub; s->inmode = mlr_input_mode; s->takemono = mlr_take_mono; s->clock_on = mlr_clock_on; s->clock_bpm = mlr_clock_bpm; s->clock_sync = mlr_clock_sync; s->clock_ext = mlr_clock_auto; s->clock_div = mlr_clock_div;
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		/* a pattern still recording (no loop length yet) comes back empty */
		s->pcount[p] = mlr_patterns[p].loop_len_ms ? mlr_patterns[p].count : 0;
		s->plen[p] = s->pcount[p] ? mlr_patterns[p].loop_len_ms : 0;
		memcpy(s->pev[p], mlr_patterns[p].events, mlr_patterns[p].count * sizeof(mlr_event_t));
	}
	for (int q = 0; q < MLR_NUM_RECALLS; q++) {
		s->rcount[q] = mlr_recalls[q].count; s->rhas[q] = mlr_recalls[q].has_data;
		memcpy(s->rev[q], mlr_recalls[q].events, mlr_recalls[q].count * sizeof(mlr_event_t));
	}
}

static void snap_compare(const scene_snap_t *a, const scene_snap_t *b)
{
#define CMP(field, fmt) do { if (a->field != b->field) fail("scene", #field ": saved " fmt ", after the power cycle " fmt, a->field, b->field); } while (0)
	for (int t = 0; t < 6; t++) {
		CMP(has[t], "%u"); CMP(len[t], "%u"); CMP(bytes[t], "%u"); CMP(ch[t], "%u");
		CMP(groups[t], "%u"); CMP(gate[t], "%u");
		if (a->full) {
			CMP(speed_shift[t], "%d"); CMP(reverse[t], "%u"); CMP(vol[t], "%u"); CMP(lpf[t], "%u");
			CMP(pan[t], "%d"); CMP(loop[t], "%u"); CMP(lc0[t], "%d"); CMP(lc1[t], "%d");
		}
	}
	if (a->full) CMP(master, "%u");
	CMP(dub, "%u"); CMP(rot, "%u"); CMP(cv2, "%u"); CMP(cv1t, "%u"); CMP(cv2t, "%u");
	CMP(mon, "%u"); CMP(flow, "%u"); CMP(od, "%u"); CMP(inmode, "%u"); CMP(takemono, "%u"); CMP(clock_on, "%u"); CMP(clock_bpm, "%u"); CMP(clock_sync, "%u"); CMP(clock_ext, "%u"); CMP(clock_div, "%u");
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		CMP(pcount[p], "%u"); CMP(plen[p], "%u");
		if (memcmp(a->pev[p], b->pev[p], a->pcount[p] * sizeof(mlr_event_t)))
			fail("scene", "pattern %d events differ after the power cycle", p);
	}
	for (int q = 0; q < MLR_NUM_RECALLS; q++) {
		CMP(rcount[q], "%u"); CMP(rhas[q], "%u");
		if (memcmp(a->rev[q], b->rev[q], a->rcount[q] * sizeof(mlr_event_t)))
			fail("scene", "recall %d events differ after the power cycle", q);
	}
#undef CMP
}

/* ------------------------------------------------------------------ */
/* The card, one sample at a time, with the running checks            */
/* ------------------------------------------------------------------ */

static double tph[2];
static uint64_t noise_s = 0x9E3779B97F4A7C15ull;
static const double DT = 1.0 / MLR_SAMPLE_RATE_HZ;
static double boot_t;  /* sim_now at the end of the boot (s) */

static double now_s() { return sim_now_ns / 1e9; }

/* running-check state */
static uint32_t ur_prev, drops_prev, ovf_prev, retries_prev, fails_prev;
static double t_flush0 = -1, t_save0 = -1, t_copy0 = -1, t_odfin0 = -1, t_rigwait0 = -1, t_listen0 = -1,
              t_pending0 = -1, t_spare0 = -1, t_ring0 = -1, t_frames = 0;
static double t_seek0[6] = { -1, -1, -1, -1, -1, -1 }, t_fade0[6] = { -1, -1, -1, -1, -1, -1 };
/* a seek or fade-out that ended at some sample since the last stuck check
 * (they run each ms, 2 blocks: a fade that ends every few blocks, as on a
 * loop shorter than the fade at 1/4x, can be up at every check) */
static bool seek_gap[6], fade_gap[6];
static long frames_prev;
static double next_led, next_idle_check;
static uint32_t led_sig_prev;
static double led_sig_t;
static double t_not_flushing;

/* the bottom (master) row: cols 0-9 the master volume, then the settings keys */
static const int MASTER_ROW = 7, COL_TAKES = 10, COL_FLOW = 11, COL_MODE = 12, COL_MONITOR = 13, COL_SYNC = 14,
                 COL_CLOCK = 15;

static bool loud_source(int t)
{
	/* the Direct listen hears the raw source: stereo mode In 1 + In 2, dual
	 * mono the track's recorded_channel (A, B or the sum) */
	bool a = sh->connected[0] && sh->ta[0] >= 0.05, b = sh->connected[1] && sh->ta[1] >= 0.05;
	if (mlr_input_mode != MLR_INPUT_DUAL_MONO) return a || b;
	uint8_t c = mlr_tracks[t].recorded_channel;
	return c == MLR_CH_A ? a : c == MLR_CH_B ? b : (a || b);
}

static void timer(bool cond, double &t0, double limit, const char *kind, const char *what)
{
	if (!cond) { t0 = -1; return; }
	if (t0 < 0) { t0 = now_s(); return; }
	if (now_s() - t0 > limit) fail(kind, "%s for %.1f s", what, now_s() - t0);
}

static uint32_t led_signature(void)
{
	uint32_t s = mlr_rec_flow | mlr_rec_overdub << 1 | (mlr_monitor_mode != MLR_MON_OFF) << 2 |
	             (uint32_t)(mlr_recall_active + 1) << 3 | (uint32_t)mlr_take_mono << 8 | (uint32_t)mlr_clock_on << 10;
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) s = s * 7u + mlr_patterns[p].state;
	for (int r = 0; r < MLR_NUM_RECALLS; r++) s = s * 3u + mlr_recalls[r].has_data + 2u * mlr_recalls[r].recording;
	return s;
}

static void check_leds(void)
{
	/* row 0 once the state has held for 0.3 s with no flush */
	uint32_t sig = led_signature();
	if (sig != led_sig_prev) { led_sig_prev = sig; led_sig_t = now_s(); return; }
	if (now_s() - led_sig_t < 0.3 || mlr_flushing || now_s() - t_not_flushing < 0.3) return;
	if (card->delete_reset_flash_samples_remaining_ || card->monitor_flash_samples_remaining_) return;
	sh->led_checks++;
	const uint8_t *row = sim_grid_led[0];
	const uint8_t *bot = sim_grid_led[MASTER_ROW];   /* the settings keys */
	int want;
	want = mlr_rec_flow == MLR_REC_FLOW_DIRECT ? 12 : 3;
	if (bot[COL_FLOW] != want) fail("led", "flow key %u, flow %u (want %d)", bot[COL_FLOW], mlr_rec_flow, want);
	want = mlr_rec_overdub == MLR_REC_OVERDUB ? 12 : 3;
	if (bot[COL_MODE] != want)
		fail("led", "record mode key %u, overdub %u (want %d)", bot[COL_MODE], mlr_rec_overdub, want);
	want = mlr_input_mode == MLR_INPUT_DUAL_MONO ? 0 : mlr_take_mono == MLR_TAKE_MONO ? 12 : 3;
	if (bot[COL_TAKES] != want)
		fail("led", "takes key %u, mono %u inmode %u (want %d)", bot[COL_TAKES], mlr_take_mono, mlr_input_mode, want);
	want = mlr_monitor_mode != MLR_MON_OFF ? 12 : 3;
	if (bot[COL_MONITOR] != want)
		fail("led", "monitor key %u, monitor %u (want %d)", bot[COL_MONITOR], mlr_monitor_mode, want);
	/* row 0's old settings columns stay dark */
	static const int dark0[] = { 2, 3, 8, 13, 14 };
	for (int c : dark0)
		if (row[c] != 0) fail("led", "row 0 col %d lit %u (want dark)", c, row[c]);
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		int st = mlr_patterns[p].state;
		want = st == MLR_PAT_PLAYING ? 15 : st == MLR_PAT_STOPPED ? 6 : st == MLR_PAT_IDLE ? 2 : -1;
		if (want >= 0 && row[4 + p] != want) fail("led", "pattern %d key %u, state %d (want %d)", p, row[4 + p], st, want);
	}
	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		if (mlr_recalls[r].recording) continue;
		want = mlr_recall_active == r ? 15 : mlr_recalls[r].has_data ? 5 : 2;
		if (row[9 + r] != want)
			fail("led", "recall %d key %u, active %d has_data %d (want %d)", r, row[9 + r], mlr_recall_active,
			     mlr_recalls[r].has_data, want);
	}
}

static void running_checks(void)
{
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		bool on = tr->has_content && tr->playing && !tr->stop_pending;
		if (!on || !(tr->fill_seek_pending || tr->seek_handoff_pending)) seek_gap[t] = true;
		if (!on || !tr->fade_out_active) fade_gap[t] = true;
	}
	uint32_t ur = 0;
	for (int t = 0; t < 6; t++) ur += mlr_sim_pcm_underruns[t];
	if (ur != ur_prev) {
		int t = 0;
		for (; t < 6 && !mlr_sim_pcm_underruns[t]; t++) {}
		fail("underrun", "playback underruns +%u (first track %d)", ur - ur_prev, t);
	}
	/* an overdub's ring overflow counts as a page drop too: name it first */
	if (mlr_sim_overdub_overflows != ovf_prev)
		fail("od-overflow", "overdub overflows +%u (page ring %u used; the overdub ended there)",
		     mlr_sim_overdub_overflows - ovf_prev, (unsigned)(uint8_t)(mlr_page_ring.w - mlr_page_ring.r));
	if (mlr_sim_rec_page_drops != drops_prev) fail("rec-drop", "record page drops +%u", mlr_sim_rec_page_drops - drops_prev);
	if (mlr_flash_verify_retries != retries_prev || mlr_flash_verify_failures != fails_prev)
		fail("verify", "flash verify retries %u failures %u", mlr_flash_verify_retries, mlr_flash_verify_failures);
	if (mlr_sim_seek_wait_max > sh->seek_wait_max) sh->seek_wait_max = mlr_sim_seek_wait_max;
	if (mlr_sim_seek_wait_max > MLR_SAMPLE_RATE_HZ / 50u)
		fail("seek-wait", "a cut waited %.1f ms silent for core 1 (limit 20 ms)", 1000.0 * mlr_sim_seek_wait_max / MLR_SAMPLE_RATE_HZ);
	if (mlr_flushing) t_not_flushing = -1;
	else if (t_not_flushing < 0) t_not_flushing = now_s();
}

/* MKOD=1: the overdub's flash timeline (mlr.c SIM_TRACE): erases, pass
 * wraps and lands, page ring use, the least-buffered playing track (ms). */
extern "C" void (*mlr_sim_trace)(const char *ev, uint32_t a, uint32_t b);
static void od_trace(const char *ev, uint32_t a, uint32_t b)
{
	double least = 1e9; int lt = -1;
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (!tr->has_content || !tr->playing) continue;
		double ms = (tr->pcm.w - tr->pcm.r) * 1000.0 / MLR_SAMPLE_RATE_HZ * 256.0 / (tr->speed_frac ? tr->speed_frac : 256);
		if (ms < least) { least = ms; lt = t; }
	}
	char trk[64], *q = trk;
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (!tr->has_content || !tr->playing) q += snprintf(q, 8, " -");
		else q += snprintf(q, 10, " %c%g", tr->channels > 1 ? 's' : 'm', tr->speed_frac / 256.0);
	}
	fprintf(stderr, "%9.4f %-6s %8x %7u ring %3u save %d least t%d %.1fms%s\n", now_s(), ev, a, b,
	        (uint8_t)(mlr_page_ring.w - mlr_page_ring.r), mlr_scene_saving, lt, lt < 0 ? 0.0 : least,
	        strcmp(ev, "wrap") ? "" : trk);
}
static int od_trace_on = getenv("MKOD") ? (mlr_sim_trace = od_trace, 1) : 0;

/* MKSTAT=1: the record / flash state every 0.5 s */
static int stat_on = getenv("MKSTAT") != nullptr;
static void print_stat(void)
{
	static double next;
	if (now_s() < next) return;
	next = now_s() + 0.5;
	fprintf(stderr, "[%.1f b%ld] rec %d od %d/%u flushing %d copying %d saving %d flush_track %d ring %u/%u spare %u "
	        "ready %d dirty %d busy %.1fms\n", now_s(), sh->boots, mlr_rec_track, mlr_od_track, mlr_od_state,
	        mlr_flushing, mlr_copying, mlr_scene_saving, mlr_get_flush_track(), mlr_page_ring.r, mlr_page_ring.w,
	        mlr_spare_slot, mlr_spare_ready(), card->settings_dirty_, sim_c1_busy_ns / 1e6);
}

static void stuck_checks(void)
{
	if (stat_on) print_stat();
	/* a playing pattern loops: with no loop length it fires its first
	 * event every scan (a 4 ms stutter) and never the rest */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++)
		if (mlr_patterns[p].state == MLR_PAT_PLAYING && mlr_patterns[p].loop_len_ms == 0)
			fail("pattern-len", "pattern %d plays with loop length 0 (%u events)", p, mlr_patterns[p].count);
	if (mlr_flushing && t_flush0 >= 0 && now_s() - t_flush0 > sh->max_flush_s) sh->max_flush_s = now_s() - t_flush0;
	timer(mlr_flushing, t_flush0, 60.0, "stuck-flush", "flushing");
	/* (a save waits while a take or an overdub session runs) */
	timer(mlr_scene_saving && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE, t_save0, 60.0, "stuck-save",
	      "scene saving");
	timer(mlr_copying, t_copy0, 60.0, "stuck-copy", "copying");
	double odlim = 10.0;
	if (mlr_od_track >= 0) {
		const mlr_track_t *tr = &mlr_tracks[mlr_od_track];
		odlim += tr->length_samples / (double)MLR_SAMPLE_RATE_HZ * 256.0 / (tr->speed_frac ? tr->speed_frac : 256) * 2;
	}
	timer(mlr_od_state != MLR_OD_IDLE && mlr_rec_track < 0, t_odfin0, odlim, "stuck-overdub",
	      "an overdub finishing its pass with no take running");
	timer(card->rig_rec_pending_ >= 0, t_rigwait0, 3.0, "stuck-rec-start", "a REC_START waiting");
	int a = card->rec_armed_track;
	bool direct_mid = mlr_rec_flow == MLR_REC_FLOW_DIRECT && sh->sw == 1 && !card->boot_switch_hold_;
	timer(a >= 0 && direct_mid && mlr_rec_track < 0 && !mlr_tracks[a].has_content && loud_source(a) && !mlr_flushing,
	      t_listen0, 12.0, "stuck-armed", "a Direct arm on an empty track hearing its input, no take");
	/* (a tap on a track whose overdub is finishing waits for the pass to
	 * reach the wrap: up to the loop's length) */
	timer(a >= 0 && direct_mid && mlr_rec_track < 0 && card->direct_start_pending_ && !mlr_flushing, t_pending0,
	      mlr_od_state != MLR_OD_IDLE ? odlim + 2.0 : 12.0,
	      "stuck-armed", "a Direct tap on a track with audio waiting to record");
	timer(!mlr_spare_ready() && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE && !mlr_flushing && !mlr_copying,
	      t_spare0, 120.0, "stuck-spare", "the spare not erased with the engine idle");
	timer(mlr_page_ring.r != mlr_page_ring.w && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE, t_ring0, 20.0,
	      "stuck-pages", "record pages left in the ring with nothing recording");
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		bool on = tr->has_content && tr->playing && !tr->stop_pending;
		bool seek_up = on && (tr->fill_seek_pending || tr->seek_handoff_pending) && !seek_gap[t];
		bool fade_up = on && tr->fade_out_active && !fade_gap[t];
		seek_gap[t] = fade_gap[t] = false;
		timer(seek_up, t_seek0[t], 2.0, "stuck-seek",
		      t == 0 ? "track 1 seek pending" : t == 1 ? "track 2 seek pending" : t == 2 ? "track 3 seek pending" :
		      t == 3 ? "track 4 seek pending" : t == 4 ? "track 5 seek pending" : "track 6 seek pending");
		timer(fade_up, t_fade0[t], 2.0, "stuck-fade",
		      t == 0 ? "track 1 faded out while playing" : t == 1 ? "track 2 faded out while playing" :
		      t == 2 ? "track 3 faded out while playing" : t == 3 ? "track 4 faded out while playing" :
		      t == 4 ? "track 5 faded out while playing" : "track 6 faded out while playing");
	}
	/* the grid redraw goes on (frames), except while a take is written */
	if (sim_grid_frames != frames_prev || mlr_flushing) { frames_prev = sim_grid_frames; t_frames = now_s(); }
	if (now_s() - t_frames > 2.0) fail("stuck-leds", "no grid frame for %.1f s", now_s() - t_frames);
}

/* MKWATCH=<track 0-5>: print each change of the track's transport state */
static void watch_track(void)
{
	static char prev[256];
	char b[256];
	const mlr_track_t *tr = &mlr_tracks[watch_t];
	snprintf(b, sizeof b, "c%d pl%d sp%d ph%u fsp%d serv%d hand%d hstart%d xf%d xpos%u xcnt%u fl%02x fo%d foc%u fi%u live%d rev%d revp%d hrevp%d spd%u",
	         tr->has_content, tr->playing, tr->stop_pending, 0u, tr->fill_seek_pending, tr->seek_serving,
	         tr->seek_handoff_pending, tr->seek_handoff_start_pending, tr->seek_xfade_active, tr->seek_xfade_pos,
	         tr->seek_preview_count, tr->transition_flags, tr->fade_out_active, tr->fade_out_count, tr->fade_in_count,
	         tr->seek_target_live, tr->reverse, tr->seek_reverse_pending, tr->seek_handoff_reverse_pending, tr->speed_frac);
	if (strcmp(b, prev)) {
		strcpy(prev, b);
		fprintf(stderr, "[%.5f b%ld] t%d %s ph=%u\n", sim_now_ns / 1e9, sh->boots, watch_t, b, tr->playhead);
	}
}

/* A refused overdub (the arm key flickers) leaves the track as it was
 * before it was armed: its lane, the lane pan pending bit, its pan. The
 * state is kept each sample while the track is neither armed nor
 * recording. */
struct LaneSnap { uint8_t ch, pend; int8_t pan; bool valid, pan_free; };
static LaneSnap lane_snap[6];
static uint32_t refuse_prev;
static void refusal_check(void)
{
	uint32_t rf = card->refuse_flash_samples_remaining_;
	if (rf > refuse_prev) {
		int t = card->refuse_flash_track_;
		if (t >= 0 && t < 6 && lane_snap[t].valid) {
			sh->refusals++;
			const mlr_track_t *tr = &mlr_tracks[t];
			uint8_t pend = mlr_lane_pan_pending[t];
			if (tr->recorded_channel != lane_snap[t].ch || pend != lane_snap[t].pend ||
			    (tr->pan != lane_snap[t].pan && !lane_snap[t].pan_free))
				fail("refused-od", "track %d: overdub refused, lane %u pending %u pan %d; before the arm %u %u %d", t,
				     tr->recorded_channel, pend, tr->pan, lane_snap[t].ch, lane_snap[t].pend, lane_snap[t].pan);
		}
	}
	refuse_prev = rf;
	for (int t = 0; t < 6; t++) {
		/* An overdub that started has made its lane move: a later refusal
		 * in the same arm leaves the track as that overdub left it. */
		if ((card->rec_armed_track == t || mlr_rec_track == t) && mlr_od_track != t) continue;
		const mlr_track_t *tr = &mlr_tracks[t];
		lane_snap[t] ={ tr->recorded_channel, mlr_lane_pan_pending[t], tr->pan, true, false };
	}
}

static void step()
{
	for (int i = 0; i < 2; i++) {
		int16_t v = 0;
		if (sh->connected[i] && sh->ta[i] > 0) {
			if (sh->tf[i] <= 0) {
				noise_s ^= noise_s << 13; noise_s ^= noise_s >> 7; noise_s ^= noise_s << 17;
				v = (int16_t)lround(sh->ta[i] * 2047.0 * ((double)(noise_s >> 11) / 9007199254740992.0 * 2 - 1));
			} else {
				v = (int16_t)lround(sh->ta[i] * 2047.0 * sin(tph[i]));
				tph[i] += 2.0 * M_PI * sh->tf[i] * DT;
				if (tph[i] > 2.0 * M_PI) tph[i] -= 2.0 * M_PI;
			}
		}
		card->sim.audio[i] = v;
		card->sim.cv[i] = sh->connected[2 + i] ? sh->cv[i] : 0;
		card->sim.pulse[i] = sh->connected[4 + i] && sh->pulse[i];
	}
	for (int i = 0; i < 6; i++) card->sim.connected[i] = sh->connected[i];
	for (int i = 0; i < 3; i++) card->sim.knobs[i] = sh->knobs[i];
	card->sim.sw = (ComputerCard::Switch)sh->sw;
	card->SimStep();
	refusal_check();
	/* core 1 as card.cpp: a write that ends inside one io pass leaves the
	 * flush flag up until its flash op is done */
	const uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	static bool flush_held;
	if (sim_c1_busy_ns) {
		sim_c1_busy_ns = sim_c1_busy_ns > dt ? sim_c1_busy_ns - dt : 0;
	} else {
		for (int i = 0; i < 4 && !sim_c1_busy_ns; i++) {
			bool flushing0 = mlr_flushing;
			mlr_io_task();
			if (flushing0 && !mlr_flushing && sim_c1_busy_ns > 0) { mlr_flushing = true; flush_held = true; }
			sim_c1_busy_ns += sim_loop_ns;
		}
		MLRCard::service_panel_vu_leds_core1();
		MLRCard::service_grid_redraw_core1();
	}
	if (flush_held && sim_c1_busy_ns == 0) { mlr_flushing = false; flush_held = false; }
	sim_now_ns += dt;
	sh->mt += DT;
	if (mlr_input_mode == MLR_INPUT_DUAL_MONO) sh->dual_s += DT;
	if (watch_t >= 0) watch_track();
	running_checks();
	static unsigned div;
	if (++div >= 32) {  /* 1 ms */
		div = 0;
		stuck_checks();
		if (now_s() >= next_led) { next_led = now_s() + 0.05; check_leds(); }
		if (now_s() >= next_idle_check && sim_flash_ops != flash_ops_seen && quiescent()) {
			next_idle_check = now_s() + 1.0;
			flash_ops_seen = sim_flash_ops;
			check_idle();
		}
	}
}

static void idle(double s)
{
	long n = lround(s * MLR_SAMPLE_RATE_HZ);
	for (long i = 0; i < n; i++) step();
}

/* ------------------------------------------------------------------ */
/* The rig over its USB messages                                      */
/* ------------------------------------------------------------------ */

enum { PLAY = 1, STOP = 2, REC_START = 3, REC_STOP = 4, TOUCH = 5, SPLICE = 6, LOOP = 7, PAN = 9, LPF = 11, CV = 12,
       OVERDUB = 13, DEFAULTS = 14 };

static uint32_t rig_e2(uint32_t word)
{
	uint8_t m[5] = { 0xE2, (uint8_t)word, (uint8_t)(word >> 8), (uint8_t)(word >> 16), (uint8_t)(word >> 24) };
	monome_ws_rig_message(m, 5);
	uint32_t ack;
	memcpy(&ack, &sim_rig_reply[2], 4);
	return ack;
}

static bool rig_cmd(int op, int track, int arg)
{
	uint32_t before = rig_e2(0);
	idle(0.002);
	rig_e2(((uint32_t)op << 24) | ((uint32_t)track << 16) | ((uint32_t)arg << 8));
	for (double t0 = now_s(); now_s() - t0 < 1.0;) {
		idle(0.002);
		if (rig_e2(0) > before) return true;
	}
	return false;
}

struct RecState { int rec_track; bool flushing, take_ready, held, waiting; uint32_t rec_busy; };

static RecState rig_counters()
{
	mlr_perf_takes_behind = mlr_sim_takes_behind;
	uint8_t m[1] = { 0xE0 };
	monome_ws_rig_message(m, 1);
	uint32_t n = sim_rig_reply[1], w, busy;
	memcpy(&w, &sim_rig_reply[2 + 4 * (n - 2)], 4);
	memcpy(&busy, &sim_rig_reply[2 + 4 * (n - 1)], 4);
	RecState r;
	r.rec_track = (int)(w & 0xF) - 1; r.flushing = w & 0x10; r.take_ready = w & 0x100;
	r.held = w & 0x2000; r.waiting = w & 0x4000; r.rec_busy = busy;
	if (!(w & 0x8000)) fail("rec-state", "rec_state without bit 15");
	if (r.rec_track != mlr_rec_track || r.flushing != mlr_flushing)
		fail("rec-state", "rec_state says track %d flushing %d, the engine %d %d", r.rec_track, r.flushing, mlr_rec_track,
		     mlr_flushing);
	idle(0.002);
	return r;
}

/* cardtest.py's flash stage, once: two rec_state polls saying the take may
 * start, then REC_START: it must start (within the erase block in flight). */
static void rig_rec_start(int t)
{
	RecState a = rig_counters();
	idle(0.02);
	RecState b = rig_counters();
	bool fresh = !(mlr_rec_overdub == MLR_REC_OVERDUB && mlr_tracks[t].has_content);
	bool expect = a.take_ready && b.take_ready && !b.flushing && b.rec_track < 0 && !b.waiting && fresh &&
	              card->rec_armed_track < 0 && !sh->pulse[1] && sh->sw == 1 &&
	              !card->sync_active();  /* sync: a take waits for the bar */
	bool acked = rig_cmd(REC_START, t, 0);
	double t0 = now_s();
	while (mlr_rec_track != t && now_s() - t0 < 0.6) idle(0.002);
	RecState c = rig_counters();
	if (expect) {
		sh->rec_state_checks++;
		if (!acked) fail("rec-state", "REC_START t%d not acknowledged", t + 1);
		if (mlr_rec_track != t)
			fail("rec-state", "rec_state said a take may start, REC_START t%d refused (busy +%u, rec %d)", t + 1,
			     c.rec_busy - b.rec_busy, mlr_rec_track);
	}
	if (mlr_rec_track == t) sh->rig_starts++;
}

/* ------------------------------------------------------------------ */
/* Ops: run one                                                       */
/* ------------------------------------------------------------------ */

static void power_cut_hook(void);
static void clean_power_cycle(void);

static void exec(const Op &o)
{
	sh->hist[sh->hist_n++ % HIST] = o;
	switch (o.c) {
	case 'g': sh->gestures++; break;
	case 'w': idle(o.a[0]); break;
	case 'k':
		/* a REC page key past the arm keys while armed may set the pan
		 * (pan mode, the balance key): the refusal leaves that be */
		if (o.a[2] && o.a[0] >= 2 && o.a[1] >= 1 && o.a[1] <= 6 && card && card->play_page == 0)
			lane_snap[(int)o.a[1] - 1].pan_free = true;
		sim_grid_key((int)o.a[0], (int)o.a[1], (int)o.a[2]); idle(0.0015); break;
	case 'c': rig_cmd((int)o.a[0], (int)o.a[1], (int)o.a[2]); break;
	case 'r': rig_rec_start((int)o.a[0]); break;
	case 'n': sh->knobs[(int)o.a[0] % 3] = (int32_t)o.a[1]; idle(0.001); break;
	case 's': sh->sw = (int)o.a[0]; idle(0.001); break;
	case 'j': sh->connected[(int)o.a[0] % 6] = o.a[1] != 0; idle(0.001); break;
	case 'p': sh->pulse[(int)o.a[0] & 1] = o.a[1] != 0; idle(0.001); break;
	case 'v': sh->cv[(int)o.a[0] & 1] = (int16_t)o.a[1]; idle(0.001); break;
	case 'a': sh->tf[(int)o.a[0] & 1] = o.a[1]; sh->ta[(int)o.a[0] & 1] = o.a[2]; break;
	case 'P':
		if (o.a[0] == 0) { sim_power_off_now(); power_cut_hook(); }
		sh->cut_armed = (long)o.a[0];
		sim_pl_left = (long)o.a[0];
		sim_pl_rng = (uint64_t)o.a[1] * 2654435761u + 1u;
		break;
	case 'R': clean_power_cycle(); break;
	default: fail("ops", "unknown op %c", o.c);
	}
}

/* one ops-file line (not a comment or the S header) */
static bool parse_op(const char *line, Op *o)
{
	memset(o, 0, sizeof *o);
	o->c = line[0];
	if (o->c == 'g') {
		char name[32] = "";
		sscanf(line + 1, "%31s", name);
		snprintf(o->name, sizeof o->name, "%s", name);
	} else sscanf(line + 1, "%lf %lf %lf %lf", &o->a[0], &o->a[1], &o->a[2], &o->a[3]);
	return o->c != 0;
}

/* generate mode: log the op, then run it */
static void emit(const Op &o)
{
	if (sh->nops >= MAX_OPS) fail("ops", "too many ops");
	/* run the op as the file will give it back to a replay */
	char b[96];
	op_str(o, b, sizeof b);
	Op q;
	if (!parse_op(b, &q) || q.c != o.c || strcmp(q.name, o.name) != 0 || memcmp(q.a, o.a, sizeof q.a) != 0) fail("ops", "op \"%s\" does not read back as written", b);
	sh->ops[sh->nops++] = q;
	sh->rp = sh->nops;
	if (ops_out) {
		fprintf(ops_out, "%s\n", b);
		fflush(ops_out);
	}
	exec(q);
}

static Op mk(char c, double a = 0, double b = 0, double d = 0, double e = 0)
{
	Op o; memset(&o, 0, sizeof o); o.c = c; o.a[0] = a; o.a[1] = b; o.a[2] = d; o.a[3] = e; return o;
}

/* The power goes (a "P" op or a cut in a flash write): flash kept as it is. */
static void power_cut_hook(void)
{
	memcpy(sh->flash, sim_flash, SIM_FLASH_BYTES);
	sh->cuts++;
	if (sim_pl_left == 0 && sh->cut_armed > 0) sh->torn++;
	sh->cut_armed = 0;
	sh->boot_kind = 1;
	fflush(stdout);
	_exit(10);
}

/* "R": everything written, the settings saved, then off; the next boot
 * must bring the scene back. */
static void clean_power_cycle(void)
{
	double t0 = now_s();
	while (!quiescent()) {
		if (now_s() - t0 > 60.0) fail("stuck-idle", "engine not idle 60 s before a clean power cycle");
		idle(0.01);
	}
	/* the rig's CV overrides (a sweep moves the cutoff, the pan...) end with
	 * the power: the real jacks drive the CV from here, as after the boot */
	rig_cmd(CV, 0, 0);
	rig_cmd(CV, 1, 0);
	idle(0.05);
	rig_cmd(TOUCH, 0, 0);  /* a setting changed: the autosave writes the scene */
	t0 = now_s();
	while (card->settings_dirty_ || mlr_scene_saving || !quiescent()) {
		if (now_s() - t0 > 30.0) fail("stuck-save", "the settings not saved 30 s after a change");
		idle(0.01);
	}
	bool full = true;
	for (int p = 0; p < MLR_NUM_PATTERNS; p++)
		if (mlr_patterns[p].state == MLR_PAT_PLAYING || mlr_patterns[p].state == MLR_PAT_RECORDING ||
		    mlr_patterns[p].state == MLR_PAT_ARMED)
			full = false;
	for (int r = 0; r < MLR_NUM_RECALLS; r++) if (mlr_recalls[r].recording) full = false;
	snap(&sh->snap, full);
	if (sim_flash_ops != flash_ops_seen) check_idle();
	memcpy(sh->flash, sim_flash, SIM_FLASH_BYTES);
	sh->cleans++;
	sh->boot_kind = 2;
	fflush(stdout);
	_exit(11);
}

/* ------------------------------------------------------------------ */
/* Generator (the hardware monkey's gestures, and the module's)       */
/* ------------------------------------------------------------------ */

static uint64_t rnd()
{
	uint64_t x = sh->rng;
	x ^= x >> 12; x ^= x << 25; x ^= x >> 27;
	sh->rng = x;
	return x * 0x2545F4914F6CDD1Dull;
}
static int rn(int n) { return n <= 0 ? 0 : (int)(rnd() % (uint64_t)n); }
static int rr(int a, int b) { return a + rn(b - a + 1); }
static double uf(double a, double b) { return a + (b - a) * (double)(rnd() >> 11) / 9007199254740992.0; }
static bool chance(double p) { return uf(0, 1) < p; }

static const int COL_REC_PAGE = 0, COL_CUT_PAGE = 1, COL_DELETE = 15;
static const int COL_ARM = 0, COL_ARM2 = 1, COL_REV = 7, COL_PLAY = 15;
static int gpage = -1;               /* the page the generator thinks is up (-1 unknown) */
static bool held[16][8];

static void G(const char *name) { Op o = mk('g'); snprintf(o.name, sizeof o.name, "%s", name); emit(o); }
static void W(double s) { if (s > 0) emit(mk('w', s)); }
static void K(int x, int y, bool z) { held[x][y] = z; emit(mk('k', x, y, z)); }
static void tap(int x, int y, double hold = -1) { K(x, y, true); W(hold >= 0 ? hold : uf(0.02, 0.08)); K(x, y, false); }
static void release_all()
{
	for (int x = 0; x < 16; x++)
		for (int y = 0; y < 8; y++)
			if (held[x][y]) K(x, y, false);
}
static void goto_page(int p)
{
	if (gpage != p) { tap(p == 1 ? COL_CUT_PAGE : COL_REC_PAGE, 0); gpage = p; }
}
static int row() { return rr(1, 6); }
static bool dual() { return mlr_input_mode == MLR_INPUT_DUAL_MONO; }

static void g_cut() { goto_page(1); int r = row(), x = rn(16); G("cut"); tap(x, r); }
static void g_hold_cut() { goto_page(1); int r = row(), x = rn(16); G("hold_cut"); tap(x, r, uf(0.3, 2.0)); }
static void g_loop()
{
	goto_page(1); int r = row(); int a = rn(16), b = rn(16);
	if (a == b) b = (a + 1) % 16;
	if (a > b) { int t = a; a = b; b = t; }
	G("loop");
	K(a, r, true); W(uf(0.02, 0.15)); K(b, r, true); W(uf(0.1, 1.0));
	int first = chance(0.5) ? a : b;
	K(first, r, false); W(uf(0.0, 0.1)); K(a + b - first, r, false);
}
static void g_flurry()
{
	goto_page(rn(2)); int r = row(), n = rr(5, 20);
	G("flurry");
	for (int i = 0; i < n; i++) {
		int x = gpage == 1 ? rn(16) : (chance(0.5) ? rr(2, 6) : rr(8, 14));
		tap(x, r, uf(0.01, 0.04)); W(uf(0.01, 0.06));
	}
}
static void g_record()
{
	goto_page(0); int r = row();
	int arm = chance(0.8) ? COL_ARM : COL_ARM2;
	double dur = uf(0.3, 5.0);
	G("record");
	tap(arm, r);
	double end = sh->mt + dur;
	while (sh->mt < end) {
		W(uf(0.1, 0.6));
		if (chance(0.35)) {
			goto_page(1);
			int rr2 = row();
			if (rr2 == r) rr2 = r % 6 + 1;
			tap(rn(16), rr2);
		}
	}
	goto_page(0);
	tap(arm, r);
}
static void g_quick_hold_arm() { goto_page(0); int r = row(); G("hold_arm"); tap(COL_ARM, r, uf(0.3, 2.0)); }
static void g_overdub_toggle() { G("overdub_mode"); tap(COL_MODE, MASTER_ROW); }
static void g_flow_toggle() { G("record_flow"); tap(COL_FLOW, MASTER_ROW); }
static void g_takes_toggle() { G("takes_mono"); tap(COL_TAKES, MASTER_ROW); }
static void g_sync_toggle() { G("sync"); tap(COL_SYNC, MASTER_ROW); }
static void g_page() { int p = rn(2); G("page"); gpage = -1; goto_page(p); }
static void g_mixer() { goto_page(0); int r = row(), x = rr(2, 6); G("mixer"); tap(x, r); }
static void g_filter()
{
	goto_page(0); int r = row(), x = rr(2, 6);
	G("filter");
	K(COL_REV, r, true); W(uf(0.35, 0.8)); tap(x, r); W(uf(0.05, 0.4)); K(COL_REV, r, false);
}
static void g_balance()
{
	goto_page(0); int r = row(), x = rr(2, 6);
	G("balance");
	K(COL_ARM2, r, true); W(uf(0.1, 0.5)); tap(x, r); K(COL_ARM2, r, false);
}
static void g_reverse() { goto_page(0); int r = row(); G("reverse"); tap(COL_REV, r); }
static void g_speed() { goto_page(0); int r = row(), x = rr(8, 14); G("speed"); tap(x, r); }
static void g_play() { goto_page(0); int r = row(); G("play"); tap(COL_PLAY, r, chance(0.08) ? uf(1.1, 2.5) : -1); }
static void g_group()
{
	goto_page(0); int a = row(), b = row();
	if (a == b) b = a % 6 + 1;
	G("group");
	K(COL_PLAY, a, true); W(0.1); K(COL_PLAY, b, true); W(0.2); K(COL_PLAY, a, false); K(COL_PLAY, b, false);
}
static void g_pattern() { int x = rr(4, 7); G("pattern"); tap(x, 0); }
static void g_recall() { int x = rr(9, 12); G("recall"); tap(x, 0); }
/* cols 0-9 the master (col 9 silent); 10-15 the settings keys have their own gestures */
static void g_master() { int x = rn(10); G("master"); tap(x, MASTER_ROW); }
/* the clock key held, Knob Main swept: the tempo */
static void g_clock_tempo()
{
	G("clock_tempo");
	K(COL_CLOCK, MASTER_ROW, true); W(uf(0.05, 0.3));
	for (int i = 0, n = rr(1, 4); i < n; i++) { emit(mk('n', 0, rn(4096))); W(uf(0.02, 0.2)); }
	K(COL_CLOCK, MASTER_ROW, false);
}
static void g_delete_combo()
{
	int x, y;
	int k = rn(10);
	if (k < 4) { x = chance(0.5) ? rr(4, 7) : rr(9, 12); y = 0; }
	else if (k < 5) { x = COL_REC_PAGE; y = 0; }            /* ALT + REC: monitor */
	else if (gpage == 0) { x = COL_ARM; y = row(); }         /* clear a track */
	else { x = rn(16); y = row(); }
	G("delete_combo");
	K(COL_DELETE, 0, true); W(uf(0.1, 0.4)); tap(x, y); W(0.05); K(COL_DELETE, 0, false);
}
static void g_delete_reset() { G("delete_reset"); tap(COL_DELETE, 0, 5.3); }
static void g_monitor() { G("monitor"); tap(COL_MONITOR, MASTER_ROW); }
static void g_copy()
{
	/* hold a track's arm key, touch other rows' arm keys, release */
	goto_page(0); int s = row();
	G("copy");
	K(COL_ARM, s, true); W(uf(0.05, 0.3));
	int n = rr(1, 2);
	for (int i = 0; i < n; i++) { int d = row(); if (d != s) { tap(COL_ARM, d, uf(0.03, 0.2)); W(uf(0.02, 0.2)); } }
	K(COL_ARM, s, false);
}
static void g_pan_mode()
{
	/* dual mono: both arm keys held = pan mode, a pan key, release (or a
	 * quick two-key tap: the Direct A+B record) */
	goto_page(0); int r = row();
	G("pan_mode");
	K(COL_ARM, r, true); W(uf(0.01, 0.08)); K(COL_ARM2, r, true);
	if (chance(0.6)) { W(uf(0.05, 0.3)); tap(rr(2, 15), r); W(uf(0.05, 0.3)); }
	else W(uf(0.02, 0.1));
	if (chance(0.5)) { K(COL_ARM, r, false); W(uf(0, 0.05)); K(COL_ARM2, r, false); }
	else { K(COL_ARM2, r, false); W(uf(0, 0.05)); K(COL_ARM, r, false); }
}
/* a row whose track has audio (any row if none) */
static int content_row()
{
	int rows[6], n = 0;
	for (int t = 0; t < 6; t++) if (mlr_tracks[t].has_content) rows[n++] = t + 1;
	return n ? rows[rn(n)] : row();
}
static void dub_keys(int r)
{
	int n = rr(0, 3);
	for (int i = 0; i < n; i++) { W(uf(0.05, 0.6)); tap(rr(2, 6), r); }
}
/* Mostly: the track made able to take an overdub (1x, forward, no loop) */
static void od_ready(int r)
{
	if (!chance(0.75)) return;
	const mlr_track_t *tr = &mlr_tracks[r - 1];
	if (tr->speed_shift != 0) { tap(11, r); W(uf(0.05, 0.2)); }
	if (mlr_get_reverse(r - 1)) { tap(COL_REV, r); W(uf(0.05, 0.2)); }
	if (tr->loop_active) emit(mk('c', 7 /* LOOP */, r - 1, 0));
}
/* Overdub mode: arm a track with audio (dual mono: either lane's key),
 * the dub level keys on its row, stop after up to a couple of passes */
static void g_overdub()
{
	G("overdub");
	if (mlr_rec_overdub != MLR_REC_OVERDUB) tap(COL_MODE, MASTER_ROW);
	goto_page(0); int r = content_row();
	od_ready(r);
	int arm = dual() && chance(0.5) ? COL_ARM2 : COL_ARM;
	tap(arm, r);
	dub_keys(r);
	double len = mlr_tracks[r - 1].length_samples / (double)MLR_SAMPLE_RATE_HZ;
	W(uf(0.2, len > 0 ? 2.2 * len : 3.0));
	int lit = arm;
	if (dual() && chance(0.3)) { lit = arm ^ 1; tap(lit, r); W(uf(0.1, 1.0)); }   /* the unlit key: the other lane */
	dub_keys(r);
	tap(lit, r);
}
/* Replace mode, dual mono: the other lane's arm key on a track with audio
 * overdubs it on that lane; its own key replaces */
static void g_od_other_key()
{
	if (!dual()) { g_overdub(); return; }
	G("od_other_key");
	if (mlr_rec_overdub != MLR_REC_REPLACE) tap(COL_MODE, MASTER_ROW);
	goto_page(0); int r = content_row();
	const mlr_track_t *tr = &mlr_tracks[r - 1];
	int lane = tr->recorded_channel == MLR_CH_B ? 1 : 0;
	int col = chance(0.8) ? lane ^ 1 : lane;
	if (chance(0.15)) { tap(COL_REV, r); W(uf(0.05, 0.3)); }   /* a reversed track can't take it: refused */
	else od_ready(r);
	tap(col, r);
	dub_keys(r);
	double len = tr->length_samples / (double)MLR_SAMPLE_RATE_HZ;
	W(uf(0.2, len > 0 ? 1.5 * len : 3.0));
	tap(col, r);
}

static void g_switch_record()
{
	/* Switch flow (or a gated press): arm, switch Up/Down for a while, back */
	goto_page(0); int r = row();
	G("switch_record");
	if (chance(0.7)) tap(COL_ARM, r);
	W(uf(0.05, 1.0));
	emit(mk('s', chance(0.5) ? 2 : 0));
	W(uf(0.3, 6.0));
	if (chance(0.2)) tap(COL_ARM, r, uf(0.05, 0.5));   /* an arm key while the switch is over */
	emit(mk('s', 1));
}
static void g_pulse2_record()
{
	goto_page(0); int r = row();
	G("pulse2_record");
	if (!sh->connected[5]) emit(mk('j', 5, 1));
	if (chance(0.8)) tap(COL_ARM, r);
	W(uf(0.0, 1.0));
	emit(mk('p', 1, 1)); W(uf(0.05, 5.0)); emit(mk('p', 1, 0));
}
static void g_pulse1()
{
	G("pulse1");
	if (!sh->connected[4]) emit(mk('j', 4, 1));
	int n = rr(1, 8);
	for (int i = 0; i < n; i++) { emit(mk('p', 0, 1)); W(uf(0.002, 0.02)); emit(mk('p', 0, 0)); W(uf(0.05, 0.6)); }
}
static void g_cv()
{
	int i = rn(2);
	G("cv");
	if (!sh->connected[2 + i] || chance(0.2)) emit(mk('j', 2 + i, !sh->connected[2 + i]));
	int n = rr(1, 10);
	for (int k = 0; k < n; k++) { emit(mk('v', i, rr(-2048, 2047))); W(uf(0.01, 0.4)); }
}
static void g_jack()
{
	G("jack");
	int i = rn(10) < 6 ? rn(2) : rr(2, 5);
	emit(mk('j', i, !sh->connected[i]));
}
static void g_knob()
{
	G("knob");
	int k = rn(3);
	int n = rr(1, 6);
	for (int i = 0; i < n; i++) { emit(mk('n', k, chance(0.2) ? (chance(0.5) ? 0 : 4095) : rn(4096))); W(uf(0.01, 0.2)); }
}
static void g_tone()
{
	G("tone");
	int i = rn(2);
	double f = chance(0.15) ? 0 : (double)rr(100, 4000), a = chance(0.2) ? 0 : uf(0.02, 0.9);
	emit(mk('a', i, f, a));
}
static void g_switch_move()
{
	G("switch");
	emit(mk('s', rn(3))); W(uf(0.05, 2.0));
	if (chance(0.7)) emit(mk('s', 1));
}
static void g_rig()
{
	int t = rn(6);
	static const int ops[] = { PLAY, PLAY, STOP, LOOP, LOOP, PAN, LPF, OVERDUB, TOUCH, REC_START, REC_START, DEFAULTS,
	                           CV, SPLICE };
	int op = ops[rn(sizeof ops / sizeof ops[0])];
	G("rig");
	switch (op) {
	case PLAY: emit(mk('c', PLAY, t, rn(7) | (chance(0.3) ? 0x80 : 0))); break;
	case LOOP: {
		int a = rn(16), b = rn(16);
		if (a > b) { int x = a; a = b; b = x; }
		emit(mk('c', LOOP, t, chance(0.7) && a != b ? (a << 4) | b : 0));
	} break;
	case PAN: emit(mk('c', PAN, t, rn(13))); break;
	case LPF: emit(mk('c', LPF, t, rn(5))); break;
	case OVERDUB: emit(mk('c', OVERDUB, 0, rn(2) | (rn(5) << 1))); break;
	case REC_START:
		emit(mk('r', t)); W(uf(0.2, 4.0)); emit(mk('c', REC_STOP, t, 0));
		break;
	case CV: emit(mk('c', CV, rn(2), chance(0.3) ? 0 : chance(0.2) ? 255 : rn(255))); break;
	case SPLICE: emit(mk('c', SPLICE, chance(0.2) ? 6 : t, rn(256))); break;
	default: emit(mk('c', op, t, 0)); break;
	}
}
static void g_power()
{
	G("power");
	release_all();
	if (chance(0.5)) emit(mk('P', 0, rn(100000)));
	else emit(mk('P', rr(1, 400), rn(100000)));
}
/* Before a clean power cycle: the switch to the middle, a take or an
 * overdub stopped and an arm let go with the track's lit arm key */
static void stop_all()
{
	if (sh->sw != 1) emit(mk('s', 1));
	for (int i = 0, waits = 0; i < 4 && waits < 600;) {
		/* an overdub finishing its pass, no take running, nothing armed:
		 * wait for it (a tap now arms the track for a new take once the
		 * pass ends, and the next tap may come too late to stop it) */
		if (mlr_rec_track < 0 && mlr_od_state != MLR_OD_IDLE && card->rec_armed_track < 0) {
			W(0.5);
			waits++;
			continue;
		}
		int t = mlr_rec_track >= 0 ? mlr_rec_track : mlr_od_track >= 0 ? mlr_od_track : card->rec_armed_track;
		if (t < 0) break;
		goto_page(0);
		int col = dual() && mlr_tracks[t].recorded_channel == MLR_CH_B ? COL_ARM2 : COL_ARM;
		if (dual() && i >= 2) col ^= 1;
		tap(col, t + 1);
		W(0.5);
		i++;
	}
}
static void g_reboot() { G("reboot"); release_all(); stop_all(); emit(mk('R')); }
static void g_boot_swap()
{
	/* the switch held Down through a power cycle: the input mode swaps */
	G("boot_swap");
	release_all();
	emit(mk('s', 0));
	W(uf(0.0, 0.3));
	if (chance(0.6)) { stop_all(); emit(mk('s', 0)); emit(mk('R')); }
	else emit(mk('P', 0, rn(100000)));
}

typedef void (*gfn)(void);
struct GW { int w; gfn f; };
static const GW GESTURES[] = {
	{ 30, g_cut }, { 8, g_hold_cut }, { 10, g_loop }, { 5, g_flurry }, { 10, g_record }, { 3, g_quick_hold_arm },
	{ 3, g_overdub_toggle }, { 2, g_flow_toggle }, { 2, g_takes_toggle }, { 2, g_sync_toggle }, { 4, g_page }, { 5, g_mixer }, { 4, g_filter }, { 2, g_balance },
	{ 5, g_reverse }, { 6, g_speed }, { 6, g_play }, { 2, g_group }, { 4, g_pattern }, { 4, g_recall },
	{ 2, g_master }, { 1, g_clock_tempo }, { 2, g_delete_combo }, { 1, g_monitor }, { 8, g_rig }, { 2, g_copy }, { 2, g_pan_mode },
	{ 3, g_switch_record }, { 2, g_pulse2_record }, { 2, g_pulse1 }, { 2, g_cv }, { 2, g_jack }, { 3, g_knob },
	{ 4, g_tone }, { 1, g_switch_move }, { 3, g_overdub }, { 3, g_od_other_key },
};

static void gen_step()
{
	/* rarer ones by time, so a run of any length gets some */
	static const double POWER_EVERY = 75.0, REBOOT_EVERY = 90.0, SWAP_EVERY = 400.0, RESET_EVERY = 600.0;
	double p = 1.0 / 2.0 * 1.5;  /* gestures take ~1.5 s with the gap */
	double r = uf(0, 1);
	if (r < p / POWER_EVERY) { g_power(); return; }
	r -= p / POWER_EVERY;
	if (r < p / REBOOT_EVERY) { g_reboot(); return; }
	r -= p / REBOOT_EVERY;
	if (r < p / SWAP_EVERY) { g_boot_swap(); return; }
	r -= p / SWAP_EVERY;
	if (r < p / RESET_EVERY) { g_delete_reset(); return; }
	int total = 0;
	for (const GW &g : GESTURES) total += g.w;
	int k = rn(total);
	for (const GW &g : GESTURES) {
		if (k < g.w) {
			if (g.f == g_pan_mode && !dual()) g_balance();
			else g.f();
			break;
		}
		k -= g.w;
	}
	W(chance(0.8) ? uf(0.02, 0.3) : uf(0.5, 4.0));
}

/* ------------------------------------------------------------------ */
/* One boot                                                           */
/* ------------------------------------------------------------------ */

static void run_boot(void)
{
	memcpy(sim_flash, sh->flash, SIM_FLASH_BYTES);
	sim_flash_strict = 1;
	sim_flash_fail = flash_fail_cb;
	sim_pl_hook = power_cut_hook;
	sim_boot_adc = sh->sw == 0 ? 0 : sh->sw == 2 ? 4095 : 2048;
	sh->boots++;
	int kind = sh->boot_kind;
	uint8_t inmode_before = 0xFF;
	if (kind == 2) inmode_before = sh->snap.inmode;
	for (int i = 0; i < 6; i++) ComputerCard::sim_boot.connected[i] = sh->connected[i];
	for (int i = 0; i < 3; i++) ComputerCard::sim_boot.knobs[i] = sh->knobs[i];
	ComputerCard::sim_boot.sw = (ComputerCard::Switch)sh->sw;
	static MLRCard c;
	card = &c;
	/* the first boot (blank flash) and every boot after: check what came back */
	if (kind == 1) power_check();
	if (kind == 2) {
		scene_snap_t b;
		snap(&b, sh->snap.full);
		if (sh->sw == 0 && inmode_before != 0xFF) {
			/* held Down at power-up: the input mode swapped */
			if (b.inmode == inmode_before) fail("boot-swap", "switch held Down at power-up, input mode stays %u", b.inmode);
			b.inmode = inmode_before;
		}
		/* the knob owns the master level at power-up */
		sh->snap.master = b.master;
		snap_compare(&sh->snap, &b);
		sh->scene_checks++;
		guard_check();
		check_idle();
	}
	if (kind == 0) {
		guard_check();
		/* what the first boot found is what a power cut may bring back */
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			uint32_t n, ch, h;
			flash_track(t, &n, &ch, &h, &model[t].s);
			model[t].known = true; model[t].n = n; model[t].ch = ch;
			sh->cand_n[t] = 0; sh->cand_any[t] = 0;
			cand_add(t, n, ch, h);
		}
	}
	ur_prev = drops_prev = ovf_prev = 0;
	retries_prev = mlr_flash_verify_retries; fails_prev = mlr_flash_verify_failures;
	gpage = 0;  /* the card boots on the REC page */
	memset(held, 0, sizeof held);
	/* an armed cut left from the last boot goes on counting here */
	sim_pl_left = sh->cut_armed;
	t_frames = now_s();
	t_not_flushing = now_s();
	next_idle_check = 0;
	boot_t = now_s();
	if (sh->replay) {
		while (sh->rp < sh->nops) exec(sh->ops[sh->rp++]);
		idle(1.0);
	} else {
		/* half the seeds play in dual mono from the start */
		if (sh->boots == 1 && (sh->seed & 1) == 0) g_boot_swap();
		while (sh->mt < sh->dur) gen_step();
		release_all();
		stop_all();  /* a Direct take runs on until a key stops it */
		W(2.0);
	}
	/* the end: everything settles and checks out */
	double t0 = now_s();
	while (!quiescent() && now_s() - t0 < 60.0) idle(0.01);
	if (!quiescent()) fail("stuck-idle", "engine not idle 60 s after the last gesture");
	check_idle();
	_exit(0);
}

/* ------------------------------------------------------------------ */
/* main                                                               */
/* ------------------------------------------------------------------ */

static long load_ops(const char *path)
{
	FILE *f = fopen(path, "r");
	if (!f) { perror(path); exit(1); }
	char line[256];
	long n = 0;
	while (fgets(line, sizeof line, f) && n < MAX_OPS) {
		Op o;
		if (line[0] == '#' || line[0] == '\n') continue;
		if (line[0] == 'S') {  /* header: seed duration */
			unsigned long long s; double d;
			if (sscanf(line + 1, "%llu %lf", &s, &d) == 2) { sh->rng = s * 0x9E3779B97F4A7C15ull | 1; sh->seed = s; sh->dur = d; }
			continue;
		}
		parse_op(line, &o);
		sh->ops[n++] = o;
	}
	fclose(f);
	return n;
}

int main(int argc, char **argv)
{
	unsigned long long seed = 1;
	double minutes = 5.0;
	const char *out = nullptr, *in = nullptr;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "-s") && i + 1 < argc) seed = strtoull(argv[++i], nullptr, 10);
		else if (!strcmp(argv[i], "-t") && i + 1 < argc) minutes = atof(argv[++i]);
		else if (!strcmp(argv[i], "-o") && i + 1 < argc) out = argv[++i];
		else if (!strcmp(argv[i], "-r") && i + 1 < argc) in = argv[++i];
		else if (!strcmp(argv[i], "-q")) quiet = 1;
		else { fprintf(stderr, "usage: monkey [-s seed] [-t minutes] [-o ops] [-r ops] [-q]\n"); return 1; }
	}
	sh = (Shared *)mmap(nullptr, sizeof(Shared), PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANON, -1, 0);
	if (sh == MAP_FAILED) { perror("mmap"); return 1; }
	memset(sh->flash, 0xFF, SIM_FLASH_BYTES);
	for (uint32_t i = 0; i < AREA_START; i++) sh->flash[i] = guard_pat(i);
	for (uint32_t i = AREA_END; i < SIM_FLASH_BYTES; i++) sh->flash[i] = guard_pat(i);
	sh->rng = seed * 0x9E3779B97F4A7C15ull | 1;
	sh->seed = seed;
	sh->dur = minutes * 60.0;
	sh->knobs[0] = 4095; sh->knobs[1] = 4095; sh->knobs[2] = 2048;
	sh->sw = 1;
	sh->connected[0] = sh->connected[1] = true;
	sh->tf[0] = 440; sh->ta[0] = 0.3; sh->tf[1] = 660; sh->ta[1] = 0.3;
	if (in) {
		ops_path = in;
		sh->replay = 1;
		sh->nops = load_ops(in);
	} else {
		if (out) {
			ops_out = fopen(out, "w");
			if (!ops_out) { perror(out); return 1; }
			fprintf(ops_out, "# replay: monkey -r %s\n", out);
		}
	}
	/* half the seeds find old audio in the slots (no headers); a replay
	 * gets the same from its seed line */
	uint64_t r0 = rnd();
	if (r0 & 1)
		for (int s = 0; s < MLR_NUM_SLOTS; s++)
			memset(&sh->flash[MLR_SLOT_OFFSET(s) + MLR_HEADER_SIZE], 0x55, (size_t)(r0 >> 8) % (MLR_AUDIO_SIZE / 2));
	if (ops_out) { fprintf(ops_out, "S %llu %.3f\n", seed, sh->dur); fflush(ops_out); }
	fflush(stdout);
	fflush(stderr);
	for (;;) {
		pid_t pid = fork();
		if (pid < 0) { perror("fork"); return 1; }
		if (pid == 0) {
			run_boot();
			_exit(0);
		}
		int st = 0;
		waitpid(pid, &st, 0);
		if (WIFEXITED(st) && (WEXITSTATUS(st) == 10 || WEXITSTATUS(st) == 11)) continue;
		if (WIFEXITED(st) && WEXITSTATUS(st) == 0) break;
		if (WIFEXITED(st) && WEXITSTATUS(st) == 3) return 3;
		if (WIFSIGNALED(st)) fprintf(stderr, "CRASH signal %d\n", WTERMSIG(st));
		printf("CRASH status %d at t=%.3f op=%ld\n", st, sh->mt, sh->rp);
		return 4;
	}
	printf("ok seed=%llu sim=%.1fs ops=%ld gestures=%ld boots=%ld cuts=%ld torn=%ld cleans=%ld scene_checks=%ld "
	       "power_checks=%ld takes=%ld stereo=%ld od=%ld copies=%ld rig_starts=%ld rec_state_checks=%ld "
	       "full_checks=%ld led_checks=%ld refusals=%ld dual=%.0fs seek_wait_max=%.1fms max_flush=%.2fs\n",
	       sh->seed, sh->mt, sh->nops, sh->gestures, sh->boots, sh->cuts, sh->torn, sh->cleans, sh->scene_checks,
	       sh->power_checks, sh->takes, sh->stereo_takes, sh->od_sessions, sh->copies, sh->rig_starts,
	       sh->rec_state_checks, sh->full_checks, sh->led_checks, sh->refusals, sh->dual_s, 1000.0 * sh->seek_wait_max / MLR_SAMPLE_RATE_HZ,
	       sh->max_flush_s);
	return 0;
}
