/*
 * Card monkey: random grid gestures and module controls through the real
 * main.cpp (MLRCard) around the real engine, on the host card
 * (tools/sim/card: flash chip in RAM, busy after each erase and program as
 * on the card, core 1's mlr_io_task between samples, a virtual 16x8 grid).
 * The Stereo card's monkey (15b_MLRws_stereo/tools/sim/card/monkey.cpp)
 * cut down to what this card and its host card have: no rig commands, no
 * slot map, no take audio model (the tracks' lengths are checked, not
 * their ADPCM).
 *
 * A seeded generator, modelled on the hardware monkey (tools/rig/monkey.py),
 * plays the card: taps, holds, two-key loops, flurries, records (Direct and
 * Switch flow, Pulse In 2 gates, either lane's arm key), cuts while
 * recording, overdubs (Overdub mode with the dub level keys and the unlit
 * key mid-pass; Replace mode, the other lane's key, refused on a reversed
 * track), record mode and flow toggles, page switches, mixer, filter, pan
 * mode, reverse, speed, play / gate / group keys, patterns, recalls, DELETE
 * combos (clear, ALT + REC monitor, the 5 s reset), the arm-key copy
 * gesture, the master row, and the module: knobs, switch moves, Pulse In
 * 1 / 2, CV In 1 / 2, jacks plugged and pulled, the input tones, clean power
 * cycles (scene round trip) and power cuts at random times or in the middle
 * of a flash write.
 *
 * A power cycle is a fresh process: each boot is a fork() of the pristine
 * parent, so every static in main.cpp and mlr.c starts as on a real power-up;
 * the flash, the knobs / jacks / switch and the generator state live in a
 * shared mapping. A cut in a flash write leaves it half done (sim_card.c).
 *
 * Checked all the time (exit 3, "FAIL kind=<kind> ..."): no playback
 * underrun, no flash verify failure, no flash write outside the track /
 * scene area or over unerased bytes; nothing stuck (a flush, a scene save,
 * a copy, an overdub finishing, a Direct arm that hears its input, a cut's
 * seek or fade on a playing track, the grid redraw); row 0's LEDs as the
 * engine state says (flow, record mode, monitor, pattern and recall keys);
 * a refused overdub leaving the track's lane, lane pan flag and pan as
 * before its arm; no pattern playing with loop length 0; engine idle: each
 * track's RAM state as its header in flash; after a clean power cycle the
 * scene as it was saved; after a power cut each track's header valid or
 * absent, as RAM says, with the length it had or the one the write in
 * progress was making.
 *
 *   monkey [-s seed] [-t minutes] [-o file] [-r file] [-q]
 *
 * Exit: 0 ok ("ok seed=..."), 3 invariant failure ("FAIL kind=..."), other:
 * a crash (sanitizer report). Run through monkey.py (seeds, replay, shrink,
 * the ops files in regress/). MKWATCH=<track 0-5> prints each change of that track's
 * transport state; MKSTAT=1 the record / flash state and each ring's fill
 * every 0.5 s (MKSTAT=<n>: every n ms).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include "host_card.h"

/* main.cpp's calls that change track audio go through the monkey's
 * length model first (defined below). */
static void mon_stop_record(void);
static void mon_start_record(int t);
static void mon_clear_track(int t);
static bool mon_rewrite_track_header(int t);
static uint8_t mon_copy_track_mask(int src, uint8_t mask);
static bool mon_overdub_start(int t);
static void mon_rescan_track(int t);
#define mlr_stop_record mon_stop_record
#define mlr_start_record mon_start_record
#define mlr_clear_track mon_clear_track
#define mlr_rewrite_track_header mon_rewrite_track_header
#define mlr_copy_track_mask mon_copy_track_mask
#define mlr_overdub_start mon_overdub_start
#define mlr_rescan_track mon_rescan_track

#define main mlr_card_main
#define private public
#include "main.cpp"
#undef private
#undef main
#undef mlr_stop_record
#undef mlr_start_record
#undef mlr_clear_track
#undef mlr_rewrite_track_header
#undef mlr_copy_track_mask
#undef mlr_overdub_start
#undef mlr_rescan_track
#include "sim_card.h"
#include "sim_counters.h"

uint32_t time_us_32(void) { return (uint32_t)(sim_now_ns / 1000u); }

/* ------------------------------------------------------------------ */
/* Ops                                                                */
/* ------------------------------------------------------------------ */

/* One primitive, as written to / read from an ops file:
 *   g name          gesture marker (no action; the shrinker's blocks)
 *   w s             idle s seconds
 *   k x y z         grid key (then 1.5 ms: one UI tick at least)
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
static const int NCAND = 12;

typedef struct {
	int8_t speed_shift[6]; uint8_t reverse[6], vol[6], lpf[6], has[6], loop[6];
	int8_t pan[6]; int lc0[6], lc1[6]; uint32_t len[6];
	uint8_t groups[6], gate[6];
	uint16_t master, dub; uint8_t rot, cv2, cv1t, cv2t, mon, flow, od;
	uint16_t pcount[MLR_NUM_PATTERNS]; uint32_t plen[MLR_NUM_PATTERNS];
	mlr_event_t pev[MLR_NUM_PATTERNS][MLR_PATTERN_MAX_EVENTS];
	uint16_t rcount[MLR_NUM_RECALLS]; uint8_t rhas[MLR_NUM_RECALLS];
	mlr_event_t rev[MLR_NUM_RECALLS][MLR_PATTERN_MAX_EVENTS];
	int full;  /* track params compared too (no pattern playing at the save) */
} scene_snap_t;

/* Across power cycles (shared with every boot's process). */
struct Shared {
	uint8_t flash[SIM_FLASH_BYTES];
	uint64_t rng;
	unsigned long long seed;
	double mt, dur;
	int replay;
	long nops, rp;
	Op hist[HIST];
	long hist_n;
	int32_t knobs[3];
	int sw;
	bool connected[6];
	int16_t cv[2];
	bool pulse[2];
	double tf[2], ta[2];
	int boot_kind;           /* 0 first, 1 power cut, 2 clean (scene check) */
	scene_snap_t snap;
	uint32_t cand[6][NCAND]; /* lengths a track may come back with after a cut */
	int cand_n[6], cand_any[6];
	long cut_armed;
	long boots, cuts, torn, cleans, scene_checks, takes, od_sessions, copies, full_checks, power_checks, gestures,
	     led_checks, refusals;
	double max_flush_s;
	Op ops[MAX_OPS];
};
static Shared *sh;

static int quiet;
static FILE *ops_out;
static MLRCard *card;

/* ------------------------------------------------------------------ */
/* Failure                                                            */
/* ------------------------------------------------------------------ */

static void op_str(const Op &o, char *b, size_t n)
{
	switch (o.c) {
	case 'g': snprintf(b, n, "g %s", o.name); break;
	case 'w': snprintf(b, n, "w %.4f", o.a[0]); break;
	case 'R': snprintf(b, n, "R"); break;
	case 'a': snprintf(b, n, "a %d %.1f %.3f", (int)o.a[0], o.a[1], o.a[2]); break;
	case 'P': snprintf(b, n, "P %ld %ld", (long)o.a[0], (long)o.a[1]); break;
	case 'k': snprintf(b, n, "k %d %d %d", (int)o.a[0], (int)o.a[1], (int)o.a[2]); break;
	default: snprintf(b, n, "%c %d %d", o.c, (int)o.a[0], (int)o.a[1]); break;
	}
}

static void dump_state(void)
{
	fprintf(stderr, "state: rec %d armed %d od_track %d od_state %u flushing %d copying %d saving %d flush_track %d "
	        "flow %u od %u mon %u page %d sw %d\n",
	        mlr_rec_track, card ? card->rec_armed_track : -9, mlr_od_track, mlr_od_state, mlr_flushing, mlr_copying,
	        mlr_scene_saving, mlr_get_flush_track(), mlr_rec_flow, mlr_rec_overdub, mlr_monitor_mode,
	        card ? card->play_page : -1, sh->sw);
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		const mlr_pattern_t *pt = &mlr_patterns[p];
		fprintf(stderr, "  pattern %d state %u count %u len %u ms\n", p, pt->state, pt->count, pt->loop_len_ms);
	}
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		fprintf(stderr, "  t%d content %d play %d stop_pend %d len %u ph %u loop %d rev %d spd %u vol %u fade %d "
		        "seekp %d hand %d xf %d serv %d lane %u lanepan %d pan %d gate %d grp %02x\n",
		        t, tr->has_content, tr->playing, tr->stop_pending, tr->length_samples, tr->playhead, tr->loop_active,
		        tr->reverse, tr->speed_frac, tr->volume_frac, tr->fade_out_active, tr->fill_seek_pending,
		        tr->seek_handoff_pending, tr->seek_xfade_active, tr->seek_serving, tr->recorded_channel,
		        tr->lane_pan_pending, tr->pan, mlr_gate_mode[t], mlr_track_groups[t]);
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
/* Length model: what each track may hold after a power cut           */
/* ------------------------------------------------------------------ */

static void cand_add(int t, uint32_t n)
{
	for (int k = 0; k < sh->cand_n[t]; k++) if (sh->cand[t][k] == n) return;
	if (sh->cand_n[t] >= NCAND) { sh->cand_any[t] = 1; return; }
	sh->cand[t][sh->cand_n[t]++] = n;
}
static uint32_t cur_len(int t) { return mlr_tracks[t].has_content ? mlr_tracks[t].length_samples : 0; }

static void mon_start_record(int t)
{
	if (t >= 0 && t < 6) { cand_add(t, cur_len(t)); cand_add(t, 0); }
	mlr_start_record(t);
}
static void mon_stop_record(void)
{
	int t = mlr_rec_track;
	bool od = mlr_od_state != MLR_OD_IDLE;
	mlr_stop_record();
	if (t >= 0 && t < 6 && !od) {
		cand_add(t, mlr_tracks[t].length_samples);
		if (mlr_tracks[t].length_samples) sh->takes++;
	}
}
static void mon_clear_track(int t)
{
	mlr_clear_track(t);
	if (t >= 0 && t < 6) cand_add(t, 0);
}
static bool mon_rewrite_track_header(int t)
{
	bool r = mlr_rewrite_track_header(t);
	if (t >= 0 && t < 6) cand_add(t, 0);
	return r;
}
static uint8_t mon_copy_track_mask(int src, uint8_t mask)
{
	uint8_t acc = mlr_copy_track_mask(src, mask);
	if (acc) sh->copies++;
	for (int t = 0; t < 6; t++)
		if (acc & (1u << t)) { cand_add(t, cur_len(src)); cand_add(t, 0); }
	return acc;
}
static bool mon_overdub_start(int t)
{
	bool ok = mlr_overdub_start(t);
	if (ok) sh->od_sessions++;
	/* the session's commit rewrites the header in place (erase, then page
	 * 0 last): a cut in it leaves no track, as a metadata rewrite does */
	if (ok && t >= 0 && t < 6) cand_add(t, 0);
	return ok;
}
static void mon_rescan_track(int t) { mlr_rescan_track(t); if (t >= 0 && t < 6) sh->cand_any[t] = 1; }

/* ------------------------------------------------------------------ */
/* Flash checks                                                       */
/* ------------------------------------------------------------------ */

#define AREA_START MLR_TRACK_OFFSET(0)
#define AREA_END   (MLR_SCENE_OFFSET + MLR_SCENE_SECTORS * FLASH_SECTOR_SIZE)
static uint8_t guard_pat(uint32_t i) { return (uint8_t)(i * 131u + 7u); }

static void guard_check(void)
{
	for (uint32_t i = 0; i < AREA_START; i++)
		if (sim_flash[i] != guard_pat(i)) fail("flash-guard", "byte %u below the track area changed", i);
	for (uint32_t i = AREA_END; i < SIM_FLASH_BYTES; i++)
		if (sim_flash[i] != guard_pat(i)) fail("flash-guard", "byte %u past the scene area changed", i);
}

/* the track's header in flash: its sample count, or -1 if not a valid one */
static long flash_count(int t)
{
	mlr_track_header_t h;
	memcpy(&h, &sim_flash[MLR_TRACK_OFFSET(t)], sizeof h);
	if (h.magic != MLR_MAGIC || h.sample_count == 0 || h.sample_count > MLR_MAX_SAMPLES ||
	    h.num_keyframes > MLR_MAX_KEYFRAMES) return -1;
	/* an erase cut short can leave the magic and erase keyframe bytes:
	 * not a track (mlr.c hdr_usable) */
	for (uint32_t k = 0; k < h.num_keyframes; k++)
		for (int ch = 0; ch < MLR_NUM_CHANNELS; ch++)
			if ((uint8_t)h.keyframes[k].ch[ch].step_index > 88u) return -1;
	return (long)h.sample_count;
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

/* Engine idle: flash and RAM agree. */
static void check_idle(void)
{
	sh->full_checks++;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		long n = flash_count(t);
		if (tr->has_content != (n >= 0))
			fail("ram-flash", "track %d: RAM has_content %d (length %u), flash header %s", t, tr->has_content,
			     tr->length_samples, n >= 0 ? "valid" : "invalid");
		if (n >= 0 && (uint32_t)n != tr->length_samples)
			fail("ram-flash", "track %d: header %ld frames, RAM %u", t, n, tr->length_samples);
		sh->cand_n[t] = 0; sh->cand_any[t] = 0;
		cand_add(t, n >= 0 ? (uint32_t)n : 0);
	}
}

/* After a power cut: each track as its header says, with a length it had
 * or was being given. */
static void power_check(void)
{
	sh->power_checks++;
	guard_check();
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		long n = flash_count(t);
		if (tr->has_content != (n >= 0))
			fail("power-content", "track %d: has_content %d after the boot, flash header %s", t, tr->has_content,
			     n >= 0 ? "valid" : "invalid");
		uint32_t len = n >= 0 ? (uint32_t)n : 0;
		if (n >= 0 && len != tr->length_samples)
			fail("power-content", "track %d: header %u frames, RAM %u after the boot", t, len, tr->length_samples);
		bool found = sh->cand_any[t];
		for (int k = 0; k < sh->cand_n[t] && !found; k++) found = sh->cand[t][k] == len;
		if (!found) {
			char m[200];
			int l = snprintf(m, sizeof m, "allowed:");
			for (int k = 0; k < sh->cand_n[t] && l < (int)sizeof m - 16; k++)
				l += snprintf(m + l, sizeof m - (size_t)l, " %u", sh->cand[t][k]);
			fail("power-length", "track %d holds %u frames after a power cut; %s", t, len, m);
		}
		sh->cand_n[t] = 0; sh->cand_any[t] = 0;
		cand_add(t, len);
	}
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
		s->len[t] = tr->has_content ? tr->length_samples : 0;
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
#define CMP(field, fmt) do { if (a->field != b->field) fail("scene", #field ": saved " fmt ", after the power cycle " fmt, a->field, b->field); } while (0)
	for (int t = 0; t < 6; t++) {
		CMP(has[t], "%u"); CMP(len[t], "%u");
		CMP(groups[t], "%u"); CMP(gate[t], "%u");
		if (a->full) {
			CMP(speed_shift[t], "%d"); CMP(reverse[t], "%u"); CMP(vol[t], "%u"); CMP(lpf[t], "%u");
			CMP(pan[t], "%d"); CMP(loop[t], "%u"); CMP(lc0[t], "%d"); CMP(lc1[t], "%d");
		}
	}
	if (a->full) CMP(master, "%u");
	CMP(dub, "%u"); CMP(rot, "%u"); CMP(cv2, "%u"); CMP(cv1t, "%u"); CMP(cv2t, "%u");
	CMP(mon, "%u"); CMP(flow, "%u"); CMP(od, "%u");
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

static double now_s() { return sim_now_ns / 1e9; }

static uint32_t ur_prev, fails_prev;
static double t_flush0 = -1, t_save0 = -1, t_copy0 = -1, t_odfin0 = -1, t_listen0 = -1, t_pending0 = -1, t_ring0 = -1,
              t_frames = 0;
static double t_seek0[6] = { -1, -1, -1, -1, -1, -1 }, t_fade0[6] = { -1, -1, -1, -1, -1, -1 };
static long frames_prev;
static double next_led, next_idle_check;
static uint32_t led_sig_prev;
static double led_sig_t;
static double t_not_flushing;
static long flash_ops_seen = -1;

static bool loud_source(int t)
{
	bool a = sh->connected[0] && sh->ta[0] >= 0.05, b = sh->connected[1] && sh->ta[1] >= 0.05;
	uint8_t c = mlr_tracks[t].recorded_channel;
	return c == MLR_CH_A ? a : c == MLR_CH_B ? b : (a || b);
}

static void timer(bool cond, double &t0, double limit, const char *kind, const char *what, int t = -1)
{
	if (!cond) { t0 = -1; return; }
	if (t0 < 0) { t0 = now_s(); return; }
	if (now_s() - t0 > limit) {
		if (t >= 0) fail(kind, "track %d: %s for %.1f s", t + 1, what, now_s() - t0);
		fail(kind, "%s for %.1f s", what, now_s() - t0);
	}
}

static uint32_t led_signature(void)
{
	uint32_t s = mlr_rec_flow | mlr_rec_overdub << 1 | (mlr_monitor_mode != MLR_MON_OFF) << 2 |
	             (uint32_t)(mlr_recall_active + 1) << 3;
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) s = s * 7u + mlr_patterns[p].state;
	for (int r = 0; r < MLR_NUM_RECALLS; r++) s = s * 3u + mlr_recalls[r].has_data + 2u * mlr_recalls[r].recording;
	return s;
}

static void check_leds(void)
{
	/* row 0 once the state has held for 0.3 s with no flush */
	uint32_t sig = led_signature();
	if (sig != led_sig_prev) { led_sig_prev = sig; led_sig_t = now_s(); return; }
	if (now_s() - led_sig_t < 0.3 || mlr_flushing || t_not_flushing < 0 || now_s() - t_not_flushing < 0.3) return;
	if (card->delete_reset_flash_samples_remaining_ || card->monitor_flash_samples_remaining_) return;
	sh->led_checks++;
	const uint8_t *row = sim_grid_led[0];
	int want;
	want = mlr_rec_flow == MLR_REC_FLOW_DIRECT ? 12 : 3;
	if (row[2] != want) fail("led", "flow key %u, flow %u (want %d)", row[2], mlr_rec_flow, want);
	want = mlr_rec_overdub == MLR_REC_OVERDUB ? 12 : 3;
	if (row[3] != want) fail("led", "record mode key %u, overdub %u (want %d)", row[3], mlr_rec_overdub, want);
	want = mlr_monitor_mode != MLR_MON_OFF ? 12 : 3;
	if (row[15] != want) fail("led", "monitor key %u, monitor %u (want %d)", row[15], mlr_monitor_mode, want);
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
	uint32_t ur = 0;
	for (int t = 0; t < 6; t++) ur += mlr_sim_pcm_underruns[t];
	if (ur != ur_prev) {
		int t = 0;
		for (; t < 6 && !mlr_sim_pcm_underruns[t]; t++) {}
		fail("underrun", "playback underruns +%u (first track %d)", ur - ur_prev, t);
	}
	/* an overdub's ring overflow counts as a page drop too: name it first */
	if (mlr_sim_overdub_overflows)
		fail("od-overflow", "overdub overflows +%u (page ring %u used; the overdub ended there)",
		     mlr_sim_overdub_overflows, (unsigned)(uint8_t)(mlr_page_ring.w - mlr_page_ring.r));
	if (mlr_sim_rec_page_drops) fail("rec-drop", "record page drops +%u", mlr_sim_rec_page_drops);
	if (mlr_flash_verify_failures != fails_prev) fail("verify", "flash verify failures %u", mlr_flash_verify_failures);
	if (mlr_flushing) t_not_flushing = -1;
	else if (t_not_flushing < 0) t_not_flushing = now_s();
}

/* MKSTAT=1: the record / flash state every 0.5 s (MKSTAT=<n> > 1: every n ms) */
static int stat_ms = getenv("MKSTAT") ? (atoi(getenv("MKSTAT")) > 1 ? atoi(getenv("MKSTAT")) : 500) : 0;
static void print_stat(void)
{
	static double next;
	if (now_s() < next) return;
	next = now_s() + stat_ms / 1000.0;
	fprintf(stderr, "[%.3f b%ld] armed %d rec %d od %d/%u flushing %d copying %d saving %d flush_track %d ring %u/%u busy %.1fms "
	        "avail", now_s(), sh->boots, card->rec_armed_track, mlr_rec_track, mlr_od_track, mlr_od_state, mlr_flushing, mlr_copying,
	        mlr_scene_saving, mlr_get_flush_track(), mlr_page_ring.r, mlr_page_ring.w, sim_flash_busy_ns / 1e6);
	for (int t = 0; t < 6; t++)
		fprintf(stderr, " %u%s", mlr_tracks[t].pcm.w - mlr_tracks[t].pcm.r, mlr_tracks[t].fill_seek_pending ? "s" : "");
	fprintf(stderr, "\n");
}

static void stuck_checks(void)
{
	if (stat_ms) print_stat();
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
	int a = card->rec_armed_track;
	bool direct_mid = mlr_rec_flow == MLR_REC_FLOW_DIRECT && sh->sw == 1;
	timer(a >= 0 && direct_mid && mlr_rec_track < 0 && !mlr_tracks[a].has_content && loud_source(a) && !mlr_flushing,
	      t_listen0, 12.0, "stuck-armed", "a Direct arm on an empty track hearing its input, no take");
	/* (an overdub finishing its pass holds the take until the pass ends,
	 * up to a loop of a 17.5 s track: start_direct_record retries) */
	timer(a >= 0 && direct_mid && mlr_rec_track < 0 && card->direct_start_pending_ && !mlr_flushing, t_pending0,
	      12.0 + (mlr_od_state != MLR_OD_IDLE ? odlim : 0.0), "stuck-armed",
	      "a Direct tap on a track with audio waiting to record");
	timer(mlr_page_ring.r != mlr_page_ring.w && mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE, t_ring0, 20.0,
	      "stuck-pages", "record pages left in the ring with nothing recording");
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		bool on = tr->has_content && tr->playing && !tr->stop_pending;
		timer(on && (tr->fill_seek_pending || tr->seek_handoff_pending), t_seek0[t], 2.0, "stuck-seek", "seek pending", t);
		/* a loop shorter than the fades (a take of a few frames) wraps
		 * inside them: faded out nearly all the time, by design */
		uint32_t span = tr->loop_active ? tr->loop_end_sample - tr->loop_start_sample : tr->length_samples;
		bool short_loop = (uint64_t)span * 256u < (uint64_t)4u * MLR_FADE_SAMPLES * tr->speed_frac;
		timer(on && tr->fade_out_active && !short_loop, t_fade0[t], 2.0, "stuck-fade", "faded out while playing", t);
	}
	if (sim_grid_frames != frames_prev || mlr_flushing) { frames_prev = sim_grid_frames; t_frames = now_s(); }
	if (now_s() - t_frames > 2.0) fail("stuck-leds", "no grid frame for %.1f s", now_s() - t_frames);
}

/* A refused overdub (the arm key flickers) leaves the track as it was
 * before it was armed: its lane, the lane pan flag, its pan. */
struct LaneSnap { uint8_t ch; bool pend; int8_t pan; bool valid, pan_free; };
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
			if (tr->recorded_channel != lane_snap[t].ch || tr->lane_pan_pending != lane_snap[t].pend ||
			    (tr->pan != lane_snap[t].pan && !lane_snap[t].pan_free))
				fail("refused-od", "track %d: overdub refused, lane %u pending %d pan %d; before the arm %u %d %d", t,
				     tr->recorded_channel, tr->lane_pan_pending, tr->pan, lane_snap[t].ch, lane_snap[t].pend,
				     lane_snap[t].pan);
		}
	}
	refuse_prev = rf;
	/* An overdub that started from this arm moved the lane for good (the
	 * card drops its snapshot then): stopped before its pass with the
	 * track still armed, a later refused start has nothing to put back. */
	if (mlr_od_track >= 0 && mlr_od_track < 6) lane_snap[mlr_od_track].valid = false;
	for (int t = 0; t < 6; t++) {
		if (card->rec_armed_track == t || mlr_rec_track == t) continue;
		const mlr_track_t *tr = &mlr_tracks[t];
		lane_snap[t] = { tr->recorded_channel, tr->lane_pan_pending, tr->pan, true, false };
	}
}

/* MKWATCH=<track 0-5>: print each change of the track's transport state */
static int watch_t = getenv("MKWATCH") ? atoi(getenv("MKWATCH")) : -1;
static void watch_track(void)
{
	static char prev[256];
	char b[256];
	const mlr_track_t *tr = &mlr_tracks[watch_t];
	snprintf(b, sizeof b, "c%d pl%d sp%d fsp%d serv%d hand%d xf%d fo%d foc%u rev%d spd%u lane%u lp%d pan%d",
	         tr->has_content, tr->playing, tr->stop_pending, tr->fill_seek_pending, tr->seek_serving,
	         tr->seek_handoff_pending, tr->seek_xfade_active, tr->fade_out_active, tr->fade_out_count, tr->reverse,
	         tr->speed_frac, tr->recorded_channel, tr->lane_pan_pending, tr->pan);
	if (strcmp(b, prev)) {
		strcpy(prev, b);
		fprintf(stderr, "[%.5f b%ld] t%d %s ph=%u\n", sim_now_ns / 1e9, sh->boots, watch_t, b, tr->playhead);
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
	/* core 1 as card.cpp: io passes while no flash op runs; a write that
	 * ends inside one pass leaves the flush flag up until it is done */
	const uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	static bool flush_held;
	bool flushing0 = mlr_flushing;
	for (int i = 0; i < 4 && sim_flash_busy_ns == 0; i++) mlr_io_task();
	if (flushing0 && !mlr_flushing && sim_flash_busy_ns > 0) { mlr_flushing = true; flush_held = true; }
	sim_flash_busy_ns = sim_flash_busy_ns > dt ? sim_flash_busy_ns - dt : 0;
	if (flush_held && sim_flash_busy_ns == 0) { mlr_flushing = false; flush_held = false; }
	MLRCard::service_panel_vu_leds_core1();
	MLRCard::service_grid_redraw_core1();
	sim_now_ns += dt;
	sh->mt += DT;
	if (watch_t >= 0) watch_track();
	running_checks();
	static unsigned div;
	if (++div >= MLR_SAMPLE_RATE_HZ / 1000u) {  /* 1 ms */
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
		 * (pan mode): the refusal leaves that be */
		if (o.a[2] && o.a[0] >= 2 && o.a[1] >= 1 && o.a[1] <= 6 && card && card->play_page == 0)
			lane_snap[(int)o.a[1] - 1].pan_free = true;
		sim_grid_key((int)o.a[0], (int)o.a[1], (int)o.a[2]); idle(0.0015); break;
	case 'n': sh->knobs[(int)o.a[0] % 3] = (int32_t)o.a[1]; idle(0.001); break;
	case 's': sh->sw = (int)o.a[0]; idle(0.001); break;
	case 'j': sh->connected[(int)o.a[0] % 6] = o.a[1] != 0; idle(0.001); break;
	case 'p': sh->pulse[(int)o.a[0] & 1] = o.a[1] != 0; idle(0.001); break;
	case 'v': sh->cv[(int)o.a[0] & 1] = (int16_t)o.a[1]; idle(0.001); break;
	case 'a': sh->tf[(int)o.a[0] & 1] = o.a[1]; sh->ta[(int)o.a[0] & 1] = o.a[2]; break;
	case 'P':
		if (o.a[0] == 0) power_cut_hook();
		sh->cut_armed = (long)o.a[0];
		sim_pl_left = (long)o.a[0];
		sim_pl_rng = (uint64_t)o.a[1] * 2654435761u + 1u;
		break;
	case 'R': clean_power_cycle(); break;
	default: fail("ops", "unknown op %c", o.c);
	}
}

static void emit(const Op &o)
{
	if (sh->nops >= MAX_OPS) fail("ops", "too many ops");
	sh->ops[sh->nops++] = o;
	sh->rp = sh->nops;
	if (ops_out) {
		char b[64];
		op_str(o, b, sizeof b);
		fprintf(ops_out, "%s\n", b);
		fflush(ops_out);
	}
	exec(o);
}

static Op mk(char c, double a = 0, double b = 0, double d = 0, double e = 0)
{
	Op o; memset(&o, 0, sizeof o); o.c = c; o.a[0] = a; o.a[1] = b; o.a[2] = d; o.a[3] = e; return o;
}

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
	card->note_settings_changed();  /* the autosave writes the scene */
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
/* Generator                                                          */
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

static const int COL_REC_PAGE = 0, COL_CUT_PAGE = 1, COL_FLOW = 2, COL_MODE = 3, COL_DELETE = 14, COL_MONITOR = 15;
static const int COL_ARM = 0, COL_ARM2 = 1, COL_REV = 7, COL_PLAY = 15, MASTER_ROW = 7;
static int gpage = -1;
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
	int arm = chance(0.6) ? COL_ARM : COL_ARM2;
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
static void g_overdub_toggle() { G("overdub_mode"); tap(COL_MODE, 0); }
static void g_flow_toggle() { G("record_flow"); tap(COL_FLOW, 0); }
static void g_page() { int p = rn(2); G("page"); gpage = -1; goto_page(p); }
static void g_mixer() { goto_page(0); int r = row(), x = rr(2, 6); G("mixer"); tap(x, r); }
static void g_filter()
{
	goto_page(0); int r = row(), x = rr(2, 6);
	G("filter");
	K(COL_REV, r, true); W(uf(0.35, 0.8)); tap(x, r); W(uf(0.05, 0.4)); K(COL_REV, r, false);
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
static void g_master() { int x = rn(16); G("master"); tap(x, MASTER_ROW); }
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
static void g_monitor() { G("monitor"); tap(COL_MONITOR, 0); }
static void g_copy()
{
	goto_page(0); int s = row();
	G("copy");
	K(COL_ARM, s, true); W(uf(0.05, 0.3));
	int n = rr(1, 2);
	for (int i = 0; i < n; i++) { int d = row(); if (d != s) { tap(COL_ARM, d, uf(0.03, 0.2)); W(uf(0.02, 0.2)); } }
	K(COL_ARM, s, false);
}
static void g_pan_mode()
{
	goto_page(0); int r = row();
	G("pan_mode");
	K(COL_ARM, r, true); W(uf(0.01, 0.08)); K(COL_ARM2, r, true);
	if (chance(0.6)) { W(uf(0.05, 0.3)); tap(rr(2, 15), r); W(uf(0.05, 0.3)); }
	else W(uf(0.02, 0.1));
	if (chance(0.5)) { K(COL_ARM, r, false); W(uf(0, 0.05)); K(COL_ARM2, r, false); }
	else { K(COL_ARM2, r, false); W(uf(0, 0.05)); K(COL_ARM, r, false); }
}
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
	if (tr->loop_active) {
		/* a cut outside the loop clears it */
		int c = tr->loop_col_start > 0 ? 0 : 15;
		goto_page(1); tap(c, r); W(uf(0.05, 0.2)); goto_page(0);
	}
}
static void g_overdub()
{
	G("overdub");
	if (mlr_rec_overdub != MLR_REC_OVERDUB) tap(COL_MODE, 0);
	goto_page(0); int r = content_row();
	od_ready(r);
	int arm = chance(0.5) ? COL_ARM2 : COL_ARM;
	tap(arm, r);
	dub_keys(r);
	double len = mlr_tracks[r - 1].length_samples / (double)MLR_SAMPLE_RATE_HZ;
	W(uf(0.2, len > 0 ? 2.2 * len : 3.0));
	int lit = arm;
	if (chance(0.3)) { lit = arm ^ 1; tap(lit, r); W(uf(0.1, 1.0)); }   /* the unlit key: the other lane */
	dub_keys(r);
	tap(lit, r);
}
static void g_od_other_key()
{
	G("od_other_key");
	if (mlr_rec_overdub != MLR_REC_REPLACE) tap(COL_MODE, 0);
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
	goto_page(0); int r = row();
	G("switch_record");
	if (chance(0.7)) tap(chance(0.5) ? COL_ARM : COL_ARM2, r);
	W(uf(0.05, 1.0));
	emit(mk('s', chance(0.5) ? 2 : 0));
	W(uf(0.3, 6.0));
	if (chance(0.2)) tap(COL_ARM, r, uf(0.05, 0.5));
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
static void g_jack() { G("jack"); int i = rn(10) < 6 ? rn(2) : rr(2, 5); emit(mk('j', i, !sh->connected[i])); }
static void g_knob()
{
	G("knob");
	int k = rn(3), n = rr(1, 6);
	for (int i = 0; i < n; i++) { emit(mk('n', k, chance(0.2) ? (chance(0.5) ? 0 : 4095) : rn(4096))); W(uf(0.01, 0.2)); }
}
static void g_tone()
{
	G("tone");
	int i = rn(2);
	double f = chance(0.15) ? 0 : (double)rr(100, 4000), a = chance(0.2) ? 0 : uf(0.02, 0.9);
	emit(mk('a', i, f, a));
}
static void g_switch_move() { G("switch"); emit(mk('s', rn(3))); W(uf(0.05, 2.0)); if (chance(0.7)) emit(mk('s', 1)); }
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
	for (int i = 0; i < 4; i++) {
		int t = mlr_rec_track >= 0 ? mlr_rec_track : mlr_od_track >= 0 ? mlr_od_track : card->rec_armed_track;
		if (t < 0) break;
		goto_page(0);
		int col = mlr_tracks[t].recorded_channel == MLR_CH_B ? COL_ARM2 : COL_ARM;
		if (i >= 2) col ^= 1;
		tap(col, t + 1);
		W(0.5);
	}
}
static void g_reboot() { G("reboot"); release_all(); stop_all(); emit(mk('R')); }

typedef void (*gfn)(void);
struct GW { int w; gfn f; };
static const GW GESTURES[] = {
	{ 30, g_cut }, { 8, g_hold_cut }, { 10, g_loop }, { 5, g_flurry }, { 10, g_record }, { 3, g_quick_hold_arm },
	{ 3, g_overdub_toggle }, { 2, g_flow_toggle }, { 4, g_page }, { 5, g_mixer }, { 4, g_filter },
	{ 5, g_reverse }, { 6, g_speed }, { 6, g_play }, { 2, g_group }, { 4, g_pattern }, { 4, g_recall },
	{ 2, g_master }, { 2, g_delete_combo }, { 1, g_monitor }, { 2, g_copy }, { 3, g_pan_mode },
	{ 3, g_switch_record }, { 2, g_pulse2_record }, { 2, g_pulse1 }, { 2, g_cv }, { 2, g_jack }, { 3, g_knob },
	{ 4, g_tone }, { 1, g_switch_move }, { 4, g_overdub }, { 4, g_od_other_key },
};

static void gen_step()
{
	static const double POWER_EVERY = 75.0, REBOOT_EVERY = 90.0, RESET_EVERY = 600.0;
	double p = 1.0 / 2.0 * 1.5;
	double r = uf(0, 1);
	if (r < p / POWER_EVERY) { g_power(); return; }
	r -= p / POWER_EVERY;
	if (r < p / REBOOT_EVERY) { g_reboot(); return; }
	r -= p / REBOOT_EVERY;
	if (r < p / RESET_EVERY) { g_delete_reset(); return; }
	int total = 0;
	for (const GW &g : GESTURES) total += g.w;
	int k = rn(total);
	for (const GW &g : GESTURES) {
		if (k < g.w) { g.f(); break; }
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
	sh->boots++;
	int kind = sh->boot_kind;
	for (int i = 0; i < 6; i++) ComputerCard::sim_boot.connected[i] = sh->connected[i];
	for (int i = 0; i < 3; i++) ComputerCard::sim_boot.knobs[i] = sh->knobs[i];
	ComputerCard::sim_boot.sw = (ComputerCard::Switch)sh->sw;
	static MLRCard c;
	card = &c;
	if (kind == 1) power_check();
	if (kind == 2) {
		scene_snap_t b;
		snap(&b, sh->snap.full);
		sh->snap.master = b.master;  /* the knob owns the master level at power-up */
		snap_compare(&sh->snap, &b);
		sh->scene_checks++;
		guard_check();
		check_idle();
	}
	if (kind == 0) {
		guard_check();
		/* what the first boot found is what a power cut may bring back */
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			long n = flash_count(t);
			sh->cand_n[t] = 0; sh->cand_any[t] = 0;
			cand_add(t, n >= 0 ? (uint32_t)n : 0);
		}
	}
	ur_prev = 0;
	fails_prev = mlr_flash_verify_failures;
	gpage = 0;
	memset(held, 0, sizeof held);
	sim_pl_left = sh->cut_armed;
	t_frames = now_s();
	t_not_flushing = now_s();
	next_idle_check = 0;
	if (sh->replay) {
		while (sh->rp < sh->nops) exec(sh->ops[sh->rp++]);
		idle(1.0);
	} else {
		while (sh->mt < sh->dur) gen_step();
		release_all();
		stop_all();  /* a Direct take runs on until a key stops it */
		W(2.0);
	}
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
		Op o; memset(&o, 0, sizeof o);
		char name[32] = "";
		if (line[0] == '#' || line[0] == '\n') continue;
		o.c = line[0];
		if (o.c == 'g') { sscanf(line + 1, "%31s", name); snprintf(o.name, sizeof o.name, "%s", name); }
		else if (o.c == 'S') {
			unsigned long long s; double d;
			if (sscanf(line + 1, "%llu %lf", &s, &d) == 2) { sh->rng = s * 0x9E3779B97F4A7C15ull | 1; sh->seed = s; sh->dur = d; }
			continue;
		} else sscanf(line + 1, "%lf %lf %lf %lf", &o.a[0], &o.a[1], &o.a[2], &o.a[3]);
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
		else { fprintf(stderr, "usage: monkey [-s seed] [-t minutes] [-o file] [-r file] [-q]\n"); return 1; }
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
		sh->replay = 1;
		sh->nops = load_ops(in);
	} else if (out) {
		ops_out = fopen(out, "w");
		if (!ops_out) { perror(out); return 1; }
		fprintf(ops_out, "# replay: monkey -r %s\n", out);
	}
	/* half the seeds find old audio in the track areas (no headers) */
	uint64_t r0 = rnd();
	if (r0 & 1)
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			memset(&sh->flash[MLR_TRACK_OFFSET(t) + MLR_HEADER_SIZE], 0x55, (size_t)(r0 >> 8) % (MLR_AUDIO_SIZE / 2));
	if (ops_out) { fprintf(ops_out, "S %llu %.3f\n", seed, sh->dur); fflush(ops_out); }
	fflush(stdout);
	fflush(stderr);
	for (;;) {
		pid_t pid = fork();
		if (pid < 0) { perror("fork"); return 1; }
		if (pid == 0) { run_boot(); _exit(0); }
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
	       "power_checks=%ld takes=%ld od=%ld copies=%ld full_checks=%ld led_checks=%ld refusals=%ld max_flush=%.2fs\n",
	       sh->seed, sh->mt, sh->nops, sh->gestures, sh->boots, sh->cuts, sh->torn, sh->cleans, sh->scene_checks,
	       sh->power_checks, sh->takes, sh->od_sessions, sh->copies, sh->full_checks, sh->led_checks, sh->refusals,
	       sh->max_flush_s);
	return 0;
}
