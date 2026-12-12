/*
 * Host card: main.cpp's MLRCard (grid key handling, the record state
 * machine, the Direct flow, the perf build's rig commands and rec_state)
 * around the real engine (mlr.c), with the flash chip in RAM and core 1's
 * mlr_io_task() run between samples. Core 1 is blocked for each erase and
 * page program as long as the card's chip takes (sim_timing.h; the spare's
 * background erase in slices through sim_flash_sus.h) and for its XIP
 * reads (SIM_CARD_READ_NS per byte), so core 0 sees the flush flags and
 * the take tests as on a card. Grid keys go in as monome events, the rig's
 * commands and counters as its USB messages (E2, E0), and the outputs are
 * measured in bands, as the rig measures a card.
 *
 *   card <scenario>      exit 0 = pass, 3 = fail
 *
 * Scenarios (stereo input mode unless named dual mono):
 *   takes_rig      the card test's flash stage: REC_START, a 6.2 s take,
 *                  REC_STOP, rec_state polled (two ready polls in a row),
 *                  STOP, the next REC_START: 6 tracks, two rounds. JACKS=
 *                  in2 (default: mono takes), both or none (stereo takes).
 *                  No REC_START refused (rec_busy 0), all 12 started, no
 *                  page dropped, every take in its slot, each wait REC_STOP
 *                  to ready <= 0.7 s (mono) / 3.0 s (stereo).
 *   pulse2_during_erase
 *                  Pulse In 2 goes high while the spare's erase block is in
 *                  flight (mlr_take_soon, not mlr_take_ready) and stays
 *                  high: the take starts once it may; falling edge stops.
 *                  High in the re-arm delay: starts after it; let go in the
 *                  delay: no take.
 *   grid_direct_takes
 *                  Direct flow, grid keys: an empty row listens and starts
 *                  on the input level, its key stops it; a tap on another
 *                  row during a take stops it and arms that row (lane to
 *                  lane); a row with audio records on the tap. Stereo mode
 *                  with both jacks (stereo takes: In 1 -> Out 1, In 2 ->
 *                  Out 2) and In 2 only (mono takes from In 2), then dual
 *                  mono (col 0 = In 1 -> Out 1, col 1 = In 2 -> Out 2).
 *   odlanekey      dual mono, the Mono card's lane test key for key: a lane
 *                  picked on an empty track, the lane switched during a
 *                  take, then in Overdub mode a track armed with the other
 *                  key moves to that side when the overdub starts, a tap on
 *                  the unlit key during the overdub moves it back. DUB=<q8>
 *                  the saved dub level (0: only the overdub shows the lane).
 *   odreplacekey   dual mono, Replace mode, Direct flow: 1. the other
 *                  lane's arm key on a track with audio (on Out 2, armed
 *                  with col 0) overdubs it and moves it to Out 1, the old
 *                  audio kept at the dub level; 2. the lane's own key
 *                  (col 0) replaces it; 3. the other key on a track that
 *                  can't take an overdub (reversed) is refused (the key
 *                  flickers, no take, the audio as it was).
 *   defaults_cmd   the rig's DEFAULTS: monitor, speeds, directions,
 *                  volumes, pans, filters, loops, record mode, dub level and
 *                  flow, CV and splice overrides back to the documented
 *                  state, patterns not recording, the audio kept; refused
 *                  (rec_busy) while a take runs or a track is armed.
 *   quality_rig    the card test's tracks stage (3 s tone takes, 500..6000
 *                  Hz, both jacks: stereo takes) then its quality stage on
 *                  the same tracks: t2 takes 4.9 s of silence and plays it
 *                  back silent on both outputs (card run 10 heard loud
 *                  noise there; not reproduced here). OLD=<bytes> earlier
 *                  audio in every slot (default 1 MB).
 *
 * Environment: SIM_READ_NS core 1's read time per byte (default 330),
 * NOISE=<n> silent inputs carry +-n codes of noise, DC=<n> at code n,
 * STRICT=1 programming over unerased bytes fails, VERBOSE=1 more output.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <vector>
#include "host_card.h"
/* The perf build's profiler interrupt (prof_isr) is naked Cortex-M code:
 * compiled out here (it never runs: no alarm is claimed). */
#define naked noinline
#define __asm if (0) __asm__
#define main mlr_card_main
#define private public
#include "main.cpp"
#undef private
#undef main
#undef __asm
#undef naked
#include "sim_card.h"
#include "sim_counters.h"

/* main.cpp sees pico/time.h with C++ linkage */
uint32_t time_us_32(void) { return (uint32_t)(sim_now_ns / 1000u); }

static MLRCard *card;
static int verbose;

/* ---- inputs: a tone per audio input ---- */
struct Tone { double f = 0, amp = 0, ph = 0; };
static Tone tone[2];
static int in_noise;                      /* NOISE=<n>: silent inputs carry +-n codes of noise */
static int in_dc;                         /* DC=<n>: silent inputs sit at code n */

/* ---- outputs, kept for band measurements ---- */
static std::vector<int16_t> outL, outR;
static const size_t OUT_KEEP = 16u * MLR_SAMPLE_RATE_HZ;

static uint64_t step_hook_every;          /* samples; 0 = no hook */
static void (*step_hook)(void);

static void step()
{
	for (int i = 0; i < 2; i++) {
		Tone &t = tone[i];
		if (t.amp > 0.0 && t.f > 0.0) {
			card->sim.audio[i] = (int16_t)lround(t.amp * 2047.0 * sin(t.ph));
			t.ph += 2.0 * M_PI * t.f / MLR_SAMPLE_RATE_HZ;
			if (t.ph > 2.0 * M_PI) t.ph -= 2.0 * M_PI;
		} else {
			card->sim.audio[i] = (int16_t)(in_dc + (in_noise ? rand() % (2 * in_noise + 1) - in_noise : 0));
		}
	}
	card->SimStep();
	/* core 1: io passes while it isn't blocked in a flash op or a read,
	 * each with its loop time (USB, grid redraw). A write that ends inside
	 * one pass (a take's header) leaves the flush flag up until the flash
	 * op is done, as core 0 sees it on a card (core 1 blocked in the erase
	 * and program before it lowers the flag). */
	const uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	static bool flush_held;
	if (sim_c1_busy_ns) {
		sim_c1_busy_ns = sim_c1_busy_ns > dt ? sim_c1_busy_ns - dt : 0;
	} else {
		for (int i = 0; i < 4 && !sim_c1_busy_ns; i++) {
			bool flushing0 = mlr_flushing;
			mlr_io_task();
			if (flushing0 && !mlr_flushing && sim_c1_busy_ns > 0) {
				mlr_flushing = true;
				flush_held = true;
			}
			sim_c1_busy_ns += sim_loop_ns;
		}
		MLRCard::service_grid_redraw_core1();
	}
	if (flush_held && sim_c1_busy_ns == 0) {
		mlr_flushing = false;
		flush_held = false;
	}
	if (outL.size() >= OUT_KEEP + OUT_KEEP / 2) {
		outL.erase(outL.begin(), outL.begin() + OUT_KEEP / 2);
		outR.erase(outR.begin(), outR.begin() + OUT_KEEP / 2);
	}
	outL.push_back(card->sim_out[0]);
	outR.push_back(card->sim_out[1]);
	sim_now_ns += dt;
}

static void idle(double s)
{
	long n = (long)(s * MLR_SAMPLE_RATE_HZ);
	for (long i = 0; i < n; i++) step();
}

static double now_s() { return sim_now_ns / 1e9; }

/* ---- grid ---- */
static void key(int x, int y, bool down) { sim_grid_key(x, y, down ? 1 : 0); }
static void tap(int x, int y, double hold = 0.03) { key(x, y, true); idle(hold); key(x, y, false); }

static const int DEL_X = 15, DEL_Y = 0;
static void hold_delete_tap(int x, int y)
{
	key(DEL_X, DEL_Y, true); idle(0.15);
	tap(x, y, 0.06); idle(0.15);
	key(DEL_X, DEL_Y, false); idle(0.5);
}

/* ---- the rig (tools/rig/rig.py) over its USB messages ---- */
enum { PLAY = 1, STOP = 2, REC_START = 3, REC_STOP = 4, SPLICE = 6, LOOP = 7, PAN = 9, LPF = 11, CV = 12, OVERDUB = 13,
       DEFAULTS = 14 };

static uint32_t rig_e2(uint32_t word)
{
	uint8_t m[5] = { 0xE2, (uint8_t)word, (uint8_t)(word >> 8), (uint8_t)(word >> 16), (uint8_t)(word >> 24) };
	monome_ws_rig_message(m, 5);
	uint32_t ack;
	memcpy(&ack, &sim_rig_reply[2], 4);
	return ack;
}

/* rig.cmd: write the command, wait (up to 1 s) for the card to take it. */
static bool cmd(int op, int track = 0, int arg = 0)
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

struct RecState {
	int rec_track; bool flushing, spare_ready, ready_mono, ready_stereo, take_ready, take_stereo;
	bool in1, in2, stereo_mode, held, waiting; uint32_t takes_behind, rec_busy;
};

/* rig.counters + rig.rec_state: E0's last two words. */
static RecState counters()
{
	mlr_perf_takes_behind = mlr_sim_takes_behind;
	uint8_t m[1] = { 0xE0 };
	monome_ws_rig_message(m, 1);
	uint32_t n = sim_rig_reply[1], w, busy;
	memcpy(&w, &sim_rig_reply[2 + 4 * (n - 2)], 4);
	memcpy(&busy, &sim_rig_reply[2 + 4 * (n - 1)], 4);
	idle(0.002);  /* the USB round trip */
	RecState r;
	r.rec_track = (int)(w & 0xF) - 1; r.flushing = w & 0x10; r.spare_ready = w & 0x20;
	r.ready_mono = w & 0x40; r.ready_stereo = w & 0x80; r.take_ready = w & 0x100; r.take_stereo = w & 0x200;
	r.in1 = w & 0x400; r.in2 = w & 0x800; r.stereo_mode = w & 0x1000; r.held = w & 0x2000;
	r.waiting = w & 0x4000; r.takes_behind = w >> 16; r.rec_busy = busy;
	if (!(w & 0x8000)) { fprintf(stderr, "rec_state without bit 15\n"); exit(2); }
	return r;
}

/* cardtest.rec_start: REC_START, confirmed through rec_state, resent for
 * up to 2 s. */
static bool rec_start(int t, int *sends)
{
	*sends = 0;
	for (double t0 = now_s(); now_s() - t0 < 2.0;) {
		cmd(REC_START, t);
		++*sends;
		for (int i = 0; i < 5; i++) {
			if (counters().rec_track == t) return true;
			idle(0.02);
		}
	}
	return false;
}

/* cardtest.take_wait: until two polls in a row say the take REC_START
 * records may start, not flushing, nothing recording. */
static double take_wait()
{
	double t0 = now_s();
	int seen = 0;
	for (;;) {
		RecState r = counters();
		seen = (r.take_ready && !r.flushing && r.rec_track < 0) ? seen + 1 : 0;
		if (seen >= 2) return now_s() - t0;
		if (now_s() - t0 > 15.0) return 16.0;
		idle(0.02);
	}
}

/* ---- measurements ---- */

/* Band level (dB re full scale) at f on one output over the last s seconds. */
static double band_db(const std::vector<int16_t> &v, double f, double s = 1.0)
{
	long n = (long)(s * MLR_SAMPLE_RATE_HZ);
	long a = (long)v.size() - n;
	double re = 0, im = 0, w = 2.0 * M_PI * f / MLR_SAMPLE_RATE_HZ;
	for (long i = 0; i < n; i++) {
		double x = v[a + i] / 2048.0;
		re += x * cos(w * i); im += x * sin(w * i);
	}
	return 20.0 * log10(2.0 * sqrt(re * re + im * im) / n + 1e-9);
}

static int bad;
static void check(bool ok, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void check(bool ok, const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	printf("%s ", ok ? "PASS" : "FAIL");
	vprintf(fmt, ap);
	printf("\n");
	va_end(ap);
	if (!ok) bad = 1;
}
static bool loud(double db)  { return db > -45.0; }
static bool quiet(double db) { return db < -60.0; }

static uint32_t underruns()
{
	uint32_t u = 0;
	for (int t = 0; t < 6; t++) u += mlr_sim_pcm_underruns[t];
	return u;
}

static void track_state(const char *tag, int t)
{
	const mlr_track_t *tr = &mlr_tracks[t];
	printf("  %-16s track %d: %s %u ch, %u frames, pan %d (at %.2f), lane %u, playing %d; rec track %d, armed %d, "
	       "overdub state %d track %d passes %u\n",
	       tag, t + 1, tr->has_content ? "audio" : "empty", tr->channels, tr->length_samples, tr->pan,
	       tr->pan_pos / (double)(1 << 20), tr->recorded_channel, tr->playing, mlr_rec_track, card->rec_armed_track,
	       (int)mlr_od_state, (int)mlr_od_track, mlr_sim_overdub_passes);
}

/* ---- setup ---- */

static void jacks(bool in1, bool in2)
{
	card->sim.connected[ComputerCard::Audio1] = in1;
	card->sim.connected[ComputerCard::Audio2] = in2;
}

/* The slots hold earlier sessions' audio (no header: the tracks are empty),
 * bytes each from the slot's header on, so the spare's erase has work. */
static void old_audio(uint32_t bytes)
{
	for (int s = 0; s < MLR_NUM_SLOTS; s++)
		memset(&sim_flash[MLR_SLOT_OFFSET(s) + MLR_HEADER_SIZE], 0x55, bytes);
}

static void boot()
{
	static MLRCard c;
	card = &c;
	card->sim.knobs[ComputerCard::Main] = 4095;
	card->sim.knobs[ComputerCard::X] = 4095;
	idle(1.0);
}

/* Monitor off (the outputs carry only the tracks), Direct flow, Replace. */
static void ui_known(bool monitor)
{
	if ((mlr_monitor_mode != MLR_MON_OFF) != monitor) { tap(13, 7); idle(0.3); }
	if (mlr_rec_flow != MLR_REC_FLOW_DIRECT) { tap(11, 7); idle(0.3); }
	if (mlr_rec_overdub != MLR_REC_REPLACE) { tap(12, 7); idle(0.3); }
	if ((mlr_monitor_mode != MLR_MON_OFF) != monitor || mlr_rec_flow != MLR_REC_FLOW_DIRECT ||
	    mlr_rec_overdub != MLR_REC_REPLACE) {
		printf("FAIL setup: monitor %d flow %d overdub %d\n", mlr_monitor_mode, mlr_rec_flow, mlr_rec_overdub);
		exit(3);
	}
}

/* ================================================================== */
/* takes_rig                                                          */
/* ================================================================== */

static void takes_rig()
{
	const char *j = getenv("JACKS") ? getenv("JACKS") : "in2";
	bool in1 = !strcmp(j, "both"), in2 = !strcmp(j, "both") || !strcmp(j, "in2");
	uint32_t ch = in1 != in2 ? 1u : 2u;
	long len = (long)MLR_SAMPLE_RATE_HZ * 62 / 10;
	old_audio(mlr_audio_bytes((uint32_t)len, 2u) + 65536u);
	boot();
	jacks(in1, in2);
	printf("jacks: %s; %s takes\n", j, ch > 1 ? "stereo" : "mono");
	cmd(DEFAULTS);
	cmd(OVERDUB, 0, 0);
	idle(0.5);
	tone[0] = { 440.0, 0.3, 0 };
	tone[1] = { 660.0, 0.3, 0 };
	/* the card test's earlier stages leave the spare erased: the flash
	 * stage's first REC_START comes after a take_wait */
	printf("boot: a take may start after %.3f s more\n", take_wait());
	RecState k0 = counters();
	uint32_t drops0 = mlr_sim_rec_page_drops, ur0 = underruns();
	int started = 0;
	double wait_max = 0;
	uint32_t busy_prev = k0.rec_busy;
	for (int rnd = 0; rnd < 2; rnd++) {
		for (int t = 0; t < 6; t++) {
			int sends;
			double t0 = now_s();
			bool ok = rec_start(t, &sends);
			double st = now_s() - t0;
			started += ok;
			uint32_t tch = ok ? mlr_rec_channels() : 0u;
			idle(6.2);
			cmd(REC_STOP, t);
			double w = take_wait();
			cmd(STOP, t);
			RecState k = counters();
			if (w > wait_max) wait_max = w;
			printf("  round %d t%d: %s after %.3f s (%d REC_START, %u ch), busy %u, next take after %.3f s, "
			       "drops %u, takes behind %u%s\n", rnd + 1, t + 1, ok ? "started" : "NOT STARTED", st, sends, tch,
			       k.rec_busy - busy_prev, w, mlr_sim_rec_page_drops - drops0, k.takes_behind,
			       tch && tch != ch ? "  WRONG CHANNELS" : "");
			if (ok && tch != ch) bad = 1;
			busy_prev = k.rec_busy;
		}
	}
	idle(1.0);
	RecState k1 = counters();
	/* each track holds a take of about 6.2 s with the planned channels */
	int good = 0;
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		bool ok = tr->has_content && tr->channels == ch && tr->length_samples > (uint32_t)len * 9 / 10 &&
		          tr->length_samples < (uint32_t)len * 11 / 10;
		if (!ok) track_state("take", t);
		good += ok;
	}
	double lim = ch > 1 ? 3.0 : 0.7;
	check(started == 12, "takes started on REC_START: %d of 12", started);
	check(k1.rec_busy == k0.rec_busy, "REC_STARTs refused (rec_busy): %u", k1.rec_busy - k0.rec_busy);
	check(wait_max <= lim, "longest REC_STOP to next take ready: %.3f s (<= %.1f)", wait_max, lim);
	check(mlr_sim_rec_page_drops == drops0, "record page drops: %u", mlr_sim_rec_page_drops - drops0);
	check(good == 6, "tracks holding their last take (%u ch, ~6.2 s): %d of 6", ch, good);
	printf("     underruns %u, takes behind the erase %u, background erases %ld\n", underruns() - ur0,
	       mlr_sim_takes_behind, sim_bg_erases());
}

/* ================================================================== */
/* pulse2_during_erase                                                       */
/* ================================================================== */

static void pulse2_during_erase()
{
	old_audio(mlr_audio_bytes((uint32_t)MLR_SAMPLE_RATE_HZ * 8u, 2u));
	boot();
	jacks(false, true);
	ui_known(false);
	tone[1] = { 660.0, 0.3, 0 };
	/* Switch flow (the arm key only arms; Pulse In 2 records) */
	tap(11, 7); idle(0.3);
	if (mlr_rec_flow != MLR_REC_FLOW_SWITCH) { printf("FAIL flow\n"); bad = 1; return; }
	int round_ok = 0;
	for (int i = 0; i < 4; i++) {
		int t = i;
		/* arm row t+1, wait for the erase block in flight (the take may
		 * start once it is done), then the gate */
		tap(0, t + 1); idle(0.1);
		if (card->rec_armed_track != t) { printf("FAIL arm t%d: armed %d\n", t + 1, card->rec_armed_track); bad = 1; return; }
		uint32_t ch = card->take_channels(t);
		double t0 = now_s();
		bool window = false;
		while (now_s() - t0 < 10.0) {
			if (!mlr_flushing && card->rec_start_lockout_samples_ == 0 && mlr_take_soon(ch) && !mlr_take_ready(ch)) {
				window = true;
				break;
			}
			step();
		}
		card->sim.pulse[1] = true;
		double tp = now_s();
		while (mlr_rec_track != t && now_s() - tp < 3.0) step();
		double w = now_s() - tp;
		bool ok = mlr_rec_track == t;
		printf("  t%d: gate %s, take %s after %.3f s\n", t + 1,
		       window ? "during the erase block (take_soon, not take_ready)" : "with no erase block in flight",
		       ok ? "started" : "NOT started", w);
		check(ok && w <= 0.4, "t%d Pulse In 2 high during the erase block starts the take (%.3f s)", t + 1, w);
		round_ok += window;
		idle(2.0);
		card->sim.pulse[1] = false;
		idle(0.01);
		check(mlr_rec_track < 0, "t%d Pulse In 2 low stops the take", t + 1);
		while (mlr_flushing) step();
		idle(0.05);
	}
	check(round_ok > 0, "gates that fell in an erase block: %d of 4", round_ok);

	/* A rising edge during the re-arm delay after the last take's flush
	 * waits too (the gate held high) and starts the take once it is over;
	 * a gate let go before then starts nothing. */
	tap(0, 5); idle(0.03);
	double lock = card->rec_start_lockout_samples_ / (double)MLR_SAMPLE_RATE_HZ;
	card->sim.pulse[1] = true;
	double tp = now_s();
	while (mlr_rec_track != 4 && now_s() - tp < 3.0) step();
	double w = now_s() - tp;
	check(mlr_rec_track == 4 && lock > 0.1 && w >= lock - 0.01 && w <= lock + 0.4,
	      "t5 Pulse In 2 high in the re-arm delay (%.3f s left) starts the take after it (%.3f s)", lock, w);
	idle(1.0);
	card->sim.pulse[1] = false;
	idle(0.01);
	while (mlr_flushing) step();
	idle(0.03);
	tap(0, 6); idle(0.03);
	lock = card->rec_start_lockout_samples_ / (double)MLR_SAMPLE_RATE_HZ;
	card->sim.pulse[1] = true; idle(0.1); card->sim.pulse[1] = false;
	idle(1.5);
	check(lock > 0.2 && mlr_rec_track < 0 && !mlr_tracks[5].has_content,
	      "t6 a gate let go in the re-arm delay starts nothing (rec %d)", mlr_rec_track);
}

/* ================================================================== */
/* grid_direct_takes                                                       */
/* ================================================================== */

static const double F1 = 1000.0, F2 = 700.0;

/* Track t plays: In 1's tone (F1) and In 2's (F2) on each output. */
static void outputs_of(int t, const char *tag, double *l1, double *l2, double *r1, double *r2)
{
	(void)t;
	*l1 = band_db(outL, F1); *l2 = band_db(outL, F2);
	*r1 = band_db(outR, F1); *r2 = band_db(outR, F2);
	if (verbose) printf("     %s: Out 1 F1 %.1f F2 %.1f dB, Out 2 F1 %.1f F2 %.1f dB\n", tag, *l1, *l2, *r1, *r2);
}

static void solo(int t)
{
	for (int u = 0; u < 6; u++)
		if (u != t && mlr_tracks[u].playing) mlr_stop_track(u);
}

static void grid_direct_takes_stereo()
{
	double l1, l2, r1, r2;
	printf("stereo mode, both jacks\n");
	jacks(true, true);
	/* 1. empty row 1 listens: silence, nothing starts */
	tap(0, 1); idle(0.5);
	check(card->rec_armed_track == 0 && mlr_rec_track < 0, "1 row 1 armed, listening (armed %d, rec %d)",
	      card->rec_armed_track, mlr_rec_track);
	/* the level starts it: a stereo take */
	tone[0] = { F1, 0.3, 0 }; tone[1] = { F2, 0.3, 0 };
	/* (a stereo take may wait for the spare's erase after the boot) */
	double t0 = now_s();
	while (mlr_rec_track != 0 && now_s() - t0 < 3.0) step();
	check(mlr_rec_track == 0 && mlr_rec_channels() == 2u, "1 the input level starts a stereo take (rec %d, %u ch, "
	      "%.2f s)", mlr_rec_track, mlr_rec_channels(), now_s() - t0);
	idle(2.5);
	/* 2. a tap on row 2 (empty) stops row 1 and arms row 2: it starts
	 * once the take is written (the tone still there) */
	tap(0, 2);
	idle(0.05);
	check(mlr_rec_track != 0 && card->rec_armed_track == 1, "2 tap row 2 during the take: row 1 stops, row 2 armed");
	t0 = now_s();
	while (mlr_rec_track != 1 && now_s() - t0 < 4.0) step();
	check(mlr_rec_track == 1 && mlr_rec_channels() == 2u, "2 row 2 starts on the input after the flush (%.2f s)",
	      now_s() - t0);
	idle(2.5);
	/* its own key stops it */
	tap(0, 2);
	idle(0.05);
	check(mlr_rec_track < 0, "2 row 2's key stops its take");
	tone[0].amp = tone[1].amp = 0;
	while (mlr_flushing) step();
	idle(1.0);
	/* 3. row 1 plays its stereo take: In 1 on Out 1, In 2 on Out 2 */
	check(mlr_tracks[0].channels == 2 && mlr_tracks[0].has_content, "3 track 1 holds a stereo take");
	mlr_cut(0, 0); solo(0); idle(2.0);
	outputs_of(0, "track 1", &l1, &l2, &r1, &r2);
	check(loud(l1) && quiet(l2) && quiet(r1) && loud(r2), "3 track 1 plays In 1 on Out 1, In 2 on Out 2 "
	      "(%.1f %.1f / %.1f %.1f dB)", l1, l2, r1, r2);
	mlr_stop_track(0); idle(0.3);

	printf("stereo mode, In 2 only\n");
	jacks(false, true);
	/* 4. a tap on row 3 (empty): mono take from In 2 */
	tap(0, 3); idle(0.3);
	tone[0] = { F1, 0.3, 0 }; tone[1] = { F2, 0.3, 0 };
	idle(0.2);
	check(mlr_rec_track == 2 && mlr_rec_channels() == 1u, "4 row 3 records a mono take (rec %d, %u ch)",
	      mlr_rec_track, mlr_rec_channels());
	idle(2.5);
	/* 5. a tap on row 1 (audio) stops it and records row 1 at once (after
	 * the flush), mono now */
	tap(0, 1);
	t0 = now_s();
	while (mlr_rec_track != 0 && now_s() - t0 < 4.0) step();
	check(mlr_rec_track == 0 && mlr_rec_channels() == 1u, "5 tap row 1 (audio): stops row 3, records row 1 mono "
	      "(%.2f s)", now_s() - t0);
	idle(2.5);
	tap(0, 1); idle(0.05);
	tone[0].amp = tone[1].amp = 0;
	while (mlr_flushing) step();
	idle(1.0);
	mlr_cut(2, 0); solo(2); idle(2.0);
	outputs_of(2, "track 3", &l1, &l2, &r1, &r2);
	check(mlr_tracks[2].channels == 1 && quiet(l1) && quiet(r1) && loud(l2) && loud(r2),
	      "6 track 3 plays In 2 (mono, centred) on both outputs (%.1f / %.1f dB)", l2, r2);
	mlr_stop_track(2); idle(0.3);
}

static void grid_direct_takes_dual()
{
	double l1, l2, r1, r2;
	printf("dual mono, both jacks\n");
	jacks(true, true);
	/* 7. col 1 on empty row 4: In 2, plays on Out 2 */
	tap(1, 4); idle(0.3);
	tone[0] = { F1, 0.3, 0 }; tone[1] = { F2, 0.3, 0 };
	idle(0.2);
	check(mlr_rec_track == 3 && mlr_tracks[3].recorded_channel == MLR_CH_B, "7 col 1 on row 4 records In 2 "
	      "(rec %d, lane %u)", mlr_rec_track, mlr_tracks[3].recorded_channel);
	idle(2.5);
	/* 8. lane to lane: col 0 on empty row 5 during the take */
	tap(0, 5);
	double t0 = now_s();
	while (mlr_rec_track != 4 && now_s() - t0 < 4.0) step();
	check(mlr_rec_track == 4 && mlr_tracks[4].recorded_channel == MLR_CH_A, "8 col 0 on row 5 during it: "
	      "row 4 stops, row 5 records In 1 (%.2f s)", now_s() - t0);
	idle(2.5);
	tap(0, 5); idle(0.05);
	check(mlr_rec_track < 0, "8 row 5's key stops it");
	tone[0].amp = tone[1].amp = 0;
	while (mlr_flushing) step();
	idle(1.0);
	mlr_cut(3, 0); solo(3); idle(2.0);
	outputs_of(3, "track 4", &l1, &l2, &r1, &r2);
	check(quiet(l2) && loud(r2) && quiet(r1), "9 track 4 plays In 2 on Out 2 only (%.1f / %.1f dB)", l2, r2);
	mlr_cut(4, 0); solo(4); idle(2.0);
	outputs_of(4, "track 5", &l1, &l2, &r1, &r2);
	check(loud(l1) && quiet(r1) && quiet(l2), "9 track 5 plays In 1 on Out 1 only (%.1f / %.1f dB)", l1, r1);
	mlr_stop_track(4); idle(0.3);
}

static void grid_direct_takes()
{
	old_audio(mlr_audio_bytes((uint32_t)MLR_SAMPLE_RATE_HZ * 6u, 2u));
	boot();
	jacks(true, true);
	ui_known(false);
	grid_direct_takes_stereo();
	/* dual mono: the input mode is fixed while the card runs; the scene
	 * load sets it at boot, so set it as a saved one would */
	mlr_input_mode = MLR_INPUT_DUAL_MONO;
	grid_direct_takes_dual();
	printf("     underruns %u, page drops %u\n", underruns(), mlr_sim_rec_page_drops);
	check(mlr_sim_rec_page_drops == 0, "record page drops: %u", mlr_sim_rec_page_drops);
}

/* ================================================================== */
/* odlanekey (dual mono)                                              */
/* ================================================================== */

static void odlanekey()
{
	const double FOD = 1500.0;
	old_audio(mlr_audio_bytes((uint32_t)MLR_SAMPLE_RATE_HZ * 6u, 2u));
	boot();
	jacks(true, true);
	mlr_input_mode = MLR_INPUT_DUAL_MONO;
	if (getenv("DUB")) mlr_dub_q8 = (uint16_t)atoi(getenv("DUB"));  /* as if saved */
	/* reset page params, monitor off, Direct flow on, Replace mode */
	key(DEL_X, DEL_Y, true); idle(5.6); key(DEL_X, DEL_Y, false); idle(1.0);
	ui_known(false);
	hold_delete_tap(0, 1); hold_delete_tap(0, 2);

	/* the same tone into both inputs: either lane (col 0 = In 1, col 1 =
	 * In 2) records it, and the outputs show where the track plays */
	auto tone_in = [](double f, double a) { tone[0] = tone[1] = { f, a, 0 }; };
	/* 1. empty track 2 armed on col 1 records and plays on Out 2 */
	tap(1, 2); idle(0.4); tone_in(F2, 0.3); idle(3.2);
	tap(1, 2); tone_in(0, 0); idle(3.5);
	check(loud(band_db(outR, F2)), "1 empty track col 1 -> Out 2 (%.1f dB)", band_db(outR, F2));

	/* 2. empty track 1 armed on col 0 plays on Out 1 */
	tap(0, 1); idle(0.4); tone_in(F1, 0.3); idle(3.2);
	tap(0, 1); tone_in(0, 0); idle(3.5);
	check(quiet(band_db(outR, F1)) && loud(band_db(outL, F1)), "2 empty track col 0 -> Out 1, not Out 2 (%.1f dB on Out 2)",
	      band_db(outR, F1));

	/* 3. lane switch during a take: arm col 0, switch to col 1 while recording */
	hold_delete_tap(0, 1);
	tap(0, 1); idle(0.4); tone_in(F1, 0.3); idle(1.0);
	tap(1, 1); idle(2.2);
	tap(1, 1); tone_in(0, 0); idle(3.5);
	check(loud(band_db(outR, F1)) && quiet(band_db(outL, F1)), "3 switch to col 1 during take -> Out 2 (%.1f dB)",
	      band_db(outR, F1));
	track_state("step 3", 0);

	/* 4. Overdub mode: armed with the other key (col 0), the whole track
	 * moves to Out 1 when the overdub starts (at the next loop point) */
	tap(12, 7); idle(0.5 + (getenv("PHASE") ? atof(getenv("PHASE")) : 0.0));
	tap(0, 1); tone_in(FOD, 0.1);
	idle(getenv("WAIT4") ? atof(getenv("WAIT4")) : 5.0);
	track_state("step 4", 0);
	idle(1.0);
	check(quiet(band_db(outR, F1)) && quiet(band_db(outR, FOD)), "4 overdub armed col 0 -> off Out 2 (%.1f dB)",
	      band_db(outR, F1));

	/* 5. a tap on col 1 (the unlit key) during the overdub: back to Out 2 */
	tap(1, 1);
	idle(2.0);
	track_state("step 5", 0);
	idle(1.0);
	bool old_kept = mlr_dub_q8 > 0;
	check(loud(band_db(outR, FOD)) && quiet(band_db(outL, FOD)), "5 col 1 during overdub -> overdub on Out 2 (%.1f dB)",
	      band_db(outR, FOD));
	if (old_kept)
		check(loud(band_db(outR, F1)) && quiet(band_db(outL, F1)), "5 ... and the old audio on Out 2 (%.1f dB)",
		      band_db(outR, F1));
	else
		printf("     (dub 0 %%: the old audio is gone, %.1f dB on Out 2 and %.1f dB on Out 1)\n",
		       band_db(outR, F1), band_db(outL, F1));
	check(mlr_tracks[0].pan == MLR_PAN_STEPS, "5 pan %d hard to Out 2 (%d)", mlr_tracks[0].pan, MLR_PAN_STEPS);
	tap(1, 1); tone_in(0, 0); idle(4.5);

	/* 6. a pan set after the arm key's lane wins: armed with col 0 (Out 1),
	 * then the pan centred before the overdub starts: it stays centred */
	tap(0, 1); idle(0.05);
	cmd(PAN, 0, MLR_PAN_STEPS);
	tone_in(FOD, 0.1);
	idle(5.0);
	check(mlr_od_track == 0 && mlr_tracks[0].pan == 0, "6 pan set after the lane pick wins (overdub track %d, pan %d)",
	      (int)mlr_od_track, mlr_tracks[0].pan);
	tap(0, 1); tone_in(0, 0); idle(4.5);
	tap(12, 7); idle(0.5);
	track_state("end", 0);
}

/* ================================================================== */
/* odreplacekey (dual mono)                                           */
/* ================================================================== */

static void odreplacekey()
{
	const double FOD = 1500.0;
	old_audio(mlr_audio_bytes((uint32_t)MLR_SAMPLE_RATE_HZ * 6u, 2u));
	boot();
	jacks(true, true);
	mlr_input_mode = MLR_INPUT_DUAL_MONO;
	/* reset page params, monitor off, Direct flow on, Replace mode */
	key(DEL_X, DEL_Y, true); idle(5.6); key(DEL_X, DEL_Y, false); idle(1.0);
	ui_known(false);
	hold_delete_tap(0, 1);
	auto tone_in = [](double f, double a) { tone[0] = tone[1] = { f, a, 0 }; };

	/* 0. a take on track 1, col 1: plays on Out 2 */
	tap(1, 1); idle(0.4); tone_in(F1, 0.3); idle(3.2);
	tap(1, 1); tone_in(0, 0); idle(3.5);
	check(loud(band_db(outR, F1)) && quiet(band_db(outL, F1)), "0 take on col 1 -> Out 2 (%.1f dB)", band_db(outR, F1));

	/* 1. the other key (col 0): an overdub, the track moves to Out 1 */
	uint32_t passes0 = mlr_sim_overdub_passes, commits0 = mlr_sim_overdub_commits + mlr_sim_overdub_junctions;
	tap(0, 1); tone_in(FOD, 0.1); idle(5.0);
	track_state("step 1", 0);
	idle(1.0);
	check(mlr_od_track == 0 && mlr_od_state != MLR_OD_IDLE, "1 col 0 in Replace mode -> overdub (passes +%u)",
	      mlr_sim_overdub_passes - passes0);
	check(loud(band_db(outL, F1)) && quiet(band_db(outR, F1)), "1 ... the old audio kept, on Out 1 (%.1f dB)",
	      band_db(outL, F1));
	tap(0, 1); tone_in(0, 0); idle(4.5);
	track_state("step 1 stop", 0);
	/* a stop commits at once (a junction: the rest of the pass is the old audio) */
	check(mlr_sim_overdub_commits + mlr_sim_overdub_junctions == commits0 + 1 && mlr_od_state == MLR_OD_IDLE,
	      "1 ... committed once (+%u)", mlr_sim_overdub_commits + mlr_sim_overdub_junctions - commits0);
	idle(1.0);
	check(loud(band_db(outL, F1)) && quiet(band_db(outR, F1)), "1 ... afterwards old audio on Out 1 (%.1f dB)",
	      band_db(outL, F1));
	check(loud(band_db(outL, FOD)) && quiet(band_db(outR, FOD)),
	      "1 ... and the overdub on Out 1 (%.1f dB, passes +%u)", band_db(outL, FOD), mlr_sim_overdub_passes - passes0);

	/* 2. the lane's own key (col 0) still replaces */
	commits0 = mlr_sim_overdub_commits;
	tap(0, 1); idle(0.4); tone_in(F2, 0.3); idle(3.2);
	tap(0, 1); tone_in(0, 0); idle(3.5);
	track_state("step 2", 0);
	check(quiet(band_db(outL, F1)) && quiet(band_db(outR, F1)) && mlr_sim_overdub_commits == commits0,
	      "2 col 0 (own lane) -> replaced, old audio gone (%.1f dB)", band_db(outL, F1));
	check(loud(band_db(outL, F2)) && quiet(band_db(outR, F2)), "2 ... new take on Out 1 (%.1f dB)", band_db(outL, F2));

	/* 3. reversed: the other key (col 1) is refused, never a take; then
	 * 4. the same in Overdub mode. A refusal leaves the track exactly as it
	 * was: its lane (also in its header), pan and pending bits. */
	mlr_set_reverse(0, true);
	idle(1.0);
	for (int st = 3; st <= 4; st++) {
		if (st == 4) {
			tap(12, 7); idle(0.5);
			/* from lane 1 (Out 1) whatever step 3 left */
			mlr_set_recorded_channel(0, MLR_CH_A);
			memset(mlr_lane_pan_pending, 0, sizeof mlr_lane_pan_pending);
		}
		const mlr_track_t *t1 = &mlr_tracks[0];
		const mlr_track_header_t *h1 = (const mlr_track_header_t *)&sim_flash[mlr_track_flash_offset(0)];
		uint8_t ch0 = t1->recorded_channel, hch0 = h1->recorded_channel;
		int pan0 = t1->pan;
		bool lpp0 = mlr_lane_pan_pending[0] != 0, csp0 = t1->channel_swap_pending, cuc0 = t1->channel_user_chosen;
		key(1, 1, true); idle(0.03); key(1, 1, false);
		bool flicker = false;
		int takes = 0;
		for (int i = 0; i < (int)(0.5 * MLR_SAMPLE_RATE_HZ); i++) {
			step();
			if (card->refuse_flash_track_ == 0 && card->refuse_flash_samples_remaining_ > 0) flicker = true;
			if (mlr_rec_track >= 0) takes++;
		}
		tone_in(FOD, 0.3); idle(3.0); tone_in(0, 0); idle(1.0);
		track_state(st == 3 ? "step 3" : "step 4 overdub mode", 0);
		check(flicker && takes == 0 && mlr_rec_track < 0 && card->rec_armed_track < 0,
		      "%d reversed, col 1 -> refused (flicker), no take (%d samples recording)", st, takes);
		check(loud(band_db(outL, F2)) && quiet(band_db(outR, F2)) && quiet(band_db(outL, FOD)) && quiet(band_db(outR, FOD)),
		      "%d ... audio as it was, on Out 1 (%.1f dB)", st, band_db(outL, F2));
		h1 = (const mlr_track_header_t *)&sim_flash[mlr_track_flash_offset(0)];
		bool lpp = mlr_lane_pan_pending[0] != 0;
		bool same = t1->recorded_channel == ch0 && h1->recorded_channel == hch0 && t1->pan == pan0 &&
		            lpp == lpp0 && t1->channel_swap_pending == csp0 && t1->channel_user_chosen == cuc0;
		check(same, "%d ... as it was: lane %u -> %u, header lane %u -> %u, pan %d -> %d, lane pan pending %d -> %d, "
		      "swap pending %d -> %d, user chosen %d -> %d", st, ch0, t1->recorded_channel, hch0, h1->recorded_channel,
		      pan0, t1->pan, lpp0, lpp, csp0, t1->channel_swap_pending, cuc0, t1->channel_user_chosen);
	}
	tap(12, 7); idle(0.5);
	mlr_set_reverse(0, false);
}

/* ================================================================== */
/* defaults_cmd                                                       */
/* ================================================================== */

static void defaults_cmd()
{
	old_audio(mlr_audio_bytes((uint32_t)MLR_SAMPLE_RATE_HZ * 4u, 2u));
	boot();
	jacks(true, true);
	ui_known(true);
	/* two tracks with audio (loops and speeds need content) */
	tone[0] = { F1, 0.3, 0 }; tone[1] = { F2, 0.3, 0 };
	for (int t = 0; t < 2; t++) {
		tap(0, t + 1);
		idle(3.0);
		tap(0, t + 1);
		while (mlr_flushing) step();
		idle(0.7);
	}
	tone[0].amp = tone[1].amp = 0;
	/* everything away from the defaults */
	cmd(PLAY, 0, (2 + 3) | 0x80);   /* 4x reverse */
	cmd(PLAY, 1, (-1 + 3));         /* 1/2x */
	cmd(LOOP, 0, (2 << 4) | 9);
	cmd(PAN, 1, 2);                 /* -4 */
	cmd(LPF, 0, 1);
	cmd(OVERDUB, 0, 1 | (1 << 1));  /* Overdub, dub slot 1 */
	tap(13, 7); idle(0.2);          /* monitor off */
	tap(11, 7); idle(0.2);           /* Switch flow */
	mlr_set_volume(0, 2);
	cmd(CV, 0, 200);                /* CV In 1 held */
	cmd(SPLICE, 1, 128);            /* splice override */
	mlr_pattern_arm(0);             /* a pattern waiting to record */
	idle(0.5);
	printf("  before: monitor %d flow %d overdub %d dub %u; t1 speed %d rev %d loop %d vol %d lpf %u; t2 speed %d pan %d\n",
	       mlr_monitor_mode, mlr_rec_flow, mlr_rec_overdub, mlr_dub_q8, mlr_tracks[0].speed_shift,
	       mlr_tracks[0].reverse, mlr_tracks[0].loop_active, mlr_tracks[0].volume_slot, mlr_tracks[0].lpf_slot,
	       mlr_tracks[1].speed_shift, mlr_tracks[1].pan);
	bool moved = mlr_monitor_mode == MLR_MON_OFF && mlr_rec_flow != MLR_REC_FLOW_DIRECT &&
	             mlr_rec_overdub == MLR_REC_OVERDUB && mlr_tracks[0].speed_shift != 0 && mlr_tracks[0].reverse &&
	             mlr_tracks[0].loop_active && mlr_tracks[1].speed_shift != 0 && mlr_tracks[1].pan != 0;
	check(moved, "setup: state away from the defaults");

	/* refused while a take runs */
	RecState k0 = counters();
	tap(11, 7); idle(0.2);           /* Direct again, to record */
	mlr_rec_overdub = MLR_REC_REPLACE;
	tone[0] = { F1, 0.3, 0 }; tone[1] = { F2, 0.3, 0 };
	tap(0, 3); idle(0.5);
	bool rec = mlr_rec_track == 2;
	cmd(DEFAULTS);
	RecState k1 = counters();
	check(rec && k1.rec_busy == k0.rec_busy + 1 && mlr_monitor_mode == MLR_MON_OFF,
	      "DEFAULTS during a take: refused (rec_busy +%u), nothing reset", k1.rec_busy - k0.rec_busy);
	tap(0, 3); tone[0].amp = tone[1].amp = 0;
	while (mlr_flushing) step();
	idle(0.7);
	mlr_rec_overdub = MLR_REC_OVERDUB;
	tap(11, 7); idle(0.2);           /* Switch flow again */

	/* refused while a track is armed */
	tap(0, 4); idle(0.2);
	k0 = counters();
	bool armed = card->rec_armed_track == 3;
	cmd(DEFAULTS);
	k1 = counters();
	check(armed && k1.rec_busy == k0.rec_busy + 1 && mlr_rec_overdub == MLR_REC_OVERDUB,
	      "DEFAULTS with a track armed: refused (rec_busy +%u)", k1.rec_busy - k0.rec_busy);
	tap(0, 4); idle(0.2);

	bool acked = cmd(DEFAULTS);
	idle(0.2);
	int bad_tracks = 0;
	for (int t = 0; t < 6; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		bool ok = tr->speed_shift == 0 && !tr->reverse && !tr->loop_active && tr->pan == 0 &&
		          tr->volume_slot == 1 && tr->lpf_slot == MLR_LPF_DEFAULT && !mlr_gate_mode[t] &&
		          mlr_track_groups[t] == (1u << t);
		if (!ok) {
			printf("     track %d: speed %d rev %d loop %d pan %d vol %d lpf %u gate %d groups %02x\n", t + 1,
			       tr->speed_shift, tr->reverse, tr->loop_active, tr->pan, tr->volume_slot, tr->lpf_slot,
			       mlr_gate_mode[t], mlr_track_groups[t]);
			bad_tracks++;
		}
	}
	check(acked, "DEFAULTS acknowledged");
	check(mlr_monitor_mode == MLR_MON_DEFAULT, "monitor back to the default (%d)", mlr_monitor_mode);
	check(mlr_rec_flow == MLR_REC_FLOW_DIRECT, "Direct flow");
	check(mlr_rec_overdub == MLR_REC_REPLACE && mlr_dub_q8 == MLR_DUB_DEFAULT_Q8, "Replace, dub level %u (default %u)",
	      mlr_dub_q8, MLR_DUB_DEFAULT_Q8);
	check(bad_tracks == 0, "every track: 1x forward, no loop, pan centred (stereo), unity volume, filter open, "
	      "no gate or group (%d off)", bad_tracks);
	check(mlr_tracks[0].has_content && mlr_tracks[1].has_content, "the audio stays");
	check(perf_cv_override[0] == PERF_CV_REAL && perf_cv_override[1] == PERF_CV_REAL && perf_splice_override < 0,
	      "CV and splice back to the jacks");
	check(mlr_patterns[0].state != MLR_PAT_ARMED && mlr_patterns[0].state != MLR_PAT_RECORDING,
	      "no pattern recording (state %d)", (int)mlr_patterns[0].state);
}


/* ================================================================== */
/* quality_rig                                                        */
/* ================================================================== */

static double rms_db(const std::vector<int16_t> &v, double s)
{
	long n = (long)(s * MLR_SAMPLE_RATE_HZ), a = (long)v.size() - n;
	double e = 0;
	for (long i = 0; i < n; i++) { double x = v[a + i] / 2048.0; e += x * x; }
	return 10.0 * log10(e / n + 1e-12);
}

/* cardtest.take: take_wait, the signal on both inputs (amp 0: silence),
 * REC_START after `start` s, REC_STOP `len` s later, the rest of the
 * signal, TAKE_GAP (3.5 s), STOP. */
static bool rig_take(int t, double f, double amp, double seconds, double start, double len)
{
	take_wait();
	tone[0] = tone[1] = { f, amp, 0 };
	double t0 = now_s();
	idle(start);
	int sends;
	bool ok = rec_start(t, &sends);
	idle(len);
	cmd(REC_STOP, t);
	double rest = seconds - (now_s() - t0);
	if (rest > 0) idle(rest);
	tone[0] = tone[1] = Tone();
	idle(3.5);
	cmd(STOP, t);
	idle(0.3);
	return ok;
}

/* cardtest.play: stop all, pan centre, filter open, PLAY at 1x, capture. */
static void rig_play(int t, double seconds)
{
	for (int i = 0; i < 6; i++) cmd(STOP, i);
	idle(0.3);
	cmd(PAN, t, 6);
	cmd(LPF, t, 4);
	cmd(PLAY, t, 3);
	idle(seconds);
}

static double peak_hz(const std::vector<int16_t> &v, double s)
{
	double best = -1e9, bf = 0;
	for (double f = 50; f < 8000; f += 25) {
		double d = band_db(v, f, s);
		if (d > best) { best = d; bf = f; }
	}
	return bf;
}

/* The card test's tracks stage (a 3 s tone take per track, 500..6000 Hz,
 * each played back), then its quality stage on the same tracks: t2 takes
 * 4.9 s of silence and must play back silent, not old audio. */
static void quality_rig()
{
	static const double freqs[6] = { 500, 1000, 2000, 3000, 4000, 6000 };
	/* earlier runs' audio in every slot (OLD=<bytes>, default 1 MB) */
	old_audio(getenv("OLD") ? (uint32_t)atol(getenv("OLD")) : 1048576u);
	boot();
	jacks(true, true);
	cmd(DEFAULTS);
	for (int t = 0; t < 6; t++) { cmd(STOP, t); cmd(LPF, t, 4); cmd(PAN, t, 6); }
	cmd(OVERDUB, 0, 0);
	idle(0.3);
	for (int t = 0; t < 6; t++) {
		bool ok = rig_take(t, freqs[t], 0.5, 4.0, 0.5, 3.0);
		if (!ok) printf("  tracks t%d: take not started\n", t + 1);
	}
	int own = 0;
	for (int t = 0; t < 6; t++) {
		rig_play(t, 2.5);
		double pk = peak_hz(outR, 2.0);
		own += fabs(pk - freqs[t]) < 30;
		printf("  tracks play t%d: peak %.0f Hz, %.1f dBFS\n", t + 1, pk, rms_db(outR, 2.0));
	}
	check(own == 6, "tracks stage: each track plays its own tone (%d of 6)", own);
	/* quality: t1 tone (the sweep), t2 silence, t3..t5 1 kHz, t6 steady 1 kHz */
	static const double qamp[6] = { 0.5, 0.0, 0.89, 0.089, 0.0089, 0.5 };
	static const double qf[6] = { 300, 0, 1000, 1000, 1000, 1000 };
	int started = 0;
	for (int t = 0; t < 6; t++) {
		bool six = t == 5;
		started += rig_take(t, qf[t], qamp[t], six ? 7.0 : 5.8, six ? 0.5 : 0.3, six ? 5.5 : 4.9);
		if (verbose) {
			track_state("quality take", t);
			printf("    slots:");
			for (int i = 0; i < 6; i++) printf(" t%d=%d", i + 1, mlr_slot_of[i]);
			printf(" spare %d ready %d\n", mlr_spare_slot, mlr_spare_ready());
		}
	}
	check(started == 6, "quality takes started: %d of 6", started);
	rig_play(1, 4.5);
	double lv = rms_db(outR, 4.0), lvl = rms_db(outL, 4.0);
	printf("  t2 silence play: Out 1 %.1f dBFS, Out 2 %.1f dBFS, peak %.0f Hz (375 Hz %.1f, 750 Hz %.1f, 1 kHz %.1f)\n",
	       lvl, lv, peak_hz(outR, 4.0), band_db(outR, 375, 4.0), band_db(outR, 750, 4.0), band_db(outR, 1000, 4.0));
	track_state("t2 playing", 1);
	if (verbose) {
		uint32_t off = MLR_SLOT_OFFSET(mlr_slot_of[1]) + MLR_HEADER_SIZE, n = 65536, ff = 0, zero = 0;
		for (uint32_t i = 0; i < n; i++) { ff += sim_flash[off + i] == 0xFF; zero += sim_flash[off + i] == 0; }
		printf("  t2 slot %d audio: %u of %u bytes 0xFF, %u 0x00\n", mlr_slot_of[1], ff, n, zero);
	}
	check(lv < -60 && lvl < -60, "t2's silence take plays silent: Out 1 %.1f, Out 2 %.1f dBFS", lvl, lv);
	rig_play(2, 4.5);
	double l3 = band_db(outR, 1000, 4.0);
	check(loud(l3), "t3's 1 kHz take plays: %.1f dB", l3);
}

/* Knob Main pickup: the master volume and, with a reverse key held, that
 * row's cutoff follow the knob only once it reaches them, so neither jumps
 * after the grid moved the volume or the knob did the other job. */
static void knob_main(int v) { card->sim.knobs[ComputerCard::Main] = v; idle(0.02); }
static void knob_pickup()
{
	boot();
	ui_known(false);
	const int MASTER_Y = 7;
	knob_main(2000);
	check(mlr_master_level_raw == 2000, "knob sets the master (%u)", mlr_master_level_raw);
	tap(9, MASTER_Y); idle(0.1);    /* grid: master to 0 (col 9 silent; cols 10-15 the settings keys) */
	check(mlr_master_level_raw == 0, "grid row sets the master (%u)", mlr_master_level_raw);
	knob_main(2100);
	check(mlr_master_level_raw == 0, "knob away from it: no jump (%u)", mlr_master_level_raw);
	knob_main(30);
	check(mlr_master_level_raw == 0, "knob comes within the window: picked up, nothing written yet (%u)", mlr_master_level_raw);
	knob_main(500);
	check(mlr_master_level_raw == 500, "then follows (%u)", mlr_master_level_raw);

	mlr_track_t *tr = &mlr_tracks[0];
	uint32_t open = (uint32_t)MLR_LPF_OPEN << 20;
	/* a reverse tap with the knob resting at the cutoff (open, knob right)
	 * is still a tap, and leaves the cutoff and the master alone */
	knob_main(4095);
	uint16_t m0 = mlr_master_level_raw;
	tap(7, 1, 0.1); idle(0.1);
	check(mlr_get_reverse(0) && tr->lpf_target == open && mlr_master_level_raw == m0,
	      "reverse tap with the knob at the cutoff toggles reverse (rev %d, lpf %u)", mlr_get_reverse(0), tr->lpf_target >> 12);
	tap(7, 1, 0.1); idle(0.1);
	check(!mlr_get_reverse(0), "and back");
	knob_main(500);
	check(mlr_master_level_raw == 500, "master follows again (%u)", mlr_master_level_raw);
	key(7, 1, true); idle(0.1);     /* hold track 1's reverse key */
	knob_main(1000);
	check(tr->lpf_target == open && mlr_master_level_raw == 500,
	      "held, knob away from the cutoff: nothing moves (lpf %u, master %u)", tr->lpf_target >> 12, mlr_master_level_raw);
	knob_main(4095);
	knob_main(2048);
	check(tr->lpf_target >= open / 2 - 4096 && tr->lpf_target <= open / 2 + 4096 && tr->lpf_slot == 2 && mlr_master_level_raw == 500,
	      "held, picked up: knob sets the cutoff (lpf %u slot %u, master %u)", tr->lpf_target >> 12, tr->lpf_slot, mlr_master_level_raw);
	knob_main(0);
	check(tr->lpf_target == 0 && tr->lpf_slot == 0, "knob left: darkest (lpf %u)", tr->lpf_target >> 12);
	key(7, 1, false); idle(0.1);
	check(!mlr_get_reverse(0), "a hold that set the cutoff doesn't toggle reverse");
	check(tr->lpf_target == 0, "release keeps the cutoff");
	knob_main(100);
	check(mlr_master_level_raw == 500, "released, knob below the master: no jump (%u)", mlr_master_level_raw);
	knob_main(700);
	check(mlr_master_level_raw == 700, "knob crosses the master: picked up (%u)", mlr_master_level_raw);
	key(7, 1, true); idle(0.1);
	tap(4, 1); idle(0.1);           /* key 1.5 kHz while holding */
	check(tr->lpf_target == 2u << 20, "cutoff key while holding (lpf %u)", tr->lpf_target >> 12);
	knob_main(1500);
	check(tr->lpf_target == 2u << 20, "after a key the knob waits for it again (lpf %u)", tr->lpf_target >> 12);
	knob_main(3000);
	check(tr->lpf_target == 3000u * 16384u / 4095u << 8, "knob crosses it: follows (lpf %u)", tr->lpf_target >> 12);
	key(7, 1, false); idle(0.1);
	/* two rows held, the second at another cutoff: the knob moves both */
	mlr_set_lpf(1, 0); idle(0.1);
	key(7, 1, true); idle(0.05); key(7, 2, true); idle(0.1);
	knob_main(2048);
	check(mlr_tracks[1].lpf_slot == 2 && tr->lpf_slot == 2, "two rows held: both follow the knob (slots %u %u)",
	      tr->lpf_slot, mlr_tracks[1].lpf_slot);
	key(7, 1, false); idle(0.05); key(7, 2, false); idle(0.1);
	knob_main(3100);
	check(mlr_master_level_raw == 700, "master still waits for the knob (%u)", mlr_master_level_raw);
	/* turning the knob over a master step (pattern, recall): the knob keeps
	 * the volume */
	knob_main(700); knob_main(800); knob_main(900);
	check(mlr_master_level_raw == 900, "knob follows again after crossing (%u)", mlr_master_level_raw);
	mlr_master_level_raw = 2500;  /* as a pattern's master event at its wrap */
	knob_main(950);
	check(mlr_master_level_raw == 950, "master step while turning: the knob keeps the volume (%u)", mlr_master_level_raw);
	idle(0.5);
	mlr_master_level_raw = 2500;  /* the same with the knob at rest: it lets go */
	knob_main(960);
	check(mlr_master_level_raw == 2500, "master step with the knob at rest: picked up again later (%u)", mlr_master_level_raw);
	knob_main(2500);
	knob_main(2000);
	check(mlr_master_level_raw == 2000, "knob back on it: follows (%u)", mlr_master_level_raw);
	/* a reverse tap while turning: the knob keeps the volume after it
	 * (the cutoff open, far from the knob) */
	mlr_set_lpf(0, MLR_LPF_OPEN); idle(0.1);
	key(7, 1, true); idle(0.05);
	knob_main(2100);
	key(7, 1, false); idle(0.05);
	knob_main(2150);
	check(mlr_master_level_raw == 2150, "turned during a reverse tap: the knob keeps the volume (%u)", mlr_master_level_raw);
	tap(7, 1, 0.05); idle(0.1);  /* undo the tap's reverse toggle */
	/* every held row on CV In 2: the knob leaves the volume alone */
	mlr_cv2_mode = MLR_CV2_MODE_FILTER;
	mlr_cv2_target = 1u;  /* track 1 */
	card->sim.connected[ComputerCard::CV2] = true;
	idle(0.1);
	key(7, 1, true); idle(0.1);
	knob_main(2160); knob_main(2400);
	check(mlr_master_level_raw == 2150, "held row on CV In 2: the knob leaves the volume (%u)", mlr_master_level_raw);
	key(7, 1, false); idle(0.1);
	card->sim.connected[ComputerCard::CV2] = false;
	idle(0.1);
	/* a balance key held (stereo, col 1): the knob sets that row's level,
	 * with pickup, and the master stays */
	mlr_track_t *t2 = &mlr_tracks[1];
	uint16_t full = mlr_volume_slot_frac(1);  /* 0 dB */
	check(t2->volume_target == full, "track 2 at 0 dB (%u)", t2->volume_target);
	knob_main(500);
	uint16_t m1 = mlr_master_level_raw;
	key(1, 2, true); idle(0.1);
	knob_main(600);
	check(t2->volume_target == full && mlr_master_level_raw == m1,
	      "balance held, knob away from the level: nothing moves (vol %u, master %u)", t2->volume_target, mlr_master_level_raw);
	int at = (int)full * 4095 / MLR_VOL_FRAC_MAX;
	knob_main(at); knob_main(at - 600);
	uint16_t want = (uint16_t)(((at - 600) * MLR_VOL_FRAC_MAX + 2047) / 4095);
	check(t2->volume_target == want && mlr_master_level_raw == m1,
	      "picked up: knob sets the level (vol %u want %u, master %u)", t2->volume_target, want, mlr_master_level_raw);
	knob_main(0);
	check(t2->volume_target == 0 && t2->volume_slot == 4, "knob left: silent (vol %u slot %u)", t2->volume_target, t2->volume_slot);
	knob_main(4095);
	check(t2->volume_target == MLR_VOL_FRAC_MAX && t2->volume_slot == 0, "knob right: +3 dB (vol %u)", t2->volume_target);
	knob_main(3000);
	uint16_t kept = t2->volume_target;
	check(mlr_master_level_raw == m1, "master untouched (%u)", mlr_master_level_raw);
	key(1, 2, false); idle(0.1);
	check(t2->volume_target == kept, "release keeps the level (%u)", t2->volume_target);
	knob_main(3100);
	check(mlr_master_level_raw == m1, "released: master waits for the knob (%u)", mlr_master_level_raw);
	/* saved: a reload brings the exact level back */
	mlr_scene_save_start(); idle(1.5);
	mlr_set_volume_frac(1, 7); idle(0.1);
	mlr_scene_load(); idle(0.1);
	check(t2->volume_target == kept, "scene keeps the exact level (%u want %u)", t2->volume_target, kept);
}

/* Bottom row col 10 (stereo mode, 16-wide): mono takes record In 1 + In 2
 * summed (A+B, centred); stereo takes In 1 / In 2 as L / R. One plugged
 * input is a mono take from it either way. Saved. */
static void takes_mono()
{
	boot();
	ui_known(false);
	jacks(true, true);
	idle(0.2);
	check(mlr_take_mono == MLR_TAKE_STEREO, "default: stereo takes");
	tap(10, 7); idle(0.1);
	check(mlr_take_mono == MLR_TAKE_MONO, "col 10: mono takes");
	bool ok = rig_take(0, 440, 0.4, 3.0, 0.3, 1.5);
	mlr_track_t *tr = &mlr_tracks[0];
	check(ok && tr->channels == 1 && tr->recorded_channel == MLR_CH_AB,
	      "both plugged, mono: a mono A+B take (ch %u, src %u)", tr->channels, tr->recorded_channel);
	jacks(false, true); idle(0.1);
	ok = rig_take(2, 440, 0.4, 3.0, 0.3, 1.5);
	check(ok && mlr_tracks[2].channels == 1 && mlr_tracks[2].recorded_channel == MLR_CH_B,
	      "only In 2 plugged, mono: a take from In 2 (ch %u, src %u)", mlr_tracks[2].channels, mlr_tracks[2].recorded_channel);
	jacks(true, true); idle(0.1);
	tap(10, 7); idle(0.1);
	check(mlr_take_mono == MLR_TAKE_STEREO, "col 10 again: stereo takes");
	ok = rig_take(1, 440, 0.4, 3.0, 0.3, 1.5);
	check(ok && mlr_tracks[1].channels == 2, "both plugged, stereo: a stereo take (ch %u)", mlr_tracks[1].channels);
	tap(10, 7); idle(0.1);
	mlr_scene_save_start(); idle(1.5);
	mlr_take_mono = MLR_TAKE_STEREO;
	mlr_scene_load(); idle(0.1);
	check(mlr_take_mono == MLR_TAKE_MONO, "scene keeps mono takes");
}

/* Stereo mode, mono takes of both inputs summed (A+B): the balance key
 * moves them like a stereo track (centre both sides full, L6 = Out 2
 * silent, R6 = Out 1 silent). */
static void mono_balance()
{
	boot();
	ui_known(false);
	jacks(true, true);
	idle(0.2);
	tap(10, 7); idle(0.1);  /* mono takes */
	bool ok = rig_take(0, 440, 0.4, 3.0, 0.3, 1.5);
	check(ok && mlr_tracks[0].recorded_channel == MLR_CH_AB, "an A+B mono take (src %u)", mlr_tracks[0].recorded_channel);
	cmd(LPF, 0, 4);
	cmd(PLAY, 0, 3); idle(0.8);  /* 1x */
	double l = band_db(outL, 440, 0.5), r = band_db(outR, 440, 0.5);
	check(loud(l) && loud(r) && fabs(l - r) < 1.0, "centre: both outputs, same level (%.1f / %.1f dB)", l, r);
	/* hold the balance key (col 1) and tap col 2 = L6 */
	key(1, 1, true); idle(0.05); tap(2, 1); idle(0.05); key(1, 1, false);
	idle(1.5);
	l = band_db(outL, 440, 0.5); r = band_db(outR, 440, 0.5);
	check(mlr_tracks[0].pan == -6 && loud(l) && quiet(r), "L6: Out 1 only (pan %d, %.1f / %.1f dB)", mlr_tracks[0].pan, l, r);
	key(1, 1, true); idle(0.05); tap(6, 1); idle(0.05); key(1, 1, false);
	idle(2.0);  /* the glide: 100 ms a step, 12 steps */
	l = band_db(outL, 440, 0.5); r = band_db(outR, 440, 0.5);
	check(mlr_tracks[0].pan == 6 && quiet(l) && loud(r), "R6: Out 2 only (pan %d, %.1f / %.1f dB)", mlr_tracks[0].pan, l, r);
	cmd(STOP, 0); idle(0.2);
}

/* Overdub from the grid on a playing track (Overdub mode, Direct flow),
 * with sync off and on: the arm key starts it at the loop point. */
static void od_grid()
{
	boot();
	ui_known(false);
	jacks(true, true);
	idle(0.2);
	if (getenv("MONO")) { tap(10, 7); idle(0.1); }
	if (getenv("SYNC")) { tap(14, 7); idle(0.1); }
	bool ok = rig_take(0, 440, 0.4, 4.0, 0.3, 2.5);
	printf("take ok %d len %u ch %u src %u\n", ok, mlr_tracks[0].length_samples, mlr_tracks[0].channels, mlr_tracks[0].recorded_channel);
	cmd(LPF, 0, 4);
	cmd(PLAY, 0, 3); idle(0.5);
	tap(12, 7); idle(0.2);  /* Overdub mode */
	printf("overdub mode %u playing %d speed %d loop %d\n", mlr_rec_overdub, mlr_tracks[0].playing, mlr_tracks[0].speed_frac, mlr_tracks[0].loop_active);
	tone[0] = tone[1] = { 1500, 0.2, 0 };
	tap(0, 1);
	for (int i = 0; i < 12; i++) {
		idle(0.5);
		printf("t+%.1f od_state %d od_track %d rec %d armed %d playing %d\n", 0.5 * (i + 1), (int)mlr_od_state, (int)mlr_od_track,
		       (int)mlr_rec_track, card->rec_armed_track, mlr_tracks[0].playing);
	}
	check(mlr_od_state == MLR_OD_ACTIVE || mlr_od_state == MLR_OD_FINISH || mlr_sim_overdub_commits > 0, "overdub runs");
	/* the speed keys show the place in the loop: a bar that fills */
	{
		double len_q = (double)mlr_tracks[0].length_samples / MLR_SAMPLE_RATE_HZ;
		int lit0 = 0, lit1 = 0;
		for (int c = 8; c < 15; c++) lit0 += sim_grid_led[1][c] == 12;
		idle(len_q / 3.0);
		for (int c = 8; c < 15; c++) lit1 += sim_grid_led[1][c] == 12;
		check(mlr_od_state == MLR_OD_ACTIVE && (lit1 > lit0 || lit1 < lit0 - 3), "speed keys: the loop position bar moves (%d -> %d)", lit0, lit1);
	}
	/* stop mid-pass: saved and disarmed at once (the rest of the loop is
	 * the previous pass), no wait for the loop end; the overdub is kept */
	while (mlr_tracks[0].playhead > mlr_tracks[0].length_samples / 5) idle(0.005);
	tap(0, 1); tone[0] = tone[1] = Tone(); idle(0.1);
	check(mlr_od_state == MLR_OD_IDLE && mlr_rec_track < 0 && card->rec_armed_track < 0,
	      "stop mid-pass: saved and disarmed at once (od %d rec %d armed %d)", (int)mlr_od_state, (int)mlr_rec_track, card->rec_armed_track);
	double len_s = (double)mlr_tracks[0].length_samples / MLR_SAMPLE_RATE_HZ;
	idle(len_s + 0.5);
	double o = band_db(outL, 1500, len_s), k = band_db(outL, 440, len_s);
	check(loud(o) && loud(k) && mlr_tracks[0].playing, "next loop: the overdub and the take play (%.1f / %.1f dB)", o, k);
	uint32_t c0 = mlr_sim_overdub_commits;
	tap(0, 1); idle(len_s * 2 + 0.5);
	check(mlr_od_state == MLR_OD_ACTIVE, "a new overdub starts after it (%d, commits %u)", (int)mlr_od_state, c0);
	tap(0, 1); idle(0.5);
	check(mlr_od_state == MLR_OD_IDLE && card->rec_armed_track < 0, "and stops at once again (%d)", (int)mlr_od_state);
}

/* Stereo mode: the input monitor never dips or swaps sides while a track
 * is armed and its take starts (In 1 on Out 1, In 2 on Out 2 throughout;
 * with MONO set, TAKES MONO: In 1 + In 2 in the centre throughout). */
static double win_db(const std::vector<int16_t> &v, long from, long n)
{
	double e = 0;
	for (long i = from; i < from + n; i++) { double x = v[i] / 2048.0; e += x * x; }
	return 10.0 * log10(e / n + 1e-12);
}
static void mon_steady()
{
	boot();
	ui_known(false);
	jacks(true, true);
	mlr_monitor_mode = getenv("ARMED") ? MLR_MON_ARMED : MLR_MON_ALWAYS;
	bool mono = getenv("MONO") != nullptr;
	mlr_take_mono = mono ? MLR_TAKE_MONO : MLR_TAKE_STEREO;
	idle(0.3);
	tone[0] = { 440, 0.3, 0 }; tone[1] = { 660, 0.3, 0 };
	idle(0.5);
	if (getenv("ARMED")) { tap(0, 1); idle(0.5); }
	double l0 = band_db(outL, 440, 0.2), r0 = band_db(outR, 660, 0.2);
	double lx = band_db(outL, 660, 0.2), rx = band_db(outR, 440, 0.2);
	if (mono)
		check(loud(l0) && loud(r0) && loud(lx) && loud(rx) && fabs(l0 - rx) < 1.0 && fabs(r0 - lx) < 1.0,
		      "TAKES MONO monitor: In 1 + In 2 in the centre (Out 1 %.1f / %.1f, Out 2 %.1f / %.1f dB)", l0, lx, rx, r0);
	else
		check(loud(l0) && loud(r0) && quiet(lx) && quiet(rx), "monitor: In 1 on Out 1, In 2 on Out 2 (%.1f / %.1f dB, cross %.1f / %.1f)", l0, r0, lx, rx);
	long mark = (long)outL.size();
	if (!getenv("ARMED")) tap(0, 1);   /* arm: Direct flow, empty track listens, the take starts on the input */
	idle(1.5);
	check(mlr_rec_track == 0, "the take runs (rec %d)", (int)mlr_rec_track);
	long w = MLR_SAMPLE_RATE_HZ / 200;  /* 5 ms windows */
	double ref = win_db(outL, mark - 4 * w, 4 * w), lo = 99, ror = win_db(outR, mark - 4 * w, 4 * w), lor = 99;
	for (long i = mark; i + w <= (long)outL.size(); i += w) {
		lo = fmin(lo, win_db(outL, i, w));
		lor = fmin(lor, win_db(outR, i, w));
	}
	check(lo > ref - 1.5 && lor > ror - 1.5, "no dip while arming and starting: Out 1 min %.1f (ref %.1f), Out 2 min %.1f (ref %.1f) dB", lo, ref, lor, ror);
	tap(0, 1); tone[0] = tone[1] = Tone(); idle(3.0);
}

/* Clock: the last master-row key tapped starts / stops it (Pulse Out 1
 * 16ths, Pulse Out 2 a reset pulse as it starts); held, Knob Main sets the
 * tempo with pickup and the grid shows it; the master stays. Saved. */
static int pulse_edges(int which, double seconds, int *n)
{
	int edges = 0; bool last = card->sim.pulseOut[which];
	for (double t0 = now_s(); now_s() - t0 < seconds;) {
		idle(0.001);
		bool v = card->sim.pulseOut[which];
		if (v && !last) edges++;
		last = v;
	}
	if (n) *n = edges;
	return edges;
}
static void clock_out()
{
	boot();
	ui_known(false);
	const int Y = 7;
	knob_main(1000);
	uint16_t m0 = mlr_master_level_raw;
	check(!mlr_clock_on && mlr_clock_bpm == 120, "default: clock off, 120 BPM");
	key(15, Y, true); idle(0.03); key(15, Y, false);
	int p1 = 0, p2 = 0;
	pulse_edges(1, 0.05, &p2);
	check(mlr_clock_on && mlr_master_level_raw == m0, "tap: clock on, master stays (%u)", mlr_master_level_raw);
	check(p2 == 1, "start: one reset pulse on Pulse Out 2 (%d)", p2);
	pulse_edges(0, 4.0, &p1);
	check(p1 >= 31 && p1 <= 33, "120 BPM, 4 PPQN: Pulse Out 1 32 pulses in 4 s (%d)", p1);
	pulse_edges(1, 2.0, &p2);
	check(p2 == 0, "running: no more resets (%d)", p2);
	/* hold + knob: pickup, then sets the tempo */
	knob_main(3000);  /* above the tempo's spot (the master follows) */
	m0 = mlr_master_level_raw;
	key(15, Y, true); idle(0.1);
	/* "120": the 1 in col 3, the 2's top bar in cols 6-8, the 0's sides in cols 10 and 12 */
	check(sim_grid_led[1][3] == 15 && sim_grid_led[1][2] == 0 && sim_grid_led[1][6] == 15 &&
	      sim_grid_led[3][10] == 15 && sim_grid_led[3][11] == 0 && sim_grid_led[3][12] == 15,
	      "held: the grid shows the tempo");
	check(mlr_clock_bpm == 120, "held, knob still: the tempo stays (%u)", mlr_clock_bpm);
	knob_main(3640);
	check(mlr_clock_bpm == 140 && mlr_master_level_raw == m0, "relative: 640 of travel = +20 BPM from 120 (%u)", mlr_clock_bpm);
	knob_main(4095);
	check(mlr_clock_bpm == 154, "+455 = +14 (%u)", mlr_clock_bpm);
	knob_main(0);
	check(mlr_clock_bpm == 40 && mlr_master_level_raw == m0, "a full turn down: stops at 40 (%u, master %u)", mlr_clock_bpm, mlr_master_level_raw);
	knob_main(3200);
	check(mlr_clock_bpm == 140, "back up from the end at once: +100 (%u)", mlr_clock_bpm);
	key(15, Y, false); idle(0.1);
	check(mlr_clock_on, "a hold that set the tempo doesn't stop the clock");
	pulse_edges(0, 3.0, &p1);
	check(p1 >= 27 && p1 <= 29, "140 BPM: 28 pulses in 3 s (%d)", p1);
	knob_main(3600);  /* (the knob rests above the master: no crossing) */
	check(mlr_master_level_raw == m0, "released: master waits for the knob (%u)", mlr_master_level_raw);
	/* hold clock + tap monitor (col 13): the Pulse Out 1 divider 1 -> 2 -> 4 -> 1 */
	bool mon0 = mlr_monitor_mode != MLR_MON_OFF;
	key(15, Y, true); idle(0.1);
	tap(13, Y); idle(0.1);
	check(mlr_clock_div == 2 && (mlr_monitor_mode != MLR_MON_OFF) == mon0, "clock held + monitor: divider 2, monitor stays (%u)", mlr_clock_div);
	key(15, Y, false); idle(0.1);
	check(mlr_clock_on, "a hold that set the divider doesn't stop the clock");
	pulse_edges(0, 3.0, &p1);
	check(p1 >= 13 && p1 <= 15, "140 BPM / 2: 14 pulses in 3 s (%d)", p1);
	key(15, Y, true); idle(0.1); tap(13, Y); idle(0.1); key(15, Y, false); idle(0.1);
	check(mlr_clock_div == 4, "again: 4 (%u)", mlr_clock_div);
	pulse_edges(0, 3.0, &p1);
	check(p1 >= 6 && p1 <= 8, "140 BPM / 4: 7 pulses in 3 s (%d)", p1);
	key(15, Y, true); idle(0.1); tap(13, Y); idle(0.1); tap(13, Y); idle(0.1); key(15, Y, false); idle(0.1);
	check(mlr_clock_div == 2, "4 -> 1 -> 2 (%u)", mlr_clock_div);
	mlr_scene_save_start(); idle(1.5);
	mlr_clock_bpm = 90; mlr_clock_on = 0; mlr_clock_div = 1;
	mlr_scene_load(); idle(0.1);
	check(mlr_clock_on && mlr_clock_bpm == 140 && mlr_clock_div == 2, "scene keeps the clock (%u, %u, div %u)", mlr_clock_on, mlr_clock_bpm, mlr_clock_div);
	tap(15, Y); idle(0.05);
	check(!mlr_clock_on, "tap: clock off");
	pulse_edges(0, 1.0, &p1);
	check(p1 == 0, "off: no clock pulses (%d)", p1);
}

/* Sync (bottom row col 14) with the clock running: takes start and stop on
 * bars (whole bars long, the longest that fits when left running), CUT
 * presses land on the next 16th, patterns are whole beats. */
static void sync_takes()
{
	boot();
	ui_known(false);
	jacks(true, true);
	mlr_clock_bpm = 240;  /* a bar = 1 s = 32000 samples */
	tap(14, 7); idle(0.05);
	check(mlr_clock_sync, "sync key (7,14): sync on, the clock outputs still off");
	check(!mlr_clock_on, "outputs off: sync works anyway");
	const uint32_t BAR = 32000;
	/* Direct flow: the empty row listens, the level arms the bar */
	tap(0, 1); idle(0.3);
	tone[0] = { 440, 0.3, 0 }; tone[1] = { 660, 0.3, 0 };
	double t0 = now_s();
	while (mlr_rec_track != 0 && now_s() - t0 < 4.0) step();
	check(mlr_rec_track == 0 && card->clock_beat_ % 16 == 0, "the take starts on a bar (beat %u, %.2f s)",
	      card->clock_beat_, now_s() - t0);
	idle(1.4);
	tap(0, 1); idle(0.05);
	check(mlr_rec_track == 0, "stop tapped mid-bar: the take records on to the bar");
	t0 = now_s();
	while (mlr_rec_track == 0 && now_s() - t0 < 2.0) step();
	check(mlr_rec_track < 0 && card->clock_beat_ % 16 == 0, "it stops on the bar (beat %u)", card->clock_beat_);
	while (mlr_flushing) step();
	idle(0.5);
	uint32_t len = mlr_tracks[0].length_samples;
	check(len && len % BAR == 0, "whole bars: %u samples = %.3f bars", len, len / (double)BAR);
	/* left running: stops at the longest whole number of bars that fits */
	mlr_clock_bpm = 40;  /* a bar = 6 s = 192000 samples: 4 fit the stereo 24.5 s */
	idle(0.2);
	tap(0, 2); idle(0.1);
	t0 = now_s();
	while (mlr_rec_track != 1 && now_s() - t0 < 8.0) step();
	check(mlr_rec_track == 1, "take on row 2 started on a bar");
	t0 = now_s();
	while (mlr_rec_track == 1 && now_s() - t0 < 30.0) step();
	while (mlr_flushing) step();
	idle(0.5);
	uint32_t len2 = mlr_tracks[1].length_samples;
	check(len2 == 4u * 192000u, "max length: 4 whole bars at 40 BPM (%u samples, max %u)", len2, mlr_max_frames(2));
	tone[0].amp = tone[1].amp = 0;
	/* a CUT press waits for the next 16th (375 ms at 40 BPM) */
	mlr_cut(0, 0); idle(0.1);
	tap(1, 0); idle(0.05);  /* CUT page */
	key(8, 1, true); idle(0.005);
	check(card->cut_pending_mask_ & 1u, "CUT press with sync: waits for the 16th");
	idle(0.4); key(8, 1, false); idle(0.05);
	check(!(card->cut_pending_mask_ & 1u) && mlr_get_column(0) >= 8, "on the 16th it cuts (col %d)", mlr_get_column(0));
	/* a pattern is whole beats (500 ms at 120 BPM) */
	mlr_clock_bpm = 120; idle(0.05);
	tap(4, 0); idle(0.05);   /* arm P1 */
	tap(10, 1); idle(1.3);   /* first event starts it */
	tap(4, 0); idle(0.05);   /* stop: loops */
	/* (its first event, a CUT press, waited for the 16th: about 1.2 s) */
	check(mlr_patterns[0].loop_len_ms == 1000, "pattern length snaps to whole beats (%u ms = 2 beats)", mlr_patterns[0].loop_len_ms);
	tap(4, 0); idle(0.05);
	/* a play tap lands on the next beat (500 ms at 120 BPM) */
	tap(0, 0); idle(0.05);  /* REC page */
	bool was = mlr_tracks[1].playing;
	key(15, 2, true); idle(0.01); key(15, 2, false); idle(0.002);
	check(mlr_tracks[1].playing == was && (card->play_pending_mask_ & 2u), "play tap with sync: waits for the beat");
	idle(0.55);
	check(mlr_tracks[1].playing != was && !card->play_pending_mask_, "on the beat it toggles (playing %d)", mlr_tracks[1].playing);
	/* sync off: a CUT press lands at once */
	tap(1, 0); idle(0.05);
	tap(14, 7); idle(0.05);
	key(3, 2, true); idle(0.005);
	check(!card->cut_pending_mask_, "sync off: CUT at once");
	key(3, 2, false); idle(0.05);
}

/* External clock (hold the clock key, tap the sync key): Pulse In 1 is
 * the 16ths, Pulse In 2 the reset; the tempo is measured; with no pulses
 * for 2 s sync lets go. */
static void pulse_in(int which, bool v) { card->sim.pulse[which] = v; }
static void ext_clock()
{
	boot();
	ui_known(false);
	check(mlr_clock_auto && !mlr_clock_ext, "default: source auto, internal clock running (nothing plugged)");
	tap(14, 7); idle(0.05);
	check(mlr_clock_sync, "sync on");
	/* Pulse In 1 plugged, no pulses: still the internal clock */
	card->sim.connected[ComputerCard::Pulse1] = true;
	uint32_t ib = card->clock_beat_;
	idle(1.0);
	check(!mlr_clock_ext && card->clock_beat_ != ib, "plugged, no pulses: internal clock runs on (beat %u -> %u)", ib, card->clock_beat_);
	/* 150 BPM 16ths: 100 ms apart; a reset first */
	pulse_in(1, true); idle(0.01); pulse_in(1, false); idle(0.02);
	for (int i = 0; i < 20; i++) { pulse_in(0, true); idle(0.01); pulse_in(0, false); idle(0.09); }
	check(mlr_clock_ext && card->clock_beat_ == 19, "20 pulses: following Pulse In 1, the first started a bar (beat %u)", card->clock_beat_);
	check(card->clock_bpm_now() == 150, "tempo measured: %u BPM", card->clock_bpm_now());
	check(card->sync_active(), "sync active while pulses come");
	key(15, 7, true); idle(0.1);
	/* "150": the 1 in col 3, the 5's top bar in cols 6-8, the line on row 6 */
	check(sim_grid_led[1][3] == 6 && sim_grid_led[1][6] == 6 && sim_grid_led[6][0] == 4, "held: the measured tempo, the external line");
	key(15, 7, false); idle(0.05);
	/* a reset mid-bar: the next pulse starts a bar */
	pulse_in(1, true); idle(0.01); pulse_in(1, false); idle(0.02);
	pulse_in(0, true); idle(0.01); pulse_in(0, false); idle(0.05);
	check(card->clock_beat_ == 0, "Pulse In 2 reset: the next pulse is beat 0 (%u)", card->clock_beat_);
	/* pulses stop: after 2 s the internal clock takes over, sync stays */
	idle(2.2);
	uint32_t b1 = card->clock_beat_;
	idle(0.5);
	check(!mlr_clock_ext && card->clock_beat_ != b1 && card->sync_active(), "no pulses for 2 s: internal clock again, sync on (%u -> %u)",
	      b1, card->clock_beat_);
	/* CLOCK held + SYNC: internal only; pulses then don't take over */
	key(15, 7, true); idle(0.05); tap(14, 7); idle(0.05);
	/* "INT" stands while CLOCK is held */
	bool int_shown = sim_grid_led[1][2] && sim_grid_led[1][3] && sim_grid_led[1][4] && sim_grid_led[6][0] == 0;
	key(15, 7, false); idle(0.05);
	check(!mlr_clock_auto && int_shown, "clock held + sync key: internal only, INT shown (%d)", int_shown);
	for (int i = 0; i < 10; i++) { pulse_in(0, true); idle(0.01); pulse_in(0, false); idle(0.09); }
	check(!mlr_clock_ext, "internal only: Pulse In 1 pulses don't take over");
	mlr_scene_save_start(); idle(1.5);
	mlr_clock_auto = 1;
	mlr_scene_load(); idle(0.1);
	check(!mlr_clock_auto, "scene keeps internal only");
	key(15, 7, true); idle(0.05); tap(14, 7); idle(0.05); key(15, 7, false); idle(0.05);
	check(mlr_clock_auto, "again: auto");
	card->sim.connected[ComputerCard::Pulse1] = false;
}

/* The settings keys on the bottom row (16-wide, right to left): 15 CLOCK,
 * 14 SYNC, 13 MONITOR, 12 REC MODE, 11 FLOW, 10 TAKES; cols 0-9 the
 * master. A tap (released within 0.5 s) toggles; a longer hold only shows
 * the name and value over rows 1-5; CLOCK held + SYNC tapped = internal /
 * external clock. Row 0 cols 2, 3, 8, 13, 14 are dark and do nothing. */
struct Setting { const char *name; int col; uint32_t (*get)(); };
static uint32_t st_clock() { return mlr_clock_on != 0; }
static uint32_t st_sync() { return mlr_clock_sync != 0; }
static uint32_t st_monitor() { return mlr_monitor_mode != MLR_MON_OFF; }
static uint32_t st_mode() { return mlr_rec_overdub == MLR_REC_OVERDUB; }
static uint32_t st_flow() { return mlr_rec_flow == MLR_REC_FLOW_DIRECT; }
static uint32_t st_takes() { return mlr_take_mono == MLR_TAKE_MONO; }
static uint32_t st_all()
{
	return st_clock() | st_sync() << 1 | st_monitor() << 2 | st_mode() << 3 | st_flow() << 4 | st_takes() << 5 |
	       (uint32_t)(mlr_clock_auto != 0) << 6;
}
static bool rows15_changed(const uint8_t base[8][16], bool *lit)
{
	bool diff = false;
	*lit = false;
	for (int y = 1; y <= 5; y++)
		for (int x = 0; x < 16; x++) {
			if (sim_grid_led[y][x] != base[y][x]) diff = true;
			if (sim_grid_led[y][x]) *lit = true;
		}
	return diff;
}
static void settings_row()
{
	boot();
	ui_known(false);
	jacks(true, true);
	const int Y = 7;
	const Setting set[] = {
		{ "CLOCK", 15, st_clock }, { "SYNC", 14, st_sync }, { "MONITOR", 13, st_monitor },
		{ "REC MODE", 12, st_mode }, { "FLOW", 11, st_flow }, { "TAKES", 10, st_takes },
	};
	idle(1.5);
	/* bottom-row LEDs: lit 12 / dim 3 (cols 10-13) */
	auto leds_ok = [&](const char *when) {
		int want;
		want = mlr_take_mono == MLR_TAKE_MONO ? 12 : 3;
		if (mlr_input_mode == MLR_INPUT_DUAL_MONO) want = 0;
		check(sim_grid_led[Y][10] == want, "%s: takes key %u (want %d)", when, sim_grid_led[Y][10], want);
		want = mlr_rec_flow == MLR_REC_FLOW_DIRECT ? 12 : 3;
		check(sim_grid_led[Y][11] == want, "%s: flow key %u (want %d)", when, sim_grid_led[Y][11], want);
		want = mlr_rec_overdub == MLR_REC_OVERDUB ? 12 : 3;
		check(sim_grid_led[Y][12] == want, "%s: record mode key %u (want %d)", when, sim_grid_led[Y][12], want);
		want = mlr_monitor_mode != MLR_MON_OFF ? 12 : 3;
		check(sim_grid_led[Y][13] == want, "%s: monitor key %u (want %d)", when, sim_grid_led[Y][13], want);
		const int dark[] = { 2, 3, 8, 13, 14 };
		for (int c : dark) check(sim_grid_led[0][c] == 0, "%s: row 0 col %d dark (%u)", when, c, sim_grid_led[0][c]);
	};
	leds_ok("start");
	for (int i = 0; i < 6; i++) {
		const Setting &s = set[i];  /* in st_all()'s bit order */
		uint32_t v0 = s.get(), all0 = st_all();
		tap(s.col, Y); idle(0.3);
		uint32_t v1 = s.get();
		check(v1 != v0 && (st_all() ^ all0) == 1u << i, "tap %s (col %d): %u -> %u, settings %02x -> %02x", s.name,
		      s.col, v0, v1, all0, st_all());
		idle(1.5);
		leds_ok(s.name);
		/* a long hold shows the setting over rows 1-5 and changes nothing */
		uint8_t base[8][16];
		memcpy(base, sim_grid_led, sizeof base);
		uint32_t all1 = st_all();
		key(s.col, Y, true); idle(0.8);
		bool lit, diff = rows15_changed(base, &lit);
		check(lit && diff, "hold %s 0.8 s: rows 1-5 show it (lit %d, changed %d)", s.name, lit, diff);
		key(s.col, Y, false); idle(0.3);
		check(st_all() == all1, "hold %s 0.8 s: no change (%02x -> %02x)", s.name, all1, st_all());
		/* tap back */
		tap(s.col, Y); idle(0.3);
		check(s.get() == v0, "tap %s again: back to %u (%u)", s.name, v0, s.get());
		idle(1.5);
	}
	/* hold CLOCK + tap SYNC: internal / external clock, nothing else */
	uint32_t a0 = st_all() & 0x3Fu;
	key(15, Y, true); idle(0.05); tap(14, Y); idle(0.05); key(15, Y, false); idle(0.3);
	check(!mlr_clock_auto && (st_all() & 0x3Fu) == a0, "CLOCK held + SYNC: internal only, rest unchanged (%02x)", st_all());
	key(15, Y, true); idle(0.05); tap(14, Y); idle(0.05); key(15, Y, false); idle(0.3);
	check(mlr_clock_auto && (st_all() & 0x3Fu) == a0, "again: auto (%02x)", st_all());
	idle(1.5);
	/* the text stands still: hold SYNC = "SYNC" (cols 0-14), then "ON" /
	 * "OFF" (centred) a second later; a tap shows only the new value */
	{
		bool sync0 = mlr_clock_sync;
		key(14, Y, true); idle(0.3);
		/* S (top row .XX) at cols 0-2, C (top row .XX) at cols 12-14 */
		bool p1 = sim_grid_led[1][0] == 0 && sim_grid_led[1][1] && sim_grid_led[1][13] && sim_grid_led[1][15] == 0;
		idle(0.5);
		bool still = sim_grid_led[1][1] && sim_grid_led[1][13] && sim_grid_led[1][0] == 0;
		idle(0.4);
		/* "ON" (cols 4-10): O's top row .X. -> col 5; "OFF" (cols 2-12): col 3 */
		int oc = sync0 ? 5 : 3;
		bool p2 = sim_grid_led[1][oc] && sim_grid_led[1][oc - 1] == 0 && sim_grid_led[1][0] == 0;
		key(14, Y, false); idle(0.3);
		check(p1 && still && p2, "hold SYNC: \"SYNC\" stands still, then the value (%d %d %d)", p1, still, p2);
		tap(14, Y); idle(0.3);
		oc = sync0 ? 3 : 5;  /* the new value */
		check(sim_grid_led[1][oc] && sim_grid_led[1][1] == 0, "tap SYNC: only the new value shows");
		idle(1.5);
		tap(14, Y); idle(3.5);
		check(mlr_clock_sync == sync0, "SYNC back (%u)", mlr_clock_sync);
	}
	/* row 0's old settings columns do nothing */
	uint32_t a1 = st_all();
	const int old[] = { 2, 3, 8, 13, 14 };
	for (int c : old) { tap(c, 0); idle(0.3); }
	check(st_all() == a1, "row 0 cols 2, 3, 8, 13, 14: no setting changes (%02x -> %02x)", a1, st_all());
	/* the master keys: col 0 loudest, col 9 silent, no setting changes */
	tap(9, Y); idle(0.1);
	check(mlr_master_level_raw == 0 && st_all() == a1, "col 9: master silent (%u)", mlr_master_level_raw);
	tap(0, Y); idle(0.1);
	check(mlr_master_level_raw == 4095 && st_all() == a1, "col 0: master loudest (%u)", mlr_master_level_raw);
	/* dual mono: TAKES dark and inactive */
	mlr_input_mode = MLR_INPUT_DUAL_MONO;
	idle(1.5);
	uint32_t m0 = mlr_take_mono;
	tap(10, Y); idle(0.3);
	check(mlr_take_mono == m0, "dual mono: TAKES inactive (%u)", mlr_take_mono);
	idle(1.5);
	leds_ok("dual mono");
}

static void dump_clock()
{
	boot();
	ui_known(false);
	if (getenv("BPM")) mlr_clock_bpm = (uint8_t)atoi(getenv("BPM"));
	key(15, 7, true); idle(getenv("HOLD") ? atof(getenv("HOLD")) : 0.3);
	for (int y = 0; y < 8; y++) {
		for (int x = 0; x < 16; x++) printf("%x", sim_grid_led[y][x]);
		printf("\n");
	}
	key(15, 7, false); idle(0.1);
}

int main(int argc, char **argv)
{
	if (argc < 2) { fprintf(stderr, "usage: card <scenario>\n"); return 1; }
	verbose = getenv("VERBOSE") != nullptr;
	if (getenv("NOISE")) in_noise = atoi(getenv("NOISE"));
	if (getenv("DC")) in_dc = atoi(getenv("DC"));
	if (getenv("STRICT")) sim_flash_strict = 1;
	if (getenv("SIM_READ_NS")) sim_read_ns = (uint64_t)atol(getenv("SIM_READ_NS"));
	memset(sim_flash, 0xFF, sizeof(sim_flash));
	const char *s = argv[1];
	if (!strcmp(s, "takes_rig")) takes_rig();
	else if (!strcmp(s, "pulse2_during_erase")) pulse2_during_erase();
	else if (!strcmp(s, "grid_direct_takes")) grid_direct_takes();
	else if (!strcmp(s, "odlanekey")) odlanekey();
	else if (!strcmp(s, "odreplacekey")) odreplacekey();
	else if (!strcmp(s, "defaults_cmd")) defaults_cmd();
	else if (!strcmp(s, "quality_rig")) quality_rig();
	else if (!strcmp(s, "knob_pickup")) knob_pickup();
	else if (!strcmp(s, "takes_mono")) takes_mono();
	else if (!strcmp(s, "mono_balance")) mono_balance();
	else if (!strcmp(s, "od_grid")) od_grid();
	else if (!strcmp(s, "mon_steady")) mon_steady();
	else if (!strcmp(s, "clock_out")) clock_out();
	else if (!strcmp(s, "sync_takes")) sync_takes();
	else if (!strcmp(s, "ext_clock")) ext_clock();
	else if (!strcmp(s, "settings_row")) settings_row();
	else if (!strcmp(s, "dump_clock")) dump_clock();
	else { fprintf(stderr, "unknown scenario %s\n", s); return 1; }
	if (verbose) printf("     %.1f s simulated, %u samples\n", now_s(), mlr_perf_process_sample_count);
	printf("%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}
