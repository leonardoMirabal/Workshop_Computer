/*
 * Host card: main.cpp's MLRCard (grid key handling, the record state
 * machine, the Direct flow) around the real engine (mlr.c), with the flash
 * chip in RAM and core 1's mlr_io_task() run between samples, like
 * tools/sim (but with the flash busy for a while after each erase and page
 * program, so core 0 sees the flush flags as on a card). Grid keys go in as
 * monome events, as the rig (tools/rig) sends them to a card, and the
 * outputs are measured in bands, as the rig measures the card's outputs.
 *
 *   card <scenario>      exit 0 = pass, 3 = fail
 *
 * Scenarios:
 *   odlanekey  the card lane test (Direct flow, 16x8 grid), key for key:
 *              1. a lane picked on an empty track, 2. the other lane,
 *              3. the lane switched during a take, then Overdub mode:
 *              4. a track that plays on Out 2 armed with col 0 moves to
 *              Out 1 when the overdub starts, 5. a tap on col 1 during the
 *              overdub moves it back to Out 2: the overdubbed tone and,
 *              unless the dub level is 0 %, the old audio.
 *   odreplacekey  Replace mode, Direct flow: 1. the other lane's arm key on
 *              a track with audio (on Out 2, armed with col 0) overdubs it
 *              and moves it to Out 1, the old audio kept at the dub level;
 *              2. the lane's own key (col 0) replaces it; 3. the other key
 *              on a track that can't take an overdub (reversed) is refused
 *              (the key flickers, no take, the audio as it was, and its
 *              lane, pan and pending bits as they were); 4. the same in
 *              Overdub mode.
 *   lanestage  cardtest.py's lanes stage (steps 1-8) key for key, with its
 *              timing; step 8's own-key replace take is at full level.
 *   trackstage cardtest.py's tracks stage: six takes through the rig's perf
 *              commands, each plays back its own tone.
 *
 * Environment: DUB=<0..256> the saved dub level (q8; default the firmware's
 * 90 %). At 0 % the overdub pass replaces the old audio, so the old audio's
 * band is silent on both outputs whatever the pan: only the overdubbed tone
 * shows where the track plays. PHASE=<s> delays the arm (another point in
 * the loop), WAIT4=<s> the wait before step 4's measurement.
 */
#include "host_card.h"
#define main mlr_card_main
#define private public
#include "main.cpp"
#undef private
#undef main
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include "sim_card.h"

/* main.cpp sees pico/time.h with C++ linkage */
uint32_t time_us_32(void) { return (uint32_t)(sim_now_ns / 1000u); }

static MLRCard *card;
static double tone_f = 0.0, tone_amp = 0.0, tone_ph = 0.0;
static std::vector<int16_t> outL, outR;

static void step()
{
	if (tone_amp > 0.0 && tone_f > 0.0) {
		card->sim.audio[0] = (int16_t)lround(tone_amp * 2047.0 * sin(tone_ph));
		tone_ph += 2.0 * M_PI * tone_f / MLR_SAMPLE_RATE_HZ;
		if (tone_ph > 2.0 * M_PI) tone_ph -= 2.0 * M_PI;
	} else {
		card->sim.audio[0] = 0;
	}
	card->SimStep();
	/* core 1: a few io passes per sample, none while a flash op runs. A
	 * write that ends inside one pass (a take's header) leaves the flush
	 * flag up until the flash is done, as core 0 sees it on a card (core 1
	 * blocked in the erase and program). */
	const uint64_t dt = 1000000000ull / MLR_SAMPLE_RATE_HZ;
	static bool flush_held;
	bool flushing0 = mlr_flushing;
	for (int i = 0; i < 4 && sim_flash_busy_ns == 0; i++) mlr_io_task();
	if (flushing0 && !mlr_flushing && sim_flash_busy_ns > 0) {
		mlr_flushing = true;
		flush_held = true;
	}
	sim_flash_busy_ns = sim_flash_busy_ns > dt ? sim_flash_busy_ns - dt : 0;
	if (flush_held && sim_flash_busy_ns == 0) {
		mlr_flushing = false;
		flush_held = false;
	}
	MLRCard::service_grid_redraw_core1();
	outL.push_back(card->sim_out[0]);
	outR.push_back(card->sim_out[1]);
	sim_now_ns += dt;
}

static void idle(double s)
{
	long n = (long)(s * MLR_SAMPLE_RATE_HZ);
	for (long i = 0; i < n; i++) step();
}

static void key(int x, int y, bool down) { sim_grid_key(x, y, down ? 1 : 0); }
static void tap(int x, int y, double hold = 0.03) { key(x, y, true); idle(hold); key(x, y, false); }
static int led(int x, int y) { return sim_grid_led[y][x]; }

static const int DEL_X = 14, DEL_Y = 0;
static void hold_delete_tap(int x, int y)
{
	key(DEL_X, DEL_Y, true); idle(0.15);
	tap(x, y, 0.06); idle(0.15);
	key(DEL_X, DEL_Y, false); idle(0.5);
}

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

static void state(const char *tag)
{
	const mlr_track_t *t = &mlr_tracks[0];
	printf("  %-18s track 1: pan %d (at %.2f) lane %u; overdub state %d track %d passes %u; armed %d rec %d playing %d len %lu\n",
	       tag, t->pan, t->pan_pos / (double)(1 << 20), t->recorded_channel, (int)mlr_od_state,
	       (int)mlr_od_track, mlr_sim_overdub_passes, card->rec_armed_track, (int)mlr_rec_track, (int)t->playing, (unsigned long)t->length_samples);
}

static int bad;
static void check(const char *what, bool ok, double db)
{
	printf("%s %-46s %6.1f dB\n", ok ? "PASS" : "FAIL", what, db);
	if (!ok) bad = 1;
}
static bool loud(double db)  { return db > -45.0; }
static bool quiet(double db) { return db < -60.0; }

static void odlanekey()
{
	const double F1 = 1000.0, F2 = 700.0, FOD = 1500.0;
	idle(1.5);
	/* reset page params, monitor off, Direct flow on, Replace mode */
	key(DEL_X, DEL_Y, true); idle(5.6); key(DEL_X, DEL_Y, false); idle(1.0);
	if (led(15, 0) >= 8) { tap(15, 0); idle(0.5); }
	if (led(2, 0) < 8)   { tap(2, 0); idle(0.5); }
	if (led(3, 0) >= 8)  { tap(3, 0); idle(0.5); }
	hold_delete_tap(0, 1); hold_delete_tap(0, 2);

	/* 1. empty track 2 armed on col 1 records and plays on Out 2 */
	tap(1, 2); idle(0.4); tone_f = F2; tone_amp = 0.3; idle(3.2);
	tap(1, 2); tone_amp = 0; idle(3.5);
	check("1 empty track col 1 -> Out 2", loud(band_db(outR, F2)), band_db(outR, F2));

	/* 2. empty track 1 armed on col 0 plays on Out 1 */
	tap(0, 1); idle(0.4); tone_f = F1; tone_amp = 0.3; idle(3.2);
	tap(0, 1); tone_amp = 0; idle(3.5);
	check("2 empty track col 0 -> Out 1, not Out 2", quiet(band_db(outR, F1)) && loud(band_db(outL, F1)), band_db(outR, F1));

	/* 3. lane switch during a take: arm col 0, switch to col 1 while recording */
	hold_delete_tap(0, 1);
	tap(0, 1); idle(0.4); tone_f = F1; tone_amp = 0.3; idle(1.0);
	tap(1, 1); idle(2.2);
	tap(1, 1); tone_amp = 0; idle(3.5);
	check("3 switch to col 1 during take -> Out 2", loud(band_db(outR, F1)) && quiet(band_db(outL, F1)), band_db(outR, F1));

	/* 4. Overdub mode: armed with the other key (col 0), the whole track
	 * moves to Out 1 when the overdub starts (at the next loop point) */
	tap(3, 0); idle(0.5 + (getenv("PHASE") ? atof(getenv("PHASE")) : 0.0));
	tap(0, 1); tone_f = FOD; tone_amp = 0.1;
	idle(getenv("WAIT4") ? atof(getenv("WAIT4")) : 5.0);
	state("step 4");
	idle(1.0);
	check("4 overdub armed col 0 -> off Out 2", quiet(band_db(outR, F1)) && quiet(band_db(outR, FOD)), band_db(outR, F1));

	/* 5. a tap on col 1 (the unlit key) during the overdub: back to Out 2 */
	tap(1, 1);
	idle(2.0);
	state("step 5");
	idle(1.0);
	bool old_kept = mlr_dub_q8 > 0;
	check("5 col 1 during overdub -> overdub on Out 2", loud(band_db(outR, FOD)) && quiet(band_db(outL, FOD)), band_db(outR, FOD));
	if (old_kept)
		check("5 ... and the old audio on Out 2", loud(band_db(outR, F1)) && quiet(band_db(outL, F1)), band_db(outR, F1));
	else
		printf("     (dub 0 %%: the old audio is gone, %.1f dB on Out 2 and %.1f dB on Out 1)\n",
		       band_db(outR, F1), band_db(outL, F1));
	if (mlr_tracks[0].pan != MLR_PAN_STEPS) {
		printf("FAIL 5 pan %d, not hard to Out 2 (%d)\n", mlr_tracks[0].pan, MLR_PAN_STEPS);
		bad = 1;
	}
	tap(1, 1); tone_amp = 0; idle(4.5);
	tap(3, 0); idle(0.5);
	state("end");
}

/* Reset page params, monitor off, Direct flow on, Replace mode. */
static void reset_direct_replace()
{
	idle(1.5);
	key(DEL_X, DEL_Y, true); idle(5.6); key(DEL_X, DEL_Y, false); idle(1.0);
	if (led(15, 0) >= 8) { tap(15, 0); idle(0.5); }
	if (led(2, 0) < 8)   { tap(2, 0); idle(0.5); }
	if (led(3, 0) >= 8)  { tap(3, 0); idle(0.5); }
}

/* The monitor never dips or moves while a track is armed and its take
 * starts: In 1 on both outputs (the only plugged input) throughout. */
static double win_db(const std::vector<int16_t> &v, long from, long n)
{
	double e = 0;
	for (long i = from; i < from + n; i++) { double x = v[i] / 2048.0; e += x * x; }
	return 10.0 * log10(e / n + 1e-12);
}
static void mon_steady()
{
	const double F = 440.0;
	reset_direct_replace();
	hold_delete_tap(1, 1);
	tap(15, 0); idle(0.5);  /* monitor on */
	tone_f = F; tone_amp = 0.3; idle(0.5);
	double l0 = band_db(outL, F, 0.2), r0 = band_db(outR, F, 0.2);
	check("monitor: In 1 on both outputs", loud(l0) && fabs(l0 - r0) < 0.5, r0 - l0);
	long mark = (long)outL.size();
	tap(1, 1);  /* arm on col 1 (Out 2): the empty track listens, the take starts on the input */
	idle(1.5);
	check("the take runs", mlr_rec_track == 0, (double)mlr_rec_track);
	long w = MLR_SAMPLE_RATE_HZ / 200;  /* 5 ms windows */
	double refl = win_db(outL, mark - 4 * w, 4 * w), refr = win_db(outR, mark - 4 * w, 4 * w), lo = 99, ro = 99;
	for (long i = mark; i + w <= (long)outL.size(); i += w) {
		lo = fmin(lo, win_db(outL, i, w));
		ro = fmin(ro, win_db(outR, i, w));
	}
	check("no dip on Out 1 while arming and starting", lo > refl - 1.5, lo - refl);
	check("no dip on Out 2 while arming and starting", ro > refr - 1.5, ro - refr);
	tap(1, 1); tone_amp = 0; idle(3.5);
	tap(15, 0); idle(0.5);
}

/* Overdub from the grid (Overdub mode, Direct flow): the speed keys show
 * the overdub's place in the loop; a tap while a stopped overdub finishes
 * its pass turns it back on at once. */
static void od_resume()
{
	const double F1 = 1000.0, FOD = 1500.0;
	reset_direct_replace();
	hold_delete_tap(0, 1);
	tap(0, 1); idle(0.4); tone_f = F1; tone_amp = 0.3; idle(3.2);
	tap(0, 1); tone_amp = 0; idle(3.5);
	check("take on track 1", mlr_tracks[0].length_samples > 0 && mlr_tracks[0].playing, band_db(outL, F1));
	tap(3, 0); idle(0.5);  /* Overdub mode */
	tap(0, 1); tone_f = FOD; tone_amp = 0.1;
	idle(4.5);
	state("running");
	check("overdub runs", mlr_od_state == MLR_OD_ACTIVE, (double)mlr_od_state);
	double len_s = (double)mlr_tracks[0].length_samples / MLR_SAMPLE_RATE_HZ;
	int lit0 = 0, lit1 = 0;
	for (int c = 8; c < 15; c++) lit0 += led(c, 1) == 12;
	idle(len_s / 3.0);
	for (int c = 8; c < 15; c++) lit1 += led(c, 1) == 12;
	check("speed keys: the loop position bar moves", mlr_od_state == MLR_OD_ACTIVE && (lit1 > lit0 || lit1 < lit0 - 3),
	      (double)(lit1 - lit0));
	/* stop early in a pass, so the tap below comes before it ends */
	while (mlr_tracks[0].playhead > mlr_tracks[0].length_samples / 5) idle(0.005);
	tap(0, 1); idle(0.1);
	check("stopped: finishing the pass", mlr_od_state == MLR_OD_FINISH, (double)mlr_od_state);
	idle(0.3);
	tap(0, 1); idle(0.05);
	check("tap while finishing: overdub on again at once", mlr_od_state == MLR_OD_ACTIVE && mlr_rec_track == 0,
	      (double)mlr_od_state);
	idle(6.0);
	check("and it keeps going, pass after pass", mlr_od_state == MLR_OD_ACTIVE, (double)mlr_od_state);
	tap(0, 1); tone_amp = 0; idle(4.5);
	check("stopped: saved at the loop end", mlr_od_state == MLR_OD_IDLE && mlr_rec_track < 0, (double)mlr_od_state);
	tap(3, 0); idle(0.5);
}

static void odreplacekey()
{
	const double F1 = 1000.0, F2 = 700.0, FOD = 1500.0;
	reset_direct_replace();
	hold_delete_tap(0, 1);

	/* a take on track 1, col 1: plays on Out 2 */
	tap(1, 1); idle(0.4); tone_f = F1; tone_amp = 0.3; idle(3.2);
	tap(1, 1); tone_amp = 0; idle(3.5);
	check("0 take on col 1 -> Out 2", loud(band_db(outR, F1)) && quiet(band_db(outL, F1)), band_db(outR, F1));

	/* 1. the other key (col 0): an overdub, the track moves to Out 1 */
	uint32_t passes0 = mlr_sim_overdub_passes, commits0 = mlr_sim_overdub_commits;
	tap(0, 1); tone_f = FOD; tone_amp = 0.1; idle(5.0);
	state("step 1");
	idle(1.0);
	bool od = mlr_od_track == 0 && mlr_od_state != MLR_OD_IDLE;
	check("1 col 0 in Replace mode -> overdub", od, (double)(mlr_sim_overdub_passes - passes0));
	check("1 ... the old audio kept, on Out 1", loud(band_db(outL, F1)) && quiet(band_db(outR, F1)), band_db(outL, F1));
	tap(0, 1); tone_amp = 0; idle(4.5);
	state("step 1 stop");
	check("1 ... committed once", mlr_sim_overdub_commits == commits0 + 1 && mlr_od_state == MLR_OD_IDLE,
	      (double)(mlr_sim_overdub_commits - commits0));
	idle(1.0);
	check("1 ... afterwards old audio on Out 1", loud(band_db(outL, F1)) && quiet(band_db(outR, F1)), band_db(outL, F1));
	check("1 ... and the overdub on Out 1", loud(band_db(outL, FOD)) && quiet(band_db(outR, FOD)) &&
	      mlr_sim_overdub_passes > passes0, band_db(outL, FOD));

	/* 2. the lane's own key (col 0) still replaces */
	commits0 = mlr_sim_overdub_commits;
	tap(0, 1); idle(0.4); tone_f = F2; tone_amp = 0.3; idle(3.2);
	tap(0, 1); tone_amp = 0; idle(3.5);
	state("step 2");
	check("2 col 0 (own lane) -> replaced, old audio gone", quiet(band_db(outL, F1)) && quiet(band_db(outR, F1)) &&
	      mlr_sim_overdub_commits == commits0, band_db(outL, F1));
	check("2 ... new take on Out 1", loud(band_db(outL, F2)) && quiet(band_db(outR, F2)), band_db(outL, F2));

	/* 3. reversed: the other key (col 1) is refused, never a take; then
	 * 4. the same in Overdub mode. A refusal leaves the track exactly as it
	 * was: its lane (also in its header), pan and pending bits. */
	mlr_set_reverse(0, true);
	idle(1.0);
	for (int st = 3; st <= 4; st++) {
		if (st == 4) {
			tap(3, 0); idle(0.5);
			/* from lane 1 (Out 1) whatever step 3 left */
			mlr_set_recorded_channel(0, MLR_CH_A);
			mlr_tracks[0].lane_pan_pending = false;
		}
		const mlr_track_t *t1 = &mlr_tracks[0];
		const mlr_track_header_t *h1 = (const mlr_track_header_t *)&sim_flash[MLR_TRACK_OFFSET(0)];
		uint8_t ch0 = t1->recorded_channel, hch0 = h1->recorded_channel;
		int pan0 = t1->pan;
		bool lpp0 = t1->lane_pan_pending, csp0 = t1->channel_swap_pending;
		key(1, 1, true); idle(0.03); key(1, 1, false);
		bool flicker = false;
		int takes = 0;
		for (int i = 0; i < (int)(0.5 * MLR_SAMPLE_RATE_HZ); i++) {
			step();
			if (card->refuse_flash_track_ == 0 && card->refuse_flash_samples_remaining_ > 0) flicker = true;
			if (mlr_rec_track >= 0) takes++;
		}
		tone_f = FOD; tone_amp = 0.3; idle(3.0); tone_amp = 0; idle(1.0);
		state(st == 3 ? "step 3" : "step 4 overdub mode");
		char what[64];
		snprintf(what, sizeof what, "%d reversed, col 1 -> refused (flicker), no take", st);
		check(what, flicker && takes == 0 && mlr_rec_track < 0 && card->rec_armed_track < 0, (double)takes);
		snprintf(what, sizeof what, "%d ... audio as it was, on Out 1", st);
		check(what, loud(band_db(outL, F2)) && quiet(band_db(outR, F2)) &&
		      quiet(band_db(outL, FOD)) && quiet(band_db(outR, FOD)), band_db(outL, F2));
		bool same = t1->recorded_channel == ch0 && h1->recorded_channel == hch0 && t1->pan == pan0 &&
		            t1->lane_pan_pending == lpp0 && t1->channel_swap_pending == csp0;
		printf("     lane %u -> %u, header lane %u -> %u, pan %d -> %d, lane pan pending %d -> %d, swap pending %d -> %d\n",
		       ch0, t1->recorded_channel, hch0, h1->recorded_channel, pan0, t1->pan, lpp0, t1->lane_pan_pending,
		       csp0, t1->channel_swap_pending);
		snprintf(what, sizeof what, "%d ... lane, pan and pending bits as they were", st);
		check(what, same, (double)t1->recorded_channel);
	}
	tap(3, 0); idle(0.5);
	mlr_set_reverse(0, false);
}

/* One cardtest lanes-stage capture (tools/rig/cardtest.py lane_run): tones
 * {t0, t1, f, amp} into In 2 and grid taps {t, x, y} at their times, from
 * now. */
struct LaneTone { double t0, t1, f, amp; };
struct LaneTap { double t; int x, y; };
static void lane_run(double seconds, std::vector<LaneTone> tones, std::vector<LaneTap> taps)
{
	long n = (long)(seconds * MLR_SAMPLE_RATE_HZ);
	size_t k = 0;
	for (long i = 0; i < n; ) {
		double t = (double)i / MLR_SAMPLE_RATE_HZ;
		tone_amp = 0.0;
		for (auto &w : tones)
			if (t >= w.t0 && t < w.t1) { tone_f = w.f; tone_amp = w.amp; }
		if (k < taps.size() && t >= taps[k].t) {
			long h = (long)(0.03 * MLR_SAMPLE_RATE_HZ);
			key(taps[k].x, taps[k].y, true);
			for (long j = 0; j < h; j++) step();
			key(taps[k].x, taps[k].y, false);
			i += h; k++;
			continue;
		}
		step(); i++;
	}
	tone_amp = 0.0;
}

/* Band level at f on one output over [t0, t1) s of the last capture (it
 * ended at the vector's end and lasted len s). */
static double band_db_at(const std::vector<int16_t> &v, double f, double len, double t0, double t1)
{
	long a = (long)v.size() - (long)(len * MLR_SAMPLE_RATE_HZ) + (long)(t0 * MLR_SAMPLE_RATE_HZ);
	long n = (long)((t1 - t0) * MLR_SAMPLE_RATE_HZ);
	double re = 0, im = 0, w = 2.0 * M_PI * f / MLR_SAMPLE_RATE_HZ;
	for (long i = 0; i < n; i++) {
		double x = v[a + i] / 2048.0;
		re += x * cos(w * i); im += x * sin(w * i);
	}
	return 20.0 * log10(2.0 * sqrt(re * re + im * im) / n + 1e-9);
}

/* cardtest.py s_lanes steps 1-8, key for key and with its timing. The Mono
 * card run 1 failed step 8 (the own-key replace take at -52 dBFS on Out 2):
 * the take used F2, the tone track 2 still loops on Out 2 from step 1, and
 * the two summed at the phase the loops met. The new take itself is at full
 * level (isolated: -11.6 dB here, step 1's take level). F8=<Hz> the tone of
 * step 8's take (default 1200, as cardtest now; F8=700 the run's, which
 * shows the sum: its level moves at each loop wrap); STOP2=1 stops track 2
 * before steps 6-8. */
static void lanestage()
{
	const double F1 = 1000.0, F2 = 700.0, FOD = 1500.0;
	const double F8 = getenv("F8") ? atof(getenv("F8")) : 1200.0;
	reset_direct_replace();
	hold_delete_tap(0, 1); hold_delete_tap(0, 2);
	lane_run(1.0, {}, {});
	lane_run(7.1, {{0.4, 3.6, F2, 0.3}}, {{0.0, 1, 2}, {3.6, 1, 2}});
	double s1 = band_db_at(outR, F2, 7.1, 6.1, 7.1);
	lane_run(7.1, {{0.4, 3.6, F1, 0.3}}, {{0.0, 0, 1}, {3.6, 0, 1}});
	hold_delete_tap(0, 1);
	lane_run(7.1, {{0.4, 3.6, F1, 0.3}}, {{0.0, 0, 1}, {1.4, 1, 1}, {3.6, 1, 1}});
	lane_run(14.6, {{1.1, 9.5, FOD, 0.1}},
	         {{0.0, 3, 0}, {0.52, 0, 1}, {0.82, 5, 1}, {6.5, 1, 1}, {9.5, 1, 1}, {14.0, 3, 0}});
	printf("  before steps 6-8: track 2 playing %d, dub q8 %u\n", (int)mlr_tracks[1].playing, (unsigned)mlr_dub_q8);
	if (getenv("STOP2") && atoi(getenv("STOP2"))) { mlr_stop_track(1); idle(0.3); }
	const double L = 27.3;
	lane_run(L, {{0.3, 5.7, F2, 0.1}, {20.5, 23.7, F8, 0.3}},
	         {{0.0, 0, 1}, {5.7, 0, 1}, {10.2, 1, 1}, {15.6, 1, 1}, {20.1, 1, 1}, {23.7, 1, 1}});
	state("step 8");
	double old8 = band_db_at(outR, F1, L, 26.2, 27.2), new8 = band_db_at(outR, F8, L, 26.2, 27.2);
	double t2 = band_db_at(outR, F2, L, 21.0, 23.5);
	printf("     step 1's take %.1f dB; F2 on Out 2 during step 8's take %.1f dB (track 2)\n", s1, t2);
	for (double t = 23.5; t < 27.2; t += 0.5)
		printf("     %.1f s: F8 on Out 2 %.1f dB\n", t, band_db_at(outR, F8, L, t, t + 0.5));
	check("8 own key (col 1) -> old audio gone", quiet(old8), old8);
	check("8 ... new take on Out 2", loud(new8), new8);
}

/* The rig's perf commands as service_perf_cmd() runs them (perf builds
 * only, so not compiled here): REC_START, REC_STOP, STOP, PLAY at 1x. */
static bool perf_rec_start(int t)
{
	MLRCard *c = card;
	if (!(mlr_rec_track < 0 && !mlr_flushing && mlr_od_state == MLR_OD_IDLE &&
	      !c->rec_limit_latched && c->rec_start_lockout_samples_ == 0)) return false;
	c->rec_armed_track = t;
	if (mlr_tracks[t].playing && !c->overdub_applies(t)) {
		c->resume_after_arm_track_ = t;
		mlr_stop_track(t);
	}
	if (c->begin_record(t) == MLRCard::REC_STARTED) {
		c->rec_speed_accum = 0;
		c->rec_pulse_gated_ = true;
		return true;
	}
	c->rec_armed_track = -1;
	return false;
}
static void perf_rec_stop()
{
	MLRCard *c = card;
	if (c->rec_pulse_gated_ && mlr_rec_track >= 0) {
		mlr_stop_record();
		c->rec_speed_accum = 0;
		c->rec_pulse_gated_ = false;
	}
	c->rec_armed_track = -1;
}
static void perf_play(int t)
{
	mlr_set_speed(t, 0);
	mlr_set_reverse(t, false);
	mlr_cut(t, mlr_tracks[t].loop_active ? mlr_tracks[t].loop_col_start : 0);
}

/* cardtest.py s_tracks as card run 1 ran it: takes t1..t6 at 500..6000 Hz
 * through the perf-command path (3 s each, TAKE_GAP 3.5 s), then each track
 * played alone; the band level of its own tone on Out 1 (pans centred, both
 * outputs carry it). All six play here, 6 kHz too (the 6-bit codec keeps it
 * within 1 dB): t6's silence on the card was ComputerCard's Fs/4 input
 * notch, which the host card (host_card.h) leaves out. cardtest now uses
 * 5 kHz for t6. */
static void trackstage()
{
	const double F[6] = { 500, 1000, 2000, 3000, 4000, 6000 };
	idle(1.5);
	if (led(15, 0) < 8)  { tap(15, 0); idle(0.5); }   /* monitor on */
	if (led(2, 0) < 8)   { tap(2, 0); idle(0.5); }    /* Direct flow */
	if (led(3, 0) >= 8)  { tap(3, 0); idle(0.5); }    /* Replace */
	for (int t = 0; t < 6; t++) { mlr_stop_track(t); mlr_clear_loop(t); mlr_set_lpf(t, 4); mlr_set_pan(t, 0); }
	idle(0.3);
	for (int t = 0; t < 6; t++) {
		idle(0.2);
		tone_f = F[t]; tone_amp = 0.5;
		idle(0.5);
		bool ok = perf_rec_start(t);
		idle(3.0);
		perf_rec_stop();
		idle(0.5);
		tone_amp = 0;
		idle(3.5);
		mlr_stop_track(t);
		idle(0.3);
		printf("  take t%d %.0f Hz: started %d, length %.2f s\n", t + 1, F[t], (int)ok,
		       mlr_tracks[t].length_samples / (double)MLR_SAMPLE_RATE_HZ);
		if (!ok) bad = 1;
	}
	for (int t = 0; t < 6; t++) {
		for (int u = 0; u < 6; u++) mlr_stop_track(u);
		idle(0.3);
		perf_play(t);
		idle(2.5);
		mlr_stop_track(t);
		double db = band_db(outL, F[t], 2.0);
		char what[48];
		snprintf(what, sizeof what, "play t%d: its own %.0f Hz tone", t + 1, F[t]);
		check(what, loud(db), db);
		idle(0.3);
	}
}

/* Knob Main pickup: the master volume and, with a reverse key held, that
 * row's cutoff follow the knob only once it reaches them, so neither jumps
 * after the grid moved the volume or the knob did the other job. */
static void knob_main(int v) { card->sim.knobs[ComputerCard::Main] = v; idle(0.02); }
static void kcheck(const char *what, bool ok)
{
	printf("%s %s (master %u, t1 lpf %u slot %u)\n", ok ? "PASS" : "FAIL", what,
	       mlr_master_level_raw, (unsigned)(mlr_tracks[0].lpf_target >> 12), mlr_tracks[0].lpf_slot);
	if (!ok) bad = 1;
}
static void knob_pickup()
{
	idle(1.0);
	const int MASTER_Y = 7;
	mlr_track_t *tr = &mlr_tracks[0];
	uint32_t open = (uint32_t)MLR_LPF_OPEN << 20;
	kcheck("tracks start open", tr->lpf_target == open);
	knob_main(2000);
	kcheck("knob sets the master", mlr_master_level_raw == 2000);
	tap(15, MASTER_Y); idle(0.1);
	kcheck("grid row sets the master", mlr_master_level_raw == 0);
	knob_main(2100);
	kcheck("knob away from it: no jump", mlr_master_level_raw == 0);
	knob_main(30);
	kcheck("knob comes within the window: picked up, nothing written yet", mlr_master_level_raw == 0);
	knob_main(500);
	kcheck("then follows", mlr_master_level_raw == 500);
	knob_main(4095);
	uint16_t m0 = mlr_master_level_raw;
	tap(7, 1, 0.1); idle(0.1);
	kcheck("reverse tap with the knob at the cutoff toggles reverse", mlr_get_reverse(0) && tr->lpf_target == open && mlr_master_level_raw == m0);
	tap(7, 1, 0.1); idle(0.1);
	kcheck("and back", !mlr_get_reverse(0));
	knob_main(500);
	kcheck("master follows again", mlr_master_level_raw == 500);
	key(7, 1, true); idle(0.1);
	knob_main(1000);
	kcheck("held, knob away from the cutoff: nothing moves", tr->lpf_target == open && mlr_master_level_raw == 500);
	knob_main(4095);
	knob_main(0);
	kcheck("held, picked up: knob left = darkest", tr->lpf_target == 0 && tr->lpf_slot == 0 && mlr_master_level_raw == 500);
	key(7, 1, false); idle(0.1);
	kcheck("a hold that set the cutoff doesn't toggle reverse", !mlr_get_reverse(0));
	knob_main(100);
	kcheck("released, knob below the master: no jump", mlr_master_level_raw == 500);
	knob_main(700);
	kcheck("knob crosses the master: picked up", mlr_master_level_raw == 700);
	key(7, 1, true); idle(0.1);
	tap(4, 1); idle(0.1);
	kcheck("cutoff key while holding", tr->lpf_target == 2u << 20);
	knob_main(1500);
	kcheck("after a key the knob waits for it again", tr->lpf_target == 2u << 20);
	knob_main(3000);
	kcheck("knob crosses it: follows", tr->lpf_target == (3000u * 16384u / 4095u) << 8);
	key(7, 1, false); idle(0.1);
	mlr_set_lpf(1, 0); idle(0.1);
	key(7, 1, true); idle(0.05); key(7, 2, true); idle(0.1);
	knob_main(2048);
	kcheck("two rows held: both follow the knob", mlr_tracks[1].lpf_slot == 2 && tr->lpf_slot == 2);
	key(7, 1, false); idle(0.05); key(7, 2, false); idle(0.1);
	knob_main(100); knob_main(700);  /* the master is 700: cross it */
	/* turning the knob over a master step (pattern, recall): the knob keeps
	 * the volume */
	knob_main(700); knob_main(800); knob_main(900);
	kcheck("knob follows again after crossing", mlr_master_level_raw == 900);
	mlr_master_level_raw = 2500;  /* as a pattern's master event at its wrap */
	knob_main(950);
	kcheck("master step while turning: the knob keeps the volume", mlr_master_level_raw == 950);
	idle(0.5);
	mlr_master_level_raw = 2500;  /* the same with the knob at rest: it lets go */
	knob_main(960);
	kcheck("master step with the knob at rest: picked up again later", mlr_master_level_raw == 2500);
	knob_main(2500);
	knob_main(2000);
	kcheck("knob back on it: follows", mlr_master_level_raw == 2000);
	/* a reverse tap while turning: the knob keeps the volume after it
	 * (the cutoff open, far from the knob) */
	mlr_set_lpf(0, MLR_LPF_OPEN); idle(0.1);
	key(7, 1, true); idle(0.05);
	knob_main(2100);
	key(7, 1, false); idle(0.05);
	knob_main(2150);
	kcheck("turned during a reverse tap: the knob keeps the volume", mlr_master_level_raw == 2150);
	tap(7, 1, 0.05); idle(0.1);  /* undo the tap's reverse toggle */
	/* every held row on CV In 2: the knob leaves the volume alone */
	mlr_cv2_mode = MLR_CV2_MODE_FILTER;
	mlr_cv2_target = 1u;  /* track 1 */
	card->sim.connected[ComputerCard::CV2] = true;
	idle(0.1);
	key(7, 1, true); idle(0.1);
	knob_main(2160); knob_main(2400);
	kcheck("held row on CV In 2: the knob leaves the volume", mlr_master_level_raw == 2150);
	key(7, 1, false); idle(0.1);
	card->sim.connected[ComputerCard::CV2] = false;
	idle(0.1);
}

int main(int argc, char **argv)
{
	if (argc < 2) { fprintf(stderr, "usage: card <scenario>\n"); return 1; }
	memset(sim_flash, 0xFF, sizeof(sim_flash));
	static MLRCard c;
	card = &c;
	card->sim.connected[ComputerCard::Audio1] = true;
	card->sim.knobs[ComputerCard::Main] = 4095;
	card->sim.knobs[ComputerCard::X] = 4095;
	if (getenv("DUB")) mlr_dub_q8 = (uint16_t)atoi(getenv("DUB"));  /* as if saved */
	if (!strcmp(argv[1], "odlanekey")) odlanekey();
	else if (!strcmp(argv[1], "od_resume")) od_resume();
	else if (!strcmp(argv[1], "mon_steady")) mon_steady();
	else if (!strcmp(argv[1], "odreplacekey")) odreplacekey();
	else if (!strcmp(argv[1], "lanestage")) lanestage();
	else if (!strcmp(argv[1], "trackstage")) trackstage();
	else if (!strcmp(argv[1], "knob_pickup")) knob_pickup();
	else { fprintf(stderr, "unknown scenario %s\n", argv[1]); return 1; }
	printf("%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}
