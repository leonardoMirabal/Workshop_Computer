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
	else if (!strcmp(argv[1], "odreplacekey")) odreplacekey();
	else { fprintf(stderr, "unknown scenario %s\n", argv[1]); return 1; }
	printf("%s\n", bad ? "FAIL" : "ok");
	return bad ? 3 : 0;
}
