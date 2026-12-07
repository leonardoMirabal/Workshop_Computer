/**
 * MLRws — Monome Live Remix for Workshop System Computer.
 *
 * 6 looping 12-bit PCM tracks stored in flash.  Grid rows 1–6 control
 * tracks.  Row 0 is page navigation + pattern/recall controls.
 * Row 7 is a master-volume gradient bar (right-to-left fill).
 *
 * Pages (selected via row 0):
 *   REC (col 0): per-track speed, reverse, volume, record arm
 *   CUT (col 1): playhead cutting, loop-a-section
 *
 * Row 0 layout (16-wide grid; 8x8 collapses Cols 4–7 → 3–6 and
 * Col 15 → Col 7, and omits the recall block):
 *   Col 0     = REC page (DELETE + REC: monitor on / off)
 *   Col 1     = CUT page
 *   (Cols 2, 3, 8, 13 and 14 dark; the settings added since 1.2.1
 *   are on the bottom row's right end, see draw_bottom_vu_row)
 *   Cols 4–7  = Pattern 1–4 (timed motion recorders)
 *   Cols 9–12 = Recall 1–4 (instant snapshot slots, 16-wide only)
 *   Col 15    = ALT modifier (DELETE; col 14 in 1.2.1)
 *
 * Input mode (saved; swap it by holding the switch Down at power-up):
 *   Stereo (default): one arm key (col 0); on 16-wide, hold col 1 and
 *   press a mixer key to set the balance, or turn Knob Main to set the
 *   row's level. A take records In 1 -> L and In 2 -> R, or is mono from
 *   the one input plugged when the track is armed. Bottom row col 10 (TAKES) lit: takes
 *   record In 1 + In 2 summed as mono (centred, twice the length). Dual mono: col 0 records In 1, col 1 records In 2 (16-wide;
 *   both keys for A+B), pan mode on both.
 *
 * Recording: hold col 0 (or col 1 on 16-wide in dual mono, to record
 *   In 2; both keys for A+B) on a track row + switch up/down.
 *   Speed-linked up to 1× — slower tape speeds affect recording and
 *   playback; faster settings remain playback-only.
 *   Records from position 0, variable length up to flash limit.
 *   Direct flow (switch in the middle): tap the arm key of a track with
 *   audio to record it (starts on release), tap again to stop; an empty
 *   track arms and starts when its input passes -45 dBFS. Every start
 *   keeps a 10 ms pre-roll.
 *   Overdub mode (16-wide): a take on a track with audio layers the live
 *   input onto it while it plays, in whole-track passes from sample 0
 *   (1x forward, no loop/rotation, >= 2 s); the old audio is kept at the
 *   dub level, which the REC mixer keys of the armed row set. A stop
 *   finishes the pass silently, then the track is written once.
 *   Replace mode (16-wide dual mono): the arm key of the lane a mono track
 *   with audio doesn't play on (col 0 = Out 1, col 1 = Out 2) overdubs it
 *   the same way, moving it to that lane; its own lane's key replaces it.
 *
 * Knob Main      = master output volume
 * Audio In 1/2   = record source: stereo mode records In 1 -> L and In 2
 *                  -> R (a stereo track; mono from the one input plugged
 *                  at arm time); dual mono records the arm key's input
 *                  (A+B = the sum); 16 kHz mux-tone notch
 * Audio Out 1/2  = mixed playback, split L/R by per-track pan; a stereo
 *                  track plays L/R through its balance (centre = both
 *                  full). Dual mono: a take starts hard to its input's
 *                  side, A+B = unity on both (pan ignored)
 */

#include "ComputerCard.h"
#include "MonomeGrid.h"
#include "hardware/structs/watchdog.h"
#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "hardware/vreg.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/timer.h"
#include "pico/bootrom.h"
#include "bsp/board.h"
#include "tusb.h"

extern "C" {
#include "monome_ws.h"
#include "mlr.h"
#include "od_route.h"
#include "device_mode.h"
}

/* Core-1 code kept in flash instead of copied to RAM (copy_to_ram binary):
 * the core-1 loop and the grid redraw. Core 0 never calls it, and core 1
 * only runs it with XIP on (its flash erases and programs are RAM code that
 * returns with XIP on). Frees RAM for the stereo rings. */
#define MLR_CORE1_FLASH(name) __attribute__((section(".flashdata.core1." name)))

/* ------------------------------------------------------------------ */
/* Grid LED update rate (sub-sampled from MLR_SAMPLE_RATE_HZ)         */
/* ------------------------------------------------------------------ */
#define LED_UPDATE_INTERVAL (MLR_SAMPLE_RATE_HZ / 20u)    /* ~50 ms → 20 fps grid update */
#define PAT_TICK_INTERVAL   (MLR_SAMPLE_RATE_HZ / 1000u)  /* ~1 ms pattern playback resolution */
#define MAIN_CTRL_DIV       (MLR_SAMPLE_RATE_HZ / 3000u)  /* 3 kHz UI/control polling (~333 us quantization) */
#define GRID_POLL_MAX_EVENTS 16   /* Bound USB/grid event burst work per UI-control tick */
#define GATE_HOLD_THRESHOLD MLR_SAMPLE_RATE_HZ  /* 1 second */

/* Group-creation/dissolve flash feedback (audio-sample counts). */
#define GROUP_FLASH_CREATE_SAMPLES   (MLR_SAMPLE_RATE_HZ / 2u)        /* ~500 ms total */
#define GROUP_FLASH_CREATE_PERIOD    (MLR_SAMPLE_RATE_HZ / 8u)        /* ~125 ms half-period (~4 Hz blink) */
#define GROUP_FLASH_DISSOLVE_SAMPLES ((MLR_SAMPLE_RATE_HZ * 3u) / 4u) /* ~750 ms total: three quick confirmation flashes */
#define GROUP_FLASH_DISSOLVE_PERIOD  (MLR_SAMPLE_RATE_HZ / 8u)        /* ~125 ms half-period (~4 Hz blink) */
#define COPY_FLASH_SAMPLES           (MLR_SAMPLE_RATE_HZ / 2u)        /* ~500 ms total */
#define COPY_FLASH_PERIOD            (MLR_SAMPLE_RATE_HZ / 8u)        /* ~125 ms half-period */

/* How long to highlight each group when DELETE is held (in gate_pulse ticks;
 * gate_pulse advances at the LED refresh rate, ~60 Hz). */
#define GROUP_CYCLE_TICKS             16    /* two blink pulses per group */
#define KNOB_HARD_TAKEOVER_THRESHOLD 80  /* ADC counts (0..4095) — must exceed ADC noise floor */
#define KNOB_PICKUP_WINDOW           48  /* Knob Main picks a value up within this many counts */
#define KNOB_FILTER_DEADBAND         8   /* Knob Main moves smaller than this leave the cutoff */
#define KNOB_REATTACH_WINDOW         (4 * KNOB_PICKUP_WINDOW)  /* after a reverse tap: knob still owns the volume */
#define KNOB_HOT_SAMPLES             (MLR_SAMPLE_RATE_HZ / 4u)  /* knob turning: it wins over master steps */
#define GRIDLESS_REC_HOLD_SAMPLES (MLR_SAMPLE_RATE_HZ * 2u)  /* 2 seconds */
#define RECORD_REARM_DELAY_SAMPLES (MLR_SAMPLE_RATE_HZ / 2u) /* 0.5 seconds */
#define FORCE_8X8_GRID_LAYOUT 0  /* for testing: force compact grid layout regardless of detected width */
#define CUT_PULSE_TRIG_SAMPLES (MLR_SAMPLE_RATE_HZ / 50u) /* 20 ms: PulseOut1 trigger width fired on output-enabled cut events (manual or pattern/recall playback) */
#define EMPTY_KEYBOARD_LINGER_US 3000000ull  /* 3 seconds */
#define RECALL_KEY_GATE_US      100000u
#define CV_ENV_PEAK            2047  /* CV2 envelope peak (matches CV full positive range) */
#define CV2_FLOOR_OFFSET       341   /* raw DAC subtract: -1 V at rest (assuming +6 V = +2047 raw) */
#define CV_ATTACK_MIN_SAMPLES  0u       /* instant attack at Y=0 */
#define CV_ATTACK_MAX_SAMPLES  MLR_SAMPLE_RATE_HZ          /* 1 s: attack length at Y=4095 */
#define CV_DECAY_MIN_SAMPLES   (MLR_SAMPLE_RATE_HZ / 100u) /* 10 ms: decay length at Y=0 */
#define CV_DECAY_MAX_SAMPLES   (MLR_SAMPLE_RATE_HZ * 3u)   /* 3 s: decay length at Y=4095 */
#define CV_NOTE_BASE_MIDI      48       /* C3: column 0 with X knob centered yields MIDI 48 */
#define CV_X_OFFSET_SEMITONES  24       /* ±24 semitones (~±2 V) at X knob extremes */
#define X_KNOB_LPF_SHIFT       9        /* one-pole IIR on Knob::X (sample-rate). tau≈21 ms */
#define DELETE_RESET_HOLD_SAMPLES (MLR_SAMPLE_RATE_HZ * 5u) /* 5 seconds */
/* Save the scene at most every 4 s, and only if the user changed something:
 * at worst 900 saves an hour (~111 h of nonstop changes to 100k erases). */
#define SETTINGS_AUTOSAVE_PERIOD_SAMPLES (MLR_SAMPLE_RATE_HZ * 4u)
#define CV_SPLICE_FULL_SCALE   1707     /* CV In counts at +5 V (+/-2048 ~ +/-6 V) */
#define CV_PAN_FULL_SCALE      1707     /* +/-5 V on CV In 1 = the full L-R width of pan */
#define LPF_TAP_SAMPLES        (MLR_SAMPLE_RATE_HZ * 3u / 10u)  /* reverse key: shorter = tap (toggle reverse) */
/* Bottom-row settings keys (clock, sync, monitor, ...): a press shorter
 * than this that changed nothing toggles the setting; longer only shows
 * its name and value. */
#define CLOCK_TAP_SAMPLES      (MLR_SAMPLE_RATE_HZ / 2u)
#define KNOB_PER_BPM           32    /* clock held: Knob Main travel per BPM (relative) */
#define SETTINGS_SHOW_SAMPLES  (MLR_SAMPLE_RATE_HZ * 3u)  /* a toggled setting's new value shows this long */
#define SETTING_PAGE_MS     1000u  /* settings text: each page stands this long */
#define CLOCK_PPQN             4u    /* Pulse Out 1 pulses per beat: 16ths, a sequencer step each */
#define CLOCK_BAR_PULSES       (4u * CLOCK_PPQN)  /* 4/4: synced takes are whole bars */
#define CLOCK_PULSE_SAMPLES    (MLR_SAMPLE_RATE_HZ / 100u)  /* 10 ms pulses (62.5 ms apart at 240 BPM) */
#define CLOCK_EXT_LOST_SAMPLES (MLR_SAMPLE_RATE_HZ * 2u)  /* external clock: no pulse for 2 s = stopped */

/* The record re-arm delay left (rec_start_lockout_samples_), as core 0 last
 * saw it, for the rig's rec_state. */
static volatile uint32_t rec_rearm_left;

#ifdef MLR_PERF_PROFILING
/* The take the rig's REC_START would record, as core 0 last saw it (each
 * control tick), for rec_state: bit 0 stereo (else mono), 1 / 2 In 1 / In 2
 * plugged, 3 stereo input mode, 4 a fresh take is held off (an overdub
 * session, the record limit latched), 5 a REC_START waits to start. */
static volatile uint8_t rig_take_info;
#endif

#ifdef MLR_PERF_PROFILING
/* Debugger test commands (profiling builds only). Written over OpenOCD while
 * the card runs: (op << 24) | (track << 16) | (arg << 8); core 0 runs it on a
 * control tick, clears it and bumps mlr_perf_cmd_ack. */
enum {
	PERF_CMD_PLAY      = 1,  /* track, arg = speed_shift + 3 (0..6), bit 7 = reverse */
	PERF_CMD_STOP      = 2,  /* track */
	PERF_CMD_REC_START = 3,  /* track: same path as a Pulse In 2 rising edge */
	PERF_CMD_REC_STOP  = 4,  /* same path as a Pulse In 2 falling edge */
	PERF_CMD_TOUCH     = 5,  /* mark a setting changed -> autosave within 4 s */
	PERF_CMD_SPLICE    = 6,  /* track = last-touched, arg = splice (0..255, Q8); 255 track = off */
	PERF_CMD_LOOP      = 7,  /* track, arg = (start col << 4) | end col; arg 0 = clear loop */
	PERF_CMD_COPY      = 8,  /* track = source, arg = destination mask (empty tracks only) */
	PERF_CMD_PAN       = 9,  /* track, arg = pan + MLR_PAN_STEPS (0..12) */
	PERF_CMD_PAN_CV    = 10, /* track, arg = 128 + offset in 1/10 steps (stands in for CV In 1) */
	PERF_CMD_LPF       = 11, /* track, arg = low-pass slot 0..4 */
	PERF_CMD_CV        = 12, /* track = CV input (0 = In 1, 1 = In 2); arg 0 = real jack,
	                          * 1..254 = held value (arg - 128) * 16, 255 = fast sweep */
	PERF_CMD_OVERDUB   = 13, /* track 0; arg bit 0 = Overdub mode, bits 1..3 = dub slot 0..4 */
	PERF_CMD_DEFAULTS  = 14, /* track 0: the rig's known state (perf_defaults); saved like a
	                          * setting change. Ignored (rec_busy) while recording or flushing */
};
static int perf_splice_override = -1;  /* Q16 splice standing in for CV In 2, -1 = use CV */
/* Fake CV In 1/2 for the stress test, through the real CV paths: PERF_CV_REAL =
 * the real jack, PERF_CV_SWEEP = a triangle that moves every control tick. */
#define PERF_CV_REAL  (-100000)
#define PERF_CV_SWEEP (-100001)
static int perf_cv_override[2] = { PERF_CV_REAL, PERF_CV_REAL };
static int perf_cv_sweep_phase[2] = { 0, 0 };
volatile uint32_t mlr_perf_cmd = 0;
volatile uint32_t mlr_perf_cmd_ack = 0;
volatile uint32_t mlr_perf_rec_busy = 0;  /* REC_START commands refused: busy (since boot) */

/* Test rig over USB (device mode, mext address 0xE), so the counters and
 * commands above need no debug probe. Runs on core 1 in monome_ws_task().
 *   E0          -> E0 n u32[n]  counters (layout version in word 0)
 *   E1          -> E1           reset the counters
 *   E2 u32      -> E2 u32       write mlr_perf_cmd; reply = mlr_perf_cmd_ack
 *   E3          ->              reboot into the USB bootloader
 *   E5          -> E5 n u32[n]  ProcessSample time histogram, 2 us buckets
 *   E6          -> E6 n u32[n]  UI section max us [8], then overruns [8]
 *   EE lo hi    -> EE 1 u32     stereo-engine CPU test (mlr_perf_stereo_bench)
 *   EF s a b c d -> EF n u32[n] flash characterization (flashchar.c); word 0 =
 *                               status (0 ok, 1 refused: chip not 16 MB, 2 bad
 *                               args, 3 timeout). s = 0 ID + SFDP, 1 erase
 *                               times (a kind 0/1/2 = 4/32/64 KB, b runs), 2
 *                               page program times (a pages), 3 erase suspend
 *                               (a kind, b suspends, c gap x100 us, d hold x20 us).
 *                               Blocks core 1 for up to seconds: stop playback. */
#define RIG_LAYOUT_VERSION 1u
#if MLR_ERASE_SUSPEND
#include "flash_sus.h"
#endif
static volatile uint32_t mlr_perf_c1_io_us, mlr_perf_c1_loop_us, mlr_perf_c1_iters,
                         mlr_perf_c1_io_max_us, mlr_perf_c1_min_us = 0xFFFFFFFFu, mlr_perf_c1_reset;
/* Core 1's stack (2 KB in SCRATCH_X, the profiler buffer below it): painted
 * at core 1's start, the untouched bytes at its bottom read back for the rig
 * (0xED), so an overflow shows before it corrupts anything. */
#ifndef MLR_SIM
#define CORE1_STACK_PAINT 0x5AFE57ACu
extern "C" uint32_t __StackOneBottom[];
static void core1_stack_paint(void)
{
	uint32_t sp;
	__asm volatile("mov %0, sp" : "=r"(sp));
	for (uint32_t *p = __StackOneBottom; p < (uint32_t *)(sp - 64u); p++) *p = CORE1_STACK_PAINT;
}
static uint32_t core1_stack_free(void)
{
	const uint32_t *p = __StackOneBottom;
	while (*p == CORE1_STACK_PAINT) p++;
	return 4u * (uint32_t)(p - __StackOneBottom);
}
#else
static void core1_stack_paint(void) {}
static uint32_t core1_stack_free(void) { return 0; }  /* (no core 1 stack on the host) */
#endif

static void rig_reply(uint8_t hdr, const uint32_t *w, uint8_t n)
{
	uint8_t buf[2 + 4 * 48];
	if (n > 48) n = 48;
	buf[0] = hdr;
	buf[1] = n;
	memcpy(&buf[2], w, 4u * n);
	monome_ws_device_write(buf, 2u + 4u * n);
}

/* Sampling profiler (rig EB starts a batch, EA k reads it): a top-priority
 * timer interrupt on core 0 records the interrupted PC every ~97 us, as
 * (pc - RAM base) / 4 in 16 bits (0xFFFF = outside RAM). The host maps the
 * samples to functions with the ELF symbol table (tools/rig/prof.py). */
#define PROF_SAMPLES 1024u
#define PROF_PERIOD_US 97u
/* In SCRATCH_X, beside core 1's stack (the main RAM is full in the perf
 * build since the page ring grew to 128 pages): 2 KB, 1024 samples. Not
 * initialised (memmap_mlr.ld .scratch_x_noinit): an initialised scratch
 * section carries its image in flash, 2 KB of zeros in the firmware
 * reserve; a chunk read before the first batch is whatever was there. */
static uint16_t __attribute__((section(".scratch_x_noinit.prof_buf"))) prof_buf[PROF_SAMPLES];
static volatile uint32_t prof_n = PROF_SAMPLES, prof_alarm[2] = { 0xFFFFFFFFu, 0xFFFFFFFFu };
static volatile bool prof_start_req;
static volatile uint32_t prof_req_core;  /* EB = core 0, EC = core 1 */

extern "C" void __not_in_flash_func(prof_record)(uint32_t pc)
{
	uint32_t a = prof_alarm[get_core_num()];
	timer_hw->intr = 1u << a;
	if (prof_n < PROF_SAMPLES) {
		uint32_t off = pc - 0x20000000u;
		prof_buf[prof_n++] = (off < 0x40000u) ? (uint16_t)(off >> 2) : 0xFFFFu;
		timer_hw->alarm[a] = timer_hw->timerawl + PROF_PERIOD_US;
	}
}

/* Exception frame on MSP: the interrupted PC is at +24. */
extern "C" void __attribute__((naked)) __not_in_flash_func(prof_isr)(void)
{
	__asm volatile(
		"mrs r0, msp\n"
		"ldr r0, [r0, #24]\n"
		"ldr r1, 1f\n"
		"bx r1\n"
		".align 2\n"
		"1: .word prof_record\n");
}

/* Called on each core (core 0 UI tick, core 1 loop): the requested core
 * sets its own alarm up once, then starts each batch. */
static void __not_in_flash_func(prof_service)()
{
	uint32_t core = get_core_num();
	if (!prof_start_req || prof_req_core != core) return;
	prof_start_req = false;
	if (prof_alarm[core] == 0xFFFFFFFFu) {
		int a = hardware_alarm_claim_unused(false);
		if (a < 0) return;
		prof_alarm[core] = (uint32_t)a;
		irq_set_exclusive_handler(TIMER_IRQ_0 + a, prof_isr);
		irq_set_priority(TIMER_IRQ_0 + a, 0);
		hw_set_bits(&timer_hw->inte, 1u << a);
		irq_set_enabled(TIMER_IRQ_0 + a, true);
	}
	prof_n = 0;
	timer_hw->alarm[prof_alarm[core]] = timer_hw->timerawl + PROF_PERIOD_US;
}

/* REC_START would take a fresh take of ch channels now: no flush runs, the
 * re-arm delay after the last one is over and the spare allows it once the
 * erase block in flight is done (mlr_take_soon: REC_START then waits for
 * that, up to ~0.3 s, and starts the take). */
static bool take_may_start(uint32_t ch)
{
	return !mlr_flushing && rec_rearm_left == 0 && mlr_take_soon(ch);
}

extern "C" uint32_t mlr_perf_stereo_bench(uint32_t mode);
extern "C" volatile uint32_t mlr_flash_verify_last[6];
extern "C" uint32_t mlr_flashchar(const uint8_t *msg, uint32_t *w);

/* Rig messages come in on core 1 with XIP on: the dispatcher stays in flash
 * (the work it calls is RAM code). */
extern "C" void __attribute__((section(".flashdata.rig"))) MLR_PERF_SMALL monome_ws_rig_message(const uint8_t *msg, uint8_t len)
{
	(void)len;
	switch (msg[0]) {
	case 0xE0: {
		/* The counters in reply order (a table: a word read per entry,
		 * not a load sequence each; the perf build is near the firmware
		 * reserve). */
		static const volatile uint32_t *const __attribute__((section(".flashdata.rig_e0"))) e0_head[] = {
			&mlr_perf_process_sample_count, &mlr_perf_process_sample_max_us,
			&mlr_perf_process_sample_overruns, &mlr_perf_process_sample_audio_max_us,
			&mlr_perf_process_sample_audio_overruns, &mlr_perf_process_sample_ui_max_us,
			&mlr_perf_process_sample_ui_overruns,
		};
		static const volatile uint32_t *const __attribute__((section(".flashdata.rig_e0"))) e0_tail[] = {
			&mlr_perf_page_ring_max, &mlr_perf_rec_page_drops, &mlr_perf_erase_holds,
			&mlr_perf_erase_forced, &mlr_perf_flash_erase_max_us, &mlr_perf_flash_program_max_us,
			&mlr_perf_refill_max_us, &mlr_perf_seek_max_us, &mlr_perf_overdub_passes,
			&mlr_perf_overdub_commits, &mlr_perf_overdub_junctions, &mlr_perf_overdub_starves,
			&mlr_perf_overdub_overflows, &mlr_perf_overdub_ring_max, &mlr_perf_grid_event_drops,
			&mlr_perf_cmd_ack, &mlr_flash_verify_retries, &mlr_flash_verify_failures,
			/* step 7: overdub passes into the spare, background erase */
			&mlr_perf_overdub_skips, &mlr_perf_overdub_erase_waits, &mlr_perf_overdub_lands,
			&mlr_perf_bg_erases, &mlr_perf_bg_fallbacks,
		};
		uint32_t w[48];
		uint8_t n = 0;
		w[n++] = RIG_LAYOUT_VERSION;
		w[n++] = MLR_SAMPLE_RATE_HZ;
		for (unsigned i = 0; i < sizeof e0_head / sizeof e0_head[0]; i++) w[n++] = *e0_head[i];
		for (int t = 0; t < MLR_NUM_TRACKS; t++) w[n++] = mlr_perf_pcm_underruns[t];
		for (int t = 0; t < MLR_NUM_TRACKS; t++) w[n++] = mlr_perf_pcm_ring_min[t];
		for (unsigned i = 0; i < sizeof e0_tail / sizeof e0_tail[0]; i++) w[n++] = *e0_tail[i];
#if MLR_ERASE_SUSPEND
		w[n++] = flash_sus_get_stats()->suspends;
		w[n++] = flash_sus_get_stats()->xip_off_max_us;
#else
		w[n++] = 0;
		w[n++] = 0;
#endif
		/* step 8: takes behind the erase. rec_state: bits 0-3 the track
		 * recording + 1 (0: none), 4 flushing, 5 spare erased, 6 / 7 a
		 * mono / stereo take may start (the flush done, its re-arm delay
		 * over: REC_START takes it, starting it once the erase block in
		 * flight is done), 8 the take REC_START records (bit 9) may start:
		 * the same test as REC_START's, 9-14 rig_take_info bits 0-5 (9
		 * that take is stereo, 10 / 11 In 1 / In 2 plugged, 12 stereo
		 * mode, 13 held off, 14 a REC_START waiting), 15 bits 8-14 are
		 * there, 16-31 takes started behind the spare's erase; rec_busy:
		 * REC_START commands refused (busy) */
		uint32_t ti = rig_take_info;
		w[n++] = (uint32_t)(mlr_rec_track + 1) | (mlr_flushing ? 0x10u : 0u) |
		         (mlr_spare_ready() ? 0x20u : 0u) | (take_may_start(1) ? 0x40u : 0u) |
		         (take_may_start(2) ? 0x80u : 0u) |
		         (mlr_rec_track < 0 && mlr_od_state == MLR_OD_IDLE && !(ti & 0x30u) &&
		          take_may_start((ti & 1u) + 1u) ? 0x100u : 0u) |
		         ((ti & 0x3Fu) << 9) | 0x8000u | (mlr_perf_takes_behind << 16);
		w[n++] = mlr_perf_rec_busy;
		rig_reply(0xE0, w, n);
	} break;
	case 0xE1:
		mlr_perf_reset_request = 1;
		mlr_perf_c1_reset = 1;
		rig_reply(0xE1, nullptr, 0);
		break;
	case 0xE2: {
		uint32_t cmd = (uint32_t)msg[1] | ((uint32_t)msg[2] << 8) |
		               ((uint32_t)msg[3] << 16) | ((uint32_t)msg[4] << 24);
		if (mlr_perf_cmd == 0) mlr_perf_cmd = cmd;
		uint32_t ack = mlr_perf_cmd_ack;
		rig_reply(0xE2, &ack, 1);
	} break;
	case 0xE3:
		reset_usb_boot(0, 0);
		break;
	case 0xE4: {  /* input low-pass cutoff in 100 Hz steps (0 = off); replies the cutoff */
		cc_set_input_lpf((uint32_t)msg[1] * 100u);
		uint32_t hz = cc_lpf_hz;
		rig_reply(0xE4, &hz, 1);
	} break;
	case 0xE5: {
		uint32_t w[MLR_PERF_HIST_BUCKETS];
		for (int i = 0; i < MLR_PERF_HIST_BUCKETS; i++) w[i] = mlr_perf_process_sample_hist[i];
		rig_reply(0xE5, w, MLR_PERF_HIST_BUCKETS);
	} break;
	case 0xE7: {  /* core-0 cycles: isr max, isr sum>>4, isr count, mix max, mix sum>>4, filt max,
	               * filt sum>>4, worker max, worker sum>>4, defer underruns, defer min level,
	               * CV PWM interrupt sum>>4 */
		uint32_t w[12] = { mlr_perf_isr_cyc_max, mlr_perf_isr_cyc_sum, mlr_perf_isr_count,
		                   mlr_perf_mix_cyc_max, mlr_perf_mix_cyc_sum,
		                   mlr_perf_filt_cyc_max, mlr_perf_filt_cyc_sum,
		                   mlr_perf_worker_cyc_max, mlr_perf_worker_cyc_sum,
		                   mlr_perf_defer_underruns, mlr_perf_defer_min_level,
		                   mlr_perf_pwm_cyc_sum >> 4 };
		rig_reply(0xE7, w, 12);
	} break;
	case 0xEB:  /* start a profiler batch: EB core 0, EC core 1 */
	case 0xEC:
		prof_req_core = (msg[0] == 0xEC) ? 1u : 0u;
		prof_start_req = true;
		rig_reply(msg[0], nullptr, 0);
		break;
	case 0xEA: {  /* profiler chunk k: 32 words = 64 samples; word 0 of chunk 0 is n */
		uint32_t w[33];
		uint32_t k = msg[1];
		w[0] = prof_n;
		memcpy(&w[1], &prof_buf[(k * 64u) % PROF_SAMPLES], 128);
		rig_reply(0xEA, w, 33);
	} break;
	case 0xE9: {  /* core 1: io_task us, loop us, iterations, io max us, io min us, seek underruns [6],
	               * seek waits [6] (frames), seek wait episodes, longest seek wait (frames, low 16 bits;
	               * high 16: wraps faded for a late preview, saturating), seek yields */
		uint32_t w[8 + 2 * MLR_NUM_TRACKS] = { mlr_perf_c1_io_us, mlr_perf_c1_loop_us, mlr_perf_c1_iters,
		                  mlr_perf_c1_io_max_us, mlr_perf_c1_min_us };
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			w[5 + t] = mlr_perf_seek_underruns[t];  /* ring dry with a seek pending */
			w[5 + MLR_NUM_TRACKS + t] = mlr_perf_seek_waits[t];  /* faded out, silent, for core 1 */
		}
		w[5 + 2 * MLR_NUM_TRACKS] = mlr_perf_seek_wait_episodes;
		w[6 + 2 * MLR_NUM_TRACKS] = (mlr_perf_seek_wait_max & 0xFFFFu) |
			((mlr_perf_wrap_fades < 0xFFFFu ? mlr_perf_wrap_fades : 0xFFFFu) << 16);
		w[7 + 2 * MLR_NUM_TRACKS] = mlr_perf_seek_yields;  /* a cut left for a refill due (serve_seeks) */
		rig_reply(0xE9, w, 8 + 2 * MLR_NUM_TRACKS);
	} break;
	case 0xED: {  /* TEMP underrun context: first ms after reset, core-1 activity [5], od state [4];
	               * record page drops: first ms, core-1 activity [5], at the first the erase in
	               * flight (len, slices, us running), bge_gap_us, od_e4_us; deadline slices */
		extern volatile uint32_t mlr_perf_ur_doing[5], mlr_perf_ur_od[4], mlr_perf_ur_first_ms;
		extern volatile uint32_t mlr_perf_drop_first_ms, mlr_perf_drop_doing[5], mlr_perf_drop_erase[5];
		extern volatile uint32_t mlr_perf_deadline_slices;
		uint32_t w[26];
		w[0] = mlr_perf_ur_first_ms;
		for (int i = 0; i < 5; i++) w[1 + i] = mlr_perf_ur_doing[i];
		for (int i = 0; i < 4; i++) w[6 + i] = mlr_perf_ur_od[i];
		w[10] = mlr_perf_drop_first_ms;
		for (int i = 0; i < 5; i++) w[11 + i] = mlr_perf_drop_doing[i];
		for (int i = 0; i < 5; i++) w[16 + i] = mlr_perf_drop_erase[i];
		w[21] = mlr_perf_deadline_slices;
#if MLR_ERASE_SUSPEND
		/* the background erase driver: erases that took past their drain
		 * timeout, chip errors, the longest finish call (a blocking wait) */
		w[22] = flash_sus_get_stats()->timeouts;
		w[23] = flash_sus_get_stats()->errors;
		w[24] = flash_sus_get_stats()->call_max_us[5];
#else
		w[22] = w[23] = w[24] = 0;
#endif
		w[25] = core1_stack_free();
		rig_reply(0xED, w, 26);
	} break;
	case 0xE8: {  /* ISR probes: max [8], then sum >> 4 [8] */
		uint32_t w[2 * MLR_PERF_PROBES];
		for (int i = 0; i < MLR_PERF_PROBES; i++) {
			w[i] = mlr_perf_probe_max[i];
			w[MLR_PERF_PROBES + i] = mlr_perf_probe_sum[i];
		}
		rig_reply(0xE8, w, 2 * MLR_PERF_PROBES);
	} break;
	case 0xEE: {  /* stereo-engine CPU test: mode lo, mode hi; replies cycles per frame x16 */
		uint32_t w = mlr_perf_stereo_bench((uint32_t)msg[1] | ((uint32_t)msg[2] << 8));
		rig_reply(0xEE, &w, 1);
	} break;
	case 0xEF: {  /* flash characterization (flashchar.c) */
		uint32_t w[40];
		uint32_t n;
		if (msg[1] == 0x80) {  /* last flash verify mismatch: off, diff, blank, extra, sum before, sum after */
			for (n = 0; n < 6; n++) w[n] = mlr_flash_verify_last[n];
		} else if (msg[1] == 0x81) {  /* per track: RAM length, flags, header magic, header frames, audio sum */
			n = 0;
			for (int t = 0; t < MLR_NUM_TRACKS; t++) {
				const uint8_t *base = (const uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + mlr_track_flash_offset(t));
				const mlr_track_header_t *h = (const mlr_track_header_t *)base;
				uint32_t sum = 0;
				for (int i = 0; i < 1024; i++) sum = (sum << 1 | sum >> 31) ^ base[MLR_HEADER_SIZE + 4096 + i];
				w[n++] = mlr_tracks[t].length_samples;
				w[n++] = (uint32_t)mlr_tracks[t].has_content | (uint32_t)mlr_tracks[t].playing << 1;
				w[n++] = h->magic;
				w[n++] = h->sample_count;
				w[n++] = sum;
			}
		} else {
			n = mlr_flashchar(msg, w);
		}
		rig_reply(0xEF, w, (uint8_t)n);
	} break;
	case 0xE6: {  /* UI section max us, then overruns */
		uint32_t w[2 * MLR_PERF_UI_SECTIONS];
		for (int i = 0; i < MLR_PERF_UI_SECTIONS; i++) {
			w[i] = mlr_perf_ui_section_max_us[i];
			w[MLR_PERF_UI_SECTIONS + i] = mlr_perf_ui_section_overruns[i];
		}
		rig_reply(0xE6, w, 2 * MLR_PERF_UI_SECTIONS);
	} break;
	}
}
#endif
#define DELETE_RESET_FLASH_PERIOD_SAMPLES (MLR_SAMPLE_RATE_HZ / 10u) /* 100 ms half-period */
#define DELETE_RESET_FLASH_SAMPLES (DELETE_RESET_FLASH_PERIOD_SAMPLES * 6u)  /* three quick flashes */
/* Monitor toggle (col 15 or DELETE + REC), shown on the REC key: same
 * window, 3 quick flashes = on, 1 long = off */
#define MONITOR_FLASH_SAMPLES      DELETE_RESET_FLASH_SAMPLES
/* Overdub refused (speed, reverse, loop, ...): the arm key flickers. */
#define REFUSE_FLASH_PERIOD_SAMPLES (MLR_SAMPLE_RATE_HZ / 20u)  /* 50 ms half-period */
#define REFUSE_FLASH_SAMPLES       (REFUSE_FLASH_PERIOD_SAMPLES * 8u)  /* four fast flickers */
#define EXTRA_GUIDE_ENABLED 0x80u
#define EXTRA_PATTERN_KEY_MASK 0x7Fu
#define EXTRA_PATTERN_KEY_NONE 0x70u

/* Monitor fade step per sample (Q8). 256/8 = 32 samples ≈ 1.3 ms fade. */
#define MLR_MON_FADE_STEP 8

/* Record pre-roll: the record path reads both inputs through this delay, so
 * every start keeps the 10 ms before it (the attack that crossed the
 * Direct-flow threshold). The monitor uses the live input. */
#define PREROLL_SAMPLES        (MLR_SAMPLE_RATE_HZ / 100u)  /* 10 ms = 240 */
/* Direct flow, empty armed track: start when a peak follower on the raw
 * source (pre Knob X) passes -50 dBFS. Q12 envelope, ~1.3 ms attack and
 * ~43 ms release (one-pole shifts at 24 kHz), and no start for 50 ms after
 * arming. */
#define MLR_AUTOREC_THRESHOLD  12    /* |x| of 2048 = -45 dBFS */
#define AUTOREC_ATTACK_SHIFT   5
#define AUTOREC_RELEASE_SHIFT  10
#define AUTOREC_HOLDOFF_SAMPLES (MLR_SAMPLE_RATE_HZ / 20u)  /* 50 ms */
/* Direct flow, 16-wide: both arm keys on a row with audio released within
 * this time (and no pan key pressed) record A+B instead of being pan mode. */
#define DIRECT_AB_TAP_US       300000u
/* Grid modes: every arm sets the track to A+B (both outputs, pan ignored),
 * whichever arm key. 0 = the 1.2.1 choice: col 0 = lane 1 (Out 1), col 1 =
 * lane 2 (Out 2), both keys = A+B, plug auto-detect on 8x8. */
#ifndef GRID_ARM_ALWAYS_AB
#define GRID_ARM_ALWAYS_AB     0
#endif
/* Grid modes: the input the monitor, the meter and the Direct-flow trigger
 * hear, by input mode (mlr_input_mode, fixed while the card runs). Stereo:
 * In 1 + In 2 summed (a take records them as L and R, or one of them for a
 * mono take: see begin_record); dual mono: the track's recorded_channel,
 * which the arm keys pick (In 1, In 2, or A+B = the sum). A mono take
 * records the track's recorded_channel in both modes. Gridless picks its
 * own source. */
static inline uint8_t __not_in_flash_func(grid_rec_source)(uint8_t ch)
{
	return (mlr_input_mode == MLR_INPUT_DUAL_MONO) ? ch : (uint8_t)MLR_CH_AB;
}
/* Boot: how long the card LEDs show the input mode. */
#define INPUT_MODE_SHOW_MS     1000u

/* A 12-bit input through Knob X (0..255), saturated to 12 bits. */
static inline int16_t __not_in_flash_func(gain12)(int in, uint16_t level)
{
	int32_t v = ((int32_t)in * (int32_t)level) >> 8;
	if (v > 2047) v = 2047;
	if (v < -2048) v = -2048;
	return (int16_t)v;
}

/* (record_source_in, the record source for a track's recorded_channel,
 * is in od_route.h, with the overdub's routing) */

/* ------------------------------------------------------------------ */
/* Pages                                                              */
/* ------------------------------------------------------------------ */
#define PAGE_REC  0
#define PAGE_CUT  1

enum class Mode {
	HostMLR,          /* USB host, grid connected directly */
	DeviceGridless,      /* USB device, nothing connected — gridless */
	DeviceMLR,        /* USB device, grid app connected via CDC */
	DeviceSampleMgr,  /* USB device, sample manager via CDC */
};

/* ------------------------------------------------------------------ */
/* Card                                                               */
/* ------------------------------------------------------------------ */

/* The last crash (mlr.c mlr_crash_reboot), latched at boot from the watchdog
 * scratch registers and cleared there. With MLR_CRASH_REPORT, Out 2 plays it
 * three times after boot instead of the mix: 8 bits of 640 Hz (marker), then
 * scratch[0..3], 32 bits each, LSB first (1000 Hz = 0, 1600 Hz = 1), then 8
 * bits of silence; 50 ms a bit, square waves (tools/rig/crash_decode.py). */
static uint32_t crash_rec_[4];
static bool crash_pending_ = false;

static void crash_latch()
{
	if ((watchdog_hw->scratch[0] & 0xFFFFFF00u) != MLR_CRASH_MAGIC) return;
	for (int i = 0; i < 4; i++) crash_rec_[i] = watchdog_hw->scratch[i];
	watchdog_hw->scratch[0] = 0;
#if MLR_CRASH_REPORT
	crash_pending_ = true;
#endif
}

static int16_t __not_in_flash_func(crash_report_out)(int16_t normal)
{
	if (!crash_pending_) return normal;
	static uint32_t n;
	const uint32_t bit_len = MLR_SAMPLE_RATE_HZ / 20u, frame = 8u + 128u + 8u;
	uint32_t slot = n / bit_len, ph = n % bit_len;
	if (slot >= 3u * frame) { crash_pending_ = false; return normal; }
	n++;
	slot %= frame;
	uint32_t period;
	if (slot < 8u) period = MLR_SAMPLE_RATE_HZ / 640u;
	else if (slot < 136u) period = ((crash_rec_[(slot - 8u) >> 5] >> ((slot - 8u) & 31u)) & 1u)
	                               ? MLR_SAMPLE_RATE_HZ / 1600u : MLR_SAMPLE_RATE_HZ / 1000u;
	else return 0;
	return (ph % period) < period / 2u ? 1200 : -1200;
}

class MLRCard : public ComputerCard
{
public:
	MLRCard()
	{
		crash_latch();
		sleep_ms(150);
		/* Switch held Down while the card powers up: swap the input mode
		 * (applied after mlr_init() loads the saved one). Read straight from
		 * the ADC: the audio callback that updates SwitchVal() isn't running
		 * yet. */
		bool boot_switch_down = boot_switch_held_down();
		EnableNormalisationProbe();
		cc_set_input_lpf(MLR_INPUT_LPF_HZ);

		/* ---- Determine mode from USB power state + protocol detection ---- */
		device_detect_result_t detect_result = {};

		USBPowerState_t power_state = USBPowerState();
		if (power_state != UFP) {
			/* Host mode — grid connected directly */
			mode_ = Mode::HostMLR;
		} else {
			/* Device mode — init TUD and detect protocol */
			board_init();
			tud_init(TUD_OPT_RHPORT);
			detect_result = device_mode_detect_protocol(2000);
			switch (detect_result.protocol) {
			case DEVICE_PROTO_SAMPLE_MGR:
				mode_ = Mode::DeviceSampleMgr;
				break;
			case DEVICE_PROTO_MEXT:
				mode_ = Mode::DeviceMLR;
				break;
			default:
				mode_ = Mode::DeviceGridless;
				break;
			}
		}

		/* ---- Mode-specific startup LED animation ---- */
		switch (mode_) {
		case Mode::HostMLR: {
			/* Host MLR: pairs sweep downward {0,1} → {2,3} → {4,5} */
			for (int step = 0; step < 6; step++) {
				int row = step % 3;
				int prev_row = (step + 2) % 3;
				LedOn(prev_row * 2, false);
				LedOn(prev_row * 2 + 1, false);
				LedOn(row * 2, true);
				LedOn(row * 2 + 1, true);
				sleep_ms(150);
			}
			for (int i = 0; i < 6; i++) LedOn(i, false);
		} break;
		case Mode::DeviceMLR: {
			/* Device MLR: forward chase {0, 1, 3, 5, 4, 2} */
			static const uint8_t chase_path[] = {0, 1, 3, 5, 4, 2};
			const int chase_len = sizeof(chase_path);
			for (int step = 0; step < 30; step++) {
				int prev = chase_path[(step + chase_len - 1) % chase_len];
				int curr = chase_path[step % chase_len];
				LedOn(prev, false);
				LedOn(curr, true);
				sleep_ms(50);
			}
			for (int i = 0; i < 6; i++) LedOn(i, false);
		} break;
		case Mode::DeviceGridless: {
			/* Gridless: single LED chase 0→5 and back */
			for (int rep = 0; rep < 2; rep++) {
				for (int i = 0; i < 6; i++) {
					for (int j = 0; j < 6; j++) LedOn(j, j == i);
					sleep_ms(60);
				}
				for (int i = 4; i >= 1; i--) {
					for (int j = 0; j < 6; j++) LedOn(j, j == i);
					sleep_ms(60);
				}
			}
			for (int i = 0; i < 6; i++) LedOn(i, false);
		} break;
		case Mode::DeviceSampleMgr: {
			/* Sample Manager: all LEDs pulse on then off */
			for (int b = 0; b < 4096; b += 256) {
				for (int i = 0; i < 6; i++) LedBrightness(i, (uint16_t)b);
				sleep_ms(30);
			}
			for (int b = 4095; b >= 0; b -= 256) {
				for (int i = 0; i < 6; i++) LedBrightness(i, (uint16_t)(b > 0 ? b : 0));
				sleep_ms(30);
			}
			for (int i = 0; i < 6; i++) LedOn(i, false);
		} break;
		}

		/* ---- Common init ---- */
		led_counter     = 0;
		pat_counter     = 0;
		pattern_clock_ms_ = 0;
		play_page       = PAGE_REC;
		rec_speed_accum = 0;
		rec_limit_latched = false;
		prev_rec_track  = -1;
		mlr_master_level_raw = (uint16_t)KnobVal(Knob::Main);
		main_knob_last_raw_ = (int)mlr_master_level_raw;
		main_knob_wrote_ = (int)mlr_master_level_raw;
		main_knob_job_ = KNOB_JOB_MASTER;
		main_knob_level_rows_ = 0;
		main_knob_attached_ = true;
		main_knob_master_ = (int)mlr_master_level_raw;

		s_mode_ = mode_;

		/* Tracks from earlier firmware: a no-op since the 6-bit codec (ADPCM
		 * tracks load as empty), kept as the hook for a future format upgrade. */
		/* a firmware for a bigger card than this one writes no tracks */
		mlr_flash_check_size();

		s_convert_card_ = this;
		mlr_convert_legacy_tracks(convert_progress);
		for (int i = 0; i < 6; i++) LedOn(i, false);
		s_convert_card_ = nullptr;

		mlr_init();
		autosave_master_ref_ = mlr_master_level_raw;

		/* ---- Input mode: swapped and saved when the switch was held Down at
		 * power-up, then shown on the card LEDs. The held switch reads Middle
		 * until it's let go (SwitchVal() below), so it never records, arms
		 * gridless record mode or sets the CV2 attack. The sample manager
		 * owns the scene: there the mode is left alone. ---- */
		boot_switch_hold_ = boot_switch_down;
		if (mode_ != Mode::DeviceSampleMgr) {
			if (boot_switch_down) {
				mlr_input_mode = (mlr_input_mode == MLR_INPUT_DUAL_MONO)
					? MLR_INPUT_STEREO : MLR_INPUT_DUAL_MONO;
				mlr_scene_save_start();  /* written by core 1 once it runs */
			}
			show_input_mode();
		}

		/* ---- Mode-specific subsystem init ---- */
		switch (mode_) {
		case Mode::HostMLR:
			mlr_pan_enabled = true;  /* grid modes: outputs follow per-track pan */
			monome_ws_init(MONOME_WS_TRANSPORT_HOST, 0);
			break;
		case Mode::DeviceMLR:
			mlr_pan_enabled = true;
			monome_ws_init(MONOME_WS_TRANSPORT_DEVICE, 0);
			monome_ws_connect(0);  /* CDC already connected during detection */
			if (detect_result.has_pending_byte) {
				monome_ws_rx_feed(&detect_result.first_byte, 1);
			}
			break;
		case Mode::DeviceGridless:
			/* No pan/filter controls here, but play the grid-set values back. */
			mlr_pan_enabled = true;
			gridless_scan_tracks();
			gl_active_track_ = 0;
			gridless_restart_all_tracks_from_zero();
			gl_prev_start_col_ = 0;
			knob_hard_takeover_arm(Knob::Main);
			knob_hard_takeover_arm(Knob::X);
			knob_hard_takeover_arm(Knob::Y);
			break;
		case Mode::DeviceSampleMgr:
			device_mode_init();
			if (detect_result.has_pending_byte) {
				device_mode_inject_byte(detect_result.first_byte);
			}
			break;
		}

		s_card_ = this;
		/* Device modes set USB up here, on core 0; its interrupt moves to
		 * core 1 (core1_entry), the core that writes flash, since TinyUSB's
		 * code stays in flash (memmap_mlr.ld). */
		if (mode_ != Mode::HostMLR)
			irq_set_enabled(USBCTRL_IRQ, false);
		multicore_launch_core1(core1_entry);
	}

	/* LED n = track n: finished tracks lit, the track being converted blinks. */
	static void __attribute__((section(".flashdata.convert_text"))) convert_progress(int track, uint32_t done, uint32_t total)
	{
		(void)total;
		MLRCard *card = s_convert_card_;
		if (!card) return;
		for (int i = 0; i < 6; i++)
			card->LedOn(i, i < track || (i == track && ((done >> 2) & 1u) == 0));
		if (s_mode_ != Mode::HostMLR)
			tud_task();  /* keep the USB device responsive in device modes */
	}

	static void service_grid_redraw_core1()
	{
		if (s_card_)
			s_card_->update_grid_slice();
	}

	static void service_panel_vu_leds_core1()
	{
		if (s_card_)
			s_card_->apply_panel_vu_leds();
	}

	static bool sample_mgr_wake_byte(uint8_t byte)
	{
		return byte == 'I' || byte == 'S' || byte == 'R' ||
		       byte == 'E' || byte == 'W' || byte == 'P' || byte == 'X' ||
		       byte == 'G' || byte == 'M' || byte == 'C' || byte == 'N' || byte == 'L';
	}

	static void run_sample_manager_until_disconnect(uint8_t first_byte, bool resume_gridless)
	{
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (mlr_tracks[t].playing) {
				mlr_tracks[t].playing = false;
				mlr_tracks[t].pcm.r = mlr_tracks[t].pcm.w;
			}
		}

		s_sample_mgr_active_ = true;
		__dmb();
		mlr_flash_quiesce();  /* the spare's background erase ends before the sample manager writes flash */

		device_mode_init();
		device_mode_inject_byte(first_byte);

		while (tud_cdc_n_connected(0)) {
			tud_task();
			device_mode_task();
		}

		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			mlr_rescan_track(t);

		if (resume_gridless)
			s_rescan_needed_ = true;

		s_sample_mgr_active_ = false;
		__dmb();
	}

	static void prepare_gridless_resume_from_sample_manager()
	{
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			mlr_rescan_track(t);

		s_rescan_needed_ = true;
		mlr_pan_enabled = true;  /* as at a gridless boot */
		if (s_card_)
			s_card_->mode_ = Mode::DeviceGridless;
		s_mode_ = Mode::DeviceGridless;
		s_sample_mgr_active_ = false;
		__dmb();
	}

	static void run_device_gridless_core1_loop()
	{
		device_mode_init();  /* pre-init so it's ready if needed */
		while (true) {
			tud_task();

			/* ---- Monitor CDC: if a sample-manager byte arrives, transition ---- */
			if (tud_cdc_n_connected(0) && tud_cdc_n_available(0) > 0) {
				uint8_t peek = 0;
				tud_cdc_n_read(0, &peek, 1);

				if (sample_mgr_wake_byte(peek)) {
					run_sample_manager_until_disconnect(peek, true);
				}
				/* else: unknown byte — ignore, stay in gridless mode */
			}

			mlr_io_task();
		}
	}

	/* Core 1: USB + I/O — mode-specific loop */
#ifdef MLR_PERF_PROFILING
	/* Core 1 load (rig E9): time in mlr_io_task against loop time. */
	static void core1_perf_io_task()
	{
		static uint32_t last = 0;
		prof_service();
		uint32_t t0 = time_us_32();
		mlr_io_task();
		uint32_t t1 = time_us_32();
		uint32_t d = t1 - t0;
		if (mlr_perf_c1_reset) {
			mlr_perf_c1_reset = 0;
			mlr_perf_c1_io_us = mlr_perf_c1_loop_us = mlr_perf_c1_iters = mlr_perf_c1_io_max_us = 0;
			mlr_perf_c1_min_us = 0xFFFFFFFFu;
			last = t1;
			return;
		}
		if (last) mlr_perf_c1_loop_us += t1 - last;
		last = t1;
		mlr_perf_c1_io_us += d;
		mlr_perf_c1_iters++;
		if (d > mlr_perf_c1_io_max_us) mlr_perf_c1_io_max_us = d;
		if (d < mlr_perf_c1_min_us) mlr_perf_c1_min_us = d;
	}
#endif

	static void MLR_CORE1_FLASH("core1_entry") core1_entry()
	{
#ifdef MLR_PERF_PROFILING
		core1_stack_paint();
#endif
#if CC_CV_PWM_IRQ_CORE1
		StartCVPWMIRQ();  /* CV sigma-delta: ~2 us per audio sample off core 0 */
#endif
		if (s_mode_ != Mode::HostMLR)
			irq_set_enabled(USBCTRL_IRQ, true);  /* set up on core 0, served here */
		switch (s_mode_) {
		case Mode::HostMLR: {
			board_init();
			/* the host role only: tusb_init() would bring up the device
			 * stack on the same controller too, and its IRQ handler panics
			 * on the host's interrupts (dcd_rp2040.c "Unhandled IRQ") */
			static const tusb_rhport_init_t host_init = { TUSB_ROLE_HOST, TUSB_SPEED_FULL };
			tusb_rhport_init(0, &host_init);
			while (true) {
				monome_ws_task();
				mlr_io_task();
				service_panel_vu_leds_core1();
				service_grid_redraw_core1();
			}
			break;
		}
		case Mode::DeviceMLR:
			/* board_init + tud_init already done in constructor */
			while (true) {
				tud_task();
				if (tud_cdc_n_connected(0) && tud_cdc_n_available(0) > 0) {
					uint8_t peek = 0;
					tud_cdc_n_read(0, &peek, 1);
					if (sample_mgr_wake_byte(peek)) {
						run_sample_manager_until_disconnect(peek, false);
					} else {
						monome_ws_rx_feed(&peek, 1);
					}
				}
				monome_ws_task();
#ifdef MLR_PERF_PROFILING
				core1_perf_io_task();
#else
				mlr_io_task();
#endif
				service_panel_vu_leds_core1();
				service_grid_redraw_core1();
			}
			break;
		case Mode::DeviceGridless:
			/* board_init + tud_init already done in constructor */
			run_device_gridless_core1_loop();
			break;
		case Mode::DeviceSampleMgr:
			/* board_init + tud_init already done in constructor */
			s_sample_mgr_active_ = true;
			__dmb();
			mlr_flash_quiesce();
			while (tud_cdc_n_connected(0)) {
				tud_task();
				device_mode_task();
			}
			prepare_gridless_resume_from_sample_manager();
			run_device_gridless_core1_loop();
			break;
		}
	}

	virtual void __not_in_flash("ProcessSample") ProcessSample() override
	{
#ifdef MLR_PERF_PROFILING
		mlr_perf_count_process_sample();
		bool perf_ui_tick = false;
		struct PerfProcessSampleScope {
			uint32_t start_us;
			bool *ui_tick;
			~PerfProcessSampleScope()
			{
				mlr_perf_note_process_sample_us(time_us_32() - start_us, *ui_tick);
			}
		} perf_process_sample_scope{time_us_32(), &perf_ui_tick};
#endif
		if (rec_start_lockout_samples_ > 0)
			rec_start_lockout_samples_--;
		rec_rearm_left = rec_start_lockout_samples_;
		/* The switch held Down at power-up counts once it's let go. */
		if (boot_switch_hold_ && ComputerCard::SwitchVal() != Switch::Down)
			boot_switch_hold_ = false;

		/* ---- Mode dispatch ---- */
		switch (mode_) {
		case Mode::DeviceGridless:
			if (s_sample_mgr_active_) {
				/* Sample manager owns flash — output silence */
				AudioOut1(0);
				return;
			}
			if (s_rescan_needed_) {
				/* Sample manager just disconnected — rescan tracks */
				s_rescan_needed_ = false;
				gridless_scan_tracks();
				if (gl_active_track_ < 0 || gl_active_track_ >= MLR_NUM_TRACKS)
					gl_active_track_ = 0;
				gridless_restart_all_tracks_from_zero();
				gl_prev_start_col_ = 0;
				knob_hard_takeover_arm(Knob::Main);
				knob_hard_takeover_arm(Knob::X);
				knob_hard_takeover_arm(Knob::Y);
			}
			{
				bool gridless_control_tick = gridless_process_sample();
#ifdef MLR_PERF_PROFILING
				perf_ui_tick = gridless_control_tick;
#else
				(void)gridless_control_tick;
#endif
			}
			return;
		case Mode::DeviceSampleMgr:
			/* Silence — sample manager owns flash exclusively */
			AudioOut1(0);
			return;
		case Mode::DeviceMLR:
			if (s_sample_mgr_active_) {
				AudioOut1(0);
				return;
			}
			break;
		case Mode::HostMLR:
			break;  /* fall through to MLR processing */
		}

		/* Smooth Knob::X once per sample. Gridful uses (input gain, CV1
		 * transpose, LED 2) all read x_knob_filtered_ rather than the raw
		 * ADC value, so dither at semitone/gain boundaries doesn't flicker. */
		x_knob_filtered_ += ((int32_t)KnobVal(Knob::X) - x_knob_filtered_) >> X_KNOB_LPF_SHIFT;
#ifdef MLR_PERF_DETAIL
		mlr_perf_probe(1);
#endif

		ui_ctrl_div_++;
		bool run_ui_control = false;
		if (ui_ctrl_div_ >= MAIN_CTRL_DIV) {
			ui_ctrl_div_ = 0;
			run_ui_control = true;
		}
		if (mlr_flushing && !mlr_copying) run_ui_control = false;
#ifdef MLR_PERF_PROFILING
		perf_ui_tick = run_ui_control;
		uint32_t perf_ui_section_start = 0;
		uint8_t perf_ui_section_probe = 0xFF;
		/* UI section profiling samples one rotating section per UI tick; full
		 * process_sample_ui counters measure the whole tick, including audio mix. */
		if (run_ui_control) {
			perf_ui_section_probe = perf_ui_section_probe_;
			perf_ui_section_probe_ = (uint8_t)((perf_ui_section_probe_ + 1u) & (MLR_PERF_UI_SECTIONS - 1u));
		}
#define PERF_UI_SECTION_START(section) do { \
	if (run_ui_control && perf_ui_section_probe == (section)) perf_ui_section_start = time_us_32(); \
} while (0)
#define PERF_UI_SECTION_END(section) do { \
	if (run_ui_control && perf_ui_section_probe == (section)) \
		mlr_perf_note_ui_section_us((section), time_us_32() - perf_ui_section_start); \
} while (0)
#else
#define PERF_UI_SECTION_START(section) do { (void)(section); } while (0)
#define PERF_UI_SECTION_END(section) do { (void)(section); } while (0)
#endif

		PERF_UI_SECTION_START(0);
		if (run_ui_control) {
			grid.poll(GRID_POLL_MAX_EVENTS);
			process_settings_hold();
			mlr_pattern_sync_bpm = sync_active() ? (uint8_t)clock_bpm_now() : 0;
			process_bottom_master_control();  /* settings keys and volume: also while a take is written */
			if (!mlr_flushing) {
				process_delete_reset_hold();
				process_extra_rows();
			}
			service_settings_autosave();
			service_cv_splice();
			service_cv_pan();
#ifdef MLR_PERF_PROFILING
			service_perf_cmd();
			prof_service();
#endif
		}
		PERF_UI_SECTION_END(0);

		/* ---- recording state machine: armed track + switch position ---- */
		PERF_UI_SECTION_START(1);
		int sw = SwitchVal();
		bool rec_modifier = (sw == Switch::Up || sw == Switch::Down);
		if (run_ui_control) {
			bool switch_down = (sw == Switch::Down);
			if (switch_down && !cv_attack_switch_down_prev_)
				knob_hard_takeover_arm(Knob::Y);
			cv_attack_switch_down_prev_ = switch_down;

			if (switch_down && rec_armed_track < 0 && mlr_rec_track < 0 &&
			    !rec_gated && !rec_pulse_gated_ &&
			    knob_hard_takeover_accept(Knob::Y, KnobVal(Knob::Y))) {
				set_cv2_attack_from_raw((uint16_t)KnobVal(Knob::Y));
			}
		}

		/* Pan mode needs nothing armed/recording and the switch in the middle. */
		if (pan_mode_track_ >= 0 && (rec_modifier || rec_armed_track >= 0 || mlr_rec_track >= 0))
			pan_mode_track_ = -1;

		if (mlr_flushing) {
			/* Disarm while a take is written, except a Direct arm on another
			 * track (a tap that stopped the take and armed the next lane):
			 * it keeps listening, and starts once the write is done. */
			bool keep_arm = mlr_rec_flow == MLR_REC_FLOW_DIRECT && !rec_modifier &&
			                rec_armed_track >= 0 && rec_armed_track != prev_rec_track;
			if (!keep_arm) {
				if (resume_after_arm_track_ == rec_armed_track)
					resume_after_arm_track_ = -1;
				rec_armed_track = -1;  /* disarm if flushing */
				direct_start_pending_ = false;
			}
			rec_gated = false;
			rec_pulse_gated_ = false;
			rec_auto_gated_ = false;
		}

		/* Stop gated recording if switch returns to middle */
		if (rec_gated && !rec_modifier && mlr_rec_track >= 0) {
			if (stop_take()) rec_speed_accum = 0;
			rec_gated = false;
		}

		/* Start recording if armed track exists and switch moves to rec position
		 * (busy while an overdub finishes its pass: tried again next sample) */
		if (rec_armed_track >= 0 && rec_modifier && mlr_rec_track < 0 && !mlr_flushing && take_ready(rec_armed_track) && !rec_limit_latched && rec_start_lockout_samples_ == 0) {
			int t = rec_armed_track;
			RecStart r = begin_record(t);
			if (r == REC_STARTED) {
				if (resume_after_arm_track_ == t)
					resume_after_arm_track_ = -1;
				rec_speed_accum = 0;
			} else if (r == REC_REFUSED) {
				rec_armed_track = -1;  /* overdub refused: the track carries on as is */
				direct_start_pending_ = false;
			}
		}
		/* Stop recording if switch returns to middle or armed track changes.
		 * Pulse-gated and Direct-flow takes have their own stop. */
		if (mlr_rec_track >= 0 && !rec_gated && !rec_pulse_gated_ && !rec_auto_gated_ &&
		    (!rec_modifier || rec_armed_track != mlr_rec_track)) {
			if (stop_take()) rec_speed_accum = 0;
			if (rec_armed_track >= 0 && rec_modifier && rec_armed_track != mlr_rec_track && !mlr_flushing && take_ready(rec_armed_track) && !rec_limit_latched && rec_start_lockout_samples_ == 0) {
				RecStart r = begin_record(rec_armed_track);
				if (r == REC_REFUSED) rec_armed_track = -1;
				else if (r == REC_STARTED) rec_speed_accum = 0;
			}
		}

		/* ---- stop armed track so recording starts from silence ----
		 * (not in Overdub mode: an overdub plays the track through the take) */
		if (run_ui_control && rec_armed_track >= 0 && !rec_gated &&
		    mlr_tracks[rec_armed_track].playing &&
		    !overdub_applies(rec_armed_track) && rec_armed_track != mlr_od_track) {
			resume_after_arm_track_ = rec_armed_track;
			mlr_stop_track(rec_armed_track);
		}

		/* ---- Pulse In handling (gridful mode) ----
		 * Pulse In 1: rising edge resets the playhead to loop_col_start
		 *   for every track that is currently playing AND has an active
		 *   loop. It always triggers the CV2 envelope. Loop stays active.
		 *   (Mirrors gridless Pulse In 1 = reset.)
		 * Pulse In 2: gate-style record for the armed track. Rising edge
		 *   starts recording (same gates as switch-driven start); falling
		 *   edge stops it. While pulse-gated, the switch-stop path is
		 *   bypassed (see !rec_pulse_gated_ guard above).
		 * Pulse Out 1/2 are intentionally left idle in gridful mode. */
		if (rec_pulse_gated_ && mlr_rec_track < 0) {
			/* Orphaned flag (rec ended via some other path) — clear. */
			rec_pulse_gated_ = false;
		}
		if (rec_auto_gated_ && mlr_rec_track < 0)
			rec_auto_gated_ = false;
		if (!clock_in_jack() && PulseIn1RisingEdge()) {  /* auto clock: Pulse In 1 is the clock */
			for (int t = 0; t < MLR_NUM_TRACKS; t++) {
				if (mlr_tracks[t].playing && mlr_tracks[t].loop_active) {
					mlr_cut(t, mlr_tracks[t].loop_col_start);
				}
			}
			trigger_cv2_envelope();
		}
		/* A rising edge while the take may not start yet (the spare's erase
		 * block in flight, a flush) waits: the take starts once it may
		 * while Pulse In 2 stays high. */
		if (!clock_in_jack() && PulseIn2RisingEdge()) pulse2_rec_wait_ = true;  /* auto clock: the reset */
		if (!PulseIn2() || clock_in_jack()) pulse2_rec_wait_ = false;
		if (pulse2_rec_wait_) {
			/* (a take recording on to its bar: the edge waits for it) */
			if (rec_armed_track < 0 || (mlr_rec_track >= 0 && !rec_stop_bar_pending_)) pulse2_rec_wait_ = false;
			if (rec_armed_track >= 0 && mlr_rec_track < 0 && !mlr_flushing && take_ready(rec_armed_track) &&
			    mlr_od_state == MLR_OD_IDLE &&
			    !rec_limit_latched && rec_start_lockout_samples_ == 0) {
				if (mlr_tracks[rec_armed_track].playing && !overdub_applies(rec_armed_track) &&
				    (!sync_active() || clock_bar_edge_)) {  /* sync: on the bar it starts on */
					resume_after_arm_track_ = rec_armed_track;
					mlr_stop_track(rec_armed_track);
				}
				RecStart r = begin_record(rec_armed_track);
				if (r == REC_STARTED) {
					pulse2_rec_wait_ = false;
					rec_speed_accum = 0;
					rec_pulse_gated_ = true;
				} else if (r == REC_REFUSED) {
					pulse2_rec_wait_ = false;
					rec_armed_track = -1;  /* overdub refused */
				}  /* busy (sync: waiting for the bar): tried again next sample */
			}
		}
		if (!clock_in_jack() && PulseIn2FallingEdge()) {
			if (rec_pulse_gated_ && mlr_rec_track >= 0) {
				if (stop_take()) rec_speed_accum = 0;
				rec_pulse_gated_ = false;
			}
		}

		/* ---- Group create/dissolve flash countdown ---- */
		if (group_flash_samples_remaining_ > 0) {
			group_flash_samples_remaining_--;
			if (group_flash_samples_remaining_ == 0)
				group_flash_mask_ = 0;
		}
		if (!mlr_flushing && copy_flash_samples_remaining_ > 0) {
			copy_flash_samples_remaining_--;
			if (copy_flash_samples_remaining_ == 0)
				copy_flash_mask_ = 0;
		}
		if (delete_reset_flash_samples_remaining_ > 0)
			delete_reset_flash_samples_remaining_--;
		if (monitor_flash_samples_remaining_ > 0)
			monitor_flash_samples_remaining_--;
		if (refuse_flash_samples_remaining_ > 0)
			refuse_flash_samples_remaining_--;
		/* The other-lane overdub lasts while its track is armed, recording or
		 * overdubbing. */
		if (lane_od_track_ >= 0 && rec_armed_track != lane_od_track_ &&
		    mlr_rec_track != lane_od_track_ && mlr_od_track != lane_od_track_)
			lane_od_track_ = -1;
		if (arm_snap_track_ >= 0 && rec_armed_track != arm_snap_track_)
			arm_snap_track_ = -1;  /* disarmed: nothing to restore */
		PERF_UI_SECTION_END(1);

		PERF_UI_SECTION_START(2);
		/* ---- speed-linked recording (capped at 1x) ---- */
		int audio_in1 = (int)AudioIn1();
		int audio_in2 = (int)AudioIn2();
		/* Default to the last-known monitor channel so a disarm during
		 * monitor fade-out doesn't flip dry_in between AudioIn1/AudioIn2
		 * in a single sample (which would click through the envelope). */
		uint8_t rec_ch = mon_ch_last_;
		int route_track = (mlr_rec_track >= 0) ? mlr_rec_track : rec_armed_track;
		if (route_track >= 0) rec_ch = mlr_tracks[route_track].recorded_channel;
		/* Stereo mode: In 1 + In 2 summed. Dual mono: the arm key's input
		 * (recorded_channel). */
		int16_t dry_in = record_source_in(grid_rec_source(rec_ch),
		                                  audio_in1, audio_in2);  /* live: monitor, meter, trigger */
		/* Pre-roll: both inputs go through the delay, so a source change at a
		 * start (tap, A+B key) never puts the old input in the lead-in. */
		uint32_t preroll_out = preroll_[preroll_pos_];
		preroll_[preroll_pos_] = (uint32_t)(uint16_t)audio_in1 | ((uint32_t)(uint16_t)audio_in2 << 16);
		if (++preroll_pos_ >= PREROLL_SAMPLES) preroll_pos_ = 0;
		uint16_t dry_level = (uint16_t)(x_knob_filtered_ >> 4);  /* 0–255, from LPF'd Knob::X */

		/* ---- Direct flow: start the armed track (switch in the middle) ----
		 * A tap on a track with audio sets direct_start_pending_; an empty
		 * track listens until its raw source (pre Knob X) passes the
		 * threshold. Same guards as the switch start. */
		if (rec_armed_track >= 0 && mlr_rec_track < 0 && !rec_modifier &&
		    mlr_rec_flow == MLR_REC_FLOW_DIRECT) {
			bool go = direct_start_pending_;
			if (!go && !mlr_tracks[rec_armed_track].has_content) {
				/* the inputs are DC-blocked (ComputerCard), so an offset
				 * never reads as level */
				int32_t x = (int32_t)(dry_in < 0 ? -dry_in : dry_in) << 12;
				int32_t e = autorec_env_q12_;
				if (x > e) e += (x - e) >> AUTOREC_ATTACK_SHIFT;
				else       e -= (e - x) >> AUTOREC_RELEASE_SHIFT;
				autorec_env_q12_ = e;
				if (autorec_holdoff_samples_ > 0)
					autorec_holdoff_samples_--;
				else if (e > (MLR_AUTOREC_THRESHOLD << 12))
					autorec_crossed_ = true;
				/* a crossing while the last take is still being written is
				 * kept, so the take starts as soon as it may */
				go = autorec_crossed_;
			}
			/* Direct starts skip the post-take re-arm lockout: the press
			 * or the input level is the intent, and waiting loses notes. */
			if (go && !mlr_flushing && take_ready(rec_armed_track) && !rec_limit_latched)
				start_direct_record(rec_armed_track);
		}

		if (mlr_rec_track >= 0 && mlr_rec_track == mlr_od_track) {
			/* Overdub: the mixer encodes this input against the stored sample
			 * it plays now, so it takes the live input (through the pre-roll it
			 * would land 10 ms late). Knob X and the A/B/A+B pick as recording.
			 * A stereo track takes In 1 into L and In 2 into R (stereo mode),
			 * or the one source into both (dual mono). */
			int16_t od_l, od_r;
			od_route(stereo_input(), mlr_tracks[mlr_od_track].channels, grid_rec_source(rec_ch),
			         audio_in1, audio_in2, dry_level, &od_l, &od_r);
			mlr_od_input = od_l;
			mlr_od_input_r = od_r;
		} else if (mlr_rec_track >= 0) {
			/* Recording captures the input scaled only by the input gain knob.
			 * The mixer slot is a playback control and is applied during
			 * playback (mlr_play_mix_dual_sum) and during monitoring
			 * (section 5 below); applying it here too would double-attenuate
			 * the audio on playback. The source is the pre-roll output: In 1
			 * and In 2 for a stereo take (L, R), the track's recorded_channel
			 * for a mono one. */
			int16_t pre1 = (int16_t)(preroll_out & 0xFFFFu), pre2 = (int16_t)(preroll_out >> 16);
			bool stereo_take = mlr_rec_channels() > 1u;
			int16_t rec_in = stereo_take ? pre1
			                             : record_source_in(mlr_tracks[mlr_rec_track].recorded_channel, pre1, pre2);
			/* gain applied at 16-bit scale, so a low Knob X keeps resolution */
			int32_t scaled = ((int32_t)rec_in * (int32_t)dry_level) >> 4;
			if (scaled > 32767) scaled = 32767;
			if (scaled < -32768) scaled = -32768;
			int32_t scaled_r = scaled;
			if (stereo_take) {
				scaled_r = ((int32_t)pre2 * (int32_t)dry_level) >> 4;
				if (scaled_r > 32767) scaled_r = 32767;
				if (scaled_r < -32768) scaled_r = -32768;
			}
			uint16_t spd = mlr_tracks[mlr_rec_track].speed_frac;
			if (spd > 256u) spd = 256u;
			rec_speed_accum += spd;
			while (rec_speed_accum >= 256) {
				rec_speed_accum -= 256;
				mlr_record_frame16((int16_t)scaled, (int16_t)scaled_r);
				if (mlr_get_rec_progress() >= mlr_max_frames(mlr_rec_channels())) {
					mlr_stop_record();
					rec_speed_accum = 0;
					rec_limit_latched = true;
					rec_armed_track = -1;  /* disarm when limit reached */
					rec_gated = false;
					rec_pulse_gated_ = false;
					rec_auto_gated_ = false;
					break;
				}
			}
		}
		PERF_UI_SECTION_END(2);

		/* ---- page navigation + pattern/recall buttons (row 0, always active) ---- */
		PERF_UI_SECTION_START(3);
		bool page_switched = false;
		if (run_ui_control && grid.keyDown() && grid.lastY() == 0) {
			int col = grid.lastX();
			bool alt_held = delete_action_held();
			int pcs = pat_col_start();
			if (col == 0 && alt_held) {
				/* DELETE + REC: input monitor on <-> off (also the bottom
				 * row's monitor key). No page switch. */
				toggle_setting(SK_MON);
				page_switched = true;  /* consume the key, like page navigation */
			}
			else if (col == 0) {
				bool leaving_cut = (play_page == PAGE_CUT);
				play_page = PAGE_REC;
				page_switched = true;
				if (leaving_cut) {
					/* Treat page navigation as releasing any held gated CUT voices,
					 * but do not record navigation side effects into patterns. */
					for (int t = 0; t < MLR_NUM_TRACKS; t++) {
						if (mlr_gate_mode[t]) {
							if (mlr_tracks[t].playing) {
								mlr_stop_track(t);
								if (mlr_tracks[t].loop_active)
									mlr_clear_loop(t);
							}
							release_gated_choke_pauses(t);
						}
					}
				}
			}
			else if (col >= pcs && col <= pcs + 3) {
				/* pattern buttons */
				int p = col - pcs;
				if (alt_held) {
					mlr_pattern_rec_stop(p);
					mlr_pattern_play_stop(p);
					mlr_pattern_clear(p);
					mlr_scene_save_start();
				} else if (mlr_patterns[p].state == MLR_PAT_RECORDING) {
					/* stop recording, immediately start looping */
					mlr_pattern_rec_stop(p);
					if (mlr_patterns[p].count > 0) {
						mlr_pattern_play_start(p);
						mlr_scene_save_start();
					}
				} else if (mlr_patterns[p].state == MLR_PAT_ARMED) {
					/* disarm */
					mlr_pattern_rec_stop(p);
				} else if (mlr_patterns[p].state == MLR_PAT_IDLE) {
					mlr_pattern_arm(p);
				} else if (mlr_patterns[p].state == MLR_PAT_PLAYING) {
					replay_gate_mask_ = 0;
					if (!live_gate_high_ && env_gate_high_)
						release_cv2_envelope();
					mlr_pattern_play_stop(p);
				} else if (mlr_patterns[p].state == MLR_PAT_STOPPED) {
					mlr_pattern_play_start(p);
				}
			} else if (!small_grid_ && col >= 9 && col <= 12) {
				/* recall/scene buttons (16-wide only) */
				int r = col - 9;
				if (alt_held) {
					mlr_recall_clear(r);
					mlr_scene_save_start();
				} else {
					bool finalized_other = false;
					for (int u = 0; u < MLR_NUM_RECALLS; u++) {
						if (u == r || !mlr_recalls[u].recording) continue;
						mlr_recall_rec_stop(u);
						if (mlr_recalls[u].has_data)
							finalized_other = true;
					}
					if (finalized_other)
						mlr_scene_save_start();

					if (mlr_recalls[r].recording) {
						mlr_recall_rec_stop(r);
						if (mlr_recalls[r].has_data)
							mlr_scene_save_start();
					} else if (mlr_recall_active == r) {
						/* pressing active scene: undo to pre-recall state */
						mlr_recall_undo_and_record();
						note_settings_changed();
					} else if (!mlr_recalls[r].has_data) {
						mlr_recall_arm(r);
					} else {
						/* has data: recall it */
						mlr_recall_exec_and_record(r);
						note_settings_changed();
					}
				}
			}
			else if (col == 1) {
				play_page = PAGE_CUT;
				page_switched = true;
			}
		}
		PERF_UI_SECTION_END(3);

		/* ---- page interaction (always active) ---- */
		PERF_UI_SECTION_START(4);
		if (run_ui_control && !mlr_flushing && !page_switched) {
			if (grid.keyDown() && grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS) {
				last_touched_track_ = grid.lastY() - 1;  /* CV rotation/pan target */
				/* Before this key's cut seeks, so the cut lands on the CV. */
				service_cv_splice();
				service_cv_pan();
			}
			if (play_page == PAGE_REC) {
				process_pan_gesture();   /* both arm keys held: pan mode on that row */
				process_lpf_hold();      /* reverse key: tap = reverse, hold = filter */
				process_balance_hold();  /* stereo, 16-wide: col 1 held = balance */
				process_gate_hold();  /* REC play/stop/gate/group-dissolve */
				if (!pan_gesture_consumed_)
					process_copy_gesture();  /* REC arm/channel copy/paste gesture */
			} else {
				pan_mode_track_ = -1;
				lpf_hold_mask_ = 0;  /* left the REC page mid-hold: no toggle */
				bal_hold_mask_ = 0;
			}
			if (mlr_flushing) {
				/* A copy gesture just committed; suppress any same-event
				 * column-0 record/gate handling while flash copy owns I/O. */
			} else if (play_page == PAGE_REC)
				process_page_rec();
			else
				process_page_cut();
		}
		PERF_UI_SECTION_END(4);

		/* ---- Cut-event-driven CV / pulse outputs ----
		 *   CV1     = chromatic note (S&H) + live X-knob offset
		 *   CV2     = ASR envelope, gated by output-enabled cut keys
		 *   Pulse1  = 20 ms trigger countdown, fires on output-enabled cut events
		 *   Pulse2  = gate, high while any output-enabled CUT-page track row is held
		 * CV1 / CV2 / Pulse1 / Pulse2 all mirror through pattern/recall playback
		 * via mlr_event_playback_hook. */

		/* Gate detection + CV1 refresh at UI-control rate (~3 kHz, 333 µs
		 * latency). Gate drives PulseOut2 and LED 5; CV1 only needs UI-tick
		 * rate since DAC holds the value between writes — saves the
		 * per-sample MIDIToDAC math. */
		if (run_ui_control) {
			bool new_live_gate = false;
			if (play_page == PAGE_CUT) {
				for (int t = 0; t < MLR_NUM_TRACKS; t++) {
					if (track_outputs_enabled(t) && grid.heldRowMask((uint8_t)(t + 1))) {
						new_live_gate = true;
						break;
					}
				}
			}
			if (!new_live_gate) {
				for (int t = 0; t < MLR_NUM_TRACKS; t++) {
					if (track_outputs_enabled(t) && mlr_gate_mode[t] && mlr_tracks[t].playing) {
						new_live_gate = true;
						break;
					}
				}
			}
			/* Held cut keys on bottom-half "extra" rows gate Pulse2 the
			 * same as held cut keys on (empty) top-half track rows.
			 * Page-agnostic: bottom-half is a free keyboard layer. */
			if (!new_live_gate && extra_rows_any_held())
				new_live_gate = true;
			live_gate_high_ = new_live_gate;
			bool new_gate = live_gate_high_ || replay_gate_mask_ != 0;
			if (!new_gate && env_gate_high_)
				release_cv2_envelope();
			gate_high_ = new_gate;

			int x_knob = (int)x_knob_filtered_;  /* 0..4095, LPF'd */
			int x_off  = ((x_knob - 2048) * CV_X_OFFSET_SEMITONES) / 2048;
			int note   = (int)cv_step_base_midi_ + x_off;
			if (note < 0)   note = 0;
			if (note > 127) note = 127;
			CVOut1MIDINote((uint8_t)note);
		}

		(void)update_cv2_envelope_output();

		if (cv_pulse1_remaining_ > 0) cv_pulse1_remaining_--;
		service_clock();  /* always running: sync works with the outputs off */
		if (mlr_clock_on) {  /* the clock outputs take both pulse outputs */
			PulseOut1(clock_p1_ > 0);
			PulseOut2(clock_p2_ > 0);
		} else {
			PulseOut1(cv_pulse1_remaining_ > 0);
			PulseOut2(gate_high_);
		}
		service_sync();
#ifdef MLR_PERF_PROFILING
		if (clock_bar_edge_ && rig_rec_pending_ >= 0) rig_rec_try();
#endif
		if (bar_wait_samples_) bar_wait_samples_--;

		/* ---- mix and output ---- */
#ifdef MLR_PERF_DETAIL
		mlr_perf_probe(2);
#endif
		PERF_UI_SECTION_START(5);
		service_main_knob();

		uint8_t master_level = (uint8_t)(mlr_master_level_raw >> 4);
		int16_t mix_r;
#ifdef MLR_PERF_DETAIL
		mlr_perf_probe(3);
#endif
		int16_t mix = mlr_play_mix_dual(&mix_r);
#ifdef MLR_PERF_DETAIL
		mlr_perf_probe(4);
#endif
		int32_t outL = (int32_t)mix;
		int32_t outR = (int32_t)mix_r;
		/* Monitor: Armed mode = while armed/recording/switch Up, routed like
		 * the track. Always mode adds a through (In 1 + In 2 summed, the A+B
		 * source, on both outputs) while nothing is armed or recording. A
		 * routing change fades out, swaps, then fades back in, so it never
		 * clicks. */
		uint8_t mon_mode = mlr_monitor_mode;
		bool mon_track_busy = (rec_armed_track >= 0 || mlr_rec_track >= 0);
		bool mon_want = dry_level > 0 && mon_mode != MLR_MON_OFF &&
		                (rec_armed_track >= 0 || sw == Switch::Up || mon_mode == MLR_MON_ALWAYS);
		bool mon_want_thru = (mon_mode == MLR_MON_ALWAYS) && !mon_track_busy;
		if (stereo_input()) {
			/* Stereo mode: the routing follows TAKES and the jacks only,
			 * never arming, a take or an overdub, so the monitor is never
			 * interrupted: TAKES MONO with both plugged sums In 1 + In 2
			 * to the centre (as its A+B takes); TAKES STEREO sends In 1
			 * to Out 1 and In 2 to Out 2; a single plugged input goes to
			 * both. At Knob X's level. Armed mode fades it in while armed
			 * / recording / switch Up; Always keeps it on. */
			bool want = dry_level > 0 && mon_mode != MLR_MON_OFF &&
			            (mon_mode == MLR_MON_ALWAYS || mon_track_busy || sw == Switch::Up);
			if (want) {
				uint16_t next = (uint16_t)(mon_fade_frac_ + MLR_MON_FADE_STEP);
				mon_fade_frac_ = (next > 256u) ? 256u : next;
			} else {
				mon_fade_frac_ = (mon_fade_frac_ <= MLR_MON_FADE_STEP) ? 0u : (uint16_t)(mon_fade_frac_ - MLR_MON_FADE_STEP);
			}
			if (mon_fade_frac_ > 0) {
				int32_t g = ((int32_t)dry_level * (int32_t)mon_fade_frac_) >> 8;
				bool a1 = Connected(Input::Audio1), a2 = Connected(Input::Audio2);
				int32_t l = audio_in1, r = audio_in2;
				if (a1 != a2) l = r = a1 ? audio_in1 : audio_in2;
				else if (mlr_take_mono == MLR_TAKE_MONO)
					l = r = record_source_in(MLR_CH_AB, audio_in1, audio_in2);
				outL += (l * g) >> 8;
				outR += (r * g) >> 8;
			}
		} else if (mon_want && mon_want_thru == mon_thru_) {
			/* Latch channel/volume while the monitor is active so the
			 * fade-out tail keeps using the right routing/gain after the
			 * armed track or switch state changes. */
			int mon_track = (mlr_rec_track >= 0) ? mlr_rec_track : rec_armed_track;
			if (mon_track >= 0) {
				mon_vol_last_ = mlr_tracks[mon_track].volume_frac;
				mon_ch_last_  = mlr_tracks[mon_track].recorded_channel;
				mon_gl_last_  = mlr_tracks[mon_track].pan_gl;
				mon_gr_last_  = mlr_tracks[mon_track].pan_gr;
				/* A stereo take (or overdub of a stereo track): In 1 / In 2 as
				 * L / R through the track's balance, centred while the track
				 * isn't stereo yet. */
				mon_stereo_last_ = monitor_stereo(mon_track);
				if (mon_stereo_last_ && mlr_tracks[mon_track].channels < 2)
					mon_gl_last_ = mon_gr_last_ = 32768u;
			}
			uint16_t next = (uint16_t)(mon_fade_frac_ + MLR_MON_FADE_STEP);
			mon_fade_frac_ = (next > 256u) ? 256u : next;
		} else if (mon_fade_frac_ > 0) {
			mon_fade_frac_ = (mon_fade_frac_ <= MLR_MON_FADE_STEP)
				? 0u
				: (uint16_t)(mon_fade_frac_ - MLR_MON_FADE_STEP);
		} else if (mon_want) {
			mon_thru_ = mon_want_thru;  /* faded out: take the new routing */
		}

		if (stereo_input()) {
			/* (mixed above) */
		} else if (mon_fade_frac_ > 0 && mon_thru_) {
			int32_t g = ((int32_t)dry_level * (int32_t)mon_fade_frac_) >> 8;
			int32_t thru = ((int32_t)record_source_in(MLR_CH_AB, audio_in1, audio_in2) * g) >> 8;
			outL += thru;
			outR += thru;
		} else if (mon_fade_frac_ > 0 && mon_stereo_last_) {
			int32_t l = ((int32_t)audio_in1 * (int32_t)dry_level) >> 8;
			int32_t r = ((int32_t)audio_in2 * (int32_t)dry_level) >> 8;
			l = (((l * (int32_t)mon_vol_last_) >> 8) * (int32_t)mon_fade_frac_) >> 8;
			r = (((r * (int32_t)mon_vol_last_) >> 8) * (int32_t)mon_fade_frac_) >> 8;
			if (mlr_pan_enabled) {
				outL += (l * (int32_t)mon_gl_last_) >> 15;
				outR += (r * (int32_t)mon_gr_last_) >> 15;
			} else {
				outL += l;
				outR += r;
			}
		} else if (mon_fade_frac_ > 0) {
			int32_t in_scaled = ((int32_t)dry_in * (int32_t)dry_level) >> 8;
			in_scaled = (in_scaled * (int32_t)mon_vol_last_) >> 8;
			in_scaled = (in_scaled * (int32_t)mon_fade_frac_) >> 8;
			if (mlr_pan_enabled) {
				/* same pan as the track's playback, so monitoring matches */
				outL += (in_scaled * (int32_t)mon_gl_last_) >> 15;
				outR += (in_scaled * (int32_t)mon_gr_last_) >> 15;
			} else if (mon_ch_last_ == MLR_CH_AB) {
				outL += in_scaled;
				outR += in_scaled;
			} else if (mon_ch_last_ == MLR_CH_B) {
				outR += in_scaled;
			} else {
				outL += in_scaled;
			}
		}
		outL = (outL * (int32_t)master_level) >> 8;
		outR = (outR * (int32_t)master_level) >> 8;
		if (outL >  2047) outL =  2047;
		if (outL < -2048) outL = -2048;
		if (outR >  2047) outR =  2047;
		if (outR < -2048) outR = -2048;
		AudioOut1((int16_t)outL);
		AudioOut2(crash_report_out((int16_t)outR));
		PERF_UI_SECTION_END(5);
#ifdef MLR_PERF_DETAIL
		mlr_perf_probe(5);
#endif

		/* ---- tick pattern playback (~1 ms resolution) ---- */
		PERF_UI_SECTION_START(6);
		if (!mlr_flushing || mlr_copying) {
			mlr_recall_task();
			mlr_recall_check_active_match();
			pat_counter++;
			if (pat_counter >= PAT_TICK_INTERVAL) {
				pat_counter = 0;
				pattern_clock_ms_++;
				mlr_clock_set_ms(pattern_clock_ms_);
				mlr_pattern_tick(pattern_clock_ms_);
			}
		}
		PERF_UI_SECTION_END(6);

		/* ---- update LEDs (sub-sampled) ---- */
		PERF_UI_SECTION_START(7);
		if (!mlr_flushing || mlr_copying) {
			led_counter++;
			if (led_counter >= LED_UPDATE_INTERVAL) {
				led_counter = 0;
				rec_blink = (rec_blink + 1) & 15;
				gate_pulse++;

				/* Panel LED layout:
				 *   LED 0 = input  level     LED 1 = output level
				 *   LED 2 = CV1    level     LED 3 = CV2    level
				 *   LED 4 = Pulse1 trigger   LED 5 = Pulse2 gate
				 * LEDs 0/1: just |sample| at this LED tick, scaled to brightness.
				 * Single-sample snapshot — simple and cheap; the LED's slow refresh
				 * naturally averages out per-tick variation. */
				{
					int32_t in_abs = dry_in < 0 ? -dry_in : dry_in;
					uint32_t v = (uint32_t)in_abs << 1;
					if (v > 4095u) v = 4095u;
					panel_vu_led_[0] = (uint16_t)v;
				}
				{
					int32_t l = outL < 0 ? -outL : outL;
					int32_t r = outR < 0 ? -outR : outR;
					int32_t out_abs = (l > r) ? l : r;
					uint32_t v = (uint32_t)out_abs << 1;
					if (v > 4095u) v = 4095u;
					panel_vu_led_[1] = (uint16_t)v;
				}
				{
					/* CV1 brightness tracks the live note (with X-knob offset)
					 * so the LED moves as you transpose, not just on cuts. */
					int x_knob = (int)x_knob_filtered_;
					int x_off  = ((x_knob - 2048) * CV_X_OFFSET_SEMITONES) / 2048;
					int note   = (int)cv_step_base_midi_ + x_off;
					if (note < 0)   note = 0;
					if (note > 127) note = 127;
					panel_vu_led_[2] = (uint16_t)((note * 4095) / 127);
				}
				{
					int32_t v = env_val_q16_ >> 15;  /* 0..(CV_ENV_PEAK<<1) ~= 0..4094 */
					if (v < 0)    v = 0;
					if (v > 4095) v = 4095;
					panel_vu_led_[3] = (uint16_t)v;
				}
				panel_vu_led_[4] = pulse1_led_latch_ ? 4095u : 0u;
				pulse1_led_latch_ = false;
				panel_vu_led_[5] = (mlr_clock_on ? clock_led2_latch_ : gate_high_) ? 4095u : 0u;
				clock_led2_latch_ = false;
				__dmb();
				panel_vu_led_pending_ = true;

				/* Track grid size after ready; some controllers answer size late. */
				if (grid.ready()) {
#if FORCE_8X8_GRID_LAYOUT
					bool detected_small_grid = true;
#else
					bool detected_small_grid = (grid.cols() <= 8);
#endif
					if (!grid_size_latched_ || small_grid_ != detected_small_grid) {
						small_grid_ = detected_small_grid;
						grid_size_latched_ = true;
						grid_redraw_phase_ = -1;
					}
				}

				if (grid_redraw_phase_ < 0) {
					grid_render_rec_pos_ = (sw == Switch::Up || sw == Switch::Down);
					grid_render_delete_held_ = delete_held();
					grid_render_delete_action_held_ = delete_action_held();
					grid_redraw_page_ = play_page;
					grid_redraw_flushing_ = (mlr_flushing && mlr_copying);
					__dmb();
					grid_redraw_phase_ = 0;
				}
			}
		}
		PERF_UI_SECTION_END(7);
#undef PERF_UI_SECTION_START
#undef PERF_UI_SECTION_END

		/* ---- detect flush completion: stop gated tracks from auto-playing ---- */
		if (was_flushing_ && !mlr_flushing && prev_rec_track >= 0) {
			if (mlr_gate_mode[prev_rec_track] && mlr_tracks[prev_rec_track].playing) {
				mlr_stop_track(prev_rec_track);
			}
			rec_start_lockout_samples_ = rec_rearm_left = RECORD_REARM_DELAY_SAMPLES;
		}
		was_flushing_ = mlr_flushing;

		if (mlr_rec_track >= 0) prev_rec_track = mlr_rec_track;
	}

	/* The switch as the UI sees it. Held Down since power-up (the input-mode
	 * swap), it reads Middle until it's let go, so the held switch is never
	 * a record gesture in any mode. Hides ComputerCard::SwitchVal(). */
	Switch __not_in_flash_func(SwitchVal)()
	{
		Switch sw = ComputerCard::SwitchVal();
		return (boot_switch_hold_ && sw == Switch::Down) ? Switch::Middle : sw;
	}

private:
	/** Read the switch position directly via ADC (safe before Run()/ISR).
	 *  The switch is on the analog mux at position 3 (MX_A=1, MX_B=1),
	 *  read through MUX_IO_1 (ADC input 2, GPIO 28). */
	static Switch read_switch_direct()
	{
		/* Set mux to position 3: A=1, B=1 */
		gpio_put(24, true);   /* MX_A */
		gpio_put(25, true);   /* MX_B */
		sleep_ms(2);          /* settle time for mux + RC filter */

		/* Do a single blocking ADC read on channel 2 (GPIO 28 = MUX_IO_1) */
		adc_select_input(2);
		uint16_t raw = adc_read();  /* 12-bit: 0–4095 */

		return static_cast<Switch>((raw > 1000) + (raw > 3000));
	}

	/* Power-up: is the switch held Down? Four reads must all agree; the mux
	 * and ADC are left as the audio callback expects them (state 0). */
	static bool boot_switch_held_down()
	{
		bool down = true;
		for (int i = 0; i < 4 && down; i++)
			down = (read_switch_direct() == Switch::Down);
		gpio_put(24, false);  /* MX_A */
		gpio_put(25, false);  /* MX_B */
		adc_select_input(0);
		return down;
	}

	/* Boot: the input mode on the card LEDs for INPUT_MODE_SHOW_MS. Stereo =
	 * all six lit; dual mono = the left column (In 1 side) and the right
	 * column (In 2 side) take turns. Device modes keep USB served. */
	void show_input_mode()
	{
		bool dual = (mlr_input_mode == MLR_INPUT_DUAL_MONO);
		const uint32_t step_ms = 125;
		for (uint32_t ms = 0; ms < INPUT_MODE_SHOW_MS; ms++) {
			if (ms % step_ms == 0) {
				bool right = ((ms / step_ms) & 1u) != 0;
				for (int i = 0; i < 6; i++)
					LedOn(i, dual ? (((i & 1) != 0) == right) : true);
			}
			if (mode_ != Mode::HostMLR) tud_task();
			sleep_ms(1);
		}
		for (int i = 0; i < 6; i++) LedOn(i, false);
	}

	MonomeGrid grid;
	uint32_t   led_counter;
	uint32_t   pat_counter;
	uint32_t   pattern_clock_ms_ = 0;
	uint8_t    ui_ctrl_div_ = 0;
	int        play_page;
	Mode       mode_;
	uint16_t   rec_speed_accum;
	bool       rec_limit_latched;
	int        prev_rec_track = -1;  /* last track that was recording */
	uint8_t    rec_blink = 0;        /* blink counter for record indicator */
	int        rec_armed_track = -1; /* armed track for recording (-1 = none) */
	int        resume_after_arm_track_ = -1; /* track auto-stopped due to arm; resume on disarm */
	bool       rec_gated = false;    /* true during press-to-record (gated) */
	bool       rec_pulse_gated_ = false; /* true while recording was started by Pulse In 1 rising edge */
	bool       rec_auto_gated_ = false;  /* true while a Direct-flow take runs (tap or input level):
	                                      * the switch doesn't stop it, an arm key does */
	bool       direct_start_pending_ = false;  /* Direct flow: start the armed track as soon as allowed */
	int32_t    autorec_env_q12_ = 0;          /* Direct flow listening: peak follower, Q12 */
	uint16_t   autorec_holdoff_samples_ = 0;  /* ...no start until this runs out after arming */
	bool       autorec_crossed_ = false;      /* ...passed the threshold, start when allowed */
	uint16_t   preroll_pos_ = 0;
	/* Record pre-roll: In 1 (low) | In 2 (high), int16 each. Static, so the
	 * card object (on main's stack) doesn't grow by 960 B. */
	inline static uint32_t preroll_[PREROLL_SAMPLES] = {};
	uint32_t   rec_auto_stop_samples_ = MLR_MAX_SAMPLES; /* overwrite records stop at previous length */
	/* Knob Main pickup (service_main_knob) */
	int        main_knob_last_raw_ = -1;   /* knob reading last tick */
	int        main_knob_wrote_ = -1;      /* the value as last seen or set, knob scale */
	int8_t     main_knob_side_ = 0;        /* detached: which side of the value the knob is on */
	bool       main_knob_attached_ = false;
	int32_t    tempo_knob_acc_ = 0;      /* tempo job: knob travel not yet a whole BPM */
	uint8_t    main_knob_job_ = 0;         /* KNOB_JOB_*: master, held rows' cutoff or level */
	bool       main_knob_hold_wrote_ = false;  /* the knob set something during this hold */
	uint8_t    main_knob_level_rows_ = 0;  /* rows whose level the knob set in this balance hold */
	int        main_knob_master_ = -1;     /* the master level the knob last set */
	uint32_t   main_knob_hot_ = 0;         /* samples since the knob last set the volume, counting down */
	uint32_t   rec_start_lockout_samples_ = 0;
	bool       cv_attack_switch_down_prev_ = false;
	bool       was_flushing_ = false; /* edge detect for flush completion */
	uint32_t   play_col_hold_time[MLR_NUM_TRACKS] = {};  /* sample counter for play-col hold */
	bool       play_col_armed[MLR_NUM_TRACKS] = {};  /* true while play-col is held */
	uint8_t    armed_mask_ = 0;                       /* bit t set iff play_col_armed[t] */
	bool       gate_entered[MLR_NUM_TRACKS] = {}; /* true once hold crossed threshold */
	bool       small_grid_ = false;  /* true when connected grid is 8x8 or smaller */
	volatile bool boot_switch_hold_ = false;  /* switch held Down since power-up: reads Middle */
	bool       grid_size_latched_ = false;  /* true once grid size has been detected */
	volatile int8_t grid_redraw_phase_ = -1;  /* core 1 slices one grid redraw outside ProcessSample */
	uint8_t    cv_pan_rr_ = 0;                   /* CV In 1: next target track to update */
	volatile int    grid_redraw_page_ = PAGE_REC;
	volatile bool   grid_redraw_flushing_ = false;
	volatile bool   grid_render_rec_pos_ = false;
	volatile bool   grid_render_delete_held_ = false;
	volatile bool   grid_render_delete_action_held_ = false;
	volatile uint16_t panel_vu_led_[6] = {};
	volatile bool   panel_vu_led_pending_ = false;
	uint16_t   gate_pulse = 0;       /* free-running counter for gate LED pulse */
#ifdef MLR_PERF_PROFILING
	uint8_t    perf_ui_section_probe_ = 0;
#endif

	/* Track-group gesture and visual-feedback state. */
	uint8_t    group_gesture_mask_ = 0;           /* tracks participating in current multi-hold gesture */
	bool       group_gesture_committed_ = false;  /* true after first release in a multi-hold gesture */
	uint8_t    group_flash_mask_ = 0;             /* tracks whose play LED is currently flashing */
	uint32_t   group_flash_samples_remaining_ = 0;  /* countdown for confirmation blink */
	uint16_t   group_flash_period_ = GROUP_FLASH_CREATE_PERIOD;  /* current blink half-period */
	int        copy_source_track_ = -1;           /* source for arm/channel copy gesture */
	int        copy_source_column_ = 0;           /* arm/channel column where source press began */
	uint8_t    copy_participant_mask_ = 0;        /* arm/channel keys suppressed by copy gesture */
	uint8_t    copy_target_mask_ = 0;             /* empty tracks selected as copy destinations */
	bool       copy_gesture_committed_ = false;
	bool       copy_gesture_touched_other_ = false;
	bool       copy_arm_suppress_event_ = false;
	uint8_t    copy_flash_mask_ = 0;              /* tracks whose record/copy LED is flashing */
	uint32_t   copy_flash_samples_remaining_ = 0;
	uint16_t   copy_flash_period_ = COPY_FLASH_PERIOD;
	uint8_t    gated_choke_pause_mask_[MLR_NUM_TRACKS] = {};  /* tracks paused while gated keys are held */
	bool       cut_loop_pending_[MLR_NUM_TRACKS] = {};  /* non-gated CUT loop commits on first release */
	int        cut_loop_pending_start_[MLR_NUM_TRACKS] = {};
	int        cut_loop_pending_end_[MLR_NUM_TRACKS] = {};
	uint64_t   empty_keyboard_linger_until_us_[MLR_NUM_TRACKS] = {};
	uint8_t    empty_keyboard_linger_col_[MLR_NUM_TRACKS] = {};
	uint8_t    empty_pattern_key_col_[MLR_NUM_TRACKS] = {};
	bool       empty_pattern_key_active_[MLR_NUM_TRACKS] = {};
	uint32_t   empty_pattern_key_until_us_[MLR_NUM_TRACKS] = {};
	/* Bottom-half rows on a 16-row grid: free-running keyboard overlay,
	 * without any associated track, audio playback, or pattern recording. */
	uint8_t    extra_keyboard_state_ = (EXTRA_GUIDE_ENABLED | EXTRA_PATTERN_KEY_NONE);
	/* Cut-event-driven CV / pulse outputs (fire on manual cuts and on
	 * pattern/recall playback via mlr_event_playback_hook). */
	uint32_t   cv_pulse1_remaining_ = 0;   /* PulseOut1 trigger countdown (samples) */
	bool       pulse1_led_latch_ = false;  /* latch PulseOut1 events for LED visibility (cleared each LED frame) */
	int8_t     cv_step_base_midi_ = CV_NOTE_BASE_MIDI;  /* CV1 S&H base note from last cut col */
	int32_t    x_knob_filtered_ = 2048;    /* one-pole LPF of Knob::X (sample-rate) to suppress
	                                          ADC dither flicker at semitone/gain boundaries */
	/* CV2 envelope: attack to peak, sustain while gated, then linear release
	 * to 0. env_val_q16_ holds the value in Q16. Segment steps are latched
	 * so knob changes do not disturb an in-flight segment. */
	static constexpr uint8_t ENV_IDLE = 0;
	static constexpr uint8_t ENV_ATTACK = 1;
	static constexpr uint8_t ENV_SUSTAIN = 2;
	static constexpr uint8_t ENV_RELEASE = 3;
	uint8_t    env_stage_ = ENV_IDLE;
	int32_t    env_val_q16_ = 0;           /* 0 .. CV_ENV_PEAK << 16 */
	int32_t    env_attack_step_q16_ = 0;   /* per-sample add, Q16 */
	int32_t    env_release_step_q16_ = 0;  /* per-sample subtract, Q16 */
	uint32_t   cv_attack_samples_ = CV_ATTACK_MIN_SAMPLES;
	bool       env_gate_high_ = false;
	uint32_t   gl_turing_rng_state_ = 0x6D2B79F5u;
	/* PulseOut2 / LED 5 gate: high while any output-enabled CUT-page track
	 * row key is held (independent of envelope state — useful for VCA gates / mutes). */
	bool       gate_high_ = false;
	bool       live_gate_high_ = false;
	uint8_t    replay_gate_mask_ = 0;
	uint32_t   delete_reset_hold_samples_ = 0;    /* continuous DELETE hold duration */
	uint32_t   settings_autosave_elapsed_ = 0;    /* samples since the last autosave check */
	int        last_touched_track_ = -1;          /* last track row pressed on CUT/REC (-1 = none) */
	bool       settings_dirty_ = false;           /* user changed a saved setting */
	uint16_t   autosave_master_ref_ = 0;          /* master level at the last user move */
	uint32_t   delete_reset_flash_samples_remaining_ = 0;  /* confirmation flash countdown */
	bool       delete_reset_fired_ = false;       /* require DELETE release before another reset */
	uint32_t   monitor_flash_samples_remaining_ = 0;  /* REC key monitor on/off confirmation */
	int        refuse_flash_track_ = -1;              /* overdub refused: flicker this arm key */
	int        lane_od_track_ = -1;                   /* Replace mode: armed with the other lane's key (overdubs) */
	int8_t     arm_snap_track_ = -1;                  /* the track as it was before its arm key (a refused */
	uint8_t    arm_snap_ch_ = 0;                      /* overdub restores it): lane, lane pan pending, */
	bool       arm_snap_lane_pan_ = false;            /* user-chosen lane, and whether the arm key */
	bool       arm_snap_user_chosen_ = false;         /* rewrote the header */
	bool       arm_snap_persist_ = false;
	uint32_t   refuse_flash_samples_remaining_ = 0;
	uint16_t   mon_fade_frac_ = 0;   /* monitor fade-in envelope, 0..256 */
	uint16_t   mon_vol_last_  = 256; /* last-known armed/rec track volume_frac */
	uint8_t    mon_ch_last_   = GRID_ARM_ALWAYS_AB ? MLR_CH_AB : 0;   /* last-known armed/rec track recorded_channel */
	uint16_t   mon_gl_last_   = 32768u, mon_gr_last_ = 0;  /* ...and its pan gains */
	bool       mon_stereo_last_ = false; /* ...and whether it monitors In 1 / In 2 as L / R */
	int8_t     arm_plan_track_ = -1;     /* stereo mode: track whose take arm_plan_ch_ describes */
	bool       pulse2_rec_wait_ = false; /* a Pulse In 2 rising edge waits for the take to be allowed */
#ifdef MLR_PERF_PROFILING
	int8_t     rig_rec_pending_ = -1;    /* the rig's REC_START waiting to start (rig_rec_service) */
#endif
	uint8_t    arm_plan_ch_    = 2;      /* ...its channels, decided when it was armed */
	uint8_t    arm_plan_src_   = MLR_CH_A; /* ...and a mono take's input */
	bool       mon_thru_      = false; /* monitor routing: In 1 + In 2 on both outputs (Always, nothing armed) */
	volatile int8_t pan_mode_track_ = -1; /* REC page pan mode (both arm keys held), -1 = off */
	volatile uint8_t lpf_hold_mask_ = 0;   /* REC page: reverse keys held -> those rows show/set the low-pass */
	uint8_t    lpf_edited_mask_ = 0;       /* a cutoff key was pressed during that row's hold */
	volatile uint8_t bal_hold_mask_ = 0;   /* REC page, stereo 16-wide: balance keys (col 1) held */
	uint32_t   lpf_hold_samples_[MLR_NUM_TRACKS] = {};  /* how long each reverse key has been held */
	volatile bool clock_hold_ = false;   /* the clock key (bottom row, last col) is held */
	volatile uint8_t  set_hold_key_ = 0;     /* SK_*: the settings key held (bottom row; read by core 1) */
	bool       set_hold_edited_ = false; /* this hold changed something: no toggle on release */
	uint32_t   set_hold_samples_ = 0;    /* how long it has been held */
	volatile uint8_t  set_show_key_ = 0;     /* SK_*: the setting just toggled, shown ... */
	volatile uint32_t set_show_samples_ = 0; /* ... for this much longer */
	volatile uint32_t set_text_ticks_ = 0;   /* UI ticks since the text appeared (scrolling) */
	uint32_t   clock_count_ = 0;         /* samples to the next Pulse Out 1 pulse */
	uint32_t   clock_ext_since_ = CLOCK_EXT_LOST_SAMPLES;  /* external: samples since Pulse In 1's last pulse */
	bool       clock_ext_reset_ = false; /* external: Pulse In 2's reset sent, its bar not begun */
	uint32_t   clock_ext_period_ = 0;    /* external: samples between its last two pulses (0 = unknown) */
	uint8_t    play_pending_mask_ = 0;   /* sync: play/stop taps waiting for the next beat */
	uint32_t   clock_beat_ = 0xFFFFFFFFu;          /* Pulse Out 1 pulses (16ths) since the clock started */
	uint32_t   clock_p1_ = 0, clock_p2_ = 0;  /* Pulse Out 1 (clock) / 2 (reset) pulse countdowns */
	bool       clock_led2_latch_ = false;  /* a reset pulse since the last LED frame */
	bool       clock_tick_edge_ = false; /* this sample started a 16th (until the next sample) */
	bool       clock_bar_edge_ = false;  /* ...and a bar: synced takes start and stop here */
	bool       rec_stop_bar_pending_ = false;  /* sync: the take stops at the next bar */
	bool       rec_sync_take_ = false;   /* the take running started on a bar (sync) */
	volatile uint16_t bar_wait_samples_ = 0;  /* sync: a take asked to start waits for its bar ... */
	volatile int8_t   bar_wait_track_ = -1;   /* ... on this track (its arm key flickers) */
	uint16_t   rec_bars_ = 0;            /* bars the synced take has recorded */
	uint8_t    cut_pending_mask_ = 0;    /* sync: CUT presses waiting for the next 16th */
	uint8_t    cut_pending_col_[MLR_NUM_TRACKS] = {};
	inline static Mode s_mode_ = Mode::HostMLR;

	/* Cross-core volatile state for DeviceGridless ↔ DeviceSampleMgr transitions.
	 * Written by core 1, read by core 0. */
	inline static volatile bool s_sample_mgr_active_ = false;
	inline static volatile bool s_rescan_needed_ = false;
public:
	inline static MLRCard *s_card_ = nullptr;
	inline static MLRCard *s_convert_card_ = nullptr;
private:

	/* ---- Gridless mode state ---- */
	int        gl_active_track_ = -1;    /* currently selected/playing track index */
	int        gl_num_populated_ = 0;    /* number of tracks with content */
	int        gl_populated_[MLR_NUM_TRACKS] = {};  /* indices of populated tracks */
	int        gl_prev_knob_track_ = -1; /* previous track from knob, for hysteresis */
	int        gl_prev_start_col_ = 0;   /* last accepted start column (0..15) */
	bool       gl_prev_switch_down_ = false; /* edge detect for switch-down reset */
	int        gl_locked_track_ = -1;     /* locked track while switch is Up */
	Switch     gl_prev_switch_mode_ = Switch::Middle;
	uint16_t   gl_base_speed_frac_[MLR_NUM_TRACKS] = {256, 256, 256, 256, 256, 256};
	uint16_t   gl_playback_gain_frac_ = 256; /* playback-layer gain, Q8: 256 = unity */
	uint16_t   gl_radiate_frac_ = 0;      /* global-mode radiate amount, Q8: 0..256 */
	uint16_t   gl_playback_track_gain_frac_[MLR_NUM_TRACKS] = {}; /* per-track playback layer gain */
	bool       gl_mix_cache_valid_ = false;
	int        gl_mix_cache_active_track_ = -1;
	bool       gl_mix_cache_record_mode_ = false;
	bool       gl_mix_cache_recording_active_ = false;
	uint16_t   gl_mix_cache_playback_gain_frac_ = 0;
	uint16_t   gl_mix_cache_radiate_frac_ = 0;
	uint8_t    gl_mix_cache_volume_slot_[MLR_NUM_TRACKS] = {};
	enum class GridlessMixMode {
		HardCutSolo,
	};
	GridlessMixMode gl_mix_mode_ = GridlessMixMode::HardCutSolo;
	uint32_t   gl_led_counter_ = 0;      /* sub-sample counter for LED updates */
	uint16_t   gl_led_pulse_ = 0;        /* free-running pulse counter for LEDs */
	bool       knob_hard_takeover_armed_[3] = {false, false, false};
	int        knob_hard_takeover_anchor_[3] = {0, 0, 0};
	uint8_t    gl_ctrl_div_ = 0;              /* control-rate divider */
	uint8_t    gl_start_maint_div_ = 0;       /* all-track restart maintenance divider */
	bool       gl_pulse1_pending_ = false;    /* latched PulseIn1 edge between control ticks */
	bool       gl_pulse2_pending_ = false;    /* latched PulseIn2 edge between control ticks */
	uint16_t   gl_turing_probability_raw_ = 0; /* Main knob, sampled at gridless control rate */
	uint8_t    gl_turing_range_semitones_ = 0; /* X knob: 1 note .. 3 octaves before major quantize */
	uint8_t    gl_turing_length_ = 6;          /* Y knob: 3 .. 8 active cells */
	uint8_t    gl_turing_cells_[8] = {0, 1, 2, 3, 0, 1, 2, 3}; /* BYO_Benjolin-style 2-bit cells */
	uint8_t    gl_turing_cv_midi_ = CV_NOTE_BASE_MIDI;
	bool       gl_turing_cv_dirty_ = true;
	bool       gl_turing_clocked_ = false;
	uint32_t   gl_wrap_pulse_remaining_ = 0;  /* PulseOut1: 20 ms when any playing track wraps */
	uint32_t   gl_env_end_pulse_remaining_ = 0; /* PulseOut2: 20 ms when CV2 envelope reaches rest */
	bool       gl_prev_switch_down_sample_ = false;
	bool       gl_switch_down_rise_pending_ = false;
	bool       gl_switch_down_fall_pending_ = false;
	uint32_t   gl_switch_down_hold_samples_ = 0;
	bool       gl_record_hold_active_ = false;
	bool       gl_record_mode_ = false;
	bool       gl_record_mode_wait_release_ = false;
	bool       gl_recording_active_ = false;
	int        gl_record_track_ = -1;
	bool       gl_post_record_start_pending_ = false;
	int        gl_post_record_start_track_ = -1;
	bool       gl_audio1_mod_rearm_required_ = false;
	bool       gl_audio2_mod_rearm_required_ = false;
	bool       gl_audio1_seen_disconnect_ = false;
	bool       gl_audio2_seen_disconnect_ = false;

	/* ---- 8x8 grid layout helpers ---- */

	/** Current physical grid width. */
	int grid_width() const { return small_grid_ ? 8 : 16; }
	/** Play/stop/gate column (rightmost on grid). */
	int play_col() const { return small_grid_ ? 7 : 15; }
	/** ALT/delete column on row 0. */
	int alt_col() const { return small_grid_ ? 7 : 15; }  /* DELETE: the top-right key */
	/** Number of CUT scrub columns. CUT track rows use the full grid width. */
	int cut_cols() const { return grid_width(); }
	/** First cut column index on the grid. */
	int cut_col_start() const { return 0; }
	/** Last cut column index on the grid. */
	int cut_col_end() const { return grid_width() - 1; }
	/** First pattern button column on row 0. */
	int pat_col_start() const { return small_grid_ ? 3 : 4; }
	/** First recall button column on row 0. */
	int recall_col_start() const { return 9; /* only on 16-wide */ }

	/** True while the row-0 DELETE/ALT key is held. */
	bool delete_held() const { return grid.held((uint8_t)alt_col(), 0); }

	/** True while DELETE can modify another key; false after long-hold reset fires. */
	bool delete_action_held() const { return delete_held() && !delete_reset_fired_; }

	/** Map a full-width CUT grid column to internal column (0-15). */
	int cut_grid_to_internal(int grid_col) const {
		int max_grid_col = cut_cols() - 1;
		if (grid_col < 0) grid_col = 0;
		if (grid_col > max_grid_col) grid_col = max_grid_col;
		return (grid_col * (MLR_GRID_COLS - 1) + (max_grid_col / 2)) / max_grid_col;
	}

	/** Map an internal column (0-15) to a full-width CUT display column. */
	int cut_internal_to_grid(int internal_col) const {
		if (internal_col < 0) internal_col = 0;
		if (internal_col >= MLR_GRID_COLS) internal_col = MLR_GRID_COLS - 1;
		int max_grid_col = cut_cols() - 1;
		return (internal_col * max_grid_col + ((MLR_GRID_COLS - 1) / 2)) / (MLR_GRID_COLS - 1);
	}

	static constexpr uint8_t KEY_GUIDE_LEVEL = 2;
	static constexpr uint8_t KEY_OCTAVE_LEVEL = 6;
	static constexpr uint8_t KEY_HELD_LEVEL = 12;

	int keyboard_local_row(int row) const
	{
		return row & 7;
	}

	int keyboard_midi_from_internal(int internal_col, int row) const
	{
		if (internal_col < 0) internal_col = 0;
		if (internal_col >= MLR_GRID_COLS) internal_col = MLR_GRID_COLS - 1;
		int local_row = keyboard_local_row(row);
		return 60 + (internal_col - 8) + 5 * (4 - local_row) + ((local_row + 5) >> 3) - 3;
	}

	uint8_t keyboard_guide_level(int internal_col, int row) const
	{
		int pitch_class = keyboard_midi_from_internal(internal_col, row) % 12;
		if (pitch_class == 4) return KEY_OCTAVE_LEVEL;
		return ((0xB5Au >> pitch_class) & 1u) ? KEY_GUIDE_LEVEL : 0;
	}

	bool extra_keyboard_guide_enabled() const
	{
		return (extra_keyboard_state_ & EXTRA_GUIDE_ENABLED) != 0;
	}

	bool track_outputs_enabled(int track) const
	{
		if (track < 0 || track >= MLR_NUM_TRACKS) return false;
		return !mlr_tracks[track].has_content || mlr_tracks[track].cv1_pitch_enabled;
	}

	void grid_frame_led_max(int x, int y, uint8_t level)
	{
		if (x < 0 || y < 0 || x >= MONOME_WS_GRID_MAX_X || y >= MONOME_WS_GRID_MAX_Y) return;
		if (grid.ledGet((uint8_t)x, (uint8_t)y) < level)
			grid.frameLedUnchecked(x, y, level);
	}

	bool pattern_playing_empty_track_pitch(int track) const
	{
		if (track < 0 || track >= MLR_NUM_TRACKS) return false;
		for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
			if (mlr_patterns[p].state != MLR_PAT_PLAYING) continue;
			for (uint16_t i = 0; i < mlr_patterns[p].count; i++) {
				const mlr_event_t *e = &mlr_patterns[p].events[i];
				if ((e->type == MLR_EVT_CUT || e->type == MLR_EVT_GROUP_CUT) && e->track == (uint8_t)track)
					return true;
			}
		}
		return false;
	}

	void MLR_CORE1_FLASH("draw_empty_track_keyboard_overlay") draw_empty_track_keyboard_overlay()
	{
		uint64_t now64 = time_us_64();
		uint32_t now32 = time_us_32();
		int cs = cut_col_start();
		int ce = cut_col_end();
		uint16_t zone_mask = (uint16_t)(((1u << (ce - cs + 1)) - 1u) << cs);
		bool show_guide = false;

		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (mlr_tracks[t].has_content) continue;
			uint16_t held = (uint16_t)(grid.heldRowMask((uint8_t)(t + 1)) & zone_mask);
			if (held)
				empty_keyboard_linger_until_us_[t] = now64 + EMPTY_KEYBOARD_LINGER_US;

			bool pattern_keyboard_active = pattern_playing_empty_track_pitch(t);
			if (empty_pattern_key_active_[t] && empty_pattern_key_until_us_[t] != 0 &&
				(int32_t)(now32 - empty_pattern_key_until_us_[t]) >= 0)
				empty_pattern_key_active_[t] = false;
			if (empty_pattern_key_active_[t] && empty_pattern_key_until_us_[t] == 0 && !pattern_keyboard_active)
				empty_pattern_key_active_[t] = false;

			if (now64 < empty_keyboard_linger_until_us_[t] || empty_pattern_key_active_[t])
				show_guide = true;
		}

		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (mlr_tracks[t].has_content) continue;
			int row = t + 1;
			if (show_guide) {
				for (int internal = 0; internal < MLR_GRID_COLS; internal++) {
					uint8_t level = keyboard_guide_level(internal, row);
					if (level)
						grid_frame_led_max(cut_internal_to_grid(internal), row, level);
				}
			}
			int held_col = cut_internal_to_grid(empty_keyboard_linger_col_[t] & 0x0F);
			if (grid.held((uint8_t)held_col, (uint8_t)row))
				grid_frame_led_max(held_col, row, KEY_HELD_LEVEL);
			if (empty_pattern_key_active_[t])
				grid_frame_led_max(cut_internal_to_grid(empty_pattern_key_col_[t]), row, KEY_HELD_LEVEL);
		}
	}

	/** Map 8x8 REC speed column (2-6) to speed_shift. */
	static constexpr int8_t kSmallSpeedShifts[5] = { -3, -2, 0, 2, 3 };

	int speed_col_to_shift_small(int col) const {
		int idx = col - 2;
		if (idx < 0) idx = 0;
		if (idx > 4) idx = 4;
		return kSmallSpeedShifts[idx];
	}

	/** Map a speed_shift to an 8x8 REC display column. */
	int speed_shift_to_col_small(int shift) const {
		for (int i = 0; i < 5; i++) {
			if (kSmallSpeedShifts[i] == shift) return i + 2;
		}
		/* fallback: find nearest */
		int best = 2;
		int best_d = 99;
		for (int i = 0; i < 5; i++) {
			int d = shift - kSmallSpeedShifts[i];
			if (d < 0) d = -d;
			if (d < best_d) { best_d = d; best = i + 2; }
		}
		return best;
	}

	int knob_index(Knob knob)
	{
		switch (knob) {
		case Knob::Main: return 0;
		case Knob::X:    return 1;
		case Knob::Y:    return 2;
		}
		return -1;
	}

	void knob_hard_takeover_arm(Knob knob)
	{
		int i = knob_index(knob);
		if (i < 0) return;
		knob_hard_takeover_armed_[i] = true;
		knob_hard_takeover_anchor_[i] = KnobVal(knob);
	}

	bool knob_hard_takeover_accept(Knob knob, int raw, int threshold = KNOB_HARD_TAKEOVER_THRESHOLD)
	{
		int i = knob_index(knob);
		if (i < 0) return true;
		if (!knob_hard_takeover_armed_[i]) return true;

		int diff = raw - knob_hard_takeover_anchor_[i];
		if (diff < 0) diff = -diff;
		if (diff <= threshold) return false;

		knob_hard_takeover_armed_[i] = false;
		return true;
	}

	/* ================================================================ */
	/* Gridless mode                                      */
	/* ================================================================ */

	/** Scan mlr_tracks[] and build the populated track list. */
	void gridless_scan_tracks()
	{
		gl_num_populated_ = 0;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (mlr_tracks[t].has_content) {
				gl_populated_[gl_num_populated_++] = t;
			}
		}
	}

	int gridless_track_idx_from_knob(int knob_main) const
	{
		if (knob_main < 0) knob_main = 0;
		if (knob_main > 4095) knob_main = 4095;
		int track_idx = (knob_main * MLR_NUM_TRACKS) >> 12;  /* 0..5 */
		if (track_idx < 0) track_idx = 0;
		if (track_idx >= MLR_NUM_TRACKS) track_idx = MLR_NUM_TRACKS - 1;
		return track_idx;
	}

	void gridless_restart_all_tracks_from_zero()
	{
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (mlr_tracks[t].has_content)
				mlr_cut(t, 0);
		}
	}

	void gridless_start_all_tracks_if_needed()
	{
		bool any_waiting_to_stop = false;
		bool any_stopped = false;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (!mlr_tracks[t].has_content) continue;
			if (mlr_tracks[t].stop_pending) any_waiting_to_stop = true;
			else if (!mlr_tracks[t].playing) any_stopped = true;
		}
		if (any_stopped && !any_waiting_to_stop)
			gridless_restart_all_tracks_from_zero();
	}

	void gridless_apply_level_layers()
	{
		/* Mirrors kVolFrac in mlr.c — keep these tables in sync. */
		static const uint16_t kSlotFrac[MLR_NUM_VOL_SLOTS] = {
			362,  /* slot 0: +3 dB */
			256,  /* slot 1: unity */
			128,  /* slot 2: -6 dB */
			64,   /* slot 3: -12 dB */
			0,    /* slot 4: silent */
		};

		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			mlr_track_t *tr = &mlr_tracks[t];
			uint8_t slot = tr->volume_slot;
			if (slot >= MLR_NUM_VOL_SLOTS) slot = MLR_NUM_VOL_SLOTS - 1;
			uint32_t level = kSlotFrac[slot];

			/* Playback layer gain is per-track (solo/radiate matrix). */
			level = (level * (uint32_t)gl_playback_track_gain_frac_[t]) >> 8;

			if (level > 1024u) level = 1024u;
			tr->volume_target = (uint16_t)level;
			if (!tr->playing)
				tr->volume_frac = tr->volume_target;
		}
	}

	static bool gridless_update_u16_hysteresis(uint16_t *dst, uint16_t value, uint16_t threshold)
	{
		int delta = (int)value - (int)*dst;
		if (delta < 0) delta = -delta;
		if (delta < (int)threshold) return false;
		*dst = value;
		return true;
	}

	bool gridless_mix_inputs_changed()
	{
		bool changed = !gl_mix_cache_valid_ ||
			gl_mix_cache_active_track_ != gl_active_track_ ||
			gl_mix_cache_record_mode_ != gl_record_mode_ ||
			gl_mix_cache_recording_active_ != gl_recording_active_ ||
			gl_mix_cache_playback_gain_frac_ != gl_playback_gain_frac_ ||
			gl_mix_cache_radiate_frac_ != gl_radiate_frac_;

		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			uint8_t slot = mlr_tracks[t].volume_slot;
			if (!gl_mix_cache_valid_ || gl_mix_cache_volume_slot_[t] != slot) {
				changed = true;
				gl_mix_cache_volume_slot_[t] = slot;
			}
		}

		if (changed) {
			gl_mix_cache_valid_ = true;
			gl_mix_cache_active_track_ = gl_active_track_;
			gl_mix_cache_record_mode_ = gl_record_mode_;
			gl_mix_cache_recording_active_ = gl_recording_active_;
			gl_mix_cache_playback_gain_frac_ = gl_playback_gain_frac_;
			gl_mix_cache_radiate_frac_ = gl_radiate_frac_;
		}

		return changed;
	}

	void gridless_apply_mix_matrix(bool switch_middle)
	{
		(void)switch_middle;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			gl_playback_track_gain_frac_[t] = 0;
			mlr_tracks[t].muted = false;
		}

		if (gl_active_track_ < 0 || gl_active_track_ >= MLR_NUM_TRACKS)
			return;

		if (gl_record_mode_ || gl_recording_active_) {
			gl_playback_track_gain_frac_[gl_active_track_] = 256u;
			return;
		}

		switch (gl_mix_mode_) {
		case GridlessMixMode::HardCutSolo:
		default:
			/* Normal playback: always use radiate matrix.
			 * Record mode/recording above enforces selected-track solo. */
			uint32_t spread = (uint32_t)gl_radiate_frac_ * MLR_NUM_TRACKS;  /* 0..1792 */
			for (int t = 0; t < MLR_NUM_TRACKS; t++) {
				int d = t - gl_active_track_;
				if (d < 0) d = -d;
				uint32_t w = 0;
				if (d == 0) {
					w = 256;
				} else {
					int32_t raw = (int32_t)spread - (int32_t)(d * 256);
					if (raw > 256) raw = 256;
					if (raw < 0) raw = 0;
					w = (uint32_t)raw;
				}
				gl_playback_track_gain_frac_[t] = (uint16_t)((w * (uint32_t)gl_playback_gain_frac_) >> 8);
			}
			break;
		}

		/* Gridless keeps populated tracks running in phase; the mix matrix only
		 * controls audibility. */
	}

	/**
	 * Gridless ProcessSample
	 *
	 * Global mode (switch middle):
	 *   Knob Main = channel select + CV1 Turing probability
	 *   Knob X    = playback layer gain (unity at center) + CV1 range
	 *   Knob Y    = radiate amount (left=selected only, right=all channels)
	 * Channel mode (switch up):
	 *   Knob Main = bipolar speed control + CV1 Turing probability
	 *     center = minimum speed, left = reverse, right = forward
	 *     edges map to ±2 octaves
	 *   Knob X    = per-channel level (grid mixer style) + CV1 range
	 *   Knob Y    = reset start position (column 0–15)
	 * Switch Down / Pulse In 1 rising edge = reset to start position
	 * Pulse In 1/2 rising edge = clock CV1 Turing output + trigger CV2 envelope
	 * Pulse In 2 also advances the active track
	 * Hold Switch Down ~2 s to arm recording onto the active track
	 * (switch Down again to start, Down release to stop).
	 */
	bool __not_in_flash("gridless_process_sample") gridless_process_sample()
	{
		/* Latch external pulse edges at full sample rate; consume at control rate. */
		if (PulseIn1RisingEdge()) gl_pulse1_pending_ = true;
		if (PulseIn2RisingEdge()) gl_pulse2_pending_ = true;

		/* After a recording pass, require per-input disconnect/reconnect before
		 * re-enabling AudioIn modulation. */
		bool a1_connected = Connected(Input::Audio1);
		bool a2_connected = Connected(Input::Audio2);
		if (gl_audio1_mod_rearm_required_) {
			if (!a1_connected) gl_audio1_seen_disconnect_ = true;
			if (a1_connected && gl_audio1_seen_disconnect_) {
				gl_audio1_mod_rearm_required_ = false;
				gl_audio1_seen_disconnect_ = false;
			}
		}
		if (gl_audio2_mod_rearm_required_) {
			if (!a2_connected) gl_audio2_seen_disconnect_ = true;
			if (a2_connected && gl_audio2_seen_disconnect_) {
				gl_audio2_mod_rearm_required_ = false;
				gl_audio2_seen_disconnect_ = false;
			}
		}

		/* Latch switch-down edges at full sample rate. */
		int sw_now = SwitchVal();
		bool switch_down_now = (sw_now == Switch::Down);
		if (switch_down_now && !gl_prev_switch_down_sample_) gl_switch_down_rise_pending_ = true;
		if (!switch_down_now && gl_prev_switch_down_sample_) gl_switch_down_fall_pending_ = true;
		gl_prev_switch_down_sample_ = switch_down_now;

		/* Hold switch down 3s to enter record mode. */
		if (!gl_record_mode_ && !gl_recording_active_ && !mlr_flushing && rec_start_lockout_samples_ == 0) {
			if (switch_down_now) {
				if (gl_switch_down_hold_samples_ < GRIDLESS_REC_HOLD_SAMPLES)
					gl_switch_down_hold_samples_++;
				if (gl_switch_down_hold_samples_ >= GRIDLESS_REC_HOLD_SAMPLES) {
					gl_record_mode_ = true;
					gl_record_mode_wait_release_ = true;
					gl_record_hold_active_ = false;
					gl_switch_down_hold_samples_ = 0;
					gl_switch_down_rise_pending_ = false;
				}
			} else {
				gl_switch_down_hold_samples_ = 0;
			}
		}
		if (gl_record_mode_wait_release_ && !switch_down_now)
			gl_record_mode_wait_release_ = false;
		gl_record_hold_active_ = (!gl_record_mode_ && switch_down_now &&
			gl_switch_down_hold_samples_ > 0 && gl_switch_down_hold_samples_ < GRIDLESS_REC_HOLD_SAMPLES);

		/* In record mode (idle), switch Up cancels and returns to normal playback mode
		 * without starting any recording/overwrite. */
		if (gl_record_mode_ && !gl_recording_active_ && sw_now == Switch::Up) {
			gl_record_mode_ = false;
			gl_record_mode_wait_release_ = false;
			gl_switch_down_hold_samples_ = 0;
			gl_switch_down_rise_pending_ = false;
			gl_switch_down_fall_pending_ = false;
		}

		/* Record-mode switch behavior: next switch-down starts recording. */
		if (gl_record_mode_ && !gl_record_mode_wait_release_ && !gl_recording_active_ && !mlr_flushing && mlr_take_ready(stereo_input() && mlr_take_mono != MLR_TAKE_MONO && Connected(Input::Audio1) && Connected(Input::Audio2) ? 2u : 1u) && rec_start_lockout_samples_ == 0 && gl_switch_down_rise_pending_) {
			gl_switch_down_rise_pending_ = false;
			if (gl_active_track_ >= 0 && gl_active_track_ < MLR_NUM_TRACKS) {
				gl_record_track_ = gl_active_track_;
				/* Auto-pick the input jack: if exactly one of Audio1/Audio2 is
				 * connected, record from that input and set the track's
				 * recorded_channel to match. With both plugged, record the
				 * sum (A+B, dual mono). With neither, default to Audio In 1. */
				/* In stereo mode (mlr_input_mode) with both plugged: a
				 * stereo take, In 1 -> L and In 2 -> R (mono takes on: the
				 * sum, as in dual mono). */
				bool a1 = Connected(Input::Audio1);
				bool a2 = Connected(Input::Audio2);
				uint8_t ch = (a1 && a2) ? MLR_CH_AB : (!a1 && a2) ? MLR_CH_B : MLR_CH_A;
				if (a1 && a2 && stereo_input() && mlr_take_mono != MLR_TAKE_MONO) {
					mlr_tracks[gl_record_track_].recorded_channel = MLR_CH_A;
					mlr_start_record_ch(gl_record_track_, 2);
				} else {
					mlr_tracks[gl_record_track_].recorded_channel = ch;
					mlr_start_record(gl_record_track_);
				}
				rec_speed_accum = 0;
				gl_recording_active_ = true;
			}
		}

		int16_t rec_monitor_l = 0;

		/* Active recording: speed-linked write, auto-stop at max length. */
		if (gl_recording_active_ && gl_record_track_ >= 0 && gl_record_track_ < MLR_NUM_TRACKS) {
			/* Read from whichever input was selected at start-of-record
			 * (a stereo take: In 1 and In 2). */
			bool stereo_take = mlr_rec_channels() > 1u;
			int16_t dry_in_l = stereo_take ? (int16_t)AudioIn1()
			                               : record_source_in(mlr_tracks[gl_record_track_].recorded_channel,
			                                                  (int)AudioIn1(), (int)AudioIn2());
			uint8_t in_gain = (uint8_t)(KnobVal(Knob::X) >> 4);  /* 0..255 */

			rec_monitor_l = gain12(dry_in_l, in_gain);
			int16_t rec_r = stereo_take ? gain12((int)AudioIn2(), in_gain) : rec_monitor_l;

			rec_speed_accum += 256u;  /* fixed 1x record speed in gridless mode */

			bool stop_record = false;
			while (rec_speed_accum >= 256) {
				rec_speed_accum -= 256;
				mlr_record_frame16((int16_t)(rec_monitor_l * 16), (int16_t)(rec_r * 16));
				if (mlr_get_rec_progress() >= mlr_max_frames(mlr_rec_channels())) {
					stop_record = true;
					break;
				}
			}

			if (gl_switch_down_fall_pending_) {
				gl_switch_down_fall_pending_ = false;
				stop_record = true;
			}

			if (stop_record) {
				mlr_stop_record();
				rec_speed_accum = 0;
				gl_recording_active_ = false;
				gl_record_mode_ = false;
				gl_record_mode_wait_release_ = false;
				gl_audio1_mod_rearm_required_ = true;
				gl_audio2_mod_rearm_required_ = true;
				gl_audio1_seen_disconnect_ = false;
				gl_audio2_seen_disconnect_ = false;
				gl_post_record_start_pending_ = true;
				gl_post_record_start_track_ = gl_record_track_;
				gl_record_track_ = -1;
			}
		}
		if (!gl_recording_active_) {
			gl_switch_down_fall_pending_ = false;
		}

		/* Once flush completes, start looping new material from start. */
		if (gl_post_record_start_pending_ && !mlr_flushing) {
			int t = gl_post_record_start_track_;
			if (t >= 0 && t < MLR_NUM_TRACKS && mlr_tracks[t].has_content) {
				gl_active_track_ = t;
				gridless_restart_all_tracks_from_zero();
			}
			rec_start_lockout_samples_ = rec_rearm_left = RECORD_REARM_DELAY_SAMPLES;
			gl_post_record_start_pending_ = false;
			gl_post_record_start_track_ = -1;
		}

		/* Match gridful UI/control rate: 24 kHz / 8 = 3 kHz. */
		const uint8_t kGridlessControlDiv = MAIN_CTRL_DIV;
		gl_ctrl_div_++;
		bool run_control = false;
		if (gl_ctrl_div_ >= kGridlessControlDiv) {
			gl_ctrl_div_ = 0;
			run_control = true;
		}

		if (run_control) {
			service_settings_autosave();

			/* Maintenance doesn't need control-rate updates. */
			gl_start_maint_div_++;
			if (gl_start_maint_div_ >= 8) {  /* ~1.5 kHz effective */
				gl_start_maint_div_ = 0;
				gridless_start_all_tracks_if_needed();
			}

			int sw = sw_now;
			bool switch_middle = (sw == Switch::Middle);
			bool switch_up = (sw == Switch::Up);
			if (gl_record_mode_ || gl_recording_active_) {
				switch_middle = true;
				switch_up = false;
			}

		/* ---- Switch mode transitions: lock track + re-arm takeover ---- */
		if (!gl_record_mode_ && !gl_recording_active_ && switch_up && gl_prev_switch_mode_ == Switch::Middle) {
			if (gl_active_track_ >= 0 && gl_active_track_ < MLR_NUM_TRACKS) {
				gl_locked_track_ = gl_active_track_;
			} else {
				gl_locked_track_ = gridless_track_idx_from_knob(KnobVal(Knob::Main));
			}
			knob_hard_takeover_arm(Knob::Main);
			knob_hard_takeover_arm(Knob::X);
			knob_hard_takeover_arm(Knob::Y);
		} else if (!gl_record_mode_ && !gl_recording_active_ && switch_middle && gl_prev_switch_mode_ == Switch::Up) {
			knob_hard_takeover_arm(Knob::Main);
			knob_hard_takeover_arm(Knob::X);
			knob_hard_takeover_arm(Knob::Y);
		} else if (!gl_record_mode_ && !gl_recording_active_ && sw == Switch::Down && gl_prev_switch_mode_ != Switch::Down) {
			knob_hard_takeover_arm(Knob::Y);
		}

			/* ---- Track selection from Knob Main ---- */
			int knob_main = KnobVal(Knob::Main);  /* 0–4095 */
			gridless_update_u16_hysteresis(&gl_turing_probability_raw_, (uint16_t)knob_main, 2);
			int new_track = gl_active_track_;
			if (switch_up && gl_locked_track_ >= 0 && gl_locked_track_ < MLR_NUM_TRACKS) {
				new_track = gl_locked_track_;
			} else if (gl_active_track_ < 0 || (switch_middle && knob_hard_takeover_accept(Knob::Main, knob_main))) {
				int track_idx = gridless_track_idx_from_knob(knob_main);
				new_track = track_idx;
			}

			/* Audio In 1 modulation (if connected): channel wrap offset. */
			if (!gl_record_mode_ && !gl_recording_active_ && !gl_audio1_mod_rearm_required_ && Connected(Input::Audio1)) {
				int32_t a1 = AudioIn1();
				if (a1 < 0) a1 = -a1;
				if (a1 > 2047) a1 = 2047;
				int offset = (int)(((uint32_t)a1 * MLR_NUM_TRACKS) >> 11);  /* 0..6 */
				if (offset >= MLR_NUM_TRACKS) offset = MLR_NUM_TRACKS - 1;
				int base = (new_track >= 0 && new_track < MLR_NUM_TRACKS) ? new_track : 0;
				new_track = (base + offset) % MLR_NUM_TRACKS;
			}

			/* Pulse In 2 rising edge: advance to next track (wrap 6->1). */
			if (gl_pulse2_pending_) {
				int base = (new_track >= 0 && new_track < MLR_NUM_TRACKS) ? new_track : 0;
				new_track = (base + 1) % MLR_NUM_TRACKS;
				if (switch_up) gl_locked_track_ = new_track;
				knob_hard_takeover_arm(Knob::Main);
			}

			/* No channel switching during active recording. */
			if (gl_recording_active_ && gl_record_track_ >= 0) {
				new_track = gl_record_track_;
			}

			/* Track changed: update the selected mix focus only. */
			if (new_track != gl_active_track_) {
				gl_active_track_ = new_track;
			}

			/* ---- X knob layer controls ---- */
			int knob_x = KnobVal(Knob::X);  /* 0..4095 */
			uint8_t turing_range = (uint8_t)(((uint32_t)knob_x * 36u) / 4095u);
			if (turing_range != gl_turing_range_semitones_)
				gl_turing_range_semitones_ = turing_range;
			bool cv1_connected = Connected(Input::CV1);
			int mod_x = knob_x;
			if (cv1_connected) {
				int cv1 = CVIn1(); /* -2048..2047 */
				mod_x = knob_x + cv1;
				if (mod_x < 0) mod_x = 0;
				if (mod_x > 4095) mod_x = 4095;
			}

			bool x_accept = knob_hard_takeover_accept(Knob::X, knob_x);
			if (!gl_recording_active_ && switch_up && gl_active_track_ >= 0 && (x_accept || cv1_connected)) {
			/* Channel mode: per-channel level slot, like grid mixer.
			 * Left=quietest slot 5, right=loudest slot 0. */
				int idx = (mod_x * MLR_NUM_VOL_SLOTS) >> 12;  /* 0..5 */
			if (idx >= MLR_NUM_VOL_SLOTS) idx = MLR_NUM_VOL_SLOTS - 1;
			int slot = (MLR_NUM_VOL_SLOTS - 1) - idx;
			if (!cv1_connected && mlr_tracks[gl_active_track_].volume_slot != slot)
				note_settings_changed();
			mlr_set_volume(gl_active_track_, slot);
			} else if (!gl_recording_active_ && switch_middle && (x_accept || cv1_connected)) {
			/* Global mode: playback-layer level, unity at center. */
				uint16_t target_gain;
				if (mod_x <= 2048) {
					target_gain = (uint16_t)(((uint32_t)mod_x * 256u) / 2048u);  /* 0..256 */
			} else {
					target_gain = (uint16_t)(256u + (((uint32_t)(mod_x - 2048) * 256u) / 2047u));  /* 256..512 */
			}
				gridless_update_u16_hysteresis(&gl_playback_gain_frac_, target_gain, 2);
			}

			/* ---- Y knob layer controls ---- */
			int knob_y = KnobVal(Knob::Y);  /* 0..4095 */
			bool cv2_connected = Connected(Input::CV2);
			int mod_y = knob_y;
			if (cv2_connected) {
				int cv2 = CVIn2(); /* -2048..2047 */
				mod_y = knob_y + cv2;
				if (mod_y < 0) mod_y = 0;
				if (mod_y > 4095) mod_y = 4095;
			}

			bool y_accept = knob_hard_takeover_accept(Knob::Y, knob_y);
			uint8_t turing_length = (uint8_t)(3u + (((uint32_t)knob_y * 5u) / 4095u));
			if (turing_length != gl_turing_length_)
				gl_turing_length_ = turing_length;
			bool switch_down = (sw == Switch::Down);
			if (!gl_record_mode_ && !gl_recording_active_ && rec_armed_track < 0 && mlr_rec_track < 0 && switch_down && y_accept) {
				set_cv2_attack_from_raw((uint16_t)mod_y);
			} else if (!gl_recording_active_ && switch_up && (y_accept || cv2_connected)) {
			/* Channel mode: reset start position for selected channel resets. */
				int start_col = (mod_y * MLR_GRID_COLS) >> 12;
			if (start_col >= MLR_GRID_COLS) start_col = MLR_GRID_COLS - 1;
			if (start_col < 0) start_col = 0;
			gl_prev_start_col_ = start_col;
			} else if (!gl_recording_active_ && switch_middle && (y_accept || cv2_connected)) {
			/* Global mode: radiate amount. */
				uint16_t target_radiate = (uint16_t)(((uint32_t)mod_y * 256u) / 4095u);
				gridless_update_u16_hysteresis(&gl_radiate_frac_, target_radiate, 2);
			}

			/* ---- Channel mode speed from Knob Main ---- */
			if (switch_up && gl_active_track_ >= 0 && knob_hard_takeover_accept(Knob::Main, knob_main)) {
				int centered = knob_main - 2048;        /* -2048..+2047 */
				int magnitude = centered < 0 ? -centered : centered;
				uint32_t speed_frac = 64u + (((uint32_t)magnitude * (1024u - 64u)) / 2048u);
				if (speed_frac > 1024u) speed_frac = 1024u;

				bool target_reverse = centered < 0;
				uint16_t target_speed = (uint16_t)speed_frac;
				mlr_track_t *tr = &mlr_tracks[gl_active_track_];
				bool effective_reverse = tr->seek_reverse_pending ? tr->seek_reverse_target :
					(tr->seek_handoff_reverse_pending ? tr->seek_handoff_reverse_target : tr->reverse);
				uint16_t prev_speed = gl_base_speed_frac_[gl_active_track_];
				int speed_delta = (int)target_speed - (int)prev_speed;
				if (speed_delta < 0) speed_delta = -speed_delta;

				bool reverse_changed = effective_reverse != target_reverse;
				if (reverse_changed) {
					mlr_set_reverse(gl_active_track_, target_reverse);
					note_settings_changed();
				}

				/* Main-knob ADC dither can constantly perturb continuous speed,
				 * which is especially audible in reverse because it invalidates
				 * wrap previews. Ignore tiny movements but apply immediately
				 * when changing direction. */
				if (reverse_changed || speed_delta >= 4) {
					gl_base_speed_frac_[gl_active_track_] = target_speed;
					mlr_set_speed_frac_nondeclick(gl_active_track_, target_speed);
				}
			}

			/* Audio In 2 modulation (if connected): selected-channel speed.
			 * -6V => -2 oct (0.25x), 0V => 1x, +6V => +2 oct (4x).
			 * In this modulation mode speed is always forward. */
			if (gl_active_track_ >= 0) {
				if (!gl_record_mode_ && !gl_recording_active_ && !gl_audio2_mod_rearm_required_ && Connected(Input::Audio2)) {
					int32_t a2 = AudioIn2();
					if (a2 > 2047) a2 = 2047;
					if (a2 < -2048) a2 = -2048;
					uint16_t speed_frac;
					if (a2 >= 0) {
						speed_frac = (uint16_t)(256u + (((uint32_t)a2 * (1024u - 256u)) / 2047u));
					} else {
						speed_frac = (uint16_t)(256u - (((uint32_t)(-a2) * (256u - 64u)) / 2048u));
					}
					mlr_set_reverse(gl_active_track_, false);
					mlr_set_speed_frac_nondeclick(gl_active_track_, speed_frac);
				} else {
					mlr_set_speed_frac_nondeclick(gl_active_track_, gl_base_speed_frac_[gl_active_track_]);
				}
			}

			if (gridless_mix_inputs_changed()) {
				gridless_apply_mix_matrix(switch_middle);
				gridless_apply_level_layers();
			}

			/* ---- Reset: Switch Down or Pulse In 1 rising edge ---- */
			bool switch_reset = gl_switch_down_rise_pending_;
			gl_switch_down_rise_pending_ = false;

			bool pulse_reset = gl_pulse1_pending_;
			gl_pulse1_pending_ = false;
			bool turing_clock = pulse_reset || gl_pulse2_pending_;
			gl_pulse2_pending_ = false;
			bool pulse_gate_now = PulseIn1() || PulseIn2() || turing_clock;

			if (!gl_record_mode_ && !gl_recording_active_ && (switch_reset || pulse_reset) && gl_active_track_ >= 0)
				mlr_cut(gl_active_track_, gl_prev_start_col_);
			if (!gl_record_mode_ && !gl_recording_active_ && turing_clock) {
				gridless_step_turing();
				trigger_cv2_envelope();
			}
			if (!pulse_gate_now && env_gate_high_)
				release_cv2_envelope();

			gl_prev_switch_mode_ = static_cast<Switch>(sw);
		}

		if (update_cv2_envelope_output())
			gl_env_end_pulse_remaining_ = CUT_PULSE_TRIG_SAMPLES;

		/* ---- Mix and output ----
		 * Use the same dual-bus soft-clipped mixer as gridful so the
		 * audio character (per-channel soft-knee limiting) matches across
		 * modes. Each track's grid-set pan and filter apply here too (a
		 * track never panned sits hard on its recorded channel). Master volume is
		 * intentionally not applied here — gridless has no UI to set it,
		 * and honoring a stale `mlr_master_level_raw` from a previous
		 * session would be confusing. */
		int16_t mix_r;
		int16_t mix_l = mlr_play_mix_dual(&mix_r);
		int32_t outL = (int32_t)mix_l;
		int32_t outR = (int32_t)mix_r;
		if (mlr_monitor_mode != MLR_MON_OFF && gl_recording_active_ && gl_record_track_ >= 0 && gl_record_track_ < MLR_NUM_TRACKS) {
			/* Route the input monitor to whichever output bus the
			 * track being recorded will play back on, so what you
			 * hear while recording matches the post-recording mix. */
			uint8_t gl_ch = mlr_tracks[gl_record_track_].recorded_channel;
			if (gl_ch == MLR_CH_AB) {
				outL += (int32_t)rec_monitor_l;
				outR += (int32_t)rec_monitor_l;
			} else if (gl_ch == MLR_CH_B)
				outR += (int32_t)rec_monitor_l;
			else
				outL += (int32_t)rec_monitor_l;
		}
		if (outL >  2047) outL =  2047;
		if (outL < -2048) outL = -2048;
		if (outR >  2047) outR =  2047;
		if (outR < -2048) outR = -2048;
		AudioOut1((int16_t)outL);
		AudioOut2(crash_report_out((int16_t)outR));

		if (mlr_consume_wrap_events()) {
			gl_wrap_pulse_remaining_ = CUT_PULSE_TRIG_SAMPLES;
		}
		if (gl_turing_clocked_ && gl_turing_cv_dirty_) {
			gl_turing_clocked_ = false;
			gl_turing_cv_dirty_ = false;
			CVOut1MIDINote(gl_turing_cv_midi_);
		}

		if (gl_wrap_pulse_remaining_ > 0) {
			gl_wrap_pulse_remaining_--;
			PulseOut1(true);
		} else {
			PulseOut1(false);
		}
		if (gl_env_end_pulse_remaining_ > 0) {
			gl_env_end_pulse_remaining_--;
			PulseOut2(true);
		} else {
			PulseOut2(false);
		}

		/* ---- LED update (sub-sampled) ---- */
		gl_led_counter_++;
		if (gl_led_counter_ >= LED_UPDATE_INTERVAL) {
			gl_led_counter_ = 0;
			gl_led_pulse_++;
			gridless_update_leds();
		}

		return run_control;

	}

	/** Update the 6 card LEDs for gridless mode.
	 *  Track-to-LED mapping (zig-zag across the two columns of 3):
	 *    tr1→Led0  tr2→Led2  tr3→Led4
	 *    tr4→Led1  tr5→Led3  tr6→Led5
	 */
	static constexpr uint8_t kTrackLed[MLR_NUM_TRACKS] = {0, 2, 4, 1, 3, 5};

	void __not_in_flash("gridless_update_leds") gridless_update_leds()
	{
		if (gl_active_track_ < 0 || gl_active_track_ >= MLR_NUM_TRACKS) {
			for (int i = 0; i < 6; i++) LedBrightness(i, 0);
			return;
		}

		int led = kTrackLed[gl_active_track_];
		for (int i = 0; i < 6; i++) LedBrightness(i, 0);

		if (gl_record_mode_ || gl_recording_active_) {
			bool on = gl_recording_active_ ? ((gl_led_pulse_ & 1) != 0)
			                               : ((gl_led_pulse_ & 2) != 0);
			if (!on) return;
			LedBrightness(led, 4095);
			return;
		}

		if (gl_record_hold_active_) {
			uint32_t lit = (gl_switch_down_hold_samples_ * 6u) / GRIDLESS_REC_HOLD_SAMPLES;
			if (lit > 6u) lit = 6u;
			for (int i = 0; i < 6; i++) {
				LedBrightness(i, ((uint32_t)i < lit) ? 4095 : 0);
			}
			return;
		}

		/* Show every track's effective level (volume slot × radiate × playback
		 * gain, including CV modulation).  volume_target is 0..1024 (Q8 with
		 * +6 dB headroom), already computed by gridless_apply_level_layers(). */
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			uint32_t vt = mlr_tracks[t].volume_target;  /* 0..1024 */
			uint32_t bri = (vt * 4095u) / 1024u;
			if (bri > 4095u) bri = 4095u;
			LedBrightness(kTrackLed[t], (uint16_t)bri);
		}
	}

	/* ================================================================ */
	/* Helper: build and dispatch an event (records into patterns too)  */
	/* ================================================================ */

	__attribute__((noinline, noclone)) void __not_in_flash("dispatch_event") dispatch_event(uint8_t type, uint8_t track, int8_t a, int8_t b)
	{
		/* any manual interaction deselects the active recall,
		 * except recall events themselves (which set it). */
		if (type != MLR_EVT_RECALL)
			mlr_recall_active = -1;

		mlr_event_t e;
		e.timestamp_ms = 0;  /* filled by pattern recorder */
		e.type  = type;
		e.track = track;
		e.param_a = a;
		e.param_b = b;
		mlr_pattern_event(&e);
		mlr_recall_event(&e);

		/* Mirror cut events to CV / pulse outputs for manual gestures.
		 * Pattern/recall replay reaches cut_trigger() via the C hook
		 * mlr_event_playback_hook below. */
		if (type == MLR_EVT_CUT)
			cut_trigger((int)track, (int)a);
	}

	/* ================================================================ */
	/* cut_trigger — fire CV1 S&H, CV2 decay envelope, PulseOut1 on cut.*/
	/* Called from dispatch_event() (manual) and from the C playback    */
	/* hook (pattern / recall replay). Must be cheap and safe to call   */
	/* from the audio core.                                              */
	/* ================================================================ */
public:
	void __not_in_flash_func(cut_trigger)(int track, int col)
	{
		if (track >= 8) {
			if (col < 0) col = 0;
			if (col > 15) col = 15;
			cv_step_base_midi_ = (int8_t)keyboard_midi_from_internal(col, track);
			trigger_cv2_envelope();
			cv_pulse1_remaining_ = CUT_PULSE_TRIG_SAMPLES;
			pulse1_led_latch_ = true;
			return;
		}
		if (track < 0 || track >= MLR_NUM_TRACKS) return;
		if (col < 0) col = 0;
		if (col > 15) col = 15;
		/* Empty tracks still drive CV1/Pulse1/envelope: the track row acts
		 * as a playable mini-keyboard even before audio is recorded. */
		if (!mlr_tracks[track].has_content) {
			empty_keyboard_linger_until_us_[track] = time_us_64() + EMPTY_KEYBOARD_LINGER_US;
			empty_keyboard_linger_col_[track] = (uint8_t)((empty_keyboard_linger_col_[track] & 0x80u) | (uint8_t)col);
		}

		bool cv_outputs_enabled = track_outputs_enabled(track);
		if (cv_outputs_enabled) {
			/* CV1 sample-and-hold: row-aware keyboard pitch, with middle C
			 * at (8,4) and the same map repeated on the bottom half. */
			int midi = keyboard_midi_from_internal(col, track + 1);
			cv_step_base_midi_ = (int8_t)midi;

			trigger_cv2_envelope();
		}

		if (cv_outputs_enabled) {
			cv_pulse1_remaining_ = CUT_PULSE_TRIG_SAMPLES;
			pulse1_led_latch_ = true;
		}
	}

	void __not_in_flash_func(pattern_cut_trigger)(int track, int col, uint8_t source)
	{
		cut_trigger(track, col);
		if (track >= 8 && source == MLR_PLAYBACK_SOURCE_PATTERN) {
			replay_gate_mask_ |= (uint8_t)(1u << 6);
			extra_keyboard_state_ = (uint8_t)((extra_keyboard_state_ & EXTRA_GUIDE_ENABLED) |
				(((track - 8) << 4) | (col & 0x0F)));
			gate_high_ = true;
			return;
		}
		if (track < 0 || track >= MLR_NUM_TRACKS) return;
		if (source == MLR_PLAYBACK_SOURCE_PATTERN && track_outputs_enabled(track)) {
			replay_gate_mask_ |= (uint8_t)(1u << track);
			gate_high_ = true;
		}
		if (!mlr_tracks[track].has_content) {
			empty_pattern_key_col_[track] = (uint8_t)col;
			empty_pattern_key_active_[track] = true;
			empty_pattern_key_until_us_[track] = (source == MLR_PLAYBACK_SOURCE_RECALL)
				? time_us_32() + RECALL_KEY_GATE_US
				: 0;
		}
	}

	void __not_in_flash_func(cut_release_trigger)(int track)
	{
		if (track < 0) return;
		uint8_t bit = (track < MLR_NUM_TRACKS) ? (uint8_t)(1u << track) : (uint8_t)(1u << 6);
		replay_gate_mask_ &= (uint8_t)~bit;
		bool new_gate = live_gate_high_ || replay_gate_mask_ != 0;
		if (!new_gate && env_gate_high_)
			release_cv2_envelope();
		gate_high_ = new_gate;
	}

	void __not_in_flash_func(pattern_stop_trigger)(int track)
	{
		if (track < 0 || track >= MLR_NUM_TRACKS) return;
		empty_pattern_key_active_[track] = false;
		empty_pattern_key_until_us_[track] = 0;
	}
private:
	uint32_t __not_in_flash_func(gridless_turing_rand12)()
	{
		uint32_t x = gl_turing_rng_state_;
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		gl_turing_rng_state_ = x ? x : 0x6D2B79F5u;
		return (x >> 20) & 0x0FFFu;
	}

	void __not_in_flash_func(gridless_update_turing_cv)()
	{
		static const uint8_t kMajor[12] = {0, 0, 2, 2, 4, 4, 5, 7, 7, 9, 9, 11};
		uint8_t value = (uint8_t)((gl_turing_cells_[0] & 0x03u) |
			((gl_turing_cells_[1] & 0x03u) << 2) |
			((gl_turing_cells_[2] & 0x03u) << 4));
		uint8_t semitone = (uint8_t)(((uint32_t)value * (uint32_t)gl_turing_range_semitones_ + 31u) / 63u);
		uint8_t midi = (uint8_t)(CV_NOTE_BASE_MIDI + (semitone / 12u) * 12u + kMajor[semitone % 12u]);
		if (midi > 127u) midi = 127u;
		gl_turing_cv_midi_ = midi;
		gl_turing_cv_dirty_ = true;
	}

	void __not_in_flash_func(gridless_step_turing)()
	{
		uint16_t probability = gl_turing_probability_raw_;
		bool force_toggle = false;
		if (probability < 15u) {
			probability = 0;
			force_toggle = true;
		} else if (probability > (4095u - 15u)) {
			probability = 4095u;
		}

		uint8_t length = gl_turing_length_;
		if (length < 3u) length = 3u;
		if (length > 8u) length = 8u;

		uint8_t feedback = gl_turing_cells_[length - 1u] & 0x03u;
		for (int i = (int)length - 1; i > 0; i--)
			gl_turing_cells_[i] = gl_turing_cells_[i - 1] & 0x03u;

		uint32_t r = gridless_turing_rand12();
		if (force_toggle)
			feedback = (uint8_t)((~feedback) & 0x03u);
		else if (r > probability)
			feedback = (uint8_t)((~r) & 0x03u);
		gl_turing_cells_[0] = feedback;
		gridless_update_turing_cv();
		gl_turing_clocked_ = true;
	}

	bool __not_in_flash_func(update_cv2_envelope_output)()
	{
		bool was_active = (env_stage_ != ENV_IDLE);
		if (env_stage_ == ENV_ATTACK) {
			env_val_q16_ += env_attack_step_q16_;
			if (env_val_q16_ >= ((int32_t)CV_ENV_PEAK << 16)) {
				env_val_q16_ = (int32_t)CV_ENV_PEAK << 16;
				env_stage_ = env_gate_high_ ? ENV_SUSTAIN : ENV_RELEASE;
			}
		} else if (env_stage_ == ENV_SUSTAIN) {
			env_val_q16_ = (int32_t)CV_ENV_PEAK << 16;
		} else if (env_stage_ == ENV_RELEASE) {
			env_val_q16_ -= env_release_step_q16_;
			if (env_val_q16_ <= 0) {
				env_val_q16_ = 0;
				env_stage_ = ENV_IDLE;
			}
		}

		/* CV2 raw output: (env_val >> 16) - CV2_FLOOR_OFFSET shifts the
		 * rest value to roughly -1 V (assuming +6 V = +2047 raw). Peak is
		 * reduced from +6 V to ~+5 V; calibration not applied. */
		CVOut2((int16_t)((env_val_q16_ >> 16) - CV2_FLOOR_OFFSET));
		return was_active && env_stage_ == ENV_IDLE;
	}

	void __not_in_flash_func(latch_cv2_release_from_raw)(uint16_t raw)
	{
		uint32_t y = raw;
		if (y > 4095u) y = 4095u;
		uint32_t y_sq = (y * y) / 4095u;  /* 0..4095, square-law for musical knob feel */
		uint32_t T_rel = CV_DECAY_MIN_SAMPLES +
			(uint32_t)(((uint64_t)(CV_DECAY_MAX_SAMPLES - CV_DECAY_MIN_SAMPLES) * y_sq) / 4095u);
		if (T_rel < 1u) T_rel = 1u;
		if (env_val_q16_ <= 0) {
			env_release_step_q16_ = 1;
			return;
		}
		env_release_step_q16_ = env_val_q16_ / (int32_t)T_rel;
		if (env_release_step_q16_ < 1) env_release_step_q16_ = 1;
	}

	void __not_in_flash_func(set_cv2_attack_from_raw)(uint16_t raw)
	{
		uint32_t y = raw;
		if (y > 4095u) y = 4095u;
		uint32_t y_sq = (y * y) / 4095u;
		cv_attack_samples_ = CV_ATTACK_MIN_SAMPLES +
			(uint32_t)(((uint64_t)(CV_ATTACK_MAX_SAMPLES - CV_ATTACK_MIN_SAMPLES) * y_sq) / 4095u);
	}

	void __not_in_flash_func(trigger_cv2_envelope)()
	{
		/* CV2 ASR envelope: attack from current value to peak, sustain while
		 * gated, then release to 0 when the gate source drops. */
		env_gate_high_ = true;
		int32_t peak_q16 = (int32_t)CV_ENV_PEAK << 16;
		if (cv_attack_samples_ == 0) {
			env_val_q16_ = peak_q16;
			env_stage_ = ENV_SUSTAIN;
		} else {
			int32_t remaining_q16 = peak_q16 - env_val_q16_;
			if (remaining_q16 <= 0) {
				env_val_q16_ = peak_q16;
				env_stage_ = ENV_SUSTAIN;
				return;
			}
			env_attack_step_q16_ = remaining_q16 / (int32_t)cv_attack_samples_;
			if (env_attack_step_q16_ < 1) env_attack_step_q16_ = 1;
			env_stage_ = ENV_ATTACK;
		}
	}

	void __not_in_flash_func(release_cv2_envelope)()
	{
		env_gate_high_ = false;
		if (env_stage_ == ENV_IDLE) return;
		latch_cv2_release_from_raw((uint16_t)KnobVal(Knob::Y));
		env_stage_ = ENV_RELEASE;
	}

	void process_bottom_master_control()
	{
		int row = MLR_NUM_TRACKS + 1;
		if (row > 7) return;
		if (!grid.keyDown()) return;
		if (grid.lastY() != row) return;

		int max_col = small_grid_ ? 7 : 15;
		int col = grid.lastX();
		if (col < 0) col = 0;
		if (col > max_col) col = max_col;
		uint8_t k = settings_key_at(col);
		if (k == SK_TAKES && !stereo_input()) return;  /* dual mono: dark, nothing */
		if (k != SK_NONE) {
			if (k == SK_SYNC && set_hold_key_ == SK_CLOCK) {
				/* clock held + sync: source auto (Pulse In 1 while its
				 * pulses come in) <-> internal only (service_clock) */
				mlr_clock_auto = mlr_clock_auto ? 0u : 1u;
				set_show_key_ = SK_SRC;
				set_show_samples_ = SETTINGS_SHOW_SAMPLES;
				set_text_ticks_ = 0;
				set_hold_edited_ = true;  /* no outputs toggle on the clock key's release */
				note_settings_changed();
				return;
			}
			if (k == SK_MON && set_hold_key_ == SK_CLOCK) {
				/* clock held + monitor: Pulse Out 1 divider 1 -> 2 -> 4 */
				mlr_clock_div = mlr_clock_div == 1u ? 2u : mlr_clock_div == 2u ? 4u : 1u;
				set_show_key_ = SK_DIV;
				set_show_samples_ = SETTINGS_SHOW_SAMPLES;
				set_text_ticks_ = 0;
				set_hold_edited_ = true;
				note_settings_changed();
				return;
			}
			/* a settings key: held, its name and value show; a tap
			 * toggles it (process_settings_hold) */
			set_hold_key_ = k;
			set_hold_samples_ = 0;
			set_hold_edited_ = false;
			set_text_ticks_ = 0;
			clock_hold_ = k == SK_CLOCK;
			return;
		}

		/* the volume keys: cols 0 .. vol_cols() - 1, loud left, silent right */
		int vol_max = vol_cols() - 1;
		int inv = vol_max - col;
		uint16_t raw = (uint16_t)(((uint32_t)inv * 4095u + (uint32_t)(vol_max / 2)) / (uint32_t)vol_max);
		if (raw > 4095u) raw = 4095u;
		mlr_master_level_raw = raw;
		note_master_level_changed();
		mlr_master_override = true;  /* suppress pattern master events */
		/* Knob Main picks the new level up (service_main_knob), even
		 * while it is turning: the grid wins */
		main_knob_hot_ = 0;

		dispatch_event(MLR_EVT_MASTER, (uint8_t)(raw >> 8), (int8_t)(raw & 0xFF), 0);
	}

	/* The bottom row's right end: the settings keys, right to left clock,
	 * sync, monitor, record mode, flow, takes (8x8: clock, sync, monitor,
	 * flow); the volume keys fill the rest. */
	enum { SK_NONE, SK_CLOCK, SK_SYNC, SK_MON, SK_MODE, SK_FLOW, SK_TAKES, SK_DIV, SK_SRC /* text only */ };

	int settings_keys() const { return small_grid_ ? 4 : 6; }
	int vol_cols() const { return (small_grid_ ? 8 : 16) - settings_keys(); }

	uint8_t settings_key_at(int col) const
	{
		static const uint8_t k16[6] = { SK_CLOCK, SK_SYNC, SK_MON, SK_MODE, SK_FLOW, SK_TAKES };
		static const uint8_t k8[4] = { SK_CLOCK, SK_SYNC, SK_MON, SK_FLOW };
		int r = (small_grid_ ? 7 : 15) - col;
		if (r < 0 || r >= settings_keys()) return SK_NONE;
		return small_grid_ ? k8[r] : k16[r];
	}

	int settings_key_col(uint8_t k) const
	{
		for (int c = vol_cols(); c < (small_grid_ ? 8 : 16); c++)
			if (settings_key_at(c) == k) return c;
		return -1;
	}

	/* A settings key's tap. None is a pattern event. */
	void __not_in_flash("toggle_setting") toggle_setting(uint8_t k)
	{
		switch (k) {
		case SK_CLOCK:
			if (!mlr_clock_on) {
				/* outputs on: the bar restarts with a reset (internal: at
				 * once; external: on Pulse In 1's next pulse) */
				clock_beat_ = 0xFFFFFFFFu;
				clock_count_ = 0;
			}
			mlr_clock_on = mlr_clock_on ? 0u : 1u;
			break;
		case SK_SYNC:
			mlr_clock_sync = mlr_clock_sync ? 0u : 1u;
			break;
		case SK_MON:
			mlr_monitor_mode = (mlr_monitor_mode == MLR_MON_OFF) ? MLR_MON_ALWAYS : MLR_MON_OFF;
			monitor_flash_samples_remaining_ = MONITOR_FLASH_SAMPLES;
			break;
		case SK_MODE:
			/* applies to the next take; one in progress carries on */
			mlr_rec_overdub = (mlr_rec_overdub == MLR_REC_OVERDUB) ? MLR_REC_REPLACE : MLR_REC_OVERDUB;
			break;
		case SK_FLOW:
			/* a take or a listening arm in progress carries on */
			mlr_rec_flow = (mlr_rec_flow == MLR_REC_FLOW_DIRECT) ? MLR_REC_FLOW_SWITCH : MLR_REC_FLOW_DIRECT;
			direct_start_pending_ = false;
			break;
		case SK_TAKES:
			/* the next take, and an armed track's coming one */
			mlr_take_mono = (mlr_take_mono == MLR_TAKE_MONO) ? MLR_TAKE_STEREO : MLR_TAKE_MONO;
			if (arm_plan_track_ >= 0) plan_stereo_take(arm_plan_track_);
			break;
		default:
			return;
		}
		note_settings_changed();
	}

	/* A settings key's hold ends when it is released, or found up (a
	 * missed key-up); a short one that changed nothing toggles the setting,
	 * whose new value then shows for SETTINGS_SHOW_SAMPLES. */
	void __not_in_flash("process_settings_hold") process_settings_hold()
	{
		if (set_hold_key_ != SK_NONE || set_show_samples_) set_text_ticks_++;
		if (set_show_samples_)
			set_show_samples_ = set_show_samples_ > MAIN_CTRL_DIV ? set_show_samples_ - MAIN_CTRL_DIV : 0;
		uint8_t k = set_hold_key_;
		if (k == SK_NONE) return;
		int row = MLR_NUM_TRACKS + 1;
		int col = settings_key_col(k);
		if (set_hold_samples_ < CLOCK_TAP_SAMPLES)
			set_hold_samples_ += MAIN_CTRL_DIV;
		bool released = grid.keyUp() && grid.lastX() == col && grid.lastY() == row;
		if (!released && col >= 0 && grid.held((uint8_t)col, (uint8_t)row)) return;
		if (released && !set_hold_edited_ && set_hold_samples_ < CLOCK_TAP_SAMPLES) {
			toggle_setting(k);
			set_show_key_ = k;
			set_show_samples_ = SETTINGS_SHOW_SAMPLES;
			set_text_ticks_ = 0;
		}
		set_hold_key_ = SK_NONE;
		clock_hold_ = false;
	}

	/* Samples per 16th at the tempo, whole samples so a bar is too and a
	 * synced take loops in step with the clock forever (the tempo off by
	 * at most a few ppm). */
	static uint32_t clock_pulse_samples()
	{
		uint32_t bpm = mlr_clock_bpm;
		return (60u * MLR_SAMPLE_RATE_HZ / CLOCK_PPQN + bpm / 2u) / bpm;
	}

	/* Sync (the bottom row's sync key; the clock always runs): takes start
	 * and stop on bars, CUT presses land on 16ths, play keys on beats,
	 * patterns are whole beats. */
	bool sync_active() const
	{
		return mlr_clock_sync && clock_running();
	}

	/* Every sample: the clock, internal (the tempo) or external (Pulse In
	 * 1's rising edges are the 16ths, Pulse In 2's the reset: the next one
	 * is the bar's first). Pulse Out 1 (outputs on) gives the 16ths, Pulse
	 * Out 2 a reset pulse on the first one after a restart, when the
	 * playing tracks go back to their start too. LED 5 flashes on every
	 * beat (a pulse each would keep it lit), LED 6 with the reset. */
	void __not_in_flash("service_clock") service_clock()
	{
		clock_tick_edge_ = clock_bar_edge_ = false;
		bool tick = false;
		/* auto: Pulse In 1's pulses take over (the first starts a bar);
		 * none for CLOCK_EXT_LOST_SAMPLES (or unplugged, or internal
		 * only): the internal clock runs on at the set tempo */
		bool pulse = false;
		if (clock_in_jack()) {
			if (clock_ext_since_ < CLOCK_EXT_LOST_SAMPLES) clock_ext_since_++;
			pulse = PulseIn1RisingEdge();
			if (pulse) {
				clock_ext_period_ = clock_ext_since_ < CLOCK_EXT_LOST_SAMPLES ? clock_ext_since_ : 0;
				clock_ext_since_ = 0;
			}
		} else {
			clock_ext_since_ = CLOCK_EXT_LOST_SAMPLES;
		}
		bool ext = clock_ext_since_ < CLOCK_EXT_LOST_SAMPLES;
		if (ext != (mlr_clock_ext != 0)) {
			mlr_clock_ext = ext ? 1u : 0u;
			if (ext) {
				clock_beat_ = 0xFFFFFFFFu;  /* this pulse is the bar's first */
			} else {
				clock_ext_period_ = 0;
				clock_count_ = 0;  /* the internal clock ticks at once */
			}
		}
		if (ext) {
			if (PulseIn2RisingEdge()) {  /* the reset: copied to Pulse Out 2 at once */
				clock_beat_ = 0xFFFFFFFFu;
				clock_p2_ = CLOCK_PULSE_SAMPLES;
				clock_ext_reset_ = true;
				if (mlr_clock_on) clock_led2_latch_ = true;
			}
			tick = pulse;
		} else {
			tick = clock_count_ == 0;
			if (tick) clock_count_ = clock_pulse_samples();
			clock_count_--;
		}
		if (tick) {
			clock_beat_++;
			if (clock_beat_ % mlr_clock_div == 0) clock_p1_ = CLOCK_PULSE_SAMPLES;  /* the divider */
			clock_tick_edge_ = true;
			if (clock_beat_ % CLOCK_PPQN == 0 && mlr_clock_on) pulse1_led_latch_ = true;
			if (clock_beat_ % CLOCK_BAR_PULSES == 0) clock_bar_edge_ = true;
			if (clock_beat_ == 0) {
				if (!clock_ext_reset_) {  /* (an external reset already sent it) */
					clock_p2_ = CLOCK_PULSE_SAMPLES;
					if (mlr_clock_on) clock_led2_latch_ = true;
				}
				clock_ext_reset_ = false;
				for (int t = 0; t < MLR_NUM_TRACKS; t++)
					if (mlr_tracks[t].playing)
						mlr_cut(t, mlr_tracks[t].loop_active ? mlr_tracks[t].loop_col_start : 0);
			}
		}
		if (clock_p1_) clock_p1_--;
		if (clock_p2_) clock_p2_--;
	}

	/* The clock always runs (auto falls back to the internal clock). */
	bool clock_running() const
	{
		return !mlr_clock_ext || clock_ext_since_ < CLOCK_EXT_LOST_SAMPLES;
	}

	/* Pulse In 1 is the clock input (auto source, plugged): Pulse In 1's
	 * loop reset and Pulse In 2's record gate are off. */
	bool clock_in_jack()
	{
		return mlr_clock_auto && Connected(Input::Pulse1);
	}

	/* The tempo: set, or measured from Pulse In 1 (0 until two pulses). */
	uint32_t clock_bpm_now() const
	{
		if (!mlr_clock_ext) return mlr_clock_bpm;
		if (!clock_ext_period_ || !clock_running()) return 0;
		uint32_t bpm = (60u * MLR_SAMPLE_RATE_HZ / CLOCK_PPQN + clock_ext_period_ / 2u) / clock_ext_period_;
		return bpm > 255u ? 255u : bpm;
	}

	/* Sync, after the clock: CUT presses land on the 16th; a take asked
	 * to stop stops on the bar, and one that couldn't fit another bar
	 * stops on this one. Clock or sync off: a waiting stop happens now. */
	void __not_in_flash("service_sync") service_sync()
	{
		if (!sync_active()) {
			if (cut_pending_mask_) flush_pending_cuts();
			if (play_pending_mask_) flush_pending_plays();
			if (rec_stop_bar_pending_) {
				rec_stop_bar_pending_ = false;
				if (mlr_rec_track >= 0) mlr_stop_record();
			}
			return;
		}
		if (clock_tick_edge_ && cut_pending_mask_) flush_pending_cuts();
		if (clock_tick_edge_ && play_pending_mask_ && clock_beat_ % CLOCK_PPQN == 0) flush_pending_plays();
		if (!clock_bar_edge_ || mlr_rec_track < 0 || !rec_sync_take_ || mlr_od_track >= 0) return;
		rec_bars_++;
		uint32_t done = mlr_get_rec_progress();
		uint32_t per_bar = done / rec_bars_;
		if (rec_stop_bar_pending_ || done + per_bar > mlr_max_frames(mlr_rec_channels())) {
			rec_stop_bar_pending_ = false;
			mlr_stop_record();
			rec_speed_accum = 0;
		}
	}

	void __not_in_flash("flush_pending_plays") flush_pending_plays()
	{
		uint8_t m = play_pending_mask_;
		play_pending_mask_ = 0;
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			if (m & (1u << t)) group_play_toggle(t);
	}

	void __not_in_flash("flush_pending_cuts") flush_pending_cuts()
	{
		uint8_t m = cut_pending_mask_;
		cut_pending_mask_ = 0;
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			if (m & (1u << t)) group_cut_now(t, cut_pending_col_[t]);
	}

	/* Every take stop but the length limit: with sync on, a fresh take
	 * (not an overdub) records on to the next bar. True = stopped now
	 * (callers reset rec_speed_accum only then: the take still records). */
	bool __not_in_flash("stop_take") stop_take()
	{
		if (sync_active() && rec_sync_take_ && mlr_rec_track >= 0 && mlr_od_track < 0) {
			rec_stop_bar_pending_ = true;
			return false;
		}
		mlr_stop_record();
		return true;
	}

	/* ================================================================ */
	/* Bottom-half rows (rows 8..grid.rows()-1) on a tall grid behave   */
	/* like the row-of-an-empty-track keyboard overlay: each key-down   */
	/* updates CV1 (S&H pitch), fires CV2 envelope + PulseOut1, and     */
	/* arms a 1-second piano-key linger overlay on that row. The bottom */
	/* half has no associated track, no audio playback, and is not      */
	/* recorded into patterns or recalls. Page-agnostic (works the same */
	/* on CUT and REC pages). */
	/* ================================================================ */
	void __not_in_flash("process_extra_rows") process_extra_rows()
	{
		if (!grid.ready() || grid.rows() <= 8) return;
		if (!(grid.keyDown() || grid.keyUp())) return;
		int y = grid.lastY();
		int col = grid.lastX();
		if (grid.keyDown() && !small_grid_ && grid.rows() >= 16 && y == 15 &&
		    ((col == 0 && grid.held(15, 15)) || (col == 15 && grid.held(0, 15)))) {
			extra_keyboard_state_ ^= EXTRA_GUIDE_ENABLED;
			return;
		}
		if (y <= 8 || y >= grid.rows() || y >= 15) return;
		int cs = cut_col_start();
		int ce = cut_col_end();
		if (col < cs || col > ce) return;

		int internal = cut_grid_to_internal(col);
		uint8_t key = (uint8_t)(((y - 8) << 4) | (internal & 0x0F));
		if (grid.keyUp()) {
			if ((extra_keyboard_state_ & EXTRA_PATTERN_KEY_MASK) == key) {
				extra_keyboard_state_ = (uint8_t)((extra_keyboard_state_ & EXTRA_GUIDE_ENABLED) | EXTRA_PATTERN_KEY_NONE);
				dispatch_event(MLR_EVT_CUT_RELEASE, (uint8_t)y, 0, 0);
			}
			return;
		}

		uint8_t prev = (uint8_t)(extra_keyboard_state_ & EXTRA_PATTERN_KEY_MASK);
		if (prev != EXTRA_PATTERN_KEY_NONE)
			dispatch_event(MLR_EVT_CUT_RELEASE, (uint8_t)((prev >> 4) + 8), 0, 0);
		extra_keyboard_state_ = (uint8_t)((extra_keyboard_state_ & EXTRA_GUIDE_ENABLED) | key);
		dispatch_event(MLR_EVT_CUT, (uint8_t)y, (int8_t)internal, 0);
	}

	/* True if any cut-zone key on a bottom-half row is currently held. */
	bool extra_rows_any_held() const
	{
		if (!grid.ready() || grid.rows() <= 8) return false;
		int rmax = grid.rows();
		if (rmax > MONOME_WS_GRID_MAX_Y) rmax = MONOME_WS_GRID_MAX_Y;
		int cs = cut_col_start();
		int ce = cut_col_end();
		uint16_t zone_mask = (uint16_t)(((1u << (ce - cs + 1)) - 1u) << cs);
		for (int row = 9; row < rmax && row < 15; row++) {
			if (grid.heldRowMask((uint8_t)row) & zone_mask)
				return true;
		}
		return false;
	}

	void __not_in_flash("handle_rec_arm_col_press") handle_rec_arm_col_press(int track, int column)
	{
		if (delete_action_held()) {
			mlr_clear_track(track);
			if (rec_armed_track == track) {
				rec_armed_track = -1;
				if (resume_after_arm_track_ == track) resume_after_arm_track_ = -1;
			}
			return;
		}

		int sw_now = SwitchVal();
		bool rec_pos = (sw_now == Switch::Up || sw_now == Switch::Down);
		/* Direct flow, switch in the middle: the arm keys record. */
		bool direct = !rec_pos && mlr_rec_flow == MLR_REC_FLOW_DIRECT;

		/* The row's overdub was stopped and is still finishing its pass: a
		 * tap that would start it turns it back on at once (no wait for the
		 * commit and a whole loop). */
		if ((direct || rec_pos) && mlr_od_track == track && mlr_od_state == MLR_OD_FINISH &&
		    begin_record(track) == REC_STARTED) {
			rec_armed_track = track;
			rec_speed_accum = 0;
			if (direct) rec_auto_gated_ = true;
			else rec_gated = true;
			direct_start_pending_ = false;
			return;
		}

		/* A Direct take (tap or input level) stops on any arm key, and the
		 * tapped row is armed below in the same press (an empty one listens,
		 * one with audio records once the take is flushed). Its own row
		 * keeps the input keys first (unlit key = switch input, other key
		 * held = A+B), so that row stops below. */
		if (rec_auto_gated_ && mlr_rec_track >= 0 && track != mlr_rec_track)
			stop_direct_record();

		/* This tap starts a fresh recording over the track's audio, so its
		 * old header needn't be rewritten for a new input (that would
		 * flush and disarm it). */
		bool direct_take = direct && mlr_rec_track < 0 && rec_armed_track != track &&
		                   mlr_tracks[track].has_content;

		/* The track as it was before this arm (its lane, pending bits): a
		 * refused overdub puts it back (begin_record). */
		if (rec_armed_track != track && mlr_rec_track != track)
			take_arm_snap(track, !direct_take);

		/* 16-wide dual mono: col 0 = In 1, col 1 = In 2, both keys on the row
		 * = A+B. Stereo mode (any grid) and 8x8 grids have one arm key, col 0,
		 * and leave the channel to set_armed_track() / begin_record(). */
		if (GRID_ARM_ALWAYS_AB) {
			if (rec_armed_track != track && mlr_rec_track != track &&
			    mlr_tracks[track].recorded_channel != MLR_CH_AB)
				set_track_recorded_channel(track, MLR_CH_AB, false);  /* the take writes the header */
		} else if (two_arm_keys()) {
			uint8_t ch = mlr_tracks[track].recorded_channel;
			bool other_held = (grid.heldRowMask((uint8_t)(track + 1)) & (1u << (column ^ 1))) != 0;
			/* Hard-panned track, nothing armed/recording, switch in the middle:
			 * the other side's arm key hops it across instead of arming, so
			 * playback carries on. The same side's key still arms. A+B
			 * ignores pan, so it never hops, nor does the A+B key pair. In
			 * Direct flow a tap records that input instead. */
			int pan = mlr_tracks[track].pan;
			bool hop_ok = mlr_pan_enabled && !rec_pos && !direct && rec_armed_track < 0 && mlr_rec_track < 0 &&
			              ch != MLR_CH_AB && !other_held;
			if (hop_ok && pan == -MLR_PAN_STEPS && column == 1) {
				group_set_pan(track, MLR_PAN_STEPS);
				return;
			}
			if (hop_ok && pan == MLR_PAN_STEPS && column == 0) {
				group_set_pan(track, -MLR_PAN_STEPS);
				return;
			}
			if (other_held) {
				/* Hold one arm key, press the other: record In 1 + In 2. An
				 * armed or recording row stays so (a punch-in started by the
				 * first key switches to the sum); otherwise arm it below. */
				pick_lane_od(track, column, true);
				set_track_recorded_channel(track, MLR_CH_AB, !direct_take);
				if (rec_armed_track == track || mlr_rec_track == track) return;
			} else if (rec_armed_track == track && ch != MLR_CH_AB &&
			           ch != (uint8_t)column) {
				pick_lane_od(track, column, false);
				set_track_recorded_channel(track, (uint8_t)column, true);
				return;
			} else if (rec_armed_track != track) {
				pick_lane_od(track, column, false);
				set_track_recorded_channel(track, (uint8_t)column, !direct_take);
			}
			/* Armed A+B (both keys lit): a tap on either key disarms below. */
		}

		/* The Direct take's lit key (either key of an A+B take) stops it. */
		if (rec_auto_gated_ && mlr_rec_track == track) {
			stop_direct_record();
			return;
		}

		if (rec_pos && rec_armed_track < 0 && mlr_rec_track < 0 && !mlr_flushing && take_ready(track) && !rec_limit_latched && rec_start_lockout_samples_ == 0) {
			RecStart r = begin_record(track);
			if (r == REC_STARTED) {
				rec_speed_accum = 0;
				rec_gated = true;
			} else if (r == REC_BUSY && sync_active()) {
				set_armed_track(track);  /* sync: armed, the switch's take starts on the bar */
			}
		} else if (!rec_pos || rec_armed_track >= 0) {
			if (rec_armed_track == track) {
				set_armed_track(-1);
				rec_limit_latched = false;
			} else {
				set_armed_track(track);
				rec_limit_latched = false;
				/* Direct flow: a track with audio records now (ProcessSample
				 * starts it, after any post-take lockout); an empty one
				 * listens for the input. */
				if (direct_take) direct_start_pending_ = true;
			}
		}
	}

	/* Input mode (mlr_input_mode), fixed while the card runs. Stereo: one
	 * arm key on every grid, col 1 (16-wide) is the balance key. */
	bool stereo_input() const
	{
		return mlr_input_mode != MLR_INPUT_DUAL_MONO;
	}

	/* 16-wide dual mono: two arm keys, col 0 = In 1, col 1 = In 2. */
	bool two_arm_keys() const
	{
		return !small_grid_ && !stereo_input();
	}

	/* Overdub mode (16-wide only; 8x8 has no key for it and always
	 * replaces): a take on a track with audio layers onto it. In Replace
	 * mode too when the track was armed with the arm key of the lane it
	 * doesn't play on (lane_od_track_, dual mono): it overdubs as in
	 * Overdub mode, through the same admission (take_ready, begin_record). */
	bool overdub_applies(int track) const
	{
		return (mlr_rec_overdub == MLR_REC_OVERDUB || track == lane_od_track_) && !small_grid_ &&
		       track >= 0 && mlr_tracks[track].has_content;
	}

	/* Dual mono: the lane (0 = Out 1, 1 = Out 2) a mono track with audio
	 * plays on: its pan's side (the recorded lane when pan is off); -1 for
	 * A+B, a centred pan or a stereo track. */
	int play_lane(int track) const
	{
		const mlr_track_t *tr = &mlr_tracks[track];
		if (!tr->has_content || tr->channels > 1u || tr->recorded_channel == MLR_CH_AB) return -1;
		if (!mlr_pan_enabled) return tr->recorded_channel;
		return tr->pan < 0 ? 0 : tr->pan > 0 ? 1 : -1;
	}

	/* Replace mode, 16-wide dual mono: an arm key pressed on a track with
	 * audio (not while its take runs). The other lane's key arms an
	 * overdub that moves the track to that lane, as in Overdub mode; the
	 * lane's own key, or both keys (A+B), a replacing take. */
	void __attribute__((noinline)) __not_in_flash("pick_lane_od") pick_lane_od(int track, int column, bool ab)
	{
		if (mlr_rec_overdub == MLR_REC_OVERDUB || mlr_rec_track == track) return;
		int lane = play_lane(track);
		if (!ab && lane >= 0 && column != lane) {
			lane_od_track_ = track;
			mlr_lane_pan_pending[track] = 1;  /* the overdub start moves it */
		} else if (lane_od_track_ == track) {
			lane_od_track_ = -1;
		}
	}

	/* A fresh take is written to the spare slot, so it waits until core 1
	 * has erased it (after the last take or copy); an overdub writes the
	 * track in place. Busy is shown like the wait for a flush: the take
	 * starts as soon as it may, the armed key flickering meanwhile. The
	 * spare is asked for the channels the take records (begin_record): in
	 * stereo mode a take from one plugged input is mono, and a stereo take
	 * waits for more of the spare's erase (card run 8: a mono REC_START
	 * held off past 2 s while rec_state said a mono take may start). */
	bool __attribute__((noinline)) __not_in_flash("take_ready") take_ready(int track)
	{
		return overdub_applies(track) || mlr_take_ready(take_channels(track));
	}

	/* Channels a fresh take on `track` records now: 1 in dual mono; in
	 * stereo mode the armed plan (plan_stereo_take), else 1 with exactly
	 * one input plugged or mono takes on, 2 with both or neither. */
	uint32_t __attribute__((noinline)) __not_in_flash("take_channels") take_channels(int track)
	{
		if (!stereo_input()) return 1u;
		if (arm_plan_track_ == track) return arm_plan_ch_;
		if (mlr_take_mono == MLR_TAKE_MONO) return 1u;
		return Connected(Input::Audio1) != Connected(Input::Audio2) ? 1u : 2u;
	}

	/* REC page, 16-wide: this row's cols 2-6 set the dub level (Overdub
	 * mode, the row armed or overdubbing). */
	bool dub_row(int track) const
	{
		return overdub_applies(track) && (rec_armed_track == track || mlr_od_track == track);
	}

	enum RecStart { REC_STARTED, REC_BUSY, REC_REFUSED };

	/* Sync: a fresh take on this track may not start on this sample (no
	 * bar yet, or a take still recording on to its bar). Marks the wait
	 * for the arm key's flicker (renewed while the start is retried). */
	bool sync_bar_wait(int track)
	{
		if (mlr_rec_track < 0 && (!sync_active() || clock_bar_edge_)) return false;
		bar_wait_track_ = (int8_t)track;
		bar_wait_samples_ = 4u * MAIN_CTRL_DIV;
		return true;
	}

	/* Every record start: an overdub session in Overdub mode, else a fresh
	 * recording. Busy = an overdub is still finishing its pass (try again
	 * later); refused = the track can't take an overdub as it plays now
	 * (speed, reverse, loop, rotation, gate, < 2 s): it carries on as is and
	 * its arm key flickers. */
	RecStart __attribute__((noinline)) __not_in_flash("begin_record") begin_record(int track)
	{
		if (overdub_applies(track) && mlr_overdub_resume(track)) {  /* stopped, still finishing: on again */
			arm_snap_track_ = -1;
			return REC_STARTED;
		}
		if (mlr_od_state != MLR_OD_IDLE) return REC_BUSY;
		if (overdub_applies(track)) {
			if (mlr_flushing || mlr_copying) return REC_BUSY;
			if (mlr_overdub_start(track)) {
				arm_snap_track_ = -1;
				rec_sync_take_ = false;  /* overdubs aren't bar-synced */
				rec_stop_bar_pending_ = false;
				return REC_STARTED;
			}
			refuse_flash_track_ = track;
			refuse_flash_samples_remaining_ = REFUSE_FLASH_SAMPLES;
			if (arm_snap_track_ == track) restore_arm_snap(track);
			return REC_REFUSED;
		}
		/* sync: a fresh take starts on a bar (callers try again every
		 * sample), and not before a take waiting for its bar has stopped */
		if (sync_bar_wait(track)) return REC_BUSY;
		rec_sync_take_ = sync_active();
		rec_bars_ = 0;
		rec_stop_bar_pending_ = false;
		arm_snap_track_ = -1;
		/* the spare slot is still being erased (too little of it for the
		 * take to write behind the erase, mlr_take_ready): the armed key
		 * flickers and the take starts once it may */
		if (!stereo_input()) {
			if (!mlr_take_ready(1)) return REC_BUSY;
			mlr_start_record(track);
			return REC_STARTED;
		}
		/* Stereo mode: In 1 -> L and In 2 -> R, or a mono take from the one
		 * input that was plugged when the track was armed (decided then, or
		 * now for a track started without arming); balance / pan centred.
		 * ProcessSample feeds the inputs. */
		if (arm_plan_track_ != track) plan_stereo_take(track);
		if (!mlr_take_ready(arm_plan_ch_)) return REC_BUSY;
		uint8_t ch = arm_plan_ch_, src = arm_plan_src_;
		arm_plan_track_ = -1;
		mlr_start_record_ch(track, ch);
		if (mlr_rec_track == track) {
			mlr_set_recorded_channel(track, ch > 1 ? (uint8_t)MLR_CH_A : src);
			mlr_set_pan(track, 0);
		}
		return REC_STARTED;
	}

	/* Stereo mode: what a take on `track` records, decided when it is armed
	 * and kept for the take: exactly one input plugged = a mono take from
	 * it; both or neither = stereo, or with mono takes on (bottom row col 10) a
	 * mono take of In 1 + In 2 summed (A+B: centred, pan ignored). */
	void plan_stereo_take(int track)
	{
		bool a1 = Connected(Input::Audio1);
		bool a2 = Connected(Input::Audio2);
		bool mono = mlr_take_mono == MLR_TAKE_MONO;
		arm_plan_ch_ = (a1 != a2 || mono) ? 1u : 2u;
		arm_plan_src_ = (a1 != a2) ? (a2 ? (uint8_t)MLR_CH_B : (uint8_t)MLR_CH_A)
		              : mono ? (uint8_t)MLR_CH_AB : (uint8_t)MLR_CH_A;
		arm_plan_track_ = (int8_t)track;
	}

	/* The monitor of track t hears In 1 / In 2 as L / R: stereo mode, and a
	 * stereo take armed or running, or an overdub of a stereo track. */
	bool monitor_stereo(int t) const
	{
		if (!stereo_input() || t < 0) return false;
		if (mlr_od_track == t || (rec_armed_track == t && overdub_applies(t)))
			return mlr_tracks[t].channels > 1;
		if (mlr_rec_track == t) return mlr_rec_channels() > 1u;
		if (arm_plan_track_ == t) return arm_plan_ch_ > 1;
		return false;
	}

	/* Direct flow: start a take on the armed track. Same path as a Pulse In 2
	 * start; the switch never stops it (rec_auto_gated_), an arm key does. */
	void __not_in_flash("start_direct_record") start_direct_record(int track)
	{
		/* an overdub is finishing: retry (its own track: begin_record turns it on again) */
		if (mlr_od_state != MLR_OD_IDLE && !(mlr_od_track == track && mlr_od_state == MLR_OD_FINISH)) return;
		/* sync: a fresh take waits for its bar (or for a take still
		 * recording on to its bar) with the track as it is */
		if (!overdub_applies(track) && sync_bar_wait(track)) return;
		if (resume_after_arm_track_ == track)
			resume_after_arm_track_ = -1;
		/* an overdub plays on through the take */
		if (!overdub_applies(track) && mlr_tracks[track].playing)
			mlr_stop_track(track);
		RecStart r = begin_record(track);
		if (r == REC_BUSY) return;  /* tried again next sample */
		direct_start_pending_ = false;
		autorec_crossed_ = false;
		if (r == REC_STARTED) {
			rec_speed_accum = 0;
			rec_auto_gated_ = true;
		} else {
			rec_armed_track = -1;  /* refused: leave the track as it is */
		}
	}

	void __not_in_flash("stop_direct_record") stop_direct_record()
	{
		if (stop_take()) rec_speed_accum = 0;
		rec_auto_gated_ = false;
		direct_start_pending_ = false;
	}

	/* Direct flow, 16-wide: both arm keys tapped on a row with audio (it
	 * entered pan mode, see process_pan_gesture): record A+B now. */
	void __not_in_flash("direct_ab_tap") direct_ab_tap(int track)
	{
		int sw_now = SwitchVal();
		if (sw_now == Switch::Up || sw_now == Switch::Down) return;
		if (rec_armed_track >= 0 || mlr_rec_track >= 0 || mlr_flushing || delete_action_held()) return;
		take_arm_snap(track, false);  /* a refused overdub puts the lane back */
		set_track_recorded_channel(track, MLR_CH_AB, false);  /* the take writes a new header */
		set_armed_track(track);
		rec_limit_latched = false;
		if (mlr_tracks[track].has_content) direct_start_pending_ = true;
	}

	void process_delete_reset_hold()
	{
		if (!delete_held()) {
			delete_reset_hold_samples_ = 0;
			delete_reset_fired_ = false;
			return;
		}
		if (delete_reset_fired_)
			return;
		if (mlr_rec_track >= 0 || mlr_flushing || mlr_scene_saving) {
			delete_reset_hold_samples_ = 0;
			return;
		}

		if (delete_reset_hold_samples_ < DELETE_RESET_HOLD_SAMPLES)
			delete_reset_hold_samples_ += MAIN_CTRL_DIV;
		if (delete_reset_hold_samples_ < DELETE_RESET_HOLD_SAMPLES)
			return;

		mlr_scene_reset_params_to_defaults();
		if (stereo_input()) {
			/* stereo: balance back to centre, not to a lane's side */
			for (int t = 0; t < MLR_NUM_TRACKS; t++)
				mlr_set_pan(t, 0);
		}
		mlr_scene_save_start();

		rec_armed_track = -1;
		resume_after_arm_track_ = -1;
		rec_limit_latched = false;
		group_gesture_mask_ = 0;
		group_gesture_committed_ = false;
		group_flash_mask_ = 0;
		group_flash_samples_remaining_ = 0;
		reset_copy_gesture();
		copy_arm_suppress_event_ = false;
		copy_flash_mask_ = 0;
		copy_flash_samples_remaining_ = 0;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			play_col_armed[t] = false;
			play_col_hold_time[t] = 0;
			gate_entered[t] = false;
			release_gated_choke_pauses(t);
		}
		armed_mask_ = 0;

		delete_reset_flash_samples_remaining_ = DELETE_RESET_FLASH_SAMPLES;
		delete_reset_fired_ = true;
	}

	void resume_armed_track_if_needed(int track)
	{
		if (track < 0 || track >= MLR_NUM_TRACKS) return;
		if (resume_after_arm_track_ != track) return;
		resume_after_arm_track_ = -1;

		if (!mlr_tracks[track].has_content || mlr_tracks[track].playing)
			return;

		int col = mlr_get_column(track);
		if (col < 0) col = 0;
		if (col >= MLR_GRID_COLS) col = MLR_GRID_COLS - 1;
		mlr_cut(track, col);
	}

	/* The track as it is before an arm key moves its lane (persist: the
	 * restore rewrites the header). */
	void __attribute__((noinline)) take_arm_snap(int track, bool persist)
	{
		const mlr_track_t *tr = &mlr_tracks[track];
		arm_snap_track_ = (int8_t)track;
		arm_snap_ch_ = tr->recorded_channel;
		arm_snap_lane_pan_ = mlr_lane_pan_pending[track] != 0;
		arm_snap_user_chosen_ = tr->channel_user_chosen;
		arm_snap_persist_ = persist;
	}

	/* A refused overdub leaves the track as it was before it was armed:
	 * the arm key had switched its lane (header too, unless a Direct take
	 * was to write it) and set the lane pan for the overdub start. */
	void __attribute__((noinline)) restore_arm_snap(int track)
	{
		mlr_track_t *tr = &mlr_tracks[track];
		if (tr->recorded_channel != arm_snap_ch_ || tr->channel_swap_pending)
			set_track_recorded_channel(track, arm_snap_ch_, arm_snap_persist_);
		mlr_lane_pan_pending[track] = arm_snap_lane_pan_;
		tr->channel_user_chosen = arm_snap_user_chosen_;
		arm_snap_track_ = -1;
	}

	void __not_in_flash("set_track_recorded_channel") set_track_recorded_channel(int track, uint8_t channel, bool persist_existing)
	{
		if (track < 0 || track >= MLR_NUM_TRACKS) return;
		channel = mlr_channel_clamp(channel);
		bool changed = (mlr_tracks[track].recorded_channel != channel);
		mlr_set_recorded_channel(track, channel);
		mlr_tracks[track].channel_user_chosen = true;
		if (changed)
			dispatch_event(MLR_EVT_CHANNEL, (uint8_t)track, (int8_t)channel, 0);
		if (changed && persist_existing && mlr_tracks[track].has_content)
			mlr_rewrite_track_header(track);
	}

	void set_armed_track(int track)
	{
		if (track < -1 || track >= MLR_NUM_TRACKS) return;

		if (track == rec_armed_track) {
			resume_armed_track_if_needed(track);
			rec_armed_track = -1;
			direct_start_pending_ = false;
			return;
		}

		if (rec_armed_track >= 0)
			resume_armed_track_if_needed(rec_armed_track);

		/* Direct flow: a fresh arm listens from silence, after the hold-off.
		 * The listen state is reset before the track is published: the
		 * audio callback can run between the two and must never see the new
		 * track with the last arm's envelope or crossing. */
		direct_start_pending_ = false;
		autorec_env_q12_ = 0;
		autorec_holdoff_samples_ = AUTOREC_HOLDOFF_SAMPLES;
		autorec_crossed_ = false;
		__dmb();
		rec_armed_track = track;

		/* Plug auto-detect: if the user has not explicitly picked a channel
		 * for this track, and exactly one of Audio1/Audio2 is connected,
		 * auto-select that channel. With both plugged, 8x8 grids (one arm
		 * key, no way to pick) record A+B; 16-wide grids, and neither
		 * plugged, leave the track's previous recorded_channel in place.
		 * The setter keeps the A+B unity gains in step. */
		if (track >= 0 && GRID_ARM_ALWAYS_AB) {
			if (mlr_tracks[track].recorded_channel != MLR_CH_AB)
				mlr_set_recorded_channel(track, MLR_CH_AB);
		} else if (track >= 0 && stereo_input()) {
			/* Stereo: a take records both inputs as L / R, or mono from the
			 * one input plugged now (begin_record). */
			plan_stereo_take(track);
		} else if (track >= 0 && !mlr_tracks[track].channel_user_chosen) {
			/* Dual mono: the plugged input. Only an arm key moves a track
			 * with audio for its overdub; the auto-pick leaves it where it
			 * plays. */
			bool a1 = Connected(Input::Audio1);
			bool a2 = Connected(Input::Audio2);
			uint8_t lane_pan = mlr_lane_pan_pending[track];
			if (a1 && a2 && small_grid_) mlr_set_recorded_channel(track, MLR_CH_AB);
			else if (a1 && !a2)          mlr_set_recorded_channel(track, MLR_CH_A);
			else if (!a1 && a2)          mlr_set_recorded_channel(track, MLR_CH_B);
			mlr_lane_pan_pending[track] = lane_pan;
		}
	}

	/* ================================================================ */
	/* Track-group helpers                                              */
	/* ================================================================ */

	/* Apply a fresh group membership. Only populated tracks are eligible;
	 * each included track leaves its previous group (the rest of which stays
	 * together) and joins new_mask. */
	void __not_in_flash("set_group") set_group(uint8_t new_mask)
	{
		uint8_t groupable_mask = 0;
		int popcount = 0;
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if ((new_mask & (1u << u)) && mlr_tracks[u].has_content) {
				groupable_mask |= (uint8_t)(1u << u);
				popcount++;
			}
		}
		if (popcount < 2) return;
		new_mask = groupable_mask;

		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if (!(new_mask & (1u << u))) continue;
			uint8_t self = (uint8_t)(1u << u);
			uint8_t old = mlr_track_groups[u];
			if (old == self) continue;
			uint8_t remainder = (uint8_t)(old & ~self);
			for (int v = 0; v < MLR_NUM_TRACKS; v++) {
				if (remainder & (1u << v))
					mlr_track_groups[v] = remainder;
			}
			mlr_track_groups[u] = self;
		}
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if (new_mask & (1u << u))
				mlr_track_groups[u] = new_mask;
		}
		mlr_scene_save_start();
	}

	/* Dissolve the group containing track t. Returns the prior mask so
	 * callers can drive a confirmation blink across former members. */
	uint8_t __not_in_flash("dissolve_group") dissolve_group(int t)
	{
		if (t < 0 || t >= MLR_NUM_TRACKS) return 0;
		uint8_t old = mlr_track_groups[t];
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if (old & (1u << u)) {
				mlr_track_groups[u] = (uint8_t)(1u << u);
			}
		}
		return old;
	}

	bool __not_in_flash("dissolve_group_if_delete_touch") dissolve_group_if_delete_touch(int t)
	{
		if (!delete_action_held() || t < 0 || t >= MLR_NUM_TRACKS) return false;
		uint8_t old_mask = mlr_track_groups[t];
		int popcount = 0;
		for (int u = 0; u < MLR_NUM_TRACKS; u++)
			if (old_mask & (1u << u)) popcount++;
		if (popcount < 2) return false;

		dissolve_group(t);
		mlr_scene_save_start();
		group_flash_mask_ = old_mask;
		group_flash_samples_remaining_ = GROUP_FLASH_DISSOLVE_SAMPLES;
		group_flash_period_ = GROUP_FLASH_DISSOLVE_PERIOD;
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if (!(old_mask & (1u << u))) continue;
			play_col_armed[u] = false;
			play_col_hold_time[u] = 0;
			gate_entered[u] = false;
			release_gated_choke_pauses(u);
		}
		armed_mask_ &= (uint8_t)~old_mask;
		return true;
	}

	/* When DELETE is held, find the currently-highlighted group (cycled over
	 * time). Returns 0 if no multi-member groups exist. */
	uint8_t __not_in_flash("cycled_group_mask") cycled_group_mask()
	{
		uint8_t seen[MLR_NUM_TRACKS];
		int n = 0;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			uint8_t m = mlr_track_groups[t];
			if (m == (uint8_t)(1u << t)) continue;
			bool dup = false;
			for (int i = 0; i < n; i++) if (seen[i] == m) { dup = true; break; }
			if (!dup) seen[n++] = m;
		}
		if (n == 0) return 0;
		int idx = (gate_pulse / GROUP_CYCLE_TICKS) % n;
		return seen[idx];
	}

	bool __not_in_flash("track_gate_paused") track_gate_paused(int track) const
	{
		if (track < 0 || track >= MLR_NUM_TRACKS) return false;
		uint8_t bit = (uint8_t)(1u << track);
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if (gated_choke_pause_mask_[u] & bit)
				return true;
		}
		return false;
	}

	void __not_in_flash("pause_other_group_members_for_gate") pause_other_group_members_for_gate(int t)
	{
		if (t < 0 || t >= MLR_NUM_TRACKS) return;
		uint8_t mask = mlr_track_groups[t];
		uint8_t paused = 0;
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if (u == t) continue;
			if (!(mask & (1u << u))) continue;
			if (!mlr_tracks[u].playing) continue;
			mlr_tracks[u].playing = false;
			paused |= (uint8_t)(1u << u);
		}
		gated_choke_pause_mask_[t] |= paused;
	}

	void __not_in_flash("release_gated_choke_pauses") release_gated_choke_pauses(int t)
	{
		if (t < 0 || t >= MLR_NUM_TRACKS) return;
		uint8_t mask = gated_choke_pause_mask_[t];
		gated_choke_pause_mask_[t] = 0;
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if ((mask & (1u << u)) && !track_gate_paused(u))
				mlr_tracks[u].playing = true;
		}
	}

	/* --- Group-aware action helpers. Grouped tracks behave as a single
	 *     choke voice: starting one track stops all other members of its
	 *     group. Parameter changes (speed/reverse/volume) and loops apply
	 *     only to the tapped track — there is no in-sync broadcast mode. */

	/* CUT press: with sync on it lands on the next 16th (not gate-mode
	 * tracks: their release must follow the press). */
	void __not_in_flash("group_cut") group_cut(int t, int col)
	{
		if (sync_active() && !mlr_gate_mode[t]) {
			cut_pending_col_[t] = (uint8_t)col;
			cut_pending_mask_ |= (uint8_t)(1u << t);
			return;
		}
		group_cut_now(t, col);
	}

	void __not_in_flash("group_cut_now") group_cut_now(int t, int col)
	{
		if (mlr_gate_mode[t]) {
			mlr_clear_loop(t);
			mlr_cut(t, col);
			pause_other_group_members_for_gate(t);
		} else {
			bool had_loop = mlr_tracks[t].loop_active;
			mlr_choke_group_cut(t, col);
			if (had_loop && !mlr_tracks[t].loop_active)
				note_settings_changed();  /* cutting out of a loop clears it */
		}
		dispatch_event(MLR_EVT_CUT, (uint8_t)t, (int8_t)col, 0);
	}

	void __not_in_flash("group_set_loop") group_set_loop(int t, int a, int b)
	{
		if (!mlr_tracks[t].has_content) return;
		if (mlr_gate_mode[t]) {
			mlr_set_loop(t, a, b);
			pause_other_group_members_for_gate(t);
		} else {
			mlr_choke_group_set_loop(t, a, b);
		}
		dispatch_event(MLR_EVT_LOOP, (uint8_t)t, (int8_t)a, (int8_t)b);
		note_settings_changed();
	}

	void __not_in_flash("group_set_speed") group_set_speed(int t, int speed)
	{
		mlr_set_speed(t, speed);
		dispatch_event(MLR_EVT_SPEED, (uint8_t)t, (int8_t)speed, 0);
		note_settings_changed();
	}

	void __not_in_flash("group_set_reverse") group_set_reverse(int t, bool reverse)
	{
		mlr_set_reverse(t, reverse);
		dispatch_event(MLR_EVT_REVERSE, (uint8_t)t, reverse ? 1 : 0, 0);
		note_settings_changed();
	}

	void __not_in_flash("group_set_volume") group_set_volume(int t, int slot)
	{
		mlr_set_volume(t, slot);
		dispatch_event(MLR_EVT_VOLUME, (uint8_t)t, (int8_t)slot, 0);
		note_settings_changed();
	}

	void __not_in_flash("group_set_pan") group_set_pan(int t, int pan)
	{
		if (mlr_tracks[t].pan == pan) return;
		mlr_set_pan(t, pan);
		dispatch_event(MLR_EVT_PAN, (uint8_t)t, (int8_t)pan, 0);
		note_settings_changed();
	}

	void __not_in_flash("group_set_lpf") group_set_lpf(int t, int slot)
	{
		/* (the knob can leave a track between keys: still set the key) */
		if (mlr_tracks[t].lpf_slot == slot && mlr_tracks[t].lpf_target == ((uint32_t)slot << 20)) return;
		mlr_set_lpf(t, slot);
		dispatch_event(MLR_EVT_LPF, (uint8_t)t, (int8_t)slot, 0);
		note_settings_changed();
	}

	/* REC page reverse keys (16-wide): a short tap with no cutoff change
	 * toggles reverse on release; holding just shows the filter. Any number
	 * of rows can be held at once, each timed on its own. */
	void __not_in_flash("process_lpf_hold") process_lpf_hold()
	{
		uint8_t mask = lpf_hold_mask_;
		if (!mask) return;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (!(mask & (1u << t))) continue;
			if (lpf_hold_samples_[t] < LPF_TAP_SAMPLES)
				lpf_hold_samples_[t] += MAIN_CTRL_DIV;
			bool released = grid.keyUp() && grid.lastX() == 7 && grid.lastY() - 1 == t;
			if (released) {
				if (!(lpf_edited_mask_ & (1u << t)) && lpf_hold_samples_[t] < LPF_TAP_SAMPLES)
					group_set_reverse(t, !mlr_get_reverse(t));  /* a change still landing counts */
			} else if (grid.held(7, (uint8_t)(t + 1))) {
				continue;
			}
			/* released (or its key-up was missed): end this row's hold */
			mask &= (uint8_t)~(1u << t);
		}
		lpf_hold_mask_ = mask;
	}

	/* Knob Main: the master volume; while reverse keys are held on the REC
	 * page, those rows' cutoff (left = darkest, right = open, continuous;
	 * not CV In 2's filter targets while it is plugged); while balance keys
	 * are held (stereo, col 1), those rows' level (left = silent, right =
	 * +3 dB, continuous); while the clock key is held, the tempo (no
	 * pickup: relative, from the tempo as it is, MLR_CLOCK_BPM_MIN to
	 * MLR_CLOCK_BPM_MAX). Pickup, for the rest: the knob changes a value only once it has
	 * reached it (come within KNOB_PICKUP_WINDOW or crossed it), so nothing
	 * ever jumps, also after the grid, a pattern or a recall moved it or the
	 * knob was off doing another job. */
	enum { KNOB_JOB_MASTER, KNOB_JOB_FILTER, KNOB_JOB_LEVEL, KNOB_JOB_TEMPO };

	uint8_t knob_filter_mask()
	{
		uint8_t mask = lpf_hold_mask_;
		if (mask && mlr_cv2_mode == MLR_CV2_MODE_FILTER && cv_in_connected(1))
			mask &= (uint8_t)~cv_target_mask(mlr_cv2_target);
		return mask;
	}

	static int lpf_pos_to_knob(uint32_t pos)
	{
		return (int)(((pos >> 8) * 4095u) / ((uint32_t)MLR_LPF_OPEN << 12));
	}

	static int bpm_to_knob(uint8_t bpm)
	{
		return (int)(((uint32_t)(bpm - MLR_CLOCK_BPM_MIN) * 4095u + (MLR_CLOCK_BPM_MAX - MLR_CLOCK_BPM_MIN) / 2u) /
		             (MLR_CLOCK_BPM_MAX - MLR_CLOCK_BPM_MIN));
	}

	static int level_to_knob(uint16_t frac)
	{
		return (int)(((uint32_t)frac * 4095u + MLR_VOL_FRAC_MAX / 2u) / MLR_VOL_FRAC_MAX);
	}

	/* The levels the knob set during a balance hold go into patterns once,
	 * when the hold ends (a sweep would fill a pattern), and get saved. */
	void __not_in_flash("knob_level_hold_done") knob_level_hold_done()
	{
		uint8_t rows = main_knob_level_rows_;
		main_knob_level_rows_ = 0;
		if (!rows) return;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (!(rows & (1u << t))) continue;
			uint16_t frac = mlr_tracks[t].volume_target;
			dispatch_event(MLR_EVT_VOLUME_FINE, (uint8_t)t, (int8_t)(frac & 0xFFu), (int8_t)(frac >> 8));
		}
		note_settings_changed();
	}

	void __not_in_flash("service_main_knob") service_main_knob()
	{
		int knob = KnobVal(Knob::Main);
		if (main_knob_hot_) main_knob_hot_--;
		/* the clock key held: the tempo job; any reverse key held: the
		 * filter job, even when CV In 2 owns all the held rows (then the
		 * knob does nothing, and the volume stays); else any balance key
		 * held: the level job */
		uint8_t job = clock_hold_ ? KNOB_JOB_TEMPO
		            : lpf_hold_mask_ ? KNOB_JOB_FILTER
		            : bal_hold_mask_ ? KNOB_JOB_LEVEL : KNOB_JOB_MASTER;
		bool hold = job != KNOB_JOB_MASTER;
		uint8_t rows = job == KNOB_JOB_FILTER ? knob_filter_mask()
		             : job == KNOB_JOB_LEVEL ? bal_hold_mask_
		             : job == KNOB_JOB_TEMPO ? 1u : 0;  /* the tempo: no rows, just go on */
		if (job != main_knob_job_) {  /* other job: pick its value up first */
			if (main_knob_job_ == KNOB_JOB_LEVEL) knob_level_hold_done();
			main_knob_job_ = job;
			main_knob_attached_ = false;
			main_knob_side_ = 0;
			if (job == KNOB_JOB_TEMPO) {
				/* the tempo moves with the knob from where it is (relative:
				 * no pickup, no jump) */
				main_knob_hold_wrote_ = false;
				main_knob_attached_ = true;
				main_knob_wrote_ = bpm_to_knob(mlr_clock_bpm);
				main_knob_last_raw_ = knob;
				tempo_knob_acc_ = 0;
			} else if (hold) {
				main_knob_hold_wrote_ = false;
			} else if (!main_knob_hold_wrote_ && (int)mlr_master_level_raw == main_knob_master_) {
				/* back from a hold that set nothing, the volume untouched
				 * meanwhile: the knob keeps it if it is still close (turned a
				 * little during a quick tap), with no fresh pickup */
				int d = knob - main_knob_master_;
				if ((d < 0 ? -d : d) <= KNOB_REATTACH_WINDOW) {
					main_knob_attached_ = true;
					main_knob_wrote_ = main_knob_master_;
					main_knob_last_raw_ = knob;
				}
			}
		}
		if (hold && !rows) {  /* every held row follows CV In 2 */
			main_knob_wrote_ = -1;
			main_knob_last_raw_ = knob;
			return;
		}
		int first = 0;
		while (hold && !(rows & (1u << first))) first++;
		int value = job == KNOB_JOB_FILTER ? lpf_pos_to_knob(mlr_tracks[first].lpf_target)
		          : job == KNOB_JOB_LEVEL ? level_to_knob(mlr_tracks[first].volume_target)
		          : job == KNOB_JOB_TEMPO ? bpm_to_knob(mlr_clock_bpm)
		          : (int)mlr_master_level_raw;
		if (value != main_knob_wrote_) {
			if (!hold && main_knob_attached_ && main_knob_hot_) {
				/* a pattern or recall master step while the knob is turning:
				 * the knob keeps the volume (and sets it now) */
				main_knob_last_raw_ = -1;
			} else {
				/* moved by something else (attached), or the value moved
				 * past a resting knob (detached): neither counts as the knob
				 * reaching it */
				main_knob_attached_ = false;
				main_knob_side_ = 0;
				main_knob_wrote_ = value;
			}
		}
		if (!main_knob_attached_) {
			int d = knob - value;
			int8_t side = d > 0 ? 1 : (d < 0 ? -1 : 0);
			bool crossed = main_knob_side_ && side != main_knob_side_;
			if ((d < 0 ? -d : d) <= KNOB_PICKUP_WINDOW || crossed) {
				main_knob_attached_ = true;
				main_knob_wrote_ = value;
				/* crossing it is a move: take the knob's reading now. A knob
				 * already resting at it writes nothing until it really moves,
				 * so a reverse tap there stays a tap. */
				main_knob_last_raw_ = crossed ? -1 : knob;
			} else {
				main_knob_side_ = side;
			}
		}
		/* holds follow real moves only: ADC noise would keep re-solving the
		 * filter and mark a reverse tap as a cutoff edit */
		int moved = main_knob_last_raw_ < 0 ? 4095 : knob - main_knob_last_raw_;
		if (moved < 0) moved = -moved;
		if (main_knob_attached_ && moved > (hold ? KNOB_FILTER_DEADBAND : 0)) {
			if (job == KNOB_JOB_FILTER) {
				uint8_t slot0[MLR_NUM_TRACKS];
				for (int t = 0; t < MLR_NUM_TRACKS; t++) slot0[t] = mlr_tracks[t].lpf_slot;
				uint32_t pos = (((uint32_t)knob * ((uint32_t)MLR_LPF_OPEN << 12)) / 4095u) << 8;  /* 0 .. MLR_LPF_OPEN << 20 */
				mlr_set_lpf_pos_mask(rows, pos);
				main_knob_wrote_ = lpf_pos_to_knob(mlr_tracks[first].lpf_target);
				main_knob_hold_wrote_ = true;
				lpf_edited_mask_ |= rows;  /* the hold set a cutoff: no reverse toggle */
				/* saves and patterns keep the nearest key (each held row:
				 * the knob can move rows that sat at other cutoffs) */
				bool changed = false;
				for (int t = 0; t < MLR_NUM_TRACKS; t++) {
					if (!(rows & (1u << t)) || mlr_tracks[t].lpf_slot == slot0[t]) continue;
					dispatch_event(MLR_EVT_LPF, (uint8_t)t, (int8_t)mlr_tracks[t].lpf_slot, 0);
					changed = true;
				}
				if (changed) note_settings_changed();
			} else if (job == KNOB_JOB_LEVEL) {
				uint16_t frac = (uint16_t)(((uint32_t)knob * MLR_VOL_FRAC_MAX + 2047u) / 4095u);
				for (int t = 0; t < MLR_NUM_TRACKS; t++)
					if (rows & (1u << t)) mlr_set_volume_frac(t, frac);
				main_knob_wrote_ = level_to_knob(mlr_tracks[first].volume_target);
				main_knob_hold_wrote_ = true;
				main_knob_level_rows_ |= rows;
			} else if (job == KNOB_JOB_TEMPO && !mlr_clock_ext) {  /* external: the pulses set it */
				/* relative: one BPM per KNOB_PER_BPM of travel, from the
				 * tempo as it is (a full turn is about 128 BPM) */
				if (main_knob_last_raw_ >= 0) tempo_knob_acc_ += knob - main_knob_last_raw_;
				int steps = tempo_knob_acc_ / KNOB_PER_BPM;
				tempo_knob_acc_ -= steps * KNOB_PER_BPM;
				int b = (int)mlr_clock_bpm + steps;
				if (b < (int)MLR_CLOCK_BPM_MIN || b > (int)MLR_CLOCK_BPM_MAX) {
					b = b < (int)MLR_CLOCK_BPM_MIN ? (int)MLR_CLOCK_BPM_MIN : (int)MLR_CLOCK_BPM_MAX;
					tempo_knob_acc_ = 0;  /* at the end: turning back moves it at once */
				}
				uint8_t bpm = (uint8_t)b;
				main_knob_wrote_ = bpm_to_knob(bpm);
				main_knob_hold_wrote_ = true;
				set_hold_edited_ = true;  /* the hold set the tempo: no outputs toggle */
				if (bpm != mlr_clock_bpm) {
					mlr_clock_bpm = bpm;
					if (set_show_key_ == SK_DIV || set_show_key_ == SK_SRC) set_show_samples_ = 0;  /* back to the digits */
					note_settings_changed();
				}
			} else {
				mlr_master_level_raw = (uint16_t)knob;
				main_knob_wrote_ = knob;
				main_knob_master_ = knob;
				main_knob_hot_ = KNOB_HOT_SAMPLES;
				mlr_master_override = true;  /* knob moved, suppress pattern master */
				note_master_level_changed();
			}
		}
		if (!hold || main_knob_last_raw_ < 0 || moved > KNOB_FILTER_DEADBAND)
			main_knob_last_raw_ = knob;
	}

	/* Stereo, 16-wide: a row's balance hold (col 1) ends when its key is
	 * released, or found up (a missed key-up). */
	void __not_in_flash("process_balance_hold") process_balance_hold()
	{
		uint8_t mask = bal_hold_mask_;
		if (!mask) return;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			if (!(mask & (1u << t))) continue;
			bool released = grid.keyUp() && grid.lastX() == 1 && grid.lastY() - 1 == t;
			if (released || !grid.held(1, (uint8_t)(t + 1)))
				mask &= (uint8_t)~(1u << t);
		}
		bal_hold_mask_ = mask;
	}

	/* Pan keys are cols 2..15: 2..7 = 6 steps left, 8 and 9 = centre,
	 * 10..15 = 6 steps right. */
	static int pan_col_to_value(int col)
	{
		if (col <= 7) return col - 8;
		if (col <= 9) return 0;
		return col - 9;
	}

	/* REC page, 16-wide dual mono, nothing armed/recording, switch in the
	 * middle: holding both arm keys on a row enters pan mode for it; releasing either leaves.
	 * Swallows those arm-key events so they never arm or copy. A+B rows ignore
	 * pan, so there the two keys pick A+B instead (handle_rec_arm_col_press). */
	bool pan_gesture_consumed_ = false;
	int  pan_exit_track_ = -1;  /* row whose arm keys are still swallowed after pan mode */
	int  arm_gesture_track_ = -1;  /* row whose arm-key hold began armed/recording: its
	                                * second key picks A+B, even if the first disarmed it */
	bool pan_mode_edited_ = false;    /* a pan key was pressed in this pan mode */
	uint32_t pan_mode_enter_us_ = 0;  /* when pan mode began (Direct flow A+B tap) */
	void __not_in_flash("process_pan_gesture") process_pan_gesture()
	{
		pan_gesture_consumed_ = false;
		if (!two_arm_keys() || !(grid.keyDown() || grid.keyUp())) return;
		int column = grid.lastX(), row = grid.lastY();
		if (column > 1 || row < 1 || row > MLR_NUM_TRACKS) return;
		int track = row - 1;

		if (grid.keyUp()) {
			if (track == pan_mode_track_) {
				pan_mode_track_ = -1;  /* either arm key up ends pan mode */
				pan_gesture_consumed_ = true;
				/* Direct flow: a quick two-key tap with no pan key is the A+B
				 * record gesture (recording starts on release, like a tap). */
				if (mlr_rec_flow == MLR_REC_FLOW_DIRECT && !pan_mode_edited_ &&
				    (time_us_32() - pan_mode_enter_us_) < DIRECT_AB_TAP_US)
					direct_ab_tap(track);
			} else if (pan_exit_track_ == track) {
				pan_gesture_consumed_ = true;  /* the other arm key's later release */
				if ((grid.heldRowMask((uint8_t)row) & 0x3u) == 0) pan_exit_track_ = -1;
			}
			copy_arm_suppress_event_ = pan_gesture_consumed_;
			return;
		}

		if ((grid.heldRowMask((uint8_t)row) & 0x3u) != 0x3u)  /* first arm key of a hold */
			arm_gesture_track_ = (rec_armed_track == track || mlr_rec_track == track) ? track : -1;

		bool rec_pos = (SwitchVal() == Switch::Up || SwitchVal() == Switch::Down);
		if (rec_pos || rec_armed_track >= 0 || mlr_rec_track >= 0 || delete_action_held()) return;
		if ((grid.heldRowMask((uint8_t)row) & 0x3u) != 0x3u) return;
		if (track == arm_gesture_track_ || mlr_tracks[track].recorded_channel == MLR_CH_AB) return;
		pan_mode_track_ = (int8_t)track;
		pan_exit_track_ = track;
		pan_mode_edited_ = false;
		pan_mode_enter_us_ = time_us_32();
		reset_copy_gesture();  /* the first arm key started a copy/arm; cancel it */
		pan_gesture_consumed_ = true;
		copy_arm_suppress_event_ = true;
	}

	/* Persist speed/reverse/volume/loop/master changes the user makes. Pattern
	 * playback calls the mlr_set_* setters directly, so automation never lands
	 * here and never wears the scene flash. */
	void __not_in_flash("note_settings_changed") note_settings_changed()
	{
		settings_dirty_ = true;
	}

	/* Master is read straight from the knob and this runs on every jittery
	 * ADC change, so only count a move past the threshold, then re-centre on
	 * the new level so jitter around a resting knob never marks a change. */
	void __not_in_flash("note_master_level_changed") note_master_level_changed()
	{
		int diff = (int)mlr_master_level_raw - (int)autosave_master_ref_;
		if (diff < 0) diff = -diff;
		if (diff > KNOB_HARD_TAKEOVER_THRESHOLD) {
			autosave_master_ref_ = mlr_master_level_raw;
			note_settings_changed();
		}
	}

#ifdef MLR_PERF_PROFILING
	/* The rig's known state (PERF_CMD_DEFAULTS). Everything a settings save
	 * carries over a power cycle and a test relies on: the REC page reset
	 * (DELETE held: speed 1x, forward, unity volume, pans, filters, loops
	 * cleared, groups and gate modes off), the input monitor on (the build
	 * default), Direct flow, Replace at the default dub level, patterns and
	 * recalls not recording, CV and splice back to the jacks. The input mode
	 * and the master level stay as they are (the switch at power-up and the
	 * knob own them). A monkey session saves whatever it left (a muted
	 * track, a 1/4x track, the monitor off), and the next run's cardtest
	 * boots into it: this undoes that. */
	void perf_defaults()
	{
		for (int p = 0; p < MLR_NUM_PATTERNS; p++)
			mlr_pattern_rec_stop(p);
		for (int r = 0; r < MLR_NUM_RECALLS; r++)
			if (mlr_recalls[r].recording) mlr_recall_rec_stop(r);
		mlr_scene_reset_params_to_defaults();
		if (stereo_input())
			for (int t = 0; t < MLR_NUM_TRACKS; t++)
				mlr_set_pan(t, 0);
		mlr_monitor_mode = MLR_MON_DEFAULT;
		mlr_rec_flow = MLR_REC_FLOW_DIRECT;
		mlr_rec_overdub = MLR_REC_REPLACE;
		mlr_dub_q8 = MLR_DUB_DEFAULT_Q8;
		perf_cv_override[0] = perf_cv_override[1] = PERF_CV_REAL;
		perf_splice_override = -1;
		note_settings_changed();
	}

	/* The rig's REC_START takes a fresh take on `track` (or an overdub):
	 * the test rec_state bit 8 reports, for the channels the take records.
	 * The take may still have to wait for the erase block in flight
	 * (mlr_take_soon), so REC_START leaves it waiting (rig_rec_pending_)
	 * and rig_rec_service starts it once take_ready: rec_state sampled
	 * mlr_take_ready, true only near the end of each 32 / 64 KB block, and
	 * a REC_START sent after it mostly landed in the next one and was
	 * refused (card runs 8, 9). */
	bool rig_take_ok(int track)
	{
		return mlr_rec_track < 0 && !mlr_flushing && mlr_od_state == MLR_OD_IDLE && !rec_limit_latched &&
		       rec_start_lockout_samples_ == 0 && (overdub_applies(track) || mlr_take_soon(take_channels(track)));
	}

	/* Each control tick: rec_state's view of the next take (rig_take_info)
	 * and the waiting REC_START, started once it may, dropped (busy) if
	 * REC_START wouldn't take it any more. */
	void rig_rec_service()
	{
		int t = rig_rec_pending_;
		rig_take_info = (uint8_t)((take_channels(MLR_NUM_TRACKS) > 1u ? 1u : 0u) |
		                          (Connected(Input::Audio1) ? 2u : 0u) | (Connected(Input::Audio2) ? 4u : 0u) |
		                          (stereo_input() ? 8u : 0u) |
		                          (mlr_od_state != MLR_OD_IDLE || rec_limit_latched ? 0x10u : 0u) |
		                          (t >= 0 ? 0x20u : 0u));
		if (t < 0) return;
		if (!rig_take_ok(t)) {
			rig_rec_pending_ = -1;
			mlr_perf_rec_busy++;
			return;
		}
		rig_rec_try();
	}

	/* Start the waiting REC_START once it may (control tick, and the bar's
	 * sample: a synced take starts only on it). */
	void __not_in_flash("rig_rec_try") rig_rec_try()
	{
		int t = rig_rec_pending_;
		if (t < 0 || !take_ready(t)) return;
		rec_armed_track = t;
		if (!overdub_applies(t) && sync_bar_wait(t)) return;  /* sync: armed, waiting for the bar */
		RecStart r = begin_record(t);
		if (r == REC_BUSY && sync_active()) return;  /* (a take still recording on to its bar) */
		rig_rec_pending_ = -1;
		if (r == REC_STARTED) {
			rec_speed_accum = 0;
			rec_pulse_gated_ = true;
		} else {
			rec_armed_track = -1;
			mlr_perf_rec_busy++;
		}
	}

	void service_perf_cmd()
	{
		rig_rec_service();
		uint32_t cmd = mlr_perf_cmd;
		if (cmd == 0) return;
		int op = (int)(cmd >> 24), t = (int)((cmd >> 16) & 0xFF), arg = (int)((cmd >> 8) & 0xFF);
		if (t < MLR_NUM_TRACKS) {
			switch (op) {
			case PERF_CMD_PLAY:
				mlr_set_speed(t, (arg & 0x7F) - 3);
				mlr_set_reverse(t, (arg & 0x80) != 0);
				/* like a Pulse In 1 reset: stay inside an active loop */
				mlr_cut(t, mlr_tracks[t].loop_active ? mlr_tracks[t].loop_col_start : 0);
				break;
			case PERF_CMD_STOP:
				if (rig_rec_pending_ == t) rig_rec_pending_ = -1;
				mlr_stop_track(t);
				break;
			case PERF_CMD_REC_START:
				/* (a resend for the take running or waiting: nothing to do) */
				if (mlr_rec_track == t || rig_rec_pending_ == t) break;
				if (rig_rec_pending_ < 0 && rig_take_ok(t)) {
					if (mlr_tracks[t].playing && !overdub_applies(t)) {
						resume_after_arm_track_ = t;
						mlr_stop_track(t);
					}
					rig_rec_pending_ = (int8_t)t;
					rig_rec_service();
				} else {
					mlr_perf_rec_busy++;
				}
				break;
			case PERF_CMD_OVERDUB:
				mlr_rec_overdub = (arg & 1) ? MLR_REC_OVERDUB : MLR_REC_REPLACE;
				mlr_dub_q8 = mlr_dub_slot_q8((arg >> 1) & 7);
				break;
			case PERF_CMD_REC_STOP:
				rig_rec_pending_ = -1;
				if (rec_pulse_gated_ && mlr_rec_track >= 0) {
					if (stop_take()) rec_speed_accum = 0;
					rec_pulse_gated_ = false;
				}
				rec_armed_track = -1;
				break;
			case PERF_CMD_TOUCH:
				note_settings_changed();
				break;
			case PERF_CMD_PAN:
				mlr_set_pan(t, arg - MLR_PAN_STEPS);
				break;
			case PERF_CMD_CV:
				if (t < 2)
					perf_cv_override[t] = arg == 0 ? PERF_CV_REAL : arg == 255 ? PERF_CV_SWEEP : (arg - 128) * 16;
				break;
			case PERF_CMD_LPF:
				mlr_set_lpf(t, arg);
				break;
			case PERF_CMD_PAN_CV:
				mlr_set_pan_cv(t, ((arg - 128) * 256) / 10);
				break;
			case PERF_CMD_COPY:
				mlr_copy_track_mask(t, (uint8_t)arg);
				break;
			case PERF_CMD_LOOP:
				if (arg) mlr_set_loop(t, arg >> 4, arg & 0x0F);
				else     mlr_clear_loop(t);
				break;
			case PERF_CMD_DEFAULTS:
				if (mlr_rec_track < 0 && !mlr_flushing && mlr_od_state == MLR_OD_IDLE && rec_armed_track < 0)
					perf_defaults();
				else
					mlr_perf_rec_busy++;
				break;
			case PERF_CMD_SPLICE:
				last_touched_track_ = t;
				perf_splice_override = arg ? (arg << 8) | arg : 0;
				break;
			}
		} else if (op == PERF_CMD_SPLICE) {
			perf_splice_override = -1;
		}
		mlr_perf_cmd = 0;
		mlr_perf_cmd_ack = mlr_perf_cmd_ack + 1;
	}
#endif

	/* CV In 1/2 as the CV services see them (the profiling build can fake them). */
	bool __not_in_flash("cv_in_connected") cv_in_connected(int i)
	{
#ifdef MLR_PERF_PROFILING
		if (perf_cv_override[i] != PERF_CV_REAL) return true;
#endif
		return Connected(i ? Input::CV2 : Input::CV1);
	}
	int __not_in_flash("cv_in_value") cv_in_value(int i)
	{
#ifdef MLR_PERF_PROFILING
		int o = perf_cv_override[i];
		if (o == PERF_CV_SWEEP) {
			/* full -5..+5 V triangle, ~0.7 s period at the 3 kHz control rate */
			int p = perf_cv_sweep_phase[i] = (perf_cv_sweep_phase[i] + 4) & 4095;
			return p < 2048 ? p * 2 - 2048 : 6143 - p * 2;
		}
		if (o != PERF_CV_REAL) return o;
#endif
		return i ? CVIn2() : CVIn1();
	}

	/* Tracks a CV input acts on, as a mask: the chosen set, or the
	 * last-touched track when none is chosen (0 if none touched yet). Set
	 * from the sample manager. */
	uint8_t cv_target_mask(uint8_t target) const
	{
		if (target & MLR_CV_TARGET_ALL) return (uint8_t)(target & MLR_CV_TARGET_ALL);
		return last_touched_track_ >= 0 ? (uint8_t)(1u << last_touched_track_) : 0u;
	}

	/* CV In 2 rotates its target tracks' whole recordings: the playhead
	 * still wraps to the first column (or loop start), but "the start" of the
	 * audio has moved by this fraction of the track length, so a loop scrubs
	 * through the material. 0 V = normal, +5 V = mlr_rot_range_pct of the
	 * track (100% = almost a full turn). Core 1 picks it up at the next fill
	 * wrap or cut. */
	void __not_in_flash("service_cv_splice") service_cv_splice()
	{
		/* Only the targets follow the CV. Other tracks, and the targets once
		 * the CV is unplugged, keep their last rotation (delete-hold reset
		 * clears them). */
		uint8_t mask = cv_target_mask(mlr_cv2_target);
		if (!mask) return;
#ifdef MLR_PERF_PROFILING
		if (perf_splice_override >= 0) {
			for (int t = 0; t < MLR_NUM_TRACKS; t++)
				if (mask & (1u << t)) mlr_tracks[t].splice_q16 = (uint16_t)perf_splice_override;
			return;
		}
#endif
		if (!cv_in_connected(1)) return;
		int cv = cv_in_value(1);
		if (mlr_cv2_mode == MLR_CV2_MODE_FILTER) {
			/* CV In 2 sets the cutoff directly: 0 V darkest .. +5 V open,
			 * continuous, no glide; the tracks keep it when the CV lets go */
			uint32_t pos = cv <= 0 ? 0u
			             : cv >= CV_SPLICE_FULL_SCALE ? ((uint32_t)MLR_LPF_OPEN << 20)
			             : (((uint32_t)cv * ((uint32_t)MLR_LPF_OPEN << 12)) / CV_SPLICE_FULL_SCALE) << 8;
			mlr_set_lpf_pos_mask(mask, pos);
			return;
		}
		uint32_t q = 0;
		if (cv >= CV_SPLICE_FULL_SCALE) q = 65535u;
		else if (cv > 0) q = ((uint32_t)cv * 65535u) / CV_SPLICE_FULL_SCALE;
		/* +5 V reaches the configured share of each track (sample manager). */
		uint16_t splice = (uint16_t)((q * mlr_rot_range_pct) / 100u);
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			if (mask & (1u << t)) mlr_tracks[t].splice_q16 = splice;
	}

	/* CV In 1 offsets its target tracks' pan: 5 V = the full L-R width
	 * (12 steps), so 0..+5 V sweeps a hard-left track all the way right and
	 * -5..0 V a hard-right one all the way left; continuous, clamped at the
	 * edges. Other tracks, and the target once the
	 * CV is unplugged, keep their last offset (delete-hold reset clears it).
	 * Live only: not saved or recorded into patterns. */
	void __not_in_flash("service_cv_pan") service_cv_pan()
	{
		uint8_t mask = cv_target_mask(mlr_cv1_target);
		if (!mask || !cv_in_connected(0)) return;
		int cv = cv_in_value(0);
		int offset = (cv * (2 * MLR_PAN_STEPS * 256)) / CV_PAN_FULL_SCALE;
		/* Each track's gains come off its own base pan, so they can't be
		 * shared: update one target per control tick, in turn. Every target
		 * still gets the CV at >= 500 Hz, and the gain slew smooths the steps. */
		for (int i = 0; i < MLR_NUM_TRACKS; i++) {
			cv_pan_rr_ = (uint8_t)((cv_pan_rr_ + 1u) % MLR_NUM_TRACKS);
			if (mask & (1u << cv_pan_rr_)) {
				mlr_set_pan_cv(cv_pan_rr_, offset);
				return;
			}
		}
	}

	void __not_in_flash("service_settings_autosave") service_settings_autosave()
	{
		settings_autosave_elapsed_ += MAIN_CTRL_DIV;
		if (settings_autosave_elapsed_ < SETTINGS_AUTOSAVE_PERIOD_SAMPLES) return;
		settings_autosave_elapsed_ = 0;
		if (!settings_dirty_) return;
		settings_dirty_ = false;
		/* autosave_master_ref_ is left alone: it tracks user moves only, so a
		 * pattern-automated master level can't leak in and trigger saves. */
		mlr_scene_save_start();  /* queued behind any recording/flush by core 1 */
	}

	void __not_in_flash("group_stop_track") group_stop_track(int t)
	{
		bool any_was_playing = false;
		uint8_t mask = mlr_track_groups[t];
		for (int u = 0; u < MLR_NUM_TRACKS; u++) {
			if ((mask & (1u << u)) && mlr_tracks[u].playing) { any_was_playing = true; break; }
		}
		mlr_group_stop_track(t);
		if (any_was_playing)
			dispatch_event(MLR_EVT_STOP, (uint8_t)t, 0, 0);
	}

	/* Toggle the tapped track in choke mode: if that track is playing,
	 * stop the group; otherwise start the tapped track from its
	 * loop_col_start (or 0) and choke any sibling that is currently
	 * playing. Tapping a stopped sibling while another group member
	 * plays performs a choke-handoff: the playing member stops and the
	 * tapped one starts. */
	void __not_in_flash("group_play_toggle") group_play_toggle(int t)
	{
		if (mlr_tracks[t].playing) {
			group_stop_track(t);
			return;
		}

		if (!mlr_tracks[t].has_content) return;
		if (rec_armed_track == t) {
			rec_armed_track = -1;
			if (resume_after_arm_track_ == t) resume_after_arm_track_ = -1;
			rec_limit_latched = false;
		}
		int start_col = mlr_tracks[t].reverse ? (MLR_GRID_COLS - 1) : 0;
		if (mlr_tracks[t].loop_active)
			start_col = mlr_tracks[t].reverse ? mlr_tracks[t].loop_col_end : mlr_tracks[t].loop_col_start;
		mlr_choke_group_resume(t, start_col);
		dispatch_event(MLR_EVT_START, (uint8_t)t, (int8_t)start_col, 0);
	}

	/* Gate mode is per-track even when tracks are grouped; only play toggles
	 * broadcast through the group. */
	void __not_in_flash("set_gate_mode") set_gate_mode(int t, bool on)
	{
		if (t < 0 || t >= MLR_NUM_TRACKS) return;
		mlr_gate_mode[t] = on;
		if (on)
			mlr_stop_track(t);
		else
			release_gated_choke_pauses(t);
	}

	void __not_in_flash("reset_copy_gesture") reset_copy_gesture()
	{
		copy_source_track_ = -1;
		copy_source_column_ = 0;
		copy_participant_mask_ = 0;
		copy_target_mask_ = 0;
		copy_gesture_committed_ = false;
		copy_gesture_touched_other_ = false;
	}

	bool __not_in_flash("copy_gesture_arm_col") copy_gesture_arm_col(int column) const
	{
		return column == 0 || (two_arm_keys() && column == 1);
	}

	/* Arm/channel copy/paste gesture. Hold a populated source arm/channel key,
	 * touch one or more empty destination arm/channel keys, then release. */
	void __not_in_flash("process_copy_gesture") process_copy_gesture()
	{
		copy_arm_suppress_event_ = false;
		if (play_page != PAGE_REC) return;
		if (!(grid.keyDown() || grid.keyUp())) return;
		int column = grid.lastX();
		if (!copy_gesture_arm_col(column) || grid.lastY() < 1 || grid.lastY() > MLR_NUM_TRACKS) return;

		int track = grid.lastY() - 1;
		uint8_t bit = (uint8_t)(1u << track);
		bool rec_pos = (SwitchVal() == Switch::Up || SwitchVal() == Switch::Down);
		bool eligible = !delete_action_held() && !rec_pos && rec_armed_track < 0 &&
		                mlr_rec_track < 0 && !mlr_flushing && !mlr_scene_saving;

		if (grid.keyDown()) {
			if (!eligible) return;
			/* Second key of an arm hold that began armed: A+B, not a copy. */
			if (!small_grid_ && track == arm_gesture_track_) return;
			if (copy_source_track_ < 0) {
				if (!mlr_tracks[track].has_content) return;
				copy_source_track_ = track;
				copy_source_column_ = column;
				copy_participant_mask_ = bit;
				copy_target_mask_ = 0;
				copy_gesture_committed_ = false;
				copy_gesture_touched_other_ = false;
				copy_arm_suppress_event_ = true;
				return;
			}

			copy_participant_mask_ |= bit;
			copy_arm_suppress_event_ = true;
			if (track != copy_source_track_) {
				copy_gesture_touched_other_ = true;
				if (!mlr_tracks[track].has_content)
					copy_target_mask_ |= bit;
			} else if (column != copy_source_column_ && !copy_gesture_touched_other_ &&
			           !copy_gesture_committed_) {
				/* The source row's other arm key (16-wide): arm A+B, not a copy. */
				reset_copy_gesture();
				handle_rec_arm_col_press(track, column);
			}
			return;
		}

		if (copy_source_track_ < 0 || !(copy_participant_mask_ & bit)) return;
		copy_arm_suppress_event_ = true;

		if (!copy_gesture_committed_ && copy_target_mask_ != 0) {
			uint8_t accepted = mlr_copy_track_mask(copy_source_track_, copy_target_mask_);
			if (accepted) {
				copy_flash_mask_ = accepted;
				copy_flash_samples_remaining_ = COPY_FLASH_SAMPLES;
				copy_flash_period_ = COPY_FLASH_PERIOD;
				reset_copy_gesture();
				return;
			}
			copy_gesture_committed_ = true;
		}

		copy_participant_mask_ &= (uint8_t)~bit;
		if (copy_participant_mask_ == 0) {
			if (!copy_gesture_committed_ && !copy_gesture_touched_other_ && track == copy_source_track_)
				handle_rec_arm_col_press(copy_source_track_, copy_source_column_);
			reset_copy_gesture();
		}
	}

	/* ================================================================ */
	/* Gate mode: play-col hold detection (runs every sample, any page) */
	/* ================================================================ */

	void __not_in_flash("process_gate_hold") process_gate_hold()
	{
		int pc = play_col();

		/* Fast path: skip the whole function when nothing relevant is
		 * happening this sample. This is the common state (no play-col
		 * keys held, no armed timers, no multi-hold gesture in progress)
		 * and keeps the REC-page UI tick close to CUT-page cost. */
		bool any_event = grid.keyDown() || grid.keyUp();
		uint16_t col_mask_raw = grid.heldColMask((uint8_t)pc);
		uint8_t held_now = (uint8_t)((col_mask_raw >> 1) & ((1u << MLR_NUM_TRACKS) - 1u));
		if (!any_event && held_now == 0 && group_gesture_mask_ == 0 && armed_mask_ == 0)
			return;

		bool alt_held = delete_action_held();

		/* Snapshot of which play-col keys are currently held. Empty tracks
		 * may be tapped normally, but they are not eligible for grouping. */
		uint8_t groupable_held = 0;
		{
			uint8_t m = held_now;
			while (m) {
				int t = __builtin_ctz(m);
				if (mlr_tracks[t].has_content)
					groupable_held |= (uint8_t)(1u << t);
				m &= (uint8_t)(m - 1);
			}
		}

		/* Detect multi-hold: if at any moment 2+ populated play-col keys are held,
		 * cancel any pending long-press timers (so no gate_mode side-effect
		 * fires) and accumulate the participants into group_gesture_mask_.
		 * The group commits on the first release of a participating key. */
		int held_count = __builtin_popcount(groupable_held);
		if (held_count >= 2) {
			if (group_gesture_committed_ && (groupable_held & (uint8_t)~group_gesture_mask_)) {
				group_gesture_mask_ = 0;
				group_gesture_committed_ = false;
			}
			group_gesture_mask_ |= groupable_held;
			uint8_t m = held_now;
			while (m) {
				int t = __builtin_ctz(m);
				play_col_armed[t] = false;
				play_col_hold_time[t] = 0;
				gate_entered[t] = false;
				m &= (uint8_t)(m - 1);
			}
			armed_mask_ &= (uint8_t)~held_now;
		}

		/* Arm on key-down of play col on any track row (single-hold path). */
		if (grid.keyDown() && grid.lastX() == pc && grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS &&
		    grid.lastY() - 1 != pan_mode_track_) {
			int track = grid.lastY() - 1;
			if (group_gesture_mask_ == 0) {
				play_col_armed[track] = true;
				play_col_hold_time[track] = 0;
				gate_entered[track] = false;
				armed_mask_ |= (uint8_t)(1u << track);
			}
		}

		/* Increment hold counters and enter gate mode at threshold. Walk
		 * only the armed tracks; mask out any that are now part of a
		 * multi-hold gesture. */
		{
			uint8_t m = (uint8_t)(armed_mask_ & ~group_gesture_mask_);
			while (m) {
				int t = __builtin_ctz(m);
				play_col_hold_time[t] += MAIN_CTRL_DIV;
				if (play_col_hold_time[t] >= GATE_HOLD_THRESHOLD && !gate_entered[t]) {
					gate_entered[t] = true;
					/* Long-press: enable gate_mode for this track and stop it. */
					set_gate_mode(t, true);
				}
				m &= (uint8_t)(m - 1);
			}
		}

		/* Key-up of play col */
		if (grid.keyUp() && grid.lastX() == pc && grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS) {
			int track = grid.lastY() - 1;
			bool was_armed = play_col_armed[track];
			bool was_gate_entered = gate_entered[track];

			play_col_armed[track] = false;
			play_col_hold_time[track] = 0;
			gate_entered[track] = false;
			armed_mask_ &= (uint8_t)~(1u << track);

			if (group_gesture_mask_ & (1u << track)) {
				/* This release participates in the multi-hold gesture. */
				if (!group_gesture_committed_) {
					uint8_t mask = group_gesture_mask_;
					/* Defensive recount (the mask is built from held-now
					 * snapshots of populated tracks and always contains
					 * >=2 bits by construction). */
					int popcount = 0;
					for (int u = 0; u < MLR_NUM_TRACKS; u++)
						if (mask & (1u << u)) popcount++;
					if (popcount >= 2) {
						set_group(mask);
						group_flash_mask_ = mask;
						group_flash_samples_remaining_ = GROUP_FLASH_CREATE_SAMPLES;
						group_flash_period_ = GROUP_FLASH_CREATE_PERIOD;
					}
					group_gesture_committed_ = true;
				}
				group_gesture_mask_ &= (uint8_t)~(1u << track);
				if (group_gesture_mask_ == 0)
					group_gesture_committed_ = false;
				return;  /* suppress play-toggle for this key-up */
			}

			if (alt_held) {
				/* DELETE + any key on a group member dissolves that group.
				 * Keep the historical play-column release path as a backup
				 * for events armed before the key-down handler sees them. */
				dissolve_group_if_delete_touch(track);
				return;
			}

			if (was_armed && !was_gate_entered) {
				/* Short press only — a completed long-press already entered
				 * gate_mode at threshold and the key-up here is a no-op. */
				if (mlr_gate_mode[track]) {
					/* Disable gate mode for this track and stop it. */
					set_gate_mode(track, false);
					mlr_stop_track(track);
				} else {
					/* Normal play/stop toggle, state-synced across group;
					 * sync: on the next beat (a second tap before it
					 * cancels the first) */
					if (sync_active())
						play_pending_mask_ ^= (uint8_t)(1u << track);
					else
						group_play_toggle(track);
				}
			}
		}
	}

	/* ================================================================ */
	/* ================================================================ */
	/* REC page key handler                                            */
	/* 16x8: col 0=arm, 1-6=mixer, 7=reverse, 8-14=speed, 15=play     */
	/* 8x8:  col 0=arm, 1=reverse, 2-6=speed, 7=play                  */
	/* ================================================================ */

	void __not_in_flash("process_page_rec") process_page_rec()
	{
		/* --- gated recording: no track armed + switch in rec + key up on col 0 (or col 1 on 16-wide dual mono) = stop --- */
		if (grid.keyUp() && (grid.lastX() == 0 || (two_arm_keys() && grid.lastX() == 1)) && grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS) {
			if (copy_arm_suppress_event_) return;
			int track = grid.lastY() - 1;
			if (mlr_rec_track == track && rec_gated) {
				/* gated recording stop on key release */
				if (stop_take()) rec_speed_accum = 0;
				rec_gated = false;
			}
		}

		if (!grid.keyDown()) return;
		if (grid.lastY() < 1 || grid.lastY() > MLR_NUM_TRACKS) return;

		int track  = grid.lastY() - 1;
		int column = grid.lastX();
		if (track == pan_mode_track_) {
			/* keys 3..16 set pan; keys 9 and 10 are both centre */
			if (column >= 2 && column <= 15) {
				group_set_pan(track, pan_col_to_value(column));
				pan_mode_edited_ = true;
			}
			return;
		}
		if (dissolve_group_if_delete_touch(track)) return;

		/* Cols 0 / 1 (16-wide dual mono): combined input-select + record-arm.
		 * On 8x8 grids col 1 is reverse, and in stereo mode it's the balance
		 * key, so only col 0 arms there. */
		bool is_arm_col = (column == 0) || (two_arm_keys() && column == 1);

		if (is_arm_col) {
			if (copy_arm_suppress_event_) return;
			handle_rec_arm_col_press(track, column);
			return;
		}

		if (small_grid_) {
			/* 8x8 REC: col 1=reverse, cols 2-6=speed, col 7=play (gate_hold) */
			if (column == 1) {
				bool new_rev = !mlr_get_reverse(track);  /* a change still landing counts */
				group_set_reverse(track, new_rev);
			} else if (column >= 2 && column <= 6) {
				int speed = speed_col_to_shift_small(column);
				group_set_speed(track, speed);
			}
			/* col 7 is handled by process_gate_hold() */
		} else {
			/* 16x8 REC: cols 0-1=channel+arm (above; stereo: col 0 arm, col 1
			 * balance), cols 2-6=mixer (5 slots), col 7=reverse, cols 8-14=speed,
			 * col 15=play. */
			if (column >= 2 && column <= 6 && (bal_hold_mask_ & (1u << track))) {
				/* stereo, balance key held: L6 L3 C R3 R6, glides as pan does */
				group_set_pan(track, (column - 4) * (MLR_PAN_STEPS / 2));
			} else if (column == 1) {
				/* stereo: hold shows/sets the balance (no tap action) */
				bal_hold_mask_ |= (uint8_t)(1u << track);
				lpf_hold_mask_ &= (uint8_t)~(1u << track);  /* the newer hold wins */
			} else if (column >= 2 && column <= 6 && (lpf_hold_mask_ & (1u << track))) {
				/* reverse key held: mixer keys set the low-pass, dark left -> open right
				 * (ignored on CV In 2 targets while it drives their cutoff) */
				bool cv_owns = mlr_cv2_mode == MLR_CV2_MODE_FILTER &&
				               (cv_target_mask(mlr_cv2_target) & (1u << track)) &&
				               cv_in_connected(1);
				if (!cv_owns)
					group_set_lpf(track, column - 2);
				lpf_edited_mask_ |= (uint8_t)(1u << track);
			} else if (column >= 2 && column <= 6 && dub_row(track)) {
				/* Overdub, row armed or overdubbing: the keys set the (global)
				 * dub level 0 / 50 / 75 / 90 / 100 %, not the mixer. Not a
				 * pattern event. Takes effect on the running pass. */
				mlr_dub_q8 = mlr_dub_slot_q8(column - 2);
				note_settings_changed();
			} else if (column >= 2 && column <= 6) {
				int slot = column - 2;
				group_set_volume(track, slot);
			} else if (column == 7) {
				/* tap toggles reverse on release; hold shows/sets the filter */
				lpf_hold_mask_ |= (uint8_t)(1u << track);
				lpf_edited_mask_ &= (uint8_t)~(1u << track);
				lpf_hold_samples_[track] = 0;
				bal_hold_mask_ &= (uint8_t)~(1u << track);  /* the newer hold wins */
			} else if (column >= 8 && column <= 14) {
				int speed = column - 11;  /* -3 .. +3 */
				group_set_speed(track, speed);
			}
			/* col 15 is handled by process_gate_hold() */
		}
	}

	/* ================================================================ */
	/* CUT page: playhead cutting + loop-a-section                     */
	/* ================================================================ */

	void __not_in_flash("process_page_cut") process_page_cut()
	{
		int cs = cut_col_start();
		int ce = cut_col_end();
		bool alt_held = delete_action_held();

		/* Empty-track keyboard patterns need key-up events so replayed pitch
		 * highlights last for the same duration as the original press. */
		if (grid.keyUp() && grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS) {
			int track = grid.lastY() - 1;
			int column = grid.lastX();
			if (column >= cs && column <= ce && track_outputs_enabled(track)) {
				int cut_col = cut_grid_to_internal(column);
				if ((empty_keyboard_linger_col_[track] & 0x80u) &&
				    (empty_keyboard_linger_col_[track] & 0x0Fu) == (uint8_t)cut_col) {
					empty_keyboard_linger_col_[track] = (uint8_t)cut_col;
					dispatch_event(MLR_EVT_CUT_RELEASE, (uint8_t)track, 0, 0);
					if (!mlr_tracks[track].has_content)
						dispatch_event(MLR_EVT_STOP, (uint8_t)track, 0, 0);
				}
			}
		}

		/* Gate-mode CUT playback remains momentary: cuts start on key-down,
		 * then stop when the last cut key on that track row is released. */
		if (grid.keyUp() && grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS) {
			int track = grid.lastY() - 1;
			int column = grid.lastX();
			if (column >= cs && column <= ce && mlr_gate_mode[track] && mlr_tracks[track].playing) {
				int row = track + 1;
				uint16_t zone_mask = (uint16_t)(((1u << (ce - cs + 1)) - 1u) << cs);
				uint16_t held_in_zone = (uint16_t)(grid.heldRowMask((uint8_t)row) & zone_mask);
				if (held_in_zone == 0) {
					mlr_stop_track(track);
					if (mlr_tracks[track].loop_active) {
						mlr_clear_loop(track);
						dispatch_event(MLR_EVT_LOOP_CLR, (uint8_t)track, 0, 0);
					}
					release_gated_choke_pauses(track);
					dispatch_event(MLR_EVT_STOP, (uint8_t)track, 0, 0);
				}
			}
		}

		/* on key down on track rows */
		if (grid.keyDown() && grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS) {
			int track  = grid.lastY() - 1;
			int column = grid.lastX();

			/* ignore columns outside the cut zone */
			if (column < cs || column > ce) return;

			if (alt_held) {
				/* DELETE + cut key:
				 *   - if track is playing, stop it (this leaves any loop in
				 *     place so the user can press again to clear it);
				 *   - if track is already stopped but has an active loop,
				 *     clear the loop.
				 * Group dissolve is only available from the play column. */
				if (mlr_tracks[track].playing) {
					mlr_stop_track(track);
				} else if (mlr_tracks[track].loop_active) {
					mlr_clear_loop(track);
					dispatch_event(MLR_EVT_LOOP_CLR, (uint8_t)track, 0, 0);
					note_settings_changed();
				}
				return;
			}

			/* Remap grid col to internal col (0–15) */
			int cut_col = cut_grid_to_internal(column);
			if (track_outputs_enabled(track)) {
				if (empty_keyboard_linger_col_[track] & 0x80u)
					dispatch_event(MLR_EVT_CUT_RELEASE, (uint8_t)track, 0, 0);
				empty_keyboard_linger_col_[track] = (uint8_t)(0x80u | (uint8_t)cut_col);
			}

			if (rec_armed_track == track) {
				rec_armed_track = -1;
				if (resume_after_arm_track_ == track) resume_after_arm_track_ = -1;
				rec_limit_latched = false;
			}

			/* immediate cut — clears any active loop. For gated tracks this is
			 * monophonic: last key wins. Broadcast to the whole group so each
			 * member cuts to the same grid column (proportional position). */
			group_cut(track, cut_col);
		}

		/* ---- loop-a-section: detect 2+ held keys per track row ---- */
		bool track_row_event = grid.lastY() >= 1 && grid.lastY() <= MLR_NUM_TRACKS;
		if (!alt_held && track_row_event && (grid.keyDown() || grid.keyUp())) {
			int t = grid.lastY() - 1;
			int row = t + 1;
			uint16_t zone_mask = (uint16_t)(((1u << (ce - cs + 1)) - 1u) << cs);
			uint16_t held_in_zone = (uint16_t)(grid.heldRowMask((uint8_t)row) & zone_mask);
			int held_count = __builtin_popcount(held_in_zone);
			int held_min = 16, held_max = -1;
			if (held_in_zone) {
				/* cut_grid_to_internal() is monotonic non-decreasing,
				 * so min/max grid cols map to min/max internal cols. */
				int min_grid_c = __builtin_ctz(held_in_zone);
				int max_grid_c = 31 - __builtin_clz((uint32_t)held_in_zone);
				held_min = cut_grid_to_internal(min_grid_c);
				held_max = cut_grid_to_internal(max_grid_c);
			}

			bool cut_key_released = grid.keyUp() && grid.lastY() == row &&
			                        grid.lastX() >= cs && grid.lastX() <= ce;

			if (!mlr_gate_mode[t] && cut_key_released && cut_loop_pending_[t]) {
				group_set_loop(t, cut_loop_pending_start_[t], cut_loop_pending_end_[t]);
				cut_loop_pending_[t] = false;
			} else if (held_count >= 2 && mlr_tracks[t].has_content) {
				if (mlr_gate_mode[t]) {
					group_set_loop(t, held_min, held_max);
					cut_loop_pending_[t] = false;
				} else {
					cut_loop_pending_[t] = true;
					cut_loop_pending_start_[t] = held_min;
					cut_loop_pending_end_[t] = held_max;
				}
			} else if (held_count == 0) {
				cut_loop_pending_[t] = false;
			}
		}
	}

	/* ================================================================ */
	/* Grid display: shared row 0 pattern/recall LEDs                  */
	/* ================================================================ */

	void __not_in_flash("draw_row0_nav") draw_row0_nav()
	{
		int pcs = pat_col_start();

		/* pattern buttons */
		static uint8_t pat_blink = 0;
		pat_blink++;
		for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
			int b = 4;  /* idle: brighter than recall keys */
			switch (mlr_patterns[p].state) {
			case MLR_PAT_ARMED:
				/* slow flash: toggle every 4 ticks (~200ms on/off) */
				b = (pat_blink & 4) ? 12 : 0;
				break;
			case MLR_PAT_RECORDING:
				/* fast flash: toggle every 2 ticks (~100ms on/off) */
				b = (pat_blink & 2) ? 15 : 0;
				break;
			case MLR_PAT_PLAYING:   b = 15; break;
			case MLR_PAT_STOPPED:   b = 6;  break;
			default:                b = 2;  break;
			}
			grid.frameLedUnchecked(p + pcs, 0, b);
		}

		if (!small_grid_) {
			/* recall buttons: cols 9–12 (16-wide only) */
			for (int r = 0; r < MLR_NUM_RECALLS; r++) {
				int b = 2;
				if (mlr_recalls[r].recording)         b = (pat_blink & (mlr_recalls[r].count ? 2 : 4)) ? 15 : 0;
				else if (mlr_recall_active == r)      b = 15;  /* selected */
				else if (mlr_recalls[r].has_data)     b = 5;   /* has data */
				grid.frameLedUnchecked(r + 9, 0, b);
			}
		}

		/* ALT */
		int ac = alt_col();
		uint8_t alt_bright;
		if (delete_reset_flash_samples_remaining_ > 0) {
			uint32_t elapsed = DELETE_RESET_FLASH_SAMPLES - delete_reset_flash_samples_remaining_;
			alt_bright = ((elapsed / DELETE_RESET_FLASH_PERIOD_SAMPLES) & 1u) ? 0 : 15;
		} else {
			alt_bright = grid_render_delete_held_ ? 12 : 2;
		}
		grid.frameLedUnchecked(ac, 0, alt_bright);

		/* REC key: monitor confirmation over the page brightness */
		if (monitor_flash_samples_remaining_ > 0) {
			uint32_t elapsed = MONITOR_FLASH_SAMPLES - monitor_flash_samples_remaining_;
			uint32_t phase = elapsed / DELETE_RESET_FLASH_PERIOD_SAMPLES;  /* 0..5 */
			bool lit = (mlr_monitor_mode != MLR_MON_OFF)
			         ? ((phase & 1u) == 0)               /* On: three quick flashes */
			         : (phase >= 1u && phase <= 4u);     /* Off: one long flash */
			grid.frameLedUnchecked(0, 0, lit ? 15 : 0);
		}
	}

	/* Grid bottom row (row 7 when 6 tracks): master gradient bar.
	 * Lowest level appears at the right, filling toward the left. */
	void __not_in_flash("draw_bottom_vu_row") draw_bottom_vu_row()
	{
		int row = MLR_NUM_TRACKS + 1;
		if (row > 7) return;

		int gw = small_grid_ ? 8 : 16;

		/* Master volume from latched master value (0..4095) as gradient bar right->left.
		 * Full scale reaches col 0. */
		int vw = vol_cols();  /* the volume keys; then the settings keys */
		uint32_t master_raw = (uint32_t)mlr_master_level_raw;
		uint32_t master_segs = ((master_raw * (uint32_t)vw) + 4094u) / 4095u;  /* ceil */
		if (master_segs > (uint32_t)vw) master_segs = (uint32_t)vw;
		for (uint32_t i = 0; i < master_segs; i++) {
			int col = (vw - 1) - (int)i;
			uint8_t g = (uint8_t)(2u + (i * 10u) / (uint32_t)(vw - 1));  /* smooth 2..12 ramp */
			grid.frameLedUnchecked(col, row, g);
		}
		/* settings keys: lit = on, dim = off; clock (outputs) and sync
		 * flash on the beat (an external clock stopped: steady) */
		bool beat = clock_running() && clock_beat_ % CLOCK_PPQN == 0;
		for (int c = vw; c < gw; c++) {
			uint8_t lvl = 0;
			switch (settings_key_at(c)) {
			case SK_CLOCK: lvl = mlr_clock_on ? (beat ? 15 : 6) : 3; break;
			case SK_SYNC:  lvl = mlr_clock_sync ? (beat ? 15 : 8) : 3; break;
			case SK_MON:   lvl = mlr_monitor_mode != MLR_MON_OFF ? 12 : 3; break;
			case SK_MODE:  lvl = mlr_rec_overdub == MLR_REC_OVERDUB ? 12 : 3; break;
			case SK_FLOW:  lvl = mlr_rec_flow == MLR_REC_FLOW_DIRECT ? 12 : 3; break;
			case SK_TAKES: lvl = !stereo_input() ? 0 : mlr_take_mono == MLR_TAKE_MONO ? 12 : 3; break;
			}
			grid.frameLedUnchecked(c, row, lvl);
		}
		bool div_shown = set_show_samples_ && (set_show_key_ == SK_DIV || set_show_key_ == SK_SRC);  /* (just changed) */
		if (clock_hold_ && !div_shown) draw_clock_tempo();
		else if (set_hold_key_ != SK_NONE && !div_shown) draw_setting_text(set_hold_key_, true);
		else if (set_show_samples_) draw_setting_text(set_show_key_, false);
	}

	/* A settings key as 3x5 text over the track rows, standing still:
	 * held, its name and value take turns (pages of up to 4 letters, 2 on
	 * 8x8, SETTING_PAGE_MS each); just changed, only the new value. */
	void __not_in_flash("draw_setting_text") draw_setting_text(uint8_t k, bool with_name)
	{
		const char *name, *val;
		bool on = false;
		switch (k) {
		case SK_CLOCK: name = mlr_clock_ext ? "EXT" : "CLK"; on = mlr_clock_on; val = nullptr; break;
		case SK_SYNC:  name = "SYNC"; on = mlr_clock_sync; val = nullptr; break;
		case SK_MON:   name = "MON"; on = mlr_monitor_mode != MLR_MON_OFF; val = nullptr; break;
		case SK_MODE:  name = "REC"; val = mlr_rec_overdub == MLR_REC_OVERDUB ? "DUB" : "REPL"; break;
		case SK_FLOW:  name = "FLOW"; val = mlr_rec_flow == MLR_REC_FLOW_DIRECT ? "DIR" : "SW"; break;
		case SK_TAKES: name = "TAKE"; val = mlr_take_mono == MLR_TAKE_MONO ? "MONO" : "ST"; break;
		case SK_SRC:   name = "SRC"; val = mlr_clock_auto ? "AUTO" : "INT"; break;
		case SK_DIV:   name = "DIV"; val = mlr_clock_div == 4u ? "/4" : mlr_clock_div == 2u ? "/2" : "/1"; break;
		default: return;
		}
		if (!val) val = on ? "ON" : "OFF";
		/* the pages: each word cut into grid-wide pieces */
		int cap = small_grid_ ? 2 : 4;
		const char *words[2] = { with_name ? name : val, val };
		int nw = with_name ? 2 : 1;
		int total = 0;
		for (int i = 0; i < nw; i++) total += ((int)strlen(words[i]) + cap - 1) / cap;
		int page = (int)((set_text_ticks_ / 3u) / SETTING_PAGE_MS % (uint32_t)total);
		for (int i = 0; i < nw; i++) {
			int len = (int)strlen(words[i]);
			int pieces = (len + cap - 1) / cap;
			if (page < pieces) {
				int at = page * cap;
				draw_word(words[i] + at, len - at < cap ? len - at : cap);
				return;
			}
			page -= pieces;
		}
	}

	/* n characters (A-Z, 0-9, '/') of 3x5 text, centred over the track rows. */
	void __not_in_flash("draw_word") draw_word(const char *t, int n)
	{
		static const uint16_t kLetter[26] = {  /* 3x5, row-major, bit 14 = top left */
			0x2BED, 0x6BAE, 0x3923, 0x6B6E, 0x79A7, 0x79A4, 0x396B, 0x5BED, 0x7497, 0x126A, 0x5BAD, 0x4927, 0x5FED,
			0x6B6D, 0x2B6A, 0x6BA4, 0x2B73, 0x6BAD, 0x388E, 0x7492, 0x5B6F, 0x5B6A, 0x5BFD, 0x5AAD, 0x5A92, 0x72A7 };
		static const uint16_t kDigit[10] = {
			0x7B6F, 0x2492, 0x73E7, 0x73CF, 0x5BC9, 0x79CF, 0x79EF, 0x7249, 0x7BEF, 0x7BCF };
		int gw = small_grid_ ? 8 : 16;
		for (int r = 1; r <= MLR_NUM_TRACKS; r++)
			for (int c = 0; c < gw; c++) grid.frameLedUnchecked(c, r, 0);
		int x0 = (gw - (n * 4 - 1)) / 2;
		for (int i = 0; i < n; i++, x0 += 4) {
			char ch = t[i];
			uint16_t g = (ch >= 'A' && ch <= 'Z') ? kLetter[ch - 'A'] : (ch >= '0' && ch <= '9') ? kDigit[ch - '0']
			           : ch == '/' ? 0x12A4 : 0;
			for (int y = 0; y < 5; y++)
				for (int x = 0; x < 3; x++) {
					int cx = x0 + x;
					if (cx >= 0 && cx < gw && (g & (1u << (14 - (y * 3 + x)))))
						grid.frameLedUnchecked(cx, 1 + y, 12);
				}
		}
	}

	/* The clock key held: the tempo in 3x5 digits over the track rows
	 * (8x8: the hundreds as one or two dots in col 0), bright while the
	 * outputs are on, dim while off; external clock: the measured tempo
	 * over a line ("EXT" while no pulses come in). */
	void __not_in_flash("draw_clock_tempo") draw_clock_tempo()
	{
		static const uint16_t kDigit[10] = {  /* 3x5, row-major, bit 14 = top left */
			0x7B6F, 0x2492, 0x73E7, 0x73CF, 0x5BC9, 0x79CF, 0x79EF, 0x7249, 0x7BEF, 0x7BCF };
		int gw = small_grid_ ? 8 : 16;
		for (int r = 1; r <= MLR_NUM_TRACKS; r++)
			for (int c = 0; c < gw; c++) grid.frameLedUnchecked(c, r, 0);
		uint8_t lvl = mlr_clock_on ? 15 : 6;
		int bpm = (int)clock_bpm_now();  /* external: measured (0 = no pulses) */
		if (mlr_clock_ext && bpm == 0) {  /* external, no pulses (yet): "EXT", not 00 */
			draw_word("EXT", small_grid_ ? 2 : 3);
			return;
		}
		if (mlr_clock_ext)  /* external clock: a line under the digits */
			for (int c = 0; c < gw; c++) grid.frameLedUnchecked(c, MLR_NUM_TRACKS, 4);
		int d[3] = { bpm / 100, (bpm / 10) % 10, bpm % 10 };
		int x0;
		if (small_grid_) {
			for (int i = 0; i < d[0]; i++) grid.frameLedUnchecked(0, 1 + 2 * i, lvl);
			x0 = 1;
		} else {
			x0 = 2;
		}
		for (int k = small_grid_ ? 1 : 0; k < 3; k++, x0 += 4) {
			if (k == 0 && d[0] == 0) continue;  /* no leading zero */
			uint16_t g = kDigit[d[k]];
			for (int y = 0; y < 5; y++)
				for (int x = 0; x < 3; x++)
					if (g & (1u << (14 - (y * 3 + x)))) grid.frameLedUnchecked(x0 + x, 1 + y, lvl);
		}
	}

	/* Bottom-half "extra" rows on a tall grid (rows 8..grid.rows()-1).
	 * A permanent free keyboard layer on 16-row grids. The pitch map repeats
	 * the top half, so middle C is at both (8,4) and (8,12). */
	void __not_in_flash("draw_extra_rows") draw_extra_rows()
	{
		if (!grid.ready() || grid.rows() <= 8) return;
		int rmax = grid.rows();
		if (rmax > MONOME_WS_GRID_MAX_Y) rmax = MONOME_WS_GRID_MAX_Y;
		int cs = cut_col_start();
		int ce = cut_col_end();
		uint16_t zone_mask = (uint16_t)(((1u << (ce - cs + 1)) - 1u) << cs);
		bool show_guide = extra_keyboard_guide_enabled();
		for (int row = 9; row < rmax && row < 15; row++) {
			uint16_t held_in_zone = (uint16_t)(grid.heldRowMask((uint8_t)row) & zone_mask);
			if (show_guide) {
				for (int internal = 0; internal < MLR_GRID_COLS; internal++) {
					uint8_t level = keyboard_guide_level(internal, row);
					if (level)
						grid_frame_led_max(cut_internal_to_grid(internal), row, level);
				}
			}
			uint8_t pat_key = (uint8_t)(extra_keyboard_state_ & EXTRA_PATTERN_KEY_MASK);
			if ((int)(pat_key >> 4) == row - 8) {
				int col = cut_internal_to_grid(pat_key & 0x0F);
				if ((replay_gate_mask_ & (1u << 6)) || grid.held((uint8_t)col, (uint8_t)row))
					grid_frame_led_max(col, row, KEY_HELD_LEVEL);
			}
		}
	}

	/* ================================================================ */
	/* Grid display: REC page                                          */
	/* ================================================================ */

	void MLR_CORE1_FLASH("update_grid_page_rec_slice") update_grid_page_rec_slice(uint8_t phase)
	{
		if (!grid.ready()) return;
		if (phase == 0) {
			grid.frameClear();
			grid.frameLedUnchecked(0, 0, 15);  /* REC = active */
			grid.frameLedUnchecked(1, 0,  4);  /* CUT = dim */
			draw_row0_nav();
			return;
		}
		if (phase > MLR_NUM_TRACKS) {
			draw_bottom_vu_row();
			draw_extra_rows();
			grid.submitFrame();
			return;
		}

		bool recording = (mlr_rec_track >= 0);
		bool rec_pos = grid_render_rec_pos_;
		bool gated_rec_ready = rec_pos && rec_armed_track < 0;
		bool direct_flow = !rec_pos && mlr_rec_flow == MLR_REC_FLOW_DIRECT;

		int pc = play_col();
		bool alt_held = grid_render_delete_action_held_;
		uint8_t cycled = alt_held ? cycled_group_mask() : 0;

		int t = (int)phase - 1;
		{
			int row = t + 1;

			bool has = mlr_tracks[t].has_content;
			bool armed = (rec_armed_track == t);
			bool actively_rec = (recording && t == mlr_rec_track && t != mlr_od_track); /* overdub: keep the playhead */
			bool listening = direct_flow && !has;  /* Direct flow: an armed empty track */
			/* Overdub session on this row: Wait (pass starts at the next wrap),
			 * Active (shown as recording), Finish (silent re-encode to the wrap). */
			uint8_t od_state = (mlr_od_track == t) ? mlr_od_state : (uint8_t)MLR_OD_IDLE;
			bool od_busy = od_state != MLR_OD_IDLE;
			bool rec_like = actively_rec || od_busy;

			/* col 0 (and col 1 on 16-wide): paired channel-select + arm/status indicator.
			 * On 8x8 grids only col 0 is the arm indicator. */
			uint8_t state_bright;
			if (od_state == MLR_OD_WAIT) {
				state_bright = (rec_blink & 1) ? 12 : 2;  /* fast flicker: waiting for the wrap */
			} else if (od_state == MLR_OD_FINISH) {
				int d = 8 - (int)rec_blink;
				state_bright = (uint8_t)(12 - (d < 0 ? -d : d));  /* slow swell: finishing the pass */
			} else if (actively_rec) {
				state_bright = (rec_blink & 2) ? 15 : 4;
			} else if (armed && (!take_ready(t) || rec_start_lockout_samples_ > 0 ||
			                     (bar_wait_samples_ && bar_wait_track_ == t))) {
				state_bright = (rec_blink & 1) ? 12 : 2;  /* fast flicker: the spare slot is being erased (or the re-arm delay, or the bar) */
			} else if (armed && listening) {
				state_bright = (rec_blink & 0xA) ? 3 : 12;  /* double blink: waiting for the input */
			} else if (armed) {
				state_bright = (rec_blink & 8) ? 12 : 3;
			} else if (gated_rec_ready) {
				state_bright = (rec_blink & 4) ? 10 : 3;
			} else {
				state_bright = has ? 6 : 3;
			}
			if ((copy_flash_mask_ & (1u << t)) && copy_flash_samples_remaining_ > 0) {
				bool on = (copy_flash_samples_remaining_ / copy_flash_period_) & 1;
				state_bright = on ? 15 : 0;
			}
			if (refuse_flash_track_ == t && refuse_flash_samples_remaining_ > 0) {
				bool on = (refuse_flash_samples_remaining_ / REFUSE_FLASH_PERIOD_SAMPLES) & 1;
				state_bright = on ? 15 : 0;  /* overdub refused */
			}
			if (small_grid_) {
				/* 8x8: col 0 alone keeps today's record-arm semantics. */
				grid.frameLedUnchecked(0, row, state_bright);
			} else if (stereo_input()) {
				/* stereo: col 0 = arm/state, col 1 = balance key (lit while held) */
				grid.frameLedUnchecked(0, row, state_bright);
				grid.frameLedUnchecked(1, row, (bal_hold_mask_ & (1u << t)) ? 15 : 4);
			} else {
				uint8_t ch = mlr_tracks[t].recorded_channel;
				bool user_chosen = mlr_tracks[t].channel_user_chosen;
				uint8_t col0_bright, col1_bright;
				if (!has && !armed && !rec_like) {
					col0_bright = state_bright;
					col1_bright = state_bright;
				} else if (ch == MLR_CH_AB) {
					/* A+B: both keys carry the state (arm flash, or full when
					 * idle; no pan display, since pan is ignored). */
					col0_bright = state_bright;
					col1_bright = state_bright;
				} else if (mlr_pan_enabled && !armed && !rec_like) {
					/* Output pan across the two keys: hard left = key 1 only
					 * (like dual-mono channel 1), centre = both at half. */
					int e = mlr_pan_effective_q8(t) + MLR_PAN_STEPS * 256;  /* 0..3072, includes CV */
					int span = 2 * MLR_PAN_STEPS * 256;
					col0_bright = (uint8_t)((state_bright * (span - e) + span / 2) / span);
					col1_bright = (uint8_t)((state_bright * e + span / 2) / span);
				} else {
					uint8_t selected = state_bright;
					uint8_t other    = 0;
					if (!user_chosen && state_bright > 4) {
						other    = 2;
						selected = (uint8_t)(state_bright - 1);
					}
					if (ch == MLR_CH_B) { col0_bright = other;    col1_bright = selected; }
					else                { col0_bright = selected; col1_bright = other;    }
				}
				if ((copy_flash_mask_ & (1u << t)) && copy_flash_samples_remaining_ > 0) {
					bool on = (copy_flash_samples_remaining_ / copy_flash_period_) & 1;
					col0_bright = on ? 15 : 0;
				}
				grid.frameLedUnchecked(0, row, col0_bright);
				grid.frameLedUnchecked(1, row, col1_bright);
			}

			/* play col: play/stop/gate indicator */
			uint8_t play_bright;
			if (mlr_gate_mode[t]) {
				play_bright = (gate_pulse & 8) ? 12 : 4;
				if (mlr_tracks[t].playing) play_bright = 15;
			} else {
				play_bright = mlr_tracks[t].playing ? 15 : (has ? 6 : 3);
			}
			if (cycled && (cycled & (1u << t))) {
				/* DELETE is held: cycle through existing groups, fast-blinking
				 * each group's members in turn so the user can see which play
				 * keys would dissolve which group. */
				play_bright = (gate_pulse & 4) ? 15 : 2;
			}
			if ((group_flash_mask_ & (1u << t)) && group_flash_samples_remaining_ > 0) {
				bool on = (group_flash_samples_remaining_ / group_flash_period_) & 1;
				play_bright = on ? 15 : 0;
			}
			grid.frameLedUnchecked(pc, row, play_bright);

			if (small_grid_) {
				/* 8x8 REC: col 1=reverse, cols 2-6=speed */
				/* record progress: cols 1-6 during recording */
				if (actively_rec) {
					uint32_t progress = mlr_get_rec_progress() * 6 / mlr_max_frames(mlr_rec_channels());
					if (progress > 6) progress = 6;
					for (uint32_t c = 0; c < progress; c++)
						grid.frameLedUnchecked(c + 1, row, 12);
					if (progress < 6)
						grid.frameLedUnchecked(progress + 1, row, (rec_blink & 2) ? 8 : 0);
				} else {
					/* reverse: col 1 */
					grid.frameLedUnchecked(1, row, mlr_tracks[t].reverse ? 12 : 4);

					/* speed: cols 2-6 (5 slots) */
					int scol = speed_shift_to_col_small(mlr_tracks[t].speed_shift);
					if (scol >= 2 && scol <= 6)
						grid.frameLedUnchecked(scol, row, 14);
					/* dim 1x indicator (col 4) when not selected */
					if (scol != 4)
						grid.frameLedUnchecked(4, row, 3);
				}
			} else {
				/* 16x8 REC: cols 0-1=channel+arm indicator (drawn above),
				 * cols 2-6=mixer (5 slots), col 7=reverse, cols 8-14=speed */
				/* record progress: cols 2–6 (overlays mixer during recording);
				 * in Overdub mode an armed/overdubbing row shows the dub level */
				if (dub_row(t)) {
					int sel = mlr_dub_q8_slot(mlr_dub_q8);
					for (int c = 0; c < MLR_DUB_SLOTS; c++)
						grid.frameLedUnchecked(c + 2, row, c == sel ? 14 : 3);
				} else if (actively_rec) {
					uint32_t progress = mlr_get_rec_progress() * 5 / mlr_max_frames(mlr_rec_channels());
					if (progress > 5) progress = 5;
					for (uint32_t c = 0; c < progress; c++)
						grid.frameLedUnchecked(c + 2, row, 12);
					if (progress < 5)
						grid.frameLedUnchecked(progress + 2, row, (rec_blink & 2) ? 8 : 0);
				} else if (has || armed) {
					/* volume mixer: 5 slots on cols 2..6, slot 1 (col 3) = unity */
					static uint8_t vol_gradient[MLR_NUM_VOL_SLOTS] = { 12, 9, 6, 3, 1 };
					uint8_t cur_slot = mlr_tracks[t].volume_slot;
					if (cur_slot >= MLR_NUM_VOL_SLOTS) cur_slot = MLR_NUM_VOL_SLOTS - 1;
					for (int c = 0; c < MLR_NUM_VOL_SLOTS; c++) {
						if ((uint8_t)c == cur_slot)
							grid.frameLedUnchecked(c + 2, row, 14);  /* active level */
						else if ((uint8_t)c > cur_slot)
							grid.frameLedUnchecked(c + 2, row, vol_gradient[c]);
						/* cols above current level stay off */
					}
				}

				grid.frameLedUnchecked(7, row, mlr_tracks[t].reverse ? 12 : 4);

				/* cols 8–14: speed selection (col 11 = 1x) — show for all tracks;
				 * an overdub (armed and waiting for the loop point, running or
				 * finishing its pass) shows its place in the loop there
				 * instead, filling like a first take's progress (speed is
				 * locked at 1x meanwhile) */
				const mlr_track_t *otr = &mlr_tracks[t];
				if (dub_row(t) && otr->playing && otr->length_samples) {
					uint32_t pos = (uint32_t)(((uint64_t)otr->playhead * 7u) / otr->length_samples);
					if (pos > 7) pos = 7;
					for (uint32_t c = 0; c < pos; c++)
						grid.frameLedUnchecked((int)c + 8, row, mlr_od_track == t && mlr_od_state >= MLR_OD_ACTIVE ? 12 : 5);
					if (pos < 7)
						grid.frameLedUnchecked((int)pos + 8, row, (rec_blink & 2) ? 8 : 0);
				} else {
					int speed_col = mlr_tracks[t].speed_shift + 11;
					if (speed_col >= 8 && speed_col <= 14)
						grid.frameLedUnchecked(speed_col, row, 14);
					if (speed_col != 11)
						grid.frameLedUnchecked(11, row, 3);  /* dim 1x indicator when not selected */
				}

				if (lpf_hold_mask_ & (1u << t)) {
					/* low-pass at its current (possibly gliding) position: bright
					 * spot crossfading between keys, fading to the left (darker),
					 * off to the right; fully open lights the whole mixer row */
					static const uint8_t fade[] = { 14, 9, 6, 4, 2, 2 };
					int32_t p = (int32_t)(mlr_tracks[t].lpf_pos >> 12);  /* key position, Q8 */
					for (int c = 0; c < MLR_LPF_SLOTS; c++) {
						int32_t d = p - c * 256;  /* how far the cutoff is right of this key */
						uint8_t lvl;
						if (d >= 0) {
							int i = d >> 8, f = d & 255;  /* interpolate the fade by distance */
							lvl = (uint8_t)(fade[i] + (((fade[i + 1] - fade[i]) * f) >> 8));
						} else if (d > -256) {
							lvl = (uint8_t)((14 * (256 + d)) >> 8);  /* next key brightening */
						} else {
							lvl = 0;
						}
						grid.frameLedUnchecked(c + 2, row, lvl);
					}
					grid.frameLedUnchecked(7, row, 15);
				}
				if (bal_hold_mask_ & (1u << t)) {
					/* balance at its (gliding) position incl. CV In 1 on cols 2-6
					 * (L6 L3 C R3 R6): a bright spot sliding between keys */
					int32_t p = ((int32_t)mlr_pan_effective_q8(t) + MLR_PAN_STEPS * 256) * 2 / MLR_PAN_STEPS;
					for (int c = 0; c < 5; c++) {
						int32_t d = p - c * 256;  /* key position, Q8 */
						if (d < 0) d = -d;
						uint8_t lvl = (d >= 256) ? 2 : (uint8_t)(2 + ((12 * (256 - d)) >> 8));
						grid.frameLedUnchecked(c + 2, row, lvl);
					}
				}
				if (t == pan_mode_track_) {
					/* gliding position incl. CV In 1, so the row moves with the sound */
					draw_pan_row(row, mlr_pan_effective_q8(t));
				}
			}
		}
	}

	/* Pan mode: keys 3..16 show the pan, bright at the selected step (keys 9
	 * and 10 together for centre), with a long, gentle fade across the row so
	 * it reads differently from the short level gradient on other tracks.
	 * Takes the position in 1/256 steps and blends between keys, so glides
	 * and CV moves slide across the row instead of hopping key to key. */
	void __not_in_flash("draw_pan_row") draw_pan_row(int row, int pan_q8)
	{
		static const uint8_t fade[] = { 15, 9, 7, 6, 5, 4, 3, 2, 1 };
		const int N = (int)sizeof(fade) - 1;
		/* Bright span in columns, Q8: one key off centre, the two centre keys
		 * at 0; between 0 and +-1 step the span narrows from both to one. */
		int p = pan_q8;
		int lo = p < 0 ? p + 8 * 256 : (p < 256 ? 8 * 256 + 2 * p : p + 9 * 256);
		int hi = p > 0 ? p + 9 * 256 : (p > -256 ? 9 * 256 + 2 * p : p + 8 * 256);
		for (int c = 2; c <= 15; c++) {
			int x = c * 256;
			int d = x < lo ? lo - x : (x > hi ? x - hi : 0);  /* Q8 keys */
			int i = d >> 8, f = d & 255;
			uint8_t lvl = i >= N ? fade[N]
			            : (uint8_t)(fade[i] - (((fade[i] - fade[i + 1]) * f + 128) >> 8));
			grid.frameLedUnchecked(c, row, lvl);
		}
		grid.frameLedUnchecked(0, row, 15);
		grid.frameLedUnchecked(1, row, 15);
	}

	/* ================================================================ */
	/* Grid display: CUT page                                          */
	/* ================================================================ */

	void MLR_CORE1_FLASH("update_grid_page_cut_slice") update_grid_page_cut_slice(uint8_t phase)
	{
		if (!grid.ready()) return;
		if (phase == 0) {
			grid.frameClear();
			grid.frameLedUnchecked(0, 0,  4);  /* REC = dim */
			grid.frameLedUnchecked(1, 0, 15);  /* CUT = active */
			draw_row0_nav();
			return;
		}
		if (phase > MLR_NUM_TRACKS) {
			draw_empty_track_keyboard_overlay();
			draw_bottom_vu_row();
			draw_extra_rows();
			grid.submitFrame();
			return;
		}

		bool recording = (mlr_rec_track >= 0);

		int cs = cut_col_start();
		int nc = cut_cols();

		int t = (int)phase - 1;
		{
			int row = t + 1;
			bool has = mlr_tracks[t].has_content;
			bool actively_rec = (recording && t == mlr_rec_track && t != mlr_od_track); /* overdub: keep the playhead */

			/* recording track: progress bar on cut columns */
			if (actively_rec) {
				uint32_t progress = mlr_get_rec_progress() * (uint32_t)nc / mlr_max_frames(mlr_rec_channels());
				if (progress > (uint32_t)nc) progress = (uint32_t)nc;
				for (uint32_t c = 0; c < progress; c++)
					grid.frameLedUnchecked((int)c + cs, row, 12);
				if (progress < (uint32_t)nc)
					grid.frameLedUnchecked((int)progress + cs, row, (rec_blink & 2) ? 8 : 0);
				return;
			}

			/* show loop zone dim even when stopped */
			int loop_s = -1, loop_e = -1;
			mlr_get_loop_cols(t, &loop_s, &loop_e);
			if (loop_s >= 0) {
				/* remap internal loop cols to display cols */
				int ds = cut_internal_to_grid(loop_s);
				int de = cut_internal_to_grid(loop_e);
				for (int c = ds; c <= de; c++)
					grid.frameLedUnchecked(c, row, 4);
			}

			if (!has) {
				return;
			}

			/* Gate-paused grouped tracks keep showing their frozen playhead. */
			if (!mlr_tracks[t].playing && !track_gate_paused(t)) return;

			int icol = mlr_get_column(t);  /* 0–15 internal */
			int gcol = cut_internal_to_grid(icol);
			grid.frameLedUnchecked(gcol, row, 15);
		}
	}

	/* ---- grid display: flushing to flash ---- */
	void MLR_CORE1_FLASH("update_grid_flushing") update_grid_flushing()
	{
		if (!grid.ready()) return;
		grid.frameClear();

		int nc = cut_cols();
		int cs = cut_col_start();
		/* saving animation: sweep across cut columns */
		static uint8_t sweep = 0;
		sweep = (sweep + 1) % nc;
		int row = (mlr_get_flush_track() >= 0) ? mlr_get_flush_track() + 1 : 1;
		for (int c = 0; c < nc; c++) {
			int dist = (c - sweep);
			if (dist < 0) dist = -dist;
			int bright = 15 - dist * 2;
			if (bright < 0) bright = 0;
			grid.frameLedUnchecked(c + cs, row, bright);
		}
		draw_bottom_vu_row();
		grid.submitFrame();
	}

	void MLR_CORE1_FLASH("update_grid_slice") update_grid_slice()
	{
		int8_t phase_signed = grid_redraw_phase_;
		if (phase_signed < 0) return;
		uint8_t phase = (uint8_t)phase_signed;
		if (grid_redraw_flushing_)
			update_grid_flushing();
		else if (grid_redraw_page_ == PAGE_REC)
			update_grid_page_rec_slice(phase);
		else
			update_grid_page_cut_slice(phase);

		if (grid_redraw_flushing_ || phase >= MLR_NUM_TRACKS + 1)
			grid_redraw_phase_ = -1;
		else
			grid_redraw_phase_++;
	}

	void __not_in_flash("apply_panel_vu_leds") apply_panel_vu_leds()
	{
		if (!panel_vu_led_pending_) return;
		uint16_t led0 = panel_vu_led_[0];
		uint16_t led1 = panel_vu_led_[1];
		uint16_t led2 = panel_vu_led_[2];
		uint16_t led3 = panel_vu_led_[3];
		uint16_t led4 = panel_vu_led_[4];
		uint16_t led5 = panel_vu_led_[5];
		panel_vu_led_pending_ = false;
		LedBrightness(0, led0);
		LedBrightness(1, led1);
		LedBrightness(2, led2);
		LedBrightness(3, led3);
		LedBrightness(4, led4);
		LedBrightness(5, led5);
	}
};

/* ------------------------------------------------------------------ */
/* C-linkage hook called by mlr.c::event_exec for every replayed      */
/* pattern/recall event. Routes cut events to the same trigger path   */
/* manual gestures use, so CV/pulse outputs replay along with the     */
/* recorded performance.                                              */
/* ------------------------------------------------------------------ */

extern "C" void __not_in_flash_func(mlr_event_playback_hook)(const mlr_event_t *e)
{
	if (!e) return;
	if (!MLRCard::s_card_) return;
	if (e->type == MLR_EVT_CUT || e->type == MLR_EVT_GROUP_CUT) {
		MLRCard::s_card_->pattern_cut_trigger((int)e->track, (int)e->param_a, mlr_event_playback_source);
	} else if (e->type == MLR_EVT_CUT_RELEASE) {
		MLRCard::s_card_->cut_release_trigger((int)e->track);
	} else if (e->type == MLR_EVT_STOP && mlr_event_playback_source == MLR_PLAYBACK_SOURCE_PATTERN) {
		MLRCard::s_card_->pattern_stop_trigger((int)e->track);
	}
}

/* ------------------------------------------------------------------ */
/* main                                                               */
/* ------------------------------------------------------------------ */

int main()
{
	vreg_set_voltage(VREG_VOLTAGE_1_20);
	sleep_ms(10);
	set_sys_clock_khz(192000, true);

	/* DFP: we're the host → normal grid/audio mode */
	MLRCard card;
	card.Run();
}
