/**
 * mlr.c — MLR track engine v2 implementation.
 *
 * Playback: core 1 copies packed 12-bit PCM from flash → PCM ring buffer.
 *           core 0 unpacks it from the ring buffer. Never touches flash.
 * Recording: core 0 packs 12-bit PCM into page ring.
 *            core 1 drains page ring to flash with JIT sector erase.
 * Seeking:   core 0 sets seek target, core 1 flushes ring + refills.
 */

#include "mlr.h"
#include "mix_block.h"
#include <string.h>
#include "hardware/flash.h"
#include "hardware/sync.h"
#ifdef MLR_PERF_PROFILING
#include "hardware/clocks.h"
#include "hardware/structs/timer.h"
#endif
#include "pico/time.h"
#include "pico/platform.h"
#ifdef MLR_PERF_PROFILING
#include "hardware/structs/systick.h"
#endif
#if MLR_ERASE_SUSPEND
#include "flash_sus.h"
#endif

#ifndef XIP_BASE
#define XIP_BASE 0x10000000
#endif

/* Cold code kept in flash instead of copied to RAM (copy_to_ram binary).
 * Only for functions core 0 never runs while core 1 may be erasing flash:
 * boot-time init, or core-1-only work such as the sample-manager rescan. */
#ifndef MLR_COLD_FUNC  /* the host simulator (tools/sim) sets it empty */
#define MLR_COLD_FUNC __attribute__((section(".flashdata.mlr_cold")))
#endif

static void MLR_COLD_FUNC restore_loop_stopped(int track, int col_start, int col_end);

/* ------------------------------------------------------------------ */
/* Globals                                                            */
/* ------------------------------------------------------------------ */

mlr_track_t     mlr_tracks[MLR_NUM_TRACKS];
volatile int    mlr_rec_track  = -1;
volatile bool   mlr_flushing   = false;
volatile bool   mlr_copying    = false;
mlr_page_ring_t mlr_page_ring;
volatile uint16_t mlr_master_level_raw = 4095;
volatile bool     mlr_master_override = false;
static volatile uint8_t mlr_wrap_event_mask;

mlr_pattern_t   mlr_patterns[MLR_NUM_PATTERNS];
mlr_recall_t    mlr_recalls[MLR_NUM_RECALLS];
volatile bool   mlr_scene_saving = false;
volatile uint8_t mlr_rot_range_pct = MLR_ROT_RANGE_DEFAULT;
volatile bool   mlr_settings_save_pending = false;
volatile uint8_t mlr_cv2_mode = MLR_CV2_MODE_FILTER;
volatile uint8_t mlr_cv1_target = MLR_CV_TARGET_LAST;
volatile uint8_t mlr_cv2_target = MLR_CV_TARGET_LAST;
volatile uint8_t mlr_monitor_mode = MLR_MON_DEFAULT;
volatile uint8_t mlr_rec_flow = MLR_REC_FLOW_DIRECT;
volatile uint8_t mlr_input_mode = MLR_INPUT_STEREO;
volatile uint8_t mlr_take_mono = MLR_TAKE_STEREO;
volatile uint8_t mlr_clock_on = 0;
volatile uint8_t mlr_clock_bpm = MLR_CLOCK_BPM_DEFAULT;
volatile uint8_t mlr_clock_sync = 0;
volatile uint8_t mlr_clock_auto = 1;
volatile uint8_t mlr_clock_ext = 0;
volatile uint8_t mlr_clock_div = MLR_CLOCK_DIV_DEFAULT;
volatile uint8_t mlr_pattern_sync_bpm = 0;
uint8_t mlr_lane_pan_pending[MLR_NUM_TRACKS];
volatile uint8_t mlr_rec_overdub = MLR_REC_REPLACE;
volatile uint16_t mlr_dub_q8 = MLR_DUB_DEFAULT_Q8;
volatile int     mlr_od_track = -1;
volatile uint8_t mlr_od_state = MLR_OD_IDLE;
int16_t          mlr_od_input;
int16_t          mlr_od_input_r;
volatile bool   mlr_pan_enabled = false;
volatile int    mlr_recall_active = -1;
static uint32_t mlr_clock_ms = 0;

static inline uint32_t page_ring_used_pages(void);

static inline void note_track_wrap(int track)
{
	if (track >= 0 && track < MLR_NUM_TRACKS)
		mlr_wrap_event_mask |= (uint8_t)(1u << track);
}

uint8_t __not_in_flash_func(mlr_consume_wrap_events)(void)
{
	uint8_t mask = mlr_wrap_event_mask;
	mlr_wrap_event_mask = 0;
	return mask;
}

#ifdef MLR_PERF_PROFILING
volatile mlr_perf_t mlr_perf;
volatile uint32_t mlr_perf_reset_request;
volatile uint32_t mlr_perf_process_sample_count;
volatile uint32_t mlr_perf_process_sample_last_us;
volatile uint32_t mlr_perf_process_sample_max_us;
volatile uint32_t mlr_perf_process_sample_hist[MLR_PERF_HIST_BUCKETS];
volatile uint32_t mlr_perf_isr_cyc_max, mlr_perf_isr_cyc_sum, mlr_perf_isr_count;
volatile uint32_t mlr_perf_mix_cyc_max, mlr_perf_mix_cyc_sum;
volatile uint32_t mlr_perf_filt_cyc_max, mlr_perf_filt_cyc_sum;
#ifdef MLR_PERF_DETAIL
static uint32_t perf_filt_cyc;  /* filter cycles in the current mix */
#endif

/* SysTick down-counter, free running at the core clock (core 0 only). */
uint32_t __not_in_flash_func(mlr_perf_cycles_now)(void)
{
	if (!(systick_hw->csr & 1u)) {
		systick_hw->rvr = 0x00FFFFFFu;
		systick_hw->cvr = 0;
		systick_hw->csr = 5u;  /* enable, processor clock, no interrupt */
	}
	return systick_hw->cvr;
}

static inline uint32_t perf_cycles_since(uint32_t start)
{
	return (start - systick_hw->cvr) & 0x00FFFFFFu;
}

/* Deferred DSP (ComputerCard.h): cycles the audio ISR took from the worker,
 * left out of the worker's own timings; output queue underruns and the
 * lowest queue level seen; worker cycles per sample. */
volatile uint32_t mlr_perf_isr_steal, mlr_perf_defer_underruns, mlr_perf_defer_min_level = 0xFFFFFFFFu;
volatile uint32_t mlr_perf_worker_cyc_max, mlr_perf_worker_cyc_sum;
volatile uint32_t mlr_perf_pwm_cyc_sum;  /* CV PWM interrupt cycles (not >> 4) */

volatile uint32_t mlr_perf_probe_max[MLR_PERF_PROBES], mlr_perf_probe_sum[MLR_PERF_PROBES];
static uint32_t perf_probe_last, perf_probe_steal;

void __not_in_flash_func(mlr_perf_probe_start)(void)
{
	perf_probe_steal = mlr_perf_isr_steal;
	perf_probe_last = mlr_perf_cycles_now();
}

void __not_in_flash_func(mlr_perf_probe)(int i)
{
	uint32_t now = systick_hw->cvr;
	uint32_t steal = mlr_perf_isr_steal;
	uint32_t d = ((perf_probe_last - now) & 0x00FFFFFFu) - (steal - perf_probe_steal);
	perf_probe_steal = steal;
	if ((int32_t)d < 0) d = 0;
	if (d > mlr_perf_probe_max[i]) mlr_perf_probe_max[i] = d;
	mlr_perf_probe_sum[i] += d >> 4;
	perf_probe_last = systick_hw->cvr;  /* skip this probe's own cost */
}

void __not_in_flash_func(mlr_perf_note_isr_cycles)(uint32_t cycles)
{
	if (cycles > mlr_perf_isr_cyc_max) mlr_perf_isr_cyc_max = cycles;
	mlr_perf_isr_cyc_sum += cycles >> 4;
	mlr_perf_isr_count++;
}
volatile uint32_t mlr_perf_process_sample_overruns;
volatile uint32_t mlr_perf_process_sample_ui_max_us;
volatile uint32_t mlr_perf_process_sample_ui_overruns;
volatile uint32_t mlr_perf_process_sample_audio_max_us;
volatile uint32_t mlr_perf_process_sample_audio_overruns;
volatile uint32_t mlr_perf_ui_section_last_us[MLR_PERF_UI_SECTIONS];
volatile uint32_t mlr_perf_ui_section_max_us[MLR_PERF_UI_SECTIONS];
volatile uint32_t mlr_perf_ui_section_overruns[MLR_PERF_UI_SECTIONS];
volatile uint32_t mlr_perf_pcm_ring_avail[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_pcm_ring_min[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_pcm_underruns[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_seek_underruns[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_seek_waits[MLR_NUM_TRACKS];  /* frames silent at a cut, waiting for core 1 */
volatile uint32_t mlr_perf_seek_wait_episodes, mlr_perf_seek_wait_max;  /* waits; the longest (frames) */
volatile uint32_t mlr_perf_seek_yields;  /* serve_seeks left a cut for a ring due a refill, or for the next call */
volatile uint32_t mlr_perf_wrap_fades;  /* wraps faded out and in: no crossfade ready in time */
static uint16_t perf_seek_wait_run[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_reverse_toggle_avail[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_reverse_handoff_avail[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_reverse_handoff_count[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_page_ring_max;
volatile uint32_t mlr_perf_seek_count[MLR_NUM_TRACKS];
volatile uint32_t mlr_perf_grid_frame_drops;
volatile uint32_t mlr_perf_grid_event_drops;
volatile uint32_t mlr_perf_grid_poll_events_last;
volatile uint32_t mlr_perf_grid_poll_events_max;
volatile uint32_t mlr_perf_grid_poll_backlog_last;
volatile uint32_t mlr_perf_grid_poll_backlog_max;
volatile uint32_t mlr_perf_rec_page_flush_count;
volatile uint32_t mlr_perf_scene_save_count;
volatile uint32_t mlr_perf_refill_max_us;
volatile uint32_t mlr_perf_seek_max_us;
volatile uint32_t mlr_perf_flash_erase_max_us;
volatile uint32_t mlr_perf_flash_program_max_us;
volatile uint32_t mlr_perf_adc_mux_resets;
volatile uint32_t mlr_perf_adc_fifo_level_max;
volatile uint32_t mlr_perf_rot_seam_fades;
volatile uint32_t mlr_perf_rot_seam_hard;
volatile uint32_t mlr_perf_rot_preview_waits;
volatile uint32_t mlr_perf_rot_xfade_skips;
volatile uint32_t mlr_perf_rot_map_errors;
volatile uint32_t mlr_perf_rot_samples;
volatile uint32_t mlr_perf_fill_resyncs;
volatile uint32_t mlr_perf_erase_holds;
volatile uint32_t mlr_perf_erase_hold_max_us;
volatile uint32_t mlr_perf_erase_forced;
volatile uint32_t mlr_perf_rec_page_drops;
volatile uint32_t mlr_perf_overdub_passes;
volatile uint32_t mlr_perf_overdub_commits;
volatile uint32_t mlr_perf_overdub_junctions;
volatile uint32_t mlr_perf_overdub_starves;
volatile uint32_t mlr_perf_overdub_overflows;
volatile uint32_t mlr_perf_overdub_erase_holds;
volatile uint32_t mlr_perf_overdub_ring_max;
volatile uint32_t mlr_perf_overdub_skips;
volatile uint32_t mlr_perf_overdub_erase_waits;
volatile uint32_t mlr_perf_overdub_lands;
volatile uint32_t mlr_perf_bg_erases;
volatile uint32_t mlr_perf_bg_fallbacks;
volatile uint32_t mlr_perf_takes_behind;

static inline void perf_update_max(volatile uint32_t *dst, uint32_t value)
{
	if (value > *dst) *dst = value;
}

static inline void perf_note_pcm_avail(int track, uint32_t avail)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if ((mlr_perf_process_sample_count & 7u) != (uint32_t)track) return;
	mlr_perf_pcm_ring_avail[track] = avail;
	if (avail < mlr_perf.pcm_ring_min[track]) {
		mlr_perf.pcm_ring_min[track] = avail;
		mlr_perf_pcm_ring_min[track] = avail;
	}
}

static inline void perf_service_reset_request(void)
{
	if (mlr_perf_reset_request) mlr_perf_reset();
}

static inline void perf_note_page_ring_used(void)
{
	uint32_t used = page_ring_used_pages();
	perf_update_max(&mlr_perf.page_ring_max, used);
	perf_update_max(&mlr_perf_page_ring_max, used);
}

/* What core 1 is doing, for the underrun context (TEMP diagnostics):
 * 1 erase, 2 program, 3 seek, 4 refill. */
volatile uint8_t mlr_perf_c1_doing;
volatile uint32_t mlr_perf_ur_doing[5], mlr_perf_ur_od[4], mlr_perf_ur_first_ms, mlr_perf_reset_ms;
/* Record page drops (the page ring full: a take or an overdub pass core 1
 * can't keep up with), for the rig (0xED): the first one's time, core 1's
 * activity at each, and at the first the erase in flight (length, slices
 * run, us since it started; 0: none), core 1's time between slices
 * (bge_gap_us) and the 4 KB erase time it measured (od_e4_us); deadline
 * slices run (bg_service) since the reset. */
volatile uint32_t mlr_perf_drop_first_ms, mlr_perf_drop_doing[5], mlr_perf_drop_erase[5];
volatile uint32_t mlr_perf_deadline_slices;

static void perf_flash_erase(uint32_t off, size_t bytes)
{
	uint32_t start = time_us_32();
	mlr_perf_c1_doing = 1;
	flash_range_erase(off, bytes);
	mlr_perf_c1_doing = 0;
	uint32_t elapsed = time_us_32() - start;
	perf_update_max(&mlr_perf.flash_erase_max_us, elapsed);
	perf_update_max(&mlr_perf_flash_erase_max_us, elapsed);
}

static void perf_flash_program(uint32_t off, const uint8_t *data, size_t bytes)
{
	uint32_t start = time_us_32();
	mlr_perf_c1_doing = 2;
	flash_range_program(off, data, bytes);
	mlr_perf_c1_doing = 0;
	uint32_t elapsed = time_us_32() - start;
	perf_update_max(&mlr_perf.flash_program_max_us, elapsed);
	perf_update_max(&mlr_perf_flash_program_max_us, elapsed);
}

void MLR_COLD_FUNC mlr_perf_reset(void)  /* core 1 (io_task start) and boot */
{
	mlr_perf_reset_ms = to_ms_since_boot(get_absolute_time());
	mlr_perf_ur_first_ms = 0;
	mlr_perf_drop_first_ms = 0;
	memset((void *)mlr_perf_drop_doing, 0, sizeof(mlr_perf_drop_doing));
	memset((void *)mlr_perf_drop_erase, 0, sizeof(mlr_perf_drop_erase));
	mlr_perf_deadline_slices = 0;
	memset((void *)mlr_perf_ur_doing, 0, sizeof(mlr_perf_ur_doing));
	memset((void *)mlr_perf_ur_od, 0, sizeof(mlr_perf_ur_od));
	memset((void *)&mlr_perf, 0, sizeof(mlr_perf));
	mlr_perf_reset_request = 0;
	mlr_perf_process_sample_count = 0;
	mlr_perf_process_sample_last_us = 0;
	mlr_perf_process_sample_max_us = 0;
	memset((void *)mlr_perf_process_sample_hist, 0, sizeof(mlr_perf_process_sample_hist));
	mlr_perf_isr_cyc_max = mlr_perf_isr_cyc_sum = mlr_perf_isr_count = 0;
	memset((void *)mlr_perf_probe_max, 0, sizeof(mlr_perf_probe_max));
	memset((void *)mlr_perf_probe_sum, 0, sizeof(mlr_perf_probe_sum));
	mlr_perf_defer_underruns = 0;
	mlr_perf_defer_min_level = 0xFFFFFFFFu;
	mlr_perf_worker_cyc_max = mlr_perf_worker_cyc_sum = 0;
	mlr_perf_pwm_cyc_sum = 0;
	mlr_perf_mix_cyc_max = mlr_perf_mix_cyc_sum = 0;
	mlr_perf_filt_cyc_max = mlr_perf_filt_cyc_sum = 0;
	mlr_perf_process_sample_overruns = 0;
	mlr_perf_process_sample_ui_max_us = 0;
	mlr_perf_process_sample_ui_overruns = 0;
	mlr_perf_process_sample_audio_max_us = 0;
	mlr_perf_process_sample_audio_overruns = 0;
	memset((void *)mlr_perf_ui_section_last_us, 0, sizeof(mlr_perf_ui_section_last_us));
	memset((void *)mlr_perf_ui_section_max_us, 0, sizeof(mlr_perf_ui_section_max_us));
	memset((void *)mlr_perf_ui_section_overruns, 0, sizeof(mlr_perf_ui_section_overruns));
	memset((void *)mlr_perf_pcm_ring_avail, 0, sizeof(mlr_perf_pcm_ring_avail));
	memset((void *)mlr_perf_pcm_underruns, 0, sizeof(mlr_perf_pcm_underruns));
	memset((void *)mlr_perf_seek_underruns, 0, sizeof(mlr_perf_seek_underruns));
	memset((void *)mlr_perf_seek_waits, 0, sizeof(mlr_perf_seek_waits));
	mlr_perf_seek_wait_episodes = mlr_perf_seek_wait_max = 0;
	mlr_perf_seek_yields = 0;
	mlr_perf_wrap_fades = 0;
	memset((void *)mlr_perf_reverse_toggle_avail, 0, sizeof(mlr_perf_reverse_toggle_avail));
	memset((void *)mlr_perf_reverse_handoff_avail, 0, sizeof(mlr_perf_reverse_handoff_avail));
	memset((void *)mlr_perf_reverse_handoff_count, 0, sizeof(mlr_perf_reverse_handoff_count));
	mlr_perf_page_ring_max = 0;
	memset((void *)mlr_perf_seek_count, 0, sizeof(mlr_perf_seek_count));
	mlr_perf_grid_frame_drops = 0;
	mlr_perf_grid_event_drops = 0;
	mlr_perf_grid_poll_events_last = 0;
	mlr_perf_grid_poll_events_max = 0;
	mlr_perf_grid_poll_backlog_last = 0;
	mlr_perf_grid_poll_backlog_max = 0;
	mlr_perf_rec_page_flush_count = 0;
	mlr_perf_scene_save_count = 0;
	mlr_perf_refill_max_us = 0;
	mlr_perf_seek_max_us = 0;
	mlr_perf_flash_erase_max_us = 0;
	mlr_perf_flash_program_max_us = 0;
	mlr_perf_adc_mux_resets = 0;
	mlr_perf_adc_fifo_level_max = 0;
	mlr_perf_rec_page_drops = 0;
	mlr_perf_overdub_passes = 0;
	mlr_perf_overdub_commits = 0;
	mlr_perf_overdub_junctions = 0;
	mlr_perf_overdub_starves = 0;
	mlr_perf_overdub_overflows = 0;
	mlr_perf_overdub_erase_holds = 0;
	mlr_perf_overdub_ring_max = 0;
	mlr_perf_overdub_skips = 0;
	mlr_perf_overdub_erase_waits = 0;
	mlr_perf_overdub_lands = 0;
	mlr_perf_bg_erases = 0;
	mlr_perf_takes_behind = 0;
#if MLR_ERASE_SUSPEND
	flash_sus_reset_stats();
#endif
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		mlr_perf.pcm_ring_min[t] = MLR_RING_FRAMES_MONO;
		mlr_perf_pcm_ring_min[t] = MLR_RING_FRAMES_MONO;
	}
}

void mlr_perf_note_ui_section_us(uint32_t section, uint32_t elapsed_us)
{
	const uint32_t sample_budget_us = 1000000u / MLR_SAMPLE_RATE_HZ;
	if (section >= MLR_PERF_UI_SECTIONS) return;
	mlr_perf_ui_section_last_us[section] = elapsed_us;
	if (elapsed_us > mlr_perf_ui_section_max_us[section])
		mlr_perf_ui_section_max_us[section] = elapsed_us;
	if (elapsed_us > sample_budget_us)
		mlr_perf_ui_section_overruns[section]++;
}

void mlr_perf_count_grid_frame_drop(void)
{
	mlr_perf.grid_frame_drops++;
	mlr_perf_grid_frame_drops++;
}

void mlr_perf_count_monome_ws_event_drop(void)
{
	mlr_perf.grid_event_drops++;
	mlr_perf_grid_event_drops++;
}

void mlr_perf_count_adc_mux_reset(void)
{
	mlr_perf_adc_mux_resets++;
}

void mlr_perf_note_adc_fifo_level(uint32_t level)
{
	perf_update_max(&mlr_perf_adc_fifo_level_max, level);
}

void mlr_perf_note_grid_poll(uint32_t processed, uint32_t backlog_before, uint32_t backlog_after)
{
	uint32_t backlog_max = backlog_before > backlog_after ? backlog_before : backlog_after;
	mlr_perf_grid_poll_events_last = processed;
	mlr_perf.grid_poll_backlog_last = backlog_after;
	mlr_perf_grid_poll_backlog_last = backlog_after;
	perf_update_max(&mlr_perf.grid_poll_events_max, processed);
	perf_update_max(&mlr_perf_grid_poll_events_max, processed);
	perf_update_max(&mlr_perf.grid_poll_backlog_max, backlog_max);
	perf_update_max(&mlr_perf_grid_poll_backlog_max, backlog_max);
}

void mlr_perf_count_process_sample(void)
{
	mlr_perf.process_sample_count++;
	mlr_perf_process_sample_count++;
}

void mlr_perf_note_process_sample_us(uint32_t elapsed_us, bool ui_tick)
{
	const uint32_t sample_budget_us = 1000000u / MLR_SAMPLE_RATE_HZ;
	mlr_perf_process_sample_last_us = elapsed_us;
	uint32_t bucket = elapsed_us >> 1;
	mlr_perf_process_sample_hist[bucket < MLR_PERF_HIST_BUCKETS ? bucket : MLR_PERF_HIST_BUCKETS - 1]++;
	if (elapsed_us > mlr_perf_process_sample_max_us)
		mlr_perf_process_sample_max_us = elapsed_us;
	if (elapsed_us > sample_budget_us) {
		mlr_perf_process_sample_overruns++;
		if (ui_tick)
			mlr_perf_process_sample_ui_overruns++;
		else
			mlr_perf_process_sample_audio_overruns++;
	}
	if (ui_tick) {
		if (elapsed_us > mlr_perf_process_sample_ui_max_us)
			mlr_perf_process_sample_ui_max_us = elapsed_us;
	} else {
		if (elapsed_us > mlr_perf_process_sample_audio_max_us)
			mlr_perf_process_sample_audio_max_us = elapsed_us;
	}
}

#define PERF_NOTE_PCM_AVAIL(track, avail) perf_note_pcm_avail((track), (avail))
#define PERF_NOTE_PCM_UNDERRUN(track) do { \
	if (!mlr_perf_ur_first_ms) mlr_perf_ur_first_ms = to_ms_since_boot(get_absolute_time()) - mlr_perf_reset_ms + 1u; \
	mlr_perf_ur_doing[mlr_perf_c1_doing]++; \
	mlr_perf_ur_od[mlr_od_state & 3u]++; \
	mlr_perf.pcm_underruns[(track)]++; \
	mlr_perf_pcm_underruns[(track)]++; \
	if (mlr_tracks[(track)].fill_seek_pending || mlr_tracks[(track)].seek_reverse_pending) \
		mlr_perf_seek_underruns[(track)]++; \
} while (0)
#define PERF_NOTE_SEEK_WAIT_END(track) do { \
	if (perf_seek_wait_run[(track)]) mlr_perf_seek_wait_episodes++; \
	perf_seek_wait_run[(track)] = 0; \
} while (0)
#define PERF_NOTE_SEEK_WAIT(track) do { \
	mlr_perf_seek_waits[(track)]++; \
	if (perf_seek_wait_run[(track)] < 0xFFFFu) perf_seek_wait_run[(track)]++; \
	if (perf_seek_wait_run[(track)] > mlr_perf_seek_wait_max) mlr_perf_seek_wait_max = perf_seek_wait_run[(track)]; \
} while (0)
#define PERF_NOTE_REVERSE_TOGGLE(track) do { \
	if ((track) >= 0 && (track) < MLR_NUM_TRACKS) \
		mlr_perf_reverse_toggle_avail[(track)] = pcm_ring_avail(&mlr_tracks[(track)].pcm); \
} while (0)
#define PERF_NOTE_REVERSE_HANDOFF(track, avail) do { \
	if ((track) >= 0 && (track) < MLR_NUM_TRACKS) { \
		mlr_perf_reverse_handoff_avail[(track)] = (avail); \
		mlr_perf_reverse_handoff_count[(track)]++; \
	} \
} while (0)
#define PERF_NOTE_PAGE_RING_USED() perf_note_page_ring_used()
#define PERF_FLASH_ERASE(off, bytes) perf_flash_erase((off), (bytes))
#define PERF_FLASH_PROGRAM(off, data, bytes) perf_flash_program((off), (data), (bytes))
#define PERF_SERVICE_RESET_REQUEST() perf_service_reset_request()
#define PERF_COUNT(counter) (mlr_perf_##counter++)
static void perf_note_rec_drop(void);
#define PERF_NOTE_REC_DROP() do { PERF_COUNT(rec_page_drops); perf_note_rec_drop(); } while (0)
#elif defined(MLR_SIM)
/* Host simulator (tools/sim): the same counters, kept by sim.c. */
#include "sim_counters.h"
#define PERF_NOTE_PCM_AVAIL(track, avail) do { (void)(track); (void)(avail); } while (0)
#define PERF_NOTE_PCM_UNDERRUN(track) (mlr_sim_pcm_underruns[(track)]++)
#define PERF_NOTE_SEEK_WAIT_END(track) do { \
	if (mlr_sim_seek_wait_run[(track)]) mlr_sim_seek_wait_episodes++; \
	mlr_sim_seek_wait_run[(track)] = 0; \
} while (0)
#define PERF_NOTE_SEEK_WAIT(track) do { \
	mlr_sim_seek_waits[(track)]++; \
	if (++mlr_sim_seek_wait_run[(track)] > mlr_sim_seek_wait_max) mlr_sim_seek_wait_max = mlr_sim_seek_wait_run[(track)]; \
} while (0)
#define PERF_NOTE_REVERSE_TOGGLE(track) do { (void)(track); } while (0)
#define PERF_NOTE_REVERSE_HANDOFF(track, avail) do { (void)(track); (void)(avail); } while (0)
#define PERF_NOTE_PAGE_RING_USED() do { } while (0)
#define PERF_FLASH_ERASE(off, bytes) flash_range_erase((off), (bytes))
#define PERF_FLASH_PROGRAM(off, data, bytes) flash_range_program((off), (data), (bytes))
#define PERF_SERVICE_RESET_REQUEST() do { } while (0)
#define PERF_COUNT(counter) (mlr_sim_##counter++)
#define PERF_NOTE_REC_DROP() PERF_COUNT(rec_page_drops)
/* (tools/sim/card monkey, MKOD=1: the overdub's flash timeline) */
void (*mlr_sim_trace)(const char *ev, uint32_t a, uint32_t b);
#define SIM_TRACE(ev, a, b) do { if (mlr_sim_trace) mlr_sim_trace((ev), (uint32_t)(a), (uint32_t)(b)); } while (0)
#else
#define PERF_NOTE_PCM_AVAIL(track, avail) do { (void)(track); (void)(avail); } while (0)
#define PERF_NOTE_PCM_UNDERRUN(track) do { (void)(track); } while (0)
#define PERF_NOTE_SEEK_WAIT_END(track) do { (void)(track); } while (0)
#define PERF_NOTE_SEEK_WAIT(track) do { (void)(track); } while (0)
#define PERF_NOTE_REVERSE_TOGGLE(track) do { (void)(track); } while (0)
#define PERF_NOTE_REVERSE_HANDOFF(track, avail) do { (void)(track); (void)(avail); } while (0)
#define PERF_NOTE_PAGE_RING_USED() do { } while (0)
#define PERF_FLASH_ERASE(off, bytes) flash_range_erase((off), (bytes))
#define PERF_FLASH_PROGRAM(off, data, bytes) flash_range_program((off), (data), (bytes))
#define PERF_SERVICE_RESET_REQUEST() do { } while (0)
#define PERF_COUNT(counter) ((void)0)
#define PERF_NOTE_REC_DROP() ((void)0)
#endif
#ifndef SIM_TRACE
#define SIM_TRACE(ev, a, b) ((void)0)
#endif

/* Host builds: core 1's XIP reads, for the simulated time they take
 * (tools/sim/sim_timing.h). Nothing on the card. */
#ifdef MLR_SIM
#define SIM_XIP_READ(bytes) mlr_sim_xip_read(bytes)
#define SIM_XIP_SCAN(bytes) mlr_sim_xip_scan(bytes)
#define SIM_FILL_HOOK(t, i) do { if (mlr_sim_fill_hook) mlr_sim_fill_hook((t), (i)); } while (0)
#else
#define SIM_XIP_READ(bytes) ((void)0)
#define SIM_XIP_SCAN(bytes) ((void)0)
#define SIM_FILL_HOOK(t, i) ((void)0)
#endif

volatile uint8_t mlr_event_playback_source = MLR_PLAYBACK_SOURCE_NONE;

/* Per-track group membership bitmask. Invariant: every member of a group
 * has the same mask; the mask always contains the member's own bit.
 * Default = solo, i.e. mlr_track_groups[t] == (1 << t). */
uint8_t         mlr_track_groups[MLR_NUM_TRACKS];

/* Per-track gated-playback flag (set by main.cpp UI; persisted via scene). */
bool            mlr_gate_mode[MLR_NUM_TRACKS];

/* Recording state */
static int      rec_track_idx     = -1;
static uint32_t rec_flash_offset;       /* next flash write offset */
static uint8_t  rec_slot;               /* slot a fresh take writes: the spare it took */
/* The take started while its spare was still being erased (core 0 sets it
 * at the start, core 1 clears it when the take lands or is dropped): its
 * pages wait for the erase (spare_runway), which goes on during the take. */
static volatile bool rec_behind;
static uint32_t rec_samples;            /* frames */
static uint8_t  rec_channels;           /* of the take or overdub pass being packed */
static uint32_t rec_bytes;
static uint32_t       rec_bit_acc;     /* sample bits not yet a whole byte, LSB first */
static uint8_t        rec_bit_count;   /* bits in rec_bit_acc (0 or 4) */

/* Overdub session. Core 0 owns the session state (mlr_od_track/state and the
 * od_* packer bookkeeping); core 1 owns the flash side once od_flush_track
 * is set, and hands it back by clearing it once the last pass has landed. */
static uint32_t       od_pass_bytes;        /* page-padded PCM bytes per pass */
static uint32_t       od_passes;            /* passes completed this session */
static volatile int   od_flush_track = -1;  /* core 1 writes this track's passes */
static volatile bool  od_live;              /* core 0 may queue more passes (cleared by the commit) */
static volatile bool  od_junction_pending;  /* early commit: core 1 completes the pass from the old audio */
static volatile uint32_t od_junction_sample;  /* new audio ends here (this pass) */
static volatile bool  od_discard;           /* track cleared mid-session: drop its pages */
/* Core 1: the pass being written into the spare (od_tgt, 0xFF = none yet),
 * bytes of it in flash; the refill reads the frames below od_split from
 * it (the pass so far), the rest from the track's own slot. */
static volatile uint8_t od_tgt = 0xFF;
static uint32_t       od_done;
static uint32_t       od_split;
static bool           od_copy_old;          /* core 1: an early commit's pass goes on with the old audio */

/* Core 1: the mlr_io_task call in progress, its start and the time its
 * slices, page programs and refills take as budgeted (io_call_ahead).
 * The host sims only: they play core 1's busy time after the call, where
 * the card's core 0 drains the rings meanwhile (rings_low sees that). */
#ifdef MLR_SIM
static uint32_t io_call_t0, io_call_est;
#define IO_CALL_EST(us) (io_call_est += (us))
#else
#define IO_CALL_EST(us) ((void)0)
#endif

/* Header write state */
static volatile bool hdr_write_pending = false;
static int           hdr_write_track   = -1;
static bool          hdr_write_start_playback = false;
static uint8_t       hdr_rewrite_pending_mask = 0;

/* Clear state: one flag per track (core 0 sets, core 1 clears), so two
 * clears in quick succession both reach flash. */
static volatile bool clear_pending[MLR_NUM_TRACKS];

/* First track with a header erase still to do, -1 = none. */
static inline int clear_pending_track(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		if (clear_pending[t]) return t;
	return -1;
}

/* Track copy state (core 0 enqueues, core 1 copies flash page-by-page). */
static volatile bool copy_pending = false;
static int           copy_src_track = -1;
static int           copy_dst_track = -1;
static uint8_t       copy_dst_mask = 0;
static uint32_t      copy_bytes_total = 0;
static uint32_t      copy_bytes_done = 0;
static uint8_t       copy_slot = 0xFF;  /* slot the current target is written to (the spare), 0xFF = not yet */
static mlr_track_header_t copy_hdr;  /* the source as it was when the copy began */
static uint8_t       copy_page[MLR_PAGE_SIZE] __attribute__((aligned(4)));

/* Scene save state (core 1) — serialize, then erase/program pages */
static volatile bool scene_save_requested = false;
static volatile bool scene_save_pending = false;
static volatile bool scene_save_followup_requested = false;
static int           scene_save_sector  = 0;   /* 0..MLR_SCENE_SECTORS-1 */
static bool          scene_sector_erased = false;
static int           scene_page_idx     = 0;   /* 0..pages_per_sector-1 */
static uint32_t      scene_save_bytes = 0;
static uint32_t      scene_save_total_pages = 0;
static uint32_t      scene_save_total_sectors = 0;
#define SCENE_PAGES_PER_SECTOR (MLR_SECTOR_SIZE / MLR_PAGE_SIZE)  /* 16 */

/* Slots (mlr.h flash layout). The spare goes Ready (erased) -> Taken (a
 * take or a copy writes it; core 0 takes it in mlr_start_record, core 1 for
 * a copy) -> Dirty (core 1, when the header lands: the track's old slot is
 * the new spare; or the take was dropped) -> Ready once core 1 has erased
 * the part of it that may hold data. */
volatile uint8_t mlr_slot_of[MLR_NUM_TRACKS];
volatile uint8_t mlr_spare_slot = MLR_NUM_SLOTS - 1;
/* SPARE_OD: an overdub pass writes it, behind its erase (the spare is
 * neither Ready nor free for a take until the pass lands or is dropped). */
enum { SPARE_DIRTY = 0, SPARE_READY, SPARE_TAKEN, SPARE_OD };
static volatile uint8_t spare_state = SPARE_DIRTY;
static uint32_t slot_dirty[MLR_NUM_SLOTS];  /* core 1: bytes from the slot start that may not be erased */
static uint32_t spare_erase_pos;            /* core 1: next audio byte of the spare to erase (from the slot start) */
static bool     spare_hdr_left;             /* core 1: the spare's header sector is still to erase (last) */
static bool     spare_trim;                 /* core 1: its dirty extent may end in blank sectors (spare_erase_step) */
/* Audio bytes of the spare erased from its start (core 1 writes, core 0
 * reads it to start an overdub pass); MLR_AUDIO_SIZE = all of it. */
static volatile uint32_t spare_runway;
static uint32_t slot_seq;                   /* highest header sequence number written */
volatile bool mlr_flash_too_small;
volatile uint8_t mlr_flash_chip_mb;

/* ------------------------------------------------------------------ */
/* Helpers                                                            */
/* ------------------------------------------------------------------ */

/* Playback rings (mlr.h): w and r are free-running frame counters, frame p
 * in slot p % size. The size isn't a power of two, so the slot mapping
 * jumps when a counter wraps past 2^32. Before that can happen, core 1
 * asks core 0 to rebase the track (ring_rebase[t], once r passes
 * RING_REBASE_AT) and leaves the track's ring alone until core 0 has
 * subtracted RING_REBASE_AT from every counter that indexes it. That is a
 * multiple of both ring sizes (the largest multiple of the mono size, a
 * multiple of the stereo one, up to 3 * 2^30), so every frame keeps its
 * slot, and every difference between counters stays the same. Reset sites
 * start the counters at MLR_RING_BASE (0; the host tests start them
 * MLR_RING_BASE_LEAD frames below the rebase point). */
#define RING_REBASE_AT ((0xC0000000u / MLR_RING_FRAMES_MONO) * MLR_RING_FRAMES_MONO)
#if (RING_REBASE_AT % MLR_RING_FRAMES_STEREO) != 0 || (RING_REBASE_AT % MLR_RING_FRAMES_MONO) != 0
#error "RING_REBASE_AT must be a multiple of both ring sizes"
#endif
#ifdef MLR_RING_BASE_LEAD
#define MLR_RING_BASE (RING_REBASE_AT - MLR_RING_BASE_LEAD)
#endif
#ifndef MLR_RING_BASE
#define MLR_RING_BASE 0u
#endif
static volatile bool ring_rebase[MLR_NUM_TRACKS];  /* core 1 sets, core 0 rebases and clears */

static inline uint32_t ring_size(const mlr_track_t *tr)
{
	return mlr_ring_frames(tr->channels);
}

static inline void ring_reset(mlr_track_t *tr)
{
	tr->pcm.w = MLR_RING_BASE;
	tr->pcm.r = MLR_RING_BASE;
}

/* Frame in ring slot s (0 .. size - 1), at 16-bit scale: L in *l, R in *r
 * (stereo only). */
static inline void __not_in_flash_func(ring_get)(const uint8_t *buf, uint32_t s, bool st,
	int32_t *l, int32_t *r)
{
	if (st) {
		const uint8_t *b = buf + 3u * s;
		uint32_t v = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16);
		*l = (int32_t)(v << 20) >> 16;
		*r = (int32_t)((v >> 12) << 20) >> 16;
	} else {
		*l = pcm12_at(buf, s);
	}
}

/* Core 0, at the start of a block: rebase the tracks core 1 asked for. */
static void __attribute__((noinline)) __not_in_flash_func(ring_rebase_tracks)(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		if (!ring_rebase[t]) continue;
		mlr_track_t *tr = &mlr_tracks[t];
		tr->pcm.r -= RING_REBASE_AT;
		tr->pcm.w -= RING_REBASE_AT;
		tr->seek_handoff_r -= RING_REBASE_AT;
		tr->wrap_preview_ring_idx -= RING_REBASE_AT;
		for (int i = 0; i < (int)MLR_ROT_HIST_LEN; i++) tr->rot_hist[i].ring_idx -= RING_REBASE_AT;
		__dmb();
		ring_rebase[t] = false;
	}
}

static inline void transition_update_track_state(mlr_track_t *tr)
{
	uintptr_t idx = (uintptr_t)(tr - mlr_tracks);
	uint8_t bit = idx < MLR_NUM_TRACKS ? (uint8_t)(1u << idx) : 0;
	(void)bit;
	uint8_t flags = 0;
	if (tr->seek_handoff_pending) flags |= MLR_TRANS_HANDOFF;
	if (tr->seek_xfade_active) flags |= MLR_TRANS_XFADE;
	if (tr->fade_out_active || tr->fade_in_count > 0) flags |= MLR_TRANS_FADE;
	if (tr->wrap_preview_ready) flags |= MLR_TRANS_WRAP;
	tr->transition_flags = flags;
}

static inline const uint8_t *track_audio_xip(int t)
{
	return (const uint8_t *)(XIP_BASE + mlr_track_flash_offset(t) + MLR_HEADER_SIZE);
}

static inline uint32_t track_audio_flash_off(int t)
{
	return mlr_track_flash_offset(t) + MLR_HEADER_SIZE;
}

static bool od_seek_held(int t);

/* Frames of track t below the returned count are read from *data instead:
 * the overdub pass being written into the spare, as far as it is in flash
 * (core 1; 0: none). */
static inline uint32_t od_read_split(int t, const uint8_t **data)
{
	if (t != od_flush_track || od_tgt == 0xFF) return 0;
	*data = (const uint8_t *)(XIP_BASE + MLR_SLOT_OFFSET(od_tgt) + MLR_HEADER_SIZE);
	return od_split;
}

static inline uint32_t track_hdr_flash_off(int t)
{
	return mlr_track_flash_offset(t);
}

static inline const mlr_track_header_t *slot_header(int s)
{
	return (const mlr_track_header_t *)(XIP_BASE + MLR_SLOT_OFFSET(s));
}


/* A header is usable: our format, a length that fits, audio bytes that hold it. */
static bool track_header_ok(const mlr_track_header_t *hdr)
{
	return hdr->magic == MLR_MAGIC &&
	       (hdr->channels == 1u || hdr->channels == 2u) &&
	       hdr->sample_count > 0 &&
	       hdr->sample_count <= mlr_max_frames(hdr->channels) &&
	       hdr->audio_bytes >= mlr_audio_bytes(hdr->sample_count, hdr->channels) &&
	       hdr->audio_bytes <= MLR_AUDIO_SIZE;
}

/* Slot s holds a track: a usable header naming it, with a usable sequence
 * number and a matching check word (a header torn by a power loss, half
 * programmed or half erased, names nothing). Returns the track, or -1. */
static int slot_claim(int s)
{
	const mlr_track_header_t *hdr = slot_header(s);
	if (!track_header_ok(hdr) || hdr->slot_track >= MLR_NUM_TRACKS || hdr->seq == 0xFFFFFFFFu ||
	    hdr->check != mlr_header_check(hdr))
		return -1;
	return hdr->slot_track;
}

/* A slot other than `except` whose header names track t, or -1. */
static int slot_find_claim(int t, int except)
{
	for (int s = 0; s < MLR_NUM_SLOTS; s++)
		if (s != except && slot_claim(s) == t) return s;
	return -1;
}

/* Track t's header, if its slot holds it; else NULL (an empty track). */
static const mlr_track_header_t *track_header(int t)
{
	int s = mlr_slot_of[t];
	return slot_claim(s) == t ? slot_header(s) : NULL;
}

/* Every byte of the 4 KB sector at flash offset off reads erased. */
static bool sector_blank(uint32_t off)
{
	const uint32_t *p = (const uint32_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
	for (uint32_t i = 0; i < MLR_SECTOR_SIZE / 4u; i++)
		if (p[i] != 0xFFFFFFFFu) {
			SIM_XIP_SCAN(4u * i + 4u);
			return false;
		}
	SIM_XIP_SCAN(MLR_SECTOR_SIZE);
	return true;
}

bool __not_in_flash_func(mlr_spare_ready)(void)
{
	return spare_state == SPARE_READY;
}

static bool take_admit(uint32_t channels, bool now);

bool __not_in_flash_func(mlr_take_ready)(uint32_t channels)
{
	return spare_state == SPARE_READY || take_admit(channels, true);
}

bool __not_in_flash_func(mlr_take_soon)(uint32_t channels)
{
	return spare_state == SPARE_READY || take_admit(channels, false);
}

#ifdef MLR_PERF_PROFILING
#define PERF_ROT(counter) (mlr_perf_rot_##counter++)
#else
#define PERF_ROT(counter) ((void)0)
#endif
#ifdef MLR_PERF_PROFILING
/* Self-check: the fill reader's raw audio position must equal the rotated
 * position for grid position v. */
#define PERF_ROT_CHECK(tr, v, ws, we) do { \
	uint32_t raw_ = (tr)->fill_code_pos; \
	mlr_perf_rot_samples++; \
	if (raw_ != fill_audio_pos((tr), (v), (ws), (we))) mlr_perf_rot_map_errors++; \
} while (0)
#else
#define PERF_ROT_CHECK(tr, v, ws, we) ((void)0)
#endif


/* Where pcm.w/r reset or the fill restarts from scratch. */
static inline void fill_rot_reset(mlr_track_t *tr)
{
	tr->fill_rot = 0;
	tr->rot_hist_w = 0;
	tr->rot_hist_n = 0;
}

static inline uint32_t pcm_ring_avail(mlr_pcm_ring_t *r)
{
	return r->w - r->r;
}

static inline uint32_t pcm_ring_free(mlr_track_t *tr)
{
	return ring_size(tr) - pcm_ring_avail(&tr->pcm);
}

static inline uint32_t page_ring_used_pages(void)
{
	return (uint8_t)(mlr_page_ring.w - mlr_page_ring.r);
}

/* Convert speed slot to 8.8 fixed-point factor.
 * Slots are: -3=-2 oct, -2=-1 oct, -1=-5th, 0=1x,
 *            +1=+5th, +2=+1 oct, +3=+2 oct. */
static inline uint16_t speed_shift_to_frac(int8_t s)
{
	static uint16_t kSpeedFrac[7] = {
		64,   /* -2 octaves = 0.25x */
		128,  /* -1 octave  = 0.5x  */
		171,  /* -5th       ≈ 0.667x */
		256,  /* unison     = 1.0x  */
		384,  /* +5th       = 1.5x  */
		512,  /* +1 octave  = 2.0x  */
		1024, /* +2 octaves = 4.0x  */
	};
	if (s < -3) s = -3;
	if (s > 3) s = 3;
	return kSpeedFrac[s + 3];
}

/* Convert volume slot (0=loudest, MLR_NUM_VOL_SLOTS-1=quietest) to 8.8
 * fixed-point.  Slot 1 = unity (0 dB).  Slot 0 boosts above unity for
 * intentional soft clipping. */
static inline uint16_t volume_slot_to_frac(uint8_t slot)
{
	/* 5 levels mapped to grid cols 2..6. Slot 1 = unity. The previous loudest
	 * +6 dB slot was removed (the new col 0/1 region carries the per-track
	 * input-channel indicator instead). */
	static uint16_t kVolFrac[MLR_NUM_VOL_SLOTS] = {
		362,  /* 0: +3 dB  (boost) — grid col 2  */
		256,  /* 1: unity  (0 dB)  — grid col 3  */
		128,  /* 2:        (-6 dB) — grid col 4  */
		64,   /* 3:       (-12 dB) — grid col 5  */
		0,    /* 4: silent         — grid col 6  */
	};
	if (slot >= MLR_NUM_VOL_SLOTS) slot = MLR_NUM_VOL_SLOTS - 1;
	return kVolFrac[slot];
}

static inline int16_t clamp16_interp(int32_t v)
{
	if (v > 32767) return 32767;
	if (v < -32768) return -32768;
	return (int16_t)v;
}

static inline int16_t linear_interp_q8(int16_t x0, int16_t x1, uint8_t frac)
{
	if (frac == 0) return x0;
	int32_t y = (int32_t)x0 + ((((int32_t)x1 - (int32_t)x0) * (int32_t)frac + 128) >> 8);
	return clamp16_interp(y);
}

static inline uint32_t integer_speed_steps(uint16_t speed_frac)
{
	if (speed_frac == 256) return 1;
	if (speed_frac == 512) return 2;
	if (speed_frac == 1024) return 4;
	return 0;
}

static inline uint32_t wrap_preview_source_span(uint16_t speed_frac, uint16_t speed_accum)
{
	uint32_t source_span = (((uint32_t)MLR_SEEK_PREVIEW_SAMPLES *
		(uint32_t)speed_frac) + (uint32_t)speed_accum) >> 8;
	return source_span ? source_span : 1u;
}

static inline bool wrap_preview_should_start(uint32_t distance, uint16_t speed_frac, uint16_t speed_accum)
{
	uint32_t numerator = distance << 8;
	if (numerator < speed_accum) return false;
	uint32_t samples_until_wrap = numerator - speed_accum;
	uint32_t lower_bound = (uint32_t)(MLR_SEEK_PREVIEW_SAMPLES - 1u) * (uint32_t)speed_frac;
	uint32_t upper_bound = (uint32_t)MLR_SEEK_PREVIEW_SAMPLES * (uint32_t)speed_frac;
	return samples_until_wrap > lower_bound && samples_until_wrap <= upper_bound;
}

/* A direction change asked for during a crossfade (seek_target_live):
 * its place is where playback is once the crossfade has ended, ph. */
static void __attribute__((noinline)) __not_in_flash_func(seek_target_land)(mlr_track_t *tr, uint32_t ph)
{
	tr->seek_target_sample = ph;
	tr->seek_target_live = false;
	__dmb();
}

static inline void reset_track_audio_state(mlr_track_t *tr)
{
	tr->speed_accum = 0;
	memset(tr->last_pcm, 0, sizeof(tr->last_pcm));
	tr->stop_pending = false;
	tr->fade_out_count = 0;
	tr->fade_in_count = 0;
	tr->fade_out_active = false;
	tr->seek_preview_count = 0;
	tr->seek_xfade_pos = 0;
	if (tr->seek_target_live) seek_target_land(tr, tr->playhead);
	tr->seek_xfade_active = false;
	tr->seek_handoff_reverse_pending = false;
	tr->wrap_preview_ready = false;
	transition_update_track_state(tr);
}

/* The track's audio is replaced or gone (a new take, a clear, a copy, a
 * rescan): a cut, loop or direction change still in flight belongs to the
 * old audio and would land on the new one (playhead past the length, read
 * index past the write index). Drop it, keeping the direction it was
 * heading for. */
static void __attribute__((noinline)) __not_in_flash_func(drop_pending_seek)(mlr_track_t *tr)
{
	if (tr->seek_handoff_reverse_pending) tr->reverse = tr->seek_handoff_reverse_target;
	if (tr->seek_reverse_pending) tr->reverse = tr->seek_reverse_target;
	tr->fill_seek_pending = false;
	tr->seek_reverse_pending = false;
	tr->seek_start_pending = false;
	tr->seek_handoff_pending = false;
	tr->seek_handoff_start_pending = false;
	tr->seek_handoff_reverse_pending = false;
	tr->seek_target_live = false;
	tr->seek_xfade_active = false;
	tr->seek_preview_count = 0;
	transition_update_track_state(tr);
}

/* Source frames that `frames` output frames (plus a block) take at the
 * track's speed. */
static inline uint32_t frames_at_speed(const mlr_track_t *tr, uint32_t frames)
{
	return (((frames + (uint32_t)MLR_BLOCK_FRAMES) * tr->speed_frac) >> 8) + 2u;
}

/* A cut (loop, direction change) waits for core 1 (serve_seeks), and the
 * old place plays on until the handoff from a ring core 1 no longer fills.
 * About to run dry (what is left covers just the handoff's crossfade and a
 * block at the track's speed): fade it out now and wait silent, the V-fade
 * (MLR_FADE_SAMPLES each way) the cut had before the crossfade, instead of
 * running dry, which holds the last frame (a click, counted as underruns).
 * The wait is as long as core 1 takes to get to the cut (counted:
 * seek_waits, the longest seek_wait_max). Core 0, once per block.
 * A fade-out that ends after the ring does (one already running from a
 * speed change or a wrap, or this one, with little left at a high speed:
 * a jump from 1/4x to 4x just before the cut) is shortened to end with
 * what is left, a slightly steeper fade instead of running dry. */
static void __attribute__((noinline)) __not_in_flash_func(seek_wait_check)(int t, mlr_track_t *tr)
{
	uint32_t avail = tr->pcm.w - tr->pcm.r;
	if (!tr->fade_out_active) {
		if (avail >= frames_at_speed(tr, MLR_SEEK_PREVIEW_SAMPLES + MLR_BLOCK_FRAMES)) return;
		/* from where a fade-in got to, down */
		tr->fade_out_count = (uint16_t)(MLR_FADE_SAMPLES - (tr->fade_in_count < MLR_FADE_SAMPLES ? tr->fade_in_count : MLR_FADE_SAMPLES));
		tr->fade_in_count = 0;
		tr->fade_out_active = true;
	}
	/* output frames what is left covers at the track's speed (a frame
	 * spare for the interpolation) */
	uint32_t cover = avail > 2u ? ((avail - 2u) << 8) / tr->speed_frac : 0u;
	if (cover < tr->fade_out_count) tr->fade_out_count = (uint16_t)cover;
	transition_update_track_state(tr);
	(void)t;
}

static void __attribute__((noinline)) __not_in_flash_func(check_seek_handoff)(mlr_track_t *tr)
{
	/* A newer cut came in while core 1 was handing this one over (core 1
	 * saw it too late): this handoff is stale, its prime cut short by the
	 * new cut. Taking it would play the few frames it got and run dry until
	 * core 1 serves the new one (counted as a seek underrun). Core 1's
	 * handling of the new cut replaces it. */
	if (tr->fill_seek_pending) return;
	if (tr->seek_handoff_pending && tr->seek_handoff_start_pending) {
		tr->pcm.r = tr->seek_handoff_r;
		tr->playhead = tr->seek_handoff_playhead;
		tr->speed_accum = tr->seek_handoff_speed_accum;
		if (tr->seek_handoff_reverse_pending) {
			tr->reverse = tr->seek_handoff_reverse_target;
			tr->seek_handoff_reverse_pending = false;
		}
		tr->stop_pending = false;
		tr->playing = true;
		tr->seek_handoff_pending = false;
		if (tr->fade_out_active && tr->fade_out_count == 0) tr->fade_out_active = false;  /* waited silent */
		tr->fade_in_count = MLR_FADE_SAMPLES;
		transition_update_track_state(tr);
	} else if (tr->seek_handoff_pending && !tr->seek_xfade_active) {
		/* faded out (silent): no crossfade from the old place, which may
		 * hold nothing more; the new one fades in (the preview's frames
		 * are skipped: the prime starts right after them) */
		bool silent = tr->fade_out_active && tr->fade_out_count == 0;
		if (!silent && tr->fade_out_active && !tr->stop_pending) {
			/* Fading out (seek_wait_check, a wrap, a speed change): let the
			 * fade end while what is left of the old place covers it, then
			 * come in from silence; else cut in now. A crossfade from here
			 * would bring the old place back up to full level at once (the
			 * crossfade takes it from where it is before the fade), a step
			 * as large as the fade had got: wrap_fade_check fades 2.5 ms
			 * before every wrap with no crossfade coming, and a cut handed
			 * over meanwhile clicked so. */
			int32_t left = (int32_t)(tr->seek_handoff_r - tr->pcm.r);
			uint32_t old_left = left > 0 ? (uint32_t)left : 0u;
			if (old_left >= frames_at_speed(tr, tr->fade_out_count)) return;
			silent = true;
		}
		tr->fade_out_active = false;
		tr->fade_out_count = 0;
		tr->fade_in_count = 0;
		tr->seek_xfade_pos = 0;
		tr->xfade_seam_fade = 0;
		tr->seek_xfade_active = (tr->seek_preview_count > 0) && !silent;
		tr->seek_handoff_pending = false;
		if (!tr->seek_xfade_active) {
			tr->pcm.r = tr->seek_handoff_r;
			tr->playhead = tr->seek_handoff_playhead;
			tr->speed_accum = tr->seek_handoff_speed_accum;
			if (tr->seek_handoff_reverse_pending) {
				tr->reverse = tr->seek_handoff_reverse_target;
				tr->seek_handoff_reverse_pending = false;
			}
			tr->fade_in_count = MLR_FADE_SAMPLES;
		}
		/* A stop that came after core 1 handed this cut over: the jump
		 * cancelled its fade-out, so fade out again from the new place
		 * (else the track plays on with the stop pending, and a stop
		 * press is ignored until something else stops it). */
		if (tr->stop_pending) {
			tr->fade_out_active = true;
			tr->fade_out_count = silent ? 1 : MLR_FADE_SAMPLES;  /* silent: stops at once */
			tr->fade_in_count = 0;
		}
		transition_update_track_state(tr);
	}
}

static void __attribute__((noinline)) __not_in_flash_func(trigger_track_fade_and_seek)(mlr_track_t *tr,
	uint32_t target, bool start_pending)
{
	/* A crossfade under way (a wrap's, or the cut before this one) runs to
	 * its end: dropped halfway, the output stepped from the mix back to the
	 * old place alone. Core 1 serves this seek once it has ended
	 * (serve_seeks), at most MLR_SEEK_PREVIEW_SAMPLES frames later. */
	if (!tr->seek_xfade_active || start_pending) {
		tr->seek_xfade_active = false;
		tr->seek_xfade_pos = 0;
		tr->seek_preview_count = 0;
		tr->seek_handoff_reverse_pending = false;
	}
	tr->seek_target_live = false;  /* the cut's place */
	tr->seek_handoff_pending = false;
	tr->wrap_preview_ready = false;
	if (start_pending) {
		tr->fade_out_active = false;
		tr->fade_out_count = 0;
	} else {
		tr->fade_out_active = false;
		tr->fade_out_count = 0;
	}
	tr->seek_target_sample = target;
	tr->seek_start_pending = start_pending;
	__dmb();
	tr->fill_seek_pending = true;
	transition_update_track_state(tr);
}

static inline void maybe_start_wrap_preview_xfade(mlr_track_t *tr, uint32_t wrap_start, uint32_t wrap_end)
{
	if (!tr->wrap_preview_ready || tr->seek_xfade_active || tr->seek_handoff_pending ||
	    tr->fill_seek_pending || tr->seek_serving || tr->stop_pending || tr->fade_out_active)
		return;
	/* The preview's frames and phase follow the accumulator core 1 rendered
	 * it from (a block boundary's, not this frame's): the handoff carries on
	 * from where the preview ends. */
	uint32_t source_span = wrap_preview_source_span(tr->speed_frac, tr->wrap_preview_accum);
	if (wrap_end <= wrap_start || wrap_end - wrap_start <= source_span) return;
	if (tr->wrap_preview_reverse != tr->reverse ||
	    tr->wrap_preview_start != wrap_start ||
	    tr->wrap_preview_end != wrap_end ||
	    tr->wrap_preview_speed_frac != tr->speed_frac) {
		tr->wrap_preview_ready = false;
		transition_update_track_state(tr);
		return;
	}

	/* Frames the old place has left before the wrap. Forward the playhead
	 * is the next frame to play; reverse it is the frame just played (the
	 * ring's next frame is playhead - 1), so wrap_start is playhead -
	 * wrap_start frames on. */
	uint32_t distance = tr->reverse
		? (tr->playhead > wrap_start ? tr->playhead - wrap_start : 0u)
		: (tr->playhead < wrap_end ? wrap_end - tr->playhead : 0u);
	if (!wrap_preview_should_start(distance, tr->speed_frac, tr->speed_accum)) return;
	if (tr->seek_preview_count < MLR_SEEK_PREVIEW_SAMPLES) return;

	uint32_t needed = source_span * 2u;
	if (tr->pcm.w - tr->pcm.r < needed) return;
	/* The preview must be for this wrap (its rotation is per wrap). */
	int32_t ahead = (int32_t)(tr->wrap_preview_ring_idx - tr->pcm.r);
	if (ahead <= 0 || (uint32_t)ahead > needed) {
		PERF_ROT(xfade_skips);
		return;
	}

	tr->seek_preview_count = MLR_SEEK_PREVIEW_SAMPLES;
	tr->seek_xfade_pos = 0;
	tr->xfade_seam_fade = 0;
	/* The new audio carries on source_span samples past the wrap, which is
	 * distance samples ahead in the ring (distance can be source_span - 1 at
	 * 2x/4x, see wrap_preview_should_start). */
	tr->seek_handoff_r = tr->pcm.r + distance + source_span;
	tr->seek_handoff_speed_accum = (uint16_t)((tr->wrap_preview_accum +
		((uint32_t)MLR_SEEK_PREVIEW_SAMPLES * tr->speed_frac)) & 0xFFu);
	if (tr->reverse) {
		tr->seek_handoff_playhead = wrap_end - source_span;  /* the preview's last frame */
	} else {
		tr->seek_handoff_playhead = wrap_start + source_span;
	}
	tr->seek_xfade_active = true;
	tr->wrap_preview_ready = false;
	note_track_wrap((int)(tr - mlr_tracks));
	transition_update_track_state(tr);
}

/* The old place fading to its seam, then silent (xfade_seam_check). */
static void __attribute__((noinline)) __not_in_flash_func(xfade_seam_fade_old)(mlr_track_t *tr, int32_t *l, int32_t *r)
{
	uint32_t sf = tr->xfade_seam_fade;
	if (sf > 1u) tr->xfade_seam_fade = (uint8_t)--sf;
	*l = (*l * (int32_t)(sf - 1u)) / MLR_FADE_SAMPLES;
	*r = (*r * (int32_t)(sf - 1u)) / MLR_FADE_SAMPLES;
}

/* Crossfade from the old audio (*l, *r: this frame after volume) into the
 * preview of the new (seek_preview, frames L, R), then hand off to it. */
static inline void apply_seek_preview_xfade(mlr_track_t *tr, int32_t *l, int32_t *r)
{
	if (!tr->seek_xfade_active) return;

	uint16_t pos = tr->seek_xfade_pos;
	uint16_t count = tr->seek_preview_count;
	if (count == 0 || pos >= count) {
		if (tr->seek_target_live) seek_target_land(tr, tr->playhead);
		tr->seek_xfade_active = false;
		transition_update_track_state(tr);
		return;
	}

	const bool st = tr->channels > 1u;
	if (tr->xfade_seam_fade) xfade_seam_fade_old(tr, l, r);
	int32_t vol = (int32_t)tr->volume_frac;
	int32_t new_l = ((int32_t)tr->seek_preview[2u * pos] * vol) >> 8;
	int32_t new_r = st ? ((int32_t)tr->seek_preview[2u * pos + 1u] * vol) >> 8 : 0;
	uint32_t new_gain = (uint32_t)pos + 1u;
	uint32_t old_gain = (uint32_t)count - new_gain;
	if (count == MLR_SEEK_PREVIEW_SAMPLES) {
		*l = (*l * (int32_t)old_gain + new_l * (int32_t)new_gain) >> MLR_SEEK_PREVIEW_SHIFT;
		if (st) *r = (*r * (int32_t)old_gain + new_r * (int32_t)new_gain) >> MLR_SEEK_PREVIEW_SHIFT;
	} else {
		*l = (*l * (int32_t)old_gain + new_l * (int32_t)new_gain) / (int32_t)count;
		if (st) *r = (*r * (int32_t)old_gain + new_r * (int32_t)new_gain) / (int32_t)count;
	}

	pos++;
	tr->seek_xfade_pos = pos;
	if (pos >= count) {
		if (tr->seek_target_live) seek_target_land(tr, tr->seek_handoff_playhead);  /* asked for meanwhile */
		tr->xfade_seam_fade = 0;
		tr->pcm.r = tr->seek_handoff_r;
		tr->playhead = tr->seek_handoff_playhead;
		tr->speed_accum = tr->seek_handoff_speed_accum;
		if (tr->seek_handoff_reverse_pending) {
			tr->reverse = tr->seek_handoff_reverse_target;
			tr->seek_handoff_reverse_pending = false;
		}
		tr->last_pcm[0] = tr->seek_preview[2u * (count - 1u)];
		tr->last_pcm[1] = tr->seek_preview[2u * (count - 1u) + 1u];
		tr->seek_preview_count = 0;
		/* Last: a seek asked for during the crossfade waits for its end
		 * (serve_seeks), then core 1 reads the ring indices and writes
		 * the handoff fields and the preview. Cleared first, it could read
		 * the old place's pcm.r, or have them overwritten after it. */
		__dmb();
		tr->seek_xfade_active = false;
		transition_update_track_state(tr);
	}
}

static inline void finish_pending_stop(mlr_track_t *tr)
{
	/* A direction change made during the stop's fade (a seek, maybe
	 * handed over already) lands with the stop: the stopped track keeps
	 * the direction it was heading for (mlr_get_reverse said so, and a
	 * scene saved meanwhile has it). */
	if (tr->seek_handoff_reverse_pending) tr->reverse = tr->seek_handoff_reverse_target;
	if (tr->seek_reverse_pending) tr->reverse = tr->seek_reverse_target;
	tr->seek_reverse_pending = false;
	tr->playing = false;
	tr->pcm.r = tr->pcm.w;
	reset_track_audio_state(tr);
}

/* ------------------------------------------------------------------ */
/* Track group helpers                                                */
/* ------------------------------------------------------------------ */

void mlr_groups_default(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		mlr_track_groups[t] = (uint8_t)(1u << t);
}

/* Remove track t from its current group; the remaining members stay
 * grouped together. No-op for solo tracks. */
void mlr_leave_group(int t)
{
	if (t < 0 || t >= MLR_NUM_TRACKS) return;
	uint8_t self = (uint8_t)(1u << t);
	uint8_t old = mlr_track_groups[t];
	if (old == self) return;  /* already solo */
	uint8_t remainder = (uint8_t)(old & ~self);
	for (int u = 0; u < MLR_NUM_TRACKS; u++) {
		if (remainder & (1u << u))
			mlr_track_groups[u] = remainder;
	}
	mlr_track_groups[t] = self;
}

/* ------------------------------------------------------------------ */
/* Choke-group helpers — apply an action to track t and stop the other */
/* members of its group. The group can host at most one playing track  */
/* at a time. mlr_group_stop_track() stops every member of the group   */
/* (cheap no-op for members that are already stopped under choke).     */
/* Forward decls of the single-track engine ops follow below.          */
/* ------------------------------------------------------------------ */

void mlr_cut(int track, int column);
void mlr_stop_track(int track);
void mlr_set_loop(int track, int col_start, int col_end);
void mlr_clear_loop(int track);

/* Volatile function pointer prevents the compiler from inlining 6 copies
 * of mlr_stop_track into mlr_group_stop_track / stop_other_group_members. */
void mlr_group_stop_track(int t)
{
	if (t < 0 || t >= MLR_NUM_TRACKS) return;
	void (*volatile fn)(int) = mlr_stop_track;
	uint8_t mask = mlr_track_groups[t];
	for (int u = 0; u < MLR_NUM_TRACKS; u++)
		if (mask & (1u << u)) fn(u);
}

static void stop_other_group_members(int t)
{
	if (t < 0 || t >= MLR_NUM_TRACKS) return;
	void (*volatile fn)(int) = mlr_stop_track;
	uint8_t mask = mlr_track_groups[t];
	if (mask == (uint8_t)(1u << t)) return;
	for (int u = 0; u < MLR_NUM_TRACKS; u++) {
		if (u == t) continue;
		if (mask & (1u << u)) fn(u);
	}
}

void mlr_choke_group_cut(int t, int col)
{
	if (t < 0 || t >= MLR_NUM_TRACKS) return;
	mlr_clear_loop(t);
	mlr_cut(t, col);
	stop_other_group_members(t);
}

/* Choke-resume: like choke-cut but does NOT clear the track's loop.
 * Used by REC-page play-toggle so that resuming a stopped track stays
 * inside its previous loop boundaries. */
void mlr_choke_group_resume(int t, int col)
{
	if (t < 0 || t >= MLR_NUM_TRACKS) return;
	mlr_cut(t, col);
	stop_other_group_members(t);
}

/* Equal-power pan gains, Q15: index = pan + MLR_PAN_STEPS, from hard Out 1
 * (32768, 0) through centre (23170, 23170) to hard Out 2 (0, 32768). Hard
 * pans are exactly unity, matching the old per-channel routing. */
static const uint16_t pan_gain_out1[2 * MLR_PAN_STEPS + 1] = {
	32768, 32488, 31651, 30274, 28378, 25997, 23170, 19948, 16384, 12540, 8481, 4277, 0,
};  /* round(32768 * cos(i / 12 * pi / 2)); Out 2 gain is the mirror entry */
#if MLR_PAN_STEPS != 6
#error pan_gain tables assume MLR_PAN_STEPS == 6
#endif

void __not_in_flash_func(mlr_pan_gains)(int pan, uint16_t *gl, uint16_t *gr)
{
	if (pan < -MLR_PAN_STEPS) pan = -MLR_PAN_STEPS;
	if (pan >  MLR_PAN_STEPS) pan =  MLR_PAN_STEPS;
	*gl = pan_gain_out1[pan + MLR_PAN_STEPS];
	*gr = pan_gain_out1[MLR_PAN_STEPS - pan];
}

/* Out 1 gain at a fractional pan position, x = (pan + MLR_PAN_STEPS) * 256.
 * Linear between table steps keeps power within ~0.5% of equal-power. */
static inline uint16_t pan_gain_interp(int x)
{
	if (x <= 0) return pan_gain_out1[0];
	if (x >= 2 * MLR_PAN_STEPS * 256) return pan_gain_out1[2 * MLR_PAN_STEPS];
	int i = x >> 8, f = x & 255;
	int a = pan_gain_out1[i], b = pan_gain_out1[i + 1];
	return (uint16_t)(a + (((b - a) * f) >> 8));
}

static inline int __not_in_flash_func(pan_effective_q8)(const mlr_track_t *tr)
{
	int e = (int)(tr->pan_pos >> 12) + tr->pan_cv_q8;  /* pan_pos is 1/2^20 steps */
	if (e < -MLR_PAN_STEPS * 256) e = -MLR_PAN_STEPS * 256;
	if (e >  MLR_PAN_STEPS * 256) e =  MLR_PAN_STEPS * 256;
	return e;
}

int __not_in_flash_func(mlr_pan_effective_q8)(int track)
{
	return pan_effective_q8(&mlr_tracks[track]);
}

/* Recompute target gains from the (gliding) base pan + CV offset. Gains come
 * off the equal-power table at every glide position, so a sweep holds level.
 * A stereo track's pan is a balance: centre plays both sides at unity, and
 * moving towards one side turns the other one down along the same cosine
 * (L6 = R silent, R6 = L silent). In stereo input mode a mono A+B take
 * (both inputs summed) pans the same way, so it sits in the stereo image;
 * in dual mono A+B tracks play unity on both outputs, pan ignored. */
static void __not_in_flash_func(pan_update_gains)(mlr_track_t *tr)
{
	if (tr->channels > 1u ||
	    (tr->recorded_channel == MLR_CH_AB && mlr_input_mode == MLR_INPUT_STEREO)) {
		int e = pan_effective_q8(tr);
		tr->pan_gl = e > 0 ? pan_gain_interp(2 * e) : 32768u;
		tr->pan_gr = e < 0 ? pan_gain_interp(-2 * e) : 32768u;
	} else if (tr->recorded_channel == MLR_CH_AB) {
		tr->pan_gl = tr->pan_gr = 32768u;
	} else {
		int e = pan_effective_q8(tr);
		tr->pan_gl = pan_gain_interp(e + MLR_PAN_STEPS * 256);
		tr->pan_gr = pan_gain_interp(MLR_PAN_STEPS * 256 - e);
	}
	if (!tr->playing) {  /* nothing audible to slew */
		tr->pan_gl_cur = tr->pan_gl;
		tr->pan_gr_cur = tr->pan_gr;
	}
}

void __not_in_flash_func(mlr_set_pan_cv)(int track, int offset_q8)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (offset_q8 < -2 * MLR_PAN_STEPS * 256) offset_q8 = -2 * MLR_PAN_STEPS * 256;
	if (offset_q8 >  2 * MLR_PAN_STEPS * 256) offset_q8 =  2 * MLR_PAN_STEPS * 256;
	mlr_track_t *tr = &mlr_tracks[track];
	if (tr->pan_cv_q8 == offset_q8) return;
	tr->pan_cv_q8 = (int16_t)offset_q8;
	pan_update_gains(tr);
}

int __not_in_flash_func(mlr_pan_default)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return -MLR_PAN_STEPS;
	uint8_t ch = mlr_tracks[track].recorded_channel;
	if (mlr_tracks[track].channels > 1u) return 0;  /* stereo: balance centre, both sides full */
	if (ch == MLR_CH_AB) return 0;  /* pan is ignored; centre keeps the hop sane */
	return (ch == MLR_CH_B) ? MLR_PAN_STEPS : -MLR_PAN_STEPS;
}

void __attribute__((noinline)) __not_in_flash_func(mlr_set_pan)(int track, int pan)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (pan < -MLR_PAN_STEPS) pan = -MLR_PAN_STEPS;
	if (pan >  MLR_PAN_STEPS) pan =  MLR_PAN_STEPS;
	mlr_track_t *tr = &mlr_tracks[track];
	tr->pan = (int8_t)pan;
	mlr_lane_pan_pending[track] = 0;
	/* Playing tracks glide there one step per 100 ms (route_frames); a
	 * stopped track has nothing audible to glide, so it lands now. */
	if (!tr->playing) tr->pan_pos = pan * (1 << 20);
	pan_update_gains(tr);
}

/* Ladder stage coefficients, Q15 (G = g / (1 + g), g = tan(pi * fc / Fs)),
 * chosen so the whole resonant (k = 1) 3-pole ladder is -3 dB at 100 Hz,
 * 400 Hz, 1.5 kHz and 5 kHz, peaking +0.7 dB just below; then open
 * (passthrough).
 * One table per supported sample rate (solved numerically, same targets). */
#if MLR_SAMPLE_RATE_HZ == 24000u
static const uint16_t lpf_coef[MLR_LPF_SLOTS] = { 371, 1434, 4848, 13152, 32768 };
#elif MLR_SAMPLE_RATE_HZ == 28000u
static const uint16_t lpf_coef[MLR_LPF_SLOTS] = { 318, 1237, 4232, 11612, 32768 };
#elif MLR_SAMPLE_RATE_HZ == 32000u
static const uint16_t lpf_coef[MLR_LPF_SLOTS] = { 279, 1087, 3757, 10428, 32768 };
#else
#error "no filter table for this MLR_SAMPLE_RATE_HZ (24000, 28000 or 32000)"
#endif

/* The ladder itself (filter arithmetic, overflow guard) is mix_block.c's
 * (route_frames); the track keeps its coefficients here. */
/* Cache G and the zero-delay feedback terms: G^3 and 1 / (1 + G^3), Q15. */
static inline void __not_in_flash_func(lpf_set_coef)(mlr_track_t *tr, uint16_t g)
{
	uint32_t g2 = ((uint32_t)g * g) >> 15;
	uint32_t g3 = (g2 * g) >> 15;
	tr->lpf_g = g;
	tr->lpf_g3 = (uint16_t)(g3 > 32768u ? 32768u : g3);
	tr->lpf_r = (uint16_t)((1u << 30) / (32768u + tr->lpf_g3));
	/* y3 = (G^3 u + S) / (1 + G^3) with S = sum (1-G) G^(2-k) s_k: fold the
	 * divide into per-state coefficients so a sample costs 4 multiplies. */
	uint32_t omg = 32768u - g, r = tr->lpf_r;
	tr->lpf_g3r = (uint16_t)(((uint32_t)tr->lpf_g3 * r) >> 15);
	tr->lpf_c[2] = (uint16_t)((omg * r) >> 15);
	tr->lpf_c[1] = (uint16_t)((((omg * g) >> 15) * r) >> 15);
	tr->lpf_c[0] = (uint16_t)((((omg * g2) >> 15) * r) >> 15);
	tr->lpf_c[3] = 0;  /* 3-pole: no fourth stage */
}

void __not_in_flash_func(mlr_set_lpf)(int track, int slot)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (slot < 0) slot = 0;
	if (slot > MLR_LPF_OPEN) slot = MLR_LPF_OPEN;
	mlr_track_t *tr = &mlr_tracks[track];
	tr->lpf_slot = (uint8_t)slot;
	uint32_t target = (uint32_t)slot << 20;
	tr->lpf_target = target;
	if (!tr->playing) {  /* nothing audible to glide */
		tr->lpf_pos = target;
		lpf_set_coef(tr, lpf_coef[slot]);
		return;
	}
	/* constant speed: one key per MLR_LPF_GLIDE_SAMPLES (50 ms per step) */
	tr->lpf_step = (1u << 20) / MLR_LPF_GLIDE_SAMPLES;
}

/* Coefficient at a fractional cutoff position (slot << 20): linear between
 * the two neighbouring slots, which are one to two octaves apart. The fine
 * scale keeps every 50 ms glide within ~0.5% of its length. */
static inline uint16_t __not_in_flash_func(lpf_coef_at)(uint32_t pos)
{
	uint32_t i = pos >> 20;
	if (i >= MLR_LPF_OPEN) return lpf_coef[MLR_LPF_OPEN];
	uint32_t f = (pos >> 12) & 255u;
	int32_t a = lpf_coef[i], b = lpf_coef[i + 1];
	return (uint16_t)(a + (((b - a) * (int32_t)f) >> 8));
}

/* CV: put the cutoff at a position directly, no glide. The nearest key
 * becomes the track's stored cutoff (what a save or the grid display uses). */
void __not_in_flash_func(mlr_set_lpf_pos)(int track, uint32_t pos)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (pos > ((uint32_t)MLR_LPF_OPEN << 20)) pos = (uint32_t)MLR_LPF_OPEN << 20;
	mlr_track_t *tr = &mlr_tracks[track];
	tr->lpf_target = pos;
	if (tr->lpf_pos == pos) return;
	tr->lpf_pos = pos;
	tr->lpf_slot = (uint8_t)((pos + (1u << 19)) >> 20);
	lpf_set_coef(tr, lpf_coef_at(pos));
}

/* mlr_set_lpf_pos for several tracks at once (CV In 2 on a set of tracks):
 * the coefficients depend only on pos, so they're worked out once and copied,
 * which keeps a 6-track CV sweep cheap on the audio core. */
void __not_in_flash_func(mlr_set_lpf_pos_mask)(uint8_t mask, uint32_t pos)
{
	if (pos > ((uint32_t)MLR_LPF_OPEN << 20)) pos = (uint32_t)MLR_LPF_OPEN << 20;
	mlr_track_t *src = NULL;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		if (!(mask & (1u << t))) continue;
		mlr_track_t *tr = &mlr_tracks[t];
		tr->lpf_target = pos;
		if (tr->lpf_pos == pos) continue;
		tr->lpf_pos = pos;
		tr->lpf_slot = (uint8_t)((pos + (1u << 19)) >> 20);
		if (!src) {
			lpf_set_coef(tr, lpf_coef_at(pos));
			src = tr;
		} else {
			tr->lpf_g = src->lpf_g;
			tr->lpf_g3 = src->lpf_g3;
			tr->lpf_r = src->lpf_r;
			tr->lpf_g3r = src->lpf_g3r;
			memcpy(tr->lpf_c, src->lpf_c, sizeof(tr->lpf_c));
		}
	}
}

/* Smoothly swap a track's output channel. If the track is currently
 * playing, queues a fade-out → swap → fade-in around the change to
 * avoid the click that would otherwise occur from re-routing the active
 * sample stream between mixL and mixR. Stopped tracks change instantly. */
void __not_in_flash_func(mlr_set_recorded_channel)(int track, uint8_t channel)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	channel = mlr_channel_clamp(channel);
	mlr_track_t *tr = &mlr_tracks[track];

	/* Playing modes: the channel only picks the record input; pan sets the
	 * output, so there's nothing audible to fade. A+B forces unity gains, so
	 * refresh them on every change (pan_slew smooths a playing track). */
	if (mlr_pan_enabled || !tr->has_content || !tr->playing || tr->stop_pending) {
		bool changed = tr->recorded_channel != channel;
		tr->recorded_channel = channel;
		tr->channel_swap_pending = false;
		/* Dual mono, a mono track: a lane picked on a track without audio
		 * yet (armed, listening, a take running) or during its overdub
		 * moves it to that lane's side, so it plays where the lit key
		 * says. On a track with audio it waits for the overdub it arms (a
		 * new take sets the pan anyway; a pan set meanwhile wins). */
		if (changed && mlr_pan_enabled && mlr_input_mode == MLR_INPUT_DUAL_MONO && tr->channels < 2u) {
			if (!tr->has_content || track == mlr_od_track) {
				tr->pan = (int8_t)mlr_pan_default(track);
				if (!tr->playing) tr->pan_pos = tr->pan * (1 << 20);
			} else {
				mlr_lane_pan_pending[track] = 1;
			}
		}
		pan_update_gains(tr);
		return;
	}

	if (tr->recorded_channel == channel && !tr->channel_swap_pending) {
		return;
	}

	tr->pending_channel = channel;
	tr->channel_swap_pending = true;
	tr->fade_out_active = true;
	tr->fade_out_count = MLR_FADE_SAMPLES;
	transition_update_track_state(tr);
}

void mlr_choke_group_set_loop(int t, int a, int b)
{
	if (t < 0 || t >= MLR_NUM_TRACKS) return;
	mlr_set_loop(t, a, b);
	stop_other_group_members(t);
}

/* ------------------------------------------------------------------ */
/* Init — load track metadata from flash, pre-fill rings              */
/* ------------------------------------------------------------------ */

static void engine_reset_statics(void);
static bool scene_slot_hint(uint8_t *map);

/* Slot map at boot, from the slot headers: a track is held by the slot whose
 * header names it with the highest sequence number (an older header for the
 * same track is a previous take whose erase didn't finish). Empty tracks get
 * the free slots, the scene's map deciding which when it is valid and still
 * fits; the slot left over is the spare. Any slot that isn't a track's may
 * hold data, so the spare starts Dirty, all of it: the eraser skips the
 * sectors that read blank. */
static void MLR_COLD_FUNC slots_load(void)
{
	int8_t winner[MLR_NUM_TRACKS];
	uint32_t wseq[MLR_NUM_TRACKS];
	uint8_t used = 0;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) { winner[t] = -1; wseq[t] = 0; }
	slot_seq = 0;
	for (int s = 0; s < MLR_NUM_SLOTS; s++) {
		int t = slot_claim(s);
		if (t < 0) continue;
		uint32_t q = slot_header(s)->seq;
		if (q > slot_seq) slot_seq = q;
		if (winner[t] < 0 || q > wseq[t]) { winner[t] = (int8_t)s; wseq[t] = q; }
	}
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		if (winner[t] >= 0) { mlr_slot_of[t] = (uint8_t)winner[t]; used |= (uint8_t)(1u << winner[t]); }
	/* An older header naming a track (power lost before the eraser got to
	 * it) makes its slot the spare, erased first thing. */
	int sp = -1;
	for (int s = 0; s < MLR_NUM_SLOTS && sp < 0; s++)
		if (!(used & (1u << s)) && slot_claim(s) >= 0) sp = s;
	if (sp >= 0) used |= (uint8_t)(1u << sp);
	uint8_t hint[MLR_NUM_TRACKS];
	if (scene_slot_hint(hint)) {
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			if (winner[t] < 0 && !(used & (1u << hint[t]))) {
				winner[t] = (int8_t)hint[t];
				mlr_slot_of[t] = hint[t];
				used |= (uint8_t)(1u << hint[t]);
			}
	}
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		if (winner[t] >= 0) continue;
		int s = 0;
		while (used & (1u << s)) s++;
		mlr_slot_of[t] = (uint8_t)s;
		used |= (uint8_t)(1u << s);
	}
	if (sp < 0) {
		sp = 0;
		while (used & (1u << sp)) sp++;
	}
	mlr_spare_slot = (uint8_t)sp;
	for (int s = 0; s < MLR_NUM_SLOTS; s++) slot_dirty[s] = MLR_TRACK_FLASH_SIZE;
	spare_erase_pos = MLR_HEADER_SIZE;
	spare_hdr_left = true;
	spare_trim = true;
	spare_runway = 0;
	/* chip too small for this build: the spare is never offered (the armed
	 * key keeps flickering), so nothing writes the slots */
	spare_state = mlr_flash_too_small ? SPARE_TAKEN : SPARE_DIRTY;
}

void MLR_COLD_FUNC mlr_init(void)
{
	engine_reset_statics();
	slots_load();
	memset(mlr_tracks, 0, sizeof(mlr_tracks));
	memset(&mlr_page_ring, 0, sizeof(mlr_page_ring));
	memset(mlr_patterns, 0, sizeof(mlr_patterns));
	memset(mlr_recalls, 0, sizeof(mlr_recalls));
	mlr_rec_track  = -1;
	mlr_flushing   = false;
	mlr_scene_saving = false;
	scene_save_followup_requested = false;
	rec_track_idx  = -1;

	mlr_groups_default();
	memset(mlr_gate_mode, 0, sizeof(mlr_gate_mode));
#ifdef MLR_PERF_PROFILING
	mlr_perf_reset();
#endif

	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_header_t *hdr = track_header(t);

		mlr_track_t *tr = &mlr_tracks[t];
		ring_reset(tr);
		fill_rot_reset(tr);

		/* default speed/reverse for all tracks (including empty tracks) */
		tr->speed_shift = 0;
		tr->record_speed_shift = 0;
		tr->speed_frac  = 256;
		tr->speed_accum = 0;
		reset_track_audio_state(tr);
		tr->reverse     = false;
		tr->seek_reverse_pending = false;
		tr->volume_slot = 1;
		tr->volume_frac = 256;
		tr->volume_target = 256;
		tr->recorded_channel  = 0;
		tr->channels          = 1;
		tr->rate_mark         = MLR_RATE_MARK_24K;
		tr->cv1_pitch_enabled = true;
		tr->channel_user_chosen = false;

		if (hdr) {

			tr->has_content    = true;
			tr->length_samples = hdr->sample_count;
			tr->length_bytes   = hdr->audio_bytes;
			tr->channels       = (uint8_t)hdr->channels;
			tr->record_speed_shift = hdr->record_speed_shift;
			tr->recorded_channel   = mlr_channel_clamp(hdr->recorded_channel);
			tr->rate_mark          = hdr->rate_mark;
			tr->cv1_pitch_enabled  = (hdr->cv1_pitch_mode == MLR_CV1_PITCH_ENABLED_MODE);
			tr->playing        = false;
			tr->playhead       = 0;


			/* init fill state at beginning */
			tr->fill_code_pos   = 0;
			tr->fill_sample_pos = 0;
			tr->fill_seek_pending = false;
			tr->seek_reverse_pending = false;
			tr->seek_start_pending = false;

		}
	}

	/* load saved scene (track state + patterns + recalls + settings) */
	mlr_rot_range_pct = MLR_ROT_RANGE_DEFAULT;
	mlr_cv2_mode = MLR_CV2_MODE_FILTER;
	mlr_cv1_target = mlr_cv2_target = MLR_CV_TARGET_LAST;
	mlr_monitor_mode = MLR_MON_DEFAULT;
	mlr_rec_flow = MLR_REC_FLOW_DIRECT;
	mlr_input_mode = MLR_INPUT_STEREO;
	mlr_take_mono = MLR_TAKE_STEREO;
	mlr_clock_on = 0;
	mlr_clock_bpm = MLR_CLOCK_BPM_DEFAULT;
	mlr_clock_sync = 0;
	mlr_clock_auto = 1;
	mlr_clock_ext = 0;
	mlr_clock_div = MLR_CLOCK_DIV_DEFAULT;
	mlr_rec_overdub = MLR_REC_REPLACE;
	mlr_dub_q8 = MLR_DUB_DEFAULT_Q8;
	mlr_od_track = -1;
	mlr_od_state = MLR_OD_IDLE;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		mlr_set_pan(t, mlr_pan_default(t));  /* until the scene says otherwise */
		mlr_set_lpf(t, MLR_LPF_DEFAULT);
	}
	mlr_scene_load();
}

/** Re-read a single track's header from flash.
 *  Call only when the track is stopped (not playing, not recording).
 *  Keeps the track's scene settings (speed, reverse, volume, loop) so a
 *  sample-manager session doesn't reset them. */
void MLR_COLD_FUNC mlr_rescan_track(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;

	mlr_track_t *tr = &mlr_tracks[track];
	const mlr_track_header_t *hdr = track_header(track);

	drop_pending_seek(tr);
	const int8_t  keep_speed_shift = tr->speed_shift;
	const bool    keep_reverse     = tr->reverse;
	const uint8_t keep_volume_slot = tr->volume_slot;
	const bool    keep_loop        = tr->loop_active;
	const int8_t  keep_pan         = tr->pan;
	const bool    had_content      = tr->has_content;
	const uint32_t old_samples     = tr->length_samples;
	const uint32_t old_bytes       = tr->length_bytes;
	const int     keep_loop_start  = tr->loop_col_start;
	const int     keep_loop_end    = tr->loop_col_end;

	/* Reset playback state */
	tr->playing = false;
	tr->has_content = false;
	ring_reset(tr);
	fill_rot_reset(tr);
	tr->speed_shift = 0;
	tr->record_speed_shift = 0;
	tr->speed_frac  = 256;
	tr->speed_accum = 0;
	reset_track_audio_state(tr);
	tr->reverse     = false;
	tr->seek_reverse_pending = false;
	tr->seek_start_pending = false;
	tr->loop_active = false;
	tr->volume_slot = 1;
	tr->volume_frac = 256;
	tr->volume_target = 256;
	tr->recorded_channel  = 0;
	tr->channels          = 1;
	tr->rate_mark         = MLR_RATE_MARK_24K;
	tr->cv1_pitch_enabled = true;
	tr->channel_user_chosen = false;
	tr->fill_seek_pending = false;

	if (hdr) {

		tr->has_content    = true;
		tr->length_samples = hdr->sample_count;
		tr->length_bytes   = hdr->audio_bytes;
		tr->channels       = (uint8_t)hdr->channels;
		tr->record_speed_shift = hdr->record_speed_shift;
		tr->recorded_channel   = mlr_channel_clamp(hdr->recorded_channel);
		tr->rate_mark          = hdr->rate_mark;
		tr->cv1_pitch_enabled  = (hdr->cv1_pitch_mode == MLR_CV1_PITCH_ENABLED_MODE);
		tr->playhead       = 0;


		tr->fill_code_pos   = 0;
		tr->fill_sample_pos = 0;
	}

	/* Same setters mlr_scene_load() uses; loops need content to map columns. */
	mlr_set_speed(track, keep_speed_shift);
	mlr_set_reverse(track, keep_reverse);
	mlr_set_volume(track, keep_volume_slot);
	if (keep_loop && keep_loop_start >= 0 && keep_loop_end >= 0)
		restore_loop_stopped(track, keep_loop_start, keep_loop_end);  /* don't start it */
	/* New audio (uploaded or erased) starts hard to its channel side. */
	bool same_audio = had_content == tr->has_content &&
	                  old_samples == tr->length_samples && old_bytes == tr->length_bytes;
	if (!same_audio) tr->pan_cv_q8 = 0;
	/* ...unless the sample manager set it for this audio. */
	mlr_set_pan(track, (same_audio || tr->pan_keep) ? keep_pan : mlr_pan_default(track));
	tr->pan_keep = false;
}

/* ------------------------------------------------------------------ */
/* Recording — core 0 packs, core 1 flushes pages                     */
/* ------------------------------------------------------------------ */

void __not_in_flash_func(mlr_start_record)(int track)
{
	mlr_start_record_ch(track, 1);
}

uint32_t __not_in_flash_func(mlr_rec_channels)(void)
{
	return rec_track_idx >= 0 ? rec_channels : 0u;
}

void __not_in_flash_func(mlr_start_record_ch)(int track, uint32_t channels)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (channels != 2u) channels = 1u;
	/* An overdub (or its finish) owns the packer and the page ring. */
	if (rec_track_idx >= 0 || mlr_od_state != MLR_OD_IDLE) return;
	/* The last take is still going to flash: resetting the page ring and
	 * flash offset now would cut off its tail. */
	if (mlr_flushing) return;
	/* A copy reads its source and writes its targets until it finishes. */
	if (mlr_copying) return;
	/* The take goes to the spare slot: erased, or being erased fast enough
	 * to stay ahead of it (take_admit; its pages wait for the erase). */
	bool behind = spare_state != SPARE_READY;
	if (behind && !take_admit(channels, true)) return;
	if (behind) PERF_COUNT(takes_behind);

	/* Recording over a grouped track removes it from its group; the rest
	 * of the group stays grouped together. Safe for solo tracks. */
	mlr_leave_group(track);

	mlr_track_t *tr = &mlr_tracks[track];

	/* fresh recording — stop any existing playback */
	tr->playing = false;
	tr->has_content = false;
	tr->cv1_pitch_enabled = false;
	drop_pending_seek(tr);

	/* Any previously saved loop-a-section on this track refers to the
	 * old sample range; clear it so the freshly recorded loop starts in
	 * "no sub-loop" state. Without this, a track that had a CUT-page loop
	 * saved (via scene load or held over from before) would keep the loop
	 * boundaries pointing at stale sample positions in the new recording. */
	tr->loop_active       = false;
	tr->loop_start_sample = 0;
	tr->loop_end_sample   = 0;
	tr->loop_col_start    = -1;
	tr->loop_col_end      = -1;

	tr->channels = (uint8_t)channels;  /* the ring is empty: its frame size can change */
	ring_reset(tr);
	fill_rot_reset(tr);
	/* Recording follows slower speed slots but is capped at 1x. Preserve the
	 * selected playback speed while storing the actual recording speed. */
	tr->record_speed_shift = tr->speed_shift > 0 ? 0 : tr->speed_shift;
	mlr_tracks[track].pan_cv_q8 = 0;
	/* new audio: hard to its channel side, a stereo take centred */
	mlr_set_pan(track, mlr_pan_default(track));
	tr->rate_mark = MLR_RATE_MARK_24K;
	tr->speed_frac  = speed_shift_to_frac(tr->speed_shift);
	tr->speed_accum = 0;
	reset_track_audio_state(tr);
	/* preserve reverse — only affects playback, recording always forward */

	rec_samples         = 0;
	rec_bytes           = 0;
	rec_slot            = mlr_spare_slot;
	/* behind the erase, the spare stays Dirty to core 1 (which erases it
	 * on); else it is Taken */
	rec_behind          = behind;
	if (!behind) spare_state = SPARE_TAKEN;
	rec_flash_offset    = MLR_SLOT_OFFSET(rec_slot) + MLR_HEADER_SIZE;

	mlr_page_ring.w    = 0;
	mlr_page_ring.r    = 0;
	mlr_page_ring.fill = 0;

	rec_channels = (uint8_t)channels;
	rec_bit_acc = 0;
	rec_bit_count = 0;

	/* Core 1 drains the ring once rec_track_idx is set: everything above
	 * first (as od_try_begin does). Set before the ring and the flash
	 * offset, core 1 could see the new w = 0 with the old r, program a
	 * stale page at the old offset and leave r ahead of w. */
	__dmb();
	rec_track_idx       = track;
	mlr_rec_track       = track;
}

/* Write one byte to the page ring (the caller checked there is room). */
static inline void __not_in_flash_func(rec_put_byte)(uint8_t b)
{
	uint8_t slot = mlr_page_ring.w % MLR_PAGE_RING_COUNT;
	uint32_t fill = mlr_page_ring.fill;
	mlr_page_ring.pages[slot][fill] = b;
	mlr_page_ring.fill = fill + 1;

	if (mlr_page_ring.fill >= MLR_PAGE_SIZE) {
		mlr_page_ring.fill = 0;
		__dmb();
		mlr_page_ring.w++;
		PERF_NOTE_PAGE_RING_USED();
	}
}

/* Pack one 16-bit-scale sample (its top 12 bits, rounded) into the page
 * ring. False = the ring is full (core 1 is that far behind): the sample is
 * dropped, so what is stored stays whole samples. A sample writes two bytes
 * (4 bits pending) or one, and then a flush may add its partial byte: there
 * must be room for two either way, so a flush never has to drop a sample
 * whose first byte is already queued. They can end a page and start the
 * next. */
static bool __attribute__((noinline)) __not_in_flash_func(rec_push16)(int16_t sample16)
{
	uint32_t nb = rec_bit_count;
	uint32_t fill = mlr_page_ring.fill;
	uint32_t used = page_ring_used_pages();
	if ((fill == 0 && used >= MLR_PAGE_RING_COUNT) ||   /* slot w is still the page core 1 is writing */
	    (fill + 2u > MLR_PAGE_SIZE && used + 1u >= MLR_PAGE_RING_COUNT)) {  /* ...or the next one is */
		PERF_NOTE_REC_DROP();
		return false;
	}

	uint32_t acc = rec_bit_acc | (pcm12_from16(sample16) << nb);
	nb += PCM12_BITS;
	while (nb >= 8) {
		rec_put_byte((uint8_t)acc);
		acc >>= 8;
		nb -= 8;
	}
	rec_bit_acc = acc;
	rec_bit_count = (uint8_t)nb;

	rec_samples++;
	return true;
}

/* A stereo frame: L and R, three whole bytes (no bits pending between
 * frames). False = the ring is full: the frame is dropped whole. The three
 * bytes can end a page and start the next. */
static bool __attribute__((noinline)) __not_in_flash_func(rec_push_frame16)(int16_t l16, int16_t r16)
{
	uint32_t fill = mlr_page_ring.fill;
	uint32_t used = page_ring_used_pages();
	if ((fill == 0 && used >= MLR_PAGE_RING_COUNT) ||
	    (fill + 3u > MLR_PAGE_SIZE && used + 1u >= MLR_PAGE_RING_COUNT)) {
		PERF_NOTE_REC_DROP();
		return false;
	}
	uint32_t v = pcm12_from16(l16) | (pcm12_from16(r16) << 12);
	rec_put_byte((uint8_t)v);
	rec_put_byte((uint8_t)(v >> 8));
	rec_put_byte((uint8_t)(v >> 16));
	rec_samples++;
	return true;
}

void __not_in_flash_func(mlr_record_frame16)(int16_t l16, int16_t r16)
{
	if (rec_track_idx < 0 || mlr_od_state != MLR_OD_IDLE) return;  /* an overdub packs in the mixer */
	if (rec_samples >= mlr_max_frames(rec_channels)) return;  /* the slot is full: the caller stops the take */
	if (rec_channels > 1u) (void)rec_push_frame16(l16, r16);
	else                   (void)rec_push16(l16);
}

void __not_in_flash_func(mlr_record_sample)(int16_t sample)
{
	/* 12-bit input at 16-bit scale: stored exactly */
	mlr_record_frame16((int16_t)(sample * 16), (int16_t)(sample * 16));
}

void __not_in_flash_func(mlr_record_sample16)(int16_t sample16)
{
	mlr_record_frame16(sample16, sample16);
}

/* Put the partial byte into the page (rec_push16 keeps room for it; if it
 * ever didn't fit, the last sample would be cut short and isn't counted). */
static void __not_in_flash_func(rec_flush_byte)(void)
{
	if (rec_bit_count) {
		if (mlr_page_ring.fill == 0 && page_ring_used_pages() >= MLR_PAGE_RING_COUNT) {
			PERF_NOTE_REC_DROP();
			rec_samples--;
		} else {
			rec_put_byte((uint8_t)rec_bit_acc);
		}
		rec_bit_acc = 0;
		rec_bit_count = 0;
	}
}

/* Push the partial page (padded with 0xFF) so core 1 can write it. Returns
 * how many samples are stored (rec_samples). */
static uint32_t __not_in_flash_func(rec_push_page)(void)
{
	if (mlr_page_ring.fill > 0) {
		uint8_t slot = mlr_page_ring.w % MLR_PAGE_RING_COUNT;
		memset(&mlr_page_ring.pages[slot][mlr_page_ring.fill], 0xFF,
		       MLR_PAGE_SIZE - mlr_page_ring.fill);
		mlr_page_ring.fill = 0;
		__dmb();
		mlr_page_ring.w++;
		PERF_NOTE_PAGE_RING_USED();
	}
	return rec_samples;
}

/* The partial byte and page: all of the take or pass so far to core 1. */
static uint32_t __not_in_flash_func(rec_flush_partial)(void)
{
	rec_flush_byte();
	return rec_push_page();
}

static void od_commit(bool junction);

/* A stop from the user: an overdub (running, or finishing its pass)
 * commits at once, core 1 completing the pass with the previous pass's
 * audio (the junction), which is what the muted finishing pass would write,
 * so the stop and the disarm don't wait for the loop end. Anything else as
 * mlr_stop_record. */
void __not_in_flash_func(mlr_stop_record_now)(void)
{
	if (mlr_od_state >= MLR_OD_ACTIVE) {
		od_commit(true);
		mlr_rec_track = -1;
		return;
	}
	mlr_stop_record();
}

void __not_in_flash_func(mlr_stop_record)(void)
{
	if (mlr_od_state != MLR_OD_IDLE) {
		/* Overdub: Wait (before the first pass) never packed anything, so
		 * it just ends; Active mutes the input and finishes the pass at
		 * dub 100 % (od_step). */
		if (mlr_od_state == MLR_OD_WAIT) {
			mlr_od_state = MLR_OD_IDLE;
			mlr_od_track = -1;
		} else if (mlr_od_state == MLR_OD_ACTIVE) {
			mlr_od_state = MLR_OD_FINISH;
		}
		mlr_rec_track = -1;
		return;
	}

	if (rec_track_idx < 0) return;
	mlr_track_t *tr = &mlr_tracks[rec_track_idx];
	mlr_flushing = true;

	/* flush any partial byte and the partial page */
	uint32_t stored = rec_flush_partial();

	/* update track metadata — track becomes playable once header is written */
	tr->channels       = rec_channels;  /* the take's, whatever happened to the track meanwhile */
	tr->length_samples = stored;
	tr->length_bytes   = mlr_audio_bytes(stored, tr->channels);

	/* Nothing stored: the track stays empty, and the header of the take it
	 * replaced goes too (a 0-sample header is not a valid track). Either
	 * way core 1 lands the take (take_land), which hands the spare back. */
	if (stored == 0)
		clear_pending[rec_track_idx] = true;
	hdr_write_track   = rec_track_idx;
	hdr_write_start_playback = true;
	__dmb();
	hdr_write_pending = true;

	rec_track_idx = -1;
	mlr_rec_track = -1;
}

/* ------------------------------------------------------------------ */
/* Overdub — whole-track passes, each into the spare slot (core 0)    */
/* ------------------------------------------------------------------ */
/*
 * The mixer consumes the overdub track's ring one stored sample per output
 * sample (1x, forward) and packs new = sat12(old * dub + input) at that
 * moment, so the new audio lands exactly on the old with no drift. A pass
 * runs from sample 0 to the end; at the wrap the packer restarts at
 * sample 0 for the next pass. At dub 100 % with no input the audio is
 * rewritten unchanged.
 *
 * Flash (core 1, flush_od_page): each pass is written into the spare slot,
 * behind its erase, while the refill reads the track's own slot; once the
 * whole pass is in flash its header lands it (one page) and the slots
 * swap, as for a take. A power loss mid-pass leaves the track as the last
 * landed pass left it. The old slot is the next pass's spare: every pass
 * starts right at the wrap after the last one, and its first pages wait in
 * the page ring while core 1 erases the old slot ahead of them, in blocks
 * as big as the ring can wait for (spare_erase_len), so every loop is
 * recorded, mono (48 KB/s) and stereo (96 KB/s).
 */

uint16_t __not_in_flash_func(mlr_dub_slot_q8)(int slot)
{
	static const uint16_t kDubQ8[MLR_DUB_SLOTS] = { 0, 128, 192, 230, 256 };
	if (slot < 0) slot = 0;
	if (slot >= MLR_DUB_SLOTS) slot = MLR_DUB_SLOTS - 1;
	return kDubQ8[slot];
}

int __not_in_flash_func(mlr_dub_q8_slot)(uint16_t q8)
{
	int best = 0;
	uint16_t best_d = 0xFFFF;
	for (int i = 0; i < MLR_DUB_SLOTS; i++) {
		uint16_t v = mlr_dub_slot_q8(i);
		uint16_t d = (uint16_t)(v > q8 ? v - q8 : q8 - v);
		if (d < best_d) { best_d = d; best = i; }
	}
	return best;
}

/* The track can take a pass: 1x forward over the whole, unrotated track. */
static bool __attribute__((noinline)) __not_in_flash_func(od_track_ok)(int t)
{
	const mlr_track_t *tr = &mlr_tracks[t];
	return tr->has_content &&
	       tr->length_samples >= MLR_OD_MIN_SAMPLES &&
	       tr->length_samples <= mlr_max_frames(tr->channels) &&
	       tr->length_bytes >= mlr_audio_bytes(tr->length_samples, tr->channels) &&
	       tr->speed_frac == 256 && !tr->reverse &&
	       !tr->seek_reverse_pending && !tr->seek_handoff_reverse_pending &&
	       !tr->loop_active && tr->splice_q16 == 0 && tr->fill_rot == 0 &&
	       !mlr_gate_mode[t];
}

bool __not_in_flash_func(mlr_overdub_allowed)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return false;
	if (mlr_od_state != MLR_OD_IDLE || rec_track_idx >= 0 || mlr_rec_track >= 0 ||
	    mlr_flushing || mlr_copying)
		return false;
	return od_track_ok(track);
}

bool __not_in_flash_func(mlr_overdub_start)(int track)
{
	if (!mlr_overdub_allowed(track)) return false;
	mlr_track_t *tr = &mlr_tracks[track];
	/* The arm key picked another lane: the track (and the monitor) goes to
	 * that side, as a new take would. */
	if (mlr_lane_pan_pending[track]) mlr_set_pan(track, mlr_pan_default(track));

	/* Core 1 stops rotating and previewing this track's wraps (the wrap
	 * crossfade skips samples the pass must pack) before any seek below. */
	mlr_od_track = track;
	__dmb();
	mlr_od_state = MLR_OD_WAIT;
	mlr_rec_track = track;
	if (tr->wrap_preview_ready) {
		tr->wrap_preview_ready = false;
		transition_update_track_state(tr);
	}
	/* Stopped: play from 0, and the pass starts with it. Playing: the pass
	 * starts at the next wrap (od_try_begin). */
	if (!tr->playing || tr->stop_pending)
		trigger_track_fade_and_seek(tr, 0, true);
	return true;
}

/* Packer back at sample 0 (the previous pass ended on a page boundary). */
static void __not_in_flash_func(od_pass_reset)(void)
{
	rec_bit_acc = 0;
	rec_bit_count = 0;
	rec_samples = 0;
}

/* Core 1's view of the spare's erase, for take_admit: bytes per
 * second the spare's erase clears when core 1 does nothing else (4 KB
 * erases as measured, od_rate_note; until the first one, a little more than the chip's
 * typical time), the time a page program takes, and a 32 / 64 KB erase
 * running (no page can be programmed until it is done). */
static volatile uint32_t od_erase_bps = 4096000u / 60u;
static volatile uint32_t od_prog_us_c0 = 1000u;
static volatile bool     bge_big;
static volatile uint32_t bge_big_until;  /* time_us_32 a 32 / 64 KB erase running is done by */

/* Pages the page ring may hold behind the erase when a pass starts. */
#define OD_ADMIT_SLACK_PAGES 16u

/* Core 1 reads a ring refill at up to ~190 ns a byte (the card: 1.75 ms
 * for 9 KB at most, unpacking included). */
#define REFILL_NS_PER_BYTE 190u

/* A playback ring holding less than REFILL_LOW_US of audio at its speed is
 * low: mlr_io_task refills such rings first, more than one per call, a
 * share of REFILL_SHARE_BYTES each while another one is low too (~1 ms on
 * the card, where a refill of 9 KB took up to 2.8 ms with the background
 * erase running). */
#define REFILL_LOW_US      24000u
#define REFILL_SHARE_BYTES  3072u
/* The overdub track's ring is refilled first while it holds less (1x):
 * two plain 4 KB erases. */
#define OD_REFILL_FIRST_US 120000u

static inline bool refill_low(const mlr_track_t *tr, uint32_t avail)
{
	uint32_t need = (uint32_t)(((uint64_t)REFILL_LOW_US * MLR_SAMPLE_RATE_HZ / 1000000u * tr->speed_frac) >> 8);
	return avail < need;
}

/* Bytes per second an erase that clears bps alone clears while core 1
 * also programs vw bytes per second (a page each od_prog_us) and refills
 * the playing tracks' rings (what they read at their speeds). */
static uint32_t __not_in_flash_func(erase_share_bps)(uint32_t bps, uint32_t vw)
{
	uint64_t rd = 0;  /* refill bytes per second, x 512 */
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (tr->has_content && tr->playing)
			rd += (uint64_t)tr->speed_frac * MLR_SAMPLE_RATE_HZ * 3u * tr->channels;
	}
	uint64_t busy = (uint64_t)vw / MLR_PAGE_SIZE * od_prog_us_c0 +   /* us per second */
	                rd / 512u * REFILL_NS_PER_BYTE / 1000u;
	return busy >= 1000000u ? 0u : (uint32_t)((uint64_t)bps * (1000000u - busy) / 1000000u);
}

/* A fresh take may start on the spare while it is still being erased
 * (core 0, mlr_start_record): its pages wait in the page ring until the
 * erase is past them, the erase going on in 4 KB blocks (a page can't be
 * programmed during an erase). With D the spare's
 * dirty audio (a take may run past it: erased from there on): the writer
 * must not reach the erase before it is through D. A 32 / 64 KB erase
 * still running holds the pages off until it is done: only if the ring's
 * slack holds what comes meanwhile; !now leaves that out (mlr_take_soon:
 * the take may start once the block in flight is done). */
static bool __attribute__((noinline)) __not_in_flash_func(take_admit)(uint32_t channels, bool now)
{
	/* (an overdub's pass still landing or being dropped owns the spare) */
	if (spare_state != SPARE_DIRTY || mlr_flash_too_small || od_flush_track >= 0) return false;
	uint32_t vw = channels > 1u ? 3u * MLR_SAMPLE_RATE_HZ : 3u * MLR_SAMPLE_RATE_HZ / 2u;
	uint32_t slack = OD_ADMIT_SLACK_PAGES * MLR_PAGE_SIZE;
	if (now && bge_big) {
		int32_t left = (int32_t)(bge_big_until - time_us_32());
		if (left > 0 && (uint64_t)(uint32_t)left * vw / 1000000u > slack) return false;
	}
	uint32_t d = slot_dirty[mlr_spare_slot];
	d = d > MLR_HEADER_SIZE ? d - MLR_HEADER_SIZE : 0u;
	uint32_t r = spare_runway;
	if (r >= d) return true;
	/* the rates hold on average; erased a sector at a time, the take
	 * needs a runway to write into while the next one is erased (a stereo
	 * take fills the page ring during one 4 KB erase) */
	if (r < 2u * MLR_SECTOR_SIZE) return false;
	uint32_t ve = erase_share_bps(od_erase_bps, vw);
	if (ve >= vw) return true;
	return (uint64_t)(r + slack) * ve >= (uint64_t)(d - r) * (vw - ve);
}

/* Wait -> Active: playback is about to consume sample 0. */
static void __attribute__((noinline)) __not_in_flash_func(od_try_begin)(int t, mlr_track_t *tr, uint8_t flags)
{
	if (tr->playhead != 0 || tr->stop_pending || tr->speed_accum != 0 ||
	    (flags & (MLR_TRANS_HANDOFF | MLR_TRANS_XFADE)) || tr->fill_seek_pending || tr->seek_serving ||
	    tr->pcm.w == tr->pcm.r)
		return;
	/* Core 1 busy with other flash work (a settings save, say): the first
	 * pass starts at the next wrap (counted). The spare needn't be erased:
	 * the pass's pages wait for its erase (flush_od_page). */
	if (mlr_flushing || mlr_scene_saving || rec_track_idx >= 0 || od_flush_track >= 0 ||
	    mlr_page_ring.r != mlr_page_ring.w) {
		PERF_COUNT(overdub_skips);
		return;
	}
	if (!od_track_ok(t)) {  /* can't happen while the setters hold, but never pack off 1x */
		mlr_od_state = MLR_OD_IDLE;
		mlr_od_track = -1;
		mlr_rec_track = -1;
		return;
	}
	/* Core 1 is idle on recording (ring empty, no session), so core 0 sets
	 * up the flash side here, then hands it over with od_flush_track. The
	 * ring indices stay as they are (r == w): zeroing them one at a time
	 * would show core 1 a moment of r != w. */
	mlr_page_ring.fill = 0;
	od_pass_bytes = (mlr_audio_bytes(tr->length_samples, tr->channels) + MLR_PAGE_SIZE - 1u) & ~(uint32_t)(MLR_PAGE_SIZE - 1u);
	od_junction_pending = false;
	od_discard = false;
	od_passes = 0;
	rec_bytes = 0;
	rec_channels = tr->channels;
	od_pass_reset();
	od_live = true;
	__dmb();
	od_flush_track = t;
	__dmb();
	rec_track_idx = t;
	mlr_od_state = MLR_OD_ACTIVE;
}

/* End the session: core 1 lands the passes still queued, then hands the
 * recorder back (od_flush_track). junction: the pass stopped at
 * rec_samples; core 1 completes it with the old audio after that point
 * (from the track's slot) before it lands. The junction is marked before
 * the last page is queued, so core 1 never writes that page unmerged. */
static void __attribute__((noinline)) __not_in_flash_func(od_commit)(bool junction)
{
	int t = rec_track_idx;
	SIM_TRACE("commit", junction, page_ring_used_pages());
	if (junction) {
		od_junction_sample = rec_samples;
		__dmb();
		od_junction_pending = true;
	}
	rec_flush_byte();
	if (junction) {
		od_junction_sample = rec_samples;  /* one less if the byte had no room */
		PERF_COUNT(overdub_junctions);
	} else {
		PERF_COUNT(overdub_commits);
	}
	__dmb();
	rec_push_page();
	__dmb();
	od_live = false;
	mlr_flushing = true;

	rec_track_idx = -1;
	if (mlr_rec_track == t) mlr_rec_track = -1;
	mlr_od_state = MLR_OD_IDLE;
	mlr_od_track = -1;
}

/* Track cleared mid-session: nothing to keep. Core 1 drops the queued pages
 * and the pass it was writing (mlr_flushing holds new recordings off until
 * it has). */
static void __not_in_flash_func(od_discard_session)(void)
{
	if (mlr_od_state >= MLR_OD_ACTIVE) {
		od_live = false;
		mlr_flushing = true;
		__dmb();
		od_discard = true;
		rec_track_idx = -1;
	}
	mlr_rec_track = -1;
	mlr_od_state = MLR_OD_IDLE;
	mlr_od_track = -1;
}

/* A change that would move or bend the overdub track's playback. True =
 * ignore it (Wait/Active: only an explicit record stop ends the take).
 * During Finish it commits the session first and then lets it through. */
static inline bool __not_in_flash_func(od_hold)(int track)
{
	if (track != mlr_od_track) return false;
	if (mlr_od_state != MLR_OD_FINISH) return true;
	od_commit(true);
	return false;
}

/* new = sat12(old * dub + input), at 16-bit scale. */
static inline int32_t __not_in_flash_func(od_mix)(int32_t old, int16_t in12)
{
	int32_t v = ((old * (int32_t)mlr_dub_q8) >> 8) + (int32_t)in12 * 16;
	if (v >  (2047 << 4)) v =  (2047 << 4);
	if (v < -(2048 << 4)) v = -(2048 << 4);
	return v;
}

/* The mixer consumed stored frame (old_l, old_r) of the overdub track: pack
 * its new value, then advance the playhead (wrap = end of pass). A stereo
 * track mixes mlr_od_input into L and mlr_od_input_r into R. */
static void __attribute__((noinline)) __not_in_flash_func(od_step)(int t, mlr_track_t *tr,
	int32_t old_l, int32_t old_r)
{
	int32_t vl = old_l, vr = old_r;
	if (mlr_od_state == MLR_OD_ACTIVE) {
		vl = od_mix(vl, mlr_od_input);
		vr = od_mix(vr, mlr_od_input_r);
	}
	bool ok = tr->channels > 1u ? rec_push_frame16((int16_t)vl, (int16_t)vr) : rec_push16((int16_t)vl);
	if (!ok) {
		PERF_COUNT(overdub_overflows);
		od_commit(true);  /* core 1 can't keep up: keep what is written */
	}

	if (++tr->playhead < tr->length_samples) return;
	tr->playhead = 0;
	note_track_wrap(t);
	if (mlr_od_state < MLR_OD_ACTIVE) return;  /* committed above */

	/* end of pass */
	if (rec_flush_partial() != tr->length_samples) {
		PERF_COUNT(overdub_overflows);
		od_commit(true);  /* the last frame didn't fit: end here, short by one */
		return;
	}
	PERF_COUNT(overdub_passes);
	SIM_TRACE("wrap", page_ring_used_pages(), od_passes);
	if (mlr_od_state == MLR_OD_FINISH) {
		od_commit(false);
		return;
	}
	/* The next pass starts now, on every loop: it writes the slot this
	 * one read, erased once this one lands, its first pages waiting in the
	 * page ring meanwhile (flush_od_page). */
	od_passes++;
	od_pass_reset();
}

/* ------------------------------------------------------------------ */
/* Playback — core 0 unpacks PCM from the ring buffers                */
/* ------------------------------------------------------------------ */

/* A loop wrap with no crossfade coming (the wrap preview not ready in time:
 * core 1 late, or for another wrap; the crossfade starts
 * MLR_SEEK_PREVIEW_SAMPLES frames before the wrap, so none has by now):
 * fade out to the seam, so the jump lands at silence, and back in after it
 * (MLR_FADE_SAMPLES each way, the V-fade a cut waiting for core 1 has,
 * seek_wait_check). render_block() calls it before each frame
 * mix_track_frame() renders (not for the overdub track, mixed per sample:
 * no fade at a pass's end); it fires on the frame with MLR_FADE_SAMPLES
 * output frames of the old place left (frames whose output reads nothing
 * past the seam), a shorter fade if it comes later (a speed change just
 * before the wrap). A loop too short for both fades keeps the dip after
 * the wrap. Counted (perf: wrap_fades). */
static inline void wrap_fade_start(mlr_track_t *tr, uint32_t left)
{
	uint32_t from = MLR_FADE_SAMPLES - (tr->fade_in_count < MLR_FADE_SAMPLES ? tr->fade_in_count : MLR_FADE_SAMPLES);
	uint32_t n = left < from ? left : from;
	if (!n) return;  /* at the seam already, or at silence (just faded out to it) */
	tr->fade_out_count = (uint16_t)n;
	tr->fade_in_count = 0;
	tr->fade_out_active = true;
	PERF_COUNT(wrap_fades);
	transition_update_track_state(tr);
}

/* A cut's crossfade during which the old place reaches its seam: past the
 * seam the ring holds the frames after the wrap, so the old audio would
 * jump there, a step in the output as large as the old audio's weight in
 * the crossfade (no wrap crossfade or fade runs meanwhile). Instead the old
 * place alone fades out to the seam (MLR_FADE_SAMPLES, as wrap_fade_check)
 * and stays silent to the crossfade's end, which carries on into the new
 * place (apply_seek_preview_xfade). A wrap's own crossfade ends at the
 * seam, so it never gets here. u: Q8 distance to the seam from this
 * frame's phase. */
static void __attribute__((noinline)) __not_in_flash_func(xfade_seam_check)(mlr_track_t *tr, uint32_t u)
{
	uint32_t speed = tr->speed_frac, left = u / speed;
	uint32_t rest = (uint32_t)tr->seek_preview_count - tr->seek_xfade_pos;  /* crossfade frames to come */
	if (left + 2u > rest || left > (uint32_t)MLR_FADE_SAMPLES) return;
	tr->xfade_seam_fade = (uint8_t)(left + 1u);
}

static void __attribute__((noinline)) __not_in_flash_func(wrap_fade_check)(mlr_track_t *tr,
	uint32_t wrap_start, uint32_t wrap_end)
{
	bool xf = tr->seek_xfade_active;
	if (xf && tr->xfade_seam_fade) return;
	if (tr->fade_out_active || !tr->playing || tr->stop_pending) return;
	uint32_t ph = tr->playhead, speed = tr->speed_frac;
	uint32_t d;  /* ring frames before the seam (maybe_start_wrap_preview_xfade's distance) */
	if (tr->reverse) {
		if (ph <= wrap_start || ph > wrap_end) return;
		d = ph - wrap_start;
	} else {
		if (ph < wrap_start || ph >= wrap_end) return;
		d = wrap_end - ph;
	}
	/* output frames that read only frames before the seam: u / speed, with
	 * u the distance in Q8 from this frame's phase */
	uint32_t u = (d << 8) - tr->speed_accum;
	if (u >= (uint32_t)(MLR_FADE_SAMPLES + 1) * speed) return;
	if (xf) {
		xfade_seam_check(tr, u);
		return;
	}
	if (((wrap_end - wrap_start) << 8) < (uint32_t)(3 * MLR_FADE_SAMPLES) * speed) return;
	wrap_fade_start(tr, u / speed);
}

/* One track, one output frame: the per-sample engine (transitions, the
 * overdub pass, the steady integer step). The frame after volume, the
 * crossfade and the fades goes to *lo (L, or the mono sample) and *ro (R,
 * stereo only); the filter and the balance come after (route_frames).
 * False: nothing to route this frame (muted, stopped or empty; *lo and *ro
 * are 0). The block renderer runs it frame by frame for a track the block
 * kernel can't take, and mlr_play_mix_dual() runs it at output time for the
 * overdub track. od_t: the overdub track as the per-sample engine saw it
 * (-1: none). */
static bool __attribute__((noinline)) __not_in_flash_func(mix_track_frame)(int t, int od_t,
	int32_t *lo, int32_t *ro)
{
	mlr_track_t *tr = &mlr_tracks[t];
	*lo = *ro = 0;
	if (!tr->has_content) return false;
	uint8_t transition_flags = tr->transition_flags;
	if (transition_flags & MLR_TRANS_HANDOFF) {
		check_seek_handoff(tr);
		transition_flags = tr->transition_flags;
	}
	/* Faded out, waiting for a cut's handoff: silent, the ring left alone
	 * (counted unless the track was stopping: then it is a start, silent
	 * until it begins anyway). */
	if (tr->fade_out_active && tr->fade_out_count == 0 &&
	    (tr->fill_seek_pending || tr->seek_serving || tr->seek_handoff_pending)) {
		if (!tr->stop_pending) PERF_NOTE_SEEK_WAIT(t);
		return false;
	}
	PERF_NOTE_SEEK_WAIT_END(t);
	if (!tr->playing && !tr->stop_pending) return false;

	/* Wrap boundaries — computed once and reused by the wrap-preview
	 * gate, the steady fast path, and the slow path below. */
	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;

	/* Overdub track: no wrap crossfade (it jumps the read index past the
	 * first samples of the next cycle, which the pass must pack), and
	 * while a pass runs, the one-sample-per-output-sample path below. */
	bool od_now = false;
	if (t == od_t) {
		if (transition_flags & MLR_TRANS_WRAP) {
			tr->wrap_preview_ready = false;
			transition_update_track_state(tr);
			transition_flags = tr->transition_flags;
		}
		if (mlr_od_state == MLR_OD_WAIT)
			od_try_begin(t, tr, transition_flags);
		od_now = mlr_od_state >= MLR_OD_ACTIVE;
	}

	/* Cheap pre-gate: skip the heavy maybe_start_wrap_preview_xfade()
	 * call until the playhead is within the arm window of the wrap
	 * boundary. The arm position is computed on core 1 when the
	 * preview is primed, with a guard band to absorb accumulator
	 * drift. */
	if (transition_flags & MLR_TRANS_WRAP) {
		uint32_t arm = tr->wrap_preview_arm_playhead;
		bool near = tr->reverse ? (tr->playhead <= arm) : (tr->playhead >= arm);
		if (near) {
			maybe_start_wrap_preview_xfade(tr, wrap_start, wrap_end);
			transition_flags = tr->transition_flags;
		}
	}

	const bool st = tr->channels > 1u;
	const uint8_t *buf = tr->pcm.buf;
	const uint32_t size = ring_size(tr);
	uint32_t pcm_r = tr->pcm.r;
	uint32_t avail;
	int32_t sl = 0, sr = 0;
	bool done = false;  /* this frame's source frames are consumed */

	/* Steady integer step: no transition but a ready wrap preview, 1x, 2x
	 * or 4x on the beat (speed_accum 0) and the volume settled: `steps`
	 * frames on, the last one held. A wrap here moves the playhead by the
	 * same steps past the seam, with no fade: only a loop too short for
	 * wrap_fade_check's fades (or an overdub pass) gets here. */
	if (!od_now && (transition_flags & (uint8_t)~MLR_TRANS_WRAP) == 0 && tr->playing &&
	    !tr->stop_pending && tr->volume_frac == tr->volume_target && tr->speed_accum == 0) {
		uint32_t steps = integer_speed_steps(tr->speed_frac);
		avail = tr->pcm.w - pcm_r;
		if (steps && avail >= steps) {
			bool will_wrap = tr->reverse
				? (tr->playhead < wrap_start + steps)
				: (tr->playhead < wrap_start || tr->playhead + steps >= wrap_end);
			PERF_NOTE_PCM_AVAIL(t, avail);
			ring_get(buf, (pcm_r + steps - 1u) % size, st, &sl, &sr);
			tr->last_pcm[0] = (int16_t)sl;
			tr->last_pcm[1] = (int16_t)sr;
			tr->pcm.r = pcm_r + steps;
			if (will_wrap) {
				/* Inside the window: where `steps` single steps land, past the
				 * seam (the ring holds the frames after it; snapping to the seam
				 * would put the playhead behind the ring when the length isn't a
				 * multiple of the step). */
				uint32_t ph = tr->playhead;
				bool inside = ph >= wrap_start && ph < wrap_end && wrap_end - wrap_start > steps;
				if (tr->reverse)
					tr->playhead = inside ? wrap_end - steps + (ph - wrap_start) : (wrap_end > 0 ? wrap_end - 1 : 0);
				else
					tr->playhead = inside ? wrap_start + (ph + steps - wrap_end) : wrap_start;
				note_track_wrap(t);
			} else {
				if (tr->reverse) tr->playhead -= steps;
				else             tr->playhead += steps;
			}
			if (tr->muted) return false;
			if (tr->volume_frac != 256) {
				sl = (sl * (int32_t)tr->volume_frac) >> 8;
				sr = (sr * (int32_t)tr->volume_frac) >> 8;
			}
			*lo = sl;
			*ro = sr;
			return true;
		}
	}

	if (od_now) {
		/* Overdub pass: one stored frame per output frame. The raw ring
		 * frame (before volume, filter and fades, which stay output-only
		 * below) is what gets packed again. */
		avail = tr->pcm.w - pcm_r;
		if (avail > 0) {
			PERF_NOTE_PCM_AVAIL(t, avail);
			ring_get(buf, pcm_r % size, st, &sl, &sr);
			tr->pcm.r = pcm_r + 1u;
			tr->last_pcm[0] = (int16_t)sl;
			tr->last_pcm[1] = (int16_t)sr;
			done = true;
			od_step(t, tr, sl, sr);
		} else {
			/* starved: keep what is written, play on normally */
			PERF_COUNT(overdub_starves);
			od_commit(true);
		}
	}

	/* Integer fast-step retry: only meaningful when speed_frac is one
	 * of the integer ratios and the accumulator is aligned; otherwise
	 * fall straight through to the variable-speed accumulator path. */
	if (!done && tr->speed_accum == 0) {
		uint32_t steps = integer_speed_steps(tr->speed_frac);
		if (steps > 0) {
			bool no_wrap = tr->reverse
				? (tr->playhead >= wrap_start + steps)
				: (tr->playhead >= wrap_start && tr->playhead + steps < wrap_end);
			if (no_wrap) {
				avail = tr->pcm.w - pcm_r;
				if (avail >= steps) {
					PERF_NOTE_PCM_AVAIL(t, avail);
					ring_get(buf, (pcm_r + steps - 1u) % size, st, &sl, &sr);
					tr->last_pcm[0] = (int16_t)sl;
					tr->last_pcm[1] = (int16_t)sr;
					tr->pcm.r = pcm_r + steps;
					if (tr->reverse) tr->playhead -= steps;
					else             tr->playhead += steps;
					done = true;
				}
			}
		}
	}

	if (!done) {
		/* variable-speed frame consumption via accumulator */
		uint32_t acc = (uint32_t)tr->speed_accum + tr->speed_frac;
		uint32_t k = acc >> 8;
		tr->speed_accum = (uint16_t)(acc & 255u);
		bool wrapped = false;
		avail = tr->pcm.w - pcm_r;
		if (k) PERF_NOTE_PCM_AVAIL(t, avail);
		uint32_t got = 0;
		for (; k; k--) {
			if (avail > 0) {
				pcm_r++;
				avail--;
				got++;
				if (tr->reverse) {
					if (tr->playhead <= wrap_start) {
						tr->playhead = wrap_end > 0 ? wrap_end - 1 : 0;
						wrapped = true;
					} else {
						tr->playhead--;
					}
				} else {
					tr->playhead++;
					if (tr->playhead >= wrap_end) {
						tr->playhead = wrap_start;
						wrapped = true;
					}
				}
			} else {
				PERF_NOTE_PCM_UNDERRUN(t);
			}
		}
		if (got) {
			int32_t xl, xr = 0;
			ring_get(buf, (pcm_r - 1u) % size, st, &xl, &xr);
			tr->last_pcm[0] = (int16_t)xl;
			tr->last_pcm[1] = (int16_t)xr;
			tr->pcm.r = pcm_r;
		}
		if (wrapped && !(transition_flags & MLR_TRANS_XFADE)) {
			note_track_wrap(t);
			/* A fade-out already running (a stop, a cut) runs on: restarted
			 * at every wrap of a loop shorter than the fade, it would never
			 * end, and a stop would never land. Coming back in from silence
			 * (wrap_fade_check faded out to the seam): no dip either. Reverse,
			 * the fade-out ends on the seam's last frame and the wrap comes
			 * one source frame later, after up to 256 / speed - 1 output frames
			 * of fade-in (3 at 1/4x): restarting a full fade-out there
			 * jumped from the fade-in's level to full, a click. */
			int32_t past = MLR_FADE_SAMPLES - 2 - (int32_t)tr->fade_in_count;  /* fade-in frames past 2 */
			if (!tr->fade_out_active && past * (int32_t)tr->speed_frac > (tr->reverse ? 256 : 0)) {
				tr->fade_out_active = true;
				tr->fade_out_count = MLR_FADE_SAMPLES;
				transition_update_track_state(tr);
				transition_flags = tr->transition_flags;
			}
		}

		/* Linear interpolation between the held frame and the next one.
		 * Fractional phase is speed_accum in Q8 (0..255). */
		int16_t x0l = tr->last_pcm[0], x0r = tr->last_pcm[1];
		uint8_t frac = (uint8_t)tr->speed_accum;
		if (frac == 0) {
			sl = x0l;
			sr = x0r;
		} else {
			int32_t x1l = x0l, x1r = x0r;
			if (avail > 0)
				ring_get(buf, pcm_r % size, st, &x1l, &x1r);
			sl = linear_interp_q8(x0l, (int16_t)x1l, frac);
			if (st) sr = linear_interp_q8(x0r, (int16_t)x1r, frac);
		}
	}

	/* apply per-track volume (slew toward target to avoid clicks) */
	if (tr->volume_frac != tr->volume_target) {
		if (tr->volume_frac < tr->volume_target) {
			tr->volume_frac += 4;
			if (tr->volume_frac > tr->volume_target)
				tr->volume_frac = tr->volume_target;
		} else {
			if (tr->volume_frac < 4)
				tr->volume_frac = tr->volume_target;
			else
				tr->volume_frac -= 4;
			if (tr->volume_frac < tr->volume_target)
				tr->volume_frac = tr->volume_target;
		}
	}
	if (tr->volume_frac != 256) {
		sl = (sl * (int32_t)tr->volume_frac) >> 8;
		sr = (sr * (int32_t)tr->volume_frac) >> 8;
	}
	if (transition_flags & MLR_TRANS_XFADE)
		apply_seek_preview_xfade(tr, &sl, &sr);
	/* apply_seek_preview_xfade() doesn't change fade_out_active or
	 * fade_in_count, so the snapshotted transition_flags above still
	 * describes the FADE state accurately. Skip the volatile re-read. */

	if (transition_flags & MLR_TRANS_FADE) {
		if (tr->fade_out_active) {
			if (tr->fade_out_count > 0) {
				tr->fade_out_count--;
				sl = (sl * tr->fade_out_count) / MLR_FADE_SAMPLES;
				sr = (sr * tr->fade_out_count) / MLR_FADE_SAMPLES;
				bool seeking = tr->fill_seek_pending || tr->seek_serving;
				if (tr->fade_out_count == 0 &&
				    (tr->stop_pending ? (seeking && !tr->seek_handoff_pending)
				                      : (seeking || tr->seek_handoff_pending))) {
					/* faded out for a cut core 1 hasn't handed over: silent
					 * until it does (check_seek_handoff fades the new place in) */
					sl = sr = 0;
					transition_update_track_state(tr);
				} else if (tr->fade_out_count == 0) {
					tr->fade_out_active = false;
					if (tr->stop_pending) {
						finish_pending_stop(tr);
					} else if (!seeking) {
						if (tr->channel_swap_pending) {
							tr->recorded_channel = tr->pending_channel;
							tr->channel_swap_pending = false;
							pan_update_gains(tr);
						}
						tr->fade_in_count = MLR_FADE_SAMPLES;
						transition_update_track_state(tr);
					}
				}
			} else {
				sl = sr = 0;
			}
		} else if (tr->fade_in_count > 0) {
			tr->fade_in_count--;
			sl = (sl * (MLR_FADE_SAMPLES - tr->fade_in_count)) / MLR_FADE_SAMPLES;
			sr = (sr * (MLR_FADE_SAMPLES - tr->fade_in_count)) / MLR_FADE_SAMPLES;
			if (tr->fade_in_count == 0)
				transition_update_track_state(tr);
		}
	}

	if (tr->muted) return false;
	*lo = sl;
	*ro = sr;
	return true;
}

/* ------------------------------------------------------------------ */
/* Block rendering: six tracks, MLR_BLOCK_FRAMES output frames at once */
/* ------------------------------------------------------------------ */

/* mlr_play_mix_dual() is still called once per output sample. When the
 * block buffer runs out it renders the next MLR_BLOCK_FRAMES frames of
 * every track (the block kernel for a steady track, mix_track_frame() frame
 * by frame for one in a transition) and then hands them out one per call.
 * Output timing doesn't move: frame j of a block is the sample of call j.
 * What moves is when the engine sees a change: a grid press, a CV or core 1
 * (a seek handoff, a refill) lands on the next block, up to
 * MLR_BLOCK_FRAMES - 1 samples later than before. The overdub track is the
 * exception: it stays per sample, at output time, so its input
 * (mlr_od_input) lines up with what plays exactly as before. */
static int32_t blk_mix[2][MLR_BLOCK_FRAMES];
static uint8_t blk_pos = MLR_BLOCK_FRAMES;  /* next frame to hand out */
static int8_t  blk_live = -1;               /* track mixed per sample (overdub) */
/* Kernel state and read buffers of the track being rendered: static, not on
 * the stack (core 0's stack also holds the card object and its deferred
 * I/O queues; the mixer runs on core 0 only and never re-enters). */
static mb_track_t blk_k;
static int32_t    blk_tmp[2][MLR_BLOCK_FRAMES];

/* Kernel balance hook: mlr.c's pan glide step (pan_update_gains on the new
 * position, which also takes the CV offset, the A+B rule and the stereo
 * balance law). */
static void __not_in_flash_func(blk_pan_update)(void *ctx, int32_t pan_pos, uint16_t *gl, uint16_t *gr)
{
	mlr_track_t *tr = (mlr_track_t *)ctx;
	tr->pan_pos = pan_pos;
	pan_update_gains(tr);
	*gl = tr->pan_gl;
	*gr = tr->pan_gr;
}

/* Route n frames of a track (inL, and inR for a stereo track) into the
 * mix. Playing modes (mlr_pan_enabled): the 3-pole ladder low-pass (Moog
 * style: tanh input stage, three TPT one-pole stages, the cutoff gliding
 * one key per 50 ms; open = exact passthrough) per channel, then the
 * equal-power pan, or a stereo track's balance, slewed ~20 ms end to end so
 * moves don't click: mix_block.c's mb_route, bit for bit the per-sample
 * engine. Off: hard to the track's recorded channel (a stereo track L to
 * Out 1 and R to Out 2), unfiltered. */
static void __attribute__((noinline)) __not_in_flash_func(route_frames)(mlr_track_t *tr,
	const int32_t *inL, const int32_t *inR, int32_t *mixL, int32_t *mixR, uint32_t n)
{
	if (!mlr_pan_enabled) {
		if (tr->channels > 1u) {
			for (uint32_t i = 0; i < n; i++) { mixL[i] += inL[i]; mixR[i] += inR[i]; }
			return;
		}
		uint8_t ch = tr->recorded_channel;
		if (ch != MLR_CH_B)
			for (uint32_t i = 0; i < n; i++) mixL[i] += inL[i];
		if (ch == MLR_CH_B || ch == MLR_CH_AB)
			for (uint32_t i = 0; i < n; i++) mixR[i] += inL[i];
		return;
	}
#ifdef MLR_PERF_DETAIL
	uint32_t perf_f0 = systick_hw->cvr;
#endif
	mb_track_t *k = &blk_k;
	k->stereo = tr->channels > 1u;
	k->lpf_g = tr->lpf_g;
	k->lpf_g3 = tr->lpf_g3;
	k->lpf_r = tr->lpf_r;
	k->lpf_g3r = tr->lpf_g3r;
	for (int i = 0; i < 4; i++) {
		k->lpf_c[i] = tr->lpf_c[i];
		k->lpf_s[0][i] = tr->lpf_s[0][i];
		k->lpf_s[1][i] = tr->lpf_s[1][i];
	}
	uint32_t lpf_pos = tr->lpf_pos;
	k->lpf_pos = lpf_pos;
	k->lpf_target = tr->lpf_target;
	k->lpf_step = tr->lpf_step;
	k->pan_gl = tr->pan_gl;
	k->pan_gr = tr->pan_gr;
	k->pan_gl_cur = tr->pan_gl_cur;
	k->pan_gr_cur = tr->pan_gr_cur;
	k->pan_pos = tr->pan_pos;
	k->pan_target = tr->pan * (1 << 20);
	k->pan_step = (int32_t)((1u << 20) / MLR_PAN_GLIDE_SAMPLES);
	k->pan_update = blk_pan_update;
	k->pan_ctx = tr;
	mb_route(k, inL, inR, mixL, mixR, n);
	for (int i = 0; i < 4; i++) {
		tr->lpf_s[0][i] = k->lpf_s[0][i];
		tr->lpf_s[1][i] = k->lpf_s[1][i];
	}
	if (k->lpf_pos != lpf_pos) {
		tr->lpf_pos = k->lpf_pos;
		tr->lpf_g = k->lpf_g;
		tr->lpf_g3 = k->lpf_g3;
		tr->lpf_r = k->lpf_r;
		tr->lpf_g3r = k->lpf_g3r;
		for (int i = 0; i < 4; i++) tr->lpf_c[i] = k->lpf_c[i];
	}
	tr->pan_pos = k->pan_pos;  /* the hook keeps it too; this covers no glide */
	tr->pan_gl = k->pan_gl;
	tr->pan_gr = k->pan_gr;
	tr->pan_gl_cur = k->pan_gl_cur;
	tr->pan_gr_cur = k->pan_gr_cur;
#ifdef MLR_PERF_DETAIL
	perf_filt_cyc += perf_cycles_since(perf_f0);
#endif
}

/* A whole block of a steady track through the kernel: playing, no fade,
 * crossfade or handoff, no wrap and no wrap-preview start inside the block,
 * and the ring holds every source frame the block needs. Same output and
 * end state as MLR_BLOCK_FRAMES calls of mix_track_frame() (bit-exact).
 * False: nothing done. */
static bool __not_in_flash_func(mix_track_block_kernel)(int t, mlr_track_t *tr, uint8_t flags,
	uint32_t wrap_start, uint32_t wrap_end, int32_t *mixL, int32_t *mixR)
{
	if ((flags & (uint8_t)~MLR_TRANS_WRAP) != 0 || !tr->playing || tr->stop_pending)
		return false;
	uint32_t speed = tr->speed_frac;
	uint32_t total = ((uint32_t)tr->speed_accum + MLR_BLOCK_FRAMES * speed) >> 8;
	uint32_t p = tr->playhead, wrap_k;
	if (tr->reverse) {
		if (p < wrap_start) return false;
		wrap_k = p - wrap_start + 1u;
		if ((flags & MLR_TRANS_WRAP) && p <= tr->wrap_preview_arm_playhead + total) return false;
	} else {
		if (p < wrap_start || p >= wrap_end) return false;
		wrap_k = wrap_end - p;
		if ((flags & MLR_TRANS_WRAP) && p + total >= tr->wrap_preview_arm_playhead) return false;
	}
	/* nor within reach of wrap_fade_check (frame by frame from there) */
	if (total + (((uint32_t)(MLR_FADE_SAMPLES + 1) * speed) >> 8) + 1u >= wrap_k) return false;
	uint32_t r0 = tr->pcm.r;
	uint32_t avail = tr->pcm.w - r0;
	if (total >= avail) return false;
	PERF_NOTE_PCM_AVAIL(t, avail);

	mb_track_t *k = &blk_k;
	uint32_t size = ring_size(tr);
	k->pbuf = tr->pcm.buf;  /* read forward: core 1 fills the ring in play order either way */
	k->size = size;
	k->pos = r0 % size;
	k->acc = tr->speed_accum;
	k->speed = (uint16_t)speed;
	k->stereo = tr->channels > 1u;
	k->x0[0] = tr->last_pcm[0];
	k->x0[1] = tr->last_pcm[1];
	k->vol = tr->volume_frac;
	k->vol_target = tr->volume_target;

	/* The checks above are mb_render()'s, so one read covers the block;
	 * mb_read + route_frames here instead keep its 256-byte buffer off the
	 * stack. Muted: the ring and the volume glide move, nothing is routed. */
	mb_read_info_t info;
	mb_read(k, blk_tmp[0], blk_tmp[1], MLR_BLOCK_FRAMES, avail, wrap_k, &info);
	uint32_t consumed = info.consumed;
	tr->pcm.r = r0 + consumed;
	tr->speed_accum = k->acc;
	tr->last_pcm[0] = k->x0[0];
	tr->last_pcm[1] = k->x0[1];
	tr->volume_frac = k->vol;
	if (tr->reverse) tr->playhead = p - consumed;
	else             tr->playhead = p + consumed;
	if (!tr->muted)
		route_frames(tr, blk_tmp[0], blk_tmp[1], mixL, mixR, MLR_BLOCK_FRAMES);
	return true;
}

/* Render the next block of every track but the overdub one into blk_mix. */
static void __not_in_flash_func(render_block)(void)
{
	int32_t *mixL = blk_mix[0], *mixR = blk_mix[1];
	memset(blk_mix, 0, sizeof(blk_mix));
	ring_rebase_tracks();
	int live = (mlr_od_state != MLR_OD_IDLE) ? mlr_od_track : -1;
	blk_live = (int8_t)live;

	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		if (t == live) continue;
		mlr_track_t *tr = &mlr_tracks[t];
		if (!tr->has_content) continue;
		uint8_t flags = tr->transition_flags;
		if (flags & MLR_TRANS_HANDOFF) {
			check_seek_handoff(tr);
			flags = tr->transition_flags;
		}
		if (!tr->playing && !tr->stop_pending) continue;
		if ((tr->fill_seek_pending || tr->seek_serving) && !tr->stop_pending &&
		    !(tr->fade_out_active && tr->fade_out_count == 0)) {
			seek_wait_check(t, tr);
			flags = tr->transition_flags;
		}
		uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
		uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;
		if (mix_track_block_kernel(t, tr, flags, wrap_start, wrap_end, mixL, mixR))
			continue;
		/* Frame by frame, then the frames through the filter and balance
		 * in one go (frames with nothing to route are silent). */
		bool any = false;
		for (uint32_t j = 0; j < MLR_BLOCK_FRAMES; j++) {
			wrap_fade_check(tr, wrap_start, wrap_end);
			any |= mix_track_frame(t, -1, &blk_tmp[0][j], &blk_tmp[1][j]);
		}
		if (any)
			route_frames(tr, blk_tmp[0], blk_tmp[1], mixL, mixR, MLR_BLOCK_FRAMES);
	}
}

/* One output frame: the next frame of the block, plus the overdub track. */
static int32_t __not_in_flash_func(mlr_play_mix_dual_sum)(int32_t *out_right)
{
	uint32_t j = blk_pos;
	if (j >= MLR_BLOCK_FRAMES) {
		render_block();
		j = 0;
	}
	blk_pos = (uint8_t)(j + 1u);
	int32_t mixL = blk_mix[0][j], mixR = blk_mix[1][j];
	int live = blk_live;
	if (live >= 0) {
		int32_t l, r;
		if (mix_track_frame(live, mlr_od_track, &l, &r))
			route_frames(&mlr_tracks[live], &l, &r, &mixL, &mixR, 1);
	}
	*out_right = mixR;
	return mixL;
}

int16_t __not_in_flash_func(mlr_play_mix_dual)(int16_t *out_right)
{
	int32_t mixR;
#ifdef MLR_PERF_DETAIL
	uint32_t perf_m0 = mlr_perf_cycles_now(), perf_steal0 = mlr_perf_isr_steal;
	perf_filt_cyc = 0;
#endif
	int32_t mixL = mlr_play_mix_dual_sum(&mixR);
#ifdef MLR_PERF_DETAIL
	{
		uint32_t m = perf_cycles_since(perf_m0) - (mlr_perf_isr_steal - perf_steal0);
		if (m > mlr_perf_mix_cyc_max) mlr_perf_mix_cyc_max = m;
		mlr_perf_mix_cyc_sum += m >> 4;
		if (perf_filt_cyc > mlr_perf_filt_cyc_max) mlr_perf_filt_cyc_max = perf_filt_cyc;
		mlr_perf_filt_cyc_sum += perf_filt_cyc >> 4;
	}
#endif

	/* Three-stage cascaded soft clip applied at 16-bit scale before the
	 * final >>4 to 12-bit DAC range. Knees are the 12-bit master knees
	 * (1638/1945/2007 ≈ 80%/95%/98% of full scale) scaled by 16 so the
	 * curve shape lands at the same proportional output positions after
	 * the shift. This replaces what used to be a hard int16 clip and
	 * keeps multi-track summing overshoots out of the brick wall. */
	#define MLR_MIX_KNEE_1_16  26208   /* 1638 << 4 */
	#define MLR_MIX_KNEE_2_16  31120   /* 1945 << 4 */
	#define MLR_MIX_KNEE_3_16  32112   /* 2007 << 4 */

	if (mixL >  MLR_MIX_KNEE_1_16) mixL =  MLR_MIX_KNEE_1_16 + ((mixL - MLR_MIX_KNEE_1_16) >> 1);
	if (mixL < -MLR_MIX_KNEE_1_16) mixL = -MLR_MIX_KNEE_1_16 + ((mixL + MLR_MIX_KNEE_1_16) >> 1);
	if (mixL >  MLR_MIX_KNEE_2_16) mixL =  MLR_MIX_KNEE_2_16 + ((mixL - MLR_MIX_KNEE_2_16) >> 1);
	if (mixL < -MLR_MIX_KNEE_2_16) mixL = -MLR_MIX_KNEE_2_16 + ((mixL + MLR_MIX_KNEE_2_16) >> 1);
	if (mixL >  MLR_MIX_KNEE_3_16) mixL =  MLR_MIX_KNEE_3_16 + ((mixL - MLR_MIX_KNEE_3_16) >> 1);
	if (mixL < -MLR_MIX_KNEE_3_16) mixL = -MLR_MIX_KNEE_3_16 + ((mixL + MLR_MIX_KNEE_3_16) >> 1);
	if (mixL >  32767) mixL =  32767;
	if (mixL < -32768) mixL = -32768;

	if (mixR >  MLR_MIX_KNEE_1_16) mixR =  MLR_MIX_KNEE_1_16 + ((mixR - MLR_MIX_KNEE_1_16) >> 1);
	if (mixR < -MLR_MIX_KNEE_1_16) mixR = -MLR_MIX_KNEE_1_16 + ((mixR + MLR_MIX_KNEE_1_16) >> 1);
	if (mixR >  MLR_MIX_KNEE_2_16) mixR =  MLR_MIX_KNEE_2_16 + ((mixR - MLR_MIX_KNEE_2_16) >> 1);
	if (mixR < -MLR_MIX_KNEE_2_16) mixR = -MLR_MIX_KNEE_2_16 + ((mixR + MLR_MIX_KNEE_2_16) >> 1);
	if (mixR >  MLR_MIX_KNEE_3_16) mixR =  MLR_MIX_KNEE_3_16 + ((mixR - MLR_MIX_KNEE_3_16) >> 1);
	if (mixR < -MLR_MIX_KNEE_3_16) mixR = -MLR_MIX_KNEE_3_16 + ((mixR + MLR_MIX_KNEE_3_16) >> 1);
	if (mixR >  32767) mixR =  32767;
	if (mixR < -32768) mixR = -32768;

	*out_right = (int16_t)(mixR >> 4);
	return (int16_t)(mixL >> 4);
}

/* ------------------------------------------------------------------ */
/* Seeking                                                            */
/* ------------------------------------------------------------------ */

void __not_in_flash_func(mlr_cut)(int track, int column)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->has_content) return;

	uint32_t target;
	/* the direction playback will have once a change still pending lands */
	if (mlr_get_reverse(track)) {
		/* In reverse, land at the *end* of the tapped column's range so
		 * playback going backwards stays inside the visually-pressed cell
		 * for that column's duration before crossing into the previous
		 * column. Without this, the playhead lands at the column's first
		 * sample and immediately steps into the column to its left. */
		uint32_t next = (uint32_t)(column + 1) * tr->length_samples / MLR_GRID_COLS;
		target = (next > 0) ? next - 1 : 0;
	} else {
		target = (uint32_t)column * tr->length_samples / MLR_GRID_COLS;
	}
	if (target >= tr->length_samples) target = tr->length_samples - 1;

	/* signal core 1 to refill from this position */
	bool start_pending = !tr->playing || tr->stop_pending;
	trigger_track_fade_and_seek(tr, target, start_pending);
}

void __not_in_flash_func(mlr_cut_sample)(int track, uint32_t sample_pos)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->has_content) return;

	if (sample_pos >= tr->length_samples)
		sample_pos = tr->length_samples - 1;

	bool start_pending = !tr->playing || tr->stop_pending;
	trigger_track_fade_and_seek(tr, sample_pos, start_pending);
}

void __not_in_flash_func(mlr_stop_track)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->playing || tr->stop_pending) return;
	/* already silent, waiting for a cut's handoff: stays so, and stops
	 * with it (check_seek_handoff) */
	bool waiting = tr->fade_out_active && tr->fade_out_count == 0 &&
	               (tr->fill_seek_pending || tr->seek_serving || tr->seek_handoff_pending);
	tr->fade_out_active = true;
	if (!waiting) tr->fade_out_count = MLR_FADE_SAMPLES;
	tr->stop_pending = true;
	transition_update_track_state(tr);
}

/* ------------------------------------------------------------------ */
/* Loop-a-section                                                     */
/* ------------------------------------------------------------------ */

/* Restore a saved loop on a stopped track without starting it (mlr_set_loop
 * starts a stopped track, which is right for a grid press but not for boot or
 * a sample-manager rescan). The next cut/play seeks inside the loop. */
static void MLR_COLD_FUNC restore_loop_stopped(int track, int col_start, int col_end)
{
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->has_content || tr->length_samples == 0 || tr->playing) {
		if (tr->playing) mlr_set_loop(track, col_start, col_end);
		return;
	}
	if (col_start > col_end) { int tmp = col_start; col_start = col_end; col_end = tmp; }
	if (col_start == col_end) return;
	uint32_t start_s = (uint32_t)col_start * tr->length_samples / MLR_GRID_COLS;
	uint32_t end_s   = (uint32_t)(col_end + 1) * tr->length_samples / MLR_GRID_COLS;
	if (end_s > tr->length_samples) end_s = tr->length_samples;
	if (start_s >= end_s) return;
	tr->loop_start_sample = start_s;
	tr->loop_end_sample   = end_s;
	tr->loop_col_start    = col_start;
	tr->loop_col_end      = col_end;
	tr->loop_active       = true;
}

void __not_in_flash_func(mlr_set_loop)(int track, int col_start, int col_end)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->has_content || tr->length_samples == 0) return;

	/* ensure col_start <= col_end */
	if (col_start > col_end) { int tmp = col_start; col_start = col_end; col_end = tmp; }
	if (col_start == col_end) return;  /* need at least 2 different columns */

	uint32_t start_s = (uint32_t)col_start * tr->length_samples / MLR_GRID_COLS;
	uint32_t end_s   = (uint32_t)(col_end + 1) * tr->length_samples / MLR_GRID_COLS;
	if (end_s > tr->length_samples) end_s = tr->length_samples;
	if (start_s >= end_s) return;

	tr->loop_start_sample = start_s;
	tr->loop_end_sample   = end_s;
	tr->loop_col_start    = col_start;
	tr->loop_col_end      = col_end;
	__dmb();
	tr->loop_active       = true;

	/* ALWAYS seek core 1 fill to new playhead bounds */
	uint32_t next_playhead = tr->playhead;
	if (next_playhead < start_s || next_playhead >= end_s) {
		next_playhead = start_s;
	}
	bool start_pending = !tr->playing || tr->stop_pending;
	trigger_track_fade_and_seek(tr, next_playhead, start_pending);
}

void __not_in_flash_func(mlr_clear_loop)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->loop_active) return;

	tr->loop_active = false;

	/* Seek core 1 only while active playback needs fresh non-loop samples.
	 * If a stop fade is already pending, clearing the loop must not queue a
	 * seek handoff that can keep the playhead alive after the stop. */
	if (tr->playing && !tr->stop_pending) {
		bool start_pending = !tr->playing || tr->stop_pending;
		trigger_track_fade_and_seek(tr, tr->playhead, start_pending);
	}
}

void __not_in_flash_func(mlr_set_speed)(int track, int speed_shift)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	if (speed_shift < -3) speed_shift = -3;
	if (speed_shift >  3) speed_shift =  3;
	mlr_track_t *tr = &mlr_tracks[track];
	tr->speed_shift = (int8_t)speed_shift;
	tr->speed_frac  = speed_shift_to_frac((int8_t)speed_shift);
	tr->speed_accum = 0;
	tr->fade_out_active = true;
	tr->fade_out_count = MLR_FADE_SAMPLES;
	/* speed change invalidates the cached wrap-preview arm position */
	tr->wrap_preview_ready = false;
	transition_update_track_state(tr);
}

void __not_in_flash_func(mlr_set_speed_frac)(int track, uint16_t speed_frac)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	if (speed_frac < 64) speed_frac = 64;
	if (speed_frac > 1024) speed_frac = 1024;

	mlr_track_t *tr = &mlr_tracks[track];
	tr->speed_frac  = speed_frac;
	tr->speed_accum = 0;
	tr->fade_out_active = true;
	tr->fade_out_count = MLR_FADE_SAMPLES;
	/* speed change invalidates the cached wrap-preview arm position */
	tr->wrap_preview_ready = false;
	transition_update_track_state(tr);
}

void __not_in_flash_func(mlr_set_speed_frac_nondeclick)(int track, uint16_t speed_frac)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	if (speed_frac < 64) speed_frac = 64;
	if (speed_frac > 1024) speed_frac = 1024;

	mlr_track_t *tr = &mlr_tracks[track];
	if (tr->speed_frac == speed_frac) return;
	tr->speed_frac = speed_frac;
	/* speed change invalidates the cached wrap-preview arm position */
	tr->wrap_preview_ready = false;
	transition_update_track_state(tr);
}

void __not_in_flash_func(mlr_set_reverse)(int track, bool reverse)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (od_hold(track)) return;  /* overdub pass: ignored, or commits during the finish */
	mlr_track_t *tr = &mlr_tracks[track];
	/* no change from where it is heading (a change still pending counts:
	 * flipping back before it lands re-seeks in the old direction) */
	if (mlr_get_reverse(track) == reverse) return;
	PERF_NOTE_REVERSE_TOGGLE(track);

	if (!tr->playing && !tr->stop_pending) {
		if ((tr->fill_seek_pending && tr->seek_start_pending) || tr->seek_serving ||
		    (tr->seek_handoff_pending && tr->seek_handoff_start_pending)) {
			/* A cut is starting the track and core 1 hasn't primed it yet
			 * (or its handoff isn't taken): it starts in the new direction,
			 * at the cut's place, as a new start seek (one being served is
			 * not handed over). Cleared, the start was lost. */
			tr->seek_reverse_target = reverse;
			tr->seek_reverse_pending = true;
			tr->seek_handoff_pending = false;
			tr->seek_handoff_reverse_pending = false;
			tr->seek_start_pending = true;
			__dmb();
			tr->fill_seek_pending = true;
			transition_update_track_state(tr);
			return;
		}
		tr->reverse = reverse;
		tr->seek_reverse_pending = false;
		tr->seek_handoff_reverse_pending = false;
		tr->seek_handoff_pending = false;
		tr->seek_target_live = false;
		tr->seek_xfade_active = false;
		tr->fill_seek_pending = false;
		tr->wrap_preview_ready = false;
		transition_update_track_state(tr);
		return;
	}

	/* Re-seek core 1 fill in the new direction, from where playback will
	 * be: a cut (loop) still pending keeps its place; one handed over but
	 * not taken yet is dropped for this seek, at its place; during a
	 * crossfade the place is set where it hands over (core 1 waits for its
	 * end): the old place's playhead, as before, jumped back there. */
	tr->seek_reverse_target = reverse;
	tr->seek_reverse_pending = true;
	if (!tr->fill_seek_pending && !tr->seek_serving) {
		if (tr->seek_xfade_active) {
			tr->seek_target_live = true;
		} else if (tr->seek_handoff_pending && !tr->seek_handoff_start_pending) {
			tr->seek_handoff_pending = false;
			tr->seek_handoff_reverse_pending = false;
			tr->seek_target_sample = tr->seek_handoff_playhead;
		} else {
			tr->seek_target_sample = tr->playhead;
		}
	}
	__dmb();
	tr->fill_seek_pending = true;
	transition_update_track_state(tr);
}

/* The direction the track plays in once a pending change has landed. */
bool __not_in_flash_func(mlr_get_reverse)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return false;
	const mlr_track_t *tr = &mlr_tracks[track];
	if (tr->seek_reverse_pending) return tr->seek_reverse_target;
	if (tr->seek_handoff_reverse_pending) return tr->seek_handoff_reverse_target;
	return tr->reverse;
}

void __not_in_flash_func(mlr_set_volume)(int track, int slot)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (slot < 0) slot = 0;
	if (slot >= MLR_NUM_VOL_SLOTS) slot = MLR_NUM_VOL_SLOTS - 1;
	mlr_track_t *tr = &mlr_tracks[track];
	tr->volume_slot = (uint8_t)slot;
	tr->volume_target = volume_slot_to_frac((uint8_t)slot);
	/* If not playing, apply immediately (no audio to slew) */
	if (!tr->playing)
		tr->volume_frac = tr->volume_target;
}

uint16_t __not_in_flash_func(mlr_volume_slot_frac)(int slot)
{
	if (slot < 0) slot = 0;
	return volume_slot_to_frac((uint8_t)slot);
}

/* Knob Main on a held balance key: any level from silent to +3 dB. The
 * nearest slot (halfway in dB between two slots) is what the mixer keys
 * show. */
void __not_in_flash_func(mlr_set_volume_frac)(int track, uint16_t frac)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (frac > MLR_VOL_FRAC_MAX) frac = MLR_VOL_FRAC_MAX;
	mlr_track_t *tr = &mlr_tracks[track];
	tr->volume_slot = frac >= 304u ? 0 : frac >= 181u ? 1 : frac >= 90u ? 2 : frac >= 32u ? 3 : 4;
	tr->volume_target = frac;
	if (!tr->playing)
		tr->volume_frac = tr->volume_target;
}

/* A recall or pattern event for a level between slots (none for a slot's
 * own level: the slot event already says it). */
static inline bool volume_is_fine(const mlr_track_t *tr)
{
	return tr->volume_target != volume_slot_to_frac(tr->volume_slot);
}

void __not_in_flash_func(mlr_get_loop_cols)(int track, int *col_start, int *col_end)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) { *col_start = -1; *col_end = -1; return; }
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->loop_active) { *col_start = -1; *col_end = -1; return; }
	*col_start = tr->loop_col_start;
	*col_end   = tr->loop_col_end;
}

void __not_in_flash_func(mlr_clear_track)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	if (track == mlr_od_track) od_discard_session();  /* nothing of it to keep */
	mlr_track_t *tr = &mlr_tracks[track];
	tr->playing        = false;
	tr->has_content    = false;
	drop_pending_seek(tr);
	tr->length_samples = 0;
	tr->length_bytes   = 0;
	tr->playhead       = 0;
	tr->loop_active    = false;
	tr->fill_code_pos   = 0;
	tr->fill_sample_pos = 0;
	tr->fill_seek_pending = false;
	tr->seek_target_sample = 0;
	tr->seek_reverse_pending = false;
	tr->seek_start_pending = false;
	tr->speed_shift = 0;
	tr->record_speed_shift = 0;
	tr->speed_frac  = 256;
	tr->speed_accum = 0;
	memset(tr->last_pcm, 0, sizeof(tr->last_pcm));
	tr->reverse     = false;
	tr->volume_slot = 1;
	tr->volume_frac = 256;
	tr->volume_target = 256;
	tr->recorded_channel    = 0;
	/* a take still running keeps its frame size (it lands as recorded) */
	tr->channels            = track == rec_track_idx ? rec_channels : 1u;
	tr->pan = -MLR_PAN_STEPS; tr->pan_cv_q8 = 0; tr->pan_keep = false;
	tr->pan_pos = -MLR_PAN_STEPS * (1 << 20);
	tr->lpf_slot = MLR_LPF_DEFAULT; lpf_set_coef(tr, lpf_coef[MLR_LPF_DEFAULT]);
	tr->lpf_pos = tr->lpf_target = (uint32_t)MLR_LPF_DEFAULT << 20;
	tr->pan_gl = tr->pan_gl_cur = 32768u; tr->pan_gr = tr->pan_gr_cur = 0;
	tr->rate_mark           = MLR_RATE_MARK_24K;
	tr->cv1_pitch_enabled   = true;
	tr->channel_user_chosen = false;
	ring_reset(tr);
	fill_rot_reset(tr);

	/* schedule flash erase of header sector */
	clear_pending[track] = true;
	transition_update_track_state(tr);
}

bool __not_in_flash_func(mlr_rewrite_track_header)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return false;
	if (!mlr_tracks[track].has_content || mlr_tracks[track].length_samples == 0) return false;
	if (mlr_rec_track >= 0 || rec_track_idx >= 0) return false;
	hdr_rewrite_pending_mask |= (uint8_t)(1u << track);
	mlr_flushing = true;
	__dmb();
	return true;
}

uint8_t __not_in_flash_func(mlr_copy_track_mask)(int src_track, uint8_t dst_mask)
{
	if (src_track < 0 || src_track >= MLR_NUM_TRACKS || mlr_flash_too_small) return 0;
	if (mlr_rec_track >= 0 || rec_track_idx >= 0 || mlr_flushing || mlr_scene_saving) return 0;
	if (hdr_write_pending || clear_pending_track() >= 0 || scene_save_pending || copy_pending || copy_dst_track >= 0) return 0;

	mlr_track_t *src = &mlr_tracks[src_track];
	if (!src->has_content || src->length_samples == 0 || src->length_bytes == 0) return 0;

	uint8_t accepted = 0;
	for (int dst = 0; dst < MLR_NUM_TRACKS; dst++) {
		if (!(dst_mask & (1u << dst))) continue;
		if (dst == src_track) continue;
		if (mlr_tracks[dst].has_content) continue;
		accepted |= (uint8_t)(1u << dst);
	}
	if (accepted == 0) return 0;

	/* The header every target gets: taken now, so a clear of the source
	 * mid-copy (its audio stays in flash) can't make it a 0-sample track. */
	copy_hdr.magic              = MLR_MAGIC;
	copy_hdr.sample_count       = src->length_samples;
	copy_hdr.audio_bytes        = src->length_bytes;
	copy_hdr.channels           = src->channels;
	copy_hdr.record_speed_shift = src->record_speed_shift;
	copy_hdr.recorded_channel   = mlr_channel_clamp(src->recorded_channel);
	copy_hdr.rate_mark          = src->rate_mark;
	copy_hdr.cv1_pitch_mode     = src->cv1_pitch_enabled ? MLR_CV1_PITCH_ENABLED_MODE : MLR_CV1_PITCH_DISABLED_MODE;

	copy_src_track = src_track;
	copy_dst_mask = accepted;
	copy_dst_track = -1;
	copy_bytes_total = src->length_bytes;
	copy_bytes_done = 0;
	copy_slot = 0xFF;
	copy_pending = true;
	mlr_copying = true;
	mlr_flushing = true;
	return accepted;
}

int __not_in_flash_func(mlr_get_column)(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return 0;
	mlr_track_t *tr = &mlr_tracks[track];
	if (!tr->has_content || tr->length_samples == 0) return 0;
	return (int)((uint32_t)tr->playhead * MLR_GRID_COLS / tr->length_samples);
}

uint32_t __not_in_flash_func(mlr_get_rec_progress)(void)
{
	return rec_samples;
}

int __not_in_flash_func(mlr_get_flush_track)(void)
{
	if (od_flush_track >= 0 && !od_live) return od_flush_track;  /* an overdub's last pass landing */
	if (copy_dst_track >= 0) return copy_dst_track;
	if (hdr_write_pending) return hdr_write_track;
	int ct = clear_pending_track();
	if (ct >= 0) return ct;
	return -1;
}

/* Host tests only: kept in flash. */
void MLR_COLD_FUNC mlr_ring_peek(int track, uint32_t p, int16_t *l, int16_t *r)
{
	const mlr_track_t *tr = &mlr_tracks[track];
	int32_t xl, xr = 0;
	ring_get(tr->pcm.buf, p % ring_size(tr), tr->channels > 1u, &xl, &xr);
	*l = (int16_t)xl;
	*r = (int16_t)xr;
}

uint32_t MLR_COLD_FUNC mlr_ring_size(int track)
{
	return ring_size(&mlr_tracks[track]);
}

bool MLR_COLD_FUNC mlr_track_seek_pending(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return false;
	const mlr_track_t *tr = &mlr_tracks[track];
	return tr->fill_seek_pending || tr->seek_serving || tr->seek_reverse_pending || tr->seek_handoff_pending ||
	       tr->seek_handoff_reverse_pending || tr->seek_xfade_active;
}

bool MLR_COLD_FUNC mlr_track_flash_pending(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return false;
	uint8_t bit = (uint8_t)(1u << track);
	if (clear_pending[track] || (hdr_rewrite_pending_mask & bit)) return true;
	if (hdr_write_pending && hdr_write_track == track) return true;
	if (copy_pending && (copy_src_track == track || copy_dst_track == track || (copy_dst_mask & bit)))
		return true;
	return false;
}

/* ------------------------------------------------------------------ */
/* Event dispatch — execute a pattern/recall event                    */
/* ------------------------------------------------------------------ */

static void __not_in_flash_func(event_exec)(const mlr_event_t *e)
{
	mlr_event_playback_hook(e);
	switch (e->type) {
	case MLR_EVT_CUT:
	case MLR_EVT_GROUP_CUT:
		if (e->track < MLR_NUM_TRACKS && mlr_gate_mode[e->track]) {
			mlr_clear_loop(e->track);
			mlr_cut(e->track, e->param_a);
		} else {
			mlr_choke_group_cut(e->track, e->param_a);
		}
		break;
	case MLR_EVT_STOP:
		if (e->track < MLR_NUM_TRACKS && mlr_gate_mode[e->track])
			mlr_stop_track(e->track);
		else
			mlr_group_stop_track(e->track);
		break;
	case MLR_EVT_START:
		mlr_choke_group_resume(e->track, e->param_a);  /* start without CV cut trigger */
		break;
	case MLR_EVT_CUT_RELEASE:
		break;  /* CV/pulse-only event handled by mlr_event_playback_hook */
	case MLR_EVT_SPEED:
		mlr_set_speed(e->track, e->param_a);
		break;
	case MLR_EVT_GROUP_SPEED:
		/* legacy event — group-broadcast removed; apply to single track. */
		mlr_set_speed(e->track, e->param_a);
		break;
	case MLR_EVT_REVERSE:
		mlr_set_reverse(e->track, e->param_a != 0);
		break;
	case MLR_EVT_GROUP_REVERSE:
		/* legacy event — group-broadcast removed; apply to single track. */
		mlr_set_reverse(e->track, e->param_a != 0);
		break;
	case MLR_EVT_LOOP:
	case MLR_EVT_GROUP_LOOP:
		if (e->track < MLR_NUM_TRACKS && mlr_gate_mode[e->track])
			mlr_set_loop(e->track, e->param_a, e->param_b);
		else
			mlr_choke_group_set_loop(e->track, e->param_a, e->param_b);
		break;
	case MLR_EVT_LOOP_CLR:
		mlr_clear_loop(e->track);
		break;
	case MLR_EVT_VOLUME:
		mlr_set_volume(e->track, e->param_a);
		break;
	case MLR_EVT_VOLUME_FINE:
		mlr_set_volume_frac(e->track, (uint16_t)((uint8_t)e->param_a | ((uint8_t)e->param_b << 8)));
		break;
	case MLR_EVT_GROUP_VOLUME:
		/* legacy event — group-broadcast removed; apply to single track. */
		mlr_set_volume(e->track, e->param_a);
		break;
	case MLR_EVT_PAN:
		mlr_set_pan(e->track, e->param_a);
		break;
	case MLR_EVT_LPF:
		mlr_set_lpf(e->track, e->param_a);
		break;
	case MLR_EVT_CHANNEL:
		if (e->track < MLR_NUM_TRACKS) {
			mlr_set_recorded_channel(e->track, mlr_channel_clamp((uint8_t)e->param_a));
			mlr_tracks[e->track].channel_user_chosen = true;
		}
		break;
	case MLR_EVT_PAT_PLAY:
		if (e->track < MLR_NUM_PATTERNS &&
		    mlr_patterns[e->track].count > 0)
			mlr_pattern_play_start(e->track);
		break;
	case MLR_EVT_PAT_STOP:
		if (e->track < MLR_NUM_PATTERNS)
			mlr_pattern_play_stop(e->track);
		break;
	case MLR_EVT_RECALL:
		if (e->track < MLR_NUM_RECALLS)
			mlr_recall_exec(e->track);
		break;
	case MLR_EVT_RECALL_UNDO:
		mlr_recall_undo();
		break;
	case MLR_EVT_MASTER: {
		if (mlr_master_override) break;  /* suppressed until loop wrap */
		uint16_t raw = ((uint16_t)e->track << 8) | (uint8_t)e->param_a;
		if (raw > 4095) raw = 4095;
		mlr_master_level_raw = raw;
		break;
	}
	default:
		break;
	}
}

/* ------------------------------------------------------------------ */
/* Pattern engine — timed event recorder / looping player             */
/* ------------------------------------------------------------------ */

void __not_in_flash_func(mlr_clock_set_ms)(uint32_t now_ms)
{
	mlr_clock_ms = now_ms;
}

void __not_in_flash_func(mlr_pattern_event)(const mlr_event_t *e)
{
	uint32_t now = 0;
	bool have_now = false;

	/* transition armed patterns to recording on first event */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		if (mlr_patterns[p].state == MLR_PAT_ARMED) {
			if (!have_now) {
				now = mlr_clock_ms;
				have_now = true;
			}
			mlr_patterns[p].rec_start_ms = now;
			mlr_patterns[p].state = MLR_PAT_RECORDING;
		}
	}

	/* feed into all recording patterns */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		if (mlr_patterns[p].state != MLR_PAT_RECORDING) continue;
		if (mlr_patterns[p].count >= MLR_PATTERN_MAX_EVENTS) continue;

		mlr_pattern_t *pat = &mlr_patterns[p];
		if (!have_now) {
			now = mlr_clock_ms;
			have_now = true;
		}
		uint16_t idx = pat->count;
		pat->events[idx] = *e;
		pat->events[idx].timestamp_ms = now - pat->rec_start_ms;
		pat->count = idx + 1;
	}
}

void __not_in_flash_func(mlr_pattern_arm)(int pat)
{
	if (pat < 0 || pat >= MLR_NUM_PATTERNS) return;
	/* disarm any other armed pattern */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		if (p != pat && mlr_patterns[p].state == MLR_PAT_ARMED)
			mlr_patterns[p].state = MLR_PAT_IDLE;
	}
	mlr_pattern_t *p = &mlr_patterns[pat];
	p->count = 0;
	p->play_idx = 0;
	p->loop_len_ms = 0;
	p->state = MLR_PAT_ARMED;
}

void __not_in_flash_func(mlr_pattern_rec_start)(int pat)
{
	if (pat < 0 || pat >= MLR_NUM_PATTERNS) return;
	mlr_pattern_t *p = &mlr_patterns[pat];
	p->count = 0;
	p->play_idx = 0;
	p->loop_len_ms = 0;
	p->rec_start_ms = mlr_clock_ms;
	p->state = MLR_PAT_RECORDING;
}

void __not_in_flash_func(mlr_pattern_rec_stop)(int pat)
{
	if (pat < 0 || pat >= MLR_NUM_PATTERNS) return;
	mlr_pattern_t *p = &mlr_patterns[pat];
	if (p->state != MLR_PAT_RECORDING && p->state != MLR_PAT_ARMED) return;

	if (p->state == MLR_PAT_ARMED) {
		/* was armed but never started — go back to idle */
		p->state = MLR_PAT_IDLE;
		return;
	}

	uint32_t now = mlr_clock_ms;
	p->loop_len_ms = now - p->rec_start_ms;
	if (p->loop_len_ms < 10) p->loop_len_ms = 10;  /* minimum loop length */
	uint32_t bpm = mlr_pattern_sync_bpm;
	if (bpm) {
		/* sync: the nearest whole number of beats, at least one */
		uint32_t beats = (p->loop_len_ms * bpm + 30000u) / 60000u;
		if (beats < 1) beats = 1;
		p->loop_len_ms = (beats * 60000u + bpm / 2u) / bpm;
		/* rounded down: events after the new end fire just before the
		 * wrap (on the beat), not never */
		for (int i = 0; i < p->count; i++)
			if (p->events[i].timestamp_ms >= p->loop_len_ms)
				p->events[i].timestamp_ms = p->loop_len_ms - 1u;
	}

	if (p->count == 0) {
		p->state = MLR_PAT_IDLE;
	} else {
		p->state = MLR_PAT_STOPPED;
	}
}

void __not_in_flash_func(mlr_pattern_play_start)(int pat)
{
	if (pat < 0 || pat >= MLR_NUM_PATTERNS) return;
	mlr_pattern_t *p = &mlr_patterns[pat];
	if (p->count == 0) return;

	p->play_idx = 0;
	p->play_start_ms = mlr_clock_ms;
	p->state = MLR_PAT_PLAYING;
}

void __not_in_flash_func(mlr_pattern_play_stop)(int pat)
{
	if (pat < 0 || pat >= MLR_NUM_PATTERNS) return;
	mlr_pattern_t *p = &mlr_patterns[pat];
	if (p->state == MLR_PAT_PLAYING) {
		p->state = MLR_PAT_STOPPED;
	}
}

void __not_in_flash_func(mlr_pattern_clear)(int pat)
{
	if (pat < 0 || pat >= MLR_NUM_PATTERNS) return;
	mlr_pattern_t *p = &mlr_patterns[pat];
	p->state = MLR_PAT_IDLE;
	p->count = 0;
	p->play_idx = 0;
	p->loop_len_ms = 0;
}

void __not_in_flash_func(mlr_pattern_tick)(uint32_t now_ms)
{
	enum { PATTERN_EVENTS_PER_TICK = 1 };
	static uint8_t start_pat;
	uint8_t events_left = PATTERN_EVENTS_PER_TICK;

	for (int i = 0; i < MLR_NUM_PATTERNS && events_left > 0; i++) {
		int p = start_pat + i;
		if (p >= MLR_NUM_PATTERNS) p -= MLR_NUM_PATTERNS;
		mlr_pattern_t *pat = &mlr_patterns[p];
		if (pat->state != MLR_PAT_PLAYING) continue;
		if (pat->count == 0) continue;

		uint32_t elapsed = now_ms - pat->play_start_ms;

		/* check for loop wrap */
		if (elapsed >= pat->loop_len_ms) {
			/* wrap: restart from beginning */
			pat->play_start_ms = now_ms;
			pat->play_idx = 0;
			elapsed = 0;
			mlr_master_override = false;  /* allow pattern master events again */
		}

		/* Fire at most one event per pattern scan to bound same-sample bursts. */
		if (pat->play_idx < pat->count &&
		    pat->events[pat->play_idx].timestamp_ms <= elapsed) {
			mlr_event_playback_source = MLR_PLAYBACK_SOURCE_PATTERN;
			event_exec(&pat->events[pat->play_idx]);
			mlr_event_playback_source = MLR_PLAYBACK_SOURCE_NONE;
			pat->play_idx++;
			pat->event_flash = 1;  /* flash for 1 LED update (~50ms) */
			events_left--;
		}
	}

	start_pat++;
	if (start_pat >= MLR_NUM_PATTERNS)
		start_pat = 0;
}

/* ------------------------------------------------------------------ */
/* Recall engine — instant snapshot replay                            */
/* ------------------------------------------------------------------ */

/* Undo buffer — stores pre-recall state */
static mlr_recall_t recall_undo;
static const mlr_event_t *recall_apply_events;
static uint16_t recall_apply_count;
static uint16_t recall_apply_idx;
static int8_t recall_apply_active_after;
static bool recall_apply_record;
static bool recall_apply_clear_undo;
static bool recall_snapshot_pending;
static uint8_t recall_snapshot_phase;
static uint8_t recall_snapshot_track;
static uint8_t recall_snapshot_track_step;
static uint8_t recall_snapshot_pattern;
static int8_t recall_snapshot_slot;
static bool recall_snapshot_record;
static uint8_t recall_match_cut_mask;
static int8_t recall_match_cut_col[MLR_NUM_TRACKS];

static void __not_in_flash_func(recall_apply_start)(const mlr_event_t *events,
	uint16_t count, int active_after, bool record_events, bool clear_undo)
{
	if (!events || count == 0) return;
	if (recall_apply_events) return;

	recall_apply_events = events;
	recall_apply_count = count;
	recall_apply_idx = 0;
	recall_apply_active_after = (int8_t)active_after;
	recall_apply_record = record_events;
	recall_apply_clear_undo = clear_undo;
}

static void __not_in_flash_func(recall_snapshot_before_apply_start)(int slot, bool record_events)
{
	if (slot < 0 || slot >= MLR_NUM_RECALLS) return;
	if (recall_apply_events || recall_snapshot_pending) return;

	recall_undo.count = 0;
	recall_undo.recording = false;
	recall_undo.has_data = false;
	recall_snapshot_phase = 0;
	recall_snapshot_track = 0;
	recall_snapshot_track_step = 0;
	recall_snapshot_pattern = 0;
	recall_snapshot_slot = (int8_t)slot;
	recall_snapshot_record = record_events;
	recall_match_cut_mask = 0;
	recall_snapshot_pending = true;
}

static bool __not_in_flash_func(recall_snapshot_add)(uint8_t type, uint8_t track, int8_t a, int8_t b)
{
	if (recall_undo.count >= MLR_PATTERN_MAX_EVENTS) return false;
	mlr_event_t *e = &recall_undo.events[recall_undo.count++];
	e->timestamp_ms = 0;
	e->type = type;
	e->track = track;
	e->param_a = a;
	e->param_b = b;
	return true;
}

void __not_in_flash_func(mlr_recall_event)(const mlr_event_t *e)
{
	if (!e) return;
	if (e->type == MLR_EVT_RECALL || e->type == MLR_EVT_RECALL_UNDO) return;

	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		mlr_recall_t *rec = &mlr_recalls[r];
		if (!rec->recording) continue;
		if (rec->count >= MLR_PATTERN_MAX_EVENTS) continue;

		uint16_t idx = rec->count;
		rec->events[idx] = *e;
		rec->events[idx].timestamp_ms = 0;
		rec->count = idx + 1;
	}
}

/** Fill a recall struct with a snapshot of current state. */
static void snapshot_into(mlr_recall_t *r)
{
	r->count = 0;

	/* master volume */
	if (r->count < MLR_PATTERN_MAX_EVENTS) {
		uint16_t raw = mlr_master_level_raw;
		if (raw > 4095) raw = 4095;
		r->events[r->count].type = MLR_EVT_MASTER;
		r->events[r->count].track = (uint8_t)(raw >> 8);
		r->events[r->count].param_a = (int8_t)(raw & 0xFF);
		r->events[r->count].param_b = 0;
		r->events[r->count].timestamp_ms = 0;
		r->count++;
	}

	/* capture current state of all tracks */
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		mlr_track_t *tr = &mlr_tracks[t];
		if (r->count >= MLR_PATTERN_MAX_EVENTS) break;

		/* speed */
		r->events[r->count].type = MLR_EVT_SPEED;
		r->events[r->count].track = (uint8_t)t;
		r->events[r->count].param_a = tr->speed_shift;
		r->events[r->count].param_b = 0;
		r->events[r->count].timestamp_ms = 0;
		r->count++;

		/* reverse */
		if (r->count < MLR_PATTERN_MAX_EVENTS) {
			r->events[r->count].type = MLR_EVT_REVERSE;
			r->events[r->count].track = (uint8_t)t;
			r->events[r->count].param_a = tr->reverse ? 1 : 0;
			r->events[r->count].param_b = 0;
			r->events[r->count].timestamp_ms = 0;
			r->count++;
		}

		/* volume */
		if (r->count < MLR_PATTERN_MAX_EVENTS) {
			r->events[r->count].type = MLR_EVT_VOLUME;
			r->events[r->count].track = (uint8_t)t;
			r->events[r->count].param_a = (int8_t)tr->volume_slot;
			r->events[r->count].param_b = 0;
			r->events[r->count].timestamp_ms = 0;
			r->count++;
		}
		if (volume_is_fine(tr) && r->count < MLR_PATTERN_MAX_EVENTS) {
			r->events[r->count].type = MLR_EVT_VOLUME_FINE;
			r->events[r->count].track = (uint8_t)t;
			r->events[r->count].param_a = (int8_t)(tr->volume_target & 0xFFu);
			r->events[r->count].param_b = (int8_t)(tr->volume_target >> 8);
			r->events[r->count].timestamp_ms = 0;
			r->count++;
		}

		/* loop (or clear loop) */
		if (r->count < MLR_PATTERN_MAX_EVENTS) {
			if (tr->loop_active) {
				r->events[r->count].type = MLR_EVT_LOOP;
				r->events[r->count].track = (uint8_t)t;
				r->events[r->count].param_a = (int8_t)tr->loop_col_start;
				r->events[r->count].param_b = (int8_t)tr->loop_col_end;
			} else {
				r->events[r->count].type = MLR_EVT_LOOP_CLR;
				r->events[r->count].track = (uint8_t)t;
				r->events[r->count].param_a = 0;
				r->events[r->count].param_b = 0;
			}
			r->events[r->count].timestamp_ms = 0;
			r->count++;
		}

		/* playing/stopped: cut to current position or stop */
		if (r->count < MLR_PATTERN_MAX_EVENTS && tr->has_content) {
			if (tr->playing) {
				int col = (int)((uint32_t)tr->playhead * MLR_GRID_COLS / tr->length_samples);
				r->events[r->count].type = MLR_EVT_CUT;
				r->events[r->count].track = (uint8_t)t;
				r->events[r->count].param_a = (int8_t)col;
				r->events[r->count].param_b = 0;
			} else {
				r->events[r->count].type = MLR_EVT_STOP;
				r->events[r->count].track = (uint8_t)t;
				r->events[r->count].param_a = 0;
				r->events[r->count].param_b = 0;
			}
			r->events[r->count].timestamp_ms = 0;
			r->count++;
		}
	}

	/* capture motion record lane (pattern) play state */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		if (r->count >= MLR_PATTERN_MAX_EVENTS) break;
		if (mlr_patterns[p].state == MLR_PAT_PLAYING) {
			r->events[r->count].type = MLR_EVT_PAT_PLAY;
			r->events[r->count].track = (uint8_t)p;
			r->events[r->count].param_a = 0;
			r->events[r->count].param_b = 0;
			r->events[r->count].timestamp_ms = 0;
			r->count++;
		} else if (mlr_patterns[p].state == MLR_PAT_STOPPED ||
		           mlr_patterns[p].state == MLR_PAT_RECORDING ||
		           mlr_patterns[p].state == MLR_PAT_ARMED) {
			/* stop any playing pattern when recalling */
			r->events[r->count].type = MLR_EVT_PAT_STOP;
			r->events[r->count].track = (uint8_t)p;
			r->events[r->count].param_a = 0;
			r->events[r->count].param_b = 0;
			r->events[r->count].timestamp_ms = 0;
			r->count++;
		}
	}

	r->recording = false;
	r->has_data = true;
}

void mlr_recall_snapshot(int slot)
{
	if (slot < 0 || slot >= MLR_NUM_RECALLS) return;
	snapshot_into(&mlr_recalls[slot]);
	mlr_recall_active = slot;
}

void __not_in_flash_func(mlr_recall_arm)(int slot)
{
	if (slot < 0 || slot >= MLR_NUM_RECALLS) return;

	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		if (r != slot)
			mlr_recalls[r].recording = false;
	}

	mlr_recall_t *rec = &mlr_recalls[slot];
	rec->count = 0;
	rec->recording = true;
	rec->has_data = false;
	mlr_recall_active = -1;
}

void __not_in_flash_func(mlr_recall_rec_stop)(int slot)
{
	if (slot < 0 || slot >= MLR_NUM_RECALLS) return;
	mlr_recall_t *rec = &mlr_recalls[slot];
	if (!rec->recording) return;

	rec->recording = false;
	rec->has_data = (rec->count > 0);
	if (!rec->has_data)
		rec->count = 0;
}

void mlr_recall_exec(int slot)
{
	if (slot < 0 || slot >= MLR_NUM_RECALLS) return;
	mlr_recall_t *r = &mlr_recalls[slot];
	if (!r->has_data) return;
	if (recall_apply_events || recall_snapshot_pending) return;

	recall_snapshot_before_apply_start(slot, false);
}

void mlr_recall_undo(void)
{
	if (!recall_undo.has_data) return;
	if (recall_apply_events || recall_snapshot_pending) return;
	recall_apply_start(recall_undo.events, recall_undo.count, -1, false, true);
}

void mlr_recall_exec_and_record(int slot)
{
	if (slot < 0 || slot >= MLR_NUM_RECALLS) return;
	mlr_recall_t *r = &mlr_recalls[slot];
	if (!r->has_data) return;
	if (recall_apply_events || recall_snapshot_pending) return;

	recall_snapshot_before_apply_start(slot, true);
}

void mlr_recall_undo_and_record(void)
{
	if (!recall_undo.has_data) return;
	if (recall_apply_events || recall_snapshot_pending) return;
	recall_apply_start(recall_undo.events, recall_undo.count, -1, true, true);
}

void __not_in_flash_func(mlr_recall_task)(void)
{
	if (recall_snapshot_pending) {
		bool emitted = false;
		while (!emitted && recall_snapshot_pending) {
			if (recall_snapshot_phase == 0) {
				uint16_t raw = mlr_master_level_raw;
				if (raw > 4095) raw = 4095;
				emitted = recall_snapshot_add(MLR_EVT_MASTER, (uint8_t)(raw >> 8),
					(int8_t)(raw & 0xFF), 0);
				recall_snapshot_phase = 1;
			} else if (recall_snapshot_phase == 1) {
				if (recall_snapshot_track >= MLR_NUM_TRACKS) {
					recall_snapshot_phase = 2;
					continue;
				}
				mlr_track_t *tr = &mlr_tracks[recall_snapshot_track];
				switch (recall_snapshot_track_step) {
				case 0:
					emitted = recall_snapshot_add(MLR_EVT_SPEED, recall_snapshot_track,
						tr->speed_shift, 0);
					recall_snapshot_track_step = 1;
					break;
				case 1:
					emitted = recall_snapshot_add(MLR_EVT_REVERSE, recall_snapshot_track,
						tr->reverse ? 1 : 0, 0);
					recall_snapshot_track_step = 2;
					break;
				case 2:
					emitted = recall_snapshot_add(MLR_EVT_CHANNEL, recall_snapshot_track,
						(int8_t)mlr_channel_clamp(tr->recorded_channel), 0);
					recall_snapshot_track_step = 3;
					break;
				case 3:
					emitted = recall_snapshot_add(MLR_EVT_PAN, recall_snapshot_track,
						tr->pan, 0);
					recall_snapshot_track_step = 33;
					break;
				case 33:
					emitted = recall_snapshot_add(MLR_EVT_LPF, recall_snapshot_track,
						(int8_t)tr->lpf_slot, 0);
					recall_snapshot_track_step = 4;
					break;
				case 4:
					emitted = recall_snapshot_add(MLR_EVT_VOLUME, recall_snapshot_track,
						(int8_t)tr->volume_slot, 0);
					recall_snapshot_track_step = 44;
					break;
				case 44:
					if (volume_is_fine(tr))
						emitted = recall_snapshot_add(MLR_EVT_VOLUME_FINE, recall_snapshot_track,
							(int8_t)(tr->volume_target & 0xFFu), (int8_t)(tr->volume_target >> 8));
					recall_snapshot_track_step = 5;
					break;
				case 5:
					if (tr->loop_active) {
						emitted = recall_snapshot_add(MLR_EVT_LOOP, recall_snapshot_track,
							(int8_t)tr->loop_col_start, (int8_t)tr->loop_col_end);
					} else {
						emitted = recall_snapshot_add(MLR_EVT_LOOP_CLR, recall_snapshot_track, 0, 0);
					}
					recall_snapshot_track_step = 6;
					break;
				default:
					if (tr->has_content) {
						if (tr->playing && tr->length_samples > 0) {
							int col = (int)((uint32_t)tr->playhead * MLR_GRID_COLS / tr->length_samples);
							emitted = recall_snapshot_add(MLR_EVT_CUT, recall_snapshot_track,
								(int8_t)col, 0);
						} else {
							emitted = recall_snapshot_add(MLR_EVT_STOP, recall_snapshot_track, 0, 0);
						}
					}
					recall_snapshot_track++;
					recall_snapshot_track_step = 0;
					break;
				}
			} else {
				if (recall_snapshot_pattern >= MLR_NUM_PATTERNS) {
					mlr_recall_t *r = &mlr_recalls[recall_snapshot_slot];
					recall_undo.has_data = recall_undo.count > 0;
					recall_snapshot_pending = false;
					recall_apply_start(r->events, r->count, recall_snapshot_slot,
						recall_snapshot_record, false);
					break;
				}
				mlr_pattern_t *pat = &mlr_patterns[recall_snapshot_pattern];
				if (pat->state == MLR_PAT_PLAYING) {
					emitted = recall_snapshot_add(MLR_EVT_PAT_PLAY, recall_snapshot_pattern, 0, 0);
				} else if (pat->state == MLR_PAT_STOPPED ||
				           pat->state == MLR_PAT_RECORDING ||
				           pat->state == MLR_PAT_ARMED) {
					emitted = recall_snapshot_add(MLR_EVT_PAT_STOP, recall_snapshot_pattern, 0, 0);
				}
				recall_snapshot_pattern++;
			}
			if (recall_undo.count >= MLR_PATTERN_MAX_EVENTS)
				recall_snapshot_phase = 2, recall_snapshot_pattern = MLR_NUM_PATTERNS;
		}
		return;
	}

	if (!recall_apply_events) return;

	const mlr_event_t *e = &recall_apply_events[recall_apply_idx];
	if ((e->type == MLR_EVT_CUT || e->type == MLR_EVT_GROUP_CUT) && e->track < MLR_NUM_TRACKS) {
		recall_match_cut_mask |= (uint8_t)(1u << e->track);
		recall_match_cut_col[e->track] = e->param_a;
	}
	mlr_event_playback_source = MLR_PLAYBACK_SOURCE_RECALL;
	event_exec(e);
	mlr_event_playback_source = MLR_PLAYBACK_SOURCE_NONE;
	if (recall_apply_record &&
	    e->type != MLR_EVT_PAT_PLAY &&
	    e->type != MLR_EVT_PAT_STOP) {
		mlr_pattern_event(e);
	}

	recall_apply_idx++;
	if (recall_apply_idx >= recall_apply_count) {
		if (recall_apply_clear_undo)
			recall_undo.has_data = false;
		mlr_recall_active = recall_apply_active_after;
		recall_apply_events = NULL;
		recall_apply_count = 0;
		recall_apply_idx = 0;
		recall_apply_record = false;
		recall_apply_clear_undo = false;
	}
}

void __not_in_flash_func(mlr_recall_check_active_match)(void)
{
	if (mlr_recall_active < 0 || recall_match_cut_mask == 0) return;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		if (!(recall_match_cut_mask & (uint8_t)(1u << t))) continue;
		if (!mlr_tracks[t].playing) {
			mlr_recall_active = -1;
			return;
		}
		int col = mlr_get_column(t);
		if (col != (int)recall_match_cut_col[t]) {
			mlr_recall_active = -1;
			return;
		}
	}
}

void mlr_recall_clear(int slot)
{
	if (slot < 0 || slot >= MLR_NUM_RECALLS) return;
	mlr_recall_t *r = &mlr_recalls[slot];
	r->count = 0;
	r->recording = false;
	r->has_data = false;
	if (mlr_recall_active == slot)
		mlr_recall_active = -1;
}

/* ------------------------------------------------------------------ */
/* Scene persistence — save/load patterns + recalls + track state     */
/* ------------------------------------------------------------------ */

/* Scene is serialized into MLR_SCENE_SECTORS * 4096 bytes in flash.
 * Layout (offsets assume MLR_NUM_TRACKS=6, MLR_NUM_PATTERNS=4,
 * MLR_NUM_RECALLS=4, sizeof(mlr_track_scene_t)=8):
 *   [0]    uint32_t magic (MLR_SCENE_MAGIC)
 *   [4]    uint32_t data_len (bytes following, excluding CRC)
 *   [8]    slot map: version (1), spare slot, slot of each track (8 bytes).
 *          A hint at boot: the slot headers decide which slot holds each
 *          track with audio (slots_load); the map places the empty ones.
 *   [16]   mlr_track_scene_t[MLR_NUM_TRACKS]  (48 bytes)
 *          (track 0 _pad encodes master_level_raw + 0xA5 sentinel)
 *   [64]   pattern_count[MLR_NUM_PATTERNS] as uint16_t (8 bytes)
 *   [72]   pattern_loop_len_ms[MLR_NUM_PATTERNS] as uint32_t (16 bytes)
 *   [88]   pattern events (count * sizeof(mlr_event_t) per pattern, concatenated)
 *   [...]  recall_count[MLR_NUM_RECALLS] as uint16_t (8 bytes)
 *   [...]  recall_has_data[MLR_NUM_RECALLS] as uint8_t (4 bytes)
 *   [...]  recall events (count * sizeof(mlr_event_t) per recall, concatenated)
 *   [...]  groups_version (uint8_t) + mlr_track_groups[MLR_NUM_TRACKS] (7 bytes)
 *   [...]  gate_version  (uint8_t) + mlr_gate_mode[MLR_NUM_TRACKS]    (7 bytes)
 *   [...]  settings_version (uint8_t) + mlr_rot_range_pct (uint8_t)    (2 bytes)
 *   [...]  pan_version (uint8_t) + int8_t pan[MLR_NUM_TRACKS]          (7 bytes)
 *   [...]  lpf_version (uint8_t) + uint8_t lpf_slot[MLR_NUM_TRACKS]    (7 bytes)
 *          (v3: 100 Hz..5 kHz slots; v2 600 Hz..8 kHz and v1 250 Hz..4 kHz
 *          slots move to the nearest, patterns' and recalls' events too)
 *   [...]  cv2_version (uint8_t) + mlr_cv2_mode (uint8_t)              (2 bytes)
 *   [...]  cvt_version (uint8_t) + mlr_cv1_target + mlr_cv2_target    (3 bytes)
 *          (v2: track masks; v1: 0 = last touched, 1..6 = one track)
 *   [...]  mon_version (uint8_t) + mlr_monitor_mode (uint8_t)          (2 bytes)
 *          (v2: MLR_MON_* mode, Armed read as On; v1: 0 = off, 1 = on)
 *   [...]  flow_version (uint8_t) + mlr_rec_flow (uint8_t)             (2 bytes)
 *          (v1 scenes load as Direct, the default since v2)
 *   [...]  od_version (uint8_t) + mlr_rec_overdub (uint8_t)
 *          + mlr_dub_q8 (uint16_t LE, 0..256)                          (4 bytes)
 *   [...]  in_version (uint8_t) + mlr_input_mode (uint8_t)             (2 bytes)
 *          (older scenes load as Stereo)
 *   [...]  volf_version (uint8_t) + uint16_t LE volume_target[MLR_NUM_TRACKS]
 *          (exact levels, Q8; older scenes keep the slots' levels)  (13 bytes)
 *   [...]  take_version (uint8_t) + mlr_take_mono (uint8_t)            (2 bytes)
 *          (older scenes load as stereo takes)
 *   [...]  clock_version (uint8_t) + mlr_clock_on + mlr_clock_bpm
 *          + mlr_clock_sync + source + mlr_clock_div (v2)              (6 bytes)
 *          (older scenes: outputs off, 120 BPM, no sync, auto;
 *          v1: no divider; v3: source = mlr_clock_auto, before it a
 *          forced external clock, loaded as auto)
 *   [end]  uint32_t CRC32 (over everything from offset 0 to here)
 *
 * Loaders gate every trailing versioned block (groups onwards) on
 * data_len, so older scenes without them remain compatible.
 */

/* A saved low-pass slot from an older scene, as the nearest current slot
 * (100 Hz, 400 Hz, 1.5 kHz, 5 kHz, open). v2 (1.3.0 to Mono 1.3.3):
 * 600 Hz, 1.5 kHz, 4 kHz, 8 kHz, open; v1: 250 Hz, 600 Hz, 1.5 kHz, 4 kHz,
 * open. */
static int lpf_slot_migrate(uint8_t version, int s)
{
	static const uint8_t v1[MLR_LPF_SLOTS] = { 1, 1, 2, 3, MLR_LPF_OPEN };
	static const uint8_t v2[MLR_LPF_SLOTS] = { 1, 2, 3, MLR_LPF_OPEN, MLR_LPF_OPEN };
	if (s < 0) s = 0;
	if (s > MLR_LPF_OPEN) s = MLR_LPF_OPEN;
	if (version < 2) return v1[s];
	if (version < 3) return v2[s];
	return s;
}

/* Simple CRC32 (no table — small code size, only runs on save/load) */
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len)
{
	crc = ~crc;
	for (uint32_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (int b = 0; b < 8; b++) {
			if (crc & 1)
				crc = (crc >> 1) ^ 0xEDB88320;
			else
				crc >>= 1;
		}
	}
	return ~crc;
}

enum {
	MLR_SCENE_HEADER_BYTES = 8,
	MLR_SCENE_SLOTMAP_BYTES = 2 + MLR_NUM_TRACKS,
	MLR_SCENE_TRACK_BYTES = MLR_NUM_TRACKS * sizeof(mlr_track_scene_t),
	MLR_SCENE_PATTERN_META_BYTES = MLR_NUM_PATTERNS * (sizeof(uint16_t) + sizeof(uint32_t)),
	MLR_SCENE_PATTERN_EVENT_BYTES = MLR_NUM_PATTERNS * MLR_PATTERN_MAX_EVENTS * sizeof(mlr_event_t),
	MLR_SCENE_RECALL_META_BYTES = MLR_NUM_RECALLS * (sizeof(uint16_t) + sizeof(uint8_t)),
	MLR_SCENE_RECALL_EVENT_BYTES = MLR_NUM_RECALLS * MLR_PATTERN_MAX_EVENTS * sizeof(mlr_event_t),
	MLR_SCENE_GROUP_BYTES = 1 + MLR_NUM_TRACKS,
	MLR_SCENE_GATE_BYTES = 1 + MLR_NUM_TRACKS,
	MLR_SCENE_SETTINGS_BYTES = 2,
	MLR_SCENE_PAN_BYTES = 1 + MLR_NUM_TRACKS,
	MLR_SCENE_LPF_BYTES = 1 + MLR_NUM_TRACKS,
	MLR_SCENE_CV2_BYTES = 2,
	MLR_SCENE_CVT_BYTES = 3,
	MLR_SCENE_MON_BYTES = 2,
	MLR_SCENE_FLOW_BYTES = 2,
	MLR_SCENE_OD_BYTES = 4,
	MLR_SCENE_INPUT_BYTES = 2,
	MLR_SCENE_VOLF_BYTES = 1 + 2 * MLR_NUM_TRACKS,
	MLR_SCENE_TAKE_BYTES = 2,
	MLR_SCENE_CLOCK_BYTES = 6,
	MLR_SCENE_CRC_BYTES = 4,
	MLR_SCENE_MAX_SERIALIZED_BYTES =
		MLR_SCENE_HEADER_BYTES +
		MLR_SCENE_SLOTMAP_BYTES +
		MLR_SCENE_TRACK_BYTES +
		MLR_SCENE_PATTERN_META_BYTES +
		MLR_SCENE_PATTERN_EVENT_BYTES +
		MLR_SCENE_RECALL_META_BYTES +
		MLR_SCENE_RECALL_EVENT_BYTES +
		MLR_SCENE_GROUP_BYTES +
		MLR_SCENE_GATE_BYTES +
		MLR_SCENE_SETTINGS_BYTES +
		MLR_SCENE_PAN_BYTES +
		MLR_SCENE_LPF_BYTES +
		MLR_SCENE_CV2_BYTES +
		MLR_SCENE_CVT_BYTES +
		MLR_SCENE_MON_BYTES +
		MLR_SCENE_FLOW_BYTES +
		MLR_SCENE_OD_BYTES +
		MLR_SCENE_INPUT_BYTES +
		MLR_SCENE_VOLF_BYTES +
		MLR_SCENE_TAKE_BYTES +
		MLR_SCENE_CLOCK_BYTES +
		MLR_SCENE_CRC_BYTES,
	MLR_SCENE_STAGING_BYTES =
		((MLR_SCENE_MAX_SERIALIZED_BYTES + MLR_PAGE_SIZE - 1) / MLR_PAGE_SIZE) * MLR_PAGE_SIZE
};

_Static_assert((MLR_SECTOR_SIZE % MLR_PAGE_SIZE) == 0,
	"MLR_SECTOR_SIZE must be a multiple of MLR_PAGE_SIZE");
_Static_assert(MLR_SCENE_MAX_SERIALIZED_BYTES <= MLR_SCENE_SECTORS * MLR_SECTOR_SIZE,
	"MLR scene serialization exceeds reserved flash area");
_Static_assert(MLR_SCENE_STAGING_BYTES >= MLR_SCENE_MAX_SERIALIZED_BYTES,
	"MLR scene staging must fit max serialized scene");
_Static_assert(MLR_SCENE_STAGING_BYTES >= MLR_SECTOR_SIZE,
	"MLR scene staging must also fit one header sector");

/* Shared staging buffer — used as hdr_staging during header writes
 * and scene_blob during scene save.  Never concurrent. */
static union {
	uint8_t hdr[MLR_SECTOR_SIZE];
	uint8_t scene[MLR_SCENE_STAGING_BYTES];
} __attribute__((aligned(4))) staging_buf;

#define hdr_staging   (staging_buf.hdr)
#define scene_blob    (staging_buf.scene)

/* The sample manager borrows the header sector for its own header writes
 * (device_mode.c): this task doesn't run during a sample-manager session,
 * and a scene save in progress makes it answer BUSY. Saves 4 KB of RAM. */
uint8_t *const mlr_hdr_sector = staging_buf.hdr;

/* Core 1 with XIP on, once per save: kept in flash (RAM is short with the
 * background erase driver in the build). */
static uint32_t __attribute__((noinline)) MLR_COLD_FUNC scene_serialize(void)
{
	memset(scene_blob, 0xFF, MLR_SCENE_STAGING_BYTES);
	uint32_t pos = 0;

	/* magic */
	uint32_t magic = MLR_SCENE_MAGIC;
	memcpy(&scene_blob[pos], &magic, 4); pos += 4;

	/* placeholder for data_len */
	uint32_t len_pos = pos;
	pos += 4;

	/* slot map */
	scene_blob[pos++] = 1;  /* slot map version */
	scene_blob[pos++] = mlr_spare_slot;
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		scene_blob[pos++] = mlr_slot_of[t];

	/* track states */
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		mlr_track_scene_t ts;
		ts.speed_shift    = mlr_tracks[t].speed_shift;
		ts.reverse        = mlr_get_reverse(t) ? 1 : 0;  /* a pending change included */
		ts.loop_col_start = mlr_tracks[t].loop_active ? (int8_t)mlr_tracks[t].loop_col_start : -1;
		ts.loop_col_end   = mlr_tracks[t].loop_active ? (int8_t)mlr_tracks[t].loop_col_end   : -1;
		ts.volume_slot    = mlr_tracks[t].volume_slot;
		if (t == 0) {
			uint16_t raw = mlr_master_level_raw;
			if (raw > 4095) raw = 4095;
			ts._pad[0] = (uint8_t)(raw & 0xFF);
			ts._pad[1] = (uint8_t)(raw >> 8);
			ts._pad[2] = 0xA5;
		} else {
			ts._pad[0] = 0xFF; ts._pad[1] = 0xFF; ts._pad[2] = 0xFF;
		}
		memcpy(&scene_blob[pos], &ts, sizeof(ts)); pos += sizeof(ts);
	}

	/* pattern metadata */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		uint16_t cnt = mlr_patterns[p].count;
		memcpy(&scene_blob[pos], &cnt, 2); pos += 2;
	}
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		uint32_t ll = mlr_patterns[p].loop_len_ms;
		memcpy(&scene_blob[pos], &ll, 4); pos += 4;
	}

	/* pattern events (only used slots) */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		uint32_t sz = mlr_patterns[p].count * sizeof(mlr_event_t);
		if (sz > 0) {
			memcpy(&scene_blob[pos], mlr_patterns[p].events, sz);
			pos += sz;
		}
	}

	/* recall metadata */
	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		uint16_t cnt = mlr_recalls[r].count;
		memcpy(&scene_blob[pos], &cnt, 2); pos += 2;
	}
	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		uint8_t hd = mlr_recalls[r].has_data ? 1 : 0;
		scene_blob[pos++] = hd;
	}

	/* recall events (only used slots) */
	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		uint32_t sz = mlr_recalls[r].count * sizeof(mlr_event_t);
		if (sz > 0) {
			memcpy(&scene_blob[pos], mlr_recalls[r].events, sz);
			pos += sz;
		}
	}

	/* track groups (appended at v1 — readers gate on pos < data_len) */
	scene_blob[pos++] = 1;  /* groups_version */
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		scene_blob[pos++] = mlr_track_groups[t];

	/* per-track gate_mode (appended at v1; gate-mode block follows groups) */
	scene_blob[pos++] = 1;  /* gate_mode version */
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		scene_blob[pos++] = mlr_gate_mode[t] ? 1 : 0;

	/* card-wide settings (appended at v1; follows gate_mode) */
	scene_blob[pos++] = 1;  /* settings version */
	scene_blob[pos++] = mlr_rot_range_pct;

	/* per-track pan (appended at v1; follows settings) */
	scene_blob[pos++] = 1;  /* pan version */
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		scene_blob[pos++] = (uint8_t)mlr_tracks[t].pan;

	/* per-track low-pass slot (appended at v1; follows pan) */
	scene_blob[pos++] = 3;  /* lpf version: 3 = 100 Hz .. 5 kHz slots (3-pole) */
	for (int t = 0; t < MLR_NUM_TRACKS; t++)
		scene_blob[pos++] = mlr_tracks[t].lpf_slot;

	/* what CV In 2 drives (appended at v1; follows lpf) */
	scene_blob[pos++] = 1;  /* cv2 version */
	scene_blob[pos++] = mlr_cv2_mode;

	/* which tracks each CV input acts on (appended at v1; follows cv2) */
	scene_blob[pos++] = 2;  /* cvt version: track masks */
	scene_blob[pos++] = mlr_cv1_target;
	scene_blob[pos++] = mlr_cv2_target;

	/* input monitor mode (appended at v1; follows cvt) */
	scene_blob[pos++] = 2;  /* mon version: MLR_MON_* mode */
	scene_blob[pos++] = mlr_monitor_mode;

	/* record flow (appended at v1; follows mon) */
	scene_blob[pos++] = 2;  /* flow version: 2 = saved since Direct became the default */
	scene_blob[pos++] = mlr_rec_flow;

	/* record mode + dub level (appended at v1; follows flow) */
	scene_blob[pos++] = 1;  /* od version */
	scene_blob[pos++] = mlr_rec_overdub;
	scene_blob[pos++] = (uint8_t)(mlr_dub_q8 & 0xFFu);
	scene_blob[pos++] = (uint8_t)(mlr_dub_q8 >> 8);

	/* input mode (appended at v1; follows od) */
	scene_blob[pos++] = 1;  /* in version */
	scene_blob[pos++] = mlr_input_mode;

	/* exact track levels (appended at v1; follows input mode) */
	scene_blob[pos++] = 1;  /* volf version */
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		scene_blob[pos++] = (uint8_t)(mlr_tracks[t].volume_target & 0xFFu);
		scene_blob[pos++] = (uint8_t)(mlr_tracks[t].volume_target >> 8);
	}

	/* mono / stereo takes (appended at v1; follows the exact levels) */
	scene_blob[pos++] = 1;  /* take version */
	scene_blob[pos++] = mlr_take_mono;

	/* clock (appended at v1; follows the takes) */
	scene_blob[pos++] = 3;  /* clock version (2: + divider, 3: auto source) */
	scene_blob[pos++] = mlr_clock_on;
	scene_blob[pos++] = mlr_clock_bpm;
	scene_blob[pos++] = mlr_clock_sync;
	scene_blob[pos++] = mlr_clock_auto;
	scene_blob[pos++] = mlr_clock_div;

	/* write data_len */
	uint32_t data_len = pos - 8;
	memcpy(&scene_blob[len_pos], &data_len, 4);

	/* CRC32 over everything so far */
	uint32_t crc = crc32_update(0, scene_blob, pos);
	memcpy(&scene_blob[pos], &crc, 4); pos += 4;

	if (pos > MLR_SCENE_STAGING_BYTES)
		return 0;

	return pos;
}

/* The saved scene is whole: magic, length, CRC. Its data length, or 0. */
static uint32_t MLR_COLD_FUNC scene_valid_len(const uint8_t *flash)
{
	uint32_t magic;
	memcpy(&magic, flash, 4);
	if (magic != MLR_SCENE_MAGIC) return 0;

	uint32_t data_len;
	memcpy(&data_len, flash + 4, 4);
	if (data_len < MLR_SCENE_SLOTMAP_BYTES + MLR_SCENE_TRACK_BYTES ||
	    data_len > MLR_SCENE_SECTORS * MLR_SECTOR_SIZE - 12u)  /* header + data + CRC */
		return 0;

	uint32_t crc_calc = crc32_update(0, flash, 8 + data_len);
	uint32_t crc_stored;
	memcpy(&crc_stored, flash + 8 + data_len, 4);
	return crc_calc == crc_stored ? data_len : 0;
}

/* The scene's slot map, if the scene is whole and the map is one (six
 * distinct slots and a spare that is none of them). */
static bool MLR_COLD_FUNC scene_slot_hint(uint8_t *map)
{
	const uint8_t *flash = (const uint8_t *)(XIP_BASE + MLR_SCENE_OFFSET);
	if (!scene_valid_len(flash) || flash[8] != 1 || flash[9] >= MLR_NUM_SLOTS) return false;
	uint8_t seen = (uint8_t)(1u << flash[9]);
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		uint8_t s = flash[10 + t];
		if (s >= MLR_NUM_SLOTS || (seen & (1u << s))) return false;
		seen |= (uint8_t)(1u << s);
		map[t] = s;
	}
	return true;
}

void MLR_COLD_FUNC mlr_scene_load(void)
{
	const uint8_t *flash = (const uint8_t *)(XIP_BASE + MLR_SCENE_OFFSET);
	uint32_t data_len = scene_valid_len(flash);
	if (!data_len) return;

	/* deserialize (the slot map was read by slots_load) */
	uint32_t pos = 8 + MLR_SCENE_SLOTMAP_BYTES;

	/* track states — restore speed, reverse, and per-track mix; also restore
	 * master volume (track 0) and any active loop boundaries. */
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		mlr_track_scene_t ts;
		memcpy(&ts, flash + pos, sizeof(ts)); pos += sizeof(ts);

		if (t == 0 && ts._pad[2] == 0xA5) {
			uint16_t raw = (uint16_t)ts._pad[0] | ((uint16_t)ts._pad[1] << 8);
			if (raw > 4095) raw = 4095;
			mlr_master_level_raw = raw;
		}

		/* Restore per-track playback state via canonical setters so any
		 * derived fields (speed_frac, volume_target, fill re-seek) stay
		 * consistent. Apply before mlr_set_loop so loop math sees the
		 * intended speed. Setters clamp invalid values defensively. */
		mlr_set_speed(t, ts.speed_shift);
		mlr_set_reverse(t, ts.reverse != 0);
		mlr_set_volume(t, ts.volume_slot);

		/* restore loop boundaries */
		if (ts.loop_col_start >= 0 && ts.loop_col_end >= 0 &&
		    mlr_tracks[t].has_content) {
			restore_loop_stopped(t, ts.loop_col_start, ts.loop_col_end);  /* don't start it */
		}
	}

	/* pattern metadata */
	uint16_t pat_counts[MLR_NUM_PATTERNS];
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		memcpy(&pat_counts[p], flash + pos, 2); pos += 2;
		if (pat_counts[p] > MLR_PATTERN_MAX_EVENTS)
			pat_counts[p] = MLR_PATTERN_MAX_EVENTS;
	}
	uint32_t pat_loop_lens[MLR_NUM_PATTERNS];
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		memcpy(&pat_loop_lens[p], flash + pos, 4); pos += 4;
	}

	/* pattern events */
	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		/* Saved while still recording (no loop length yet): it comes back
		 * empty. Kept, its key played it with loop length 0, firing the
		 * first event every scan and never the rest. */
		uint16_t n = pat_loop_lens[p] ? pat_counts[p] : 0u;
		mlr_patterns[p].count = n;
		mlr_patterns[p].loop_len_ms = pat_loop_lens[p];
		mlr_patterns[p].play_idx = 0;
		mlr_patterns[p].state = n ? MLR_PAT_STOPPED : MLR_PAT_IDLE;
		uint32_t sz = pat_counts[p] * sizeof(mlr_event_t);
		if (sz > 0) {
			memcpy(mlr_patterns[p].events, flash + pos, sz);
			pos += sz;
		}
	}

	/* recall metadata */
	uint16_t rec_counts[MLR_NUM_RECALLS];
	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		memcpy(&rec_counts[r], flash + pos, 2); pos += 2;
		if (rec_counts[r] > MLR_PATTERN_MAX_EVENTS)
			rec_counts[r] = MLR_PATTERN_MAX_EVENTS;
	}
	uint8_t rec_has_data[MLR_NUM_RECALLS];
	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		rec_has_data[r] = flash[pos++];
	}

	/* recall events */
	for (int r = 0; r < MLR_NUM_RECALLS; r++) {
		mlr_recalls[r].count = rec_counts[r];
		mlr_recalls[r].has_data = rec_has_data[r] != 0;
		mlr_recalls[r].recording = false;
		uint32_t sz = rec_counts[r] * sizeof(mlr_event_t);
		if (sz > 0) {
			memcpy(mlr_recalls[r].events, flash + pos, sz);
			pos += sz;
		}
	}

	/* track groups (appended in v1). Older scenes have no bytes here; we
	 * leave the solo defaults set by mlr_init/mlr_groups_default. */
	uint32_t end = 8 + data_len;
	if (pos + 1 + MLR_NUM_TRACKS <= end) {
		uint8_t groups_version = flash[pos++];
		(void)groups_version;  /* reserved for future format bumps */

		uint8_t loaded[MLR_NUM_TRACKS];
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			loaded[t] = flash[pos++];

		/* Validate: each mask must include the track's own bit and every
		 * other member must carry an identical mask. Otherwise demote that
		 * track to solo. */
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			uint8_t mask = loaded[t];
			uint8_t self = (uint8_t)(1u << t);
			if (!(mask & self)) {
				mlr_track_groups[t] = self;
				continue;
			}
			bool consistent = true;
			for (int u = 0; u < MLR_NUM_TRACKS; u++) {
				if (u == t) continue;
				if (mask & (1u << u)) {
					if (loaded[u] != mask) { consistent = false; break; }
				}
			}
			mlr_track_groups[t] = consistent ? mask : self;
		}

		/* per-track gate_mode (follows groups; same data_len-bounded read) */
		if (pos + 1 + MLR_NUM_TRACKS <= end) {
			uint8_t gate_version = flash[pos++];
			(void)gate_version;
			for (int t = 0; t < MLR_NUM_TRACKS; t++)
				mlr_gate_mode[t] = flash[pos++] != 0;

			/* card-wide settings (follow gate_mode) */
			if (pos + 2 <= end) {
				uint8_t settings_version = flash[pos++];
				(void)settings_version;
				uint8_t pct = flash[pos++];
				mlr_rot_range_pct = (pct >= 1 && pct <= 100) ? pct : MLR_ROT_RANGE_DEFAULT;

				/* per-track pan (follows settings); older scenes keep the
				 * channel-side defaults set in mlr_init() */
				if (pos + 1 + MLR_NUM_TRACKS <= end) {
					uint8_t pan_version = flash[pos++];
					(void)pan_version;
					for (int t = 0; t < MLR_NUM_TRACKS; t++)
						mlr_set_pan(t, (int8_t)flash[pos++]);

					/* per-track low-pass (follows pan); older scenes keep the
					 * default. Older slots move to the nearest current cutoff
					 * (lpf_slot_migrate), in the tracks and in the patterns'
					 * and recalls' filter events. */
					if (pos + 1 + MLR_NUM_TRACKS <= end) {
						uint8_t lpf_version = flash[pos++];
						for (int t = 0; t < MLR_NUM_TRACKS; t++)
							mlr_set_lpf(t, lpf_slot_migrate(lpf_version, flash[pos++]));
						if (lpf_version < 3) {
							for (int p = 0; p < MLR_NUM_PATTERNS; p++)
								for (int i = 0; i < mlr_patterns[p].count; i++)
									if (mlr_patterns[p].events[i].type == MLR_EVT_LPF)
										mlr_patterns[p].events[i].param_a = (int8_t)lpf_slot_migrate(lpf_version, mlr_patterns[p].events[i].param_a);
							for (int r = 0; r < MLR_NUM_RECALLS; r++)
								for (int i = 0; i < mlr_recalls[r].count; i++)
									if (mlr_recalls[r].events[i].type == MLR_EVT_LPF)
										mlr_recalls[r].events[i].param_a = (int8_t)lpf_slot_migrate(lpf_version, mlr_recalls[r].events[i].param_a);
						}

						/* CV In 2 mode (follows lpf); older scenes default to filter */
						if (pos + 2 <= end) {
							uint8_t cv2_version = flash[pos++];
							(void)cv2_version;
							uint8_t mode = flash[pos++];
							mlr_cv2_mode = (mode == MLR_CV2_MODE_ROTATION) ? MLR_CV2_MODE_ROTATION : MLR_CV2_MODE_FILTER;

							/* CV targets (follow cv2); older scenes: last touched */
							if (pos + 3 <= end) {
								uint8_t cvt_version = flash[pos++];
								uint8_t t1 = flash[pos++], t2 = flash[pos++];
								if (cvt_version < 2) {  /* v1: one track number -> mask */
									t1 = (t1 >= 1 && t1 <= MLR_NUM_TRACKS) ? (uint8_t)(1u << (t1 - 1)) : MLR_CV_TARGET_LAST;
									t2 = (t2 >= 1 && t2 <= MLR_NUM_TRACKS) ? (uint8_t)(1u << (t2 - 1)) : MLR_CV_TARGET_LAST;
								}
								mlr_cv1_target = t1 & MLR_CV_TARGET_ALL;
								mlr_cv2_target = t2 & MLR_CV_TARGET_ALL;

								/* input monitor (follows cvt); older scenes keep the default */
								if (pos + 2 <= end) {
									uint8_t mon_version = flash[pos++];
									uint8_t mon = flash[pos++];
									/* on/off only now: v1 on and v2 Armed/Always -> On */
									if (mon_version < 2 || mon <= MLR_MON_ALWAYS)
										mlr_monitor_mode = mon ? MLR_MON_ALWAYS : MLR_MON_OFF;
									else
										mlr_monitor_mode = MLR_MON_DEFAULT;

									/* record flow (follows mon); older scenes and v1 (saved
									 * while Switch was the default): Direct */
									if (pos + 2 <= end) {
										uint8_t flow_version = flash[pos++];
										uint8_t flow = flash[pos++];
										mlr_rec_flow = (flow_version < 2 || flow == MLR_REC_FLOW_DIRECT)
											? MLR_REC_FLOW_DIRECT : MLR_REC_FLOW_SWITCH;

										/* record mode + dub level (follow flow); older scenes:
										 * Replace, 90 % */
										if (pos + 4 <= end) {
											uint8_t od_version = flash[pos++];
											(void)od_version;
											mlr_rec_overdub = (flash[pos++] == MLR_REC_OVERDUB)
												? MLR_REC_OVERDUB : MLR_REC_REPLACE;
											uint16_t dub = (uint16_t)(flash[pos] | (flash[pos + 1] << 8));
											pos += 2;
											mlr_dub_q8 = (dub <= 256u) ? dub : MLR_DUB_DEFAULT_Q8;

											/* input mode (follows od); older scenes: Stereo */
											if (pos + 2 <= end) {
												uint8_t in_version = flash[pos++];
												(void)in_version;
												mlr_input_mode = (flash[pos++] == MLR_INPUT_DUAL_MONO)
													? MLR_INPUT_DUAL_MONO : MLR_INPUT_STEREO;

												/* exact track levels (follow input mode);
												 * older scenes keep the slots' levels */
												if (pos + 1 + 2 * MLR_NUM_TRACKS <= end) {
													uint8_t volf_version = flash[pos++];
													(void)volf_version;
													for (int t = 0; t < MLR_NUM_TRACKS; t++, pos += 2)
														mlr_set_volume_frac(t, (uint16_t)(flash[pos] | (flash[pos + 1] << 8)));

													/* mono / stereo takes (follow the exact
													 * levels); older scenes: stereo */
													if (pos + 2 <= end) {
														uint8_t take_version = flash[pos++];
														(void)take_version;
														mlr_take_mono = (flash[pos++] == MLR_TAKE_MONO)
															? MLR_TAKE_MONO : MLR_TAKE_STEREO;

														/* clock (follows the takes); older
														 * scenes: off, 120 BPM */
														if (pos + 5 <= end) {
															uint8_t clock_version = flash[pos++];
															mlr_clock_on = flash[pos++] ? 1u : 0u;
															uint8_t bpm = flash[pos++];
															mlr_clock_bpm = (bpm < MLR_CLOCK_BPM_MIN || bpm > MLR_CLOCK_BPM_MAX)
																? (uint8_t)MLR_CLOCK_BPM_DEFAULT : bpm;
															mlr_clock_sync = flash[pos++] ? 1u : 0u;
															uint8_t src = flash[pos++];
															mlr_clock_auto = (clock_version < 3 || src) ? 1u : 0u;
															if (clock_version >= 2 && pos < end) {
																uint8_t div = flash[pos++];
																mlr_clock_div = (div == 2u || div == 4u) ? div : 1u;
															}
														}
													}
												}
											}
										}
									}
								}
							}
						}
					}
				}
			}
		}
	}
}

void mlr_scene_save_start(void)
{
	if (scene_save_requested || scene_save_pending || mlr_scene_saving) {
		scene_save_followup_requested = true;
		return;
	}

	mlr_scene_saving = true;
	__dmb();
	scene_save_requested = true;
#ifdef MLR_PERF_PROFILING
	mlr_perf.scene_save_count++;
	mlr_perf_scene_save_count++;
#endif
}

static void finish_scene_save(void)
{
	scene_save_pending = false;
	if (scene_save_followup_requested) {
		scene_save_followup_requested = false;
		mlr_scene_saving = true;
		__dmb();
		scene_save_requested = true;
	} else {
		mlr_scene_saving = false;
	}
}

void __not_in_flash_func(mlr_scene_reset_params_to_defaults)(void)
{
	mlr_recall_active = -1;

	mlr_groups_default();
	memset(mlr_gate_mode, 0, sizeof(mlr_gate_mode));

	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		mlr_set_speed(t, 0);
		mlr_set_reverse(t, false);
		mlr_clear_loop(t);
		mlr_set_volume(t, 1);
		mlr_tracks[t].pan_cv_q8 = 0;  /* CV pan offset: back to the grid pan */
		mlr_set_pan(t, mlr_pan_default(t));
		mlr_set_lpf(t, MLR_LPF_DEFAULT);
		mlr_tracks[t].splice_q16 = 0;  /* CV rotation: back to normal at the next wrap */
	}

	for (int p = 0; p < MLR_NUM_PATTERNS; p++) {
		mlr_pattern_t *pat = &mlr_patterns[p];
		if (pat->state == MLR_PAT_PLAYING) {
			pat->play_idx = 0;
			pat->state = MLR_PAT_STOPPED;
		}
	}
}

/* ------------------------------------------------------------------ */
/* Core 1 — ring fill, page flush, erase-ahead, header write          */
/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/* CV rotation (core 1)                                               */
/* ------------------------------------------------------------------ */

static inline void fill_region(const mlr_track_t *tr, uint32_t *ws, uint32_t *we)
{
	*we = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	*ws = tr->loop_active ? tr->loop_start_sample : 0;
}

/* The rotation turns the whole recording; a loop is a fixed window on the
 * grid over the rotated material, so turning the CV scrubs what it plays.
 * The CV rotation right now, in samples (always < the track length). */
static inline uint32_t fill_latch_rot(const mlr_track_t *tr)
{
	int od = mlr_od_track;
	if (od >= 0 && tr == &mlr_tracks[od]) return 0;  /* an overdub pass is never rotated */
	return (uint32_t)(((uint64_t)tr->length_samples * tr->splice_q16) >> 16);
}

/* Grid position of the seam (where the rotated audio reaches the end of the
 * recording and continues from its start) if it falls strictly inside the
 * loop/track window [ws, we); 0 = no seam to cross in this window. The fill
 * can also be outside the window (a cut outside the loop plays on to it):
 * forward from below it, reverse from above it. The seam between the fill
 * and the window counts too. */
static uint32_t __attribute__((noinline)) fill_seam_pos(const mlr_track_t *tr, uint32_t ws, uint32_t we)
{
	uint32_t rot = tr->fill_rot, len = tr->length_samples;
	if (rot == 0 || rot >= len) return 0;
	uint32_t seam = len - rot;
	uint32_t pos = tr->fill_sample_pos;
	if (pos < ws && seam >= pos && seam <= ws) return seam;  /* forward, below the window */
	if (pos > we && seam < pos && seam >= we) return seam;   /* reverse, above the window */
	return (seam > ws && seam < we) ? seam : 0u;
}

/* Audio position played at grid position v. */
static inline uint32_t fill_audio_pos(const mlr_track_t *tr, uint32_t v, uint32_t ws, uint32_t we)
{
	(void)ws; (void)we;
	uint32_t rot = tr->fill_rot, len = tr->length_samples;
	if (rot == 0 || rot >= len) return v;
	uint32_t a = v + rot;
	return a >= len ? a - len : a;
}

/* Fill wrap: latch the rotation for the new cycle and remember it so the wrap
 * preview for that wrap can be rendered with the same rotation. */
static void fill_rot_new_cycle(mlr_track_t *tr)
{
	tr->fill_rot = fill_latch_rot(tr);
	mlr_rot_event_t *ev = &tr->rot_hist[tr->rot_hist_w & (MLR_ROT_HIST_LEN - 1u)];
	ev->ring_idx = tr->pcm.w;
	ev->rot = tr->fill_rot;
	tr->rot_hist_w++;
	if (tr->rot_hist_n < MLR_ROT_HIST_LEN) tr->rot_hist_n++;
}

/* The next wrap playback will reach: the oldest recorded fill wrap still ahead
 * of pcm.r. False if the fill hasn't wrapped yet, or if more wraps are buffered
 * than recorded (tiny loops), so the rotation for that wrap isn't known. */
static bool fill_rot_next_wrap(const mlr_track_t *tr, uint32_t *ring_idx, uint32_t *rot)
{
	uint32_t r = tr->pcm.r;
	for (uint8_t i = tr->rot_hist_n; i > 0; i--) {
		const mlr_rot_event_t *ev = &tr->rot_hist[(uint8_t)(tr->rot_hist_w - i) & (MLR_ROT_HIST_LEN - 1u)];
		if ((int32_t)(ev->ring_idx - r) > 0) {
			if (i == MLR_ROT_HIST_LEN) return false;  /* older ones may be ahead too */
			*ring_idx = ev->ring_idx;
			*rot = ev->rot;
			return true;
		}
	}
	return false;
}

/* Seam fade window: up to MLR_SEAM_XFADE_SAMPLES, kept inside the window on
 * both sides of the seam. 0 = too tight, hard seam. */
static inline uint32_t seam_window(uint32_t seam, uint32_t ws, uint32_t we)
{
	if (seam <= ws || seam >= we) return 0u;  /* outside the window: hard seam */
	uint32_t n = MLR_SEAM_XFADE_SAMPLES;
	if (n > seam - ws) n = seam - ws;
	if (n > we - seam) n = we - seam;
	return n >= 8u ? n : 0u;
}

/* The seam joins the recording's end to its start, so there is no audio past
 * either end to crossfade into: fade out into the seam and back in after it. */
static inline int16_t seam_fade(int16_t s, uint32_t dist, uint32_t n)
{
	return (int16_t)((int32_t)s * (int32_t)dist / (int32_t)n);
}

static void seek_fill_raw(mlr_track_t *tr, int t, uint32_t target);

/* Position the fill reader for grid position target (rotated audio). */
static void seek_fill_to(mlr_track_t *tr, int t, uint32_t target)
{
	uint32_t ws, we;
	fill_region(tr, &ws, &we);
	seek_fill_raw(tr, t, fill_audio_pos(tr, target, ws, we));
	tr->fill_sample_pos = target;
	tr->fill_dec_synced = true;
}

/* Forward fill reached the seam: continue from the start of the recording. */
static inline void fill_cross_seam_forward(mlr_track_t *tr, int t)
{
	uint32_t v = tr->fill_sample_pos;
	seek_fill_raw(tr, t, 0);
	tr->fill_sample_pos = v;
}

/* Reverse fill: largest chunk below fill_sample_pos that doesn't span the seam. */
static inline uint32_t fill_reverse_avail(const mlr_track_t *tr, uint32_t ws, uint32_t we)
{
	uint32_t pos = tr->fill_sample_pos;
	uint32_t seam = fill_seam_pos(tr, ws, we);
	if (seam && pos > seam) return pos - seam;
	return pos - ws;
}

/* Reader positioning by raw audio position (fill_sample_pos = audio). PCM
 * is random access: the position is the address. */
static void seek_fill_raw(mlr_track_t *tr, int t, uint32_t target)
{
	(void)t;
	tr->fill_code_pos   = target;
	tr->fill_sample_pos = target;
}

/* Copy stored frame `src` into ring slot `slot` as it is in flash: three
 * bytes for a stereo frame, a 12-bit code for a mono one (in flash and in
 * the ring it can start on either half of a byte). No unpacking: core 0
 * does that as it reads. */
static inline void ring_put_raw(uint8_t *ring, uint32_t slot, const uint8_t *audio, uint32_t src, bool st)
{
	if (st) {
		const uint8_t *a = audio + 3u * src;
		uint8_t *d = ring + 3u * slot;
		d[0] = a[0];
		d[1] = a[1];
		d[2] = a[2];
	} else {
		pcm12_put_code(ring, slot, pcm12_code_at(audio, src));
	}
}

/* The same, faded by dist / n around the rotation seam (seam_fade) and
 * packed again. */
static void ring_put_faded(uint8_t *ring, uint32_t slot, const uint8_t *audio, uint32_t src, bool st,
	uint32_t dist, uint32_t n)
{
	if (st) {
		uint32_t l = pcm12_from16(seam_fade(pcm12_at(audio, 2u * src), dist, n));
		uint32_t r = pcm12_from16(seam_fade(pcm12_at(audio, 2u * src + 1u), dist, n));
		uint32_t v = l | (r << 12);
		uint8_t *d = ring + 3u * slot;
		d[0] = (uint8_t)v;
		d[1] = (uint8_t)(v >> 8);
		d[2] = (uint8_t)(v >> 16);
	} else {
		pcm12_put_code(ring, slot, pcm12_from16(seam_fade(pcm12_at(audio, src), dist, n)));
	}
}

/* Stored frame f at 16-bit scale (R = 0 for a mono track). */
static inline void flash_frame(const uint8_t *audio, uint32_t f, bool st, int16_t *l, int16_t *r)
{
	if (st) {
		*l = pcm12_at(audio, 2u * f);
		*r = pcm12_at(audio, 2u * f + 1u);
	} else {
		*l = pcm12_at(audio, f);
		*r = 0;
	}
}

/** Copy PCM from flash XIP into a track's PCM ring (forward). */
static void fill_pcm_ring_forward(int t, uint32_t max_fill)
{
	mlr_track_t *tr = &mlr_tracks[t];

	const uint8_t *flash_data = track_audio_xip(t);
	const uint8_t *od_data = flash_data;
	const uint32_t od_below = od_read_split(t, &od_data);  /* an overdub pass so far */
	const bool st = tr->channels > 1u;
	const uint32_t size = ring_size(tr);
	uint32_t free_samples = pcm_ring_free(tr);

	/* fill up to half the ring per call to stay responsive */
	uint32_t to_fill = free_samples;
	if (to_fill > size / 2u) to_fill = size / 2u;
	if (max_fill > 0 && to_fill > max_fill) to_fill = max_fill;

	/* determine wrap boundaries (loop-a-section or full track) */
	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;

	/* Reverse chunks leave the reader at the chunk's end; if the direction
	 * flipped without a seek, put it back where the fill head is. */
	if (!tr->fill_dec_synced && tr->fill_sample_pos < wrap_end) {
		seek_fill_to(tr, t, tr->fill_sample_pos);
#ifdef MLR_PERF_PROFILING
		mlr_perf_fill_resyncs++;
#endif
	}

	uint32_t seam = fill_seam_pos(tr, wrap_start, wrap_end);
	uint32_t win = seam ? seam_window(seam, wrap_start, wrap_end) : 0;
	uint32_t slot = tr->pcm.w % size;

	for (uint32_t i = 0; i < to_fill; i++) {
		SIM_FILL_HOOK(t, i);
		if (tr->fill_seek_pending && !od_seek_held(t)) break;  /* (held: the old place plays on) */

		if (tr->fill_sample_pos >= wrap_end) {
			/* wrap: back to the loop/track start, with this cycle's rotation */
			fill_rot_new_cycle(tr);
			seek_fill_to(tr, t, wrap_start);
			seam = fill_seam_pos(tr, wrap_start, wrap_end);
			win = seam ? seam_window(seam, wrap_start, wrap_end) : 0;
		}
		uint32_t v = tr->fill_sample_pos;
		if (v == seam && seam) {
			fill_cross_seam_forward(tr, t);
			if (win) PERF_ROT(seam_fades); else PERF_ROT(seam_hard);
		}

		PERF_ROT_CHECK(tr, v, wrap_start, wrap_end);
		const uint8_t *src = tr->fill_code_pos < od_below ? od_data : flash_data;
		if (win && v + win >= seam && v < seam + win)
			ring_put_faded(tr->pcm.buf, slot, src, tr->fill_code_pos, st,
			               v < seam ? seam - v : v - seam + 1u, win);
		else
			ring_put_raw(tr->pcm.buf, slot, src, tr->fill_code_pos, st);

		tr->fill_code_pos++;
		__dmb();
		tr->pcm.w++;
		if (++slot >= size) slot = 0;

		tr->fill_sample_pos++;
	}
}

/**
 * Fill a track's PCM ring with reversed audio: chunks that don't cross the
 * rotation seam, each read backwards straight from flash.
 */
static void fill_pcm_ring_reverse(int t, uint32_t max_fill)
{
	mlr_track_t *tr = &mlr_tracks[t];

	const uint8_t *flash_data = track_audio_xip(t);
	const uint8_t *od_data = flash_data;
	const uint32_t od_below = od_read_split(t, &od_data);  /* an overdub pass so far */
	const bool st = tr->channels > 1u;
	const uint32_t size = ring_size(tr);
	uint32_t free_samples = pcm_ring_free(tr);
	uint32_t to_fill = free_samples;
	if (to_fill > size / 2u) to_fill = size / 2u;
	if (max_fill > 0 && to_fill > max_fill) to_fill = max_fill;

	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;
	uint32_t slot = tr->pcm.w % size;

	while (to_fill > 0) {
		if (tr->fill_seek_pending && !od_seek_held(t)) break;  /* (held: the old place plays on) */

		/* wrap: if fill_sample_pos is at or below wrap_start, jump to end
		 * with this cycle's rotation */
		if (tr->fill_sample_pos <= wrap_start) {
			fill_rot_new_cycle(tr);
			tr->fill_sample_pos = wrap_end;
		}

		/* how many samples backwards from fill_sample_pos in this batch
		 * (never across the rotation seam) */
		uint32_t avail = fill_reverse_avail(tr, wrap_start, wrap_end);
		uint32_t chunk = to_fill < avail ? to_fill : avail;
		if (chunk > MLR_REV_CHUNK_SAMPLES) chunk = MLR_REV_CHUNK_SAMPLES;
		if (chunk == 0) break;

		/* the chunk [decode_start, +chunk) is one contiguous run of audio
		 * from fill_code_pos; it is read from its top down */
		uint32_t decode_start = tr->fill_sample_pos - chunk;
		seek_fill_to(tr, t, decode_start);
		uint32_t src = tr->fill_code_pos;

#ifdef MLR_PERF_PROFILING
		{
			/* chunk [decode_start, +chunk) must be one contiguous run of audio */
			uint32_t a0 = fill_audio_pos(tr, decode_start, wrap_start, wrap_end);
			uint32_t a1 = fill_audio_pos(tr, decode_start + chunk - 1u, wrap_start, wrap_end);
			mlr_perf_rot_samples++;
			if (a1 != a0 + chunk - 1u) mlr_perf_rot_map_errors++;
		}
#endif
		/* write into ring in reverse order, smoothing the rotation seam */
		uint32_t seam = fill_seam_pos(tr, wrap_start, wrap_end);
		uint32_t win = seam ? seam_window(seam, wrap_start, wrap_end) : 0;
		uint32_t top = decode_start + chunk;
		for (uint32_t i = 0; i < chunk; i++) {
			SIM_FILL_HOOK(t, i);
			uint32_t f = src + chunk - 1u - i;
			uint32_t u = top - 1u - i;
			const uint8_t *from = f < od_below ? od_data : flash_data;
			if (win && u + win >= seam && u < seam + win)
				ring_put_faded(tr->pcm.buf, slot, from, f, st,
				               u >= seam ? u - seam + 1u : seam - u, win);
			else
				ring_put_raw(tr->pcm.buf, slot, from, f, st);
			__dmb();
			tr->pcm.w++;
			if (++slot >= size) slot = 0;
		}
		if (seam && decode_start == seam) {
			if (win) PERF_ROT(seam_fades); else PERF_ROT(seam_hard);
		}

		tr->fill_sample_pos = decode_start;
		to_fill -= chunk;
	}
}

/** Dispatch to forward or reverse ring fill. max_fill == 0 uses normal refill budget. */
static void fill_pcm_ring_limited_dir(int t, uint32_t max_fill, bool reverse)
{
	mlr_track_t *tr = &mlr_tracks[t];
	if (!tr->has_content) return;

#ifdef MLR_PERF_PROFILING
	uint32_t start = time_us_32();
	uint8_t doing0 = mlr_perf_c1_doing;
	if (!doing0) mlr_perf_c1_doing = 4;
#endif
#ifdef MLR_SIM
	uint32_t w0 = tr->pcm.w;
#endif
	if (reverse)
		fill_pcm_ring_reverse(t, max_fill);
	else
		fill_pcm_ring_forward(t, max_fill);
	SIM_XIP_READ((tr->pcm.w - w0) * 3u * tr->channels / 2u);
	IO_CALL_EST((tr->pcm.w - w0) * 3u * tr->channels / 2u * REFILL_NS_PER_BYTE / 1000u);
#ifdef MLR_PERF_PROFILING
	uint32_t elapsed = time_us_32() - start;
	mlr_perf_c1_doing = doing0;
	perf_update_max(&mlr_perf.refill_max_us, elapsed);
	perf_update_max(&mlr_perf_refill_max_us, elapsed);
#endif
}

static void fill_pcm_ring_limited(int t, uint32_t max_fill)
{
	fill_pcm_ring_limited_dir(t, max_fill, mlr_tracks[t].reverse);
}

static void fill_pcm_ring(int t)
{
	fill_pcm_ring_limited(t, 0);
}

static uint16_t fill_seek_preview_forward(int t)
{
	mlr_track_t *tr = &mlr_tracks[t];
	const uint8_t *flash_data = track_audio_xip(t);
	const uint8_t *od_data = flash_data;
	const uint32_t od_below = od_read_split(t, &od_data);  /* an overdub pass so far */
	const bool st = tr->channels > 1u;
	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;

	for (uint16_t i = 0; i < MLR_SEEK_PREVIEW_SAMPLES; i++) {
		if (tr->fill_sample_pos >= wrap_end) {
			seek_fill_to(tr, t, wrap_start);
		}
		if (tr->fill_rot && tr->fill_sample_pos == fill_seam_pos(tr, wrap_start, wrap_end))
			fill_cross_seam_forward(tr, t);

		flash_frame(tr->fill_code_pos < od_below ? od_data : flash_data, tr->fill_code_pos, st,
		            &tr->seek_preview[2u * i], &tr->seek_preview[2u * i + 1u]);

		tr->fill_code_pos++;
		tr->fill_sample_pos++;
	}

	return MLR_SEEK_PREVIEW_SAMPLES;
}

static uint16_t fill_seek_preview_reverse(int t)
{
	mlr_track_t *tr = &mlr_tracks[t];
	const uint8_t *flash_data = track_audio_xip(t);
	const uint8_t *od_data = flash_data;
	const uint32_t od_below = od_read_split(t, &od_data);  /* an overdub pass so far */
	const bool st = tr->channels > 1u;
	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;
	uint16_t written = 0;

	while (written < MLR_SEEK_PREVIEW_SAMPLES) {
		if (tr->fill_sample_pos <= wrap_start) {
			tr->fill_sample_pos = wrap_end;
		}

		uint32_t avail = fill_reverse_avail(tr, wrap_start, wrap_end);
		uint32_t remaining = (uint32_t)MLR_SEEK_PREVIEW_SAMPLES - written;
		uint32_t chunk = remaining < avail ? remaining : avail;
		if (chunk > MLR_REV_CHUNK_SAMPLES) chunk = MLR_REV_CHUNK_SAMPLES;
		if (chunk == 0) break;

		uint32_t decode_start = tr->fill_sample_pos - chunk;
		seek_fill_to(tr, t, decode_start);

		/* the chunk from its top down, straight from flash */
		uint32_t src = tr->fill_code_pos;
		for (uint32_t i = 0; i < chunk; i++, written++)
			flash_frame(src + chunk - 1u - i < od_below ? od_data : flash_data, src + chunk - 1u - i, st,
			            &tr->seek_preview[2u * written], &tr->seek_preview[2u * written + 1u]);
		tr->fill_code_pos = src + chunk;

		tr->fill_sample_pos = decode_start;
		tr->fill_dec_synced = false;
	}

	return written;
}

static uint16_t fill_wrap_preview_forward(int t, uint32_t steps)
{
	mlr_track_t *tr = &mlr_tracks[t];
	const uint8_t *flash_data = track_audio_xip(t);
	const bool st = tr->channels > 1u;
	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;

	for (uint16_t i = 0; i < MLR_SEEK_PREVIEW_SAMPLES; i++) {
		uint32_t f = 0;
		for (uint32_t s = 0; s < steps; s++) {
			if (tr->fill_sample_pos >= wrap_end) {
				seek_fill_to(tr, t, wrap_start);
			}
			if (tr->fill_rot && tr->fill_sample_pos == fill_seam_pos(tr, wrap_start, wrap_end))
				fill_cross_seam_forward(tr, t);

			f = tr->fill_code_pos;

			tr->fill_code_pos++;
			tr->fill_sample_pos++;
		}
		flash_frame(flash_data, f, st, &tr->seek_preview[2u * i], &tr->seek_preview[2u * i + 1u]);
	}

	return MLR_SEEK_PREVIEW_SAMPLES;
}

static uint16_t fill_wrap_preview_reverse(int t, uint32_t steps)
{
	mlr_track_t *tr = &mlr_tracks[t];
	const uint8_t *flash_data = track_audio_xip(t);
	const bool st = tr->channels > 1u;
	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;
	uint16_t written = 0;

	while (written < MLR_SEEK_PREVIEW_SAMPLES) {
		if (tr->fill_sample_pos <= wrap_start) {
			tr->fill_sample_pos = wrap_end;
		}

		uint32_t avail = fill_reverse_avail(tr, wrap_start, wrap_end);
		uint32_t chunk_outputs = (uint32_t)MLR_SEEK_PREVIEW_SAMPLES - written;
		uint32_t max_outputs = avail / steps;
		if (chunk_outputs > max_outputs) chunk_outputs = max_outputs;
		if (chunk_outputs == 0) break;
		uint32_t chunk_samples = chunk_outputs * steps;
		if (chunk_samples > MLR_REV_CHUNK_SAMPLES) {
			chunk_outputs = MLR_REV_CHUNK_SAMPLES / steps;
			chunk_samples = chunk_outputs * steps;
		}
		if (chunk_samples == 0) break;

		uint32_t decode_start = tr->fill_sample_pos - chunk_samples;
		seek_fill_to(tr, t, decode_start);

		/* every steps-th frame of the chunk, from its top down */
		uint32_t src = tr->fill_code_pos;
		for (uint32_t i = 0; i < chunk_outputs; i++, written++) {
			uint32_t idx = chunk_samples - steps - (i * steps);
			flash_frame(flash_data, src + idx, st,
			            &tr->seek_preview[2u * written], &tr->seek_preview[2u * written + 1u]);
		}
		tr->fill_code_pos = src + chunk_samples;

		tr->fill_sample_pos = decode_start;
	}

	return written;
}

/* Source frames for a fractional-speed wrap preview, read one at a time in
 * play order (forward through the track, or reverse chunk by chunk), the
 * way the fill would: the preview needs at most `need` of them and keeps
 * only the last one (it interpolates between that and the one before). */
typedef struct {
	mlr_track_t   *tr;
	const uint8_t *audio;
	int            t;
	bool           st, rev;
	uint32_t       ws, we;
	uint32_t       need;  /* frames it may read */
	uint32_t       have;  /* frames read: l, r hold frame have - 1 */
	int16_t        l, r;
	uint32_t       left;  /* reverse: frames left in the chunk */
	uint32_t       top;   /* reverse: stored frame above the next one */
} prv_rd_t;

static bool prv_next(prv_rd_t *d)
{
	if (d->have >= d->need) return false;
	mlr_track_t *tr = d->tr;
	uint32_t f;
	if (!d->rev) {
		if (tr->fill_sample_pos >= d->we) {
			seek_fill_to(tr, d->t, d->ws);
		}
		if (tr->fill_rot && tr->fill_sample_pos == fill_seam_pos(tr, d->ws, d->we))
			fill_cross_seam_forward(tr, d->t);
		f = tr->fill_code_pos++;
		tr->fill_sample_pos++;
	} else {
		if (d->left == 0) {
			if (tr->fill_sample_pos <= d->ws) {
				tr->fill_sample_pos = d->we;
			}
			uint32_t avail = fill_reverse_avail(tr, d->ws, d->we);
			uint32_t chunk = d->need - d->have;
			if (chunk > avail) chunk = avail;
			if (chunk > MLR_REV_CHUNK_SAMPLES) chunk = MLR_REV_CHUNK_SAMPLES;
			if (chunk == 0) {
				d->need = d->have;  /* nothing more to read */
				return false;
			}
			uint32_t decode_start = tr->fill_sample_pos - chunk;
			seek_fill_to(tr, d->t, decode_start);
			d->top = tr->fill_code_pos + chunk;
			tr->fill_code_pos = d->top;
			tr->fill_sample_pos = decode_start;
			d->left = chunk;
		}
		d->left--;
		f = --d->top;
	}
	flash_frame(d->audio, f, d->st, &d->l, &d->r);
	d->have++;
	return true;
}

/* Frame i read (i <= have): false if the preview's source ran out first. */
static inline bool prv_get(prv_rd_t *d, uint32_t i)
{
	while (d->have <= i)
		if (!prv_next(d)) return false;
	return true;
}

/* Wrap preview at a fractional speed (or off the beat): the frames playback
 * will hear past the wrap, interpolated as mix_track_frame() would. The
 * caller has put the fill reader at the start of the next cycle. */
static uint16_t render_wrap_preview(int t, uint16_t start_accum, bool rev)
{
	mlr_track_t *tr = &mlr_tracks[t];
	prv_rd_t d;
	memset(&d, 0, sizeof(d));
	d.tr = tr;
	d.audio = track_audio_xip(t);
	d.t = t;
	d.st = tr->channels > 1u;
	d.rev = rev;
	d.we = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	d.ws = tr->loop_active ? tr->loop_start_sample : 0;
	d.need = wrap_preview_source_span(tr->speed_frac, start_accum) + 2u;
	if (d.need > MLR_REV_CHUNK_SAMPLES) d.need = MLR_REV_CHUNK_SAMPLES;
	if (!prv_get(&d, 0)) return 0;

	uint32_t next_idx = 0;
	uint16_t accum = start_accum;
	int16_t last_l = d.l, last_r = d.r;
	for (uint16_t out = 0; out < MLR_SEEK_PREVIEW_SAMPLES; out++) {
		accum += tr->speed_frac;
		while (accum >= 256) {
			accum -= 256;
			if (prv_get(&d, next_idx)) {
				last_l = d.l;
				last_r = d.r;
				next_idx++;
			}
		}
		int16_t *pv = &tr->seek_preview[2u * out];
		if (accum == 0) {
			pv[0] = last_l;
			pv[1] = last_r;
		} else {
			/* the frame after `last`, or the last one there is */
			(void)prv_get(&d, next_idx);
			pv[0] = linear_interp_q8(last_l, d.l, (uint8_t)accum);
			pv[1] = d.st ? linear_interp_q8(last_r, d.r, (uint8_t)accum) : 0;
		}
	}

	return MLR_SEEK_PREVIEW_SAMPLES;
}

static void prepare_wrap_preview(int t)
{
	mlr_track_t *tr = &mlr_tracks[t];
	if (!tr->has_content || !tr->playing || tr->stop_pending) return;
#ifdef MLR_SIM
	if (mlr_sim_preview_hold && mlr_sim_preview_hold(t)) return;  /* core 1 late to it (sim wrapslate) */
#endif
	if (t == mlr_od_track) return;  /* overdub: no wrap crossfade */
	if (t == od_flush_track) return;  /* its last pass still landing (the preview reads one slot) */
	if (ring_rebase[t]) return;     /* core 0 is rebasing its ring counters */
	if (tr->fill_seek_pending || tr->seek_handoff_pending || tr->seek_xfade_active) return;
	uint32_t steps = integer_speed_steps(tr->speed_frac);
	uint8_t accum = (uint8_t)tr->speed_accum;  /* core 0 moves it: read once */

	uint32_t wrap_end   = tr->loop_active ? tr->loop_end_sample   : tr->length_samples;
	uint32_t wrap_start = tr->loop_active ? tr->loop_start_sample : 0;
	uint32_t source_span = steps ? MLR_SEEK_PREVIEW_SAMPLES * steps :
		wrap_preview_source_span(tr->speed_frac, accum);
	if (wrap_end <= wrap_start || wrap_end - wrap_start <= source_span) return;

	/* The preview is for the next wrap playback reaches, rendered with the
	 * rotation the fill used there (the fill is ahead, so it already wrapped). */
	uint32_t next_ring_idx, next_rot;
	if (!fill_rot_next_wrap(tr, &next_ring_idx, &next_rot)) return;

	if (tr->wrap_preview_ready &&
	    tr->wrap_preview_ring_idx == next_ring_idx &&
	    tr->wrap_preview_rot == next_rot &&
	    tr->wrap_preview_reverse == tr->reverse &&
	    tr->wrap_preview_start == wrap_start &&
	    tr->wrap_preview_end == wrap_end &&
	    tr->wrap_preview_speed_frac == tr->speed_frac)
		return;

	/* Core 0 must not start a crossfade from a half-rewritten preview. */
	tr->wrap_preview_ready = false;
	__dmb();

	uint32_t saved_code_pos = tr->fill_code_pos;
	uint32_t saved_sample_pos = tr->fill_sample_pos;
	uint32_t saved_rot = tr->fill_rot;
	tr->fill_rot = next_rot;

	uint16_t preview_count;
	if (steps && accum == 0) {
		if (tr->reverse) {
			tr->fill_sample_pos = wrap_end;
			preview_count = fill_wrap_preview_reverse(t, steps);
		} else {
			seek_fill_to(tr, t, wrap_start);
			preview_count = fill_wrap_preview_forward(t, steps);
		}
	} else {
		if (tr->reverse) {
			tr->fill_sample_pos = wrap_end;
			preview_count = render_wrap_preview(t, accum, true);
		} else {
			seek_fill_to(tr, t, wrap_start);
			preview_count = render_wrap_preview(t, accum, false);
		}
	}

	tr->fill_code_pos = saved_code_pos;
	tr->fill_sample_pos = saved_sample_pos;
	tr->fill_rot = saved_rot;

	tr->seek_preview_count = preview_count;
	tr->wrap_preview_accum = accum;
	tr->wrap_preview_ring_idx = next_ring_idx;
	tr->wrap_preview_rot = next_rot;
	tr->wrap_preview_reverse = tr->reverse;
	tr->wrap_preview_start = wrap_start;
	tr->wrap_preview_end = wrap_end;
	tr->wrap_preview_speed_frac = tr->speed_frac;
	/* Per-sample fast-skip threshold. The actual trigger fires within ~one
	 * sample of (wrap_end - source_span) for forward / (wrap_start + source_span)
	 * for reverse. Add a small guard band so accumulator drift / boundary
	 * fuzziness can't cause the pre-gate to miss the trigger window. */
	{
		uint32_t guard = (source_span >> 2) + 4u;
		uint32_t arm;
		if (tr->reverse) {
			arm = wrap_start + source_span + guard;
			if (arm > wrap_end) arm = wrap_end;
		} else {
			arm = (wrap_end > source_span + guard)
				? wrap_end - source_span - guard
				: 0u;
		}
		tr->wrap_preview_arm_playhead = arm;
	}
	__dmb();
	tr->wrap_preview_ready = (preview_count > 0);
	transition_update_track_state(tr);
}

/** Handle a pending seek: move the fill reader to the target, refill. */
static void handle_seek(int t)
{
	mlr_track_t *tr = &mlr_tracks[t];
	uint32_t target = tr->seek_target_sample;
	bool reverse_change = tr->seek_reverse_pending;
	bool target_reverse = reverse_change ? tr->seek_reverse_target : tr->reverse;
	bool start_pending = tr->seek_start_pending;
	/* Taken. A cut (loop, direction change) that comes in from here on is
	 * a new seek: it sets fill_seek_pending again, the prime fill below
	 * stops at it, and this one is not handed over (the new one replaces
	 * it; serve_seeks takes it next). Clearing the flag only after the
	 * preview, as before, lost such a cut's flag while the stale handoff
	 * went ahead with a prime cut short. */
	tr->seek_start_pending = false;
	tr->seek_serving = true;  /* the old place still plays until the handoff */
	__dmb();
	tr->fill_seek_pending = false;
	__dmb();

#ifdef MLR_PERF_PROFILING
	uint32_t start = time_us_32();
	mlr_perf_c1_doing = 3;
	mlr_perf.seek_count[t]++;
	mlr_perf_seek_count[t]++;
#endif
	/* A cut or loop/direction change starts a new cycle at the current CV. */
	tr->fill_rot = fill_latch_rot(tr);
	tr->rot_hist_n = 0;
	if (target_reverse) tr->fill_sample_pos = target;
	else                seek_fill_to(tr, t, target);

	uint32_t new_start;
	uint32_t handoff_playhead;
	uint32_t handoff_avail = 0;
	uint16_t handoff_accum = 0;
	if (start_pending) {
		uint32_t reserve = MLR_SEEK_PRIME_SAMPLES;
		uint32_t free_samples = pcm_ring_free(tr);
		if (free_samples < reserve) {
			uint32_t drop = reserve - free_samples;
			uint32_t avail = pcm_ring_avail(&tr->pcm);
			if (drop > avail) drop = avail;
			tr->pcm.r += drop;
			__dmb();
		}
		new_start = tr->pcm.w;
		handoff_playhead = target;
		tr->seek_preview_count = 0;
		fill_pcm_ring_limited_dir(t, MLR_SEEK_PRIME_SAMPLES, target_reverse);
		__dmb();
		handoff_avail = tr->pcm.w - new_start;
	} else {
		/* Make room for the prime. A fast track keeps its ring nearly full,
		 * so the new audio would get only the few free frames and run dry
		 * right after the handoff. Core 0 is still playing the old audio:
		 * keep MLR_SEEK_KEEP_SAMPLES of it and drop the rest from the write
		 * end (core 0 never reads that far before the handoff). */
		uint32_t r = tr->pcm.r;
		if (tr->pcm.w - r > MLR_SEEK_KEEP_SAMPLES) {
			tr->pcm.w = r + MLR_SEEK_KEEP_SAMPLES;
			__dmb();
		}
		/* The crossfade's new audio at the track's speed, as playback will
		 * go on from it (a 1x preview at 2x / 4x / 1/2x ... was a burst at
		 * the wrong pitch, then a jump to the right one at the handoff).
		 * An overdub track keeps the 1x one (its pass so far reads apart). */
		uint32_t ws, we;
		fill_region(tr, &ws, &we);
		uint32_t steps = integer_speed_steps(tr->speed_frac);
		uint16_t preview_count;
		if (steps == 1u || t == mlr_od_track || t == od_flush_track)
			preview_count = target_reverse ? fill_seek_preview_reverse(t) : fill_seek_preview_forward(t);
		else if (steps)
			preview_count = target_reverse ? fill_wrap_preview_reverse(t, steps)
			                               : fill_wrap_preview_forward(t, steps);
		else {
			/* fractional: the reader looks a frame or two ahead for the
			 * interpolation; put it right after the frames the preview used */
			preview_count = render_wrap_preview(t, 0, target_reverse);
			uint32_t span = wrap_preview_source_span(tr->speed_frac, 0);
			uint32_t len = we - ws, off = (target_reverse ? we - target : target - ws) + span;
			off %= len;
			/* reverse at the window's end (off 0): the same place as its
			 * start, where the reader wraps; we itself is not a playhead */
			if (target_reverse) tr->fill_sample_pos = off ? we - off : ws;
			else                seek_fill_to(tr, t, ws + off);
			handoff_accum = (uint16_t)(((uint32_t)MLR_SEEK_PREVIEW_SAMPLES * tr->speed_frac) & 0xFFu);
		}
		if (target_reverse) tr->fill_dec_synced = false;  /* reverse chunks moved the reader */
		tr->seek_preview_count = preview_count;
		tr->seek_xfade_pos = 0;
		handoff_playhead = tr->fill_sample_pos;
		/* the preview wraps lazily: it can end right at the wrap point,
		 * which is not a playhead (playhead == length) */
		if (!target_reverse && handoff_playhead >= we) handoff_playhead = ws;
		new_start = tr->pcm.w;
		fill_pcm_ring_limited_dir(t, MLR_SEEK_PRIME_SAMPLES, target_reverse);
		__dmb();
		handoff_avail = tr->pcm.w - new_start;
	}

	if (tr->fill_seek_pending) {
		/* a new seek came in meanwhile: it replaces this one (a direction
		 * change pending stays pending, for it) */
		tr->seek_serving = false;
#ifdef MLR_PERF_PROFILING
		mlr_perf_c1_doing = 0;
#endif
		return;
	}

	if (reverse_change) {
		tr->seek_handoff_reverse_pending = true;
		tr->seek_handoff_reverse_target = target_reverse;
		tr->seek_reverse_pending = false;
		PERF_NOTE_REVERSE_HANDOFF(t, handoff_avail);
	} else {
		tr->seek_handoff_reverse_pending = false;
	}
	
	tr->seek_handoff_r = new_start;
	tr->seek_handoff_playhead = handoff_playhead;
	tr->seek_handoff_speed_accum = handoff_accum;
	tr->seek_handoff_start_pending = start_pending;
	__dmb();
	tr->seek_handoff_pending = true;
	__dmb();
	tr->seek_serving = false;
	transition_update_track_state(tr);

#ifdef MLR_PERF_PROFILING
	uint32_t elapsed = time_us_32() - start;
	mlr_perf_c1_doing = 0;
	perf_update_max(&mlr_perf.seek_max_us, elapsed);
	perf_update_max(&mlr_perf_seek_max_us, elapsed);
#endif
}

/* Serve every pending seek, the most urgent first: a playing track with
 * the least of its old audio left (ring time at its speed: the old place
 * plays on until the handoff, and its ring isn't refilled meanwhile) runs
 * dry first; a start (silent until the handoff) goes last. Each takes a
 * prime fill (~1.8 ms for a stereo one on the card): in index order a 4x
 * track's cut waited behind the others' and its old ring ran dry (the
 * card's monkey; the sim's recalls with a slow core-1 loop). A cut that
 * ended an overdub waits until the new audio is in flash (until then its
 * last pages are still in the ring); a ring being rebased waits too.
 * Called at the start of mlr_io_task and between its refills, so a cut
 * that comes in meanwhile waits for one refill at most, not all of them.
 *
 * Bounded (the card's fifth monkey run): a pattern replaying recalls sent
 * a cut every few ms, each served before any refill (a newer one too,
 * at once), so core 1 stayed 118 ms in one mlr_io_task call priming cuts
 * while the rings of the tracks no cut was pending on ran dry. Now:
 * - a ring that is due (refill_due: less than SEEK_YIELD_US left at its
 *   speed) is refilled first: a cut waits silent (seek_wait_check), a ring
 *   running dry clicks;
 * - at most SEEKS_PER_CALL primes per mlr_io_task call (a recall cuts every
 *   track once); a cut that comes in after waits for the next call. */
#define SEEK_YIELD_US  12000u
#define SEEKS_PER_CALL MLR_NUM_TRACKS
static uint8_t seeks_this_call;

/* A playing track the refill below can take whose ring holds less than
 * SEEK_YIELD_US at its speed (the refill's own test, mlr_io_task step 3). */
static bool refill_due(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (!tr->has_content || !tr->playing || (tr->fill_seek_pending && !od_seek_held(t)) ||
		    tr->seek_handoff_pending || tr->seek_xfade_active || ring_rebase[t]) continue;
		uint32_t need = (uint32_t)(((uint64_t)SEEK_YIELD_US * MLR_SAMPLE_RATE_HZ / 1000000u * tr->speed_frac) >> 8);
		if (tr->pcm.w - tr->pcm.r < need) return true;
	}
	return false;
}

/* A cut or a start waits for its prime (serve_seeks). */
static inline __attribute__((always_inline)) bool seek_waiting(void)
{
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		if (tr->fill_seek_pending && !od_seek_held(t) && !ring_rebase[t] && !tr->seek_xfade_active) return true;
	}
	return false;
}

static void serve_seeks(void)
{
	for (;;) {
		int best = -1;
		uint32_t best_avail = 0, best_speed = 1;
		bool best_start = true;
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			const mlr_track_t *tr = &mlr_tracks[t];
			/* a crossfade still under way reads the preview and hands over
			 * with the handoff fields: the seek waits for its end */
			if (!tr->fill_seek_pending || od_seek_held(t) || ring_rebase[t] || tr->seek_xfade_active) continue;
			bool start = tr->seek_start_pending || !tr->playing;
			uint32_t avail = tr->pcm.w - tr->pcm.r;
			uint32_t speed = tr->speed_frac ? tr->speed_frac : 1u;
			if (best >= 0 && start && !best_start) continue;
			if (best < 0 || (best_start && !start) ||
			    (uint64_t)avail * best_speed < (uint64_t)best_avail * speed) {
				best = t;
				best_avail = avail;
				best_speed = speed;
				best_start = start;
			}
		}
		if (best < 0) return;
		if (seeks_this_call >= SEEKS_PER_CALL || refill_due()) {
			PERF_COUNT(seek_yields);
			return;
		}
		seeks_this_call++;
		handle_seek(best);
	}
}

/* ---- Erase hold-off (core 1) ------------------------------------------
 * A plain sector erase blocks core 1 for its whole length (48-58 ms on the
 * card's chip, measured; the first card run underran with a 45 ms guard),
 * so no playback ring is refilled meanwhile. A track that was just cut has
 * an almost empty ring and would run dry. Before any erase, require every
 * playing track to hold enough for the erase at its speed (a mono ring at
 * 4x, see rings_low; erase4_us, as
 * measured, plus a margin); otherwise skip the erase this pass and keep
 * refilling. Capped so background work is never held for long.
 * A stereo ring at 4x holds 48 ms, so the need is also capped at 15/16 of
 * the ring (what the refill can reach): with plain erases (no erase
 * suspend) such a track still runs dry for the rest of the erase. */
#define ERASE4_FLOOR_US     58000u  /* the card chip's slowest 4 KB erase seen */
#define ERASE4_CEIL_US     200000u
#define ERASE_MARGIN_US     12000u  /* the refills of the others first, a wrap crossfade (no refill) */
#define ERASE_HOLD_MAX_US 1000000u  /* then erase anyway (counted: erase_forced) */

static bool     erase_holding = false;
static uint32_t erase_hold_since_us;
static uint32_t erase4_us = ERASE4_FLOOR_US;  /* a plain 4 KB erase as measured (rises at once, decays slowly) */
/* A plain erase ran in this io_task call: the rings were checked before it
 * and nothing refilled them since, so a second one (a clear's last header
 * then the spare's next sector) waits for the next call. */
static bool     erased_this_call;

/* A playing track holds less than guard_us of audio at its speed; a mono
 * ring at 4x, the top speed, whatever its speed: a speed key, the Main knob
 * or Audio In 2 takes a track to 4x at once, mid-erase too (MLRws Mono's
 * card monkey seed 4182: a 1x ring met the 1x guard, a speed key 3 ms into
 * the erase left it 20 ms at 4x, and it ran dry). A full mono ring holds
 * 76 ms at 4x, so even a plain erase's guard (70 ms at the floor: 8960
 * frames) fits under the 15/16 cap; the refill keeps the rings near full
 * (mlr_io_task step 3), so this rarely holds an erase. A stereo ring is
 * counted at its speed: at 4x it holds only 38 ms (35.6 ms at the cap), so
 * a 4x guard would ask 63-94% of every stereo ring for each run of
 * deadline slices (the sim's stereoodrush on 2.25 s takes landed a pass
 * fewer before its page ring overflowed); kept near full, a stereo ring
 * taken to 4x holds what one already at 4x holds. */
static bool rings_low(uint32_t guard_us)
{
	bool low = false;
	uint32_t guard_frames = (uint32_t)((uint64_t)guard_us * MLR_SAMPLE_RATE_HZ / 1000000u);
	for (int t = 0; t < MLR_NUM_TRACKS && !low; t++) {
		const mlr_track_t *tr = &mlr_tracks[t];
		/* a start handed over but not yet taken (not playing yet) plays
		 * from its prime as soon as core 0 takes it (MLRws Mono's card
		 * monkey: a 30 ms erase after a start at 4x outlasted its prime) */
		if (!tr->has_content || (!tr->playing && !tr->seek_handoff_pending)) continue;
		/* counters mid-rebase (once in hours, for a block): can't be read,
		 * so wait the block out */
		if (ring_rebase[t]) { low = true; break; }
		/* A cut still pending here waits for this flush (one that ended an
		 * overdub): it can't land until the flush is done, so holding the
		 * erase would only hold it longer (the ring refills meanwhile, from
		 * the old place). */
		if (tr->fill_seek_pending && od_seek_held(t)) continue;
		/* Mid-cut the read index still points at the old audio until the
		 * handoff/crossfade jumps it to seek_handoff_r; count from there. */
		uint32_t r = (tr->seek_handoff_pending || tr->seek_xfade_active) ? tr->seek_handoff_r : tr->pcm.r;
		uint32_t avail = tr->pcm.w - r;
		uint32_t need = (guard_frames * (tr->channels > 1u ? tr->speed_frac : 1024u)) >> 8;
		uint32_t cap = (ring_size(tr) * 15u) >> 4;
		if (need > cap) need = cap;
		if (avail < need) low = true;
	}
	return low;
}

/* True if the erase should wait. urgent = the data behind it can't wait.
 * Low: a playing track holds less than guard_us of audio at its speed. */
static bool ring_hold_off(bool urgent, uint32_t guard_us)
{
	bool low = rings_low(guard_us);
	uint32_t now = time_us_32();
	if (low && !urgent) {
		if (!erase_holding) {
			erase_holding = true;
			erase_hold_since_us = now;
#ifdef MLR_PERF_PROFILING
			mlr_perf_erase_holds++;
#endif
		}
		if (now - erase_hold_since_us < ERASE_HOLD_MAX_US)
			return true;
		/* Held too long (a track cut over and over never fills): erase
		 * now, and the next ones too while the rings stay low (still
		 * holding), else a long erase would take minutes. */
		PERF_COUNT(erase_forced);
		return false;
	}
#ifdef MLR_PERF_PROFILING
	if (erase_holding && now - erase_hold_since_us > mlr_perf_erase_hold_max_us)
		mlr_perf_erase_hold_max_us = now - erase_hold_since_us;
#endif
	erase_holding = false;
	return false;
}

static bool erase_hold_off(bool urgent)
{
	if (erased_this_call) return true;
	return ring_hold_off(urgent, erase4_us + ERASE_MARGIN_US);
}

/* ---- Background erase (core 1) ----------------------------------------
 * The spare is erased ahead of what will be written into it (a take, a
 * copy, an overdub pass). With MLR_ERASE_SUSPEND, once flash_sus.c has set
 * the chip up, each erase runs in the background in ERASE_SLICE_US slices:
 * between slices it is suspended, XIP is back on and the refills read
 * flash as usual, so no erase holds the playback rings off for its
 * 40-240 ms, and 32 / 64 KB blocks (a fifth of the time per byte) can be
 * used where nothing waits for the spare page by page. While an erase is
 * in flight (started, not done) nothing else writes flash (the chip
 * refuses a program meanwhile): every other flash write waits for
 * bg_busy() to clear. Nothing reads the block being erased: it is in the
 * spare, which no track plays from, and an overdub pass reads back only
 * the pages it wrote, behind the erase. Without the driver
 * (MLR_ERASE_SUSPEND 0, or it failed) the spare is erased 4 KB at a time
 * with plain blocking erases, held off while a playback ring is low.
 * The other erases (a header sector for a clear or a header rewrite, a
 * scene sector) run in the background too (sector_erase_job): nothing
 * reads those sectors meanwhile, and the job waits until it is done. */
#define ERASE_SLICE_US        2000u  /* erase time per slice (XIP and core-1 interrupts off) */
#define ERASE_SLICE_GUARD_US  8000u  /* a slice waits while a playback ring holds less (at its speed) */

/* Erase timing as core 1 sees it, for take_admit (od_erase_bps) and the
 * spare's erase size (spare_erase_len): a 4 KB
 * erase from start to done (wall time, the slices and what core 1 did
 * between them), and a page program. Each rises at once and decays
 * slowly, never below the chip's typical time with some slack. A 32 / 64 KB
 * erase is taken as the chip's typical time, scaled as the 4 KB one. */
#define OD_E4_FLOOR_US     50000u
#define OD_E4_INIT_US      60000u
#define OD_PROG_FLOOR_US    1000u
#define OD_E32_US         170000u
#define OD_E64_US         240000u
#define OD_BIG_SLACK_US    20000u
static uint32_t od_e4_us = OD_E4_INIT_US;  /* until measured */
static uint32_t od_prog_us = OD_PROG_FLOOR_US;

#ifdef MLR_SIM
#define FLASH_OP_US(t0) ((void)(t0), mlr_sim_flash_last_us)  /* the simulated chip's time */
#else
#define FLASH_OP_US(t0) (time_us_32() - (t0))
#endif

static void od_rate_note(uint32_t *est, uint32_t us, uint32_t floor)
{
	if (us < floor) us = floor;
	if (us > *est) *est = us;
	else *est -= (*est - us) >> 4;
	od_erase_bps = (uint32_t)(4096000000ull / od_e4_us);
	od_prog_us_c0 = od_prog_us;
}

static void spare_erased(uint32_t off, uint32_t len);

#if MLR_ERASE_SUSPEND
static int8_t   sus_ok = -1;    /* driver usable: 1 yes, 0 no (plain erases), -1 not set up yet */
static uint8_t  sus_reinits;    /* window set again after a range error (the rig's driver test sets its own) */
static bool     bge_on;         /* an erase is in flight (running or suspended) */
static bool     bge_job;        /* ...of a header or scene sector (sector_erase_job), not the spare's */
static uint32_t bge_off, bge_len, bge_t0;
static uint16_t bge_slices;     /* slices the erase in flight has had */
static uint16_t bge_pds_pages;  /* overdub pages programmed in its suspends (od_pds) */
/* Share of core 1's wall time (%) that went neither to the spare's erase
 * nor to the pages programmed in its suspends while a block was in flight
 * (the refills, mostly): rises at once, decays slowly (bge_end). */
static uint8_t  bge_other_pct = 40u;
/* Deadline slices (bg_service): up to BGE_DEADLINE_MAX more slices a call,
 * while every playback ring holds BGE_DEADLINE_GUARD_US and no cut waits;
 * on schedule = done
 * with BGE_DEADLINE_SHARE_PCT of the page ring's room used. */
#define BGE_DEADLINE_MAX        6u
#define BGE_DEADLINE_GUARD_US   24000u  /* as BGE_EXTRA_GUARD_US: 12 ms underran monkey seeds 278, 496 (latency on) */
#define BGE_DEADLINE_SHARE_PCT  70u
#define BGE_CHIP_E4_US          58000u   /* the chip's slowest erases (tools/sim/sim_timing.h) */
#define BGE_CHIP_E32_US        175000u
#define BGE_CHIP_E64_US        245000u
static uint32_t bge_gap_us = 4000u;  /* core 1 between two bg_service calls, slices left out (rises at once, decays) */
static uint32_t bge_call_t0;         /* time_us_32 at the last call with an erase in flight */
static uint16_t bge_call_slices;     /* slices it ran */
static bool     bge_call_seen;

/* Set the driver up at the first erase (core 1, chip idle): erases only in
 * the scene sectors and the slots. Not on a chip smaller than the build
 * (nothing is written). If the driver refuses (a chip or boot2 setup it
 * doesn't know), every erase is plain, counted as a fallback.
 * The cold paths here run with XIP on (no erase running), so they stay in
 * flash; what runs between an erase start and its slice is RAM code. */
static bool __attribute__((noinline)) MLR_COLD_FUNC sus_ready(void)
{
	if (sus_ok < 0) {
		sus_ok = !mlr_flash_too_small &&
		         flash_sus_init(MLR_SCENE_OFFSET, MLR_SLOT_OFFSET(MLR_NUM_SLOTS)) == FLASH_SUS_OK;
#ifdef MLR_PERF_PROFILING
		if (!sus_ok && !mlr_flash_too_small) mlr_perf_bg_fallbacks++;
#endif
	}
	return sus_ok > 0;
}

/* The erase in flight is done. */
static void __attribute__((noinline)) MLR_COLD_FUNC bge_end(void)
{
	bge_on = false;
	bge_big = false;
	sus_reinits = 0;
	/* the wall time (what else core 1 did between the slices included),
	 * as the 4 KB erase it stands for: a big block takes the chip
	 * OD_E32_US / OD_E64_US, not 8 or 16 times a 4 KB erase */
	uint32_t wall = time_us_32() - bge_t0;
	SIM_TRACE("E-", bge_len, wall);
	if (!bge_job && wall) {
		uint32_t busy = (uint32_t)bge_slices * ERASE_SLICE_US + (uint32_t)bge_pds_pages * od_prog_us;
		uint32_t pct = busy < wall ? (wall - busy) * 100u / wall : 0u;
		if (pct > 80u) pct = 80u;
		if (pct > bge_other_pct) bge_other_pct = (uint8_t)pct;
		else bge_other_pct -= (uint8_t)((bge_other_pct - pct + 7u) >> 3);
	}
	if (bge_len == 65536u) wall = (uint32_t)((uint64_t)wall * OD_E4_FLOOR_US / OD_E64_US);
	else if (bge_len == 32768u) wall = (uint32_t)((uint64_t)wall * OD_E4_FLOOR_US / OD_E32_US);
	od_rate_note(&od_e4_us, wall, OD_E4_FLOOR_US);
#ifdef MLR_PERF_PROFILING
	mlr_perf_bg_erases++;
#endif
	if (bge_job) bge_job = false;  /* the job sees its sector blank */
	else spare_erased(bge_off, bge_len);
}

/* The driver refused or failed: let whatever is in flight finish (blocking)
 * and go on with plain erases. A range error (the rig's driver test left
 * its own window) sets ours again, a few times at most. The block counts
 * as not erased: it is checked again. */
static void __attribute__((noinline)) MLR_COLD_FUNC bge_fail(int r)
{
#ifdef MLR_PERF_PROFILING
	mlr_perf_c1_doing = 1;  /* (a blocking wait: shows in the drop / underrun context) */
#endif
	if (flash_sus_state() != FLASH_SUS_IDLE) flash_sus_finish();
#ifdef MLR_PERF_PROFILING
	mlr_perf_c1_doing = 0;
#endif
	bge_on = false;
	bge_big = false;
	bge_job = false;
	if (r == FLASH_SUS_E_RANGE && sus_reinits < 4u) {
		sus_reinits++;
		sus_ok = -1;
		return;
	}
	sus_ok = 0;
#ifdef MLR_PERF_PROFILING
	mlr_perf_bg_fallbacks++;
#endif
}

/* One slice of the erase in flight (flash_guard.c finishes it first if an
 * SDK write comes along: then it is done). */
static void bge_slice(void)
{
	if (flash_sus_state() == FLASH_SUS_IDLE) {
		bge_end();
		return;
	}
	bge_slices++;
	IO_CALL_EST(ERASE_SLICE_US);
#ifdef MLR_PERF_PROFILING
	mlr_perf_c1_doing = 1;
#endif
	int r = flash_sus_run(ERASE_SLICE_US);
#ifdef MLR_PERF_PROFILING
	mlr_perf_c1_doing = 0;
#endif
	if (r == FLASH_SUS_DONE) bge_end();
	else if (r != FLASH_SUS_PAUSED) bge_fail(r);
}
#endif

/* An erase is in flight: no other flash write until it is done. */
static inline bool bg_busy(void)
{
#if MLR_ERASE_SUSPEND
	return bge_on;
#else
	return false;
#endif
}

#if MLR_ERASE_SUSPEND
/* Start a background erase of [off, off + len) and run its first slice
 * (the driver is up). */
static void bge_start(uint32_t off, uint32_t len, bool job)
{
	flash_sus_kind_t k = len == 65536u ? FLASH_SUS_64K : len == 32768u ? FLASH_SUS_32K : FLASH_SUS_4K;
	bge_t0 = time_us_32();
	int r = flash_sus_erase_start(off, k);
	if (r != FLASH_SUS_BUSY) {
		bge_fail(r);
		return;
	}
	/* running with XIP off: straight on to its first slice (RAM code) */
	bge_on = true;
	bge_job = job;
	bge_off = off;
	bge_len = len;
	bge_slices = 0;
	bge_pds_pages = 0;
	if (len > MLR_SECTOR_SIZE)
		bge_big_until = bge_t0 + (uint32_t)((uint64_t)(len == 65536u ? OD_E64_US : OD_E32_US) * od_e4_us / OD_E4_FLOOR_US) +
		                OD_BIG_SLACK_US;
	__dmb();
	bge_big = len > MLR_SECTOR_SIZE;
	SIM_TRACE(job ? "E+job" : "E+", (off - MLR_SLOT_OFFSET(mlr_spare_slot)) | (len >> 12), page_ring_used_pages());
	bge_slice();
}
#endif

/* A plain (blocking) 4 KB erase, timed for the hold-off (erase4_us). */
static void plain_erase4(uint32_t off)
{
	uint32_t t0 = time_us_32();
	PERF_FLASH_ERASE(off, MLR_SECTOR_SIZE);
	uint32_t us = FLASH_OP_US(t0);
	if (us < ERASE4_FLOOR_US) us = ERASE4_FLOOR_US;
	if (us > ERASE4_CEIL_US) us = ERASE4_CEIL_US;
	if (us > erase4_us) erase4_us = us;
	else erase4_us -= (erase4_us - us) >> 4;
	od_rate_note(&od_e4_us, us, OD_E4_FLOOR_US);
	erased_this_call = true;
}

/* Erase [off, off + len) of the spare (len 4, 32 or 64 KB, aligned): in the
 * background when the driver is up (its first slice now), else 4 KB now
 * with a plain erase, unless a playback ring is low (urgent: the data
 * waiting for it can't wait). */
static void bg_erase(uint32_t off, uint32_t len, bool urgent)
{
#if MLR_ERASE_SUSPEND
	if (sus_ready()) {
		bge_start(off, len, false);
		return;
	}
#endif
	(void)len;
	if (erase_hold_off(urgent)) return;
	plain_erase4(off);
	spare_erased(off, MLR_SECTOR_SIZE);
}

/* Erase the 4 KB sector at off that isn't the spare's (a header sector for
 * a clear or a header rewrite, a scene sector). True once it reads blank;
 * false: not yet, call again (an erase is in flight, ours or the spare's,
 * or a playback ring is too low for a plain one). In the background when
 * the driver is up, so it never holds the rings off. In flash: a few per
 * clear, rewrite or save. */
static bool __attribute__((noinline)) MLR_COLD_FUNC sector_erase_job(uint32_t off)
{
	if (bg_busy()) return false;
	if (sector_blank(off)) return true;
#if MLR_ERASE_SUSPEND
	if (sus_ready()) {
		if (!ring_hold_off(false, ERASE_SLICE_GUARD_US)) bge_start(off, MLR_SECTOR_SIZE, true);
		return false;
	}
#endif
	if (erase_hold_off(false)) return false;
	plain_erase4(off);
	return true;
}

/* ---- Spare erase (core 1) ---------------------------------------------
 * The spare is erased from the start of its audio up to what may hold data
 * (slot_dirty), its header sector last: spare_runway, the audio erased so
 * far, is how far an overdub pass may write into it. A header left there
 * (the slot's old take) is older than its track's own, so it can wait.
 * Sectors that read blank are skipped. */
enum { ERASE_FREE = 0, ERASE_PASS, ERASE_WAIT };  /* see spare_erase_len */

static void spare_runway_update(void)
{
	spare_runway = spare_erase_pos >= slot_dirty[mlr_spare_slot] ? MLR_AUDIO_SIZE
	             : spare_erase_pos - MLR_HEADER_SIZE;
}

/* [off, off + len) of the spare is erased: the next block, or its header
 * sector (any time: an overdub pass lands before the rest is erased). */
static void spare_erased(uint32_t off, uint32_t len)
{
	uint32_t rel = off - MLR_SLOT_OFFSET(mlr_spare_slot);
	if (rel == 0) spare_hdr_left = false;
	else if (rel == spare_erase_pos) spare_erase_pos += len;
	spare_runway_update();
}

/* The spare's erase is past everything that may hold data. */
static bool spare_erase_done(void)
{
	return !spare_hdr_left && spare_erase_pos >= slot_dirty[mlr_spare_slot];
}

/* ---- Pages in the erase's suspends (core 1) ----------------------------
 * The W25Q128JV takes a page program during an erase suspend, outside the
 * block being erased. So an overdub pass's pages go on into the spare
 * below its erase while a 32 / 64 KB block is in flight (flash_sus
 * program_page between the slices), not only once it is done: the page
 * ring holds only what comes while the writer is right behind the erase
 * (the first block of each pass, after the junction), not every block's
 * whole erase time, so the erase can use 64 KB blocks throughout a stereo
 * pass (a fifth less chip time per byte than 32 KB: what lets the chip
 * keep up with 96 KB/s and busy playback; card monkey seed 44). A chip
 * that refuses or ignores one (pds_off) has its pages wait for the erase,
 * as before, from then on. The erase plans on it (od_ahead_pages: 64 KB
 * blocks, the deadline) only once a page has gone in that way since boot
 * (pds_seen): until then the pages it tries are a bonus, so a chip that
 * refuses the first one costs nothing (planned on, the first 64 KB block
 * would overflow the ring). */
#if MLR_ERASE_SUSPEND
static bool pds_off, pds_seen;
#endif

static inline bool od_pds(void)
{
#if MLR_ERASE_SUSPEND
	return sus_ok > 0 && !pds_off;
#else
	return false;
#endif
}

/* od_pds, and a page has gone in that way since boot: the erase may plan
 * on it. */
static inline bool od_pds_planned(void)
{
#if MLR_ERASE_SUSPEND
	return pds_seen && od_pds();
#else
	return false;
#endif
}

/* Pages of the pass the writer may still program before it reaches the
 * spare's erase, at most a ring. */
static uint32_t od_runway_pages(void)
{
	if (od_flush_track < 0 || spare_runway <= od_done) return 0;
	uint32_t a = (spare_runway - od_done) / MLR_PAGE_SIZE;
	return a < MLR_PAGE_RING_COUNT ? a : MLR_PAGE_RING_COUNT;
}

/* Those the erase may plan on going in while a block is in flight. */
static uint32_t __attribute__((noinline)) MLR_COLD_FUNC od_ahead_pages(void)
{
	return od_pds_planned() ? od_runway_pages() : 0u;
}

/* Queued pages that wait for the erase in flight (the rest can go now). */
static uint32_t od_blocked_pages(void)
{
	uint32_t used = page_ring_used_pages(), a = od_ahead_pages();
	return used > a ? used - a : 0u;
}

/* With od_pds, a block of chip time chip_us may start ahead of a pass (or
 * a take: no pages in its suspends) with room pages of the ring free: the
 * writer programs the runway ahead of it (od_ahead_pages) in its suspends,
 * then waits; what comes meanwhile must fit. The block takes its chip time
 * and those programs, stretched by core 1's other work as the last blocks
 * saw it (bge_other_pct), plus slack. Unlike erase_wait_pages, the
 * programs count by the runway, not by the block's size (a 64 KB block
 * right behind a 32 KB one, the writer caught up: card monkey seed 1243). */
static bool __attribute__((noinline)) MLR_COLD_FUNC pds_wait_ok(uint32_t chip_us, uint32_t room)
{
#if MLR_ERASE_SUSPEND
	uint32_t a = od_ahead_pages();
	if (!a) return false;
	uint64_t us = ((uint64_t)chip_us + (uint64_t)a * od_prog_us) * 100u / (100u - bge_other_pct) + OD_BIG_SLACK_US;
	uint64_t pages = (us * (MLR_SAMPLE_RATE_HZ * 3u / 2u) * rec_channels / 1000000u + MLR_PAGE_SIZE - 1u) / MLR_PAGE_SIZE;
	return pages <= (uint64_t)room;  /* (room counts the runway: spare_erase_len) */
#else
	(void)chip_us; (void)room;
	return false;
#endif
}

/* Program an overdub page into the spare with its erase suspended (od_pds,
 * an erase in flight). True: done (read back right, or given up after
 * three tries as program_page_verified does). False: the chip refused or
 * ignored it (the page reads blank): pds_off, the page waits for the
 * erase. */
static bool __attribute__((noinline)) MLR_COLD_FUNC pds_program(uint32_t off, const uint8_t *data)
{
#if MLR_ERASE_SUSPEND
	const uint8_t *flash = (const uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
	for (int attempt = 0; attempt < 3; attempt++) {
#ifdef MLR_PERF_PROFILING
		mlr_perf_c1_doing = 2;
#endif
		int r = flash_sus_program_page(off, data);
#ifdef MLR_PERF_PROFILING
		mlr_perf_c1_doing = 0;
#endif
		if (memcmp(flash, data, MLR_PAGE_SIZE) == 0) {
			bge_pds_pages++;
			pds_seen = true;
			return true;
		}
		bool blank = true;
		for (int i = 0; i < MLR_PAGE_SIZE && blank; i++) blank = flash[i] == 0xFF;
		if (r != FLASH_SUS_OK || (attempt == 0 && blank)) {
			pds_off = true;
#ifdef MLR_PERF_PROFILING
			mlr_perf_bg_fallbacks++;  /* (the rig's E0: counted as a fallback) */
#endif
			SIM_TRACE("pdsoff", off, r);
			return false;
		}
		mlr_flash_verify_retries++;
	}
	mlr_flash_verify_failures++;
	return true;
#else
	(void)off; (void)data;
	return false;
#endif
}

#if MLR_ERASE_SUSPEND
/* Time to the overdub track's next wrap (us), where core 0 decides on a
 * pass; no session: no limit. */
static uint32_t od_wrap_us(void)
{
	int t = mlr_od_track;
	if (t < 0) return UINT32_MAX;
	const mlr_track_t *tr = &mlr_tracks[t];
	uint32_t left = tr->length_samples > tr->playhead ? tr->length_samples - tr->playhead : 0;
	return (uint32_t)((uint64_t)left * 1000000u / MLR_SAMPLE_RATE_HZ);
}
#endif

#if MLR_ERASE_SUSPEND
/* Pages that arrive while an erase of chip time e_us runs (as core 1 sees
 * it: the measured 4 KB rate, od_e4_us, scaled, plus slack), when a pass
 * or a take writes behind it: no page can be programmed until it is done,
 * so they wait in the page ring. 1x, the channels being packed. */
static uint32_t erase_wait_pages(uint32_t e_us)
{
	uint32_t us = (uint32_t)((uint64_t)e_us * od_e4_us / OD_E4_FLOOR_US);
	/* at most 1 + BGE_DEADLINE_MAX slices a call, core 1's other work
	 * (bge_gap_us) between the calls */
	uint32_t paced = e_us + (uint32_t)((uint64_t)e_us * bge_gap_us / ((1u + BGE_DEADLINE_MAX) * ERASE_SLICE_US));
	if (paced > us) us = paced;
	us += OD_BIG_SLACK_US;
	uint32_t bytes = (uint32_t)((uint64_t)us * (MLR_SAMPLE_RATE_HZ * 3u / 2u) * rec_channels / 1000000u);
	return (bytes + MLR_PAGE_SIZE - 1u) / MLR_PAGE_SIZE;
}

/* 4 KB erases (as measured, od_e4_us) clear less than the pass or take
 * writes, with a quarter to spare for the page programs: they only fall
 * further behind, the page ring fills and overflows. */
static bool erase4_too_slow(void)
{
	uint32_t vw = (MLR_SAMPLE_RATE_HZ * 3u / 2u) * rec_channels;
	return (uint64_t)MLR_SECTOR_SIZE * 1000000u * 4u < (uint64_t)vw * od_e4_us * 5u;
}
#endif

/* The spare's next erase at flash offset off, up to end: 64 or 32 KB
 * (aligned, inside [off, end)) when the driver runs it in the background
 * and the mode allows, else 4 KB. 64 KB clears ~4x as many bytes per
 * second as 4 KB, which a stereo pass (96 KB/s) needs to keep up.
 * ERASE_PASS: a pass or a take writes behind the erase, its pages waiting
 * in the page ring meanwhile: a big block only if the ring holds what is
 * queued (used pages) plus what comes during it (erase_wait_pages), with
 * OD_RING_MARGIN pages to spare; if 4 KB erases can't keep up with it
 * (erase4_too_slow: a stereo pass, or the 4 KB time measured high, which
 * may be stale), 32 KB where aligned even past that estimate, as the one
 * chance to keep up. ERASE_WAIT: an overdub waits for its first
 * pass; a big block only if it is done before that wrap (one still running
 * there holds the pass's pages), else none (0) at a 32 KB boundary.
 * ERASE_FREE: any. */
#define OD_RING_MARGIN 8u
static uint32_t spare_erase_len(uint32_t off, uint32_t end, int mode, uint32_t used)
{
#if MLR_ERASE_SUSPEND
	if (!sus_ready()) return MLR_SECTOR_SIZE;  /* (set up here: the first erase after boot is big too) */
	uint32_t budget = mode == ERASE_WAIT ? od_wrap_us() : UINT32_MAX;
	uint32_t room = used + OD_RING_MARGIN < MLR_PAGE_RING_COUNT ? MLR_PAGE_RING_COUNT - OD_RING_MARGIN - used : 0u;
	/* (pages programmed in the erase's suspends meanwhile, od_pds) */
	if (mode == ERASE_PASS) room += od_ahead_pages();
	if ((off & 0xFFFFu) == 0 && end - off >= 65536u &&
	    (uint64_t)OD_E64_US * od_e4_us / OD_E4_FLOOR_US + OD_BIG_SLACK_US < budget &&
	    (mode != ERASE_PASS || erase_wait_pages(OD_E64_US) <= room || pds_wait_ok(BGE_CHIP_E64_US, room)))
		return 65536u;
	if ((off & 0x7FFFu) == 0 && end - off >= 32768u &&
	    (uint64_t)OD_E32_US * od_e4_us / OD_E4_FLOOR_US + OD_BIG_SLACK_US < budget &&
	    (mode != ERASE_PASS || erase_wait_pages(OD_E32_US) <= room || pds_wait_ok(BGE_CHIP_E32_US, room) ||
	     erase4_too_slow()))
		return 32768u;
	/* Waiting for the first pass, too close to the wrap for a big block:
	 * none rather than 4 KB, which would leave the pass 4 KB erases up to
	 * the next 32 KB boundary (monkey seed 12761, stereo). */
	if (mode == ERASE_WAIT && (off & 0x7FFFu) == 0 && end - off >= 32768u) return 0;
#else
	(void)off; (void)end; (void)mode; (void)used;
#endif
	return MLR_SECTOR_SIZE;
}

/* One step of the spare's erase (nothing in flight): skip blank sectors (a
 * few per call), start the next erase. Once done, a Dirty spare is Ready;
 * one an overdub pass writes stays its target. Core 1 with XIP on: in
 * flash. */
static void __attribute__((noinline)) MLR_COLD_FUNC spare_erase_step(int mode, bool urgent)
{
	uint32_t used = page_ring_used_pages();
	if (bg_busy()) return;
	uint8_t s = mlr_spare_slot;
	uint32_t base = MLR_SLOT_OFFSET(s);
	/* Trim blank sectors off the end of what may hold data, a few per
	 * call, until one holds some (after boot every slot counts as dirty to
	 * its end): less to erase, and take_admit sees the real extent. Only
	 * past the erase, where nothing writes (a take behind the erase writes
	 * below it). */
	for (int n = 0; n < 2 && spare_trim; n++) {
		uint32_t e = (slot_dirty[s] + MLR_SECTOR_SIZE - 1u) & ~(uint32_t)(MLR_SECTOR_SIZE - 1u);
		if (e > MLR_TRACK_FLASH_SIZE) e = MLR_TRACK_FLASH_SIZE;
		if (e < spare_erase_pos + MLR_SECTOR_SIZE || !sector_blank(base + e - MLR_SECTOR_SIZE)) {
			spare_trim = false;
			break;
		}
		slot_dirty[s] = e - MLR_SECTOR_SIZE;
		spare_runway_update();
	}
	uint32_t end = (slot_dirty[s] + MLR_SECTOR_SIZE - 1u) & ~(uint32_t)(MLR_SECTOR_SIZE - 1u);
	if (end > MLR_TRACK_FLASH_SIZE) end = MLR_TRACK_FLASH_SIZE;
	for (int n = 0; n < 8; n++) {
		if (spare_erase_done()) {
			/* (a take writing behind the erase keeps it until it lands) */
			if (spare_state == SPARE_DIRTY && !rec_behind) {
				slot_dirty[s] = 0;
				spare_runway_update();
				__dmb();
				spare_state = SPARE_READY;
			}
			return;
		}
		uint32_t rel = spare_erase_pos < end ? spare_erase_pos : 0;  /* the audio, then the header */
		/* an overdub pass lands into this header sector at its wrap: once
		 * the pass's own extent is erased, the header goes next, before
		 * older data past it (else od_land waits for it at the wrap, and the
		 * next pass's pages with it) */
		if (spare_hdr_left && spare_state == SPARE_OD && spare_erase_pos >= MLR_HEADER_SIZE + od_pass_bytes)
			rel = 0;
		/* ...or sooner, while nothing waits and the erase is 32 KB ahead of
		 * the pass: at the pass's end its pages back up behind the header's
		 * erase, and the next pass's first block starts with them queued
		 * (MONKEY_READ_NS=300 seeds) */
		else if (spare_hdr_left && spare_state == SPARE_OD && used == 0 &&
		         spare_erase_pos >= MLR_HEADER_SIZE + od_done + 32768u)
			rel = 0;
		/* With the pass's extent and the header erased, older data past it
		 * waits until the session ends: no pass writes there, and a big
		 * block erased meanwhile would hold the pass's pages off, then the
		 * next pass's too while it runs past the wrap (monkey seed 102). */
		else if (!spare_hdr_left && spare_state == SPARE_OD && spare_erase_pos >= MLR_HEADER_SIZE + od_pass_bytes)
			return;
		if (sector_blank(base + rel)) {
			spare_erased(base + rel, MLR_SECTOR_SIZE);
			continue;
		}
		/* (a pass or a take behind the erase: a big block may run past the
		 * dirty end, inside the slot, rather than end in slow 4 KB erases) */
		uint32_t lim = mode == ERASE_PASS ? MLR_TRACK_FLASH_SIZE : end;
		uint32_t len = rel ? spare_erase_len(base + rel, base + lim, mode, used) : MLR_SECTOR_SIZE;
		if (len) bg_erase(base + rel, len, urgent);  /* (0: wait for the pass) */
		return;
	}
}

/* ---- Overdub flash path (core 1) ------------------------------------
 * Each pass is written into the spare, its target (taken at the pass's
 * first page), behind the spare's erase: a page waits until the erase is
 * past it (spare_runway). The refill reads the frames below od_split (the
 * pass so far) from the target and the rest from the track's own slot, so
 * playback hears a pass once it comes round to it again. With the whole
 * pass in flash, its header lands it (slot_land: one page into the
 * target's erased header sector) and the slots swap: the track's old slot
 * is the next pass's spare. A power loss before that leaves the track as
 * the last landed pass left it. An early commit (a junction) completes the
 * pass with the old audio: the page holding the commit point merged, the
 * rest copied from the track's slot, then it lands like any pass. */
#define OD_URGENT_PAGES  (MLR_PAGE_RING_COUNT - 4u)  /* past this, erase even if a playback ring is low */

/* The pages waiting for the spare's erase can't wait (an overdub pass or a
 * take behind the erase, used pages queued): erase even if a playback ring
 * is low. A plain erase blocks core 1 for erase4_us, and the pages coming
 * meanwhile (1x, the channels being packed) must still fit in the ring,
 * with a margin (the page being packed, one call late: a pass landing
 * erases its header first), so without erase suspend it is urgent sooner:
 * from 17 pages mono, 6 stereo. With OD_URGENT_PAGES the ring overflowed
 * during the erase (four pages left, 21 ms of a mono overdub, for a 58 ms
 * erase). */
static bool __attribute__((noinline)) MLR_COLD_FUNC page_ring_urgent(uint32_t used)  /* core 1, a page waiting */
{
	if (used >= OD_URGENT_PAGES) return true;
#if MLR_ERASE_SUSPEND
	if (sus_ok > 0) return false;
#endif
	uint32_t bytes = erase4_us / 100u * (MLR_SAMPLE_RATE_HZ * 3u / 2000u) * rec_channels / 10u;  /* (32 bits: erase4_us <= ERASE4_CEIL_US) */
	return used + (bytes + MLR_PAGE_SIZE - 1u) / MLR_PAGE_SIZE + 4u >= MLR_PAGE_RING_COUNT;
}

/* Program one recorded page, then read it back and program it again if it
 * didn't take (seen once on hardware: a whole page left erased; with the
 * old ADPCM codec that played as a full-scale slam until the loop
 * restarted; as PCM it is a ~5 ms dropout). Programming only clears bits,
 * so a page that came out blank or partial can be redone. */
volatile uint32_t mlr_flash_verify_retries = 0;
volatile uint32_t mlr_flash_verify_failures = 0;
#ifdef MLR_PERF_PROFILING
/* Last mismatch, for the rig: flash offset, bytes that differ, of those how
 * many read 0xFF (not programmed), how many hold bits the data doesn't have
 * clear (programmed over old data), and the page's CRC-ish sum before and
 * after the compare (data changed under us = core 0 still writing it). */
volatile uint32_t mlr_flash_verify_last[6];
static uint32_t page_sum(const uint8_t *p)
{
	uint32_t s = 0;
	for (int i = 0; i < MLR_PAGE_SIZE; i++) s = (s << 1 | s >> 31) ^ p[i];
	return s;
}
#endif

static void program_page_verified(uint32_t off, const uint8_t *data)
{
	const uint8_t *flash = (const uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
	for (int attempt = 0; attempt < 3; attempt++) {
#ifdef MLR_PERF_PROFILING
		uint32_t sum0 = page_sum(data);
#endif
		PERF_FLASH_PROGRAM(off, data, MLR_PAGE_SIZE);
		if (memcmp(flash, data, MLR_PAGE_SIZE) == 0) return;
		mlr_flash_verify_retries++;
#ifdef MLR_PERF_PROFILING
		uint32_t diff = 0, blank = 0, extra = 0;
		for (int i = 0; i < MLR_PAGE_SIZE; i++) {
			if (flash[i] == data[i]) continue;
			diff++;
			if (flash[i] == 0xFF) blank++;
			if (~flash[i] & data[i] & 0xFF) extra++;
		}
		mlr_flash_verify_last[0] = off;
		mlr_flash_verify_last[1] = diff;
		mlr_flash_verify_last[2] = blank;
		mlr_flash_verify_last[3] = extra;
		mlr_flash_verify_last[4] = sum0;
		mlr_flash_verify_last[5] = page_sum(data);
#endif
	}
	mlr_flash_verify_failures++;
}

static void slot_land(int t, uint8_t s, uint32_t used);
static void header_fill(int t);
static void spare_set_dirty(uint8_t s);

static bool od_wait_noted;  /* core 1: the wait for this page's erase is counted */

/* Program the pass's next page (od_done bytes in), then let the refill
 * read it (whole frames only). With the spare's erase in flight, in its
 * suspend (od_pds); false: the chip refused, the page waits. */
static bool od_program(int t, const uint8_t *page)
{
	uint32_t t0 = time_us_32(), off = MLR_SLOT_OFFSET(od_tgt) + MLR_HEADER_SIZE + od_done;
	if (!bg_busy()) program_page_verified(off, page);
	else if (!pds_program(off, page)) return false;
#ifdef MLR_SIM
	else mlr_sim_overdub_pds_pages++;
#endif
	od_rate_note(&od_prog_us, FLASH_OP_US(t0), OD_PROG_FLOOR_US);
	IO_CALL_EST(od_prog_us);
	od_done += MLR_PAGE_SIZE;
	od_split = od_done * 8u / (PCM12_BITS * mlr_tracks[t].channels);
	od_wait_noted = false;
	return true;
}

/* Early commit: if page p (the next to program) holds the commit point's
 * last new bit, the old audio from the track's slot replaces what follows
 * (in the byte it splits: new low bits, old high). Core 0 has stopped
 * writing p: it was queued after the commit was marked. */
static bool MLR_COLD_FUNC od_junction_merge(int t, uint8_t *p)  /* rare, core 1 only */
{
	uint32_t xbit = od_junction_sample * PCM12_BITS * mlr_tracks[t].channels;  /* the commit point, in bits */
	uint32_t last = (xbit - 1u) >> 3;
	if (xbit == 0 || last < od_done || last >= od_done + MLR_PAGE_SIZE) return false;
	const uint8_t *old = track_audio_xip(t);
	for (uint32_t b = xbit >> 3; b < od_done + MLR_PAGE_SIZE; b++) {
		uint8_t *q = &p[b - od_done];
		uint8_t v = old[b];
		if (b == (xbit >> 3) && (xbit & 7u)) {
			uint8_t m = (uint8_t)((1u << (xbit & 7u)) - 1u);
			v = (uint8_t)((*q & m) | (v & (uint8_t)~m));  /* new low bits, old high */
		}
		*q = v;
	}
	return true;
}

/* The pass is in flash: land it once the target's header sector is erased
 * (ahead of the rest of the old data, if the erase hasn't got there). */
static void __attribute__((noinline)) MLR_COLD_FUNC od_land(int t)
{
	uint8_t s = od_tgt;
	if (spare_hdr_left) {
		if (!sector_blank(MLR_SLOT_OFFSET(s))) {
			bg_erase(MLR_SLOT_OFFSET(s), MLR_SECTOR_SIZE, true);
			return;
		}
		spare_erased(MLR_SLOT_OFFSET(s), MLR_SECTOR_SIZE);
	}
	/* what may hold data: the pass, and old data past it the erase hasn't
	 * reached (a longer take was there) */
	uint32_t used = MLR_HEADER_SIZE + od_pass_bytes;
	if (spare_erase_pos < slot_dirty[s] && slot_dirty[s] > used) used = slot_dirty[s];
	memset(hdr_staging, 0xFF, MLR_SECTOR_SIZE);
	header_fill(t);
	slot_land(t, s, used);
	od_done = od_split = 0;
	od_copy_old = false;
	__dmb();
	od_tgt = 0xFF;
	PERF_COUNT(overdub_lands);
	SIM_TRACE("land", page_ring_used_pages(), od_pass_bytes);
}

/* What the spare's erase may do while core 1 owns an overdub: a pass
 * running (or its pages coming): 4 KB at a time; waiting for the next pass:
 * no big block across its wrap; the session over: anything. */
static int od_erase_mode(void)
{
	if (!od_live) return ERASE_FREE;
	if (od_tgt != 0xFF || mlr_od_state >= MLR_OD_ACTIVE) return ERASE_PASS;
	return ERASE_WAIT;
}

/* A cut of the overdub track waits until all of its new audio is in flash
 * (the refill reads the rest from the track's slot): while passes may still
 * come, pages are queued, or an early commit's page isn't merged yet. */
static bool od_seek_held(int t)
{
	return t == od_flush_track && (od_live || mlr_page_ring.r != mlr_page_ring.w || od_junction_pending);
}

/* Track cleared mid-session (or after it, before the last pass landed):
 * its pages and the pass being written are no longer wanted; the target
 * is the spare again, to erase. */
static void __attribute__((noinline)) MLR_COLD_FUNC od_drop(void)
{
	mlr_page_ring.r = mlr_page_ring.w;
	if (od_tgt != 0xFF) {
		uint8_t s = od_tgt;
		if (slot_dirty[s] < MLR_HEADER_SIZE + od_done) slot_dirty[s] = MLR_HEADER_SIZE + od_done;
		od_done = od_split = 0;
		od_tgt = 0xFF;
		spare_set_dirty(s);
	}
	od_discard = false;
	od_junction_pending = false;
	od_copy_old = false;
	__dmb();
	od_flush_track = -1;
}

static void flush_od_page(void)
{
	int t = od_flush_track;
	if (bg_busy() && !od_pds()) return;  /* the erase in flight first (bg_service) */
	if (od_discard || mlr_tracks[t].length_samples == 0) {
		od_drop();
		return;
	}

	uint32_t used = page_ring_used_pages();
#ifdef MLR_PERF_PROFILING
	perf_update_max(&mlr_perf_overdub_ring_max, used);
#endif
	if (od_tgt != 0xFF && od_done >= od_pass_bytes) {
		if (!bg_busy()) od_land(t);
		return;
	}
	bool copy = used == 0 && od_copy_old && od_tgt != 0xFF;
	if (used || copy) {
		if (od_tgt == 0xFF) {
			/* a pass's first page: the spare is its target */
			od_done = od_split = 0;
			od_tgt = mlr_spare_slot;
			__dmb();
			spare_state = SPARE_OD;
		}
		/* With od_pds the next block starts at once, the pages going on
		 * below it in its suspends (nothing to start: returns). Not
		 * before one has gone in (pds_seen): a chip that refuses it
		 * would hold them all behind the block. */
		if (od_pds_planned() && !bg_busy()) spare_erase_step(od_erase_mode(), false);
		for (int n = 0; n < (copy ? 4 : 1); n++) {
			if (od_done + MLR_PAGE_SIZE > spare_runway) {
				if (!od_wait_noted) {
					SIM_TRACE("wait", od_done, used);
					od_wait_noted = true;
					PERF_COUNT(overdub_erase_waits);
				}
				spare_erase_step(od_live ? ERASE_PASS : ERASE_FREE, page_ring_urgent(used));
				return;
			}
			if (copy) {
				/* the rest of an early-committed pass: the old audio */
				memcpy(copy_page, track_audio_xip(t) + od_done, MLR_PAGE_SIZE);
				if (!od_program(t, copy_page)) return;
				if (od_done >= od_pass_bytes) return;
				continue;
			}
			uint8_t *p = mlr_page_ring.pages[mlr_page_ring.r % MLR_PAGE_RING_COUNT];
			if (od_junction_pending && od_junction_merge(t, p)) {
				od_junction_pending = false;
				od_copy_old = true;
			}
			if (!od_program(t, p)) return;
			__dmb();
			mlr_page_ring.r++;
#ifdef MLR_PERF_PROFILING
			mlr_perf.rec_page_flush_count++;
			mlr_perf_rec_page_flush_count++;
#endif
		}
		return;
	}

	/* Ring empty. An early commit with no page left to merge: at sample 0
	 * (nothing of the pass to keep), or on a page boundary (its last page
	 * in flash: the rest is the old audio). */
	if (od_junction_pending && !od_live) {
		uint32_t xbit = od_junction_sample * PCM12_BITS * mlr_tracks[t].channels;
		if (xbit == 0 ? od_tgt == 0xFF : (od_tgt != 0xFF && ((xbit - 1u) >> 3) < od_done)) {
			od_junction_pending = false;
			od_copy_old = xbit != 0;
			return;
		}
	}
	if (!od_live && od_tgt == 0xFF && !od_junction_pending) {
		/* every pass has landed: hand the recorder back to core 0 */
		__dmb();
		od_flush_track = -1;
		return;
	}
	/* nothing to write: erase ahead */
	if (spare_state == SPARE_OD || spare_state == SPARE_DIRTY)
		spare_erase_step(od_erase_mode(), false);
}

/** Drain one page from the recording page ring to flash. */
static void flush_rec_page(void)
{
	if (od_flush_track >= 0) {
		flush_od_page();
		return;
	}
	if (bg_busy()) return;  /* the erase in flight first (a take behind it) */
	if (mlr_page_ring.r == mlr_page_ring.w) {
		/* nothing to flush: a take behind the erase erases ahead */
		if (rec_behind && rec_track_idx >= 0 && !spare_erase_done())
			spare_erase_step(ERASE_PASS, false);
		return;
	}

	uint8_t slot = mlr_page_ring.r % MLR_PAGE_RING_COUNT;

	/* A take behind the spare's erase: the page waits until the erase is
	 * past it (urgent once the page ring backs up). */
	if (rec_behind &&
	    rec_flash_offset + MLR_PAGE_SIZE - MLR_SLOT_OFFSET(rec_slot) - MLR_HEADER_SIZE > spare_runway) {
		spare_erase_step(ERASE_PASS, page_ring_urgent(page_ring_used_pages()));
		return;
	}

	/* write the page (MLR_MAX_SAMPLES fills the slot exactly; never write
	 * past it) */
	if (rec_flash_offset + MLR_PAGE_SIZE <= MLR_SLOT_OFFSET(rec_slot) + MLR_TRACK_FLASH_SIZE) {
		program_page_verified(rec_flash_offset, mlr_page_ring.pages[slot]);
		rec_flash_offset += MLR_PAGE_SIZE;
	}

	__dmb();
	mlr_page_ring.r++;
#ifdef MLR_PERF_PROFILING
	mlr_perf.rec_page_flush_count++;
	mlr_perf_rec_page_flush_count++;
#endif
}

/* ---- Slots (core 1) -------------------------------------------------
 * A take, a copy or an overdub pass lands by programming its header into
 * the slot it was written to (the spare, erased, so no erase): from that
 * moment the slot holds the track (its sequence number is the highest),
 * then the map swaps and the track's old slot becomes the spare, Dirty up
 * to what was used. The eraser erases its audio first and its header
 * sector last (spare_erase_step), so the old take's header (an older claim
 * on the same track) stays until then. A power loss anywhere leaves at
 * most two headers naming one track, and the boot scan keeps the newer. */

/* The spare became slot s (a track's old slot, or the dropped take's own). */
static void spare_set_dirty(uint8_t s)
{
	mlr_spare_slot = s;
	spare_erase_pos = MLR_HEADER_SIZE;
	spare_hdr_left = slot_dirty[s] != 0;
	spare_trim = true;
	spare_runway_update();
	__dmb();
	spare_state = slot_dirty[s] ? SPARE_DIRTY : SPARE_READY;
}

/* Program the header (one page: the rest of the sector stays erased) into
 * slot s, written as track t's new audio, and swap it in. */
static void slot_land(int t, uint8_t s, uint32_t used)
{
	mlr_track_header_t *hdr = (mlr_track_header_t *)hdr_staging;
	hdr->slot_track = (uint8_t)t;
	hdr->_pad[0] = hdr->_pad[1] = hdr->_pad[2] = 0xFF;
	hdr->seq = ++slot_seq;
	hdr->check = mlr_header_check(hdr);
	PERF_FLASH_PROGRAM(MLR_SLOT_OFFSET(s), hdr_staging, MLR_PAGE_SIZE);
	slot_dirty[s] = used;
	uint8_t old = mlr_slot_of[t];
	mlr_slot_of[t] = s;
	spare_set_dirty(old);
}

/* Fill the header fields this firmware keeps for track t into hdr_staging. */
static void header_fill(int t)
{
	mlr_track_t *tr = &mlr_tracks[t];
	mlr_track_header_t *hdr = (mlr_track_header_t *)hdr_staging;
	hdr->magic               = MLR_MAGIC;
	hdr->sample_count        = tr->length_samples;
	hdr->audio_bytes         = tr->length_bytes;
	hdr->channels            = tr->channels;
	hdr->record_speed_shift  = tr->record_speed_shift;
	hdr->recorded_channel    = mlr_channel_clamp(tr->recorded_channel);
	hdr->rate_mark           = tr->rate_mark;
	hdr->cv1_pitch_mode      = tr->cv1_pitch_enabled ? MLR_CV1_PITCH_ENABLED_MODE : MLR_CV1_PITCH_DISABLED_MODE;
}

/* A header rewrite in place has its new header in hdr_staging from the
 * start until its last page is in: it waits for its sector's erase
 * (sector_erase_job, hdr_rw_pages 0), then programs hdr_rw_pages more
 * pages, one per mlr_io_task call, the last first and page 0 (the magic,
 * the check) last, each once the rings hold HDR_PAGE_GUARD_US (at most
 * ERASE_HOLD_MAX_US held). Programmed back to back, the 16 pages (up to
 * ~13 ms at the chip's slowest, more with core 1 slow) came right after
 * the erase had left the rings low and ran fast ones dry. A rewrite cut
 * short by a power loss reads as no header (page 0 still blank), as an
 * erased one does. Only the pages holding anything are programmed (the
 * rest of the sector stays erased): one, for this firmware's header. */
static bool hdr_rw_erasing;
static uint8_t hdr_rw_pages;
#define HDR_PAGE_GUARD_US 20000u
static bool hdr_page_holding;
static uint32_t hdr_page_hold_since_us;

static bool MLR_COLD_FUNC hdr_page_hold_off(void)
{
	if (erased_this_call) return true;  /* nothing refilled since */
	if (!rings_low(HDR_PAGE_GUARD_US)) {
		hdr_page_holding = false;
		return false;
	}
	uint32_t now = time_us_32();
	if (!hdr_page_holding) {
		hdr_page_holding = true;
		hdr_page_hold_since_us = now;
	}
	if (now - hdr_page_hold_since_us < ERASE_HOLD_MAX_US) return true;
	hdr_page_holding = false;
	return false;
}

/* Pages of hdr_staging to program: up to the last one not all 0xFF (at
 * least page 0). */
static uint8_t MLR_COLD_FUNC hdr_rw_page_count(void)
{
	uint32_t n = MLR_SECTOR_SIZE / MLR_PAGE_SIZE;
	for (; n > 1u; n--) {
		const uint32_t *w = (const uint32_t *)&hdr_staging[(n - 1u) * MLR_PAGE_SIZE];
		uint32_t i = 0;
		while (i < MLR_PAGE_SIZE / 4u && w[i] == 0xFFFFFFFFu) i++;
		if (i < MLR_PAGE_SIZE / 4u) break;
	}
	return (uint8_t)n;
}

/** Write the track header after recording stops (the take lands in the
 *  spare slot) or metadata changes (in place). Once per take: in flash.
 *  False: a rewrite waits for its sector's erase (call again). */

static bool __attribute__((noinline)) MLR_COLD_FUNC write_track_header(int t, bool start_playback)
{
	mlr_track_t *tr = &mlr_tracks[t];

	if (start_playback) {
		/* A fresh take: what it wrote of the spare (header sector + pages). */
		uint8_t s = rec_slot;
		uint32_t used = rec_flash_offset - MLR_SLOT_OFFSET(s);
		if (used <= MLR_HEADER_SIZE) used = 0;
		if (rec_behind) {
			/* Written behind the erase: what the erase didn't reach still
			 * holds the slot's old data, and the take lands with one page
			 * into the header sector, which is erased last: now. */
			if (!spare_erase_done() && slot_dirty[s] > used) used = slot_dirty[s];
			if (tr->length_samples != 0 && spare_hdr_left) {
				bg_erase(MLR_SLOT_OFFSET(s), MLR_SECTOR_SIZE, false);
				return false;
			}
			rec_behind = false;
		}
		if (tr->length_samples == 0) {
			/* Nothing stored, or cleared before its header was written
			 * (mlr_clear_track erases the old header): the spare stays the
			 * spare, erased again if pages went in. */
			slot_dirty[s] = used;
			spare_set_dirty(s);
			return true;
		}
		memset(hdr_staging, 0xFF, MLR_SECTOR_SIZE);
		header_fill(t);
		slot_land(t, s, used);
	} else {
		/* Cleared before its header was written (or while its sector was
		 * being erased): mlr_clear_track erases the header, and there is
		 * nothing to play. */
		if (tr->length_samples == 0) {
			hdr_rw_erasing = false;
			hdr_rw_pages = 0;
			return true;
		}

		uint32_t hdr_off = track_hdr_flash_off(t);
		if (!hdr_rw_erasing) {
			/* A metadata rewrite starts from the header in flash (keeps any
			 * fields this firmware doesn't set), in place. */
			const mlr_track_header_t *cur = (const mlr_track_header_t *)(XIP_BASE + hdr_off);
			bool claimed = slot_claim(mlr_slot_of[t]) == t;
			memcpy(hdr_staging, cur, MLR_SECTOR_SIZE);
			header_fill(t);
			mlr_track_header_t *hdr = (mlr_track_header_t *)hdr_staging;
			if (!claimed) {
				hdr->slot_track = (uint8_t)t;
				hdr->_pad[0] = hdr->_pad[1] = hdr->_pad[2] = 0xFF;
				hdr->seq = ++slot_seq;
			}
			hdr->check = mlr_header_check(hdr);

			/* Nothing changed (an overdub keeps the length, say): skip the erase. */
			if (memcmp(hdr_staging, cur, MLR_SECTOR_SIZE) == 0) return true;
			hdr_rw_erasing = true;
			hdr_rw_pages = 0;
		}
		if (!hdr_rw_pages) {
			/* An older header naming this track (a previous take in the
			 * spare, whose erase does the header sector last) would win at
			 * boot if the power went while this one is erased: erase it
			 * first, as a clear does. */
			int old = slot_find_claim(t, mlr_slot_of[t]);
			if (old >= 0) {
				(void)sector_erase_job(MLR_SLOT_OFFSET(old));
				return false;
			}
			if (!sector_erase_job(hdr_off)) return false;
			/* erased: the pages from the next call on, after a refill */
			hdr_rw_pages = hdr_rw_page_count();
			return false;
		}
		if (hdr_page_hold_off()) return false;
		uint32_t page = (uint32_t)--hdr_rw_pages * MLR_PAGE_SIZE;
		PERF_FLASH_PROGRAM(hdr_off + page, &hdr_staging[page], MLR_PAGE_SIZE);
		if (hdr_rw_pages) return false;
		hdr_rw_erasing = false;
	}

	if (start_playback) {
		/* mark track as playable once its ring is primed (below), so core 0
		 * never reads an empty ring. Until then it stays empty to core 0:
		 * content that is not playing reads as a stopped track, and the UI
		 * acts on that mid-prime. */
		tr->playing         = false;
		tr->playhead        = 0;
		tr->fill_code_pos   = 0;
		tr->fill_sample_pos = 0;
		ring_reset(tr);
		fill_rot_reset(tr);
		tr->speed_frac = speed_shift_to_frac(tr->speed_shift);
		tr->speed_accum = 0;
		drop_pending_seek(tr);  /* core 1: no handle_seek can still be running */
		reset_track_audio_state(tr);
		tr->fade_in_count = MLR_FADE_SAMPLES;
		transition_update_track_state(tr);
		/* preserve reverse — only affects playback, recording always forward */
		if (tr->reverse) fill_pcm_ring_reverse(t, 0);
		else             fill_pcm_ring_forward(t, 0);
		__dmb();
		tr->has_content = true;
		tr->playing     = true;
	}
	return true;
}

static void copy_prepare_destination_ram(int dst)
{
	mlr_track_t *tr = &mlr_tracks[dst];
	mlr_leave_group(dst);
	tr->playing        = false;
	tr->has_content    = false;
	drop_pending_seek(tr);
	tr->length_samples = 0;
	tr->length_bytes   = 0;
	tr->playhead       = 0;
	tr->loop_active    = false;
	tr->loop_start_sample = 0;
	tr->loop_end_sample   = 0;
	tr->loop_col_start    = -1;
	tr->loop_col_end      = -1;
	tr->fill_code_pos   = 0;
	tr->fill_sample_pos = 0;
	tr->fill_seek_pending = false;
	tr->seek_target_sample = 0;
	tr->seek_reverse_pending = false;
	tr->seek_start_pending = false;
	tr->speed_shift = 0;
	tr->speed_frac  = 256;
	tr->speed_accum = 0;
	tr->reverse     = false;
	tr->muted       = false;
	tr->volume_slot = 1;
	tr->volume_frac = 256;
	tr->volume_target = 256;
	tr->channel_user_chosen = false;
	ring_reset(tr);
	fill_rot_reset(tr);
	reset_track_audio_state(tr);
	mlr_gate_mode[dst] = false;
}

static bool __attribute__((noinline)) MLR_COLD_FUNC copy_begin_next_track(void)  /* once per target: in flash */
{
	if (copy_dst_mask == 0) return false;
	for (int dst = 0; dst < MLR_NUM_TRACKS; dst++) {
		uint8_t bit = (uint8_t)(1u << dst);
		if (!(copy_dst_mask & bit)) continue;
		copy_dst_mask &= (uint8_t)~bit;
		copy_dst_track = dst;
		copy_bytes_done = 0;
		copy_slot = 0xFF;  /* takes the spare once it is erased */
		copy_prepare_destination_ram(dst);
		return true;
	}
	return false;
}

static void __attribute__((noinline)) MLR_COLD_FUNC copy_finish_track(void)  /* once per target: in flash */
{
	mlr_track_t *src = &mlr_tracks[copy_src_track];
	mlr_track_t *dst = &mlr_tracks[copy_dst_track];

	const mlr_track_header_t *ch = &copy_hdr;

	/* the copy lands like a take: its header into the spare it was written
	 * to, then the target's old slot becomes the spare */
	memset(hdr_staging, 0xFF, MLR_SECTOR_SIZE);
	memcpy(hdr_staging, ch, sizeof(*ch));
	uint32_t used = MLR_HEADER_SIZE +
		((copy_bytes_total + MLR_PAGE_SIZE - 1u) & ~(uint32_t)(MLR_PAGE_SIZE - 1u));
	slot_land(copy_dst_track, copy_slot, used);
	copy_slot = 0xFF;

	dst->has_content        = true;
	dst->length_samples     = ch->sample_count;
	dst->length_bytes       = ch->audio_bytes;
	dst->channels           = (uint8_t)ch->channels;
	dst->record_speed_shift = ch->record_speed_shift;
	dst->recorded_channel   = ch->recorded_channel;
	mlr_set_pan(copy_dst_track, src->pan);
	mlr_set_lpf(copy_dst_track, src->lpf_slot);
	dst->rate_mark          = ch->rate_mark;
	dst->cv1_pitch_enabled  = ch->cv1_pitch_mode == MLR_CV1_PITCH_ENABLED_MODE;
}

static void copy_track_task(void)
{
	if (!copy_pending) return;
	if (copy_dst_track < 0 && !copy_begin_next_track()) {
		copy_pending = false;
		copy_src_track = -1;
		mlr_copying = false;
		mlr_flushing = false;
		return;
	}

	/* Each target is written to the spare: wait until it is erased (the
	 * eraser runs meanwhile, mlr_io_task). */
	if (copy_slot == 0xFF) {
		if (spare_state != SPARE_READY) return;
		spare_state = SPARE_TAKEN;
		copy_slot = mlr_spare_slot;
	}

	const uint8_t *src_audio = track_audio_xip(copy_src_track);
	if (copy_bytes_done < copy_bytes_total) {
		uint32_t dst_off = MLR_SLOT_OFFSET(copy_slot) + MLR_HEADER_SIZE + copy_bytes_done;

		uint32_t page_len = copy_bytes_total - copy_bytes_done;
		if (page_len > MLR_PAGE_SIZE) page_len = MLR_PAGE_SIZE;
		memset(copy_page, 0xFF, MLR_PAGE_SIZE);
		memcpy(copy_page, &src_audio[copy_bytes_done], page_len);
		PERF_FLASH_PROGRAM(dst_off, copy_page, MLR_PAGE_SIZE);
		copy_bytes_done += page_len;
		return;
	}

	copy_finish_track();
	copy_dst_track = -1;
	copy_bytes_done = 0;
	if (copy_dst_mask == 0) {
		copy_pending = false;
		copy_src_track = -1;
		mlr_copying = false;
		mlr_flushing = false;
	}
}

/* A clear: erase every header that names the track, one per call, its own
 * slot's last, so a power loss in between leaves either the track as it
 * was or nothing (never an older take back). An overdub's target (the
 * spare) holds no header until its pass lands, and a cleared track's pass
 * never lands (flush_od_page drops it). A few per clear: in flash. */
static void __attribute__((noinline)) MLR_COLD_FUNC clear_step(int t)
{
	int s = slot_find_claim(t, mlr_slot_of[t]);
	if (s >= 0) {
		(void)sector_erase_job(MLR_SLOT_OFFSET(s));
		return;
	}
	if (!sector_erase_job(track_hdr_flash_off(t))) return;
	hdr_rewrite_pending_mask &= (uint8_t)~(1u << t);
	clear_pending[t] = false;
}

#define BGE_EXTRA_SLICES 3u   /* more slices per io_task with pages waiting... */
#define BGE_EXTRA_PAGES  16u  /* ...this many or more... */
#define BGE_EXTRA_GUARD_US 24000u  /* ...while every playback ring holds this much (REFILL_LOW_US) */

/* Deadline slices: a take or an overdub pass packs pages behind the erase
 * in flight (none can be programmed until it is done), so it must be done
 * before the page ring fills. At one slice per io_task call it takes its
 * chip time plus core 1's other work between the slices: with the other
 * tracks' cuts, loops and 4x refills (the card's sixth monkey run, a
 * stereo pass: half of core 1 erasing, a 64 KB block ~0.5 s against the
 * ring's 341 ms) the ring overflowed and the pass committed early. So a
 * call runs as many slices as it takes to be done with the ring's room
 * (BGE_DEADLINE_SHARE_PCT of it) to spare, given the time core 1 spends
 * between calls (bge_gap_us), up to BGE_DEADLINE_MAX more, while every
 * playback ring holds BGE_DEADLINE_GUARD_US (rings_low: no forced erase
 * after a long hold here) and no cut waits for its prime (seek_waiting:
 * serve_seeks comes after bg_service, and a cut's old audio ran dry
 * behind the slices, monkey seed 169 with the latency model). */
#if MLR_ERASE_SUSPEND

/* A playing track would hold less than BGE_DEADLINE_GUARD_US once the
 * call's slices so far and the next one are done (call started at t0):
 * core 0 drains the rings meanwhile. Counted from the slices' own time
 * where less has passed (the sim plays core 1's busy time after the call:
 * the guard alone, checked before each slice, let six slices run a short
 * take at 3.4x dry, monkey seed 151). */
static bool bge_deadline_low(uint32_t t0, uint32_t slices)
{
	uint32_t ahead = slices * ERASE_SLICE_US, el = time_us_32() - t0;
	return rings_low(BGE_DEADLINE_GUARD_US + (ahead > el ? ahead - el : 0u));
}

/* Slices this call past the first, to keep the erase in flight ahead of
 * the page ring (0: on schedule, or nothing packs pages behind it). */
static uint32_t __attribute__((noinline)) MLR_COLD_FUNC bge_deadline_slices(void)  /* (once a call: off the RAM image) */
{
	if (rec_track_idx < 0 || !bge_on) return 0;
	/* A pass's pages go on in the suspends (od_pds): the erase runs as
	 * fast as the guards let it until it is a 64 KB block ahead of the
	 * writer, to be done with the pass's extent and the header long
	 * before the junction (the ring empty when the next pass's first
	 * block starts there; card monkey seed 1243). Before a page has gone
	 * in (pds_seen) too: ahead, the writer tries one. */
	if (od_pds() && od_flush_track >= 0 && !bge_job && od_runway_pages() < 65536u / MLR_PAGE_SIZE)
		return BGE_DEADLINE_MAX;
	uint32_t used = page_ring_used_pages();
	uint32_t free = used + 4u < MLR_PAGE_RING_COUNT ? MLR_PAGE_RING_COUNT - 4u - used : 0u;
	free += od_ahead_pages();  /* (programmed in the suspends meanwhile, od_pds) */
	uint32_t vw = (MLR_SAMPLE_RATE_HZ * 3u / 2u) * (rec_channels > 1u ? 2u : 1u);  /* bytes per second */
	uint32_t budget = (uint32_t)((uint64_t)free * MLR_PAGE_SIZE * 1000000u / vw * BGE_DEADLINE_SHARE_PCT / 100u);
	uint32_t chip = bge_len == 65536u ? BGE_CHIP_E64_US : bge_len == 32768u ? BGE_CHIP_E32_US : BGE_CHIP_E4_US;
	uint32_t done = (uint32_t)bge_slices * ERASE_SLICE_US;
	uint32_t left = chip > done + ERASE_SLICE_US ? chip - done : ERASE_SLICE_US;
	if (left >= budget) return BGE_DEADLINE_MAX;
	/* k slices a call: done after left + left / (k slices) * gap */
	uint64_t den = (uint64_t)ERASE_SLICE_US * (budget - left);
	uint64_t k = ((uint64_t)left * bge_gap_us + den - 1u) / den;
	if (k <= 1u) return 0;
	return k - 1u < BGE_DEADLINE_MAX ? (uint32_t)(k - 1u) : BGE_DEADLINE_MAX;
}
#endif

/* The erase in flight gets a slice per io_task, before the refills, unless
 * a playback ring is low (then the refill goes first), or the overdub's
 * pages back up behind it (more slices: deadline, and extra). */
static void bg_service(void)
{
#if MLR_ERASE_SUSPEND
	if (!bge_on) {
		bge_call_seen = false;
		return;
	}
	uint32_t now = time_us_32();
	if (bge_call_seen) {
		uint32_t gap = now - bge_call_t0;
		uint32_t sl = (uint32_t)bge_call_slices * ERASE_SLICE_US;
		gap = gap > sl ? gap - sl : 0u;
		if (gap > 100000u) gap = 100000u;
		if (gap > bge_gap_us) bge_gap_us = gap;
		else bge_gap_us -= (bge_gap_us - gap) >> 3;
	}
	bge_call_seen = true;
	bge_call_t0 = now;
	uint16_t s0 = bge_slices;
	if (!ring_hold_off(page_ring_used_pages() >= OD_URGENT_PAGES, ERASE_SLICE_GUARD_US)) {
		bge_slice();
		for (uint32_t n = 0, k = bge_deadline_slices();
		     n < k && bge_on && !seek_waiting() && !bge_deadline_low(now, (uint32_t)(uint16_t)(bge_slices - s0) + 1u); n++) {
			bge_slice();
#ifdef MLR_PERF_PROFILING
			mlr_perf_deadline_slices++;
#endif
		}
		/* Pages backed up behind it (a pass or a take, the refills taking
		 * much of core 1): more slices before the refills, while every
		 * playback ring holds 24 ms (MONKEY_READ_NS=300 seeds: a 32 KB erase
		 * took ~350 ms of wall time at one slice a call, the page ring
		 * overflowed). */
		for (int n = 0; n < (int)BGE_EXTRA_SLICES && bge_on && od_blocked_pages() >= BGE_EXTRA_PAGES &&
		                !ring_hold_off(false, BGE_EXTRA_GUARD_US); n++)
			bge_slice();
	}
	bge_call_slices = (uint16_t)(bge_slices - s0);
#endif
}

#ifdef MLR_PERF_PROFILING
/* Core 0 (rare): a record page dropped, the context for the rig. Kept for
 * the latest episode (drops less than 200 ms apart), not only the first
 * since the reset: an earlier, unrelated drop hid the context of the one
 * that came with a verify failure (card monkey seed 25643). */
static uint32_t perf_drop_last_us;
static void __attribute__((noinline)) __not_in_flash_func(perf_note_rec_drop)(void)
{
	uint32_t now = time_us_32();
	bool episode = !mlr_perf_drop_first_ms || now - perf_drop_last_us > 200000u;
	perf_drop_last_us = now;
	if (episode)
		for (int i = 0; i < 5; i++) mlr_perf_drop_doing[i] = 0;
	mlr_perf_drop_doing[mlr_perf_c1_doing < 5u ? mlr_perf_c1_doing : 0]++;
	if (!episode) return;
	mlr_perf_drop_first_ms = to_ms_since_boot(get_absolute_time()) - mlr_perf_reset_ms + 1u;
	for (int i = 0; i < 3; i++) mlr_perf_drop_erase[i] = 0;
#if MLR_ERASE_SUSPEND
	if (bge_on) {
		mlr_perf_drop_erase[0] = bge_len;
		mlr_perf_drop_erase[1] = bge_slices;
		mlr_perf_drop_erase[2] = time_us_32() - bge_t0;
	}
	mlr_perf_drop_erase[3] = bge_gap_us;
#endif
	mlr_perf_drop_erase[4] = od_e4_us;
}
#endif

/* Finish the erase in flight (core 1; before the sample manager writes
 * flash itself, or anything else that bypasses mlr_io_task). A header
 * rewrite waiting for its sector's erase is finished too: the sample
 * manager borrows hdr_staging, where its new header waits. */
void MLR_COLD_FUNC mlr_flash_quiesce(void)
{
#if MLR_ERASE_SUSPEND
	if (bge_on) {
		int r = flash_sus_finish();
		if (r == FLASH_SUS_DONE) bge_end();
		else bge_fail(r);
	}
#endif
	if (hdr_rw_erasing && hdr_write_pending) {
		int t = hdr_write_track;
		uint32_t off = track_hdr_flash_off(t);
		if (mlr_tracks[t].length_samples) {
			int s;  /* an older header naming the track goes first (write_track_header) */
			while ((s = slot_find_claim(t, mlr_slot_of[t])) >= 0)
				PERF_FLASH_ERASE(MLR_SLOT_OFFSET(s), MLR_SECTOR_SIZE);
			if (!sector_blank(off)) PERF_FLASH_ERASE(off, MLR_SECTOR_SIZE);
			for (uint32_t n = hdr_rw_page_count(); n-- > 0u; )  /* page 0 last */
				PERF_FLASH_PROGRAM(off + n * MLR_PAGE_SIZE, &hdr_staging[n * MLR_PAGE_SIZE], MLR_PAGE_SIZE);
		}
		hdr_rw_erasing = false;
		hdr_rw_pages = 0;
		hdr_write_pending = false;
		mlr_flushing = false;
	}
}

static int fill_rr = 0;  /* round-robin index for ring refill */
#define PAGE_DRAIN_FAST 16u  /* more queued pages: up to 4 programs per io_task call */
#define PAGE_DRAIN_PDS  16u  /* an overdub with od_pds: up to this many */

/* What this io_task call has done that core 0 hasn't played through yet:
 * its budgeted time less the time gone (the host sims play core 1's busy
 * time after the call, so a guard checked mid-call must count it). */
static inline uint32_t io_call_ahead(void)
{
#ifdef MLR_SIM
	uint32_t el = time_us_32() - io_call_t0;
	return io_call_est > el ? io_call_est - el : 0u;
#else
	return 0u;
#endif
}

#if MLR_ERASE_SUSPEND
/* io_task step 3b (see there). Off the RAM image: an overdub only, and
 * core 1's flash is idle or suspended whenever it runs. */
static void __attribute__((noinline)) MLR_COLD_FUNC od_pds_drain(void)
{
	for (int n = 4; n < (int)PAGE_DRAIN_PDS && mlr_page_ring.r != mlr_page_ring.w; n++) {
		if (seek_waiting() || rings_low(BGE_DEADLINE_GUARD_US + io_call_ahead() + od_prog_us)) break;
		uint8_t r0 = mlr_page_ring.r;
		flush_rec_page();
		if (mlr_page_ring.r == r0) break;  /* (waits for the erase) */
	}
	serve_seeks();
}
#endif
static int wrap_preview_rr = 0;

void mlr_io_task(void)
{
	PERF_SERVICE_RESET_REQUEST();
#ifdef MLR_SIM
	io_call_t0 = time_us_32();
	io_call_est = 0;
#endif
	erased_this_call = false;
	seeks_this_call = 0;

	/* Settings changed from the sample manager: save now that it's done
	 * with flash (this task doesn't run during a sample-manager session). */
	if (mlr_settings_save_pending) {
		mlr_settings_save_pending = false;
		mlr_scene_save_start();
	}

	/* 0. A ring read index past RING_REBASE_AT: ask core 0 to rebase the
	 *    track's counters (render_block), and leave the track alone until
	 *    it has. */
	bool rebasing = false;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		if (!ring_rebase[t] && mlr_tracks[t].pcm.r >= RING_REBASE_AT)
			ring_rebase[t] = true;
		rebasing |= ring_rebase[t];
	}

	/* 0b. A slice of the background erase in flight. */
	bg_service();

	/* 1. Handle pending seeks, most urgent first (and again between the
	 *    refills below: one that comes in meanwhile doesn't wait for them) */
	serve_seeks();

	/* 2. Drain recording pages first so record writes are not starved by
	 *    playback refill work when many tracks are running. */
	if (rec_track_idx >= 0 || mlr_page_ring.r != mlr_page_ring.w || od_flush_track >= 0) {
		flush_rec_page();

		/* If backlog is growing, drain a few extra pages this tick (after
		 * an erase a pass's pages are queued: the sooner they are in flash,
		 * the sooner the next erase can start). */
		uint32_t used = page_ring_used_pages();
		if (used > PAGE_DRAIN_FAST) {
			int extra_budget = 3; /* up to 4 pages total this call */
			while (extra_budget-- > 0 && mlr_page_ring.r != mlr_page_ring.w) {
				flush_rec_page();
				if (page_ring_used_pages() <= PAGE_DRAIN_FAST)
					break;
			}
		}
	}

	/* 3. Refill ONE playing track's ring per call (keeps USB/mext
	 *    responsive), choosing the one that would run dry soonest: least
	 *    buffered time at its playback speed. A freshly cut track (only its
	 *    seek prime buffered) gets filled first instead of waiting its turn
	 *    behind the others. Ties go round-robin. A ring short of full by
	 *    less than 1/16 (608 frames of a mono ring, 4.75 ms at 4x; 304 of
	 *    a stereo one, 2.4 ms) is skipped, unless a cut is pending on it: a
	 *    full 4x ring always had the least time, so its few-frame refills
	 *    won every pick and a slower ring was refilled only once down to
	 *    that time (a 1x mono ring to 76 ms, 19 ms once a speed key takes
	 *    it to 4x mid-erase; see rings_low).
	 *    Low rings (refill_low) get more than one refill per call: after
	 *    a recall cuts every track at once, each ring holds only its seek
	 *    prime (16 ms at 4x), and topping them up one per call, half a
	 *    ring each (~3 ms on the card), left the last ones dry. While
	 *    another ring is low too, a refill is a share (REFILL_SHARE_BYTES),
	 *    so each low ring gets its turn soon, soonest dry first. */
	int od_first = mlr_od_state >= MLR_OD_ACTIVE ? mlr_od_track : -1;
	for (int pass = 0; pass < 2 * MLR_NUM_TRACKS; pass++) {
		serve_seeks();
		int best = -1, lows = 0;
		uint32_t best_avail = 0, best_speed = 1;
		bool od_pick = false;
		/* The overdub track first while its ring holds less than
		 * OD_REFILL_FIRST_US (1x): a ring of it running dry ends the
		 * session (a starve), where the others only glitch. A track at 4x
		 * always holds less time: it would let the overdub track's ring
		 * drain down to its own, less than a plain 4 KB erase. */
		if (od_first >= 0 && pass == 0) {
			mlr_track_t *ot = &mlr_tracks[od_first];
			if (ot->has_content && ot->playing && !ot->fill_seek_pending && !ot->seek_handoff_pending &&
			    !ot->seek_xfade_active && !ring_rebase[od_first] &&
			    ot->pcm.w - ot->pcm.r < OD_REFILL_FIRST_US * MLR_SAMPLE_RATE_HZ / 1000000u) {
				best = od_first;
				od_pick = true;
				best_avail = ot->pcm.w - ot->pcm.r;
				best_speed = ot->speed_frac ? ot->speed_frac : 1u;
			}
		}
		for (int i = 0; i < MLR_NUM_TRACKS && !od_pick; i++) {
			int t = (fill_rr + i) % MLR_NUM_TRACKS;
			mlr_track_t *tr = &mlr_tracks[t];
			/* a cut still pending can't take a refill (the fill stops
			 * at it): it would win every time with its draining ring and
			 * starve the others. One held for an overdub's flush
			 * (od_seek_held) plays on from the old place meanwhile, the
			 * refill too: its ring would run dry at speed. */
			if (!tr->has_content || !tr->playing || (tr->fill_seek_pending && !od_seek_held(t)) ||
			    tr->seek_handoff_pending || tr->seek_xfade_active || ring_rebase[t]) continue;
			uint32_t avail = tr->pcm.w - tr->pcm.r;
			if (avail > ring_size(tr) - (ring_size(tr) >> 4) && !tr->fill_seek_pending) continue;
			uint32_t speed = tr->speed_frac ? tr->speed_frac : 1u;
			lows += refill_low(tr, avail);
			/* avail / speed < best_avail / best_speed, without dividing */
			if (best < 0 || (uint64_t)avail * best_speed < (uint64_t)best_avail * speed) {
				best = t;
				best_avail = avail;
				best_speed = speed;
			}
		}
		if (best < 0) break;
		mlr_track_t *tr = &mlr_tracks[best];
		bool low = refill_low(tr, best_avail);
		if (pass > 0 && !low) break;
		uint32_t share = low && lows > 1 ? REFILL_SHARE_BYTES * 2u / (3u * tr->channels) : 0u;
		fill_pcm_ring_limited(best, share);
		fill_rr = (best + 1) % MLR_NUM_TRACKS;
		if (tr->pcm.w - tr->pcm.r <= best_avail) break;  /* nothing to read (a seek came in) */
	}

	serve_seeks();

	/* 3b. An overdub with od_pds: after the refills, more of the pages the
	 *     writer can program (in the erase's suspends too), up to
	 *     PAGE_DRAIN_PDS a call in all, while the rings hold and no cut
	 *     waits: with the erase in flight most of the time, four a call
	 *     fell behind a stereo pass (375 pages a second). Before the
	 *     refills they held a short loop's ring off across a cut's
	 *     crossfade (card monkey seed 44). */
#if MLR_ERASE_SUSPEND
	if (od_flush_track >= 0 && od_pds()) od_pds_drain();
#endif

	/* 4. Prepare one wrap crossfade preview opportunistically. */
	for (int i = 0; i < MLR_NUM_TRACKS; i++) {
		int t = (wrap_preview_rr + i) % MLR_NUM_TRACKS;
		if (mlr_tracks[t].has_content && mlr_tracks[t].playing) {
			prepare_wrap_preview(t);
			wrap_preview_rr = (t + 1) % MLR_NUM_TRACKS;
			break;
		}
	}

	/* 5. Handle pending clear (quick — one sector erase per call). Not
	 *    while a take or an overdub writes pages: an erase in flight holds
	 *    them off (the RAM side of the clear is done already). */
	int clear_track = clear_pending_track();
	if (clear_track >= 0 && !bg_busy() && rec_track_idx < 0 && od_flush_track < 0)
		clear_step(clear_track);

	if (!hdr_write_pending && hdr_rewrite_pending_mask &&
	    mlr_page_ring.r == mlr_page_ring.w && od_flush_track < 0 &&
	    rec_track_idx < 0 && clear_pending_track() < 0 &&
	    !copy_pending && copy_dst_track < 0 &&
	    !scene_save_requested && !scene_save_pending && !mlr_scene_saving) {
		for (int t = 0; t < MLR_NUM_TRACKS; t++) {
			uint8_t bit = (uint8_t)(1u << t);
			if (!(hdr_rewrite_pending_mask & bit)) continue;
			hdr_rewrite_pending_mask &= (uint8_t)~bit;
			if (!mlr_tracks[t].has_content || mlr_tracks[t].length_samples == 0)
				break;
			hdr_write_track = t;
			hdr_write_start_playback = false;
			__dmb();
			hdr_write_pending = true;
			break;
		}
	}

	/* 6. Write header after recording stops or metadata changes (a clear
	 *    queued for the track goes first: it erases the header that is in
	 *    flash before this one, never this one). A take lands with a page
	 *    program, no erase. */
	if (hdr_write_pending && mlr_page_ring.r == mlr_page_ring.w && !clear_pending[hdr_write_track] &&
	    !rebasing && !bg_busy() && write_track_header(hdr_write_track, hdr_write_start_playback)) {
		hdr_write_pending = false;
		hdr_write_start_playback = false;
		mlr_flushing = false;
	}

	if (copy_pending && !hdr_write_pending && clear_pending_track() < 0 &&
	    rec_track_idx < 0 && mlr_page_ring.r == mlr_page_ring.w && !rebasing &&
	    !bg_busy() && od_flush_track < 0) {
		copy_track_task();
	}

	/* 7. No header write pending: flushing ends once page ring is drained */
	if (!hdr_write_pending && !copy_pending && copy_dst_track < 0 &&
	    mlr_flushing && rec_track_idx < 0 && od_flush_track < 0 &&
	    mlr_page_ring.r == mlr_page_ring.w &&
	    hdr_rewrite_pending_mask == 0) {
		mlr_flushing = false;
	}

	/* (hdr_staging, which an overdub pass lands with, is the scene blob) */
	if (scene_save_requested && !hdr_write_pending && clear_pending_track() < 0 &&
	    !copy_pending && copy_dst_track < 0 && od_flush_track < 0 && !bg_busy() &&
	    rec_track_idx < 0 && mlr_page_ring.r == mlr_page_ring.w) {
		scene_save_requested = false;
		scene_save_bytes = scene_serialize();
		if (scene_save_bytes == 0) {
			finish_scene_save();
		} else {
			scene_save_total_pages = (scene_save_bytes + MLR_PAGE_SIZE - 1) / MLR_PAGE_SIZE;
			scene_save_total_sectors = (scene_save_bytes + MLR_SECTOR_SIZE - 1) / MLR_SECTOR_SIZE;
			scene_save_sector = 0;
			scene_sector_erased = false;
			scene_page_idx = 0;
			__dmb();
			scene_save_pending = true;
		}
	}

	/* 8. Scene save — interleaved: erase one sector, then program one
	 *    256-byte page per io_task call.  Ring refills happen between
	 *    each page write, keeping audio fed even at high speeds. */
	if (scene_save_pending && !hdr_write_pending && clear_pending_track() < 0 &&
	    !copy_pending && copy_dst_track < 0 && od_flush_track < 0 && !bg_busy() &&
	    rec_track_idx < 0 && mlr_page_ring.r == mlr_page_ring.w) {
		uint32_t sector_off = MLR_SCENE_OFFSET + (uint32_t)scene_save_sector * MLR_SECTOR_SIZE;

		if (!scene_sector_erased) {
			/* phase 1: erase the sector (in the background, or plain once
			 * the rings can ride it out) */
			if (!sector_erase_job(sector_off)) return;
			scene_sector_erased = true;
			scene_page_idx = 0;
		} else {
			/* phase 2: program one 256-byte page (~0.7ms) */
			uint32_t blob_off = (uint32_t)scene_save_sector * MLR_SECTOR_SIZE
			                  + (uint32_t)scene_page_idx * MLR_PAGE_SIZE;
			PERF_FLASH_PROGRAM(sector_off + (uint32_t)scene_page_idx * MLR_PAGE_SIZE,
				&scene_blob[blob_off], MLR_PAGE_SIZE);
			scene_page_idx++;

			uint32_t programmed_pages =
				(uint32_t)scene_save_sector * SCENE_PAGES_PER_SECTOR + (uint32_t)scene_page_idx;
			if (programmed_pages >= scene_save_total_pages) {
				finish_scene_save();
			} else if (scene_page_idx >= SCENE_PAGES_PER_SECTOR) {
				/* sector complete — advance to next */
				scene_save_sector++;
				scene_sector_erased = false;
				if ((uint32_t)scene_save_sector >= scene_save_total_sectors) {
					finish_scene_save();
				}
			}
		}
	}

	/* 9. Erase the spare after a take or a copy landed (last: every other
	 *    flash job goes first; a copy waiting for the spare lets it run).
	 *    Header rewrites and a scene save wait for a copy, so a copy that
	 *    waits for the spare doesn't wait for them. During an overdub
	 *    session flush_od_page erases it; before its first pass, no big
	 *    block across the track's wrap (ERASE_WAIT). */
	bool copy_waits = copy_pending && copy_slot == 0xFF;
	if (spare_state == SPARE_DIRTY && !hdr_write_pending && clear_pending_track() < 0 &&
	    (copy_waits || (hdr_rewrite_pending_mask == 0 && !scene_save_requested && !scene_save_pending)) &&
	    rec_track_idx < 0 && od_flush_track < 0 && mlr_page_ring.r == mlr_page_ring.w)
		spare_erase_step(mlr_od_track >= 0 ? ERASE_WAIT : ERASE_FREE, false);
}

/* Core 1 state back to power-up (mlr_init; the host tests also use it for a
 * simulated power loss in the middle of a flash job). */
static void MLR_COLD_FUNC engine_reset_statics(void)
{
	rec_track_idx = -1;
	rec_flash_offset = 0;
	rec_samples = rec_bytes = 0;
	rec_bit_acc = 0;
	rec_bit_count = 0;
	od_pass_bytes = od_passes = 0;
	od_flush_track = -1;
	od_live = od_junction_pending = od_discard = od_copy_old = false;
	od_junction_sample = 0;
	od_tgt = 0xFF;
	od_done = od_split = 0;
	od_wait_noted = false;
#if MLR_ERASE_SUSPEND
	if (bge_on) flash_sus_finish();  /* (the slot map is read again next) */
	bge_on = false;
	bge_job = false;
	sus_ok = -1;
	sus_reinits = 0;
#endif
	bge_big = false;
	hdr_write_pending = false;
	hdr_write_track = -1;
	hdr_write_start_playback = false;
	hdr_rw_erasing = false;
	hdr_rw_pages = 0;
	hdr_page_holding = false;
	erased_this_call = false;
	rec_behind = false;
	hdr_rewrite_pending_mask = 0;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) clear_pending[t] = false;
	copy_pending = false;
	copy_src_track = copy_dst_track = -1;
	copy_dst_mask = 0;
	copy_bytes_total = copy_bytes_done = 0;
	copy_slot = 0xFF;
	mlr_copying = false;
	scene_save_requested = scene_save_pending = scene_save_followup_requested = false;
	scene_save_sector = 0;
	scene_sector_erased = false;
	scene_page_idx = 0;
	scene_save_bytes = scene_save_total_pages = scene_save_total_sectors = 0;
	erase_holding = false;
	for (int t = 0; t < MLR_NUM_TRACKS; t++) ring_rebase[t] = false;
	fill_rr = wrap_preview_rr = 0;
	mlr_wrap_event_mask = 0;
	blk_pos = MLR_BLOCK_FRAMES;
	recall_apply_events = NULL;
	recall_apply_count = recall_apply_idx = 0;
	recall_apply_active_after = 0;
	recall_apply_record = recall_apply_clear_undo = false;
	recall_snapshot_pending = false;
	recall_snapshot_phase = recall_snapshot_track = recall_snapshot_track_step = recall_snapshot_pattern = 0;
	recall_snapshot_slot = 0;
	recall_snapshot_record = false;
	recall_match_cut_mask = 0;
	mlr_od_track = -1;
	mlr_od_state = MLR_OD_IDLE;
}

/* ---- Sample manager (core 1, engine idle, mlr_io_task not running) ---- */

void MLR_COLD_FUNC mlr_slot_drop_claims(int track)
{
	if (track < 0 || track >= MLR_NUM_TRACKS) return;
	int s;
	while ((s = slot_find_claim(track, mlr_slot_of[track])) >= 0)
		flash_range_erase(MLR_SLOT_OFFSET(s), MLR_SECTOR_SIZE);
	uint32_t off = mlr_track_flash_offset(track);
	if (!sector_blank(off))
		flash_range_erase(off, MLR_SECTOR_SIZE);
	/* An upload follows, maybe cut short: once this slot is the spare, the
	 * eraser checks all of it. */
	slot_dirty[mlr_slot_of[track]] = MLR_TRACK_FLASH_SIZE;
}

uint32_t MLR_COLD_FUNC mlr_slot_next_seq(void)
{
	return ++slot_seq;
}

/* ------------------------------------------------------------------ */
/* Tracks from earlier firmware                                       */
/* ------------------------------------------------------------------ */

/* Runs once at boot, so keep it in flash rather than copied to RAM. */
#ifndef CONV_FLASH_FUNC  /* the host simulator (tools/sim) sets it empty */
#define CONV_FLASH_FUNC __attribute__((section(".flashdata.convert_text")))
#endif

/* 12-bit PCM ('MLRP') can't read the ADPCM tracks of earlier firmware
 * ('MLR4', 'MLR6', or 48 kHz before 1.2.0): they fail the header check and
 * load as empty tracks, so there is nothing to convert. */
void CONV_FLASH_FUNC mlr_convert_legacy_tracks(mlr_convert_progress_fn progress)
{
	(void)progress;
}

#ifdef MLR_PERF_PROFILING
/* ------------------------------------------------------------------ */
/* Stereo-engine CPU test (perf build, rig message EE)                */
/* ------------------------------------------------------------------ */
/*
 * Times a block-processed mix of six tracks on core 1 (same M0+ and
 * clock as core 0, code in RAM) through the block mixer kernel
 * (mix_block.c, mb_render): per frame and track, the packed ring read
 * and linear interpolation at the track's speed, volume, the ladder
 * filter at 8 kHz or open (passthrough) and centre balance, per channel.
 * Mono or stereo tracks. The audio is whatever is in the track rings,
 * read as packed frames; nothing is written to them. Only the cost
 * matters: transitions, wraps and fades are left out. Static: core 1's
 * stack is small.
 */
static mb_track_t bench_mb[MLR_NUM_TRACKS];

/* mode: bit 0 stereo, bit 1 filter on, bit 2 fractional speed (1.17x),
 * bits 8..15 block size (frames). Bit 3 (the block kernel) is always on
 * now: the scalar loop it was compared with read the int16 rings, which
 * are gone. Returns cycles per output frame (all six tracks), x16. */
uint32_t __not_in_flash_func(mlr_perf_stereo_bench)(uint32_t mode)
{
	const bool stereo = mode & 1u, filt = mode & 2u, frac = mode & 4u;
	uint32_t block = (mode >> 8) & 0xFFu;
	if (block == 0 || block > 32) block = 16;
	const uint32_t frames = 2048;
	memset(bench_mb, 0, sizeof(bench_mb));
	for (int t = 0; t < MLR_NUM_TRACKS; t++) {
		mb_track_t *k = &bench_mb[t];
		k->pbuf = mlr_tracks[t].pcm.buf;
		k->size = mlr_ring_frames(stereo ? 2u : 1u);
		k->speed = frac ? 300 : 256;
		k->stereo = stereo;
		k->vol = k->vol_target = 230;
		uint32_t slot = filt ? 3u : MB_LPF_OPEN;
		k->lpf_pos = k->lpf_target = slot << 20;
		mb_lpf_set_coef(k, mb_lpf_coef[slot]);
		k->pan_gl = k->pan_gl_cur = k->pan_gr = k->pan_gr_cur = 23170;
	}
	int32_t mixL[32], mixR[32];
	volatile int32_t sink = 0;
	uint32_t consumed;
	uint32_t irq = save_and_disable_interrupts();
	uint32_t t0 = timer_hw->timerawl;
	for (uint32_t done = 0; done < frames; done += block) {
		for (uint32_t i = 0; i < block; i++) mixL[i] = mixR[i] = 0;
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			mb_render(&bench_mb[t], mixL, mixR, block, UINT32_MAX, UINT32_MAX, &consumed);
		for (uint32_t i = 0; i < block; i++) sink += mixL[i] + mixR[i];
	}
	uint32_t us = timer_hw->timerawl - t0;
	restore_interrupts(irq);
	(void)sink;
	return (uint32_t)(((uint64_t)us * (clock_get_hz(clk_sys) / 1000000u) * 16u) / frames);
}
#endif

/* Set once a crash reboot is under way: the flash wrappers (flash_guard.c)
 * and the erase driver park on it. Defined for host builds too, which link
 * flash_guard.c. */
volatile uint32_t mlr_crashing = 0;

#ifndef MLR_SIM
/* A crash or a panic (TinyUSB's IRQ handlers panic on what they don't
 * expect) used to leave that core spinning with interrupts blocked: on the
 * card with a grid plugged in, core 1 died, the grid froze for good, and
 * audio played on. Reboot instead, through the watchdog (register writes
 * only: nothing from flash), and leave a record in the watchdog scratch
 * registers, which survive the reboot: [0] MLR_CRASH_MAGIC | kind, [1] the
 * panic message / the faulting PC, [2] the core, [3] USB interrupt status /
 * the faulting LR. main.cpp reports it at the next boot. */
#include "hardware/structs/watchdog.h"
#include "hardware/structs/psm.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/usb.h"
#include "hardware/structs/timer.h"

/* A reset while the chip erases leaves the bootrom reading garbage, and the
 * card stops in BOOTSEL. So the other core parks before its next erase or
 * program (flash_sus.c fs_op, flash_guard.c) and this waits out an erase
 * already running: a 64 KB block takes up to 2 s (W25Q128 max), one this
 * core left running when it crashed included. A suspended erase is fine. */
#define MLR_CRASH_FLASH_SETTLE_US 2500000u

void __attribute__((noreturn)) __not_in_flash_func(mlr_crash_reboot)(uint32_t kind, uint32_t a, uint32_t b)
{
	mlr_crashing = 1u;
	__dmb();
	watchdog_hw->scratch[0] = MLR_CRASH_MAGIC | (kind & 0xFFu);
	watchdog_hw->scratch[1] = a;
	watchdog_hw->scratch[2] = sio_hw->cpuid;
	watchdog_hw->scratch[3] = b;
	if (kind != MLR_CRASH_WEDGED) {  /* (a wedged chip never finishes) */
		uint32_t t0 = timer_hw->timerawl;
		while (timer_hw->timerawl - t0 < MLR_CRASH_FLASH_SETTLE_US) __asm volatile("nop");
	}
	psm_hw->wdsel = PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS | PSM_WDSEL_XOSC_BITS);
	watchdog_hw->ctrl = WATCHDOG_CTRL_TRIGGER_BITS;
	for (;;) __asm volatile("nop");
}

void __attribute__((noreturn)) __not_in_flash_func(mlr_panic)(const char *fmt, ...)
{
	mlr_crash_reboot(MLR_CRASH_PANIC, (uint32_t)fmt, usb_hw->ints);
}

void __attribute__((used)) __not_in_flash_func(mlr_hardfault_c)(const uint32_t *sp)
{
	mlr_crash_reboot(MLR_CRASH_FAULT, sp[6], sp[5]);  /* stacked PC, LR */
}

void __attribute__((naked, used, section(".time_critical.isr_hf"))) isr_hardfault(void)
{
	__asm volatile(
		"movs r0, #4\n"
		"mov r1, lr\n"
		"tst r0, r1\n"
		"beq 1f\n"
		"mrs r0, psp\n"
		"b 2f\n"
		"1: mrs r0, msp\n"
		"2: ldr r1, =mlr_hardfault_c\n"
		"bx r1\n"
		".ltorg\n");
}
#endif
