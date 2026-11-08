/*
 * The perf build's counters and hooks main.cpp reads or calls
 * (MLR_PERF_PROFILING), for the host card: mlr.c builds as in tools/sim
 * (its own MLR_SIM counters, sim_counters.h), so these stay at zero except
 * where card.cpp copies a sim counter in (mlr_perf_takes_behind). Also
 * flash_guard.c's boot check (the chip as big as the layout).
 */
#include <stdbool.h>
#include <stdint.h>
#include "mlr.h"

volatile bool mlr_flash_too_small;
volatile uint8_t mlr_flash_chip_mb = (uint8_t)(MLR_FLASH_BYTES >> 20);
void mlr_flash_check_size(void) {}

volatile mlr_perf_t mlr_perf;
volatile uint32_t mlr_perf_reset_request;
volatile uint32_t mlr_perf_process_sample_count;
volatile uint32_t mlr_perf_process_sample_last_us;
volatile uint32_t mlr_perf_process_sample_max_us;
volatile uint32_t mlr_perf_process_sample_hist[MLR_PERF_HIST_BUCKETS];
volatile uint32_t mlr_perf_isr_cyc_max, mlr_perf_isr_cyc_sum, mlr_perf_isr_count;
volatile uint32_t mlr_perf_mix_cyc_max, mlr_perf_mix_cyc_sum;
volatile uint32_t mlr_perf_filt_cyc_max, mlr_perf_filt_cyc_sum;
volatile uint32_t mlr_perf_isr_steal, mlr_perf_defer_underruns, mlr_perf_defer_min_level = 0xFFFFFFFFu;
volatile uint32_t mlr_perf_worker_cyc_max, mlr_perf_worker_cyc_sum;
volatile uint32_t mlr_perf_pwm_cyc_sum;
volatile uint32_t mlr_perf_probe_max[MLR_PERF_PROBES], mlr_perf_probe_sum[MLR_PERF_PROBES];
uint32_t mlr_perf_cycles_now(void) { return 0; }
void mlr_perf_probe_start(void) {}
void mlr_perf_probe(int i) { (void)i; }
void mlr_perf_note_isr_cycles(uint32_t cycles) { (void)cycles; }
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

volatile uint8_t mlr_perf_c1_doing;
volatile uint32_t mlr_perf_ur_doing[5], mlr_perf_ur_od[4], mlr_perf_ur_first_ms, mlr_perf_reset_ms;
volatile uint32_t mlr_perf_drop_first_ms, mlr_perf_drop_doing[5], mlr_perf_drop_erase[5];
volatile uint32_t mlr_perf_deadline_slices;
volatile uint32_t mlr_flash_verify_last[6];

void mlr_perf_count_grid_frame_drop(void) {}
void mlr_perf_note_grid_poll(uint32_t processed, uint32_t backlog_before, uint32_t backlog_after)
{
	(void)processed; (void)backlog_before; (void)backlog_after;
}
void mlr_perf_count_process_sample(void) { mlr_perf_process_sample_count++; }
void mlr_perf_note_process_sample_us(uint32_t elapsed_us, bool ui_tick) { (void)elapsed_us; (void)ui_tick; }
void mlr_perf_note_ui_section_us(uint32_t section, uint32_t elapsed_us) { (void)section; (void)elapsed_us; }

/* rig EE (stereo-engine CPU test) and EF (flash characterization): not here */
uint32_t mlr_perf_stereo_bench(uint32_t mode) { (void)mode; return 0; }
uint32_t mlr_flashchar(const uint8_t *msg, uint32_t *w) { (void)msg; w[0] = 1; return 1; }
