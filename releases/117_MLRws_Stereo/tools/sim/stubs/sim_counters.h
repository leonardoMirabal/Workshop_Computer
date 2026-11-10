/* Counters mlr.c keeps in the host build (MLR_SIM), defined in sim.c. */
#ifndef SIM_COUNTERS_H
#define SIM_COUNTERS_H
#include <stdint.h>
extern uint32_t mlr_sim_pcm_underruns[6];
/* A cut waiting for core 1 with its old audio about to run out: faded
 * out, silent until the handoff (frames per track; waits; the longest,
 * frames; the current wait's length per track). */
extern uint32_t mlr_sim_seek_waits[6], mlr_sim_seek_wait_episodes, mlr_sim_seek_wait_max, mlr_sim_seek_wait_run[6];
extern uint32_t mlr_sim_rec_page_drops;
/* serve_seeks left a cut pending: a ring due a refill first, or the
 * call's primes used up (mlr.c SEEKS_PER_CALL). */
extern uint32_t mlr_sim_seek_yields;
/* Loop wraps faded out and in: no crossfade ready in time (mlr.c
 * wrap_fade_check). */
extern uint32_t mlr_sim_wrap_fades;
extern uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
extern uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;
extern uint32_t mlr_sim_overdub_skips, mlr_sim_overdub_erase_waits, mlr_sim_overdub_lands;
/* Overdub pages programmed in the spare erase's suspends (mlr.c od_pds). */
extern uint32_t mlr_sim_overdub_pds_pages;
/* Plain erases the hold-off let through with a playback ring low. */
extern uint32_t mlr_sim_erase_forced;
/* Fresh takes started behind the spare's erase (mlr.c take_admit). */
extern uint32_t mlr_sim_takes_behind;
/* Latency the simulated chip charged for the last erase or program (us),
 * which mlr.c reads instead of timing the call. */
extern uint32_t mlr_sim_flash_last_us;
/* Core 1 read that many bytes of flash: a refill (cached XIP) or a blank
 * check (uncached); the simulated time it takes (sim_timing.h). */
void mlr_sim_xip_read(uint32_t bytes);
/* Called before each frame a ring fill copies (track, frame index
 * in this fill), when set: core 0 acting in the middle of a fill. */
extern void (*mlr_sim_fill_hook)(int t, uint32_t i);
/* When set and true for track t: core 1 doesn't get to t's wrap preview
 * this call (late previews, sim wrapslate). */
extern int (*mlr_sim_preview_hold)(int t);
void mlr_sim_xip_scan(uint32_t bytes);
#endif
