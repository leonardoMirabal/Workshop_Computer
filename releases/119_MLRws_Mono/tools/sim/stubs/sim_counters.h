/* Counters mlr.c keeps in the host build (MLR_SIM), defined in sim.c. */
#ifndef SIM_COUNTERS_H
#define SIM_COUNTERS_H
#include <stdint.h>
extern uint32_t mlr_sim_pcm_underruns[6];
extern uint32_t mlr_sim_rec_page_drops;
extern uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
extern uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;
/* Loop wraps faded out and in: no crossfade ready in time (mlr.c
 * wrap_fade_check). */
extern uint32_t mlr_sim_wrap_fades;
/* When set and true for track t: core 1 doesn't get to t's wrap preview
 * this call (late previews, sim wrapslate). */
extern int (*mlr_sim_preview_hold)(int t);
/* Called before each frame a ring fill decodes (track, frame index in
 * this fill or reverse chunk), when set: core 0 acting in the middle of a
 * fill, or the time a fill takes. */
extern void (*mlr_sim_fill_hook)(int t, uint32_t i);
#endif
