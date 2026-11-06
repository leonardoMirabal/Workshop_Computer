/* Counters mlr.c keeps in the host build (MLR_SIM), defined in sim.c. */
#ifndef SIM_COUNTERS_H
#define SIM_COUNTERS_H
#include <stdint.h>
extern uint32_t mlr_sim_pcm_underruns[6];
extern uint32_t mlr_sim_rec_page_drops;
extern uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
extern uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;
#endif
