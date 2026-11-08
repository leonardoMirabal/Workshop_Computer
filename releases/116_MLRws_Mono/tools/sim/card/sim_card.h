#ifndef SIM_CARD_H
#define SIM_CARD_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define SIM_GRID_COLS 16
#define SIM_GRID_ROWS 8
/* Flash timing, roughly the card's chip: core 1 is busy this long after
 * each erase / page program, so core 0 sees the flush flags as on a card. */
#define SIM_ERASE_NS   30000000ull
#define SIM_PROGRAM_NS   500000ull
extern uint64_t sim_now_ns;
extern uint64_t sim_flash_busy_ns;
extern uint8_t sim_grid_led[SIM_GRID_ROWS][SIM_GRID_COLS];
extern uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
extern uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows;
extern long sim_pl_left;
extern uint64_t sim_pl_rng;
extern void (*sim_pl_hook)(void);
extern int sim_flash_strict;
extern long sim_flash_ops;
extern void (*sim_flash_fail)(const char *kind, const char *msg);
extern uint32_t sim_grid_event_drops;
extern long sim_grid_frames;
void sim_grid_key(int x, int y, int z);
#ifdef __cplusplus
}
#endif
#endif
