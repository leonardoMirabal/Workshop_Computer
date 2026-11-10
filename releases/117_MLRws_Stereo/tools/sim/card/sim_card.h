#ifndef SIM_CARD_H
#define SIM_CARD_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define SIM_GRID_COLS 16
#define SIM_GRID_ROWS 8
/* Core 1's XIP reads per byte: a ring refill on the card with the
 * background erase running (the cache cold after each slice), ~300-350 ns
 * per byte (sim_timing.h SIM_READ_SLOW_NS_PER_BYTE); SIM_READ_NS sets it. */
#define SIM_CARD_READ_NS 330u
/* Core 1's loop outside mlr_io_task (USB, the grid redraw), per pass. */
#define SIM_CARD_LOOP_NS 50000u
extern uint64_t sim_now_ns;
extern uint64_t sim_c1_busy_ns;   /* core 1 blocked in a flash op or a read */
extern uint64_t sim_read_ns, sim_loop_ns;
extern uint8_t sim_grid_led[SIM_GRID_ROWS][SIM_GRID_COLS];
extern uint8_t sim_rig_reply[2 + 4 * 64];
extern uint32_t sim_rig_reply_len;
long sim_bg_erases(void);
void sim_power_off_now(void);
extern long sim_pl_left;
extern uint64_t sim_pl_rng;
extern void (*sim_pl_hook)(void);
extern int sim_flash_strict;
extern long sim_flash_ops;
extern void (*sim_flash_fail)(const char *kind, const char *msg);
extern uint16_t sim_boot_adc;
extern uint32_t sim_grid_event_drops;
extern long sim_grid_frames;
void sim_grid_key(int x, int y, int z);
#ifdef __cplusplus
}
#endif
#endif
