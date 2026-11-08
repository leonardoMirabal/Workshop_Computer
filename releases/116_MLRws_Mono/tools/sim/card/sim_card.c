/*
 * Host card environment (tools/sim/card): the flash chip as a RAM array,
 * simulated time, and a virtual 16x8 grid in place of monome_ws (key events
 * in, LED frames out).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hardware/flash.h"
#include "pico/time.h"
#include "monome_ws.h"
#include "device_mode.h"
#include "sim_card.h"

uint8_t sim_flash[SIM_FLASH_BYTES];
uint32_t mlr_sim_pcm_underruns[6];
uint32_t mlr_sim_rec_page_drops;
uint32_t mlr_sim_wrap_fades;
int (*mlr_sim_preview_hold)(int t);
void (*mlr_sim_fill_hook)(int t, uint32_t i);
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;

uint64_t sim_now_ns;
uint64_t sim_flash_busy_ns;
uint32_t time_us_32(void) { return (uint32_t)(sim_now_ns / 1000u); }

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad erase %u %zu\n", off, count); exit(2);
	}
	memset(&sim_flash[off], 0xFF, count);
	sim_flash_busy_ns += (uint64_t)(count / FLASH_SECTOR_SIZE) * SIM_ERASE_NS;
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad program %u %zu\n", off, count); exit(2);
	}
	for (size_t i = 0; i < count; i++) sim_flash[off + i] &= data[i];
	sim_flash_busy_ns += (uint64_t)(count / FLASH_PAGE_SIZE) * SIM_PROGRAM_NS;
}

/* ---- virtual grid ---- */

monome_ws_state_t g_monome_ws;
uint8_t sim_grid_led[SIM_GRID_ROWS][SIM_GRID_COLS];
static monome_ws_event_t evq[MONOME_WS_EVENT_QUEUE_SIZE];
static unsigned evw, evr;

void sim_grid_key(int x, int y, int z)
{
	monome_ws_event_t *e = &evq[evw++ % MONOME_WS_EVENT_QUEUE_SIZE];
	e->type = MONOME_WS_EVENT_GRID_KEY;
	e->grid.x = (uint8_t)x; e->grid.y = (uint8_t)y; e->grid.z = (uint8_t)z;
}

bool monome_ws_event_pop(monome_ws_event_t *out)
{
	if (evr == evw) return false;
	*out = evq[evr++ % MONOME_WS_EVENT_QUEUE_SIZE];
	return true;
}
uint8_t monome_ws_event_backlog(void) { return (uint8_t)(evw - evr); }

void monome_ws_init(monome_ws_transport_t transport, uint8_t device_cdc_itf) { (void)transport; (void)device_cdc_itf; }
void monome_ws_task(void) {}
void monome_ws_connect(int cdc_idx) { (void)cdc_idx; }
void monome_ws_disconnect(void) {}
void monome_ws_rx_feed(const uint8_t *data, uint32_t len) { (void)data; (void)len; }
void monome_ws_send_discovery(void) {}
bool monome_ws_device_write(const uint8_t *data, uint32_t len) { (void)data; (void)len; return true; }
void monome_ws_rig_message(const uint8_t *msg, uint8_t len) { (void)msg; (void)len; }
bool monome_ws_connected(void) { return true; }
monome_ws_protocol_t monome_ws_protocol(void) { return MONOME_WS_PROTOCOL_MEXT; }
monome_ws_device_kind_t monome_ws_device_kind(void) { return MONOME_WS_DEVICE_GRID; }
bool monome_ws_grid_ready(void) { return true; }
uint8_t monome_ws_grid_cols(void) { return SIM_GRID_COLS; }
uint8_t monome_ws_grid_rows(void) { return SIM_GRID_ROWS; }
bool monome_ws_grid_supports_levels(void) { return true; }
void monome_ws_grid_led_set(uint8_t x, uint8_t y, uint8_t level)
{
	if (x < SIM_GRID_COLS && y < SIM_GRID_ROWS) sim_grid_led[y][x] = level;
}
void monome_ws_grid_led_all(uint8_t level) { memset(sim_grid_led, level, sizeof(sim_grid_led)); }
void monome_ws_grid_led_intensity(uint8_t level) { (void)level; }
void monome_ws_grid_refresh(void) {}
bool monome_ws_grid_frame_submit(const uint8_t *levels)
{
	/* levels: MONOME_WS_GRID_MAX_X per row */
	for (int y = 0; y < SIM_GRID_ROWS; y++)
		for (int x = 0; x < SIM_GRID_COLS; x++)
			sim_grid_led[y][x] = levels[y * MONOME_WS_GRID_MAX_X + x];
	return true;
}
void monome_ws_grid_all_off(void) { monome_ws_grid_led_all(0); }
bool monome_ws_arc_ready(void) { return false; }
uint8_t monome_ws_arc_encoders(void) { return 0; }
void monome_ws_arc_led_set(uint8_t ring, uint8_t led, uint8_t level) { (void)ring; (void)led; (void)level; }
void monome_ws_arc_led_all(uint8_t ring, uint8_t level) { (void)ring; (void)level; }
void monome_ws_arc_led_map(uint8_t ring, const uint8_t *levels) { (void)ring; (void)levels; }
void monome_ws_arc_led_intensity(uint8_t ring, uint8_t level) { (void)ring; (void)level; }

/* ---- sample manager: not used ---- */
device_detect_result_t device_mode_detect_protocol(uint32_t timeout_ms)
{
	(void)timeout_ms;
	device_detect_result_t r = { DEVICE_PROTO_NONE, 0, false };
	return r;
}
void device_mode_init(void) {}
void device_mode_inject_byte(uint8_t byte) { (void)byte; }
void device_mode_task(void) {}
