/*
 * Host card environment (tools/sim/card): the flash chip as a RAM array
 * with the card chip's timing (sim_timing.h: core 1 blocked for each erase
 * and page program, its XIP reads charged per byte, the spare's background
 * erase through sim_flash_sus.h), simulated time, the counters mlr.c keeps
 * in the host build (sim_counters.h), and a virtual 16x8 grid in place of
 * monome_ws (key events in, LED frames out; rig replies kept).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hardware/flash.h"
#include "pico/time.h"
#include "mlr.h"
#include "sim_counters.h"
#include "monome_ws.h"
#include "device_mode.h"
#include "sim_card.h"

uint8_t sim_flash[SIM_FLASH_BYTES];
uint32_t mlr_sim_pcm_underruns[6];
void (*mlr_sim_fill_hook)(int t, uint32_t i);
uint32_t mlr_sim_seek_waits[6], mlr_sim_seek_wait_episodes, mlr_sim_seek_wait_max, mlr_sim_seek_wait_run[6];
uint32_t mlr_sim_rec_page_drops;
uint32_t mlr_sim_seek_yields, mlr_sim_wrap_fades;
int (*mlr_sim_preview_hold)(int t);
uint32_t mlr_sim_erase_forced;
uint32_t mlr_sim_takes_behind;
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;
uint32_t mlr_sim_overdub_skips, mlr_sim_overdub_erase_waits, mlr_sim_overdub_lands;
uint32_t mlr_sim_overdub_pds_pages;
uint32_t mlr_sim_flash_last_us;

uint64_t sim_now_ns;
uint64_t sim_c1_busy_ns;
uint64_t sim_read_ns = SIM_CARD_READ_NS;
uint64_t sim_loop_ns = SIM_CARD_LOOP_NS;
uint32_t time_us_32(void) { return (uint32_t)(sim_now_ns / 1000u); }

#include "sim_timing.h"

void mlr_sim_xip_read(uint32_t bytes) { sim_c1_busy_ns += (uint64_t)bytes * sim_read_ns; }
void mlr_sim_xip_scan(uint32_t bytes) { sim_c1_busy_ns += (uint64_t)bytes * SIM_SCAN_NS_PER_BYTE; }

#include "flash_sus.h"
#define SUS_IN_FLIGHT() (flash_sus_state() != FLASH_SUS_IDLE)
/* (a page program in an erase suspend: sim_flash_sus.h, flash_sus_program_page) */
static int sim_sus_pds;

/* Power loss (the card monkey): sim_pl_left > 0 cuts the power at that
 * many flash erases / programs from now (the one cut left half done, as
 * monkey.c's pl_tear_*), then sim_pl_hook() (never returns). sim_flash_strict
 * adds the engine monkey's rules: no write outside the scene/slot area, no
 * program over unerased bytes. sim_flash_ops counts writes (the monkey's
 * "flash changed"). */
long sim_pl_left;
uint64_t sim_pl_rng = 1;
void (*sim_pl_hook)(void);
int sim_flash_strict;
long sim_flash_ops;
void (*sim_flash_fail)(const char *kind, const char *msg);

static uint32_t pl_rnd(void)
{
	sim_pl_rng ^= sim_pl_rng << 13; sim_pl_rng ^= sim_pl_rng >> 7; sim_pl_rng ^= sim_pl_rng << 17;
	return (uint32_t)(sim_pl_rng >> 16);
}
static int pl_cut_now(void) { return sim_pl_left > 0 && sim_pl_hook && --sim_pl_left == 0; }

static void pl_tear_erase(uint32_t off, size_t count)
{
	uint32_t ns = (uint32_t)(count / FLASH_SECTOR_SIZE);
	uint32_t k = pl_rnd() % ns;
	memset(&sim_flash[off], 0xFF, (size_t)k * FLASH_SECTOR_SIZE);
	uint8_t *p = &sim_flash[off + k * FLASH_SECTOR_SIZE];
	uint32_t mode = pl_rnd() % 4, frac = pl_rnd() % 1024;
	for (uint32_t i = 0; i < FLASH_SECTOR_SIZE; i++) {
		if (mode == 1 && pl_rnd() % 1024 < frac) p[i] = 0xFF;
		else if (mode == 2) p[i] |= (uint8_t)(pl_rnd() & pl_rnd());
		else if (mode == 3 && pl_rnd() % 1024 < frac) p[i] |= (uint8_t)pl_rnd();
	}
}

static void pl_tear_program(uint32_t off, const uint8_t *data, size_t count)
{
	uint32_t k = pl_rnd() % (uint32_t)(count + 1);
	int scatter = pl_rnd() % 3 == 0;
	for (uint32_t i = 0; i < count; i++) {
		if (i < k) sim_flash[off + i] &= data[i];
		else if (i == k || scatter) sim_flash[off + i] &= (uint8_t)(data[i] | pl_rnd());
	}
}

static void strict_fail(const char *kind, const char *fmt, uint32_t a, uint32_t b, uint32_t c)
{
	char m[160];
	snprintf(m, sizeof m, fmt, a, b, c);
	if (sim_flash_fail) sim_flash_fail(kind, m);
	fprintf(stderr, "%s: %s\n", kind, m);
	exit(2);
}

#define AREA_LO MLR_SCENE_OFFSET
#define AREA_HI MLR_SLOT_OFFSET(MLR_NUM_SLOTS)

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad erase %u %zu\n", off, count); exit(2);
	}
	if (SUS_IN_FLIGHT()) { fprintf(stderr, "erase %u with a background erase in flight\n", off); exit(2); }
	if (sim_flash_strict && (off < AREA_LO || off + count > AREA_HI))
		strict_fail("flash-oob", "erase %u +%u outside the scene/slot area (end %u)", off, (uint32_t)count, AREA_HI);
	if (pl_cut_now()) { pl_tear_erase(off, count); sim_pl_hook(); }
	memset(&sim_flash[off], 0xFF, count);
	sim_flash_ops++;
	uint64_t ns = 1000ull * sim_t_erase_us((uint32_t)count);
	sim_c1_busy_ns += ns;
	mlr_sim_flash_last_us = (uint32_t)(ns / 1000u);
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad program %u %zu\n", off, count); exit(2);
	}
	if (SUS_IN_FLIGHT() && !sim_sus_pds) { fprintf(stderr, "program %u with a background erase in flight\n", off); exit(2); }
	if (sim_flash_strict) {
		if (off < AREA_LO || off + count > AREA_HI)
			strict_fail("flash-oob", "program %u +%u outside the scene/slot area (end %u)", off, (uint32_t)count, AREA_HI);
		for (size_t i = 0; i < count; i++)
			if ((sim_flash[off + i] & data[i]) != data[i])
				strict_fail("flash-overprogram", "program at %u+%u over unerased byte %02x", off, (uint32_t)i,
				            sim_flash[off + i]);
	}
	if (pl_cut_now()) { pl_tear_program(off, data, count); sim_pl_hook(); }
	for (size_t i = 0; i < count; i++) sim_flash[off + i] &= data[i];
	sim_flash_ops++;
	uint64_t ns = 1000ull * sim_t_prog_us((uint32_t)count);
	sim_c1_busy_ns += ns;
	mlr_sim_flash_last_us = (uint32_t)(ns / 1000u);
}

#define SUS_FAIL(kind, ...) do { fprintf(stderr, kind ": " __VA_ARGS__); fprintf(stderr, "\n"); exit(2); } while (0)
#define SUS_CUT() pl_cut_now()
#define SUS_TEAR(off, len) pl_tear_erase((off), (len))
#define SUS_UNWIND() sim_pl_hook()
#define SUS_WROTE() (sim_flash_ops++)
#define SUS_LAT 1
#define SUS_BUSY(ns) (sim_c1_busy_ns += (ns))
#define SUS_AREA_LO MLR_SCENE_OFFSET
#define SUS_AREA_HI MLR_SLOT_OFFSET(MLR_NUM_SLOTS)
#include "sim_flash_sus.h"

long sim_bg_erases(void) { return sim_sus_erases; }

/* The power goes now: a background erase in flight is left half done. */
void sim_power_off_now(void) { sim_sus_power_off(); }

/* The switch as the ADC reads it at power-up (main.cpp
 * boot_switch_held_down): 2048 = middle, 0 = down. */
uint16_t sim_boot_adc = 2048;

/* ---- virtual grid ---- */

monome_ws_state_t g_monome_ws;
uint8_t sim_grid_led[SIM_GRID_ROWS][SIM_GRID_COLS];
static monome_ws_event_t evq[MONOME_WS_EVENT_QUEUE_SIZE];
static unsigned evw, evr;

uint32_t sim_grid_event_drops;
long sim_grid_frames;

/* As monome_ws.c event_push: a full queue drops the event. */
void sim_grid_key(int x, int y, int z)
{
	if (evw - evr >= MONOME_WS_EVENT_QUEUE_SIZE - 1) { sim_grid_event_drops++; return; }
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

/* The last rig reply (main.cpp rig_reply through monome_ws_device_write). */
uint8_t sim_rig_reply[2 + 4 * 64];
uint32_t sim_rig_reply_len;

void monome_ws_init(monome_ws_transport_t transport, uint8_t device_cdc_itf) { (void)transport; (void)device_cdc_itf; }
void monome_ws_task(void) {}
void monome_ws_connect(int cdc_idx) { (void)cdc_idx; }
void monome_ws_disconnect(void) {}
void monome_ws_rx_feed(const uint8_t *data, uint32_t len) { (void)data; (void)len; }
void monome_ws_send_discovery(void) {}
bool monome_ws_device_write(const uint8_t *data, uint32_t len)
{
	if (len > sizeof sim_rig_reply) len = sizeof sim_rig_reply;
	memcpy(sim_rig_reply, data, len);
	sim_rig_reply_len = len;
	return true;
}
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
	sim_grid_frames++;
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
