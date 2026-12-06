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
#include "mlr.h"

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

/* Power loss (the card monkey): sim_pl_left > 0 cuts the power at that
 * many flash erases / programs from now (the one cut left half done), then
 * sim_pl_hook() (never returns). sim_flash_strict: no write outside the
 * track / scene area, no program over unerased bytes. sim_flash_ops counts
 * writes. */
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

#define AREA_LO MLR_TRACK_OFFSET(0)
#define AREA_HI (MLR_SCENE_OFFSET + MLR_SCENE_SECTORS * FLASH_SECTOR_SIZE)

void flash_range_erase(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad erase %u %zu\n", off, count); exit(2);
	}
	if (sim_flash_strict && (off < AREA_LO || off + count > AREA_HI))
		strict_fail("flash-oob", "erase %u +%u outside the track / scene area (end %u)", off, (uint32_t)count, AREA_HI);
	if (pl_cut_now()) { pl_tear_erase(off, count); sim_pl_hook(); }
	memset(&sim_flash[off], 0xFF, count);
	sim_flash_ops++;
	sim_flash_busy_ns += (uint64_t)(count / FLASH_SECTOR_SIZE) * SIM_ERASE_NS;
}

void flash_range_program(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE || off + count > SIM_FLASH_BYTES) {
		fprintf(stderr, "bad program %u %zu\n", off, count); exit(2);
	}
	if (sim_flash_strict) {
		if (off < AREA_LO || off + count > AREA_HI)
			strict_fail("flash-oob", "program %u +%u outside the track / scene area (end %u)", off, (uint32_t)count, AREA_HI);
		for (size_t i = 0; i < count; i++)
			if ((sim_flash[off + i] & data[i]) != data[i])
				strict_fail("flash-overprogram", "program at %u+%u over unerased byte %02x", off, (uint32_t)i,
				            sim_flash[off + i]);
	}
	if (pl_cut_now()) { pl_tear_program(off, data, count); sim_pl_hook(); }
	for (size_t i = 0; i < count; i++) sim_flash[off + i] &= data[i];
	sim_flash_ops++;
	sim_flash_busy_ns += (uint64_t)(count / FLASH_PAGE_SIZE) * SIM_PROGRAM_NS;
}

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
