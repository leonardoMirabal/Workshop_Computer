/* Host test of flash_sus.c (the background erase driver) against a fake
 * W25Q-style chip.
 *
 *   make -f flash_sus.mk && ./flash_sus_test [monkey iterations] [seed]
 *
 * The fake chip models BUSY / WEL / SUS, erase progress in virtual time
 * (only while not suspended), suspend latency, the 512 us resume-to-suspend
 * minimum, page program (also during an erase suspend, outside the erasing
 * block, as the W25Q128JV allows), and an erase finishing just as a suspend
 * arrives.
 * It flags as ILLEGAL anything the driver must never do: a command with XIP
 * on, XIP off or on with interrupts enabled, XIP exit / entry while the chip
 * is busy, erase while suspended, a program into the erasing block, erase /
 * program / write enable while busy, erase or program without WEL or in the
 * firmware area, a suspend sooner than 512 us
 * after start / resume, 7Ah when not suspended, unknown opcodes. The harness
 * also checks after every call that the driver's state matches the chip's
 * and that XIP / interrupts are as the API promises, keeps a shadow copy of
 * the flash, and checks XIP-off windows against the slice.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "flash_sus.h"
#include "flash_sus_host.h"

#define CHIP     (16u << 20)
#define FLOOR    0x28000u        /* firmware reserve (160 KB) */
#define T_LO     (15u << 20)     /* driver window: the last 1 MB */
#define T_HI     CHIP

static uint8_t mem[CHIP], shadow[CHIP];

enum { C_IDLE, C_ERASE, C_SUSPENDING, C_SUSPENDED, C_PROGRAM };

static struct {
	uint64_t t;
	int mode;
	bool wel, xip, irq_on;
	uint32_t er_off, er_size, prog_off;
	int64_t er_left;
	uint64_t er_last, resume_t, sus_done_t, prog_done_t, xip_t0, xip_off_max;
	uint8_t prog_buf[256];
	/* model parameters / faults */
	uint32_t erase_us[3], sus_lat, prog_us;
	int64_t resume_penalty;
	bool ignore_suspend, stuck, foreign, wedged;
	uint64_t stuck_until;  /* model time a stuck chip gets going again (0: never) */  /* foreign: someone else resumed; XIP exit while busy is then expected */
	bool prog_sus;      /* the program in progress was issued in an erase suspend */
	bool no_pds;        /* fault: write enable ignored during an erase suspend (no program there) */
	bool pds_resumes;   /* fault: a program in a suspend resumes the erase when done */
	int illegal;
	uint32_t erases_done, suspends_taken, race_hits;
} c;

static int fails;

#define ILLEGAL(...) do { c.illegal++; if (c.illegal <= 10) { \
	printf("    ILLEGAL t=%llu: ", (unsigned long long)c.t); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define CHECK(cond, ...) do { if (!(cond)) { fails++; if (fails <= 40) { \
	printf("    FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static bool chip_busy(void) { return c.mode == C_ERASE || c.mode == C_SUSPENDING || c.mode == C_PROGRAM; }

static void chip_update(void)
{
	if (c.stuck && c.stuck_until && c.t >= c.stuck_until) c.stuck = false;
	if (c.mode == C_ERASE || c.mode == C_SUSPENDING) {
		if (!c.stuck) c.er_left -= (int64_t)(c.t - c.er_last);
		c.er_last = c.t;
		if (c.er_left <= 0) {
			memset(mem + c.er_off, 0xFF, c.er_size);
			if (c.mode == C_SUSPENDING) c.race_hits++;
			c.mode = C_IDLE;
			c.wel = false;
			c.erases_done++;
			return;
		}
		if (c.mode == C_SUSPENDING && c.t >= c.sus_done_t) {
			c.mode = C_SUSPENDED;
			c.suspends_taken++;
		}
	}
	if (c.mode == C_PROGRAM && c.t >= c.prog_done_t) {
		for (int i = 0; i < 256; i++) mem[c.prog_off + i] &= c.prog_buf[i];
		c.mode = c.prog_sus ? (c.pds_resumes ? C_ERASE : C_SUSPENDED) : C_IDLE;
		if (c.mode == C_ERASE) c.resume_t = c.er_last = c.t;
		c.prog_sus = false;
		c.wel = false;
	}
}

static void chip_reset_model(void)
{
	memset(&c, 0, sizeof(c));
	c.xip = true;
	c.irq_on = true;
	c.erase_us[0] = 45000; c.erase_us[1] = 120000; c.erase_us[2] = 150000;
	c.sus_lat = 14;
	c.prog_us = 400;
}

static void advance(uint32_t us) { c.t += us; chip_update(); }

/* ---- hardware layer for flash_sus.c ---- */

uint32_t fs_hw_now(void) { advance(1); return (uint32_t)c.t; }
/* the card reboots here; the model notes it and lets the chip go on */
void fs_hw_wedged(void) { c.wedged = true; c.stuck = false; }
void fs_hw_crash_park(void) {}  /* (no other core here) */
uint32_t fs_hw_irq_off(void) { uint32_t s = c.irq_on; c.irq_on = false; return s; }
void fs_hw_irq_restore(uint32_t s) { c.irq_on = s != 0; }
bool fs_hw_init(uint32_t *snap)
{
	if (!c.xip) ILLEGAL("init with XIP off");
	snap[0] = snap[1] = snap[2] = 0;
	return true;
}
uint32_t fs_hw_firmware_floor(void) { return FLOOR; }

void fs_hw_xip_off(void)
{
	chip_update();
	if (c.irq_on) ILLEGAL("XIP off with interrupts on");
	if (!c.xip) ILLEGAL("XIP off twice");
	if (chip_busy() && !c.foreign) ILLEGAL("XIP exit sequence while the chip is busy (mode %d)", c.mode);
	c.xip = false;
	c.xip_t0 = c.t;
	advance(3);
}

void fs_hw_xip_on(void)
{
	advance(4);
	if (c.irq_on) ILLEGAL("XIP on with interrupts on");
	if (c.xip) ILLEGAL("XIP on twice");
	if (chip_busy()) ILLEGAL("XIP entry (EBh) while the chip is busy (mode %d)", c.mode);
	c.xip = true;
	if (c.t - c.xip_t0 > c.xip_off_max) c.xip_off_max = c.t - c.xip_t0;
}

void fs_hw_xfer(const uint8_t *hdr, uint32_t nhdr, const uint8_t *tx, uint32_t ntx, uint8_t *rx, uint32_t nrx)
{
	chip_update();
	if (c.xip) ILLEGAL("SPI command %02Xh with XIP on", hdr[0]);
	if (c.irq_on) ILLEGAL("SPI command %02Xh with interrupts on", hdr[0]);
	uint8_t op = hdr[0];
	uint32_t addr = nhdr >= 4 ? ((uint32_t)hdr[1] << 16 | (uint32_t)hdr[2] << 8 | hdr[3]) : 0;
	bool busy = chip_busy();
	switch (op) {
	case 0x05: rx[0] = (busy ? 1u : 0u) | (c.wel ? 2u : 0u); break;
	case 0x35: rx[0] = 0x02u | (c.mode == C_SUSPENDED || (c.mode == C_PROGRAM && c.prog_sus) ? 0x80u : 0u); break;
	case 0x06:
		if (busy) ILLEGAL("06h while busy");
		else if (!(c.mode == C_SUSPENDED && c.no_pds)) c.wel = true;
		break;
	case 0x04:
		if (busy) ILLEGAL("04h while busy");
		else c.wel = false;
		break;
	case 0x20: case 0x52: case 0xD8: {
		int k = op == 0x20 ? 0 : op == 0x52 ? 1 : 2;
		uint32_t size = k == 0 ? 4096u : k == 1 ? 32768u : 65536u;
		if (busy) ILLEGAL("erase %02Xh while busy", op);
		else if (c.mode == C_SUSPENDED) ILLEGAL("erase %02Xh while suspended", op);
		else if (!c.wel) ILLEGAL("erase without WEL");
		else if (addr & (size - 1u)) ILLEGAL("misaligned erase %06X", addr);
		else if (addr < FLOOR) ILLEGAL("erase in the firmware area %06X", addr);
		else {
			c.mode = C_ERASE;
			c.wel = false;  /* (cleared while the erase runs, as the program's) */
			c.er_off = addr;
			c.er_size = size;
			c.er_left = c.erase_us[k];
			c.er_last = c.resume_t = c.t;
		}
	} break;
	case 0x02:
		if (busy) ILLEGAL("02h while busy");
		else if (c.mode == C_SUSPENDED && addr - c.er_off < c.er_size) ILLEGAL("02h into the erasing block %06X", addr);
		else if (!c.wel) ILLEGAL("02h without WEL");
		else if (addr < FLOOR || (addr & 255u) || ntx != 256u) ILLEGAL("bad program %06X n=%u", addr, ntx);
		else {
			memcpy(c.prog_buf, tx, 256);
			c.prog_off = addr;
			c.prog_sus = c.mode == C_SUSPENDED;
			c.mode = C_PROGRAM;
			c.prog_done_t = c.t + c.prog_us;
		}
		break;
	case 0x75:
		if (c.mode == C_ERASE) {
			if (c.t - c.resume_t < 512u) ILLEGAL("suspend %llu us after start / resume (< 512)",
			                                     (unsigned long long)(c.t - c.resume_t));
			else if (!c.ignore_suspend) {
				c.mode = C_SUSPENDING;
				c.sus_done_t = c.t + c.sus_lat;
			}
		} else if (c.mode == C_PROGRAM) {
			ILLEGAL("program suspend");
		}  /* idle / suspending / suspended: ignored, as the chip does */
		break;
	case 0x7A:
		if (c.mode == C_SUSPENDED) {
			c.mode = C_ERASE;
			c.resume_t = c.er_last = c.t;
			c.er_left += c.resume_penalty;
		} else {
			ILLEGAL("7Ah while not suspended (mode %d)", c.mode);
		}
		break;
	default:
		ILLEGAL("unexpected opcode %02Xh", op);
	}
	advance(1 + (nhdr + ntx + nrx) / 4u);
}

/* ---- harness ---- */

static uint32_t er_off_h, er_size_h;  /* the erase the harness started */
static const uint32_t ksize[3] = { 4096u, 32768u, 65536u };

static void xip_read(uint32_t off, uint32_t n, uint8_t *buf)
{
	chip_update();
	if (!c.xip) ILLEGAL("XIP read with XIP off");
	if (chip_busy()) ILLEGAL("XIP read while the chip is busy");
	if (c.mode == C_SUSPENDED && off < c.er_off + c.er_size && off + n > c.er_off) {
		fails++;
		printf("    FAIL harness read the erasing block\n");
	}
	memcpy(buf, mem + off, n);
	advance(n / 16u + 1u);
}

/* After every driver call: state vs result, XIP / IRQ as promised, chip state. */
static void post(int r, const char *what)
{
	flash_sus_state_t st = flash_sus_state();
	chip_update();
	if (r == FLASH_SUS_BUSY) CHECK(st == FLASH_SUS_RUNNING, "%s: BUSY but state %d", what, st);
	if (r == FLASH_SUS_PAUSED) CHECK(st == FLASH_SUS_SUSPENDED, "%s: PAUSED but state %d", what, st);
	if (r == FLASH_SUS_DONE) CHECK(st == FLASH_SUS_IDLE, "%s: %d but state %d", what, r, st);
	if (r == FLASH_SUS_OK) CHECK(st != FLASH_SUS_RUNNING, "%s: %d but state %d", what, r, st);
	if (st == FLASH_SUS_RUNNING) {
		CHECK(!c.xip && !c.irq_on, "%s: RUNNING with xip %d irq %d", what, c.xip, c.irq_on);
		CHECK(c.mode == C_ERASE || c.mode == C_IDLE || c.stuck, "%s: RUNNING, chip mode %d", what, c.mode);
	} else {
		CHECK(c.xip && c.irq_on, "%s: state %d with xip %d irq %d", what, st, c.xip, c.irq_on);
		if (st == FLASH_SUS_SUSPENDED) CHECK(c.mode == C_SUSPENDED, "%s: SUSPENDED, chip mode %d", what, c.mode);
		else CHECK(c.mode == C_IDLE, "%s: IDLE, chip mode %d", what, c.mode);
	}
	if (r == FLASH_SUS_DONE && er_size_h) {
		memset(shadow + er_off_h, 0xFF, er_size_h);
		er_size_h = 0;
	}
}

static int h_start(uint32_t off, int kind)
{
	int r = flash_sus_erase_start(off, (flash_sus_kind_t)kind);
	if (r == FLASH_SUS_BUSY) { er_off_h = off; er_size_h = ksize[kind]; }
	post(r, "start");
	return r;
}
static int h_pause(void) { int r = flash_sus_pause(); post(r, "pause"); return r; }
static int h_resume(void) { int r = flash_sus_resume(); post(r, "resume"); return r; }
static int h_poll(void) { int r = flash_sus_poll(); post(r, "poll"); return r; }
static int h_run(uint32_t s) { int r = flash_sus_run(s); post(r, "run"); return r; }
static int h_finish(void) { int r = flash_sus_finish(); post(r, "finish"); return r; }
static int h_program(uint32_t off, uint32_t seed)
{
	uint8_t d[256];
	for (int i = 0; i < 256; i++) d[i] = (uint8_t)(i * 7u + seed * 13u + 0x11u);
	int r = flash_sus_program_page(off, d);
	if (r == FLASH_SUS_OK)
		for (int i = 0; i < 256; i++) shadow[off + i] &= d[i];
	post(r, "program");
	return r;
}

static void fill_block(uint32_t off, uint32_t n, uint8_t v)
{
	memset(mem + off, v, n);
	memset(shadow + off, v, n);
}

static bool all_ff(uint32_t off, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) if (mem[off + i] != 0xFF) return false;
	return true;
}

static void begin(const char *name)
{
	chip_reset_model();
	memset(mem + T_LO, 0x5A, T_HI - T_LO);
	memset(shadow + T_LO, 0x5A, T_HI - T_LO);
	er_size_h = 0;
	int r = flash_sus_init(T_LO, T_HI);
	CHECK(r == FLASH_SUS_OK, "%s: init %d", name, r);
	flash_sus_reset_stats();
	printf("  %s\n", name);
}

static void end(const char *name)
{
	CHECK(c.illegal == 0, "%s: %d illegal operations", name, c.illegal);
	CHECK(memcmp(mem + T_LO, shadow + T_LO, T_HI - T_LO) == 0, "%s: flash differs from the shadow", name);
	CHECK(c.mode == C_IDLE && c.xip && c.irq_on, "%s: chip not left idle with XIP on", name);
	CHECK(flash_sus_state() == FLASH_SUS_IDLE, "%s: driver not idle", name);
}

/* Erase with run(slice), XIP reads of another block in each pause. */
static void t_run_loop(int kind, uint32_t slice, uint32_t gap)
{
	char name[80];
	snprintf(name, sizeof(name), "run loop: %u KB, slice %u us, %u us suspended", ksize[kind] / 1024u, slice, gap);
	begin(name);
	uint32_t blk = T_LO + 0x10000u, rd = T_LO + 0x80000u;
	uint8_t buf[256];
	int r = h_start(blk, kind), n = 0;
	while (r == FLASH_SUS_BUSY || r == FLASH_SUS_PAUSED) {
		r = h_run(slice);
		if (r != FLASH_SUS_PAUSED) break;
		xip_read(rd + (n++ % 16) * 256u, 256, buf);
		CHECK(memcmp(buf, shadow + rd + ((n - 1) % 16) * 256u, 256) == 0, "read while suspended");
		advance(gap);
	}
	const flash_sus_stats_t *st = flash_sus_get_stats();
	CHECK(r == FLASH_SUS_DONE, "result %d", r);
	CHECK(all_ff(blk, ksize[kind]), "block not erased");
	uint32_t s = slice < FLASH_SUS_MIN_RUN_US ? FLASH_SUS_MIN_RUN_US : slice;
	CHECK(c.xip_off_max <= s + 120u, "XIP-off window %llu us > slice %u + 120", (unsigned long long)c.xip_off_max, s);
	CHECK(st->xip_off_max_us <= c.xip_off_max + 10u && st->xip_off_max_us + 20u >= c.xip_off_max,
	      "driver window %u vs model %llu", st->xip_off_max_us, (unsigned long long)c.xip_off_max);
	printf("    %d pauses, %u suspends, erase %u us (run %u), XIP-off max %llu us, suspend latency max %u us\n",
	       n, st->suspends, st->last_erase_us, st->last_run_us, (unsigned long long)c.xip_off_max, st->suspend_lat_max_us);
	end(name);
}

/* The primitives: resume / poll / pause. */
static void t_primitives(void)
{
	begin("primitives: start, poll, pause, resume (64 KB, 700 us slices)");
	uint32_t blk = T_LO + 0x20000u;
	int r = h_start(blk, 2), pauses = 0, polls = 0;
	while (r != FLASH_SUS_DONE && r >= 0) {
		if (flash_sus_state() == FLASH_SUS_SUSPENDED) {
			CHECK(h_resume() == FLASH_SUS_BUSY, "resume");
			CHECK(h_resume() == FLASH_SUS_BUSY, "resume while running is a no-op");
		}
		uint32_t t0 = (uint32_t)c.t;
		while ((r = h_poll()) == FLASH_SUS_BUSY && (uint32_t)c.t - t0 < 700u) polls++;
		if (r == FLASH_SUS_BUSY) {
			r = h_pause();
			CHECK(h_pause() == FLASH_SUS_PAUSED || r == FLASH_SUS_DONE, "pause while suspended is a no-op");
			pauses++;
			advance(300);
			CHECK(h_poll() == FLASH_SUS_PAUSED || r == FLASH_SUS_DONE, "poll while suspended");
		}
	}
	CHECK(r == FLASH_SUS_DONE, "result %d", r);
	CHECK(all_ff(blk, 65536u), "block not erased");
	CHECK(h_poll() == FLASH_SUS_DONE, "poll when idle");
	CHECK(flash_sus_pause() == FLASH_SUS_E_STATE && flash_sus_resume() == FLASH_SUS_E_STATE &&
	      flash_sus_run(1000) == FLASH_SUS_E_STATE, "idle refusals");
	CHECK(h_finish() == FLASH_SUS_DONE, "finish when idle");
	printf("    %d pauses, %d polls, XIP-off max %llu us\n", pauses, polls, (unsigned long long)c.xip_off_max);
	end("primitives");
}

/* Erase shorter than the minimum run, and erases ending right at a suspend. */
static void t_early(void)
{
	begin("early finish: erase done before the first suspend");
	c.erase_us[0] = 300;
	int r = h_start(T_LO, 0);
	r = h_pause();
	CHECK(r == FLASH_SUS_DONE, "pause on a finished erase: %d", r);
	c.erase_us[0] = 200;
	h_start(T_LO + 4096u, 0);
	r = h_run(2000);
	CHECK(r == FLASH_SUS_DONE, "run on a finished erase: %d", r);
	CHECK(all_ff(T_LO, 8192u), "not erased");
	end("early");

	begin("race sweep: erase ends during the suspend latency (4 KB, 600..4000 us, slice 512)");
	uint32_t early = 0, races = 0;
	for (uint32_t us = 600; us < 4000; us += 3) {
		c.erase_us[0] = us;
		c.sus_lat = 5 + us % 30;
		uint32_t blk = T_LO + 0x40000u + ((us / 3) % 64u) * 4096u;
		fill_block(blk, 4096u, 0);
		r = h_start(blk, 0);
		while (r == FLASH_SUS_BUSY || r == FLASH_SUS_PAUSED) {
			r = h_run(512);
			if (r == FLASH_SUS_PAUSED) advance(97);
		}
		CHECK(r == FLASH_SUS_DONE && all_ff(blk, 4096u), "erase %u us: %d", us, r);
	}
	early = flash_sus_get_stats()->early_done;
	races = c.race_hits;
	printf("    early_done %u, erase finished inside the suspend latency %u times\n", early, races);
	CHECK(races > 0, "race never hit");
	end("race");
}

static void t_guards(void)
{
	begin("guards");
	uint8_t d[256];
	memset(d, 0, sizeof(d));
	CHECK(flash_sus_erase_start(0, FLASH_SUS_4K) == FLASH_SUS_E_RANGE, "firmware area");
	CHECK(flash_sus_erase_start(FLOOR, FLASH_SUS_4K) == FLASH_SUS_E_RANGE, "below the window");
	CHECK(flash_sus_erase_start(T_LO + 4096u, FLASH_SUS_64K) == FLASH_SUS_E_RANGE, "misaligned 64 KB");
	CHECK(flash_sus_erase_start(T_LO + 256u, FLASH_SUS_4K) == FLASH_SUS_E_RANGE, "misaligned 4 KB");
	CHECK(flash_sus_erase_start(CHIP, FLASH_SUS_4K) == FLASH_SUS_E_RANGE, "past the end");
	CHECK(flash_sus_erase_start(CHIP - 4096u, (flash_sus_kind_t)3) == FLASH_SUS_E_RANGE, "bad kind");
	CHECK(flash_sus_program_page(T_LO + 1u, d) == FLASH_SUS_E_RANGE, "misaligned page");
	CHECK(flash_sus_program_page(0x1000u, d) == FLASH_SUS_E_RANGE, "page in firmware");
	CHECK(h_program(T_LO + 0x50000u, 1) == FLASH_SUS_OK, "program idle");
	CHECK(h_start(T_LO + 0x60000u, 1) == FLASH_SUS_BUSY, "start");
	CHECK(flash_sus_erase_start(T_LO, FLASH_SUS_4K) == FLASH_SUS_E_STATE, "second erase while running");
	CHECK(flash_sus_program_page(T_LO, d) == FLASH_SUS_E_STATE, "program while running");
	CHECK(h_pause() == FLASH_SUS_PAUSED, "pause");
	CHECK(flash_sus_erase_start(T_LO, FLASH_SUS_4K) == FLASH_SUS_E_STATE, "second erase while suspended");
	CHECK(h_program(T_LO + 0x50100u, 2) == FLASH_SUS_OK && flash_sus_state() == FLASH_SUS_SUSPENDED,
	      "program another block while suspended");
	CHECK(flash_sus_program_page(T_LO + 0x67F00u, d) == FLASH_SUS_E_STATE, "program the erasing block while suspended");
	CHECK(flash_sus_init(T_LO, T_HI) == FLASH_SUS_E_STATE, "init while suspended");
	CHECK(flash_sus_erasing(T_LO + 0x60000u + 32767u) && !flash_sus_erasing(T_LO + 0x68000u), "erasing()");
	CHECK(h_finish() == FLASH_SUS_DONE, "finish");
	end("guards");

	begin("init: chip left suspended by a reset mid-erase");
	fill_block(T_LO + 0x70000u, 65536u, 0);
	c.mode = C_SUSPENDED; c.er_off = T_LO + 0x70000u; c.er_size = 65536u; c.er_left = 40000;
	int r = flash_sus_init(T_LO, T_HI);
	CHECK(r == FLASH_SUS_OK && c.mode == C_IDLE && all_ff(T_LO + 0x70000u, 65536u), "init drain: %d mode %d", r, c.mode);
	memset(shadow + T_LO + 0x70000u, 0xFF, 65536u);
	end("init");
}

static void t_faults(void)
{
	begin("fault: chip ignores 75h (no suspend) -> erase finishes, never left suspended");
	c.ignore_suspend = true;
	int r = h_start(T_LO, 2);
	r = h_run(700);
	const flash_sus_stats_t *st = flash_sus_get_stats();
	CHECK(r == FLASH_SUS_DONE && all_ff(T_LO, 65536u), "result %d", r);
	CHECK(st->errors >= 1 && st->suspend_retries == 2, "errors %u retries %u", st->errors, st->suspend_retries);
	printf("    XIP-off window %llu us (the whole erase: the fallback)\n", (unsigned long long)c.xip_off_max);
	end("ignore 75h");

	begin("fault: no progress under suspends -> stop suspending after the datasheet max run time");
	c.resume_penalty = 600;  /* every resume costs more than a 512 us slice does */
	r = h_start(T_LO, 2);
	int n = 0;
	while (r == FLASH_SUS_BUSY || r == FLASH_SUS_PAUSED) { r = h_run(512); n++; if (r == FLASH_SUS_PAUSED) advance(100); }
	CHECK(r == FLASH_SUS_DONE && all_ff(T_LO, 65536u), "result %d", r);
	printf("    %d runs, %u suspends, run %u us\n", n, flash_sus_get_stats()->suspends, flash_sus_get_stats()->last_run_us);
	end("no progress");

	begin("fault: chip busy past the timeout -> DONE (slow, counted) once it is done, XIP and IRQ back on");
	r = h_start(T_LO, 0);
	c.stuck = true;
	c.stuck_until = c.t + 3000000u;  /* well past the drain timeout */
	uint32_t timeouts0 = flash_sus_get_stats()->timeouts;
	r = h_finish();
	CHECK(flash_sus_get_stats()->timeouts == timeouts0 + 1u, "the slow erase not counted");
	CHECK(r == FLASH_SUS_DONE && flash_sus_state() == FLASH_SUS_IDLE && c.xip && c.irq_on &&
	      c.mode == C_IDLE && all_ff(T_LO, 4096u), "stuck: %d state %d xip %d irq %d", r, flash_sus_state(), c.xip, c.irq_on);
	CHECK(c.t >= c.stuck_until, "returned before the chip was done");
	c.stuck_until = 0;
	r = h_start(T_LO, 0);
	r = h_finish();
	CHECK(r == FLASH_SUS_DONE && all_ff(T_LO, 4096u), "next erase: %d", r);
	CHECK(!c.wedged, "rebooted for a chip that came back");
	end("stuck");

	begin("fault: chip never finishes -> reboot (no endless spin with XIP down)");
	r = h_start(T_LO, 0);
	c.stuck = true;
	c.stuck_until = 0;
	r = h_finish();
	CHECK(c.wedged, "no reboot: %d state %d", r, flash_sus_state());
	c.wedged = false;
	r = h_start(T_LO, 0);
	r = h_finish();
	CHECK(r == FLASH_SUS_DONE && all_ff(T_LO, 4096u), "next erase: %d", r);
	end("wedged");

	begin("fault: no program in an erase suspend (write enable ignored) -> E_CHIP, still suspended");
	r = h_start(T_LO, 1);
	r = h_run(600);
	c.no_pds = true;
	r = h_program(T_LO + 0x10000u, 3);
	CHECK(r == FLASH_SUS_E_CHIP && flash_sus_state() == FLASH_SUS_SUSPENDED, "program: %d state %d", r, flash_sus_state());
	r = h_finish();
	CHECK(r == FLASH_SUS_DONE && all_ff(T_LO, 32768u), "%d", r);
	end("no program in suspend");

	begin("fault: a program in a suspend resumes the erase -> waited out, E_CHIP, idle");
	r = h_start(T_LO, 1);
	r = h_run(600);
	c.pds_resumes = true;
	{
		uint8_t d[256];
		for (int i = 0; i < 256; i++) d[i] = (uint8_t)(i * 7u + 4u * 13u + 0x11u);
		r = flash_sus_program_page(T_LO + 0x10000u, d);
		for (int i = 0; i < 256; i++) shadow[T_LO + 0x10000u + i] &= d[i];  /* programmed all the same */
		memset(shadow + T_LO, 0xFF, 32768u);
		er_size_h = 0;
		post(r == FLASH_SUS_E_CHIP ? FLASH_SUS_DONE : r, "program");
	}
	CHECK(r == FLASH_SUS_E_CHIP && flash_sus_state() == FLASH_SUS_IDLE && all_ff(T_LO, 32768u),
	      "program: %d state %d", r, flash_sus_state());
	end("program resumes");

	begin("interference: someone else resumes the suspended erase");
	r = h_start(T_LO, 1);
	r = h_run(600);
	CHECK(r == FLASH_SUS_PAUSED, "pause %d", r);
	c.mode = C_ERASE; c.resume_t = c.er_last = c.t; c.foreign = true;  /* foreign 7Ah: the driver only sees it after XIP is down */
	r = h_resume();
	CHECK(r == FLASH_SUS_BUSY, "resume after a foreign resume: %d", r);
	r = h_finish();
	CHECK(r == FLASH_SUS_DONE && all_ff(T_LO, 32768u), "%d", r);
	end("foreign resume");

	begin("interference: chip reset while suspended aborts the erase -> E_CHIP, erase again");
	fill_block(T_LO, 4096u, 0);
	r = h_start(T_LO, 0);
	r = h_run(600);
	CHECK(r == FLASH_SUS_PAUSED, "pause %d", r);
	c.mode = C_IDLE;  /* 66h / 99h reset: erase aborted, block left half-erased */
	er_size_h = 0;
	r = h_resume();
	CHECK(r == FLASH_SUS_E_CHIP && flash_sus_state() == FLASH_SUS_IDLE, "resume after reset: %d", r);
	r = h_start(T_LO, 0);
	r = h_finish();
	CHECK(r == FLASH_SUS_DONE && all_ff(T_LO, 4096u), "%d", r);
	end("reset");
}

/* Random calls with random timing; invariants after each call, flash vs
 * shadow at the end. */
static uint32_t rng;
static uint32_t rnd(uint32_t n) { rng = rng * 1664525u + 1013904223u; return (rng >> 8) % n; }

static void t_monkey(int iters, uint32_t seed)
{
	char name[64];
	snprintf(name, sizeof(name), "monkey: %d calls, seed %u", iters, seed);
	begin(name);
	rng = seed;
	uint8_t buf[256];
	for (int i = 0; i < iters; i++) {
		flash_sus_state_t st = flash_sus_state();
		switch (rnd(9)) {
		case 0: {
			int k = (int)rnd(3);
			uint32_t off = T_LO + rnd((T_HI - T_LO) / ksize[k]) * ksize[k];
			if (st == FLASH_SUS_IDLE && rnd(2)) c.erase_us[k] = 300 + rnd(k == 0 ? 60000 : 200000);
			int r = h_start(off, k);
			CHECK(st == FLASH_SUS_IDLE ? r == FLASH_SUS_BUSY : r == FLASH_SUS_E_STATE, "start %d in %d", r, st);
		} break;
		case 1: h_pause(); break;
		case 2: h_resume(); break;
		case 3: h_poll(); break;
		case 4: h_run(rnd(3000)); break;
		case 5: if (rnd(8) == 0) h_finish(); break;
		case 6: {
			uint32_t off = T_LO + rnd((T_HI - T_LO) / 256u) * 256u;
			bool ok = st == FLASH_SUS_IDLE || (st == FLASH_SUS_SUSPENDED && !flash_sus_erasing(off));
			int r = h_program(off, rnd(1000));
			CHECK(ok ? r == FLASH_SUS_OK : r == FLASH_SUS_E_STATE, "program %d in %d", r, st);
		} break;
		case 7:  /* XIP read, only when XIP is on, not of the erasing block */
			if (st != FLASH_SUS_RUNNING) {
				uint32_t off = T_LO + rnd((T_HI - T_LO) / 256u) * 256u;
				if (!flash_sus_erasing(off)) {
					xip_read(off, 256, buf);
					CHECK(memcmp(buf, shadow + off, 256) == 0, "read %06X", off);
				}
			}
			break;
		case 8: advance(rnd(st == FLASH_SUS_RUNNING ? 500 : 5000)); break;
		}
		if (fails > 40) break;
	}
	h_finish();
	const flash_sus_stats_t *st = flash_sus_get_stats();
	printf("    erases %u (done %u), suspends %u, early %u, races %u, errors %u, timeouts %u\n",
	       st->erases, st->done, st->suspends, st->early_done, c.race_hits, st->errors, st->timeouts);
	CHECK(st->errors == 0 && st->timeouts == 0, "errors / timeouts on a healthy chip");
	end(name);
}

int main(int argc, char **argv)
{
	int iters = argc > 1 ? atoi(argv[1]) : 200000;
	uint32_t seed = argc > 2 ? (uint32_t)strtoul(argv[2], NULL, 0) : 1u;
	printf("flash_sus host test\n");
	t_run_loop(2, 700, 300);
	t_run_loop(2, 1500, 500);
	t_run_loop(1, 512, 100);
	t_run_loop(0, 100, 900);   /* slice below the minimum: clamped to 512 */
	t_primitives();
	t_early();
	t_guards();
	t_faults();
	for (uint32_t s = seed; s < seed + 4u; s++) t_monkey(iters / 4, s);
	printf(fails ? "FAILED: %d\n" : "all passed\n", fails);
	return fails ? 1 : 0;
}
