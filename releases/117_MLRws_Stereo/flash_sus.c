/* Background flash erase with erase suspend / resume. See flash_sus.h.
 *
 * Raw commands with XIP down, as flashchar.c (which tested them on the 16 MB
 * card's W25Q128JV): 05h / 35h status, 06h write enable, 20h / 52h / D8h
 * erase, 75h suspend, 7Ah resume, 02h page program.
 *
 * XIP goes down only with the chip idle or suspended (never while it is busy
 * erasing), with core-1 interrupts off; it comes back up only with the chip
 * idle or suspended. Winbond allows reads (EBh), status reads, write enable
 * and page program (outside the block being erased) during an erase
 * suspend, not erase or Write Status (W25Q128JV datasheet, 75h).
 *
 * Every function that runs with XIP down is in RAM (FS_RAM) and calls only
 * RAM functions, inline register access and bootrom functions. The binary is
 * copy_to_ram, so constants are in RAM too.
 *
 * FLASH_SUS_HOST: built on a computer against a fake chip (tools/sim/
 * flash_sus_test.c), which supplies the fs_hw_* functions.
 */
#include <stddef.h>
#include "flash_sus.h"

#ifdef FLASH_SUS_HOST
#include "flash_sus_host.h"
#define FS_RAM(name) name
#else
#include "hardware/sync.h"
#include "hardware/regs/addressmap.h"
#include "hardware/structs/io_qspi.h"
#include "hardware/structs/pads_qspi.h"
#include "hardware/structs/ssi.h"
#include "hardware/structs/timer.h"
#include "pico/bootrom.h"
#include "pico.h"
#include "pico/platform.h"
#define FS_RAM(name) __no_inline_not_in_flash_func(name)
#endif

#define FS_SR1_BUSY 0x01u
#define FS_SR1_WEL  0x02u
#define FS_SR2_QE   0x02u
#define FS_SR2_SUS  0x80u

#define FS_SUSPEND_WAIT_US 100u    /* per 75h; W25Q128JV tSUS max 20 us */
#define FS_SUSPEND_TRIES   3u
#define FS_PROGRAM_WAIT_US 50000u  /* page program max 3 ms */
#define FS_MAX_SUSPENDS    8192u   /* per erase; then finish without suspending */
#define FS_DRAIN_MARGIN_US 200000u
#define FS_WEDGED_US       5000000u  /* past the drain timeout: the chip is gone */

static const uint32_t fs_size[3] = { 4096u, 32768u, 65536u };
static const uint8_t fs_cmd[3] = { 0x20, 0x52, 0xD8 };
/* W25Q128JV datasheet max erase times (typ 45 / 120 / 150 ms). */
static const uint32_t fs_max_us[3] = { 400000u, 1600000u, 2000000u };

/* ---------------------------------------------------------------- hardware */

#ifndef FLASH_SUS_HOST

#if !PICO_BOOT_STAGE2_CHOOSE_W25Q080
#error "flash_sus.c re-enters XIP the way boot2_w25q080 does; check it against this board's boot2"
#endif

/* boot2_w25q080.S register values. */
#define FS_CTRLR0_XIP \
	((SSI_CTRLR0_SPI_FRF_VALUE_QUAD << SSI_CTRLR0_SPI_FRF_LSB) | (31u << SSI_CTRLR0_DFS_32_LSB) | \
	 (SSI_CTRLR0_TMOD_VALUE_EEPROM_READ << SSI_CTRLR0_TMOD_LSB))
#define FS_CTRLR0_MASK (SSI_CTRLR0_SPI_FRF_BITS | SSI_CTRLR0_DFS_32_BITS | SSI_CTRLR0_TMOD_BITS)
#define FS_SPI_CTRLR0_ENTER \
	((8u << SSI_SPI_CTRLR0_ADDR_L_LSB) | (4u << SSI_SPI_CTRLR0_WAIT_CYCLES_LSB) | \
	 (SSI_SPI_CTRLR0_INST_L_VALUE_8B << SSI_SPI_CTRLR0_INST_L_LSB) | \
	 (SSI_SPI_CTRLR0_TRANS_TYPE_VALUE_1C2A << SSI_SPI_CTRLR0_TRANS_TYPE_LSB))
#define FS_SPI_CTRLR0_XIP \
	((0xA0u << SSI_SPI_CTRLR0_XIP_CMD_LSB) | (8u << SSI_SPI_CTRLR0_ADDR_L_LSB) | \
	 (4u << SSI_SPI_CTRLR0_WAIT_CYCLES_LSB) | \
	 (SSI_SPI_CTRLR0_INST_L_VALUE_NONE << SSI_SPI_CTRLR0_INST_L_LSB) | \
	 (SSI_SPI_CTRLR0_TRANS_TYPE_VALUE_2C2A << SSI_SPI_CTRLR0_TRANS_TYPE_LSB))

extern char __flash_binary_end;

static struct {
	rom_connect_internal_flash_fn connect;
	rom_flash_exit_xip_fn exit_xip;
	rom_flash_flush_cache_fn flush;
	uint32_t baudr, rx_sample_dly, pads[5];
} fs_hw;

static inline uint32_t fs_hw_now(void) { return timer_hw->timerawl; }
static inline uint32_t fs_hw_irq_off(void) { return save_and_disable_interrupts(); }
static inline void fs_hw_irq_restore(uint32_t s) { restore_interrupts(s); }
/* A chip that never finishes: reboot rather than freeze (XIP is down, so
 * nothing in flash can run; the reset needs no code). */
void mlr_crash_reboot(uint32_t kind, uint32_t a, uint32_t b) __attribute__((noreturn));  /* mlr.c */
static inline void fs_hw_wedged(void) { mlr_crash_reboot(3u, 0u, 0u); }  /* MLR_CRASH_WEDGED */
/* The other core is rebooting the card (mlr_crash_reboot): stop here, the
 * chip idle or its erase suspended, so the bootrom can read flash after the
 * reset (a chip still erasing reads garbage: the card stops in BOOTSEL). */
extern volatile uint32_t mlr_crashing;  /* mlr.c */
static inline void fs_hw_crash_park(void) { while (mlr_crashing) __asm volatile("nop"); }

/* With XIP up and boot2's settings in place: look up the bootrom functions and
 * keep the SSI / pad settings to restore. */
static bool fs_hw_init(uint32_t *snap)
{
	fs_hw.connect  = (rom_connect_internal_flash_fn)rom_func_lookup_inline(ROM_FUNC_CONNECT_INTERNAL_FLASH);
	fs_hw.exit_xip = (rom_flash_exit_xip_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_EXIT_XIP);
	fs_hw.flush    = (rom_flash_flush_cache_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_FLUSH_CACHE);
	/* The card reads XIP_CMD back as 0 although XIP runs in continuous read
	 * (it couldn't without mode bits A0h), so that field isn't compared;
	 * fs_hw_xip_on writes the whole value. */
	uint32_t c0 = ssi_hw->ctrlr0, s0 = ssi_hw->spi_ctrlr0;
	fs_hw.baudr = ssi_hw->baudr;
	fs_hw.rx_sample_dly = ssi_hw->rx_sample_dly;
	for (int i = 0; i < 5; i++) fs_hw.pads[i] = pads_qspi_hw->io[i];  /* SCLK, SD0..SD3 */
	snap[0] = c0;
	snap[1] = s0;
	snap[2] = fs_hw.baudr;
	__compiler_memory_barrier();
	return fs_hw.connect && fs_hw.exit_xip && fs_hw.flush &&
	       (c0 & FS_CTRLR0_MASK) == FS_CTRLR0_XIP &&
	       (s0 & ~SSI_SPI_CTRLR0_XIP_CMD_BITS) == (FS_SPI_CTRLR0_XIP & ~SSI_SPI_CTRLR0_XIP_CMD_BITS) &&
	       fs_hw.baudr >= 2u && !(fs_hw.baudr & 1u);
}

static uint32_t fs_hw_firmware_floor(void)
{
	uint32_t end = (uint32_t)(uintptr_t)&__flash_binary_end - XIP_BASE;
	end = (end + 4095u) & ~4095u;
#ifdef MLR_FIRMWARE_RESERVE
	if (end < (uint32_t)MLR_FIRMWARE_RESERVE) end = (uint32_t)MLR_FIRMWARE_RESERVE;
#endif
	return end;
}

static bool fs_hw_ram_buffer(const void *p)
{
	uintptr_t a = (uintptr_t)p;
	return a >= SRAM_BASE && a < SRAM_END;
}

/* XIP down (chip idle or suspended): serial SPI with CSn forced, as the
 * bootrom's own erase / program do. Leaves the chip out of continuous read. */
static void FS_RAM(fs_hw_xip_off)(void)
{
	__compiler_memory_barrier();
	fs_hw.connect();
	fs_hw.exit_xip();
}

/* XIP up (chip idle or suspended): flush the cache (releases the CSn force),
 * then boot2_w25q080's setup without its status-register step: pads, SSI
 * clock, one EBh read with mode A0h, then XIP with no command. */
static void FS_RAM(fs_hw_xip_on)(void)
{
	fs_hw.flush();
	for (int i = 0; i < 5; i++) pads_qspi_hw->io[i] = fs_hw.pads[i];
	ssi_hw->ssienr = 0;
	ssi_hw->baudr = fs_hw.baudr;
	ssi_hw->rx_sample_dly = fs_hw.rx_sample_dly;
	ssi_hw->ctrlr0 = FS_CTRLR0_XIP;
	ssi_hw->ctrlr1 = 0;
	ssi_hw->spi_ctrlr0 = FS_SPI_CTRLR0_ENTER;
	ssi_hw->ssienr = 1;
	ssi_hw->dr0 = 0xEB;
	ssi_hw->dr0 = 0xA0;  /* address 0, mode bits A0h: stay in continuous read */
	while (!(ssi_hw->sr & SSI_SR_TFE_BITS)) {}
	while (ssi_hw->sr & SSI_SR_BUSY_BITS) {}
	ssi_hw->ssienr = 0;
	ssi_hw->spi_ctrlr0 = FS_SPI_CTRLR0_XIP;
	ssi_hw->ssienr = 1;
	__compiler_memory_barrier();
}

static void FS_RAM(fs_hw_cs)(bool high)
{
	hw_write_masked(&io_qspi_hw->io[1].ctrl,
		(high ? IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_VALUE_HIGH : IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_VALUE_LOW)
			<< IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_LSB,
		IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_BITS);
}

/* One transaction with XIP down: hdr[nhdr], then tx[ntx], then clock in
 * rx[nrx]. Same FIFO loop as flashchar.c / flash_do_cmd(). */
static void FS_RAM(fs_hw_xfer)(const uint8_t *hdr, uint32_t nhdr, const uint8_t *tx, uint32_t ntx,
	uint8_t *rx, uint32_t nrx)
{
	const uint32_t nout = nhdr + ntx, n = nout + nrx, max_in_flight = 16 - 2;
	uint32_t tx_i = 0, rx_i = 0;
	fs_hw_cs(false);
	while (tx_i < n || rx_i < n) {
		uint32_t sr = ssi_hw->sr;
		if ((sr & SSI_SR_TFNF_BITS) && tx_i < n && tx_i - rx_i < max_in_flight) {
			ssi_hw->dr0 = (tx_i < nhdr) ? hdr[tx_i] : (tx_i < nout) ? tx[tx_i - nhdr] : 0u;
			tx_i++;
		}
		if ((sr & SSI_SR_RFNE_BITS) && rx_i < n) {
			uint8_t b = (uint8_t)ssi_hw->dr0;
			if (rx_i >= nout && rx) rx[rx_i - nout] = b;
			rx_i++;
		}
	}
	fs_hw_cs(true);
}

#endif /* !FLASH_SUS_HOST */

/* ------------------------------------------------------------------ driver */

static struct {
	bool ready;
	flash_sus_state_t st;
	uint32_t lo, hi;
	uint32_t off, kind;
	uint32_t irq;      /* interrupt state saved when XIP went down */
	uint32_t xip_t0;   /* when XIP went down */
	uint32_t t_start;  /* erase command sent */
	uint32_t t_run0;   /* last start / resume */
	uint32_t run_us;   /* erase running time before t_run0 */
	uint32_t nsus;
} fs;

static flash_sus_stats_t fs_stats;

static inline uint32_t fs_now(void) { return fs_hw_now(); }

static void FS_RAM(fs_down)(void)
{
	fs.irq = fs_hw_irq_off();
	fs.xip_t0 = fs_now();
	fs_hw_xip_off();
}

static void FS_RAM(fs_up)(void)
{
	fs_hw_xip_on();
	uint32_t w = fs_now() - fs.xip_t0;
	if (w > fs_stats.xip_off_max_us) fs_stats.xip_off_max_us = w;
	fs_hw_irq_restore(fs.irq);
}

static uint8_t FS_RAM(fs_sr)(uint8_t op)  /* 05h SR1, 35h SR2 */
{
	uint8_t v = 0;
	fs_hw_xfer(&op, 1, NULL, 0, &v, 1);
	return v;
}

static void FS_RAM(fs_op)(uint8_t op)
{
	if (op == 0x06 || op == 0x7A) fs_hw_crash_park();  /* every erase / program starts with 06h; 7Ah resumes one */
	fs_hw_xfer(&op, 1, NULL, 0, NULL, 0);
}

static void FS_RAM(fs_op_addr)(uint8_t op, uint32_t addr, const uint8_t *tx, uint32_t ntx)
{
	uint8_t h[4] = { op, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
	fs_hw_xfer(h, 4, tx, ntx, NULL, 0);
}

static bool FS_RAM(fs_wait_not_busy)(uint32_t timeout_us)
{
	uint32_t t0 = fs_now();
	while (fs_sr(0x05) & FS_SR1_BUSY)
		if (fs_now() - t0 > timeout_us) return false;
	return true;
}

static void FS_RAM(fs_call_time)(int call, uint32_t t0)
{
	uint32_t d = fs_now() - t0;
	if (d > fs_stats.call_max_us[call]) fs_stats.call_max_us[call] = d;
}

/* XIP down. The erase finished (not busy, not suspended): back to IDLE. */
static int FS_RAM(fs_complete)(void)
{
	uint32_t t = fs_now();
	fs.run_us += t - fs.t_run0;
	fs.st = FLASH_SUS_IDLE;
	fs_stats.done++;
	fs_stats.last_erase_us = t - fs.t_start;
	fs_stats.last_run_us = fs.run_us;
	fs_stats.last_suspends = fs.nsus;
	fs_up();
	return FLASH_SUS_DONE;
}

/* XIP down, erase started. Resume while suspended and wait until the erase is
 * done. DONE, or E_TIMEOUT with the chip still busy. */
static int FS_RAM(fs_drain)(uint32_t timeout_us)
{
	uint32_t t0 = fs_now();
	for (uint32_t tries = 0; tries < 4u; tries++) {
		if (fs_sr(0x35) & FS_SR2_SUS) fs_op(0x7A);
		uint32_t used = fs_now() - t0;
		if (!fs_wait_not_busy(used < timeout_us ? timeout_us - used : 0u)) return FLASH_SUS_E_TIMEOUT;
		if (!(fs_sr(0x35) & FS_SR2_SUS)) return FLASH_SUS_DONE;
	}
	return FLASH_SUS_E_TIMEOUT;  /* still suspended after 4 resumes */
}

/* XIP down, erase started: drain, then IDLE. On timeout, still wait the erase
 * out here (from RAM, interrupts off) and bring XIP back before returning:
 * the callers run from flash (mlr.c bge_fail is MLR_COLD_FUNC), and returning
 * with XIP down crashed core 1 on the card with a grid plugged in
 * (2026-11-12: every take, interrupts off for good). The erase finished, so
 * it is DONE, only slow (counted in timeouts): an error here would turn the
 * background erase off for the session (bge_fail), and a stereo take behind
 * the erase can't keep up on plain 4 KB erases. */
static int FS_RAM(fs_drain_complete)(void)
{
	uint32_t t = fs_now();
	if (fs.st == FLASH_SUS_RUNNING) fs.run_us += t - fs.t_run0;
	fs.t_run0 = t;
	fs.st = FLASH_SUS_RUNNING;
	int r = fs_drain(fs_max_us[fs.kind] + FS_DRAIN_MARGIN_US);
	if (r == FLASH_SUS_DONE) return fs_complete();
	fs_stats.timeouts++;
	uint32_t t0 = fs_now();
	for (;;) {  /* it can't erase forever; past FS_WEDGED_US the card reboots */
		if (fs_sr(0x35) & FS_SR2_SUS) fs_op(0x7A);
		if (!(fs_sr(0x05) & FS_SR1_BUSY) && !(fs_sr(0x35) & FS_SR2_SUS)) break;
		if (fs_now() - t0 > FS_WEDGED_US) fs_hw_wedged();
	}
	return fs_complete();
}

static bool fs_range_ok(uint32_t off, uint32_t len)
{
	return len <= fs.hi - fs.lo && off >= fs.lo && off <= fs.hi - len;
}

int FS_RAM(flash_sus_init)(uint32_t lo, uint32_t hi)
{
	if (fs.ready && fs.st != FLASH_SUS_IDLE) return FLASH_SUS_E_STATE;
	fs.ready = false;
	if (!fs_hw_init(fs_stats.init_snapshot)) return FLASH_SUS_E_INIT;
	uint32_t floor = fs_hw_firmware_floor();
	if (lo < floor) lo = floor;
	if (hi <= lo) return FLASH_SUS_E_RANGE;
	fs.lo = lo;
	fs.hi = hi;
	fs.st = FLASH_SUS_IDLE;

	/* A reset mid-erase leaves the chip suspended (or still erasing): finish. */
	fs_down();
	uint8_t sr1 = fs_sr(0x05), sr2 = fs_sr(0x35);
	int r = FLASH_SUS_OK;
	if ((sr1 & FS_SR1_BUSY) || (sr2 & FS_SR2_SUS)) {
		fs.kind = FLASH_SUS_64K;
		if (fs_drain(fs_max_us[FLASH_SUS_64K] + FS_DRAIN_MARGIN_US) != FLASH_SUS_DONE) {
			fs_stats.timeouts++;
			r = FLASH_SUS_E_TIMEOUT;
		}
		sr2 = fs_sr(0x35);
	}
	fs_stats.init_snapshot[3] = sr2;
	if (r == FLASH_SUS_OK && !(sr2 & FS_SR2_QE)) r = FLASH_SUS_E_INIT;  /* XIP entry needs quad on */
	if (r == FLASH_SUS_E_TIMEOUT) {
		/* Chip still busy: XIP can't come back. Wait it out (it can't erase forever). */
		while (fs_sr(0x05) & FS_SR1_BUSY) {}
	}
	fs_up();
	fs.ready = (r == FLASH_SUS_OK);
	return r;
}

int FS_RAM(flash_sus_erase_start)(uint32_t offset, flash_sus_kind_t kind)
{
	if (!fs.ready) return FLASH_SUS_E_INIT;
	if (fs.st != FLASH_SUS_IDLE) return FLASH_SUS_E_STATE;
	if ((uint32_t)kind > 2u) return FLASH_SUS_E_RANGE;
	uint32_t size = fs_size[kind];
	if ((offset & (size - 1u)) || !fs_range_ok(offset, size)) return FLASH_SUS_E_RANGE;
	uint32_t t0 = fs_now();
	fs_down();
	uint8_t sr1 = fs_sr(0x05), sr2 = fs_sr(0x35);
	if ((sr1 & FS_SR1_BUSY) || (sr2 & FS_SR2_SUS)) goto fail;  /* someone else's operation */
	fs_op(0x06);
	if (!(fs_sr(0x05) & FS_SR1_WEL)) goto fail;
	fs_op_addr(fs_cmd[kind], offset, NULL, 0);
	uint32_t tc = fs_now();
	bool busy;
	while (!(busy = fs_sr(0x05) & FS_SR1_BUSY) && fs_now() - tc < 10u) {}
	if (!busy) {  /* not accepted (protected?) */
		fs_op(0x04);  /* write disable, in case WEL is still set */
		goto fail;
	}
	fs.t_start = fs.t_run0 = fs_now();
	fs.off = offset;
	fs.kind = kind;
	fs.run_us = 0;
	fs.nsus = 0;
	fs.st = FLASH_SUS_RUNNING;
	fs_stats.erases++;
	fs_call_time(FLASH_SUS_CALL_START, t0);
	return FLASH_SUS_BUSY;
fail:
	fs_stats.errors++;
	fs_up();
	return FLASH_SUS_E_CHIP;
}

/* RUNNING (XIP down). Poll until min_us since the last start / resume;
 * true if the erase finished meanwhile. */
static bool FS_RAM(fs_run_until)(uint32_t min_us)
{
	while (fs_now() - fs.t_run0 < min_us)
		if (!(fs_sr(0x05) & FS_SR1_BUSY)) return true;
	return !(fs_sr(0x05) & FS_SR1_BUSY);
}

static int FS_RAM(fs_pause)(void)
{
	if (fs_run_until(FLASH_SUS_MIN_RUN_US)) {
		if (!(fs_sr(0x35) & FS_SR2_SUS)) {
			fs_stats.early_done++;
			return fs_complete();
		}
		fs_stats.errors++;  /* suspended behind our back: resume and finish */
		return fs_drain_complete();
	}
	uint32_t ran = fs.run_us + (fs_now() - fs.t_run0);
	if (ran > fs_max_us[fs.kind] || fs.nsus >= FS_MAX_SUSPENDS)
		return fs_drain_complete();  /* not progressing: stop suspending */

	bool idle = false;
	for (uint32_t k = 0; k < FS_SUSPEND_TRIES && !idle; k++) {
		if (k) fs_stats.suspend_retries++;
		uint32_t ts = fs_now();
		fs_op(0x75);
		idle = fs_wait_not_busy(FS_SUSPEND_WAIT_US);
		uint32_t lat = fs_now() - ts;
		if (idle && lat > fs_stats.suspend_lat_max_us) fs_stats.suspend_lat_max_us = lat;
	}
	if (!idle) {
		fs_stats.errors++;  /* no suspend: let it finish */
		return fs_drain_complete();
	}
	if (!(fs_sr(0x35) & FS_SR2_SUS)) {  /* finished just before the suspend */
		fs_stats.early_done++;
		return fs_complete();
	}
	uint32_t t = fs_now();
	fs.run_us += t - fs.t_run0;
	fs.t_run0 = t;
	fs.nsus++;
	fs_stats.suspends++;
	fs.st = FLASH_SUS_SUSPENDED;
	fs_up();
	return FLASH_SUS_PAUSED;
}

int FS_RAM(flash_sus_pause)(void)
{
	if (fs.st == FLASH_SUS_SUSPENDED) return FLASH_SUS_PAUSED;
	if (fs.st != FLASH_SUS_RUNNING) return FLASH_SUS_E_STATE;
	uint32_t t0 = fs_now();
	int r = fs_pause();
	fs_call_time(FLASH_SUS_CALL_PAUSE, t0);
	return r;
}

static int FS_RAM(fs_resume)(void)
{
	fs_down();
	uint8_t sr1 = fs_sr(0x05), sr2 = fs_sr(0x35);
	if (!(sr2 & FS_SR2_SUS)) {
		fs_stats.errors++;
		if (sr1 & FS_SR1_BUSY) {  /* someone resumed it: it's running */
			fs.t_run0 = fs_now();
			fs.st = FLASH_SUS_RUNNING;
			return FLASH_SUS_BUSY;
		}
		/* Idle, not suspended: finished under someone else's resume, or a
		 * chip reset aborted it. Can't tell: the caller must erase again. */
		fs.st = FLASH_SUS_IDLE;
		fs_up();
		return FLASH_SUS_E_CHIP;
	}
	fs_op(0x7A);
	fs.t_run0 = fs_now();
	fs.st = FLASH_SUS_RUNNING;
	return FLASH_SUS_BUSY;
}

int FS_RAM(flash_sus_resume)(void)
{
	if (fs.st == FLASH_SUS_RUNNING) return FLASH_SUS_BUSY;
	if (fs.st != FLASH_SUS_SUSPENDED) return FLASH_SUS_E_STATE;
	uint32_t t0 = fs_now();
	int r = fs_resume();
	fs_call_time(FLASH_SUS_CALL_RESUME, t0);
	return r;
}

int FS_RAM(flash_sus_poll)(void)
{
	if (fs.st == FLASH_SUS_IDLE) return FLASH_SUS_DONE;
	if (fs.st == FLASH_SUS_SUSPENDED) return FLASH_SUS_PAUSED;
	uint32_t t0 = fs_now();
	int r = FLASH_SUS_BUSY;
	if (!(fs_sr(0x05) & FS_SR1_BUSY)) {
		if (fs_sr(0x35) & FS_SR2_SUS) {  /* a late suspend took: resume */
			fs_stats.errors++;
			fs_op(0x7A);
			fs.t_run0 = fs_now();
		} else {
			r = fs_complete();
		}
	}
	fs_call_time(FLASH_SUS_CALL_POLL, t0);
	return r;
}

int FS_RAM(flash_sus_run)(uint32_t slice_us)
{
	if (fs.st == FLASH_SUS_IDLE) return FLASH_SUS_E_STATE;
	uint32_t t0 = fs_now();
	if (fs.st == FLASH_SUS_SUSPENDED) {
		int r = fs_resume();
		if (r != FLASH_SUS_BUSY) {
			fs_call_time(FLASH_SUS_CALL_RUN, t0);
			return r;
		}
	}
	if (slice_us < FLASH_SUS_MIN_RUN_US) slice_us = FLASH_SUS_MIN_RUN_US;
	int r;
	if (fs_run_until(slice_us) && !(fs_sr(0x35) & FS_SR2_SUS)) r = fs_complete();
	else r = fs_pause();
	fs_call_time(FLASH_SUS_CALL_RUN, t0);
	return r;
}

int FS_RAM(flash_sus_finish)(void)
{
	if (fs.st == FLASH_SUS_IDLE) return FLASH_SUS_DONE;
	uint32_t t0 = fs_now();
	if (fs.st == FLASH_SUS_SUSPENDED) fs_down();
	int r = fs_drain_complete();
	fs_call_time(FLASH_SUS_CALL_FINISH, t0);
	return r;
}

int FS_RAM(flash_sus_program_page)(uint32_t offset, const uint8_t *data)
{
	if (!fs.ready) return FLASH_SUS_E_INIT;
	if ((offset & 255u) || !fs_range_ok(offset, 256u)) return FLASH_SUS_E_RANGE;
	bool sus = fs.st == FLASH_SUS_SUSPENDED;
	if (fs.st == FLASH_SUS_RUNNING || (sus && offset - fs.off < fs_size[fs.kind])) return FLASH_SUS_E_STATE;
#ifndef FLASH_SUS_HOST
	if (!fs_hw_ram_buffer(data) || !fs_hw_ram_buffer(data + 255)) return FLASH_SUS_E_RANGE;  /* not readable with XIP down */
#endif
	uint32_t t0 = fs_now();
	int r = FLASH_SUS_OK;
	fs_down();
	uint8_t sr1 = fs_sr(0x05), sr2 = fs_sr(0x35);
	if ((sr1 & FS_SR1_BUSY) || (sr2 & FS_SR2_SUS) != (sus ? FS_SR2_SUS : 0u)) {
		r = FLASH_SUS_E_CHIP;
	} else {
		fs_op(0x06);
		if (!(fs_sr(0x05) & FS_SR1_WEL)) {
			r = FLASH_SUS_E_CHIP;
		} else {
			fs_op_addr(0x02, offset, data, 256u);
			if (!fs_wait_not_busy(FS_PROGRAM_WAIT_US)) {
				/* Never on a working chip; XIP can't come back while busy. */
				fs_stats.timeouts++;
				r = FLASH_SUS_E_TIMEOUT;
				while (fs_sr(0x05) & FS_SR1_BUSY) {}
			}
			/* Programmed in a suspend: it must still be suspended (a chip
			 * that resumed on its own is erasing: XIP can't come back
			 * until it is done, so wait it out, and say so) */
			if (sus && !(fs_sr(0x35) & FS_SR2_SUS)) {
				fs_stats.errors++;
				fs_drain_complete();
				fs_call_time(FLASH_SUS_CALL_PROGRAM, t0);
				return FLASH_SUS_E_CHIP;
			}
		}
	}
	if (r == FLASH_SUS_E_CHIP) fs_stats.errors++;
	fs_up();
	fs_call_time(FLASH_SUS_CALL_PROGRAM, t0);
	return r;
}

flash_sus_state_t flash_sus_state(void) { return fs.st; }

bool flash_sus_erasing(uint32_t offset)
{
	return fs.st != FLASH_SUS_IDLE && offset - fs.off < fs_size[fs.kind];
}

const flash_sus_stats_t *flash_sus_get_stats(void) { return &fs_stats; }

void flash_sus_reset_stats(void)
{
	uint32_t snap[4];
	for (int i = 0; i < 4; i++) snap[i] = fs_stats.init_snapshot[i];
	fs_stats = (flash_sus_stats_t){ 0 };
	for (int i = 0; i < 4; i++) fs_stats.init_snapshot[i] = snap[i];
}
