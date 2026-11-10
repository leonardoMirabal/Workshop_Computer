/* Flash characterization for the perf build (rig message EF, see main.cpp).
 *
 * Measures the program card's flash chip: JEDEC ID and SFDP tables, 4 / 32 /
 * 64 KB erase and page program times, and erase suspend / resume. Runs on
 * core 1 from RAM with core-1 interrupts off while XIP is down (TinyUSB code
 * stays in flash). Core 0 never touches flash.
 *
 * Writes go only to the test region, the last 1 MB of a 16 MB chip, and only
 * when the chip reports 16 MB (JEDEC capacity, SFDP density, no address
 * aliasing). The firmware, tracks and settings sit in the first 2 MB.
 *
 * The SDK's flash_range_erase/program assert offset < PICO_FLASH_SIZE_BYTES
 * (2 MB for the pico board), so this calls the same bootrom functions
 * directly, with the SDK's exit-XIP / flush / boot2 pattern (hardware/flash.c).
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "hardware/regs/addressmap.h"
#include "hardware/structs/io_qspi.h"
#include "hardware/structs/ssi.h"
#include "hardware/structs/timer.h"
#include "pico/bootrom.h"
#include "pico/platform.h"
#include "flash_sus.h"

#define FC_CHIP_BYTES   (16u * 1024u * 1024u)
#define FC_TEST_BASE    (15u * 1024u * 1024u)       /* 0xF00000 */
#define FC_ERASE4_BASE  (FC_TEST_BASE + 0x00000u)   /* 16 sectors, used in turn */
#define FC_ERASE32_BASE (FC_TEST_BASE + 0x10000u)   /* two 32 KB blocks, in turn */
#define FC_ERASE64_BASE (FC_TEST_BASE + 0x20000u)   /* two 64 KB blocks, in turn */
#define FC_PROG_BASE    (FC_TEST_BASE + 0x40000u)   /* up to 256 pages */
#define FC_SUS_BASE     (FC_TEST_BASE + 0x50000u)   /* suspend test: erased block */
#define FC_SUS_READ     (FC_TEST_BASE + 0x60000u)   /* suspend test: read while suspended */

enum { FC_OK = 0, FC_REFUSED = 1, FC_BAD_ARGS = 2, FC_TIMEOUT = 3 };

typedef struct {
	rom_connect_internal_flash_fn connect;
	rom_flash_exit_xip_fn exit_xip;
	rom_flash_range_erase_fn erase;
	rom_flash_range_program_fn program;
	rom_flash_flush_cache_fn flush;
} fc_rom_t;

static fc_rom_t fc_rom;
static uint32_t fc_boot2[64];  /* copy of boot2, to re-enter XIP (as flash.c) */
static bool fc_ready;
static bool fc_chip_ok;        /* set by fc_identify(); every write checks it */
static uint8_t fc_page[256];

static inline uint32_t fc_now(void) { return timer_hw->timerawl; }

static void fc_init(void)
{
	if (fc_ready) return;
	fc_rom.connect  = (rom_connect_internal_flash_fn)rom_func_lookup_inline(ROM_FUNC_CONNECT_INTERNAL_FLASH);
	fc_rom.exit_xip = (rom_flash_exit_xip_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_EXIT_XIP);
	fc_rom.erase    = (rom_flash_range_erase_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_RANGE_ERASE);
	fc_rom.program  = (rom_flash_range_program_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_RANGE_PROGRAM);
	fc_rom.flush    = (rom_flash_flush_cache_fn)rom_func_lookup_inline(ROM_FUNC_FLASH_FLUSH_CACHE);
	const volatile uint32_t *src = (const volatile uint32_t *)XIP_BASE;  /* XIP is up here */
	for (int i = 0; i < 64; i++) fc_boot2[i] = src[i];
	__compiler_memory_barrier();
	fc_ready = true;
}

/* XIP down: no flash access (code, data or interrupts) until fc_xip_on(). */
static void __no_inline_not_in_flash_func(fc_xip_off)(void)
{
	__compiler_memory_barrier();
	fc_rom.connect();
	fc_rom.exit_xip();
}

/* Only with the chip idle (not busy, not suspended): boot2 sends commands. */
static void __no_inline_not_in_flash_func(fc_xip_on)(void)
{
	fc_rom.flush();  /* also releases the CSn force */
	((void (*)(void))((intptr_t)fc_boot2 + 1))();
	__compiler_memory_barrier();
}

static void __no_inline_not_in_flash_func(fc_cs)(bool high)
{
	hw_write_masked(&io_qspi_hw->io[1].ctrl,
		(high ? IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_VALUE_HIGH : IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_VALUE_LOW)
			<< IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_LSB,
		IO_QSPI_GPIO_QSPI_SS_CTRL_OUTOVER_BITS);
}

/* One SPI transaction with XIP down: send hdr[nhdr], then clock in rx[nrx]
 * (rx may be NULL to clock out zeros). Same FIFO loop as flash_do_cmd(). */
static void __no_inline_not_in_flash_func(fc_xfer)(const uint8_t *hdr, uint32_t nhdr, uint8_t *rx, uint32_t nrx)
{
	const uint32_t n = nhdr + nrx, max_in_flight = 16 - 2;
	uint32_t tx_i = 0, rx_i = 0;
	fc_cs(false);
	while (tx_i < n || rx_i < n) {
		uint32_t sr = ssi_hw->sr;
		if ((sr & SSI_SR_TFNF_BITS) && tx_i < n && tx_i - rx_i < max_in_flight) {
			ssi_hw->dr0 = (tx_i < nhdr) ? hdr[tx_i] : 0u;
			tx_i++;
		}
		if ((sr & SSI_SR_RFNE_BITS) && rx_i < n) {
			uint8_t b = (uint8_t)ssi_hw->dr0;
			if (rx_i >= nhdr && rx) rx[rx_i - nhdr] = b;
			rx_i++;
		}
	}
	fc_cs(true);
}

static void __no_inline_not_in_flash_func(fc_op)(uint8_t op)
{
	fc_xfer(&op, 1, NULL, 0);
}

static uint8_t __no_inline_not_in_flash_func(fc_status)(uint8_t op)  /* 05 SR1, 35 SR2, 15 SR3 */
{
	uint8_t v = 0;
	fc_xfer(&op, 1, &v, 1);
	return v;
}

static void __no_inline_not_in_flash_func(fc_op_addr)(uint8_t op, uint32_t addr, uint8_t *rx, uint32_t nrx)
{
	uint8_t h[4] = { op, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
	fc_xfer(h, 4, rx, nrx);
}

/* Wait for SR1 BUSY = 0; returns false after timeout_us. */
static bool __no_inline_not_in_flash_func(fc_wait_idle)(uint32_t timeout_us)
{
	uint32_t t0 = fc_now();
	while (fc_status(0x05) & 1u)
		if (fc_now() - t0 > timeout_us) return false;
	return true;
}

static bool fc_in_test_region(uint32_t off, uint32_t len)
{
	return fc_chip_ok && off >= FC_TEST_BASE && len <= FC_CHIP_BYTES - FC_TEST_BASE &&
	       off <= FC_CHIP_BYTES - len;
}

/* Erase one aligned block with one command (4 KB 0x20, 32 KB 0x52, 64 KB
 * 0xD8): the bootrom issues block_cmd when the address is block aligned and
 * count >= block size. Returns the command time in us, 0 if refused. */
static uint32_t __no_inline_not_in_flash_func(fc_erase)(uint32_t off, uint32_t size, uint8_t cmd, uint32_t *window_us)
{
	if (!fc_in_test_region(off, size) || (off & (size - 1u))) return 0;
	uint32_t irq = save_and_disable_interrupts();
	uint32_t w0 = fc_now();
	fc_xip_off();
	uint32_t t0 = fc_now();
	fc_rom.erase(off, size, size, cmd);
	uint32_t us = fc_now() - t0;
	fc_xip_on();
	uint32_t w = fc_now() - w0;
	restore_interrupts(irq);
	if (window_us) *window_us = w;
	return us ? us : 1u;
}

/* Program `pages` pages from fc_page (same data in each); returns the longest
 * page time in us, 0 if refused. */
static uint32_t __no_inline_not_in_flash_func(fc_program)(uint32_t off, uint32_t pages, uint32_t *window_us)
{
	if (!fc_in_test_region(off, pages * 256u) || (off & 255u)) return 0;
	uint32_t irq = save_and_disable_interrupts();
	uint32_t w0 = fc_now(), mx = 1;
	fc_xip_off();
	for (uint32_t p = 0; p < pages; p++) {
		uint32_t t0 = fc_now();
		fc_rom.program(off + p * 256u, fc_page, 256);
		uint32_t us = fc_now() - t0;
		if (us > mx) mx = us;
	}
	fc_xip_on();
	uint32_t w = fc_now() - w0;
	restore_interrupts(irq);
	if (window_us) *window_us = w;
	return mx;
}

static void fc_fill_page(uint32_t seed)
{
	for (uint32_t i = 0; i < 256; i++) fc_page[i] = (uint8_t)((i * 7u + seed * 13u + 0x11u) ^ (i >> 3));
}

/* Prefill a block with non-erased data so the erase has work to do. */
static void fc_prefill(uint32_t off, uint32_t size)
{
	fc_fill_page(off >> 8);
	for (uint32_t done = 0; done < size; done += 16u * 256u)  /* 16 pages per IRQ-off window */
		fc_program(off + done, 16, NULL);
}

static uint32_t fc_count_not_ff(uint32_t off, uint32_t len)
{
	const volatile uint8_t *p = (const volatile uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
	uint32_t bad = 0;
	for (uint32_t i = 0; i < len; i++) bad += (p[i] != 0xFFu);
	return bad;
}

static uint32_t fc_count_diff_page(uint32_t off)
{
	const volatile uint8_t *p = (const volatile uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
	uint32_t bad = 0;
	for (uint32_t i = 0; i < 256; i++) bad += (p[i] != fc_page[i]);
	return bad;
}

static void fc_cmd(const uint8_t *tx, uint8_t *rx, size_t n)
{
	uint32_t irq = save_and_disable_interrupts();  /* TinyUSB's IRQ runs from flash */
	flash_do_cmd(tx, rx, n);
	restore_interrupts(irq);
}

static void fc_sfdp_read(uint32_t addr, uint8_t *out, uint32_t n)  /* n <= 80 */
{
	uint8_t tx[5 + 80] = { 0x5A, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr, 0 };
	uint8_t rx[5 + 80];
	fc_cmd(tx, rx, 5u + n);
	memcpy(out, &rx[5], n);
}

/* Reads the ID and SFDP into w (see the EF 00 reply in main.cpp) and decides
 * fc_chip_ok. Returns the number of words. */
static uint32_t fc_identify(uint32_t *w)
{
	uint8_t tx[4] = { 0x9F, 0, 0, 0 }, rx[4];
	fc_cmd(tx, rx, 4);
	uint32_t jedec = ((uint32_t)rx[1] << 16) | ((uint32_t)rx[2] << 8) | rx[3];
	uint8_t s[4] = { 0x05, 0 }, r[2];
	uint32_t sr = 0;
	for (int i = 0; i < 3; i++) {
		s[0] = (i == 0) ? 0x05 : (i == 1) ? 0x35 : 0x15;
		fc_cmd(s, r, 2);
		sr |= (uint32_t)r[1] << (8 * i);
	}

	uint8_t hdr[16];
	fc_sfdp_read(0, hdr, 16);
	uint32_t bfpt[20] = { 0 }, nb = 0, flags = 0;
	if (hdr[0] == 'S' && hdr[1] == 'F' && hdr[2] == 'D' && hdr[3] == 'P') {
		flags |= 2u;
		uint32_t ptp = hdr[12] | ((uint32_t)hdr[13] << 8) | ((uint32_t)hdr[14] << 16);
		nb = hdr[11];
		if (nb > 20) nb = 20;
		fc_sfdp_read(ptp, (uint8_t *)bfpt, nb * 4u);
		if (nb >= 2) {
			uint32_t d = bfpt[1];  /* density: bits - 1, or 2^N bits with bit 31 set */
			uint64_t bits = (d & 0x80000000u) ? ((d & 0x7FFFFFFFu) < 40 ? 1ull << (d & 0x7FFFFFFFu) : 0)
			                                  : (uint64_t)d + 1u;
			if (bits == 8ull * FC_CHIP_BYTES) flags |= 4u;
		}
	}
	if ((jedec & 0xFFu) == 0x18u && (jedec >> 16) != 0x00u && (jedec >> 16) != 0xFFu) flags |= 1u;

	/* A smaller chip would alias: offset 0 (boot2) would show again higher up. */
	const volatile uint32_t *b = (const volatile uint32_t *)XIP_NOCACHE_NOALLOC_BASE;
	for (uint32_t m = 2; m <= 8; m *= 2) {
		const volatile uint32_t *a = (const volatile uint32_t *)(XIP_NOCACHE_NOALLOC_BASE + m * 1024u * 1024u);
		bool same = true;
		for (int i = 0; i < 64 && same; i++) same = (a[i] == b[i]);
		if (same) flags |= 8u;
	}
	fc_chip_ok = (flags & 1u) && (!(flags & 2u) || (flags & 4u)) && !(flags & 8u);

	uint32_t n = 0;
	w[n++] = fc_chip_ok ? FC_OK : FC_REFUSED;
	w[n++] = jedec;
	w[n++] = flags;
	w[n++] = sr;
	for (int i = 0; i < 4; i++) memcpy(&w[n++], &hdr[4 * i], 4);
	for (uint32_t i = 0; i < nb; i++) w[n++] = bfpt[i];
	return n;
}

static void fc_stat(uint32_t v, uint32_t *mn, uint32_t *sum, uint32_t *mx)
{
	if (v < *mn) *mn = v;
	if (v > *mx) *mx = v;
	*sum += v;
}

/* Erase timing: kind 0 = 4 KB, 1 = 32 KB, 2 = 64 KB; runs 1..16. Each run
 * prefills the block, then times one erase command and checks the result. */
static uint32_t fc_erase_test(uint32_t kind, uint32_t runs, uint32_t *w)
{
	static const uint32_t size[3] = { 4096u, 32768u, 65536u };
	static const uint32_t base[3] = { FC_ERASE4_BASE, FC_ERASE32_BASE, FC_ERASE64_BASE };
	static const uint8_t cmd[3] = { 0x20, 0x52, 0xD8 };
	if (kind > 2 || runs < 1 || runs > 16) { w[0] = FC_BAD_ARGS; return 1; }
	uint32_t mn = 0xFFFFFFFFu, sum = 0, mx = 0, wmax = 0, bad = 0;
	for (uint32_t r = 0; r < runs; r++) {
		uint32_t off = base[kind] + (r % (kind == 0 ? 16u : 2u)) * size[kind];
		fc_prefill(off, size[kind]);
		uint32_t win = 0, us = fc_erase(off, size[kind], cmd[kind], &win);
		if (!us) { w[0] = FC_REFUSED; return 1; }
		fc_stat(us, &mn, &sum, &mx);
		if (win - us > wmax) wmax = win - us;
		bad += fc_count_not_ff(off, size[kind]);
	}
	w[0] = FC_OK; w[1] = runs; w[2] = mn; w[3] = sum / runs; w[4] = mx; w[5] = bad; w[6] = wmax;
	return 7;
}

/* Page program timing: pages 1..255, from FC_PROG_BASE; each page is timed
 * on its own and read back. Sectors are erased (untimed) as they come up. */
static uint32_t fc_program_test(uint32_t pages, uint32_t *w)
{
	if (pages < 1 || pages > 255) { w[0] = FC_BAD_ARGS; return 1; }
	uint32_t mn = 0xFFFFFFFFu, sum = 0, mx = 0, wmax = 0, bad = 0;
	for (uint32_t p = 0; p < pages; p++) {
		uint32_t off = FC_PROG_BASE + p * 256u;
		if ((p & 15u) == 0 && !fc_erase(off, 4096u, 0x20, NULL)) { w[0] = FC_REFUSED; return 1; }
		fc_fill_page(p);
		uint32_t win = 0, us = fc_program(off, 1, &win);
		if (!us) { w[0] = FC_REFUSED; return 1; }
		fc_stat(us, &mn, &sum, &mx);
		if (win - us > wmax) wmax = win - us;
		bad += fc_count_diff_page(off);
	}
	w[0] = FC_OK; w[1] = pages; w[2] = mn; w[3] = sum / pages; w[4] = mx; w[5] = bad; w[6] = wmax;
	return 7;
}

typedef struct {
	uint32_t done, early, sus_bits, reads_ok, lat_min, lat_sum, lat_max, suspended_us,
	         total_us, timeouts, sr2_end, read_us_max, idle_read_ok;
} fc_sus_t;

/* Raw 03h read of the read block, checked against fc_page (XIP down). */
static bool __no_inline_not_in_flash_func(fc_read_check)(uint8_t *buf)
{
	fc_op_addr(0x03, FC_SUS_READ, buf, 256);
	bool ok = true;
	for (uint32_t i = 0; i < 256; i++)  /* no library calls with XIP down */
		if (buf[i] != fc_page[i]) ok = false;
	return ok;
}

/* The suspend run itself: XIP down and interrupts off for the whole erase.
 * Leaves the chip idle and not suspended before XIP comes back. */
static void __no_inline_not_in_flash_func(fc_suspend_run)(uint32_t off, uint8_t cmd, uint32_t nsus,
	uint32_t gap_us, uint32_t hold_us, fc_sus_t *s)
{
	uint8_t buf[256];
	fc_xip_off();
	s->idle_read_ok = fc_read_check(buf);  /* control: the same read, chip idle */
	fc_op(0x06);                  /* write enable */
	fc_op_addr(cmd, off, NULL, 0);
	uint32_t t0 = fc_now(), last = t0;
	s->early = 0xFFFFFFFFu;
	for (uint32_t k = 0; k < nsus; k++) {
		while (fc_now() - last < gap_us) {}
		if (!(fc_status(0x05) & 1u)) { s->early = k; break; }  /* erase already done */
		fc_op(0x75);              /* suspend */
		uint32_t ts = fc_now();
		bool idle = fc_wait_idle(5000);
		uint32_t lat = fc_now() - ts;
		if (!idle) { s->timeouts++; fc_op(0x7A); break; }  /* no suspend: resume to be safe */
		if (lat < s->lat_min) s->lat_min = lat;
		if (lat > s->lat_max) s->lat_max = lat;
		s->lat_sum += lat;
		if (fc_status(0x35) & 0x80u) s->sus_bits++;
		bool ok = true;
		do {  /* read a different block while suspended, like a ring refill */
			uint32_t r0 = fc_now();
			if (!fc_read_check(buf)) ok = false;
			uint32_t r = fc_now() - r0;
			if (r > s->read_us_max) s->read_us_max = r;
		} while (fc_now() - ts < hold_us);
		if (ok) s->reads_ok++;
		fc_op(0x7A);              /* resume */
		last = fc_now();
		s->suspended_us += last - ts;
		s->done++;
	}
	/* Finish: wait for the erase; resume again if the chip still says suspended. */
	for (int tries = 0; tries < 4; tries++) {
		if (!fc_wait_idle(10u * 1000u * 1000u)) s->timeouts++;
		if (!(fc_status(0x35) & 0x80u)) break;
		fc_op(0x7A);
	}
	s->total_us = fc_now() - t0;
	s->sr2_end = fc_status(0x35);
	fc_xip_on();
}

/* Erase suspend test: kind 0 = 4 KB, 1 = 32 KB, 2 = 64 KB at FC_SUS_BASE;
 * nsus suspends, the first gap_us after the erase starts, then gap_us after
 * each resume; each suspend lasts at least hold_us, reading 256 bytes of
 * another block over and over (checked against the data written there). */
static uint32_t fc_suspend_test(uint32_t kind, uint32_t nsus, uint32_t gap_us, uint32_t hold_us, uint32_t *w)
{
	static const uint32_t size[3] = { 4096u, 32768u, 65536u };
	static const uint8_t cmd[3] = { 0x20, 0x52, 0xD8 };
	if (kind > 2 || gap_us < 20u) { w[0] = FC_BAD_ARGS; return 1; }
	/* The read block: one known page. */
	if (!fc_erase(FC_SUS_READ, 4096u, 0x20, NULL)) { w[0] = FC_REFUSED; return 1; }
	fc_fill_page(0xA5u);
	fc_program(FC_SUS_READ, 1, NULL);
	uint32_t read_bad = fc_count_diff_page(FC_SUS_READ);
	fc_prefill(FC_SUS_BASE, size[kind]);
	fc_fill_page(0xA5u);  /* fc_prefill changed it; the reads compare with this */
	if (!fc_in_test_region(FC_SUS_BASE, size[kind])) { w[0] = FC_REFUSED; return 1; }

	fc_sus_t s;
	memset(&s, 0, sizeof(s));
	s.lat_min = 0xFFFFFFFFu;
	uint32_t irq = save_and_disable_interrupts();
	fc_suspend_run(FC_SUS_BASE, cmd[kind], nsus, gap_us, hold_us, &s);
	restore_interrupts(irq);

	uint32_t n = 0;
	w[n++] = s.timeouts ? FC_TIMEOUT : FC_OK;
	w[n++] = kind;
	w[n++] = nsus;
	w[n++] = s.done;
	w[n++] = s.early;
	w[n++] = s.total_us;
	w[n++] = s.suspended_us;
	w[n++] = s.done ? s.lat_min : 0;
	w[n++] = s.done ? s.lat_sum / s.done : 0;
	w[n++] = s.lat_max;
	w[n++] = s.sus_bits;
	w[n++] = s.reads_ok;
	w[n++] = s.read_us_max;
	w[n++] = s.sr2_end;
	w[n++] = fc_count_not_ff(FC_SUS_BASE, size[kind]);
	w[n++] = read_bad;
	w[n++] = s.timeouts;
	w[n++] = s.idle_read_ok;
	return n;
}

/* ---- flash_sus.c driver tests (EF 10h / 11h) ----
 * Read block: 4 KB of known pages; erase block: 64 KB; program area: the last
 * 384 KB. All inside the test region (the driver is limited to it too). */
#define FS_T_READ  (FC_TEST_BASE + 0x80000u)
#define FS_T_ERASE (FC_TEST_BASE + 0x90000u)
#define FS_T_PROG  (FC_TEST_BASE + 0xA0000u)
#define FS_T_PROG_BYTES (FC_CHIP_BYTES - FS_T_PROG)
#define FS_T_READ_SEED 0x300u
#define FS_ERR 4u  /* status: the driver returned an error (word 5) */

static const uint32_t fs_t_size[3] = { 4096u, 32768u, 65536u };

typedef struct {
	uint32_t reads, bad, max_us, gap_max_us, last_end, k;
} fs_t_reads_t;

/* 256 bytes through XIP (no cache: each read reaches the chip), as 32-bit
 * loads like a refill; true if they match fc_fill_page(seed). */
static bool fs_t_check_page(uint32_t off, uint32_t seed)
{
	uint32_t buf[64];
	const volatile uint32_t *p = (const volatile uint32_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
	for (int i = 0; i < 64; i++) buf[i] = p[i];
	fc_fill_page(seed);
	return memcmp(buf, fc_page, 256) == 0;
}

static uint32_t fs_t_diff_page(uint32_t off, uint32_t seed)
{
	fc_fill_page(seed);
	return fc_count_diff_page(off);
}

/* n reads of the read block (next page each time); timing and gap stats. */
static void fs_t_reads(fs_t_reads_t *rd, uint32_t n)
{
	for (uint32_t j = 0; j < n; j++) {
		uint32_t pg = rd->k++ & 15u, t = fc_now();
		if (rd->last_end && t - rd->last_end > rd->gap_max_us) rd->gap_max_us = t - rd->last_end;
		if (!fs_t_check_page(FS_T_READ + pg * 256u, FS_T_READ_SEED + pg)) rd->bad++;
		rd->last_end = fc_now();
		if (rd->last_end - t > rd->max_us) rd->max_us = rd->last_end - t;
		rd->reads++;
	}
}

static int fs_t_erase_sync(uint32_t off, uint32_t kind)
{
	int r = flash_sus_erase_start(off, (flash_sus_kind_t)kind);
	return r == FLASH_SUS_BUSY ? flash_sus_finish() : r;
}

static int fs_t_program(uint32_t off, uint32_t pages, uint32_t seed0)
{
	for (uint32_t p = 0; p < pages; p++) {
		fc_fill_page(seed0 + p);
		int r = flash_sus_program_page(off + p * 256u, fc_page);
		if (r != FLASH_SUS_OK) return r;
	}
	return FLASH_SUS_OK;
}

/* Driver init + the read block. Returns 0, or the reply length after an error. */
static uint32_t fs_t_setup(uint32_t *w, uint32_t *guards)
{
	int r = flash_sus_init(FC_TEST_BASE, FC_CHIP_BYTES);
	if (r != FLASH_SUS_OK) {
		const flash_sus_stats_t *st = flash_sus_get_stats();
		w[0] = FC_REFUSED; w[1] = (uint32_t)r;
		for (int i = 0; i < 4; i++) w[2 + i] = st->init_snapshot[i];
		return 6;
	}
	/* Refusals, chip idle: firmware area, misaligned, flash source buffer, outside the window. */
	uint32_t g = 0;
	if (flash_sus_erase_start(0, FLASH_SUS_4K) == FLASH_SUS_E_RANGE) g |= 1u << 2;
	if (flash_sus_erase_start(FS_T_ERASE + 256u, FLASH_SUS_4K) == FLASH_SUS_E_RANGE) g |= 1u << 3;
	if (flash_sus_program_page(FS_T_PROG, (const uint8_t *)XIP_BASE) == FLASH_SUS_E_RANGE) g |= 1u << 4;
	if (flash_sus_program_page(0x1000u, fc_page) == FLASH_SUS_E_RANGE) g |= 1u << 5;
	*guards = g;
	if ((r = fs_t_erase_sync(FS_T_READ, FLASH_SUS_4K)) != FLASH_SUS_DONE ||
	    (r = fs_t_program(FS_T_READ, 16, FS_T_READ_SEED)) != FLASH_SUS_OK) {
		w[0] = FS_ERR; w[1] = (uint32_t)r;
		return 2;
	}
	return 0;
}

/* Guards while an erase is suspended: a program into the erasing block and
 * a second erase refused. pds_at (an erased page outside it, 0: none): bit
 * 6, a page program there goes in and reads back right (the W25Q's program
 * in an erase suspend, which the overdub's pass writer uses; mlr.c falls
 * back to waiting for the erase on a chip that refuses it). */
static uint32_t fs_t_guards_suspended(uint32_t erasing, uint32_t pds_at)
{
	uint32_t g = 0;
	fc_fill_page(0);
	if (flash_sus_program_page(erasing, fc_page) == FLASH_SUS_E_STATE) g |= 1u << 0;
	if (flash_sus_erase_start(FS_T_PROG, FLASH_SUS_4K) == FLASH_SUS_E_STATE) g |= 1u << 1;
	if (pds_at) {
		fc_fill_page(0x77u);
		if (flash_sus_program_page(pds_at, fc_page) == FLASH_SUS_OK && fs_t_diff_page(pds_at, 0x77u) == 0)
			g |= 1u << 6;
	}
	return g;
}

static uint32_t fs_t_stats(uint32_t *w, uint32_t n)
{
	const flash_sus_stats_t *st = flash_sus_get_stats();
	w[n++] = st->xip_off_max_us;
	w[n++] = st->suspend_lat_max_us;
	w[n++] = st->suspends;
	w[n++] = st->early_done;
	w[n++] = st->suspend_retries;
	w[n++] = st->timeouts;
	w[n++] = st->errors;
	for (int i = 0; i < 7; i++) w[n++] = st->call_max_us[i];
	return n;
}

/* EF 10h: one erase of `kind` at FS_T_ERASE (prefilled) in slices of slice_us;
 * between slices (suspended) nreads 256-byte XIP reads of the read block,
 * then wait for the next period_us tick. nreads bit 7: drive the erase with
 * resume / poll / pause instead of flash_sus_run (this loop then runs with
 * XIP and interrupts off between resume and pause: RAM code only). */
static uint32_t fs_test_erase(uint32_t kind, uint32_t slice_us, uint32_t period_us, uint32_t nreads, uint32_t *w)
{
	const bool prim = (nreads & 0x80u) != 0;
	nreads &= 0x7Fu;
	if (kind > 2 || nreads > 16 || period_us < 100u) { w[0] = FC_BAD_ARGS; return 1; }
	uint32_t guards = 0, n = fs_t_setup(w, &guards);
	if (n) return n;
	int r = fs_t_program(FS_T_ERASE, fs_t_size[kind] / 256u, 0x1000u);
	if (r != FLASH_SUS_OK) { w[0] = FS_ERR; w[1] = (uint32_t)r; return 2; }
	/* (a blank page outside the block for the program in a suspend) */
	if ((r = fs_t_erase_sync(FS_T_PROG, FLASH_SUS_4K)) != FLASH_SUS_DONE) { w[0] = FS_ERR; w[1] = (uint32_t)r; return 2; }

	flash_sus_reset_stats();
	fs_t_reads_t rd;
	memset(&rd, 0, sizeof(rd));
	uint32_t pauses = 0, t0 = fc_now(), next = t0 + period_us;
	r = flash_sus_erase_start(FS_T_ERASE, (flash_sus_kind_t)kind);
	if (r == FLASH_SUS_BUSY) {
		for (;;) {
			if (prim) {
				if (flash_sus_state() == FLASH_SUS_SUSPENDED && (r = flash_sus_resume()) != FLASH_SUS_BUSY) break;
				uint32_t ts = fc_now();
				while ((r = flash_sus_poll()) == FLASH_SUS_BUSY && fc_now() - ts < slice_us) {}
				if (r == FLASH_SUS_BUSY) r = flash_sus_pause();
			} else {
				r = flash_sus_run(slice_us);
			}
			if (r != FLASH_SUS_PAUSED) break;
			if (pauses++ == 0) guards |= fs_t_guards_suspended(FS_T_ERASE, FS_T_PROG);
			fs_t_reads(&rd, nreads);
			while ((int32_t)(fc_now() - next) < 0) {}
			next += period_us;
			if ((int32_t)(fc_now() - next) > 0) next = fc_now() + period_us;  /* slipped */
		}
	}
	uint32_t total = fc_now() - t0;
	if (flash_sus_state() != FLASH_SUS_IDLE) flash_sus_finish();
	const flash_sus_stats_t *st = flash_sus_get_stats();

	n = 0;
	w[n++] = r == FLASH_SUS_DONE ? FC_OK : r == FLASH_SUS_E_TIMEOUT ? FC_TIMEOUT : FS_ERR;
	w[n++] = kind;
	w[n++] = slice_us;
	w[n++] = period_us;
	w[n++] = nreads | (prim ? 0x80u : 0u);
	w[n++] = (uint32_t)r;
	w[n++] = total;
	w[n++] = st->last_run_us;
	w[n++] = st->last_suspends;
	w[n++] = rd.reads;
	w[n++] = rd.bad;
	w[n++] = rd.max_us;
	w[n++] = rd.gap_max_us;
	w[n++] = fc_count_not_ff(FS_T_ERASE, fs_t_size[kind]);
	uint32_t rb = 0;
	for (uint32_t p = 0; p < 16; p++) rb += fs_t_diff_page(FS_T_READ + p * 256u, FS_T_READ_SEED + p);
	w[n++] = rb;
	w[n++] = guards;
	return fs_t_stats(w, n);  /* + 14 = 30 words */
}

/* EF 11h, the overdub pattern: pages arrive at rate_kbs (KB/s) and are
 * programmed in order into the program area (<= 3 per 1 ms tick), only while
 * no erase is in progress; the next erase unit (kind) is erased ahead in
 * slices, started once the programs have caught up. Every tick, one XIP read
 * of the read block. Runs `units` erase units. */
static uint32_t fs_test_overdub(uint32_t kind, uint32_t slice_us, uint32_t rate_kbs, uint32_t units, uint32_t *w)
{
	if (kind > 2 || rate_kbs < 1u) { w[0] = FC_BAD_ARGS; return 1; }
	const uint32_t unit = fs_t_size[kind], period_us = 1000u;
	if (units == 0) units = (256u * 1024u) / unit;
	if (units * unit > FS_T_PROG_BYTES) { w[0] = FC_BAD_ARGS; return 1; }
	uint32_t guards = 0, n = fs_t_setup(w, &guards);
	if (n) return n;
	int r = fs_t_erase_sync(FS_T_PROG, kind);
	if (r != FLASH_SUS_DONE) { w[0] = FS_ERR; w[1] = (uint32_t)r; return 2; }

	flash_sus_reset_stats();
	fs_t_reads_t rd;
	memset(&rd, 0, sizeof(rd));
	const uint32_t total_pages = units * unit / 256u, end = FS_T_PROG + units * unit;
	uint32_t head = 0, erased_end = FS_T_PROG + unit, backlog_max = 0, erases = 0;
	uint32_t erase_t0 = 0, erase_max = 0, erase_sum = 0, blocked_us = 0, blocked_t = 0, leftover = 0;
	bool erasing = false, tested = false;
	uint32_t t0 = fc_now(), next = t0 + period_us;
	r = FLASH_SUS_OK;
	while (head < total_pages) {
		uint32_t now = fc_now();
		if (now - t0 > 20000000u) { r = FLASH_SUS_E_TIMEOUT; break; }  /* 20 s: the rig gives up at 120 */
		uint64_t bytes = (uint64_t)(now - t0) * rate_kbs * 1024u / 1000000u;
		uint32_t avail = bytes / 256u > total_pages ? total_pages : (uint32_t)(bytes / 256u);
		if (avail > head && avail - head > backlog_max) backlog_max = avail - head;
		bool blocked = head < avail && FS_T_PROG + head * 256u >= erased_end;
		if (blocked && !blocked_t) blocked_t = now;
		if (!blocked && blocked_t) { blocked_us += now - blocked_t; blocked_t = 0; }

		if (!erasing) {
			for (uint32_t k = 0; k < 3u && head < avail && FS_T_PROG + head * 256u < erased_end; k++) {
				fc_fill_page(0x2000u + head);
				if ((r = flash_sus_program_page(FS_T_PROG + head * 256u, fc_page)) != FLASH_SUS_OK) break;
				head++;
			}
			if (r != FLASH_SUS_OK) break;
			uint32_t haddr = FS_T_PROG + head * 256u;
			/* Erase once the programs have caught up, or once they reach the
			 * erased end (a backlog bigger than one unit would wait forever). */
			if (erased_end < end && erased_end - haddr <= unit && (head >= avail || haddr >= erased_end)) {
				if ((r = flash_sus_erase_start(erased_end, (flash_sus_kind_t)kind)) != FLASH_SUS_BUSY) break;
				erase_t0 = fc_now();
				erasing = true;
			}
		}
		if (erasing) {
			r = flash_sus_run(slice_us);
			if (r == FLASH_SUS_DONE) {
				uint32_t e = fc_now() - erase_t0;
				erasing = false;
				erased_end += unit;
				erases++;
				erase_sum += e;
				if (e > erase_max) erase_max = e;
				r = FLASH_SUS_OK;
			} else if (r == FLASH_SUS_PAUSED) {
				if (!tested) { guards |= fs_t_guards_suspended(erased_end, 0); tested = true; }
				r = FLASH_SUS_OK;
			} else {
				break;
			}
		}
		fs_t_reads(&rd, 1);
		while ((int32_t)(fc_now() - next) < 0) {}
		next += period_us;
		if ((int32_t)(fc_now() - next) > 0) next = fc_now() + period_us;
	}
	uint32_t total = fc_now() - t0;
	if (flash_sus_state() != FLASH_SUS_IDLE) { flash_sus_finish(); leftover = 1; }
	uint32_t prog_bad = 0;
	for (uint32_t p = 0; p < head; p++) prog_bad += fs_t_diff_page(FS_T_PROG + p * 256u, 0x2000u + p);

	n = 0;
	w[n++] = r == FLASH_SUS_OK ? FC_OK : r == FLASH_SUS_E_TIMEOUT ? FC_TIMEOUT : FS_ERR;
	w[n++] = kind;
	w[n++] = slice_us;
	w[n++] = rate_kbs;
	w[n++] = units;
	w[n++] = (uint32_t)r;
	w[n++] = total;
	w[n++] = head;
	w[n++] = backlog_max;
	w[n++] = erases;
	w[n++] = erase_max;
	w[n++] = erases ? erase_sum / erases : 0;
	w[n++] = blocked_us;
	w[n++] = rd.reads;
	w[n++] = rd.bad;
	w[n++] = rd.max_us;
	w[n++] = rd.gap_max_us;
	w[n++] = prog_bad;
	w[n++] = guards | (leftover << 8);
	return fs_t_stats(w, n);  /* + 14 = 33 words */
}

/* msg: EF sub a b c d (see main.cpp). Fills w (<= 40 words), returns n. */
uint32_t mlr_flashchar(const uint8_t *msg, uint32_t *w)
{
	fc_init();
	uint32_t n = fc_identify(w);  /* checks the chip before any write */
	switch (msg[1]) {
	case 0: return n;
	case 1: return fc_chip_ok ? fc_erase_test(msg[2], msg[3], w) : 1;
	case 2: return fc_chip_ok ? fc_program_test(msg[2], w) : 1;
	case 3: return fc_chip_ok ? fc_suspend_test(msg[2], msg[3], msg[4] * 100u, msg[5] * 20u, w) : 1;
	/* flash_sus.c erase with reads: a kind, b slice x50 us (0 = 700 us),
	 * c period x100 us (0 = 1 ms), d reads per pause (0 = 1) */
	case 0x10: return fc_chip_ok ? fs_test_erase(msg[2], msg[3] ? msg[3] * 50u : 700u,
	                                             msg[4] ? msg[4] * 100u : 1000u, msg[5] ? msg[5] : 1u, w) : 1;
	/* overdub pattern: a kind, b slice x50 us (0 = 700 us), c rate KB/s
	 * (0 = 96), d erase units (0 = 256 KB worth) */
	case 0x11: return fc_chip_ok ? fs_test_overdub(msg[2], msg[3] ? msg[3] * 50u : 700u,
	                                               msg[4] ? msg[4] : 96u, msg[5], w) : 1;
	}
	w[0] = FC_BAD_ARGS;
	return 1;
}
