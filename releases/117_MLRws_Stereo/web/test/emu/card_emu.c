/*
 * card_emu.c — a program card on the host, for the web app tests.
 *
 * Links one firmware's own track engine (mlr.c) and sample-manager protocol
 * (device_mode.c; on 2.0 also flash_guard.c, the chip-size check) around a
 * flash chip held in RAM. Built once per firmware by emu.js:
 *   EMU_FW=121  releases/15_MLRws          (MLRws 1.2.1, 'MLR4', 2 MB layout)
 *   EMU_FW=131  releases/116_MLRws_Mono    (MLRws Mono 1.3.1, 'MLR6', 2 MB layout)
 *   EMU_FW=200  releases/117_MLRws_Stereo  (MLRws Stereo 2.0.0, 'MLRP', 7 slots;
 *                                           MLR_FLASH_BYTES 2 MB or 16 MB)
 *
 *   card_emu [--in image] [--chip-mb N] [--record T:CH:FRAMES[:SEED]]...
 *            [--serve] [--out image] [--map]
 *
 * --in      flash image to boot from (else an erased chip)
 * --chip-mb chip size (default: the image's size, else the build's layout);
 *           a 2.0 build reads it as the JEDEC capacity, as on a card
 * --record  record a take onto track T (0-5) with the engine, CH channels
 *           (2 on 2.0 only), FRAMES frames of a test signal
 * --serve   be the card's sample manager on stdin/stdout (the web app's
 *           serial port) until stdin closes; then rescan the tracks, as
 *           main.cpp does when the session ends
 * --out     write the chip's contents afterwards
 * --map     print each track's flash offset to stderr
 *
 * Boot follows main.cpp: (2.0) mlr_flash_check_size, then mlr_init. Time
 * only moves while a take is recorded (core 1's mlr_io_task runs between
 * samples, as in tools/sim), so a session never times out.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "hardware/flash.h"
#include "pico/time.h"
#include "mlr.h"
#include "device_mode.h"
#include "tusb.h"

uint8_t emu_flash[EMU_FLASH_BYTES];
static uint32_t chip_bytes;
static uint64_t emu_ns;

uint32_t time_us_32(void) { return (uint32_t)(emu_ns / 1000u); }
uint64_t time_us_64(void) { return emu_ns / 1000u; }

/* tools/sim's counters (sim_counters.h); nothing reads them here */
uint32_t mlr_sim_pcm_underruns[6];
uint32_t mlr_sim_seek_waits[6], mlr_sim_seek_wait_episodes, mlr_sim_seek_wait_max, mlr_sim_seek_wait_run[6];
uint32_t mlr_sim_seek_yields, mlr_sim_wrap_fades;
int (*mlr_sim_preview_hold)(int t);
uint32_t mlr_sim_rec_page_drops, mlr_sim_erase_forced, mlr_sim_takes_behind;
uint32_t mlr_sim_overdub_passes, mlr_sim_overdub_commits, mlr_sim_overdub_junctions;
uint32_t mlr_sim_overdub_starves, mlr_sim_overdub_overflows, mlr_sim_overdub_erase_holds;
uint32_t mlr_sim_overdub_skips, mlr_sim_overdub_erase_waits, mlr_sim_overdub_lands;
uint32_t mlr_sim_flash_last_us;
void (*mlr_sim_fill_hook)(int t, uint32_t i);  /* tools/sim's seek race test; unused here */
void mlr_sim_xip_read(uint32_t bytes) { (void)bytes; }
void mlr_sim_xip_scan(uint32_t bytes) { (void)bytes; }
void mlr_event_playback_hook(const mlr_event_t *e) { (void)e; }

/* ---- the chip ---- */
static void chip_check(uint32_t off, size_t count, const char *what)
{
	if (off + count > EMU_FLASH_BYTES) { fprintf(stderr, "emu: %s past 16 MB at %u\n", what, off); exit(2); }
}

/* A chip smaller than the address ignores the high bits: reads past its
 * end see its start again. Writes there never reach it on 2.0
 * (flash_guard.c drops them). */
static void chip_mirror(uint32_t off, size_t count)
{
	if (off >= chip_bytes) return;
	for (uint32_t a = chip_bytes; a < EMU_FLASH_BYTES; a += chip_bytes)
		memcpy(&emu_flash[a + off], &emu_flash[off], count);
}

#if EMU_FW >= 200
/* flash_guard.c wraps these (-Wl,--wrap on the card; -D renames here) */
#define RAW_ERASE __real_flash_range_erase
#define RAW_PROGRAM __real_flash_range_program
void RAW_ERASE(uint32_t off, size_t count);
void RAW_PROGRAM(uint32_t off, const uint8_t *data, size_t count);
#else
#define RAW_ERASE flash_range_erase
#define RAW_PROGRAM flash_range_program
#endif

void RAW_ERASE(uint32_t off, size_t count)
{
	if (off % FLASH_SECTOR_SIZE || count % FLASH_SECTOR_SIZE) { fprintf(stderr, "emu: bad erase %u\n", off); exit(2); }
	chip_check(off, count, "erase");
	memset(&emu_flash[off], 0xFF, count);
	chip_mirror(off, count);
}

void RAW_PROGRAM(uint32_t off, const uint8_t *data, size_t count)
{
	if (off % FLASH_PAGE_SIZE || count % FLASH_PAGE_SIZE) { fprintf(stderr, "emu: bad program %u\n", off); exit(2); }
	chip_check(off, count, "program");
	for (size_t i = 0; i < count; i++) emu_flash[off + i] &= data[i];  /* program clears bits only */
	chip_mirror(off, count);
}

/* JEDEC read id (0x9F): manufacturer, type, capacity = log2(bytes) */
void flash_do_cmd(const uint8_t *tx, uint8_t *rx, size_t count)
{
	memset(rx, 0, count);
	if (count >= 4 && tx[0] == 0x9F) {
		uint8_t cap = 0;
		while ((1u << cap) < chip_bytes) cap++;
		rx[1] = 0xEF; rx[2] = 0x40; rx[3] = cap;
	}
}

/* ---- the serial port: stdin/stdout ---- */
static uint8_t rx_buf[1 << 16];
static uint32_t rx_r, rx_w;  /* rx_buf[rx_r..rx_w) not yet read */
static uint64_t io_count;   /* bytes moved either way: a task that moves none waits for the host */

bool tud_cdc_n_connected(uint8_t itf) { (void)itf; return true; }
uint32_t tud_cdc_n_available(uint8_t itf) { (void)itf; return rx_w - rx_r; }
uint32_t tud_cdc_n_read(uint8_t itf, void *buf, uint32_t n)
{
	(void)itf;
	if (n > rx_w - rx_r) n = rx_w - rx_r;
	memcpy(buf, rx_buf + rx_r, n);
	rx_r += n;
	io_count += n;
	return n;
}
uint32_t tud_cdc_n_write(uint8_t itf, const void *buf, uint32_t n)
{
	(void)itf;
	if (fwrite(buf, 1, n, stdout) != n) exit(0);  /* host went away */
	io_count += n;
	return n;
}
uint32_t tud_cdc_n_write_available(uint8_t itf) { (void)itf; return 4096; }
uint32_t tud_cdc_n_write_flush(uint8_t itf) { (void)itf; fflush(stdout); return 0; }
void tud_task(void) {}

/* Wait for the host: false once stdin is closed. */
static bool rx_fill(void)
{
	if (rx_r == rx_w) rx_r = rx_w = 0;
	if (rx_r > 0) { memmove(rx_buf, rx_buf + rx_r, rx_w - rx_r); rx_w -= rx_r; rx_r = 0; }
	if (rx_w == sizeof(rx_buf)) return true;
	ssize_t got = read(0, rx_buf + rx_w, sizeof(rx_buf) - rx_w);
	if (got <= 0) return false;
	rx_w += (uint32_t)got;
	return true;
}

static void serve(void)
{
	device_mode_init();
	for (;;) {
		uint64_t before = io_count;
		device_mode_task();
		if (io_count == before) {
			fflush(stdout);
			if (!rx_fill()) break;
		}
	}
	fflush(stdout);
	/* main.cpp, when the sample manager disconnects */
	for (int t = 0; t < MLR_NUM_TRACKS; t++) mlr_rescan_track(t);
}

/* ---- the engine ---- */
static void tick(void)
{
	emu_ns += 1000000000ull / MLR_SAMPLE_RATE_HZ;
	for (int i = 0; i < 4; i++) mlr_io_task();
}

static void wait_idle(void)
{
	extern volatile bool mlr_flushing;
	long n = 0;
	while (mlr_flushing) { tick(); if (++n > 50L * MLR_SAMPLE_RATE_HZ) { fprintf(stderr, "emu: flush never ends\n"); exit(2); } }
#if EMU_FW >= 200
	n = 0;
	while (!mlr_spare_ready() && !mlr_flash_too_small) {
		tick();
		if (++n > 120L * MLR_SAMPLE_RATE_HZ) { fprintf(stderr, "emu: spare never ready\n"); exit(2); }
	}
#endif
}

/* Test signal at 16-bit scale: channel c of frame i of take `seed`. */
static int16_t signal16(uint32_t seed, int c, long i)
{
	double f = 110.0 * (1 + (seed % 5)) * (c ? 1.5 : 1.0);
	double v = 0.6 * __builtin_sin(6.283185307179586 * f * (double)i / MLR_SAMPLE_RATE_HZ);
	return (int16_t)(v * 32767.0);
}

static void record(int track, uint32_t ch, long frames, uint32_t seed)
{
	wait_idle();
#if EMU_FW >= 200
	mlr_start_record_ch(track, ch);
#else
	if (ch != 1u) { fprintf(stderr, "emu: this firmware records mono only\n"); exit(2); }
	mlr_start_record(track);
#endif
	if (mlr_rec_track != track) { fprintf(stderr, "emu: take on track %d refused\n", track); exit(3); }
	for (long i = 0; i < frames; i++) {
#if EMU_FW >= 200
		mlr_record_frame16(signal16(seed, 0, i), signal16(seed, 1, i));
#elif EMU_FW >= 130
		mlr_record_sample16(signal16(seed, 0, i));
#else
		mlr_record_sample((int16_t)(signal16(seed, 0, i) >> 4));  /* 12-bit, as the ADC gives it */
#endif
		tick();
	}
	mlr_stop_record();
	wait_idle();
}

static uint32_t track_offset(int t)
{
#if EMU_FW >= 200
	return mlr_track_flash_offset(t);
#else
	return MLR_TRACK_OFFSET(t);
#endif
}

int main(int argc, char **argv)
{
	const char *in = NULL, *out = NULL;
	uint32_t chip_mb = 0;
	bool do_serve = false, do_map = false;
	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--in") && i + 1 < argc) in = argv[++i];
		else if (!strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
		else if (!strcmp(argv[i], "--chip-mb") && i + 1 < argc) chip_mb = (uint32_t)atoi(argv[++i]);
		else if (!strcmp(argv[i], "--serve")) do_serve = true;
		else if (!strcmp(argv[i], "--map")) do_map = true;
		else if (!strcmp(argv[i], "--record") && i + 1 < argc) i++;  /* after boot */
		else { fprintf(stderr, "card_emu: bad argument %s\n", argv[i]); return 1; }
	}

	memset(emu_flash, 0xFF, sizeof(emu_flash));
	size_t image_bytes = 0;
	if (in) {
		FILE *f = fopen(in, "rb");
		if (!f) { perror(in); return 2; }
		image_bytes = fread(emu_flash, 1, sizeof(emu_flash), f);
		fclose(f);
	}
#if EMU_FW >= 200
	uint32_t layout_bytes = MLR_FLASH_BYTES;
#else
	uint32_t layout_bytes = 2u * 1024u * 1024u;
#endif
	chip_bytes = chip_mb ? chip_mb * 1024u * 1024u : image_bytes ? (uint32_t)image_bytes : layout_bytes;
	if (chip_bytes > EMU_FLASH_BYTES || (chip_bytes & (chip_bytes - 1))) { fprintf(stderr, "emu: chip size\n"); return 1; }
	chip_mirror(0, chip_bytes);

#if EMU_FW >= 200
	mlr_flash_check_size();
#endif
	mlr_init();

	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--record")) continue;
		int t = 0; unsigned ch = 1, seed = 1; long frames = 0;
		if (sscanf(argv[++i], "%d:%u:%ld:%u", &t, &ch, &frames, &seed) < 3) { fprintf(stderr, "emu: --record T:CH:FRAMES[:SEED]\n"); return 1; }
		record(t, ch, frames, seed);
	}
	if (do_map) {
		for (int t = 0; t < MLR_NUM_TRACKS; t++)
			fprintf(stderr, "T%d %u\n", t, track_offset(t));
	}
	if (do_serve) serve();
	if (out) {
		FILE *f = fopen(out, "wb");
		if (!f || fwrite(emu_flash, 1, chip_bytes, f) != chip_bytes) { perror(out); return 2; }
		fclose(f);
	}
	return 0;
}
