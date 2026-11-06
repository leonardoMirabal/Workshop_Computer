/* Flash erase/program with the USB interrupt held off.
 *
 * TinyUSB is linked into flash (memmap_mlr.ld) to free RAM. Its interrupt
 * handler is in RAM but calls into that flash code, which can't be read while
 * an erase or program has XIP off, so the USB interrupt must not run then.
 * The linker routes every flash_range_erase / flash_range_program call here
 * (-Wl,--wrap). Masking USBCTRL alone still hung core 1 on the 16 MB card,
 * so every interrupt on the calling core is held off, as the SDK's
 * flash_safe_execute does; the host retries while we're busy.
 *
 * The build's layout (MLR_FLASH_MB) may be bigger than the chip (a 16 MB
 * firmware on a 2 MB card): the chip ignores the high address bits, so a
 * write past its end would land on the firmware. mlr_flash_check_size reads
 * the chip's capacity at boot; writes past it are dropped.
 *
 * With the background erase driver (flash_sus.c) an erase may be in flight,
 * suspended: the chip refuses writes then, so it is finished first (mlr.c
 * never writes with one in flight; this covers anything else). */
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "mlr.h"
#ifdef MLR_HAVE_FLASH_SUS
#include "flash_sus.h"
#endif

void __real_flash_range_erase(uint32_t flash_offs, size_t count);
void __real_flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count);

static uint32_t chip_bytes = MLR_FLASH_BYTES;

void mlr_flash_check_size(void)
{
	uint8_t tx[4] = { 0x9F, 0, 0, 0 }, rx[4] = { 0 };
	uint32_t irq = save_and_disable_interrupts();
	flash_do_cmd(tx, rx, 4);
	restore_interrupts(irq);
	/* capacity byte: 2^n bytes (0x15 = 2 MB, 0x18 = 16 MB); anything odd
	 * (no chip answer) leaves the build's size */
	uint8_t cap = rx[3];
	if (cap >= 0x14 && cap <= 0x1F) {
		chip_bytes = 1u << cap;
		mlr_flash_chip_mb = (uint8_t)(chip_bytes >> 20);
	}
	mlr_flash_too_small = chip_bytes < MLR_FLASH_BYTES;
}

void __wrap_flash_range_erase(uint32_t flash_offs, size_t count)
{
	if (flash_offs + count > chip_bytes) return;
#ifdef MLR_HAVE_FLASH_SUS
	flash_sus_finish();
#endif
	uint32_t irq = save_and_disable_interrupts();
	__real_flash_range_erase(flash_offs, count);
	restore_interrupts(irq);
}

void __wrap_flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count)
{
	if (flash_offs + count > chip_bytes) return;
#ifdef MLR_HAVE_FLASH_SUS
	flash_sus_finish();
#endif
	uint32_t irq = save_and_disable_interrupts();
	__real_flash_range_program(flash_offs, data, count);
	restore_interrupts(irq);
}
