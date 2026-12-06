/* Flash erase/program with the calling core's interrupts held off.
 *
 * Core 1 erases and programs the track area while it also runs the USB and
 * other interrupt handlers. An interrupt taken in the middle of an erase or
 * page program (XIP is off then) stretched page writes to several ms and
 * left pages that read back wrong; on the stereo firmware it also hung
 * core 1. The linker routes every flash_range_erase / flash_range_program
 * call here (-Wl,--wrap), and every interrupt on the calling core is held off
 * around it, as the SDK's flash_safe_execute does; the USB host retries
 * while we're busy. */
#include "hardware/flash.h"
#include "hardware/sync.h"

void __real_flash_range_erase(uint32_t flash_offs, size_t count);
void __real_flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count);

extern volatile uint32_t mlr_crashing;  /* mlr.c: the other core is rebooting the card */

void __wrap_flash_range_erase(uint32_t flash_offs, size_t count)
{
	while (mlr_crashing) __asm volatile("nop");  /* the chip idle at the reset (mlr_reset_now) */
	uint32_t irq = save_and_disable_interrupts();
	__real_flash_range_erase(flash_offs, count);
	restore_interrupts(irq);
}

void __wrap_flash_range_program(uint32_t flash_offs, const uint8_t *data, size_t count)
{
	while (mlr_crashing) __asm volatile("nop");
	uint32_t irq = save_and_disable_interrupts();
	__real_flash_range_program(flash_offs, data, count);
	restore_interrupts(irq);
}
