/* Host build of flash_sus.c (FLASH_SUS_HOST): the hardware layer, supplied
 * by flash_sus_test.c's fake chip. */
#ifndef FLASH_SUS_HOST_H
#define FLASH_SUS_HOST_H

#include <stdbool.h>
#include <stdint.h>

uint32_t fs_hw_now(void);
uint32_t fs_hw_irq_off(void);
void fs_hw_irq_restore(uint32_t s);
bool fs_hw_init(uint32_t *snap);
uint32_t fs_hw_firmware_floor(void);
void fs_hw_xip_off(void);
void fs_hw_xip_on(void);
void fs_hw_wedged(void);
void fs_hw_crash_park(void);
void fs_hw_xfer(const uint8_t *hdr, uint32_t nhdr, const uint8_t *tx, uint32_t ntx, uint8_t *rx, uint32_t nrx);

#endif
