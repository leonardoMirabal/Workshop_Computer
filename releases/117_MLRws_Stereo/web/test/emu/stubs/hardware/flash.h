/* Host hardware/flash.h for card_emu.c: the flash chip is a RAM array
 * (emu_flash, 16 MB, the largest card); XIP reads point into it. */
#ifndef EMU_HARDWARE_FLASH_H
#define EMU_HARDWARE_FLASH_H
#include <stddef.h>
#include <stdint.h>
#define FLASH_PAGE_SIZE   256u
#define FLASH_SECTOR_SIZE 4096u
#define FLASH_BLOCK_SIZE  65536u
#define EMU_FLASH_BYTES   (16u * 1024u * 1024u)
#define SIM_FLASH_BYTES   EMU_FLASH_BYTES
extern uint8_t emu_flash[EMU_FLASH_BYTES];
#define sim_flash emu_flash
#define XIP_BASE                 ((uintptr_t)emu_flash)
#define XIP_NOCACHE_NOALLOC_BASE ((uintptr_t)emu_flash)
void flash_range_erase(uint32_t off, size_t count);
void flash_range_program(uint32_t off, const uint8_t *data, size_t count);
void flash_do_cmd(const uint8_t *txbuf, uint8_t *rxbuf, size_t count);
#endif
