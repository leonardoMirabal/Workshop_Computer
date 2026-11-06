/* Host build of mlr.c: the flash chip is a RAM array (sim.c). */
#ifndef SIM_HARDWARE_FLASH_H
#define SIM_HARDWARE_FLASH_H
#include <stdint.h>
#include <stddef.h>
#define FLASH_PAGE_SIZE   256u
#define FLASH_SECTOR_SIZE 4096u
#ifndef MLR_FLASH_BYTES
#define MLR_FLASH_BYTES   (2u * 1024u * 1024u)
#endif
#define SIM_FLASH_BYTES   (MLR_FLASH_BYTES)
extern uint8_t sim_flash[SIM_FLASH_BYTES];
#define XIP_BASE                 ((uintptr_t)sim_flash)
#define XIP_NOCACHE_NOALLOC_BASE ((uintptr_t)sim_flash)
void flash_range_erase(uint32_t off, size_t count);
void flash_range_program(uint32_t off, const uint8_t *data, size_t count);
#endif
