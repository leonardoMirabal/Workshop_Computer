/* Host stand-in for TinyUSB's CDC device API (card_emu.c): the sample
 * manager's serial port is the emulator's stdin/stdout. */
#ifndef EMU_TUSB_H
#define EMU_TUSB_H
#include <stdbool.h>
#include <stdint.h>
bool     tud_cdc_n_connected(uint8_t itf);
uint32_t tud_cdc_n_available(uint8_t itf);
uint32_t tud_cdc_n_read(uint8_t itf, void *buf, uint32_t n);
uint32_t tud_cdc_n_write(uint8_t itf, const void *buf, uint32_t n);
uint32_t tud_cdc_n_write_available(uint8_t itf);
uint32_t tud_cdc_n_write_flush(uint8_t itf);
void     tud_task(void);
#endif
