/* Host pico/time.h for card_emu.c: what mlr.c and device_mode.c use. Time
 * is the emulator's own clock (card_emu.c); it only moves while a take is
 * recorded, so a sample-manager session never times out. */
#ifndef EMU_PICO_TIME_H
#define EMU_PICO_TIME_H
#include <stdbool.h>
#include <stdint.h>
typedef uint64_t absolute_time_t;
uint32_t time_us_32(void);
uint64_t time_us_64(void);
static inline absolute_time_t get_absolute_time(void) { return time_us_64(); }
static inline int64_t absolute_time_diff_us(absolute_time_t a, absolute_time_t b) { return (int64_t)(b - a); }
static inline uint64_t to_us_since_boot(absolute_time_t t) { return t; }
static inline absolute_time_t make_timeout_time_ms(uint32_t ms) { return time_us_64() + (uint64_t)ms * 1000u; }
static inline bool time_reached(absolute_time_t t) { return time_us_64() >= t; }
#define at_the_end_of_time ((absolute_time_t)UINT64_MAX)
#endif
