#ifndef SIM_PICO_TIME_H
#define SIM_PICO_TIME_H
#include <stdint.h>
typedef uint64_t absolute_time_t;
uint32_t time_us_32(void);
static inline absolute_time_t get_absolute_time(void) { return time_us_32(); }
static inline int64_t absolute_time_diff_us(absolute_time_t a, absolute_time_t b) { return (int64_t)(b - a); }
static inline uint64_t to_us_since_boot(absolute_time_t t) { return t; }
#endif
