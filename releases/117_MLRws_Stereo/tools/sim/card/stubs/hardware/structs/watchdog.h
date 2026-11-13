#pragma once
/* the host card has no watchdog: scratch registers that start cleared */
#include <stdint.h>
typedef struct { uint32_t scratch[8]; } sim_watchdog_hw_t;
static sim_watchdog_hw_t sim_watchdog_hw_;
#define watchdog_hw (&sim_watchdog_hw_)
