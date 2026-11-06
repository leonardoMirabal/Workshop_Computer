/*
 * Flash timing of the card's chip for the host builds of mlr.c (sim.c,
 * monkey.c, sim_flash_sus.h), when their latency model is on. Measured on
 * the 16 MB card (W25Q128JV, flashchar.py and the first card test run):
 * a 4 KB erase 48-58 ms (the rig's E0 flash_erase_max_us: 56.8-58.4 ms),
 * 32 KB ~160 ms, 64 KB ~237 ms, a page program 0.45-0.8 ms, an erase
 * suspend 3-14 us. Each erase or program draws its time from the range.
 *
 * Core 1 also spends time reading flash through XIP: a ring refill (up to
 * half a ring, 9 KB, took 1.75 ms at most on the card: ~190 ns per byte at
 * worst, unpacking included; 150 here) and a blank check (uncached word
 * reads, ~60 ns per byte). The engine budgets 190 (REFILL_NS_PER_BYTE).
 * The second card run, with the background erase running (the XIP cache
 * starts cold after each slice), saw a refill take 2.8 ms: ~300 ns per
 * byte (SIM_READ_SLOW_NS_PER_BYTE; the recalls scenarios, MONKEY_READ_NS).
 * mlr.c reports those reads (MLR_SIM: mlr_sim_xip_read, mlr_sim_xip_scan);
 * the includer charges them to core 1.
 */
#ifndef SIM_TIMING_H
#define SIM_TIMING_H
#include <stdint.h>

#define SIM_E4_MIN_US      50000u
#define SIM_E4_MAX_US      58000u
#define SIM_E32_MIN_US    150000u
#define SIM_E32_MAX_US    175000u
#define SIM_E64_MIN_US    230000u
#define SIM_E64_MAX_US    245000u
#define SIM_PROG_MIN_US      450u
#define SIM_PROG_MAX_US      800u
#define SIM_SUS_LAT_MIN_US     3u
#define SIM_SUS_LAT_MAX_US    14u
#define SIM_READ_NS_PER_BYTE 150u  /* refill: XIP read through the cache, and unpacking */
#define SIM_READ_SLOW_NS_PER_BYTE 300u  /* refill, the second card run */
#define SIM_SCAN_NS_PER_BYTE  60u  /* blank check: uncached word reads */

static uint32_t sim_t_rng = 0x2545F491u;

static inline uint32_t sim_t_rnd(void)
{
	sim_t_rng ^= sim_t_rng << 13; sim_t_rng ^= sim_t_rng >> 17; sim_t_rng ^= sim_t_rng << 5;
	return sim_t_rng;
}

/* A time in [lo, hi] (us). */
static inline uint32_t sim_t_range(uint32_t lo, uint32_t hi)
{
	return lo + sim_t_rnd() % (hi - lo + 1u);
}

static inline uint32_t sim_t_erase_us(uint32_t bytes)
{
	if (bytes >= 65536u) return sim_t_range(SIM_E64_MIN_US, SIM_E64_MAX_US) * (bytes / 65536u);
	if (bytes >= 32768u) return sim_t_range(SIM_E32_MIN_US, SIM_E32_MAX_US) * (bytes / 32768u);
	uint32_t us = 0;
	for (uint32_t n = 0; n < bytes / 4096u; n++) us += sim_t_range(SIM_E4_MIN_US, SIM_E4_MAX_US);
	return us;
}

static inline uint32_t sim_t_prog_us(uint32_t bytes)
{
	uint32_t us = 0;
	for (uint32_t n = 0; n < bytes / 256u; n++) us += sim_t_range(SIM_PROG_MIN_US, SIM_PROG_MAX_US);
	return us;
}

#endif
