/*
 * Simulated erase-suspend driver (flash_sus.h) for the host builds of mlr.c
 * with MLR_ERASE_SUSPEND 1. Included once by sim.c and monkey.c, after
 * their flash model; the includer defines first:
 *   SUS_FAIL(kind, ...)   a broken rule (exit, or monkey's fail)
 *   SUS_CUT()             1: the power fails during this flash op
 *   SUS_TEAR(off, len)    leave [off, off + len) half erased (power cut)
 *   SUS_UNWIND()          after a cut: back to the op loop (longjmp)
 *   SUS_LAT               nonzero: the latency model is on
 *   SUS_BUSY(ns)          core 1 blocked that long
 *   SUS_AREA_LO, _HI      where an erase may go
 *   SUS_WROTE()           flash changed (monkey: check it again when idle)
 *
 * An erase takes the chip's time (sim_timing.h, drawn per erase). Each run(slice) lets it go
 * for slice_us (core 1 busy that long) or, with the latency model off, ends
 * it after 1..3 runs. While it is in flight the block reads as garbage, so
 * anything that reads it (or programs it) shows up in the model checks; the
 * original is kept, so a power cut leaves it torn like a cut plain erase.
 * Each run and finish counts as a flash op for the power cut. The SDK
 * erase/program of the includer must refuse to run while an erase is in
 * flight (sim_sus_st != FLASH_SUS_IDLE): mlr.c never does that, except a
 * page program in a suspend, through flash_sus_program_page (sim_sus_pds).
 */
#include "flash_sus.h"

#include "sim_timing.h"

static flash_sus_state_t sim_sus_st = FLASH_SUS_IDLE;
static int sim_sus_ready;
static uint32_t sim_sus_lo, sim_sus_hi;
static uint32_t sim_sus_off, sim_sus_len;
static uint32_t sim_sus_left_us;    /* chip time left (latency model) */
static int sim_sus_runs_left;       /* runs left (no latency model) */
static uint32_t sim_sus_rng = 12345;
static uint8_t sim_sus_orig[65536];
static flash_sus_stats_t sim_sus_stats;
long sim_sus_erases, sim_sus_slices;

static uint32_t sim_sus_rnd(void)
{
	sim_sus_rng ^= sim_sus_rng << 13; sim_sus_rng ^= sim_sus_rng >> 17; sim_sus_rng ^= sim_sus_rng << 5;
	return sim_sus_rng;
}

int flash_sus_init(uint32_t lo, uint32_t hi)
{
	if (sim_sus_ready && sim_sus_st != FLASH_SUS_IDLE) return FLASH_SUS_E_STATE;
	if (hi <= lo) return FLASH_SUS_E_RANGE;
	sim_sus_lo = lo;
	sim_sus_hi = hi;
	sim_sus_st = FLASH_SUS_IDLE;
	sim_sus_ready = 1;
	return FLASH_SUS_OK;
}

static void sim_sus_complete(void)
{
	memset(&sim_flash[sim_sus_off], 0xFF, sim_sus_len);
	SUS_WROTE();
	sim_sus_st = FLASH_SUS_IDLE;
	sim_sus_stats.done++;
}

/* The power fails with an erase in flight: the block torn from what it held. */
static void sim_sus_power_off(void)
{
	if (sim_sus_st != FLASH_SUS_IDLE) {
		memcpy(&sim_flash[sim_sus_off], sim_sus_orig, sim_sus_len);
		SUS_TEAR(sim_sus_off, sim_sus_len);
	}
	sim_sus_st = FLASH_SUS_IDLE;
	sim_sus_ready = 0;
	sim_sus_pds = 0;  /* (a cut in a program in the suspend) */
}

int flash_sus_erase_start(uint32_t offset, flash_sus_kind_t kind)
{
	if (!sim_sus_ready) return FLASH_SUS_E_INIT;
	if (sim_sus_st != FLASH_SUS_IDLE) return FLASH_SUS_E_STATE;
	if ((uint32_t)kind > 2u) return FLASH_SUS_E_RANGE;
	uint32_t len = kind == FLASH_SUS_64K ? 65536u : kind == FLASH_SUS_32K ? 32768u : 4096u;
	if ((offset & (len - 1u)) || offset < sim_sus_lo || offset + len > sim_sus_hi) return FLASH_SUS_E_RANGE;
	if (offset < SUS_AREA_LO || offset + len > SUS_AREA_HI)
		SUS_FAIL("flash-oob", "background erase %u +%u outside the slot area", offset, len);
	sim_sus_off = offset;
	sim_sus_len = len;
	memcpy(sim_sus_orig, &sim_flash[offset], len);
	for (uint32_t i = 0; i < len; i++) sim_flash[offset + i] = (uint8_t)sim_sus_rnd();
	SUS_WROTE();
	sim_sus_left_us = sim_t_erase_us(len);
	sim_sus_runs_left = 1 + (int)(sim_sus_rnd() % 3u);
	sim_sus_st = FLASH_SUS_RUNNING;
	sim_sus_stats.erases++;
	sim_sus_erases++;
	return FLASH_SUS_BUSY;
}

/* A run or finish: a flash op the power may fail in. */
static void sim_sus_cut_check(void)
{
	if (SUS_CUT()) {
		sim_sus_power_off();
		SUS_UNWIND();
	}
}

int flash_sus_run(uint32_t slice_us)
{
	if (sim_sus_st == FLASH_SUS_IDLE) return FLASH_SUS_E_STATE;
	sim_sus_cut_check();
	sim_sus_slices++;
	if (slice_us < FLASH_SUS_MIN_RUN_US) slice_us = FLASH_SUS_MIN_RUN_US;
	if (SUS_LAT) {
		uint32_t use = slice_us < sim_sus_left_us ? slice_us : sim_sus_left_us;
		sim_sus_left_us -= use;
		/* the slice, and (unless it ended) the suspend */
		SUS_BUSY((uint64_t)use * 1000u +
		         (sim_sus_left_us ? 1000ull * sim_t_range(SIM_SUS_LAT_MIN_US, SIM_SUS_LAT_MAX_US) : 0u));
		mlr_sim_flash_last_us = use;
		if (sim_sus_left_us == 0) {
			sim_sus_complete();
			return FLASH_SUS_DONE;
		}
	} else {
		mlr_sim_flash_last_us = 0;
		if (--sim_sus_runs_left <= 0) {
			sim_sus_complete();
			return FLASH_SUS_DONE;
		}
	}
	sim_sus_st = FLASH_SUS_SUSPENDED;
	sim_sus_stats.suspends++;
	return FLASH_SUS_PAUSED;
}

int flash_sus_finish(void)
{
	if (sim_sus_st == FLASH_SUS_IDLE) return FLASH_SUS_DONE;
	sim_sus_cut_check();
	if (SUS_LAT) SUS_BUSY((uint64_t)sim_sus_left_us * 1000u);
	sim_sus_complete();
	return FLASH_SUS_DONE;
}

int flash_sus_pause(void)
{
	if (sim_sus_st == FLASH_SUS_SUSPENDED) return FLASH_SUS_PAUSED;
	if (sim_sus_st != FLASH_SUS_RUNNING) return FLASH_SUS_E_STATE;
	sim_sus_st = FLASH_SUS_SUSPENDED;
	return FLASH_SUS_PAUSED;
}

int flash_sus_resume(void)
{
	if (sim_sus_st == FLASH_SUS_RUNNING) return FLASH_SUS_BUSY;
	if (sim_sus_st != FLASH_SUS_SUSPENDED) return FLASH_SUS_E_STATE;
	sim_sus_st = FLASH_SUS_RUNNING;
	return FLASH_SUS_BUSY;
}

int flash_sus_poll(void)
{
	if (sim_sus_st == FLASH_SUS_IDLE) return FLASH_SUS_DONE;
	return sim_sus_st == FLASH_SUS_SUSPENDED ? FLASH_SUS_PAUSED : FLASH_SUS_BUSY;
}

/* A page program in an erase suspend (mlr.c, an overdub pass's pages behind
 * the spare's erase), through the includer's flash_range_program (timing,
 * checks, power cut; sim_sus_pds lets it run with the erase in flight).
 * Outside a suspend mlr.c programs through the SDK. SIM_NO_PDS=1: a chip
 * that refuses write enable in a suspend (E_CHIP, the driver's answer). */
static int sim_sus_no_pds = -1;
int flash_sus_program_page(uint32_t offset, const uint8_t *data)
{
	if (sim_sus_no_pds < 0) sim_sus_no_pds = getenv("SIM_NO_PDS") != NULL;
	if (!sim_sus_ready) return FLASH_SUS_E_INIT;
	if ((offset & 255u) || offset < sim_sus_lo || offset + 256u > sim_sus_hi) return FLASH_SUS_E_RANGE;
	if (sim_sus_st != FLASH_SUS_SUSPENDED)
		SUS_FAIL("flash-sus", "flash_sus_program_page %u with no erase suspended (state %d)", offset, sim_sus_st);
	if (offset - sim_sus_off < sim_sus_len)
		SUS_FAIL("flash-sus", "program %u into the block being erased %u +%u", offset, sim_sus_off, sim_sus_len);
	if (sim_sus_no_pds) return FLASH_SUS_E_CHIP;
	sim_sus_pds = 1;
	flash_range_program(offset, data, 256u);
	sim_sus_pds = 0;
	return FLASH_SUS_OK;
}

flash_sus_state_t flash_sus_state(void) { return sim_sus_st; }

bool flash_sus_erasing(uint32_t offset)
{
	return sim_sus_st != FLASH_SUS_IDLE && offset - sim_sus_off < sim_sus_len;
}

const flash_sus_stats_t *flash_sus_get_stats(void) { return &sim_sus_stats; }

void flash_sus_reset_stats(void) { memset(&sim_sus_stats, 0, sizeof sim_sus_stats); }
