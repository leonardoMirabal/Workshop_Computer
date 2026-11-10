/* Background flash erase with erase suspend / resume (W25Q-style 75h / 7Ah).
 *
 * A 64 KB erase takes ~240 ms and the chip can't be read while it runs. This
 * driver lets an erase run in short slices: between slices the erase is
 * suspended and XIP is back on, so core 1 can read flash (track refills) and
 * take interrupts. Core 1 only; core 0 never touches flash.
 *
 * States and what is true in each:
 *   IDLE       no erase; chip idle; XIP on; interrupts as the caller had them.
 *   RUNNING    erase running; XIP OFF; core-1 interrupts OFF. Only RAM code may
 *              run (no flash reads, no TinyUSB) until pause / poll -> DONE /
 *              run / finish. Keep this short: it is the read stall.
 *   SUSPENDED  erase suspended (SR2 SUS = 1); XIP on; interrupts restored.
 *              Flash outside the erasing block can be read, and programmed a
 *              page at a time (program_page). The block being erased reads
 *              as garbage until DONE. No erase may be issued, nor a program
 *              into that block (refused here).
 *
 *   IDLE      --erase_start-->  RUNNING
 *   RUNNING   --pause-->        SUSPENDED, or IDLE (DONE) if it finished
 *   RUNNING   --poll-->         RUNNING, or IDLE (DONE)
 *   SUSPENDED --resume-->       RUNNING
 *   RUNNING / SUSPENDED --run(slice)--> SUSPENDED or IDLE (DONE)
 *   any       --finish-->       IDLE (blocks until the erase is done)
 *
 * Every XIP-off window holds core-1 interrupts off and lasts: erase_start /
 * resume until the next pause / poll -> DONE (the slice the caller lets the
 * erase run, at least FLASH_SUS_MIN_RUN_US), plus the suspend latency (the
 * chip: <= ~20 us) and the XIP re-entry (a few us). program_page holds XIP off
 * for one page program (typ 0.4 ms, max 3 ms on W25Q128JV).
 *
 * XIP is re-entered with the boot2 register settings captured at init, but
 * without boot2's status-register check: boot2 (w25q080) rewrites SR2 when it
 * isn't exactly 0x02, which it isn't while suspended (SUS = 0x80), and Write
 * Status is not allowed during a suspend.
 */
#ifndef FLASH_SUS_H
#define FLASH_SUS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { FLASH_SUS_4K = 0, FLASH_SUS_32K = 1, FLASH_SUS_64K = 2 } flash_sus_kind_t;

typedef enum { FLASH_SUS_IDLE = 0, FLASH_SUS_RUNNING = 1, FLASH_SUS_SUSPENDED = 2 } flash_sus_state_t;

/* Results: >= 0 what happened, < 0 refused or failed. */
enum {
	FLASH_SUS_OK = 0,        /* done (program_page, init) */
	FLASH_SUS_DONE = 1,      /* erase finished: IDLE, XIP on */
	FLASH_SUS_PAUSED = 2,    /* erase suspended: SUSPENDED, XIP on */
	FLASH_SUS_BUSY = 3,      /* erase running: RUNNING, XIP off, IRQs off */
	FLASH_SUS_E_STATE = -1,  /* not allowed in this state (nothing done) */
	FLASH_SUS_E_RANGE = -2,  /* offset outside the allowed window or misaligned */
	FLASH_SUS_E_INIT = -3,   /* flash_sus_init not called or it failed */
	FLASH_SUS_E_CHIP = -4,   /* chip didn't do what was asked (see stats) */
	FLASH_SUS_E_TIMEOUT = -5 /* chip still busy after its datasheet max time */
};

/* Erase must run at least this long after a start / resume before the next
 * suspend (SFDP: erase resume-to-suspend minimum 512 us). pause() waits for
 * it; run() uses it as the minimum slice. */
#define FLASH_SUS_MIN_RUN_US 512u

typedef struct {
	uint32_t erases;          /* erase_start accepted */
	uint32_t done;            /* erases finished */
	uint32_t suspends;        /* suspends taken (SUS seen) */
	uint32_t early_done;      /* pause found the erase already finished */
	uint32_t suspend_retries; /* 75h sent again: BUSY didn't clear in time */
	uint32_t timeouts;
	uint32_t errors;          /* E_CHIP results */
	uint32_t xip_off_max_us;  /* longest XIP-off (= IRQ-off) window */
	uint32_t suspend_lat_max_us; /* 75h to BUSY clear */
	uint32_t call_max_us[7];  /* per call: start, pause, resume, poll, run, finish, program */
	uint32_t last_erase_us;   /* last erase: start to done, wall */
	uint32_t last_run_us;     /* last erase: time not suspended */
	uint32_t last_suspends;   /* last erase: suspends */
	uint32_t init_snapshot[4];/* SSI ctrlr0, spi_ctrlr0, baudr, SR2 at init (diagnostics) */
} flash_sus_stats_t;

enum { FLASH_SUS_CALL_START, FLASH_SUS_CALL_PAUSE, FLASH_SUS_CALL_RESUME, FLASH_SUS_CALL_POLL,
       FLASH_SUS_CALL_RUN, FLASH_SUS_CALL_FINISH, FLASH_SUS_CALL_PROGRAM };

/* Call with XIP on (normal boot2 settings) and the chip idle, from core 1.
 * Writes are allowed only in [lo, hi), never below the firmware (lo is raised
 * to MLR_FIRMWARE_RESERVE and the end of the binary). If the chip was left
 * suspended (e.g. a reset mid-erase), resumes it and waits for it to finish.
 * Refuses (E_INIT) unless the SSI is in the w25q080 boot2 XIP setup and SR2
 * has QE set. Allowed again only in IDLE. */
int flash_sus_init(uint32_t lo, uint32_t hi);

/* IDLE -> RUNNING: write enable + erase command (20h / 52h / D8h) at an
 * offset aligned to the erase size. Returns BUSY with XIP and IRQs off. */
int flash_sus_erase_start(uint32_t offset, flash_sus_kind_t kind);

/* RUNNING -> SUSPENDED (PAUSED) or IDLE (DONE). Waits until the erase has run
 * FLASH_SUS_MIN_RUN_US since start / resume, then suspends. If the chip
 * doesn't suspend, or the erase has run longer than its datasheet maximum,
 * waits for it to finish instead (never leaves it suspended). */
int flash_sus_pause(void);

/* SUSPENDED -> RUNNING: XIP off, IRQs off, 7Ah. Returns BUSY. */
int flash_sus_resume(void);

/* RUNNING: BUSY, or DONE (IDLE, XIP on, IRQs restored). Other states:
 * SUSPENDED -> PAUSED, IDLE -> DONE. */
int flash_sus_poll(void);

/* Resume if suspended, let the erase run slice_us (>= FLASH_SUS_MIN_RUN_US,
 * counted from the resume, or from erase_start if RUNNING), then pause.
 * Returns PAUSED or DONE; the XIP-off window is ~slice_us. */
int flash_sus_run(uint32_t slice_us);

/* Any state -> IDLE: resume and wait for the erase (up to its datasheet max,
 * so up to 2 s with XIP and IRQs off). For shutdown or before other flash
 * writes. */
int flash_sus_finish(void);

/* IDLE or SUSPENDED: program one 256-byte page (02h), with XIP off for the
 * program (typ 0.4 ms). Refused (E_STATE) while an erase is running, or into
 * the block a suspended erase is erasing. In a suspend the erase stays
 * suspended (W25Q128JV: Page Program is allowed during an erase suspend).
 * E_CHIP if the chip reports busy, or its suspend bit not as the state
 * says, or refuses write enable, or resumed the erase on its own (then
 * waited out: IDLE). A chip that ignores the program returns OK with the
 * page unchanged: the caller reads it back. */
int flash_sus_program_page(uint32_t offset, const uint8_t *data);

flash_sus_state_t flash_sus_state(void);
bool flash_sus_erasing(uint32_t offset);  /* offset in the block being erased */
const flash_sus_stats_t *flash_sus_get_stats(void);
void flash_sus_reset_stats(void);

#ifdef __cplusplus
}
#endif

#endif
