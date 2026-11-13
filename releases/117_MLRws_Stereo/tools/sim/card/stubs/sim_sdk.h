/* SDK calls main.cpp makes, as no-ops for the host card (tools/sim/card). */
#ifndef SIM_SDK_H
#define SIM_SDK_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "pico/platform.h"
#include "pico/time.h"
#include "hardware/sync.h"
#ifndef MLR_INPUT_LPF_HZ
#define MLR_INPUT_LPF_HZ 0u
#endif
#define TUD_OPT_RHPORT 0
#define VREG_VOLTAGE_1_20 0
typedef unsigned int uint;
static inline void __dsb(void) {}
static inline void __isb(void) {}
static inline void tight_loop_contents(void) {}
static inline void sleep_ms(uint32_t) {}
static inline void sleep_us(uint64_t) {}
static inline void busy_wait_us_32(uint32_t) {}
static inline void board_init(void) {}
static inline bool tusb_init(void) { return true; }
typedef enum { TUSB_ROLE_INVALID, TUSB_ROLE_DEVICE, TUSB_ROLE_HOST } tusb_role_t;
typedef enum { TUSB_SPEED_FULL } tusb_speed_t;
typedef struct { tusb_role_t role; tusb_speed_t speed; } tusb_rhport_init_t;
static inline bool tusb_rhport_init(int, const tusb_rhport_init_t *) { return true; }
static inline bool tud_init(int) { return true; }
static inline void tud_task(void) {}
static inline void tuh_task(void) {}
static inline uint32_t tud_cdc_n_available(int) { return 0; }
static inline bool tud_cdc_n_connected(int) { return false; }
static inline uint32_t tud_cdc_n_read(int, void *, uint32_t) { return 0; }
static inline void multicore_launch_core1(void (*)(void)) {}
static inline void multicore_lockout_victim_init(void) {}
static inline void vreg_set_voltage(int) {}
static inline bool set_sys_clock_khz(uint32_t, bool) { return true; }
static inline void reset_usb_boot(uint32_t, uint32_t) {}
static inline uint64_t time_us_64(void) { return time_us_32(); }
static inline uint get_core_num(void) { return 0; }
static inline void gpio_put(uint, bool) {}
static inline void adc_select_input(uint) {}
#ifdef __cplusplus
extern "C" uint16_t sim_boot_adc;
#else
extern uint16_t sim_boot_adc;
#endif
static inline uint16_t adc_read(void) { return sim_boot_adc; }  /* the switch at power-up (sim_card.c) */
/* the perf build's sampling profiler (rig EA-EC): never started here */
#define __scratch_x(name)
typedef struct { volatile uint32_t intr, inte, timerawl, alarm[4]; } sim_timer_hw_t;
static sim_timer_hw_t sim_timer_hw;
#define timer_hw (&sim_timer_hw)
#define TIMER_IRQ_0 0
#define USBCTRL_IRQ 5
static inline int hardware_alarm_claim_unused(bool) { return -1; }
static inline void irq_set_exclusive_handler(uint, void (*)(void)) {}
static inline void irq_set_priority(uint, uint8_t) {}
static inline void irq_set_enabled(uint, bool) {}
static inline void hw_set_bits(volatile uint32_t *a, uint32_t m) { *a |= m; }
#endif
