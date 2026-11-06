#!/usr/bin/env python3
"""Core-0 cycle profile under fixed loads (perf build). Prints us per sample."""
import sys
from rig import connect, LPF, PLAY
from bench import clean

LOADS = [("idle", None, None), ("6x 1x filter open", 3, 4), ("6x 1x filter on", 3, 1),
         ("6x 3/2 filter open", 4, 4), ("6x 3/2 filter on", 4, 1), ("6x 4x rev filter on", 6 | 0x80, 1)]


def main(secs=12):
    c = connect(10)
    for name, sp, lpf in LOADS:
        clean(c); c.reset(); c.idle(0.3)
        if sp is not None:
            for t in range(6):
                c.cmd(LPF, t, lpf); c.cmd(PLAY, t, sp)
        c.idle(secs)
        y = c.cycles(); k = c.counters(); c1 = c.core1(); clean(c)
        us = lambda v: v / 192
        load = us(y['isr_avg'] + y['work_avg'])  # CV PWM interrupt runs on core 1
        print(f"{name:22s} ISR max {us(y['isr_max']):5.1f} avg {us(y['isr_avg']):5.1f} | "
              f"work max {us(y['work_max']):5.1f} avg {us(y['work_avg']):5.1f} | pwm(core1) {us(y['pwm_avg']):4.1f} | load {load:5.1f} | "
              f"mix avg {us(y['mix_avg']):5.1f} filt avg {us(y['filt_avg']):4.1f} | "
              f"dac underruns {y['defer_underruns']} min level {y['defer_min_level']} | "
              f"ring underruns {sum(k[f'underruns_t{t}'] for t in range(6))} | "
              f"core1 io {c1['io_pct']:4.1f}% max {c1['io_max_us']} us")


if __name__ == "__main__":
    main(float(sys.argv[1]) if len(sys.argv) > 1 else 12)
