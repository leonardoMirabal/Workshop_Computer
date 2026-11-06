#!/usr/bin/env python3
"""CPU load scenarios for the sample-rate decision (plan-test-rig.md 6.5).

Usage: bench.py [--record] [--seconds N] [--only P1,P4]
  --record  first record 6 s of input into each of the 6 tracks (overwrites them)
Prints one line per scenario and writes runs/<time>/bench.json.
"""
import argparse
import json
import os
import time

from rig import (LPF, OVERDUB, PAN, PLAY, REC_START, REC_STOP, STOP, TOUCH,
                 connect)

# speed_shift + 3: 0 = 1/4, 1 = 1/2, 2 = 2/3, 3 = 1x, 4 = 3/2, 5 = 2x, 6 = 4x
REV = 0x80


def stop_all(c):
    for t in range(6):
        c.cmd(STOP, t)
    c.idle(0.5)


def record_all(c, seconds):
    c.cmd(OVERDUB, 0, 0)  # Replace mode
    for t in range(6):
        c.cmd(REC_START, t)
        c.idle(seconds)
        c.cmd(REC_STOP, t)
        c.idle(2.0)  # flush + header write


def mixed(c, tracks):
    plan = [(2, 0), (4, REV), (0, 0), (6, 0), (4, 0), (2, REV)]
    for t in tracks:
        s, r = plan[t]
        c.cmd(LPF, t, 1 + t % 3)
        c.cmd(PAN, t, 6 + (t % 3) - 1)
        c.cmd(PLAY, t, s | r)


def clean(c):
    for t in range(6):
        c.cmd(LPF, t, 4)
        c.cmd(PAN, t, 6)
    stop_all(c)


def scenarios(c, secs):
    def p0():
        c.idle(secs)

    def p1():
        for t in range(6):
            c.cmd(PLAY, t, 3)
        c.idle(secs)

    def p2():
        mixed(c, range(6))
        c.idle(secs)

    def p3():
        mixed(c, range(1, 6))
        c.cmd(OVERDUB, 0, 0)
        c.cmd(REC_START, 0)
        c.idle(min(secs, 20))
        c.cmd(REC_STOP, 0)
        c.idle(3)

    def p4(start_reset=False):
        for t in range(1, 6):
            c.cmd(PLAY, t, 6 | REV)
        if start_reset:  # leave the 5 simultaneous starts out of the counters
            c.idle(1.5)
            c.reset()
        c.cmd(OVERDUB, 0, 1 | (3 << 1))
        c.cmd(PLAY, 0, 3)
        c.cmd(REC_START, 0)
        c.idle(secs)
        c.cmd(REC_STOP, 0)
        c.idle(8)
        c.cmd(OVERDUB, 0, 0)

    def p6():  # the 6 starts only, repeated
        for _ in range(int(secs / 3)):
            for t in range(6):
                c.cmd(PLAY, t, 6 | REV)
            c.idle(2.0)
            stop_all(c)

    def p5():
        mixed(c, range(6))
        c.tap(1, 0)  # CUT page
        end, n = time.time() + secs, 0
        while time.time() < end:
            c.tap(n % 16, 1 + n % 6, 0.02)
            n += 1
            if n % 80 == 0:
                c.cmd(TOUCH)  # settings change -> scene save within 4 s
            c.idle(0.03)
        c.tap(0, 0)  # back to REC page

    def cuts(save_every, period=0.03, one_track=None):
        def run():
            mixed(c, range(6))
            c.tap(1, 0)  # CUT page
            end, n = time.time() + secs, 0
            while time.time() < end:
                row = 1 + (one_track if one_track is not None else n % 6)
                c.tap(n % 16, row, 0.02)
                n += 1
                if save_every and n % save_every == 0:
                    c.cmd(TOUCH)
                c.idle(period)
            c.tap(0, 0)
        return run

    def p5s():  # scene saves only: settings change every 2.4 s
        mixed(c, range(6))
        end = time.time() + secs
        while time.time() < end:
            c.cmd(TOUCH)
            c.idle(2.4)

    return {"P5a cuts only": cuts(0), "P5b saves only": p5s,
            "P5c cuts 1 track": cuts(0, one_track=0), "P5d cuts every 200 ms": cuts(0, 0.2),
            "P0 idle": p0, "P1 6x 1x": p1, "P2 6x mixed+filter+pan": p2,
            "P3 P2 + record": p3, "P4 overdub + 5x 4x rev": p4,
            "P4b P4 after the starts": lambda: p4(True),
            "P6 start 6x 4x rev at once": p6,
            "P5 P2 + cuts + saves": p5}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--seconds", type=float, default=30)
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    c = connect()
    if a.record:
        print("recording 6 tracks...")
        record_all(c, 6.0)
    out = {}
    for name, fn in scenarios(c, a.seconds).items():
        if a.only and name.split()[0] not in a.only.split(","):
            continue
        clean(c)
        c.reset()
        c.idle(0.3)
        fn()
        k, h, y, c1 = c.counters(), c.hist(), c.cycles(), c.core1()
        ur = c.request([0xED], 0xED)
        if ur and ur[0]:
            print(f"   first underrun at {ur[0] - 1} ms; core 1 idle/erase/program/seek/refill {ur[1:6]}; od idle/wait/active/finish {ur[6:10]}")
        clean(c)
        out[name] = {"counters": k, "hist": h, "cycles": y}
        under = sum(k[f"underruns_t{t}"] for t in range(6))
        # 99.9th percentile from the 2 us histogram
        total, acc, p999 = sum(h), 0, 0
        for i, v in enumerate(h):
            acc += v
            if acc >= total * 0.999:
                p999 = 2 * i + 2
                break
        print(f"{name:26s} max {k['max_us']:3d} us  p99.9 <{p999:3d} us  "
              f"overruns {k['overruns']}  underruns {under}  "
              f"page_ring_max {k['page_ring_max']}  od_ring_max {k['od_ring_max']}  "
              f"erase_max {k['flash_erase_max_us']} us  "
              f"load {(y['isr_avg'] + y['work_avg']) / 192:4.1f} us  dac underruns {y['defer_underruns']}  "
              f"per track {[k[f'underruns_t{t}'] for t in range(6)]} with seek pending {c1['seek_underruns']}")
    d = os.path.join(os.path.dirname(__file__), "runs", time.strftime("%Y%m%d-%H%M%S"))
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "bench.json"), "w") as f:
        json.dump(out, f, indent=1)
    print("saved", d)


if __name__ == "__main__":
    main()
