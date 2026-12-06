#!/usr/bin/env python3
"""Where core 0's time goes: sampling profiler (perf build) under a load.

Usage: prof.py ELF [load] [batches] [--lines FUNC] [--core1] [--overdub]
  load: idle | 1x | 1xf | 32f (6 tracks 3/2, filter on) | 4xrf; default 32f
Prints the share of samples per function (all of core 0: ISR, worker, idle).
"""
import bisect
import os
import subprocess
import sys
from collections import Counter

from bench import clean
from rig import LPF, PLAY, connect

LOADS = {"idle": None, "1x": (3, 4), "1xf": (3, 1), "32f": (4, 1), "4xrf": (6 | 0x80, 1)}
NM = os.path.expanduser("~/dev/toolchains/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi/bin/arm-none-eabi-nm")


def symbols(elf):
    out = subprocess.run([NM, "-n", "-C", elf], capture_output=True, text=True).stdout
    syms = []
    for line in out.splitlines():
        p = line.split(None, 2)
        if len(p) == 3 and p[1] in "tTwW":
            a = int(p[0], 16)
            if 0x20000000 <= a < 0x20042000:
                syms.append((a, p[2]))
    return syms


def main():
    args = sys.argv[1:]
    lines_fn = None
    if "--lines" in args:
        i = args.index("--lines")
        lines_fn = args[i + 1]
        del args[i:i + 2]
    core = 1 if "--core1" in args else 0
    od = "--overdub" in args
    args = [a for a in args if a not in ("--core1", "--overdub")]
    elf = args[0]
    load = args[1] if len(args) > 1 else "32f"
    batches = int(args[2]) if len(args) > 2 else 10
    syms = symbols(elf)
    addrs = [a for a, _ in syms]
    c = connect(10)
    clean(c)
    if LOADS[load]:
        sp, lpf = LOADS[load]
        for t in range(6):
            c.cmd(LPF, t, lpf)
            c.cmd(PLAY, t, sp)
    if od:  # P4: overdub track 0 at 75 % while the others play
        from rig import OVERDUB, REC_START, STOP
        c.cmd(STOP, 0)
        c.cmd(OVERDUB, 0, 1 | (3 << 1))
        c.cmd(PLAY, 0, 3)
        c.cmd(REC_START, 0)
    c.idle(1.0)
    hits = Counter()
    pcs = Counter()
    total = 0
    for _ in range(batches):
        for v in c.profile(core=core):
            total += 1
            if v == 0xFFFF:
                hits["(flash / outside RAM)"] += 1
                continue
            pc = 0x20000000 + v * 4
            i = bisect.bisect_right(addrs, pc) - 1
            name = syms[i][1] if i >= 0 else "?"
            hits[name] += 1
            if lines_fn and name == lines_fn:
                pcs[pc] += 1
    if od:
        from rig import OVERDUB, REC_STOP
        c.cmd(REC_STOP, 0)
        c.idle(8)
        c.cmd(OVERDUB, 0, 0)
    clean(c)
    print(f"{total} samples, load {load}, core {core}")
    for name, n in hits.most_common(30):
        print(f"{100.0 * n / total:5.1f}%  {name[:90]}")
    if lines_fn and pcs:
        a2l = NM.replace("-nm", "-addr2line")
        keys = sorted(pcs)
        out = subprocess.run([a2l, "-e", elf] + [hex(k) for k in keys],
                             capture_output=True, text=True).stdout.split("\n")
        by_line = Counter()
        for k, ln in zip(keys, out):
            by_line[ln.split("/")[-1]] += pcs[k]
        print(f"\n{lines_fn}: by source line")
        for ln, n in by_line.most_common(40):
            print(f"{100.0 * n / total:5.1f}%  {ln}")


if __name__ == "__main__":
    main()
