#!/usr/bin/env python3
"""Background erase driver (flash_sus.c) on the card, over the rig (perf build,
rig message EF 10h / 11h, flashchar.c).

Usage: flashsus.py [--quick] [--erase-only | --overdub-only]

Rig messages (see flashchar.c):
  erase test   EF 10 <kind> <slice x50 us> <period x100 us> <reads per pause>
               one erase of a prefilled block in slices; between slices the
               erase is suspended, XIP is back on and core 1 reads 256 bytes
               of another block through XIP every period. reads bit 7: drive
               it with resume / poll / pause instead of flash_sus_run.
  overdub test EF 11 <kind> <slice x50 us> <rate KB/s> <erase units>
               pages arrive at the rate and are programmed in order, only
               while no erase is in progress; the next unit is erased ahead
               in slices; one XIP read per 1 ms tick.
0 in a field = default (kind 0/1/2 = 4/32/64 KB; slice 700 us; period 1 ms;
1 read; 96 KB/s; 256 KB of units).

The card writes only to the last 1 MB of a 16 MB chip and refuses otherwise.
Each test blocks the card's core 1 for up to a few seconds: playback is
stopped first, audio underruns during the test are expected.
"""
import argparse

from bench import stop_all
from rig import connect

STATUS = {0: "ok", 1: "REFUSED", 2: "bad arguments", 3: "TIMEOUT", 4: "DRIVER ERROR"}
RESULT = {0: "OK", 1: "DONE", 2: "PAUSED", 3: "BUSY", -1: "E_STATE", -2: "E_RANGE",
          -3: "E_INIT", -4: "E_CHIP", -5: "E_TIMEOUT"}
KINDS = {0: "4 KB", 1: "32 KB", 2: "64 KB"}
CALLS = ["start", "pause", "resume", "poll", "run", "finish", "program"]
GUARDS = ["program into the erasing block refused while suspended", "2nd erase refused while suspended",
          "firmware-area erase refused", "misaligned erase refused",
          "program from a flash buffer refused", "firmware-area program refused"]


def s32(v):
    return v - (1 << 32) if v & 0x80000000 else v


def ms(v):
    return f"{v / 1000:.1f} ms"


def short(w, label):
    """Errors before the test ran. True if w is a full reply."""
    if not w:
        print(f"{label}: no reply (perf build with EF 10h/11h flashed?)")
        return False
    if w[0] == 1 and len(w) >= 6:
        print(f"{label}: REFUSED by flash_sus_init: {RESULT.get(s32(w[1]), s32(w[1]))}; "
              f"SSI ctrlr0 {w[2]:08X} spi_ctrlr0 {w[3]:08X} baudr {w[4]} SR2 {w[5]:02X}h "
              f"(expect ctrlr0 & 0x7F0300 = 0x5F0300, spi_ctrlr0 A0002022, SR2 QE bit 1 set)")
        return False
    if len(w) <= 2:
        extra = f": {RESULT.get(s32(w[1]), s32(w[1]))}" if len(w) == 2 else ""
        print(f"{label}: {STATUS.get(w[0], w[0])}{extra}" + (" (chip not 16 MB?)" if w == [1] else ""))
        return False
    return True


def driver_stats(d):
    xoff, lat, sus, early, retries, tmo, err = d[:7]
    calls = d[7:14]
    print(f"    worst XIP-off (IRQ-off) window {xoff} us; suspend latency max {lat} us; "
          f"suspends {sus}, early finishes {early}, 75h retries {retries}, timeouts {tmo}, errors {err}")
    print("    worst per call: " + ", ".join(f"{n} {v} us" for n, v in zip(CALLS, calls) if v))
    return tmo == 0 and err == 0 and retries == 0


def guards_line(g, expect):
    missing = [GUARDS[i] for i in range(len(GUARDS)) if expect & (1 << i) and not g & (1 << i)]
    return "guards OK" if not missing else "GUARDS FAILED: " + "; ".join(missing)


def erase(c, kind, slice50, period100, reads):
    w = c.flashchar(0x10, kind, slice50, period100, reads, timeout=60)
    prim = " (resume/poll/pause)" if reads & 0x80 else ""
    label = (f"erase {KINDS[kind]:5s} slice {(slice50 or 14) * 50:4d} us, period "
             f"{(period100 or 10) * 100:5d} us, {(reads & 0x7F) or (0 if reads else 1)} read(s){prim}")
    if not short(w, label) or len(w) < 30:
        return False
    (st, _, slice_us, period_us, _, r, total, run, nsus, nreads, bad, rmax, gap, notff, rbad,
     guards) = w[:16]
    print(f"{label}: {STATUS.get(st, st)} ({RESULT.get(s32(r), s32(r))})")
    print(f"    erase {ms(total)} wall, {ms(run)} running, {nsus} suspends; "
          f"{nreads} XIP reads, {'all correct' if not bad else f'{bad} WRONG'}, "
          f"read max {rmax} us, longest gap between reads {gap} us")
    ok = driver_stats(w[16:30])
    problems = []
    if notff:
        problems.append(f"block NOT erased ({notff} bytes)")
    if rbad:
        problems.append(f"read block changed ({rbad} bytes)")
    if bad:
        problems.append("XIP reads wrong while suspended")
    g = guards_line(guards, 0x3F if nsus else 0x3C)
    # bit 6: a page program outside the erasing block went in while suspended
    # (the overdub's pass writer uses it; refused, mlr.c waits for the erase)
    pds = ("; program in a suspend: " + ("works" if guards & 0x40 else "REFUSED (overdub falls back)")
           if nsus else "")
    print(f"    {g}{pds}" + ("; !! " + "; ".join(problems) if problems else ""))
    return st == 0 and ok and not problems and g == "guards OK"


def overdub(c, kind, slice50, rate, units):
    w = c.flashchar(0x11, kind, slice50, rate, units, timeout=120)
    label = f"overdub {KINDS[kind]:5s} erase-ahead, slice {(slice50 or 14) * 50} us, {rate or 96} KB/s"
    if not short(w, label) or len(w) < 33:
        return False
    (st, _, _, rate_kbs, units, r, total, pages, backlog, erases, emax, eavg, blocked, nreads, bad,
     rmax, gap, prog_bad, guards) = w[:19]
    print(f"{label}, {units} units: {STATUS.get(st, st)} ({RESULT.get(s32(r), s32(r))})")
    print(f"    {pages} pages ({pages // 4} KB) in {ms(total)}; backlog max {backlog} pages "
          f"= {backlog * 256 / 1024:.1f} KB of RAM; programs blocked by erase {ms(blocked)}")
    print(f"    {erases} erases ahead, wall avg {ms(eavg)} max {ms(emax)}; {nreads} XIP reads, "
          f"{'all correct' if not bad else f'{bad} WRONG'}, read max {rmax} us, longest gap {gap} us")
    ok = driver_stats(w[19:33])
    problems = []
    if prog_bad:
        problems.append(f"programmed data WRONG ({prog_bad} bytes)")
    if guards >> 8:
        problems.append("erase still in progress at the end")
    g = guards_line(guards & 0xFF, 0x3F if erases else 0x3C)
    keep_up = pages * 256 / max(total, 1) * 1e6 / 1024
    print(f"    {g}; average throughput {keep_up:.0f} KB/s" +
          ("; !! " + "; ".join(problems) if problems else ""))
    return st == 0 and ok and not problems


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--erase-only", action="store_true")
    ap.add_argument("--overdub-only", action="store_true")
    a = ap.parse_args()
    c = connect(10)
    stop_all(c)
    ok = True
    if not a.overdub_only:
        print("== erase in slices, XIP reads of another block between slices")
        cases = [(2, 14, 10, 1),       # 64 KB, 700 us run per 1 ms
                 (2, 14, 10, 0x81)]    # same, resume / poll / pause
        if not a.quick:
            cases += [(2, 11, 10, 1),  # 550 us slice (min 512)
                      (2, 30, 20, 2),  # 1.5 ms run per 2 ms, 2 reads
                      (1, 14, 10, 1),  # 32 KB
                      (0, 14, 10, 1),  # 4 KB
                      (2, 40, 50, 4)]  # 2 ms run per 5 ms
        for k, s, p, r in cases:
            ok &= erase(c, k, s, p, r)
    if not a.erase_only:
        print("\n== overdub pattern: program pages at a fixed rate, erase ahead between")
        cases = [(2, 14, 96, 4)]       # 64 KB units, 256 KB at 96 KB/s
        if not a.quick:
            cases += [(1, 14, 96, 8),  # 32 KB units
                      (0, 14, 96, 32), # 4 KB units (erase rate below 96 KB/s?)
                      (2, 30, 96, 4),  # longer slices
                      (2, 14, 48, 2)]  # mono rate
        for k, s, rate, u in cases:
            ok &= overdub(c, k, s, rate, u)
    print("\nALL OK" if ok else "\nPROBLEMS (see !! lines)")


if __name__ == "__main__":
    main()
