#!/usr/bin/env python3
"""Flash chip characterization over the rig (perf build, rig message EF).

Usage: flashchar.py [--info] [--quick] [--runs N]
  --info   only read the JEDEC ID, status registers and SFDP (no writes)
  --quick  fewer runs and suspend cases

Prints the chip ID, its SFDP data (sizes, erase opcodes, typical / max times,
suspend support), then measured times: 4 / 32 / 64 KB erase, 256-byte page
program, and erase suspend / resume. The card writes only to the last 1 MB
of the chip and refuses unless the chip reports 16 MB. Each test blocks the
card's core 1 for up to a few seconds: playback is stopped first, audio
underruns during the test are expected.
"""
import argparse
import struct

from bench import stop_all
from rig import connect

MAKERS = {0xEF: "Winbond", 0xC8: "GigaDevice", 0xC2: "Macronix", 0x9D: "ISSI",
          0x20: "XMC / Micron", 0x0B: "XTX", 0x68: "Boya", 0x85: "Puya",
          0x5E: "Zbit", 0x1C: "Eon", 0xA1: "Fudan", 0x01: "Spansion / Infineon",
          0xBF: "SST / Microchip", 0x1F: "Adesto", 0xE0: "Paragon", 0x25: "Zetta"}
STATUS = {0: "ok", 1: "REFUSED (chip not 16 MB)", 2: "bad arguments", 3: "TIMEOUT"}
KINDS = {0: "4 KB", 1: "32 KB", 2: "64 KB"}
NONE = 0xFFFFFFFF


def bits(v, hi, lo):
    return (v >> lo) & ((1 << (hi - lo + 1)) - 1)


def decode_bfpt(d):
    """JESD216B basic flash parameter table: list of text lines."""
    out = []
    if len(d) < 2:
        return ["  (BFPT too short)"]
    dens = d[1]
    mbit = (2 ** (dens & 0x7FFFFFFF) if dens & 0x80000000 else dens + 1) / (1 << 20)
    out.append(f"  density {mbit:.0f} Mbit = {mbit / 8:.0f} MB")
    out.append(f"  4 KB erase opcode {bits(d[0], 15, 8):02X}h (sizes field {bits(d[0], 1, 0)}: 1 = 4 KB supported)")
    types = []
    if len(d) >= 9:
        for w, sh in ((d[7], 0), (d[7], 16), (d[8], 0), (d[8], 16)):
            n, op = bits(w, sh + 7, sh), bits(w, sh + 15, sh + 8)
            types.append((1 << n if n else 0, op))
        out.append("  erase types: " + ", ".join(
            f"{sz // 1024} KB {op:02X}h" for sz, op in types if sz))
    if len(d) >= 11:
        w = d[9]
        mult = 2 * (bits(w, 3, 0) + 1)
        unit = [1, 16, 128, 1000]
        for i, (lo, (sz, _)) in enumerate(zip((4, 11, 18, 25), types)):
            if not sz:
                continue
            typ = (bits(w, lo + 4, lo) + 1) * unit[bits(w, lo + 6, lo + 5)]
            out.append(f"  erase {sz // 1024} KB: typ {typ} ms, max {typ * mult} ms")
        w = d[10]
        pmult = 2 * (bits(w, 3, 0) + 1)
        ptyp = (bits(w, 12, 8) + 1) * (64 if bits(w, 13, 13) else 8)
        cunit = [16, 256, 4000, 64000][bits(w, 30, 29)]
        out.append(f"  page {1 << bits(w, 7, 4)} B program: typ {ptyp} us, max {ptyp * pmult} us; "
                   f"chip erase typ {(bits(w, 28, 24) + 1) * cunit / 1000:.1f} s")
    if len(d) >= 13:
        w = d[11]
        if bits(w, 31, 31):
            out.append("  suspend/resume: NOT supported (SFDP)")
        else:
            lunit = [0.128, 1, 8, 64][bits(w, 30, 29)]
            lat = (bits(w, 28, 24) + 1) * lunit
            gap = (bits(w, 23, 20) + 1) * 64
            out.append(f"  suspend/resume supported: erase suspend latency max {lat:g} us, "
                       f"erase resume-to-suspend min {gap} us")
            o = d[12]
            out.append(f"  opcodes: erase suspend {bits(o, 31, 24):02X}h, resume {bits(o, 23, 16):02X}h, "
                       f"program suspend {bits(o, 15, 8):02X}h, resume {bits(o, 7, 0):02X}h")
    return out


def info(c):
    w = c.flashchar(0)
    if not w:
        raise SystemExit("no reply (perf build with rig EF flashed?)")
    status, jedec, flags, sr = w[:4]
    mfr, typ, cap = jedec >> 16, (jedec >> 8) & 0xFF, jedec & 0xFF
    print(f"JEDEC ID {mfr:02X} {typ:02X} {cap:02X}: {MAKERS.get(mfr, 'unknown maker')}, "
          f"capacity code {cap:02X}h = {(1 << cap) // (1 << 20) if 16 <= cap < 32 else '?'} MB")
    print(f"status registers: SR1 {sr & 0xFF:02X}h  SR2 {(sr >> 8) & 0xFF:02X}h  SR3 {(sr >> 16) & 0xFF:02X}h "
          f"(SR2 bit 1 QE, bit 7 SUS; SR1 bits 2-6 block protect)")
    print(f"checks: JEDEC 16 MB {'yes' if flags & 1 else 'NO'}, SFDP {'present' if flags & 2 else 'absent'}"
          + (f", SFDP 16 MB {'yes' if flags & 4 else 'NO'}" if flags & 2 else "")
          + f", address aliasing {'FOUND' if flags & 8 else 'none'} -> writes {STATUS[status]}")
    if flags & 2:
        hdr = struct.pack("<4I", *w[4:8])
        print(f"SFDP rev {hdr[5]}.{hdr[4]}, {hdr[6] + 1} parameter header(s); "
              f"BFPT rev {hdr[10]}.{hdr[9]}, {hdr[11]} dwords")
        for line in decode_bfpt(w[8:]):
            print(line)
        print("  raw BFPT: " + " ".join(f"{v:08X}" for v in w[8:]))
    return status == 0


def us(v):
    return f"{v / 1000:8.2f} ms" if v >= 10000 else f"{v:6d} us"


def timing(name, w):
    if not w or w[0] != 0:
        print(f"{name:16s} {STATUS.get(w[0], w[0]) if w else 'no reply'}")
        return
    _, n, mn, avg, mx, bad, ovh = w[:7]
    print(f"{name:16s} n={n:3d}  min {us(mn)}  avg {us(avg)}  max {us(mx)}  "
          f"XIP off/on overhead max {ovh} us  {'verify OK' if bad == 0 else f'VERIFY FAILED ({bad} bytes)'}")


def suspend(c, kind, nsus, gap_100us, hold_20us):
    w = c.flashchar(3, kind, nsus, gap_100us, hold_20us, timeout=60)
    label = (f"{KINDS[kind]:5s} {nsus:3d} susp every {gap_100us * 100:5d} us, hold {hold_20us * 20:4d} us")
    if not w or len(w) < 18:
        print(f"{label}: {STATUS.get(w[0], w[0]) if w else 'no reply'}")
        return
    (st, _, _, done, early, total, susp, lmin, lavg, lmax, susbits, rok, rmax, sr2, notff,
     readbad, tmo, idle_ok) = w[:18]
    print(f"{label}: total {us(total)} (suspended {us(susp)}, erasing {us(total - susp)}), "
          f"{done} suspends" + (f", erase done before suspend #{early + 1}" if early != NONE else ""))
    if done:
        print(f"{'':44s}  latency min/avg/max {lmin}/{lavg}/{lmax} us, SUS bit seen {susbits}/{done}, "
              f"reads OK {rok}/{done} (256 B read {rmax} us)")
    problems = []
    if st:
        problems.append(STATUS.get(st, st) + (" - BUSY did not clear after 75h: no suspend?" if tmo else ""))
    if not idle_ok or readbad:
        problems.append("control read failed")
    if notff:
        problems.append(f"block NOT fully erased ({notff} bytes)")
    if sr2 & 0x80:
        problems.append("still suspended at the end")
    if problems:
        print(f"{'':44s}  !! " + "; ".join(problems))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--info", action="store_true")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--runs", type=int, default=0)
    a = ap.parse_args()
    c = connect(10)
    print("== chip")
    ok = info(c)
    if a.info or not ok:
        return
    stop_all(c)
    runs = a.runs or (3 if a.quick else 8)
    print("\n== erase / program times (each erase on a prefilled block)")
    timing("erase 4 KB 20h", c.flashchar(1, 0, min(runs, 16), timeout=60))
    timing("erase 32 KB 52h", c.flashchar(1, 1, min(runs, 16), timeout=60))
    timing("erase 64 KB D8h", c.flashchar(1, 2, min(runs, 8), timeout=90))
    timing("program 256 B", c.flashchar(2, 16 if a.quick else 64, timeout=60))
    print("\n== erase suspend (75h / 7Ah, SR2 bit 7) while reading another block with 03h")
    cases = [(0, 0, 10, 0),      # control: raw 4 KB erase, no suspend
             (0, 1, 10, 0),      # one suspend 1 ms in
             (0, 255, 10, 10),   # every 1 ms, 200 us suspended
             (2, 0, 10, 0),      # control: raw 64 KB erase
             (2, 255, 20, 25)]   # every 2 ms, 500 us suspended
    if not a.quick:
        cases += [(0, 255, 5, 25),    # every 0.5 ms, 500 us suspended
                  (1, 255, 20, 25),   # 32 KB, every 2 ms
                  (2, 255, 10, 10),   # every 1 ms, 200 us
                  (2, 255, 50, 50)]   # every 5 ms, 1 ms
    for k, n, g, h in cases:
        suspend(c, k, n, g, h)


if __name__ == "__main__":
    main()
