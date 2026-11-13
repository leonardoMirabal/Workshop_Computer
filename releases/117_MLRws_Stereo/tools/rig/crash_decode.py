"""Decode the crash report MLR_CRASH_REPORT builds play on Out 2 after a
reboot (main.cpp crash_report_out): an 8-bit 640 Hz marker, then the 4 watchdog
scratch words (32 bits each, LSB first, 1000 Hz = 0, 1600 Hz = 1), 50 ms a
bit. Input: a capture of card Out 2 (.npy, 48 kHz, mono), and optionally the
firmware's .elf to name the address.

    python3 crash_decode.py capture.npy [MLRws.elf]
"""
import subprocess
import sys

import numpy as np

FS = 48000
W = 480                  # 10 ms windows, 5 per bit
KINDS = {1: "panic", 2: "hard fault", 3: "flash chip never finished"}
MAGIC = 0x4D4C4300


def symbols(elf):
    """(address, name) of the functions in elf, sorted."""
    import os
    import shutil
    tool = shutil.which("arm-none-eabi-nm") or os.path.expanduser(
        "~/dev/toolchains/arm-gnu-toolchain-14.2.rel1-darwin-arm64-arm-none-eabi/bin/arm-none-eabi-nm")
    nm = subprocess.run([tool, "-n", elf], capture_output=True, text=True).stdout
    out = []
    for line in nm.splitlines():
        p = line.split()
        if len(p) == 3 and p[1] in "tTwW":
            out.append((int(p[0], 16), p[2]))
    return out


def name(addr, syms):
    best = None
    for a, n in syms:
        if a <= addr:
            best = (a, n)
        else:
            break
    return f"{best[1]}+0x{addr - best[0]:x}" if best else "?"


def frames(x):
    n = np.arange(W)
    basis = {f: np.exp(-2j * np.pi * f * n / FS) for f in (640, 1000, 1600)}
    sym = []
    for i in range(0, len(x) - W, W):
        seg = x[i:i + W]
        e = [abs(np.dot(seg, basis[f])) for f in (640, 1000, 1600)]
        sym.append(int(np.argmax(e)) if max(e) > 20 else -1)
    sym = np.array(sym)
    i = 0
    while i < len(sym) - 700:
        if sym[i] == 0:
            j = i
            while j < len(sym) and sym[j] == 0:
                j += 1
            if j - i >= 30:
                bits = []
                for k in range(128):
                    c = sym[j + k * 5 + 1:j + k * 5 + 4]
                    bits.append(1 if np.sum(c == 2) > np.sum(c == 1) else 0)
                yield i * W / FS, [sum(bits[w * 32 + b] << b for b in range(32)) for w in range(4)]
                i = j + 640
                continue
            i = j
        else:
            i += 1


def main():
    x = np.load(sys.argv[1]).astype(np.float64)
    if x.ndim > 1:
        x = x[:, 0]
    syms = symbols(sys.argv[2]) if len(sys.argv) > 2 else []
    found = False
    for t, w in frames(x):
        found = True
        ok = (w[0] & 0xFFFFFF00) == MAGIC
        kind = KINDS.get(w[0] & 0xFF, "?")
        print(f"{t:7.1f}s  {'ok ' if ok else 'BAD'} {kind}: "
              f"[0]={w[0]:08x} [1]={w[1]:08x} core {w[2]} [3]={w[3]:08x}")
        if ok and syms and (w[0] & 0xFF) == 2:
            print(f"          PC {name(w[1], syms)}  LR {name(w[3], syms)}")
        if ok and (w[0] & 0xFF) == 1:
            print(f"          panic message at 0x{w[1]:08x}; USB INTS 0x{w[3]:08x}")
    if not found:
        print("no crash report in the capture")


if __name__ == "__main__":
    main()
