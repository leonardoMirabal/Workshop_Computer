#!/usr/bin/env python3
"""Clicks at loop wraps and cuts (sim scenario `wraps`).

Usage: wraps.py [sim binary] [scenario] [-v]   (default ./sim wraps; exit 1
on a click; scenarios wraps, wrapslate, wrapsfade, seamcuts)

Records a 1 kHz tone (a whole number of cycles over the take) on track 1
and lets sim.c's `wraps` scenario loop it at every speed, both directions
(two-column and one-column loops, the whole take), then cut it every 2500
frames. For a pure tone of angular frequency w, x[n+1] + x[n-1] -
2 cos(w) x[n] is zero; the designed crossfades (128 frames) and the 6-bit
ADPCM leave a few percent of the amplitude in it, a skipped or repeated
frame or a pitch jump 10-50 %."""
import os, subprocess, sys, tempfile
import numpy as np

RATE = int(os.environ.get("RATE", "24000"))
LIMIT = float(os.environ.get("WRAPS_LIMIT", "0.06"))
args = [a for a in sys.argv[1:] if not a.startswith("-")]
binp = args[0] if args else os.path.join(os.path.dirname(os.path.abspath(__file__)), "sim")
scen = args[1] if len(args) > 1 else "wraps"
d = tempfile.mkdtemp()
fi, fo = os.path.join(d, "in.raw"), os.path.join(d, "out.raw")
t = np.arange(int(RATE * 1.3)) / RATE
# 1 ms fades at both ends (the take still joins up at its seam): the 6-bit ADPCM encoder starts at its smallest step, so a
# tone at full slope from sample 0 is stored with a few frames of attack
# (0, 11, 68, 323, 1394 ...), which an old place crossing the take's start
# during a cut's crossfade plays as a click (content, not the engine).
(0.5 * np.sin(2 * np.pi * 1000 * t) * np.minimum(1.0, np.minimum(t, t[-1] - t) / 0.001) * 32767).astype("<i2").tofile(fi)
r = subprocess.run([binp, scen, fi, fo], capture_output=True, text=True)
if r.returncode:
    sys.exit(f"{scen}: sim exit {r.returncode}: {r.stderr.strip()[-300:]}")
conds = [list(map(int, ln.split()[1:])) for ln in r.stderr.splitlines() if ln.startswith("cond")]
y = np.fromfile(fo, "<i2").reshape(-1, 2)[:, 0].astype(float)
bad = 0
for i, (at, speed, rev, a, b) in enumerate(conds):
    end = conds[i + 1][0] if i + 1 < len(conds) else len(y)
    seg = y[at + 2000: end]              # past the speed / direction change itself
    w = 2 * np.pi * 1000 * speed / 256 / RATE
    amp = np.sqrt(2 * np.mean(seg ** 2)) + 1e-9
    res = np.abs(seg[2:] + seg[:-2] - 2 * np.cos(w) * seg[1:-1]) / amp
    worst = float(res.max())
    what = "cuts" if a < 0 else f"loop {a}-{b}"
    ok = worst < LIMIT
    bad += not ok
    if not ok or "-v" in sys.argv:
        print(f"{'ok  ' if ok else 'FAIL'} {speed / 256:5.3f}x {'rev' if rev else 'fwd'} {what:10s} "
              f"worst {worst:.3f} at frame {at + 2000 + int(np.argmax(res)) + 1}")
fades = int(r.stdout.split("wrap fades ")[1].split(",")[0]) if "wrap fades " in r.stdout else -1
seamx = int(r.stdout.split("seam crossfades ")[1].split()[0]) if "seam crossfades " in r.stdout else -1
print(f"{scen}: {len(conds)} conditions, {bad} with a click (limit {LIMIT}), {fades} wraps faded"
      + (f", {seamx} cuts whose crossfade the seam fell in" if seamx >= 0 else ""))
if scen == "seamcuts" and seamx < 1:
    print("seamcuts: no seam inside a cut's crossfade, nothing tested")
    bad += 1
if scen in ("wrapslate", "wrapsfade") and fades < 1:
    print(f"{scen}: no faded wrap, nothing tested")
    bad += 1
sys.exit(1 if bad else 0)
