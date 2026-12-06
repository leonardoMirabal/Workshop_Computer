#!/usr/bin/env python3
"""Run every scenario in the simulator and check the results.
Usage: test.py  (builds ./sim at RATE, default 24000; exit 1 on a failure)

Each run must pass sim's own checks (track audio in flash exactly as
expected, no underruns, overdub committed as planned). With the filter
open, playback (forward, and reversed from the start) must match the input
to within the 6-bit ADPCM error."""
import subprocess, sys, os, tempfile, numpy as np
here = os.path.dirname(os.path.abspath(__file__))
RATE = int(os.environ.get("RATE", "24000"))
SCEN = ["play", "open", "revopen", "cuts", "speed", "reverse", "overdub", "odjunction", "odstall",
        "lane", "lanemid", "odlane", "odlanearm", "odlaneab", "odpankeep", "odsame",
        "seekrace", "seekrush", "replayrush", "odhdr", "copyhdr", "revxfade"]
OPEN_MAX_DB = -40.0   # 6-bit ADPCM of a -14 dBFS signal: ~-44 dB

subprocess.run(["make", "-s", "-C", here, f"RATE={RATE}", "sim"], check=True)
t = np.arange(int(RATE * 3.0)) / RATE
x = 0.25 * (np.sin(2*np.pi*220*t) + 0.5*np.sin(2*np.pi*660*t) + 0.25*np.sin(2*np.pi*1500*t)) * np.minimum(1, t*20)
xi = (x * 32767).astype('<i2')
d = tempfile.mkdtemp()
fi = os.path.join(d, "in.raw"); xi.tofile(fi)

def match(y, ref_full):
    """Best-aligned gain and residual (dB) of output L, 0.5 .. 1.5 s, against
    the reference (FFT cross-correlation over all of it)."""
    seg = y[RATE//2: RATE//2 + RATE, 0] * 16.0
    ref_full = ref_full.astype(float)
    n = 1 << int(np.ceil(np.log2(len(ref_full) + len(seg))))
    c = np.fft.irfft(np.fft.rfft(ref_full, n) * np.conj(np.fft.rfft(seg, n)), n)[:len(ref_full) - len(seg) + 1]
    k = int(np.argmax(c)); ref = ref_full[k: k + len(seg)]
    g = np.dot(seg, ref) / np.dot(ref, ref); res = seg - g*ref
    return k, g, 20*np.log10(np.sqrt(np.mean(res**2)) / np.sqrt(np.mean((g*ref)**2)))

bad = 0
for s in SCEN:
    fo = os.path.join(d, f"{s}.raw")
    r = subprocess.run([os.path.join(here, "sim"), s, fi, fo], capture_output=True, text=True)
    ok = r.returncode == 0
    extra = ""
    if s in ("play", "open", "revopen") and ok:
        y = np.fromfile(fo, '<i2').reshape(-1, 2).astype(float)
        k, g, res = match(y, xi[::-1] if s == "revopen" else xi)
        extra = f"  gain {g:.3f}, residual {res:.1f} dB (at input offset {k})"
        if s != "play" and not (abs(g - 1) < 0.01 and res < OPEN_MAX_DB):
            ok = False
    lines = r.stdout.strip().splitlines()
    print(f"{s:10s} {'ok' if ok else 'FAIL'}{extra}")
    for ln in lines[:-1]:
        print(f"           {ln}")
    if r.stderr.strip():
        print(f"           {r.stderr.strip()}")
    bad += not ok

# loop wraps and cuts at every speed, both directions: no click (wraps.py)
# wrapsfade: no wrap preview at all (every wrap faded, more speeds);
# seamcuts: cuts whose crossfade the old place's loop seam falls in
for w in ("wraps", "wrapslate", "wrapsfade", "seamcuts"):
    r = subprocess.run([sys.executable, os.path.join(here, "wraps.py"), os.path.join(here, "sim"), w],
                       capture_output=True, text=True, env={**os.environ, "RATE": str(RATE)})
    print(f"{w:10s} {'ok' if r.returncode == 0 else 'FAIL'}")
    for ln in r.stdout.strip().splitlines():
        print(f"           {ln}")
    bad += r.returncode != 0

# The host card (card/): main.cpp's grid keys and record state machine around
# the engine, the card's lane test key for key, with the default dub level
# and with 0 % (the old audio gone: only the overdub shows the lane), and the
# other lane's arm key in Replace mode (an overdub, never a replace).
if RATE == 24000:
    subprocess.run(["make", "-s", "-C", os.path.join(here, "card"), "card"], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for name, scen, env in (("odlanekey", "odlanekey", {}), ("odlanekey dub 0", "odlanekey", {"DUB": "0"}),
                            ("odreplacekey", "odreplacekey", {}), ("lanestage", "lanestage", {}),
                            ("trackstage", "trackstage", {})):
        r = subprocess.run([os.path.join(here, "card", "card"), scen], capture_output=True, text=True,
                           env={**os.environ, **env})
        ok = r.returncode == 0
        print(f"{name:10s} {'ok' if ok else 'FAIL'}")
        if not ok:
            for ln in r.stdout.strip().splitlines():
                print(f"           {ln}")
        bad += not ok
sys.exit(1 if bad else 0)
