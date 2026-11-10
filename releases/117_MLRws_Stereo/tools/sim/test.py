#!/usr/bin/env python3
"""Run every scenario in the simulator and check the results.
Usage: test.py [2|16]  (builds ./sim, or ./sim16 for the 16 MB card layout,
at RATE, default 32000; FLASH_MB=16 in the environment does the same;
exit 1 on a failure). Each scenario runs twice: with the background erase
(MLR_ERASE_SUSPEND 1, ./sim) and with plain 4 KB erases (./sim_plain).
od4x, stereocutflurry, stereoseekrush, stereoreplayrush, the odrushes,
stereoodstress and the recalls run only with the background erase: a plain 4 KB erase (50-58 ms) outlasts a stereo ring at
4x (48 ms), and a recall that speeds a track up while one runs leaves it
too little, so such tracks underrun across it. stereoodrush runs only on
the 16 MB layout (BIG_ONLY): on the 2 MB one a stereo take fills its slot,
so a pass's last 32 KB (the slot's end) erases in 4 KB blocks, which fall
behind a stereo pass with the other tracks this busy. odjump: a 1x mono
track jumps to 4x as a flash block starts (the erase guard counts mono
rings at 4x); stereoodjump, the same under a stereo pass, runs only with
the background erase (plain 4 KB erases can't keep up with a stereo pass).

Every scenario reports its seek waits (a cut that would run its old audio
dry before core 1 gets to it fades out and waits silent): the longest must
stay under sim.c's SEEK_WAIT_MAX_MS.

With plain 4 KB erases a stereo overdub with flash latency (and a mono one
with 2.5 ms page programs) can't keep up: a 4 KB erase every 50-58 ms
clears 70-80 KB/s at most, less the page programs, and a stereo pass
writes 96 KB/s. Those (PLAIN_LIMIT) must end the session the way it is
built to, not pass: the page ring overflows, the pass commits where it got
to (one junction), nothing underruns.

Each run must pass sim's own checks (track audio in flash exactly as
expected, no underruns, overdub committed as planned). With the filter
open, playback (forward, and reversed from the start) must match the input
to within 12-bit quantization. A stereo take (stereo: L = the input, R =
the input 37 samples later, inverted) plays back balance centred, each
output matching its own channel."""
import subprocess, sys, os, tempfile, numpy as np
here = os.path.dirname(os.path.abspath(__file__))
RATE = int(os.environ.get("RATE", "32000"))
FLASH_MB = sys.argv[1] if len(sys.argv) > 1 else os.environ.get("FLASH_MB", "2")
SIM = "sim" if FLASH_MB == "2" else f"sim{FLASH_MB}"
SCEN = ["play", "open", "revopen", "cuts", "speed", "reverse", "overdub", "odjunction", "odstall",
        "stereo", "stereood", "stereolat", "odlat", "stereoodlat", "odworst", "stereoodworst",
        "od4x", "odjump", "stereoodjump", "odshort", "stereoodshort", "cutflurry", "stereocutflurry", "takes", "stereotakes",
        "recalls", "stereorecalls", "odlong", "stereoodlong", "odnow", "stereoodnow",
        "seekrace", "seekrush", "stereoseekrush", "replayrush", "stereoreplayrush", "odrush", "stereoodrush",
        "revxfade", "stereohdr", "startguard", "stereoodstress"]
SUS_ONLY = {"od4x", "stereocutflurry", "recalls", "stereorecalls", "stereoseekrush", "stereoreplayrush",
            "odrush", "stereoodrush", "stereoodstress"}
BIG_ONLY = {"stereoodrush"}
PLAIN_LIMIT = {"stereoodlat", "stereoodworst", "stereoodshort", "stereoodlong", "stereoodnow", "odworst"}
OPEN_MAX_DB = -58.0   # 12-bit quantization of a -14 dBFS signal: ~-60 dB
SUS_ONLY |= {"stereoodjump"}  # a stereo pass: beyond plain erases

for sus in (1, 0):
    subprocess.run(["make", "-s", "-C", here, f"RATE={RATE}", f"FLASH_MB={FLASH_MB}", f"SUS={sus}",
                    SIM + ("" if sus else "_plain")], check=True)
print(f"{FLASH_MB} MB card layout")
t = np.arange(int(RATE * 3.0)) / RATE
x = 0.25 * (np.sin(2*np.pi*220*t) + 0.5*np.sin(2*np.pi*660*t) + 0.25*np.sin(2*np.pi*1500*t)) * np.minimum(1, t*20)
xi = (x * 32767).astype('<i2')
d = tempfile.mkdtemp()
fi = os.path.join(d, "in.raw"); xi.tofile(fi)
xr = -np.concatenate([np.zeros(37, '<i2'), xi[:-37]]).astype(float)  # sim.c stereo_r

def match(y, ref_full, c=0):
    """Best-aligned gain and residual (dB) of output c (0 = L), 0.5 .. 1.5 s,
    against the reference (FFT cross-correlation over all of it)."""
    seg = y[RATE//2: RATE//2 + RATE, c] * 16.0
    ref_full = ref_full.astype(float)
    n = 1 << int(np.ceil(np.log2(len(ref_full) + len(seg))))
    c = np.fft.irfft(np.fft.rfft(ref_full, n) * np.conj(np.fft.rfft(seg, n)), n)[:len(ref_full) - len(seg) + 1]
    k = int(np.argmax(c)); ref = ref_full[k: k + len(seg)]
    g = np.dot(seg, ref) / np.dot(ref, ref); res = seg - g*ref
    return k, g, 20*np.log10(np.sqrt(np.mean(res**2)) / np.sqrt(np.mean((g*ref)**2)))

def match_at(y, ref_full, c, k):
    """Gain and residual (dB) of output c, 0.5 .. 1.5 s, against the
    reference at offset k."""
    seg = y[RATE//2: RATE//2 + RATE, c] * 16.0
    ref = ref_full.astype(float)[k: k + len(seg)]
    g = np.dot(seg, ref) / np.dot(ref, ref); res = seg - g*ref
    return g, 20*np.log10(np.sqrt(np.mean(res**2)) / np.sqrt(np.mean((g*ref)**2)))

bad = 0
for s, sus in [(s, sus) for sus in (1, 0) for s in SCEN
             if (sus or s not in SUS_ONLY) and (FLASH_MB != "2" or s not in BIG_ONLY)]:
    if s == SCEN[0]:
        print("background erase (MLR_ERASE_SUSPEND 1)" if sus else "plain 4 KB erases (MLR_ERASE_SUSPEND 0)")
    fo = os.path.join(d, f"{s}.raw")
    r = subprocess.run([os.path.join(here, SIM + ("" if sus else "_plain")), s, fi, fo], capture_output=True, text=True)
    ok = r.returncode == 0
    extra = ""
    if not sus and s in PLAIN_LIMIT:
        o = r.stdout
        ok = r.returncode == 3 and "underruns 0," in o and "overflows 1" in o and " junctions 1 " in o
        extra = "  (beyond plain erases: the overflow commits the session)"
    if s in ("play", "open", "revopen") and ok:
        y = np.fromfile(fo, '<i2').reshape(-1, 2).astype(float)
        k, g, res = match(y, xi[::-1] if s == "revopen" else xi)
        extra = f"  gain {g:.3f}, residual {res:.1f} dB (at input offset {k})"
        if s != "play" and not (abs(g - 1) < 0.01 and res < OPEN_MAX_DB):
            ok = False
    if s == "stereo" and ok:
        y = np.fromfile(fo, '<i2').reshape(-1, 2).astype(float)
        kl, gl, rl = match(y, xi, 0)
        gr, rr = match_at(y, xr, 1, kl)  # R lines up with L (the input is periodic)
        extra = f"  L gain {gl:.3f} {rl:.1f} dB (at input offset {kl}), R gain {gr:.3f} {rr:.1f} dB"
        if not (abs(gl - 1) < 0.01 and rl < OPEN_MAX_DB and abs(gr - 1) < 0.01 and rr < OPEN_MAX_DB):
            ok = False
    lines = r.stdout.strip().splitlines()
    print(f"{s:13s} {'ok' if ok else 'FAIL'}{extra}")
    for ln in lines[:-1]:
        print(f"              {ln}")
    if r.stderr.strip():
        print(f"              {r.stderr.strip()}")
    bad += not ok
# loop wraps and cuts at every speed, both directions: no click (wraps.py);
# wrapslate: the same with the wrap previews late (faded wraps, no click);
# wrapsfade: no wrap preview at all (every wrap faded, more speeds);
# seamcuts: cuts whose crossfade the old place's loop seam falls in
for w in ("wraps", "wrapslate", "wrapsfade", "seamcuts"):
    r = subprocess.run([sys.executable, os.path.join(here, "wraps.py"), os.path.join(here, SIM), w],
                       capture_output=True, text=True)
    print(f"{w:13s} {'ok' if r.returncode == 0 else 'FAIL'}")
    for ln in r.stdout.strip().splitlines():
        print(f"              {ln}")
    bad += r.returncode != 0

# The host card (card/, 16 MB layout, 32 kHz): main.cpp's grid keys, record
# state machine and the perf build's rig commands around the engine, with the
# card chip's flash timing. takes_rig replays the card test's flash stage
# (In 2 only: mono takes; both jacks or neither: stereo takes).
CARD = [("takes_rig", "takes_rig", {"JACKS": "in2"}), ("takes_rig both", "takes_rig", {"JACKS": "both"}),
        ("takes_rig none", "takes_rig", {"JACKS": "none"}), ("pulse2_during_erase", "pulse2_during_erase", {}),
        ("grid_direct_takes", "grid_direct_takes", {}), ("odlanekey", "odlanekey", {}),
        ("odlanekey dub 0", "odlanekey", {"DUB": "0"}), ("odreplacekey", "odreplacekey", {}),
        ("defaults_cmd", "defaults_cmd", {})]
if FLASH_MB == "16" and RATE == 32000:
    subprocess.run(["make", "-s", "-C", os.path.join(here, "card"), "card"], check=True,
                   stdout=subprocess.DEVNULL)
    print("host card (card/)")
    for name, scen, env in CARD:
        r = subprocess.run([os.path.join(here, "card", "card"), scen], capture_output=True, text=True,
                           env={**{k: v for k, v in os.environ.items() if k not in ("JACKS", "DUB")}, **env})
        ok = r.returncode == 0
        print(f"{name:20s} {'ok' if ok else 'FAIL'}")
        if not ok:
            for ln in (r.stdout + r.stderr).strip().splitlines():
                print(f"              {ln}")
        bad += not ok
sys.exit(1 if bad else 0)
