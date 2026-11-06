#!/usr/bin/env python3
"""Compare the engine at a git ref with the working tree, bit for bit.
Usage: regress.py [ref]  (default HEAD). Builds tools/sim against both
copies of the engine (mlr.c and its headers; the ref's own sim.c for the
old one, or the working tree's if the ref has none) and runs every scenario
on the same input. RATE (default 24000) sets the sample rate. Scenarios the
ref's sim.c doesn't know play as `play` there, so they differ."""
import subprocess, sys, os, re, tempfile, numpy as np
here = os.path.dirname(os.path.abspath(__file__))
rel = os.path.normpath(os.path.join(here, "..", ".."))
ref = sys.argv[1] if len(sys.argv) > 1 else "HEAD"
SCEN = ["play", "open", "revopen", "cuts", "speed", "reverse", "overdub", "odjunction", "odstall"]
RATE = int(os.environ.get("RATE", "24000"))

def build(src, simc, out):
    subprocess.run(["make", "-s", "-C", here, f"SRC={src}", f"SIMC={simc}", f"RATE={RATE}", "sim"], check=True)
    os.replace(os.path.join(here, "sim"), out)

def show(path):
    r = subprocess.run(["git", "-C", rel, "show", f"{ref}:./{path}"], capture_output=True)
    return r.stdout if r.returncode == 0 else None

d = tempfile.mkdtemp()
old = os.path.join(d, "old"); os.makedirs(old)
for f in ["mlr.c", "mlr.h", "adpcm.h", "tools/sim/sim.c", "tools/sim/adpcm_model.h"]:
    data = show(f)
    if data is None:
        continue  # not in that version
    # older copies predate the host-overridable section macros: drop the
    # flash-section attributes (ELF names the Mach-O toolchain rejects)
    data = re.sub(rb'__attribute__\(\(section\("[^"]*"\)\)\)', b'', data)
    open(os.path.join(old, os.path.basename(f)), "wb").write(data)
old_sim = os.path.join(old, "sim.c")
if not os.path.exists(old_sim):  # the ref predates the simulator: drive it with ours
    old_sim = os.path.join(here, "sim.c")
build(old, old_sim, os.path.join(d, "sim_old"))
build(rel, "sim.c", os.path.join(d, "sim_new"))
subprocess.run(["make", "-s", "-C", here, f"RATE={RATE}", "sim"], check=True)  # leave ./sim = working tree

t = np.arange(int(RATE * 3.0)) / RATE
x = 0.25 * (np.sin(2*np.pi*220*t) + 0.5*np.sin(2*np.pi*660*t) + 0.25*np.sin(2*np.pi*1500*t)) * np.minimum(1, t*20)
fi = os.path.join(d, "in.raw"); (x * 32767).astype('<i2').tofile(fi)
bad = 0
for s in SCEN:
    outs = []
    for b in ("sim_old", "sim_new"):
        fo = os.path.join(d, f"{b}_{s}.raw")
        subprocess.run([os.path.join(d, b), s, fi, fo], capture_output=True)  # exit status: its own checks
        outs.append(np.fromfile(fo, '<i2'))
    same = len(outs[0]) == len(outs[1]) and np.array_equal(outs[0], outs[1])
    if same or len(outs[0]) != len(outs[1]):
        diff = "" if same else f"  lengths {len(outs[0]) // 2} / {len(outs[1]) // 2} frames"
    else:
        diff = f"  first diff at frame {int(np.argmax(outs[0] != outs[1])) // 2}, max |d| {int(np.max(np.abs(outs[0].astype(int) - outs[1])))}"
    print(f"{s:10s} {'identical' if same else 'DIFFERENT'}{diff}")
    bad += not same
sys.exit(1 if bad else 0)
