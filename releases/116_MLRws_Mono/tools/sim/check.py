#!/usr/bin/env python3
"""Record a test signal on track 1 in the simulator, play it back, compare.
Usage: check.py [scenario] [sim binary] -> prints level, delay, match."""
import subprocess, sys, numpy as np, tempfile, os
RATE = int(os.environ.get("RATE", "24000"))
scen = sys.argv[1] if len(sys.argv) > 1 else "play"
binp = sys.argv[2] if len(sys.argv) > 2 else "./sim"
t = np.arange(int(RATE * 3.0)) / RATE
x = 0.25 * (np.sin(2*np.pi*220*t) + 0.5*np.sin(2*np.pi*660*t) + 0.25*np.sin(2*np.pi*1500*t)) * np.minimum(1, t*20)
xi = (x * 32767).astype('<i2')
d = tempfile.mkdtemp()
fi, fo = os.path.join(d, "in.raw"), os.path.join(d, "out.raw")
xi.tofile(fi)
r = subprocess.run([binp, scen, fi, fo], capture_output=True, text=True)
print(r.stdout.strip(), r.stderr.strip())
y = np.fromfile(fo, '<i2').reshape(-1, 2).astype(float)
L = y[:, 0] * 16  # 12-bit DAC values back to 16-bit scale
print(f"out frames {len(L)}, L rms {20*np.log10(np.sqrt(np.mean(L**2))/32768+1e-12):.1f} dBFS, "
      f"in rms {20*np.log10(np.sqrt(np.mean(xi.astype(float)**2))/32768):.1f} dBFS, R/L {np.sqrt(np.mean(y[:,1]**2))/max(1e-9,np.sqrt(np.mean(y[:,0]**2))):.3f}")
seg = L[RATE//2: RATE//2 + RATE]
c = np.correlate(xi[RATE//2 - 200: RATE//2 + RATE + 200].astype(float), seg, "valid")  # c[k] = sum in[n + k] out[n]
k = int(np.argmax(c)); ref = xi[RATE//2 - 200 + k: RATE//2 - 200 + k + RATE].astype(float)
g = np.dot(seg, ref) / np.dot(ref, ref); res = seg - g*ref
print(f"lag {k-200} samples, gain {g:.3f}, residual {20*np.log10(np.sqrt(np.mean(res**2))/np.sqrt(np.mean((g*ref)**2))):.1f} dB")
np.save(os.path.join(os.path.dirname(os.path.abspath(__file__)), f"last_{scen}.npy"), y)
