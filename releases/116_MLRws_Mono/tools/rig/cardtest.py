#!/usr/bin/env python3
"""MLRws Mono card test: one full hardware session after one power cycle.

Modelled on the Stereo card's tools/rig/cardtest.py (15b_MLRws_stereo),
adapted to Mono 1.3.3: 24 kHz, 6-bit ADPCM tracks, no stereo takes, no
rec_state / track header / DEFAULTS rig messages (grid LEDs and playback
stand in for them), the Mono grid map (DELETE (14,0), monitor (15,0), record
flow (2,0) lit = Direct, record mode (3,0) lit = Overdub, arm col 0 = Out 1,
col 1 = Out 2, dub keys cols 2-6 = 0/50/75/90/100 %).

Waits for the card's USB port to drop and come back (power-cycle the module
when asked; or put the card in BOOTSEL and copy the UF2 to it: the test
connects when that firmware boots), connects at once (the rig port only works
right after boot), optionally reflashes through the rig bootloader, then runs
the stages below and writes report.json + report.txt to
tools/rig/runs/<time>-cardtest/.

  cardtest.py --fw MLRws-Mono-2MB-1.3.3.uf2     # all stages; --fw: the UF2 on the card (version check)
  cardtest.py --flash a.uf2 --flash b.uf2       # same stages on each firmware in turn
  cardtest.py --only monitor,lanes              # connect always runs
  cardtest.py --monkey 10                       # add 10 minutes of monkey testing
  cardtest.py --dry-run [--dry-fail lanes]      # fake card and audio, virtual time

Stages: connect, monitor, tracks, quality, flash, overdub, lanes, cpu, monkey
(only with --monkey). Pass/fail limits are in LIMITS below; the audio
quality ones are first guesses for 6-bit ADPCM at 24 kHz until the first
Mono card run. Exit code 1 on any failure.

The firmware version is not on the rig: connect checks it in the UF2 named
by --flash or --fw (the version string the build puts in it), and the sample
rate and counters layout from the card.

Audio: a MOTU M6 (48 kHz). M6 output --out-ch feeds card In 2, card Out 2
comes back on M6 input --in-ch (0-based). Card Out 1 is not captured: the
lanes stage reads a track moved to Out 1 as silence on Out 2. Recording
overwrites all six tracks. Needs a perf build (rig commands).
"""
import argparse
import contextlib
import json
import math
import os
import random
import sys
import threading
import time
import traceback

import numpy as np
from scipy.signal import butter, filtfilt, iirnotch, sosfilt, tf2sos

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rig  # noqa: E402
from rig import LOOP, LPF, OVERDUB, PAN, PLAY, REC_START, REC_STOP, STOP  # noqa: E402

FS = 48000                       # M6 rate
CARD_RATE = 24000                # Mono firmware rate
PAN_CENTRE, LPF_OPEN, SPEED_1X = 6, 4, 3
TAKE_GAP = 3.5                   # s after REC_STOP: flush + header write (no rec_state on Mono)
BAND = (20, 11000)               # SINAD / noise band (24 kHz: the input low-pass and Nyquist)
HF_BAND = (4000, 10500)
SWEEP_TOP = 11000
RESP_BANDS = [100, 250, 500, 1000, 2000, 4000, 6000, 8000, 10000]
RESP_CHECK_MAX = 8000            # response compared up to here
# Not 6000: ComputerCard notches the inputs at Fs/4 (6 kHz at 24 kHz, Q 100, the
# mux-line interference), so a 6 kHz take is silence (card run 1: -70 dBFS)
TRACK_FREQS = [500, 1000, 2000, 3000, 4000, 5000]
LEVELS = [("m1", 0.89), ("m21", 0.089), ("m41", 0.0089)]   # 1 kHz at -1/-21/-41 dBFS peak
STAGES = ["connect", "monitor", "tracks", "quality", "flash", "overdub", "lanes", "cpu", "monkey"]
OD_TONE_A, OD_TONE_B = 500, 1500  # overdub stage: the base take, the overdubbed tone (Hz)
OD_LOOPS = 4                      # loops of tone B in full; the record stop comes halfway through the next
OD_DUB_SLOT = 1                   # dub 50 %: each pass halves what was there (-6 dB of tone A a loop)
LOUD_DB, QUIET_DB = -45.0, -60.0  # lanes stage: a tone on Out 2 / none (band level, dBFS)

# grid (Mono, 16-wide)
G_FLOW, G_MODE, G_DELETE, G_MONITOR = (2, 0), (3, 0), (14, 0), (15, 0)
LIT = 8                           # LED level from which a key counts as lit

# ------------------------------------------------------------------ limits
# key: "<stage>.<check>" or "*.<check>" (any stage) -> (op, limit, what)
# ops: "<=", ">=", "==", "range" (lo, hi), "abs<=".
LIMITS = {
    "connect.counters": ("==", True, "card answers the rig counters request"),
    "connect.sample_rate": ("==", CARD_RATE, "firmware sample rate, Hz (--rate; 0 = any)"),
    "connect.layout": ("==", 1, "rig counters layout (Mono 1.3.3 perf builds: 1)"),
    "connect.fw_version": ("==", "1.3.3", "version string in the UF2 (--flash / --fw; --version)"),
    "connect.grid_state": ("==", True, "monitor on, Direct flow, Replace mode (grid LEDs) after prepare"),
    "*.responsive": ("==", True, "card answers counters after the stage"),
    "*.error": ("==", None, "stage ran without an exception"),
    "*.cmd_acks": ("==", 0, "rig commands not acknowledged"),

    "monitor.silence_dbfs": ("<=", -65.0, "silence floor 20 Hz-11 kHz, dBFS"),
    "monitor.silence_hf_dbfs": ("<=", -70.0, "silence floor 4-10.5 kHz, dBFS"),
    "monitor.level_m1_dbfs": ("range", (-26.0, -6.0), "1 kHz -1 dBFS in: output RMS, dBFS"),
    "monitor.sinad_m1_db": (">=", 35.0, "SINAD 1 kHz -1 dBFS, dB (20 Hz-11 kHz)"),
    "monitor.sinad_m21_db": (">=", 18.0, "SINAD 1 kHz -21 dBFS, dB"),
    "monitor.sinad_m41_db": (">=", 3.0, "SINAD 1 kHz -41 dBFS, dB"),
    "monitor.resp_4k_db": ("range", (-3.0, 1.5), "sweep response at 4 kHz re 1 kHz, dB"),
    "monitor.resp_8k_db": ("range", (-6.0, 1.5), "sweep response at 8 kHz re 1 kHz, dB"),
    "monitor.resp_10k_db": ("range", (-12.0, 1.5), "sweep response at 10 kHz re 1 kHz, dB"),
    "monitor.glitch_ms": ("<=", 0, "1 ms glitch windows in 5 s of -6 dBFS 1 kHz"),

    "tracks.own_tone": ("==", 6, "tracks that play back their own tone (+-20 Hz, > -40 dBFS)"),
    "tracks.underruns": ("<=", 0, "growth of underruns_t0..5"),

    "quality.sinad_m1_db": (">=", 25.0, "playback SINAD at -1 dBFS (6-bit ADPCM), dB"),
    "quality.sinad_m21_db": (">=", 15.0, "playback SINAD at -21 dBFS, dB"),
    "quality.sinad_m1_loss_db": ("<=", 30.0, "monitor minus playback SINAD at -1 dBFS, dB"),
    "quality.noise_rise_db": ("<=", 10.0, "playback minus monitor noise 20 Hz-11 kHz, dB"),
    "quality.noise_hf_rise_db": ("<=", 10.0, "playback minus monitor noise 4-10.5 kHz, dB"),
    "quality.level_m1_diff_db": ("abs<=", 6.0, "playback minus monitor level at -1 dBFS, dB"),
    "quality.resp_diff_db": ("abs<=", 3.0, "worst playback-monitor response difference <= 8 kHz, dB"),
    "quality.glitch_ms": ("<=", 0, "1 ms glitch windows in a 5 s steady tone take"),
    "quality.underruns": ("<=", 0, "growth of underruns_t0..5"),

    "flash.rec_page_drops": ("<=", 0, "growth of rec_page_drops"),
    "flash.underruns": ("<=", 0, "growth of underruns_t0..5"),
    "flash.answered": ("==", 12, "takes after which the card answered counters"),
    "flash.played": ("==", 6, "tracks playing the stress tone (1 kHz) after the takes"),

    "overdub.passes": ("==", OD_LOOPS + 1, "growth of od_passes: one per loop, the finishing one included"),
    "overdub.commits": ("==", 1, "growth of od_commits (the record stop's)"),
    "overdub.junctions": ("<=", 0, "growth of od_junctions (a pass cut short)"),
    "overdub.od_starves": ("<=", 0, "growth of od_starves"),
    "overdub.od_overflows": ("<=", 0, "growth of od_overflows"),
    "overdub.rec_page_drops": ("<=", 0, "growth of rec_page_drops"),
    "overdub.underruns": ("<=", 0, "growth of underruns_t0..5"),
    "overdub.loops_heard": (">=", OD_LOOPS, "loops after which tone A came back 4-8 dB lower (dub 50 %)"),
    "overdub.tone_b_db": (">=", -40.0, "tone B in the track's playback after the session, dBFS"),
    "overdub.glitch_ms": ("<=", 0, "1 ms glitch windows in the playback after the session (tone B)"),

    "lanes.setup": ("==", True, "monitor off, Direct flow, Replace mode (grid LEDs)"),
    "lanes.s1_col1_out2": ("==", True, "1 empty track armed on col 1 records and plays on Out 2"),
    "lanes.s2_col0_not_out2": ("==", True, "2 empty track armed on col 0 plays on Out 1 (silent on Out 2)"),
    "lanes.s3_switch_out2": ("==", True, "3 col 1 tapped during a col 0 take: the take plays on Out 2"),
    "lanes.s4_od_col0_off_out2": ("==", True, "4 Overdub mode, other key (col 0): the track moves off Out 2"),
    "lanes.s4_od_mode_led": ("==", True, "4 record mode key lit in Overdub mode"),
    "lanes.s4_dub_key": ("==", True, "4 dub key col 5 (90 %) lit after the tap, the others not"),
    "lanes.s5_col1_out2": ("==", True, "5 col 1 during the overdub: back on Out 2"),
    "lanes.s5_od_tone_out2": ("==", True, "5 the overdubbed tone plays on Out 2"),
    "lanes.s5_replace_led": ("==", True, "5 record mode key dim back in Replace mode"),
    "lanes.s6_dub_keys": ("==", True, "6 Replace mode, other key: the dub keys show (one lit)"),
    "lanes.s6_rep_od_off_out2": ("==", True, "6 Replace mode, other key (col 0): overdubs, moves off Out 2"),
    "lanes.s7_rep_od_out2_kept": ("==", True, "7 Replace mode, other key (col 1): back on Out 2, old audio kept"),
    "lanes.s8_own_old_gone": ("==", True, "8 Replace mode, own key (col 1): replaced, old audio gone"),
    "lanes.s8_own_new_out2": ("==", True, "8 ... the new take plays on Out 2"),
    "lanes.underruns": ("<=", 0, "growth of underruns_t0..5"),
    "lanes.rec_page_drops": ("<=", 0, "growth of rec_page_drops"),

    "cpu.defer_underruns": ("<=", 0, "worst cycles().defer_underruns over the cpu.py loads"),
    "cpu.defer_min_level": (">=", 2, "lowest cycles().defer_min_level over the loads (CC_DEFER_DEPTH 8)"),
    "cpu.ring_underruns": ("<=", 0, "underruns_t0..5 over the loads (counters reset per load)"),
    "cpu.seek_max_us": ("<=", 20000, "longest seek (core 1) over the loads, us"),
    "cpu.refill_max_us": ("<=", 20000, "longest ring refill (core 1) over the loads, us"),
    "cpu.rec_page_drops": ("<=", 0, "rec_page_drops over the loads"),

    "monkey.failure": ("==", None, "monkey run ended without a failure"),
    "monkey.od_4x_commits": ("==", 2, "of the 2 overdubs from the known state, those committed while other "
                                       "tracks played at 4x"),
    "monkey.underruns": ("<=", 0, "growth of underruns_t0..5 over the monkey run"),
}

DRY_FAILS = ["connect", "monitor", "tracks", "quality", "flash", "overdub", "lanes", "cpu", "monkey"]


# ------------------------------------------------------------------ analysis

def rms_db(x):
    return 20 * math.log10(math.sqrt(float(np.mean(np.square(x)))) + 1e-12)


def band(x, lo, hi):
    return sosfilt(butter(6, [lo, hi], "bandpass", fs=FS, output="sos"), x)


def band_db(x, f):
    """Level of the spectrum within 30 Hz of f, dBFS (lanetest3.py)."""
    w = np.hanning(len(x))
    X = np.abs(np.fft.rfft(x * w))
    fr = np.fft.rfftfreq(len(x), 1 / FS)
    m = (fr > f - 30) & (fr < f + 30)
    p = np.sum(X[m] ** 2) * 2 / (np.sum(w ** 2) * len(x))
    return round(10 * math.log10(p + 1e-20), 1)


def sinad(x, f):
    """SINAD of a tone, counting only BAND (DAC images would otherwise dominate)."""
    x = x - x.mean()
    X = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2
    fr = np.fft.rfftfreq(len(x), 1 / FS)
    near = np.where(np.abs(fr - f) < 20)[0]
    k = near[np.argmax(X[near])]
    s = X[k - 4:k + 5].sum()
    tot = X[(fr >= BAND[0]) & (fr <= BAND[1])].sum()
    return 10 * math.log10(s / max(tot - s, 1e-30))


def peak_freq(x):
    X = np.abs(np.fft.rfft((x - x.mean()) * np.hanning(len(x))))
    fr = np.fft.rfftfreq(len(x), 1 / FS)
    X[fr < 100] = 0
    return float(fr[np.argmax(X)])


def response(x):
    """Level per 1/3-octave band of a log-sweep capture, re 1 kHz, dB."""
    fr = np.fft.rfftfreq(len(x), 1 / FS)
    X = np.abs(np.fft.rfft(x)) ** 2
    v = {c: 10 * math.log10(X[(fr > c / 1.12) & (fr < c * 1.12)].sum() + 1e-30) for c in RESP_BANDS}
    return {str(c): round(v[c] - v[1000], 2) for c in RESP_BANDS}


def remove_sine(x, f):
    """x minus its best-fit sine near f (frequency refined from the
    spectrum peak: card and M6 clocks differ by some ppm) and DC."""
    n = len(x)
    X = np.abs(np.fft.rfft(x * np.hanning(n), 8 * n))
    fr = np.fft.rfftfreq(8 * n, 1 / FS)
    near = np.where(np.abs(fr - f) < 20)[0]
    k = near[np.argmax(X[near])]
    p, q, r = np.log(X[k - 1:k + 2] + 1e-30)
    den = p - 2 * q + r
    fk = fr[k] + (0.5 * (p - r) / den * (fr[1] - fr[0]) if den else 0.0)
    t = np.arange(n) / FS
    m = np.stack([np.sin(2 * np.pi * fk * t), np.cos(2 * np.pi * fk * t), np.ones(n)], 1)
    return x - m @ np.linalg.lstsq(m, x, rcond=None)[0]


def glitch_scan(x, f):
    """Notch the test tone (Q 8), then flag 1 ms windows whose residual is
    > 8x the median or whose envelope drops < 0.5x the median. The first
    and last 5 ms are ignored; the capture is cut to the tone first (the
    loop's latency puts silence ahead of it). Stereo cardtest's scan."""
    w = FS // 1000
    m = len(x) // w
    env = np.sqrt(np.mean(x[:m * w].reshape(m, w) ** 2, axis=1))
    on = np.where(env >= 0.5 * float(np.median(env)))[0]
    if len(on):
        x = x[on[0] * w:(on[-1] + 1) * w]
    b, a = iirnotch(f, 8, FS)
    r = filtfilt(b, a, remove_sine(x, f))
    m = len(r) // w
    e = np.sqrt(np.mean(r[:m * w].reshape(m, w) ** 2, axis=1))
    env = np.sqrt(np.mean(x[:m * w].reshape(m, w) ** 2, axis=1))
    floor, lvl = float(np.median(e)), float(np.median(env))
    bad = np.where((e > 8 * floor) | (env < 0.5 * lvl))[0]
    bad = [int(i) for i in bad if 5 <= i < m - 5]
    return {"count": len(bad), "at_ms": bad[:10], "floor_dbfs": round(20 * math.log10(floor + 1e-12), 1)}


def loop_period(x, nominal):
    """Period (samples) of a looping playback capture, by autocorrelation
    near the nominal take length (host-timed, so +-0.5 s)."""
    n = len(x)
    X = np.fft.rfft(x - x.mean(), 2 * n)
    r = np.fft.irfft(np.abs(X) ** 2)[:n]
    lo = max(FS // 2, int((nominal - 0.5) * FS))
    hi = min(n - FS // 2, int((nominal + 0.5) * FS))
    if hi <= lo:
        return int(nominal * FS)
    lags = np.arange(lo, hi)
    return int(lags[np.argmax(r[lo:hi] / (n - lags))])


def tone(amp, f, seconds):
    t = np.arange(int(seconds * FS)) / FS
    return (amp * np.sin(2 * np.pi * f * t)).astype(np.float32)


def sweep_signal(pre=0.75, length=4.0, post=0.75, f0=20.0, f1=SWEEP_TOP, amp=0.5):
    t = np.arange(int(length * FS)) / FS
    k = math.log(f1 / f0)
    s = amp * np.sin(2 * np.pi * f0 * length / k * (np.exp(t / length * k) - 1))
    return np.concatenate([np.zeros(int(pre * FS)), s, np.zeros(int(post * FS))]).astype(np.float32)


def uf2_version(path, want):
    """`want` if the UF2 holds that version string (MLR_FIRMWARE_VERSION is
    built in as "x.y.z\\0"), else the x.y.z strings it does hold (the SDK and
    TinyUSB have their own), or None if it can't be read."""
    import re
    try:
        data = open(path, "rb").read()
    except OSError:
        return None
    # UF2 blocks: 512 bytes, payload at 32..288
    payload = b"".join(data[i + 32:i + 32 + 256] for i in range(0, len(data) - 511, 512))
    if re.search(rb"(?<![0-9.])" + re.escape(want.encode()) + rb"\x00", payload):
        return want
    vs = sorted({v.decode() for v in re.findall(rb"(?<![0-9.])([0-9]\.[0-9]{1,2}\.[0-9]{1,2})\x00", payload)})
    return ",".join(vs) or "none"


# ------------------------------------------------------------------ clocks

class RealClock:
    def now(self):
        return time.monotonic()

    def sleep(self, s):
        time.sleep(max(0.0, s))


class VirtualClock:
    """Dry run: time moves only when something waits."""
    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += max(0.0, s)


# ------------------------------------------------------------------ real audio

class M6Audio:
    def __init__(self, name, out_ch, in_ch):
        import sounddevice as sd
        self.sd, self.out_ch, self.in_ch = sd, out_ch, in_ch
        devs = sd.query_devices()
        idx = ([i for i, d in enumerate(devs) if d["name"] == name] or
               [i for i, d in enumerate(devs) if name in d["name"]])
        if not idx:
            raise SystemExit(f"audio device {name!r} not found")
        self.dev = idx[0]
        d = devs[self.dev]
        self.n_in, self.n_out = d["max_input_channels"], d["max_output_channels"]
        if in_ch >= self.n_in or out_ch >= self.n_out:
            raise SystemExit(f"{d['name']}: {self.n_in} in / {self.n_out} out, asked in {in_ch} out {out_ch}")

    def run(self, sig, seconds, during=None):
        """Play sig on out_ch for `seconds` while recording in_ch; `during`
        runs in a thread meanwhile (rig commands, grid keys)."""
        n = int(seconds * FS)
        out = np.zeros((n, self.n_out), np.float32)
        m = min(n, len(sig))
        out[:m, self.out_ch] = sig[:m]
        err = []

        def body():
            try:
                during()
            except Exception as e:  # re-raised below
                err.append(e)
        th = threading.Thread(target=body) if during else None
        if th:
            th.start()
        rec = self.sd.playrec(out, FS, device=self.dev, channels=self.n_in, dtype="float32")
        self.sd.wait()
        if th:
            th.join()
        if err:
            raise err[0]
        return rec[:, self.in_ch].astype(np.float64)

    @contextlib.contextmanager
    def tone_stream(self, amp=0.3, noise=0.05, f=1000):
        """Continuous tone + noise into the card (flash stress)."""
        ph = [0]
        rng = np.random.default_rng(1)

        def cb(indata, outdata, frames, ti, st):
            n = np.arange(ph[0], ph[0] + frames)
            outdata[:] = 0
            outdata[:, self.out_ch] = amp * np.sin(2 * np.pi * f * n / FS) + noise * rng.standard_normal(frames)
            ph[0] += frames
        with self.sd.Stream(device=self.dev, samplerate=FS, channels=(self.n_in, self.n_out),
                            dtype="float32", callback=cb):
            yield


# ------------------------------------------------------------------ fakes (dry run)

class FakeBus:
    """What the M6 sends into the card, on the virtual time line."""
    def __init__(self):
        self.segs, self.streams = [], []

    def add(self, t0, x):
        self.segs.append((int(round(t0 * FS)), np.asarray(x, np.float64)))

    def get(self, i0, n):
        x = np.zeros(n)
        for s0, seg in self.segs:
            a, b = max(i0, s0), min(i0 + n, s0 + len(seg))
            if a < b:
                x[a - i0:b - i0] += seg[a - s0:b - s0]
        for st in self.streams:
            a, b = max(i0, st["i0"]), min(i0 + n, st["i1"])
            if a < b:
                x[a - i0:b - i0] += st["fn"](np.arange(a, b) / FS)
        return x


class FakeCard:
    """Stands in for rig.Card (Mono). Models the card as: input -> ADC chain
    -> (monitor | record into a track); Out 2 = DAC chain(monitor + tracks
    routed to Out 2) - 12 dB + noise. A track routes to both outputs with a
    centred pan (perf PAN 6), else to its lane (0 = Out 1, 1 = Out 2; the
    5 s DELETE reset puts every pan to its lane). REC_STOP starts the track
    playing; overdubs run pass by pass from the track's next wrap (each
    pass: dub x what is there + the input), as the card does. Grid keys:
    monitor / flow / mode toggles, DELETE (+ arm key: clear; 5 s alone:
    reset), arm keys with the lane rules of main.cpp (Direct flow), dub keys.
    `fails` holds the stages whose failure to inject."""
    IN_SOS = np.vstack([butter(8, 10500, fs=FS, output="sos"),   # input low-pass at 24 kHz
                        tf2sos(*iirnotch(6000, 100, FS))])      # ComputerCard Fs/4 notch
    OUT_SOS = butter(1, 6000, fs=FS, output="sos")      # mild output roll-off
    DUBS = [0.0, 0.5, 0.75, 0.9, 1.0]

    def __init__(self, clock, bus, fails=(), rate=CARD_RATE):
        self.clock, self.bus, self.fails = clock, bus, set(fails)
        self.rng = np.random.default_rng(7)
        self.takes = [None] * 6
        self.lane = [1] * 6               # Out 2 by default
        self.centre = [True] * 6          # pan centred (both outputs)
        self.rec = {}                     # track -> (start sample, lane)
        self.plays = []                   # [track, origin, i_stop, take, route, i_from]
        self.held, self.del_down, self.del_used = set(), None, False
        self.monitor, self.direct, self.od_mode, self.dub_slot = False, True, False, 1
        self.armed_od = None              # track whose arm key armed an overdub (dub keys shown)
        self.monkey_fail_at = None
        self.k = {n: 0 for n in rig.COUNTER_NAMES}
        self.k.update(layout=1, sample_rate=32000 if "connect" in self.fails else rate)
        self.ready_at = 0.0
        self.od = None                    # overdub: {t, w, finish, lane}

    def _i(self):
        return int(round(self.clock.now() * FS))

    def idle(self, s):
        self.clock.sleep(s)

    # -- playback bookkeeping
    def _route(self, t):
        return "both" if self.centre[t] else self.lane[t]

    def _open(self, t):
        return next((p for p in self.plays if p[0] == t and p[2] is None), None)

    def _stop(self, t, at=None):
        for p in self.plays:
            if p[0] == t and p[2] is None:
                p[2] = self._i() if at is None else at

    def _start(self, t, take):
        self._stop(t)
        self.plays.append([t, self._i(), None, take, self._route(t), self._i()])

    def _reroute(self, t):
        """The track's route changed: split its open play here."""
        p = self._open(t)
        if p and p[4] != self._route(t):
            p[2] = self._i()
            self.plays.append([t, p[1], None, p[3], self._route(t), self._i()])

    def _set_lane(self, t, lane):
        if "lanes" in self.fails:
            return                        # injected: lane switches ignored
        self.lane[t], self.centre[t] = lane, False
        self._reroute(t)

    def _new_take(self, i0, i1):
        lead = FS // 20
        x = sosfilt(self.IN_SOS, self.bus.get(i0 - lead, i1 - i0 + lead))[lead:]
        take = 0.7 * x
        # 6-bit ADPCM: noise ~32 dB under the take's level, plus a floor
        take = take + (math.sqrt(float(np.mean(take ** 2))) * 10 ** (-32 / 20) + 10 ** (-82 / 20)) * \
            self.rng.standard_normal(len(take))
        return take

    # -- overdub
    def _od_start(self, t, lane):
        if self.od or self.rec or self.takes[t] is None:
            return False
        p = self._open(t)
        if p is None:
            self._start(t, self.takes[t])
            p = self._open(t)
        n = len(p[3])
        i = self._i()
        w = p[1] + ((i - p[1]) // n + 1) * n           # passes start at the next wrap
        self.od = {"t": t, "w": w, "finish": None, "lane": lane}
        if lane is not None:
            self._set_lane(t, lane)
        return True

    def _od_stop(self):
        od = self.od
        if od["finish"] is not None:
            return
        if self._i() < od["w"]:
            self.od = None                              # still waiting: ends, nothing written
            return
        od["finish"] = self._i()

    def _od_advance(self, upto):
        k = 0
        while self.od:
            od = self.od
            t = od["t"]
            p = self._open(t)
            if p is None:
                self.od = None
                return
            c = p[3]
            n, w = len(c), od["w"]
            if w + n > upto:
                return
            lead = FS // 20
            src = 0.7 * sosfilt(self.IN_SOS, self.bus.get(w - lead, n + lead))[lead:]
            idx = np.arange(w, w + n)
            live = idx < (od["finish"] if od["finish"] is not None else 1 << 62)
            if "overdub" in self.fails and k % 2:
                new = c                                 # injected: a pass that wrote nothing
            else:
                new = np.where(live, self.DUBS[self.dub_slot] * c + src, c)
            self.k["od_passes"] += 1
            p[2] = w + n
            self.plays.append([t, w + n, None, new, self._route(t), w + n])
            k += 1
            if od["finish"] is not None and od["finish"] <= w + n:
                self.takes[t] = new
                self.k["od_commits"] += 1
                self.od = None
                self.armed_od = None
                self.ready_at = (w + n) / FS + 0.3
            else:
                od["w"] = w + n

    # -- records
    def _rec_start(self, t, lane):
        if self.rec or self.od or self.clock.now() < self.ready_at:
            return False
        self._stop(t)
        self.rec[t] = (self._i(), lane)
        return True

    def _rec_stop(self, t):
        i0, lane = self.rec.pop(t)
        secs = (self._i() - i0) / FS
        self.ready_at = self.clock.now() + secs * 0.1
        dst = 1 if ("tracks" in self.fails and t == 2) else t   # injected: take lands on t2
        self.takes[dst] = self._new_take(i0, self._i())
        if lane is not None:
            self.lane[dst] = lane
        if "flash" in self.fails:
            self.k["rec_page_drops"] += 1
        self._start(dst, self.takes[dst])                 # plays by itself after REC_STOP

    # -- grid
    @property
    def leds(self):
        g = [[0] * 16 for _ in range(8)]
        g[0][2] = 15 if self.direct else 4
        g[0][3] = 15 if self.od_mode else 4
        g[0][15] = 15 if self.monitor else 4
        g[0][14] = 4
        dub_t = self.od["t"] if self.od else self.armed_od
        if dub_t is not None:
            for j in range(5):
                g[dub_t + 1][2 + j] = 15 if j == self.dub_slot else 4
        return g

    def key(self, x, y, down):
        self._od_advance(self._i())
        (self.held.add if down else self.held.discard)((x, y))
        if (x, y) == G_DELETE:
            if down:
                self.del_down, self.del_used = self.clock.now(), False
            else:
                if self.del_down is not None and not self.del_used and self.clock.now() - self.del_down >= 5.0:
                    for t in range(6):                   # the 5 s reset: pans to their lanes
                        self.centre[t] = False
                        self._reroute(t)
                self.del_down = None
            return
        if not down:
            return
        if self.del_down is not None:                    # DELETE + key
            self.del_used = True
            if x in (0, 1) and 1 <= y <= 6 and not self.rec and not self.od:
                self._stop(y - 1)
                self.takes[y - 1] = None
            return
        if y == 0:
            if (x, y) == G_MONITOR:
                self.monitor = not self.monitor
            elif (x, y) == G_FLOW:
                self.direct = not self.direct
            elif (x, y) == G_MODE:
                self.od_mode = not self.od_mode
            return
        if not 1 <= y <= 6:
            return
        t = y - 1
        if 2 <= x <= 6 and (self.armed_od == t or (self.od and self.od["t"] == t)):
            self.dub_slot = x - 2
            return
        if x not in (0, 1):
            return
        if t in self.rec:                               # a take runs on this track
            if x != self.rec[t][1]:
                if "lanes" not in self.fails:
                    self.rec[t] = (self.rec[t][0], x)   # lane switch during the take
            else:
                self._rec_stop(t)
            return
        if self.od and self.od["t"] == t:               # an overdub runs on this track
            if x != self.od["lane"]:
                self.od["lane"] = x
                self._set_lane(t, x)
            else:
                self._od_stop()
            return
        lane_now = None if self.centre[t] else self.lane[t]
        od = self.takes[t] is not None and (self.od_mode or (lane_now is not None and x != lane_now))
        if od:
            if self._od_start(t, x):
                self.armed_od = t
        else:
            self._rec_start(t, x)

    def tap(self, x, y, hold=0.03):
        self.key(x, y, True); self.idle(hold); self.key(x, y, False)

    # -- rig
    def reset(self):
        self.idle(0.01)
        for n in self.k:
            if n not in ("layout", "sample_rate", "samples", "cmd_ack"):
                self.k[n] = 0
        return True

    def ping(self, timeout=1.0):
        self.idle(0.01)
        return True

    def bootloader(self):
        pass

    def close(self):
        pass

    def cmd(self, op, track=0, arg=0, timeout=1.0):
        self.idle(0.01)
        self._od_advance(self._i())
        if track >= 6:
            return True
        if op == OVERDUB:
            self.od_mode = bool(arg & 1)
            if arg & 1:
                self.dub_slot = min((arg >> 1) & 7, 4)
        elif op == REC_START:
            if self.od_mode and self.takes[track] is not None:
                self._od_start(track, None)
            else:
                self._rec_start(track, None)
        elif op == REC_STOP:
            if self.od and self.od["t"] == track:
                self._od_stop()
            elif track in self.rec:
                self._rec_stop(track)
        elif op == PLAY and self.takes[track] is not None and not (self.od and self.od["t"] == track):
            self._start(track, self.takes[track])
        elif op == STOP and not (self.od and self.od["t"] == track):
            self._stop(track)
        elif op == PAN:
            self.centre[track] = arg == PAN_CENTRE
            if arg != PAN_CENTRE:
                self.lane[track] = 0 if arg < PAN_CENTRE else 1
            self._reroute(track)
        self.k["cmd_ack"] += 1
        return True

    def render(self, i0, n):
        """Card Out 2 over samples [i0, i0 + n)."""
        self._od_advance(i0 + n)
        lead = FS // 20
        x = sosfilt(self.IN_SOS, self.bus.get(i0 - lead, n + lead) +
                    10 ** (-84 / 20) * self.rng.standard_normal(n + lead))[lead:]
        if not self.monitor:
            x = x * 0.0
        play = np.zeros(n)
        for t, a, b, take, route, i_from in self.plays:
            if route not in ("both", 1):
                continue
            b = i0 + n if b is None else b
            lo, hi = max(a, i_from, i0), min(b, i0 + n)
            if lo < hi:
                play[lo - i0:hi - i0] += take[(np.arange(lo, hi) - a) % len(take)]
        if "quality" in self.fails:
            play += 10 ** (-30 / 20) * self.rng.standard_normal(n) * (play != 0)
        y = 10 ** (-12 / 20) * sosfilt(self.OUT_SOS, x + play) + 10 ** (-77 / 20) * self.rng.standard_normal(n)
        if "monitor" in self.fails and not any(p[2] is None for p in self.plays):
            y[n // 2] += 0.3                      # one click in every monitor capture
        return y

    def counters(self):
        self.idle(0.003)
        self._od_advance(self._i())
        self.k["samples"] = int(self.clock.now() * self.k["sample_rate"])
        if self.monkey_fail_at is not None and self.clock.now() > self.monkey_fail_at:
            self.k["rec_page_drops"] += 1
        if "cpu" in self.fails:
            self.k["seek_max_us"] = 30000
        else:
            self.k["seek_max_us"] = max(self.k["seek_max_us"], 1800)
            self.k["refill_max_us"] = max(self.k["refill_max_us"], 900)
        return dict(self.k)

    def cycles(self):
        self.idle(0.003)
        bad = "cpu" in self.fails
        return {"isr_max": 2400, "isr_avg": 1500, "mix_max": 900, "mix_avg": 600, "filt_max": 300,
                "filt_avg": 200, "work_max": 4000, "work_avg": 2500,
                "defer_underruns": 3 if bad else 0, "defer_min_level": 1 if bad else 6, "pwm_avg": 100}

    def core1(self):
        return {"io_pct": 12.0, "io_max_us": 900, "idle_call_us": 3, "iters": 1000, "seek_underruns": [0] * 6}


class FakeAudio:
    def __init__(self, card, clock, bus):
        self.card, self.clock, self.bus = card, clock, bus

    def run(self, sig, seconds, during=None):
        t0 = self.clock.now()
        i0, n = int(round(t0 * FS)), int(seconds * FS)
        self.bus.add(t0, np.asarray(sig[:n], np.float64))
        if during:
            during()                       # synchronous: moves the virtual clock
        end = t0 + seconds
        if self.clock.now() < end:
            self.clock.sleep(end - self.clock.now())
        return self.card.render(i0, n)

    @contextlib.contextmanager
    def tone_stream(self, amp=0.3, noise=0.05, f=1000):
        rng = np.random.default_rng(1)
        st = {"i0": int(round(self.clock.now() * FS)), "i1": 1 << 62,
              "fn": lambda t: amp * np.sin(2 * np.pi * f * t) + noise * rng.standard_normal(len(t))}
        self.bus.streams.append(st)
        try:
            yield
        finally:
            st["i1"] = int(round(self.clock.now() * FS))


# ------------------------------------------------------------------ session

class StageAbort(Exception):
    pass


def fmt(v):
    if isinstance(v, float):
        return f"{v:.1f}"
    if isinstance(v, tuple):
        return "[" + ", ".join(fmt(x) for x in v) + "]"
    return str(v)


class Session:
    def __init__(self, a, run_dir):
        self.a, self.run_dir = a, run_dir
        self.text = open(os.path.join(run_dir, "report.txt"), "w")
        self.firmwares = []
        self.card = None
        self.stage = None
        if a.dry_run:
            self.clock = VirtualClock()
            self.bus = FakeBus()
            self.card = FakeCard(self.clock, self.bus, a.dry_fail or (), a.rate or CARD_RATE)
            self.audio = FakeAudio(self.card, self.clock, self.bus)
        else:
            self.clock = RealClock()
            self.audio = None   # opened after the card connects

    # -- output
    def log(self, msg):
        print(msg, flush=True)
        self.text.write(msg + "\n")
        self.text.flush()

    def sleep(self, s):
        self.clock.sleep(s)

    def save(self, tag, x):
        if self.a.save_audio:
            np.save(os.path.join(self.run_dir, f"{self.fw['label']}-{self.stage}-{tag}.npy"), x.astype(np.float32))

    # -- results
    def measure(self, **kw):
        self.st["measure"].update(kw)

    def check(self, name, value, detail=""):
        key = f"{self.stage}.{name}"
        op, lim, what = LIMITS.get(key) or LIMITS[f"*.{name}"]
        if value is None and op != "==":
            ok = False
        elif op == "<=":
            ok = value <= lim
        elif op == ">=":
            ok = value >= lim
        elif op == "==":
            ok = value == lim or (key == "connect.sample_rate" and lim == 0)
        elif op == "range":
            ok = lim[0] <= value <= lim[1]
        elif op == "abs<=":
            ok = abs(value) <= lim
        else:
            raise ValueError(op)
        rec = {"check": name, "value": value, "op": op, "limit": lim, "pass": bool(ok), "what": what}
        if detail:
            rec["detail"] = detail
        self.st["checks"].append(rec)
        self.log(f"  {'ok  ' if ok else 'FAIL'} {name:24s} {fmt(value):>14s}  ({op} {fmt(lim)})"
                 + (f"  {detail}" if detail else ""))
        return ok

    # -- card helpers
    def counters(self, tries=3):
        for _ in range(tries):
            k = self.card.counters()
            if k:
                return k
            self.card.idle(0.2)
        return None

    def cmd(self, op, track=0, arg=0):
        ok = self.card.cmd(op, track, arg)
        if not ok:
            self.st["nacks"] += 1
            self.log(f"  warning: command {op} track {track} arg {arg} not acknowledged")
        return ok

    def led(self, xy):
        return self.card.leds[xy[1]][xy[0]]

    def ensure(self, xy, lit):
        """Tap a top-row toggle until its LED says `lit` (main.cpp draws it
        lit = on); False if it never does."""
        for _ in range(4):
            self.card.idle(0.6)
            if (self.led(xy) >= LIT) == lit:
                return True
            self.card.tap(*xy)
        self.card.idle(0.6)
        return (self.led(xy) >= LIT) == lit

    def stop_all(self):
        for t in range(6):
            self.cmd(STOP, t)
        self.card.idle(0.3)

    def prepare(self):
        """Known state: all stopped, Replace mode, filters open, pans centred,
        no loops, monitor on, Direct flow. Mono has no DEFAULTS command: the
        grid toggles are set from their LEDs."""
        self.card.idle(1.0)
        for t in range(6):
            self.cmd(STOP, t)
            self.cmd(LOOP, t, 0)
            self.cmd(LPF, t, LPF_OPEN)
            self.cmd(PAN, t, PAN_CENTRE)
        self.cmd(OVERDUB, 0, 0)
        ok = self.ensure(G_MONITOR, True) & self.ensure(G_FLOW, True) & self.ensure(G_MODE, False)
        self.card.idle(0.3)
        return ok

    def take(self, track, sig, seconds, start, length):
        """Record `track` from `start` for `length` s while sig plays, wait
        out the flush, stop the track (REC_STOP starts it playing).
        Returns the host-timed take length."""
        times = {}
        self.card.idle(0.2)

        def during():
            self.sleep(start)
            a = self.cmd(REC_START, track)
            times["a"] = self.clock.now()
            self.sleep(length)
            b = self.cmd(REC_STOP, track)
            times["b"] = self.clock.now()
            times["acks"] = a and b
        self.audio.run(sig, seconds, during)
        self.card.idle(TAKE_GAP)
        self.cmd(STOP, track)
        self.card.idle(0.3)
        return times["b"] - times["a"]

    def play(self, track, seconds):
        """Stop every track, play one at 1x with the filter open, capture."""
        self.stop_all()
        self.cmd(PAN, track, PAN_CENTRE)
        self.cmd(LPF, track, LPF_OPEN)
        self.cmd(PLAY, track, SPEED_1X)
        x = self.audio.run(np.zeros(1, np.float32), seconds)
        self.cmd(STOP, track)
        self.card.idle(0.3)
        return x

    def underruns(self, k):
        return sum(k.get(f"underruns_t{t}", 0) for t in range(6))

    # -- stages
    def s_connect(self):
        k = self.counters()
        self.check("counters", k is not None)
        if not k:
            raise StageAbort("no counters reply: not a perf build, or not in grid mode")
        self.measure(sample_rate=k["sample_rate"], layout=k["layout"], counters=k)
        self.check("sample_rate", k["sample_rate"])
        self.check("layout", k["layout"])
        uf2 = self.fw["uf2"] or self.a.fw
        if uf2:
            v = uf2_version(uf2, self.a.version)
            self.measure(uf2=uf2, fw_version=v)
            self.check("fw_version", v, os.path.basename(uf2))
        else:
            self.log("  (firmware version not checked: the rig doesn't report it; pass --fw <the UF2 on the card>)")
        self.check("grid_state", self.prepare())

    def measure_monitor(self):
        """Live monitor through the card, no track playing."""
        m = {}
        x = self.audio.run(np.zeros(1, np.float32), 3.0)[FS // 2:int(2.8 * FS)]
        self.save("mon_silence", x)
        m["silence_dbfs"] = round(rms_db(band(x, *BAND)), 1)
        m["silence_hf_dbfs"] = round(rms_db(band(x, *HF_BAND)), 1)
        for name, amp in LEVELS:
            x = self.audio.run(tone(amp, 1000, 4.0), 4.0)[FS // 2:int(3.8 * FS)]
            self.save(f"mon_1k_{name}", x)
            m[f"level_{name}_dbfs"] = round(rms_db(x), 1)
            m[f"sinad_{name}_db"] = round(sinad(x, 1000), 1)
        x = self.audio.run(sweep_signal(), 6.0)
        self.save("mon_sweep", x)
        m["resp"] = response(x)
        x = self.audio.run(tone(0.5, 1000, 5.6), 5.6)[FS // 4:int(5.35 * FS)]
        self.save("mon_steady", x)
        m["glitch"] = glitch_scan(x, 1000)
        return m

    def s_monitor(self):
        self.stop_all()
        self.ensure(G_MONITOR, True)
        m = self.measure_monitor()
        self.fw["monitor"] = m
        self.measure(**m)
        if m["level_m1_dbfs"] < -60:
            self.log("  monitor silent: the input monitor is off (grid col 15), Knob X is at 0, "
                     "or nothing reaches In 2")
        for k in ("silence_dbfs", "silence_hf_dbfs", "level_m1_dbfs", "sinad_m1_db", "sinad_m21_db", "sinad_m41_db"):
            self.check(k, m[k])
        for f in ("4k", "8k", "10k"):
            self.check(f"resp_{f}_db", m["resp"][str(int(f[:-1]) * 1000)])
        g = m["glitch"]
        self.check("glitch_ms", g["count"], f"at ms {g['at_ms']}" if g["count"] else "")

    def s_tracks(self):
        self.stop_all()
        self.cmd(OVERDUB, 0, 0)
        k0 = self.counters()
        for i, f in enumerate(TRACK_FREQS):
            n = self.take(i, tone(0.5, f, 4.0), 4.0, 0.5, 3.0)
            self.log(f"  take t{i + 1} {f} Hz: {n:.2f} s")
        got = []
        for i, f in enumerate(TRACK_FREQS):
            x = self.play(i, 2.5)[FS // 4:]
            self.save(f"t{i + 1}", x)
            pf, lv = peak_freq(x), rms_db(x)
            good = abs(pf - f) < 20 and lv > -40
            got.append({"track": i + 1, "expect_hz": f, "got_hz": round(pf, 1), "level_dbfs": round(lv, 1), "ok": good})
            self.log(f"  play t{i + 1}: expect {f} Hz, got {pf:.0f} Hz at {lv:.1f} dBFS {'' if good else '<- WRONG'}")
        k1 = self.counters()
        self.measure(playback=got)
        self.check("own_tone", sum(g["ok"] for g in got))
        self.check("underruns", None if not (k0 and k1) else self.underruns(k1) - self.underruns(k0))

    def s_quality(self):
        mon = self.fw.get("monitor")
        self.stop_all()
        if mon is None:
            self.log("  measuring the monitor first (monitor stage not run)")
            mon = self.fw["monitor"] = self.measure_monitor()
        k0 = self.counters()
        self.cmd(OVERDUB, 0, 0)
        # tracks 1..5: sweep, silence, 1 kHz at three levels; track 6: steady tone for the glitch scan
        sigs = [("sweep", sweep_signal()), ("silence", np.zeros(1, np.float32))] + \
               [(f"1k_{n}", tone(a, 1000, 5.5)) for n, a in LEVELS]
        lens = {}
        for i, (name, s) in enumerate(sigs):
            lens[name] = self.take(i, s, 5.8, 0.3, 4.9)
            self.log(f"  take t{i + 1} {name}: {lens[name]:.2f} s")
        lens["steady"] = self.take(5, tone(0.5, 1000, 7.0), 7.0, 0.5, 5.5)
        self.log(f"  take t6 steady 1 kHz: {lens['steady']:.2f} s")

        p = {}
        # sweep: capture over two loop periods, analyse exactly one
        x = self.play(0, 2 * lens["sweep"] + 2.0)[FS // 4:]
        self.save("play_sweep", x)
        per = loop_period(x, lens["sweep"])
        p["sweep_period_s"] = round(per / FS, 3)
        p["resp"] = response(x[:per])
        x = self.play(1, 4.5)[FS // 4:int(4.3 * FS)]
        self.save("play_silence", x)
        p["silence_dbfs"] = round(rms_db(band(x, *BAND)), 1)
        p["silence_hf_dbfs"] = round(rms_db(band(x, *HF_BAND)), 1)
        for j, (name, _) in enumerate(LEVELS):
            x = self.play(2 + j, 4.5)[FS // 4:int(4.3 * FS)]
            self.save(f"play_1k_{name}", x)
            p[f"level_{name}_dbfs"] = round(rms_db(x), 1)
            p[f"sinad_{name}_db"] = round(sinad(x, 1000), 1)
        x = self.play(5, 5.6)[FS // 4:int(5.3 * FS)]
        self.save("play_steady", x)
        p["glitch"] = glitch_scan(x, 1000)
        k1 = self.counters()
        self.measure(playback=p, monitor=mon, take_s=lens)

        self.check("sinad_m1_db", p["sinad_m1_db"])
        self.check("sinad_m21_db", p["sinad_m21_db"])
        self.check("sinad_m1_loss_db", round(mon["sinad_m1_db"] - p["sinad_m1_db"], 1),
                   f"monitor {mon['sinad_m1_db']} play {p['sinad_m1_db']}")
        self.check("noise_rise_db", round(p["silence_dbfs"] - mon["silence_dbfs"], 1),
                   f"monitor {mon['silence_dbfs']} play {p['silence_dbfs']} dBFS")
        self.check("noise_hf_rise_db", round(p["silence_hf_dbfs"] - mon["silence_hf_dbfs"], 1),
                   f"monitor {mon['silence_hf_dbfs']} play {p['silence_hf_dbfs']} dBFS")
        self.check("level_m1_diff_db", round(p["level_m1_dbfs"] - mon["level_m1_dbfs"], 1))
        diffs = {c: round(p["resp"][c] - mon["resp"][c], 2) for c in p["resp"] if int(c) <= RESP_CHECK_MAX}
        worst = max(diffs, key=lambda c: abs(diffs[c]))
        self.measure(resp_diff=diffs)
        self.check("resp_diff_db", diffs[worst], f"at {worst} Hz")
        g = p["glitch"]
        self.check("glitch_ms", g["count"], f"at ms {g['at_ms']}" if g["count"] else "")
        self.check("underruns", None if not (k0 and k1) else self.underruns(k1) - self.underruns(k0))

    def s_flash(self):
        """Back-to-back 6.2 s takes on every track, twice, while a 1 kHz
        tone + noise plays in: record page drops, underruns, the card
        answering, and every track playing the tone at the end."""
        self.stop_all()
        self.cmd(OVERDUB, 0, 0)
        k0 = self.counters()
        if not k0:
            raise StageAbort("no counters before the stress")
        answered = 0
        rows = []
        with self.audio.tone_stream():
            for rnd in range(2):
                for t in range(6):
                    self.cmd(REC_START, t)
                    self.card.idle(6.2)
                    self.cmd(REC_STOP, t)
                    self.card.idle(TAKE_GAP)
                    self.cmd(STOP, t)
                    k = self.counters()
                    answered += k is not None
                    row = {"round": rnd + 1, "track": t + 1}
                    if k:
                        row.update(rec_page_drops=k["rec_page_drops"] - k0["rec_page_drops"],
                                   page_ring_max=k["page_ring_max"], prog_max_us=k["flash_program_max_us"],
                                   erase_max_us=k["flash_erase_max_us"], erase_holds=k["erase_holds"],
                                   erase_forced=k["erase_forced"])
                    rows.append(row)
                    self.log(f"  round {rnd + 1} t{t + 1}: " + ("NO REPLY" if not k else
                             f"drops {row['rec_page_drops']} ring_max {row['page_ring_max']} "
                             f"prog_max {row['prog_max_us']} us erase_max {row['erase_max_us']} us "
                             f"holds {row['erase_holds']} forced {row['erase_forced']}"))
        played = 0
        for t in range(6):
            x = self.play(t, 2.0)[FS // 4:]
            pf, lv = peak_freq(x), rms_db(x)
            ok = abs(pf - 1000) < 20 and lv > -40
            played += ok
            self.log(f"  play t{t + 1}: {pf:.0f} Hz at {lv:.1f} dBFS{'' if ok else ' <- WRONG'}")
        k1 = self.counters()
        self.measure(takes=rows)
        d = (lambda n: None if not k1 else k1[n] - k0[n])
        self.check("rec_page_drops", d("rec_page_drops"))
        self.check("underruns", None if not k1 else self.underruns(k1) - self.underruns(k0))
        self.check("answered", answered)
        self.check("played", played)

    def s_overdub(self):
        """Overdub records every loop. Track 1 gets a 3 s take of tone A; it
        plays from the start, Overdub mode goes on at dub 50 %, REC_START
        overdubs it (from the next wrap) while tone B plays for OD_LOOPS
        loops; the record stop comes halfway through the next loop, whose
        pass runs on to the wrap without input and commits. So OD_LOOPS + 1
        passes. Each loop plays what the pass before it left: tone A 6 dB
        lower every loop. Then the track plays alone: tone B in it, no
        glitch before the record stop's point."""
        self.stop_all()
        self.cmd(OVERDUB, 0, 0)
        k0 = self.counters()
        if not k0:
            raise StageAbort("no counters before the overdub")
        times = {}
        self.card.idle(0.2)

        def base():
            self.sleep(0.5)
            self.cmd(REC_START, 0)
            times["a"] = self.clock.now()
            self.sleep(3.0)
            self.cmd(REC_STOP, 0)
            times["b"] = self.clock.now()
        self.audio.run(tone(0.5, OD_TONE_A, 4.0), 4.0, base)
        self.card.idle(TAKE_GAP)
        self.cmd(STOP, 0)
        L = times["b"] - times["a"]            # host-timed loop length
        self.cmd(PAN, 0, PAN_CENTRE)
        self.cmd(LPF, 0, LPF_OPEN)
        self.cmd(OVERDUB, 0, 1 | (OD_DUB_SLOT << 1))
        k1 = self.counters()

        t_play = 0.2
        t_rs, t_st = t_play + 0.4 * L, t_play + (OD_LOOPS + 1.5) * L
        secs = t_play + (OD_LOOPS + 3) * L
        sig = np.zeros(int(secs * FS), np.float32)
        b0, b1 = int((t_rs - 0.1) * FS), int(t_st * FS)
        sig[b0:b1] = tone(0.2, OD_TONE_B, (b1 - b0) / FS)[:b1 - b0]
        ev = {}

        def during():
            t0 = self.clock.now()
            self.sleep(t_play)
            self.cmd(PLAY, 0, SPEED_1X)
            ev["play"] = self.clock.now() - t0
            self.sleep(t_rs - (self.clock.now() - t0))
            self.cmd(REC_START, 0)
            self.sleep(t_st - (self.clock.now() - t0))
            self.cmd(REC_STOP, 0)
            ev["stop"] = self.clock.now() - t0
        # the monitor would put tone B on Out 2 live: off for the session
        mon = self.ensure(G_MONITOR, False)
        x = self.audio.run(sig, secs, during)
        self.save("od_session", x)
        self.card.idle(0.5 + TAKE_GAP)
        k2 = self.counters()

        tb = ev["play"]
        lv = []
        for j in range(OD_LOOPS + 3):
            lo, hi = int((tb + (j + 0.1) * L) * FS), int((tb + (j + 0.4) * L) * FS)
            if hi > len(x):
                break
            lv.append(round(rms_db(band(x[lo:hi], OD_TONE_A / 1.25, OD_TONE_A * 1.25)), 1))
        drops = [round(lv[j] - lv[j + 1], 1) for j in range(1, len(lv) - 1)]
        heard = sum(4.0 <= d <= 8.0 for d in drops)

        y = self.play(0, 0.42 * L)[FS // 4:]
        self.save("od_after", y)
        tb_db = round(rms_db(band(y, OD_TONE_B / 1.25, OD_TONE_B * 1.25)), 1)
        g = glitch_scan(y, OD_TONE_B)
        self.cmd(OVERDUB, 0, 0)
        self.ensure(G_MONITOR, True)

        d = (lambda n: None if not (k1 and k2) else k2[n] - k1[n])
        self.measure(loop_s=round(L, 3), tone_a_db_per_loop=lv, tone_a_drops_db=drops, events=ev,
                     monitor_off=mon, od_ring_max=None if not k2 else k2["od_ring_max"],
                     page_ring_max=None if not k2 else k2["page_ring_max"])
        self.log(f"  loop {L:.2f} s; tone A per loop {lv} dBFS; drops {drops} dB")
        self.check("passes", d("od_passes"))
        self.check("commits", d("od_commits"))
        self.check("junctions", d("od_junctions"))
        self.check("od_starves", d("od_starves"))
        self.check("od_overflows", d("od_overflows"))
        self.check("rec_page_drops", d("rec_page_drops"))
        self.check("underruns", None if not (k0 and k2) else self.underruns(k2) - self.underruns(k0))
        self.check("loops_heard", heard, f"drops {drops} dB")
        self.check("tone_b_db", tb_db)
        self.check("glitch_ms", g["count"], f"at ms {g['at_ms']}" if g["count"] else "")

    # -- lanes (lanetest3.py steps 1-8)
    def lane_run(self, seconds, tones=(), events=(), windows=()):
        """One capture of `seconds`: tones [(t0, t1, f, amp)] into In 2,
        events [(t, fn)] run at their times (grid keys), windows
        {name: (t0, t1, f)} measured as band levels on Out 2 (dBFS)."""
        sig = np.zeros(int(seconds * FS), np.float32)
        for t0, t1, f, amp in tones:
            a, b = int(t0 * FS), min(len(sig), int(t1 * FS))
            sig[a:b] = tone(amp, f, (b - a) / FS + 1.0)[:b - a]
        evs = sorted(events, key=lambda e: e[0])

        def during():
            t0 = self.clock.now()
            for t, fn in evs:
                self.sleep(t - (self.clock.now() - t0))
                fn()
        x = self.audio.run(sig, seconds, during if evs else None)
        self.save(f"lanes_{len(self.st['measure'])}", x)
        return {name: band_db(x[int(a * FS):int(b * FS)], f) for name, (a, b, f) in windows.items()}

    def delete_tap(self, x, y):
        c = self.card
        c.key(*G_DELETE, True); c.idle(0.15)
        c.tap(x, y, 0.06); c.idle(0.15)
        c.key(*G_DELETE, False); c.idle(0.5)

    def s_lanes(self):
        """Mono lane rules on the grid (lanetest3.py): arm col 0 = Out 1,
        col 1 = Out 2; a lane switch during a take; an overdub armed with
        the other lane's key moves the track (Overdub mode, and in Replace
        mode too), the own lane's key replaces. Only Out 2 is captured."""
        c = self.card
        F1, F2, FOD, F8 = 1000.0, 700.0, 1500.0, 1200.0
        tap = (lambda x, y: (lambda: c.tap(x, y)))
        self.stop_all()
        k0 = self.counters()
        # the 5 s DELETE reset: pans hard to their lanes, speed 1x, levels unity, no loops
        c.key(*G_DELETE, True); c.idle(5.6); c.key(*G_DELETE, False); c.idle(1.0)
        setup = self.ensure(G_MONITOR, False) & self.ensure(G_FLOW, True) & self.ensure(G_MODE, False)
        self.check("setup", setup)
        self.delete_tap(0, 1)
        self.delete_tap(0, 2)
        r = {}
        r.update(self.lane_run(1.0, windows={"silence_out2_db": (0.0, 1.0, F1)}))

        # 1. empty track 2 armed on col 1 records and plays on Out 2
        r.update(self.lane_run(7.1, [(0.4, 3.6, F2, 0.3)], [(0.0, tap(1, 2)), (3.6, tap(1, 2))],
                               {"t2_col1_out2_db": (6.1, 7.1, F2)}))
        # 2. empty track 1 armed on col 0 plays on Out 1 (silent on Out 2)
        r.update(self.lane_run(7.1, [(0.4, 3.6, F1, 0.3)], [(0.0, tap(0, 1)), (3.6, tap(0, 1))],
                               {"t1_col0_out2_db": (6.1, 7.1, F1)}))
        # 3. lane switch during a take: col 0, then col 1 while recording -> Out 2
        self.delete_tap(0, 1)
        r.update(self.lane_run(7.1, [(0.4, 3.6, F1, 0.3)],
                               [(0.0, tap(0, 1)), (1.4, tap(1, 1)), (3.6, tap(1, 1))],
                               {"t1_switch_to_col1_out2_db": (6.1, 7.1, F1)}))
        # 4-5. Overdub mode: the other key (col 0) moves the track to Out 1; dub 90 %;
        # col 1 during the overdub brings it back to Out 2 with the overdubbed tone
        leds = {}

        def snap(name, xy=None, row=None):
            def f():
                g = c.leds
                leds[name] = g[xy[1]][xy[0]] if xy else [g[row][x] for x in range(2, 7)]
            return f
        r.update(self.lane_run(14.6, [(1.1, 9.5, FOD, 0.1)],
                               [(0.0, tap(*G_MODE)), (0.5, snap("od_mode_led", G_MODE)), (0.52, tap(0, 1)),
                                (0.8, snap("dub_before", row=1)), (0.82, tap(5, 1)), (1.1, snap("dub_after", row=1)),
                                (6.5, tap(1, 1)), (9.5, tap(1, 1)), (14.0, tap(*G_MODE)),
                                (14.5, snap("replace_led", G_MODE))],
                               {"od_col0_out2_db": (5.5, 6.5, F1), "od_switch_col1_out2_db": (8.5, 9.5, F1),
                                "od_switch_col1_out2_od_db": (8.5, 9.5, FOD)}))
        # 6-8. Replace mode, track 1 on Out 2: the other key (col 0) overdubs and moves it;
        # the other key again (col 1, no input) moves it back with the old audio; the own
        # key (col 1) replaces it. The new take gets its own tone F8: track 2 (step 1)
        # still loops F2 on Out 2, and a second F2 at the same level summed with it at
        # whatever phase the two loops meet (card run 1: -52 dBFS, near cancellation)
        r.update(self.lane_run(27.3, [(0.3, 5.7, F2, 0.1), (20.5, 23.7, F8, 0.3)],
                               [(0.0, tap(0, 1)), (0.3, snap("replace_od_dub_keys", row=1)), (5.7, tap(0, 1)),
                                (10.2, tap(1, 1)), (15.6, tap(1, 1)), (20.1, tap(1, 1)), (23.7, tap(1, 1))],
                               {"rep_od_col0_out2_db": (4.7, 5.7, F1), "rep_od_col1_out2_db": (14.6, 15.6, F1),
                                "rep_own_old_out2_db": (26.2, 27.2, F1), "rep_own_new_out2_db": (26.2, 27.2, F8)}))
        k1 = self.counters()
        self.measure(levels=r, leds=leds)
        for name, v in r.items():
            self.log(f"  {name:28s} {v:6.1f} dBFS")
        self.log(f"  leds {leds}")
        loud = (lambda v: v > LOUD_DB)
        quiet = (lambda v: v < QUIET_DB)
        da = leds.get("dub_after") or [0] * 5
        dk = leds.get("replace_od_dub_keys") or [0] * 5
        self.check("s1_col1_out2", loud(r["t2_col1_out2_db"]), f"{r['t2_col1_out2_db']} dBFS")
        self.check("s2_col0_not_out2", quiet(r["t1_col0_out2_db"]), f"{r['t1_col0_out2_db']} dBFS")
        self.check("s3_switch_out2", loud(r["t1_switch_to_col1_out2_db"]), f"{r['t1_switch_to_col1_out2_db']} dBFS")
        self.check("s4_od_col0_off_out2", quiet(r["od_col0_out2_db"]), f"{r['od_col0_out2_db']} dBFS")
        self.check("s4_od_mode_led", leds.get("od_mode_led", 0) >= LIT, f"led {leds.get('od_mode_led')}")
        self.check("s4_dub_key", da[3] >= LIT and all(v < LIT for j, v in enumerate(da) if j != 3), f"keys {da}")
        self.check("s5_col1_out2", loud(r["od_switch_col1_out2_db"]), f"{r['od_switch_col1_out2_db']} dBFS")
        self.check("s5_od_tone_out2", loud(r["od_switch_col1_out2_od_db"]), f"{r['od_switch_col1_out2_od_db']} dBFS")
        self.check("s5_replace_led", leds.get("replace_led", 15) < LIT, f"led {leds.get('replace_led')}")
        self.check("s6_dub_keys", sum(v >= LIT for v in dk) == 1, f"keys {dk}")
        self.check("s6_rep_od_off_out2", quiet(r["rep_od_col0_out2_db"]), f"{r['rep_od_col0_out2_db']} dBFS")
        self.check("s7_rep_od_out2_kept", loud(r["rep_od_col1_out2_db"]), f"{r['rep_od_col1_out2_db']} dBFS")
        self.check("s8_own_old_gone", quiet(r["rep_own_old_out2_db"]), f"{r['rep_own_old_out2_db']} dBFS")
        self.check("s8_own_new_out2", loud(r["rep_own_new_out2_db"]), f"{r['rep_own_new_out2_db']} dBFS")
        d = (lambda n: None if not (k0 and k1) else k1[n] - k0[n])
        self.check("underruns", None if not (k0 and k1) else self.underruns(k1) - self.underruns(k0))
        self.check("rec_page_drops", d("rec_page_drops"))
        self.prepare()                      # pans centred, monitor on again

    def s_cpu(self):
        import cpu
        from bench import clean
        rows = []
        for name, sp, lpf in cpu.LOADS:
            clean(self.card)
            self.card.reset()
            self.card.idle(0.3)
            if sp is not None:
                for t in range(6):
                    self.cmd(LPF, t, lpf)
                    self.cmd(PLAY, t, sp)
            self.card.idle(self.a.cpu_seconds)
            y, k, c1 = self.card.cycles(), self.counters(), self.card.core1()
            clean(self.card)
            if not y or not k:
                rows.append({"load": name, "error": "no cycles / counters reply"})
                self.log(f"  {name:22s} no cycles / counters reply")
                continue
            us = lambda v: round(v / 192, 1)  # noqa: E731
            r = {"load": name, "isr_max_us": us(y["isr_max"]), "isr_avg_us": us(y["isr_avg"]),
                 "work_max_us": us(y["work_max"]), "work_avg_us": us(y["work_avg"]),
                 "load_us": us(y["isr_avg"] + y["work_avg"]), "defer_underruns": y["defer_underruns"],
                 "defer_min_level": y["defer_min_level"], "ring_underruns": self.underruns(k),
                 "seek_max_us": k["seek_max_us"], "refill_max_us": k["refill_max_us"],
                 "rec_page_drops": k["rec_page_drops"],
                 "core1_io_pct": None if not c1 else round(c1["io_pct"], 1),
                 "core1_io_max_us": None if not c1 else c1["io_max_us"],
                 "seek_underruns": None if not c1 else list(c1["seek_underruns"])}
            rows.append(r)
            self.log(f"  {name:22s} load {r['load_us']:5.1f} us  isr max {r['isr_max_us']:5.1f}  "
                     f"work max {r['work_max_us']:5.1f}  dac underruns {r['defer_underruns']}  "
                     f"min level {r['defer_min_level']}  ring underruns {r['ring_underruns']}  "
                     f"seek max {r['seek_max_us']} us  refill max {r['refill_max_us']} us")
        self.measure(loads=rows)
        good = [r for r in rows if "error" not in r]
        full = len(good) == len(rows)

        def worst(key, f=max):
            return f((r[key] for r in good), default=None) if full else None
        self.check("defer_underruns", worst("defer_underruns"))
        self.check("defer_min_level", worst("defer_min_level", min))
        self.check("ring_underruns", None if not full else sum(r["ring_underruns"] for r in good))
        self.check("seek_max_us", worst("seek_max_us"))
        self.check("refill_max_us", worst("refill_max_us"))
        self.check("rec_page_drops", None if not full else sum(r["rec_page_drops"] for r in good))

    def s_monkey(self):
        import monkey as mk
        mk.OUT_CH, mk.IN_CH = self.a.out_ch, self.a.in_ch
        self.stop_all()
        k0 = self.counters()
        seed = self.a.monkey_seed if self.a.monkey_seed is not None else int(time.time()) % 100000
        mdir = os.path.join(self.run_dir, f"monkey-{self.fw['label']}")
        os.makedirs(mdir, exist_ok=True)
        clock = self.clock if self.a.dry_run else mk.RealClock()
        m = mk.Monkey(self.card, clock, random.Random(seed), seed, mdir, fail_overruns=False)
        check = mk.AudioCheck(m.log, save_dir=mdir)
        audio = (mk.FakeAudio(check, random.Random(seed + 2), click_p=0.0) if self.a.dry_run
                 else mk.M6Audio(check, "sine"))
        m.attach_audio(audio)
        if self.a.dry_run and "monkey" in self.card.fails:
            self.card.monkey_fail_at = self.clock.now() + 30.0
        self.log(f"  monkey: seed {seed}, {self.a.monkey} min, log {mdir}/actions.jsonl")
        failure = None
        forced = (0, 0)
        audio.start()
        try:
            # first, from the known state: two overdubs that must commit
            # while other tracks play at 4x (the random run has more, but a
            # take or overdub the monkey left running there refuses them)
            m.last_ok = m.clock.now()
            m.poll()
            for _ in range(2):
                m.g_od_4x()
            forced = (m.od4x_ok, m.od4x_n)
            m.run(self.a.monkey)
        except mk.Failure as e:
            failure = str(e)
            m.log("fail", msg=failure)
            m.print_last()
        finally:
            try:
                m.release_all()
            except Exception:
                pass
            audio.stop()
            m.log_f.close()
        self.card.monkey_fail_at = None
        k1 = self.counters()
        self.measure(seed=seed, actions=m.n_actions, seconds=round(m.t(), 1),
                     warnings=m.n_warn + check.warnings, log=os.path.join(mdir, "actions.jsonl"),
                     od_4x_sessions=m.od4x_n, od_4x_commits=m.od4x_ok,
                     clicks_isolated=check.clicks_isolated, clicks_at_keys=check.clicks_expected,
                     clicks_keeping_time=check.clicks_periodic, clicks_in_patterns=check.clicks_pattern,
                     smooth_changes=check.clicks_smooth, cluster_parts=check.clicks_cluster,
                     clicks_on_loud_crests=check.clicks_knee, content_changes=check.changes,
                     seek_max_us=None if not k1 else k1["seek_max_us"],
                     refill_max_us=None if not k1 else k1["refill_max_us"])
        self.log(f"  audio: {check.summary()}")
        self.log(f"  overdubs with tracks at 4x: {m.od4x_ok}/{m.od4x_n} committed")
        self.check("failure", failure)
        if forced[1]:
            self.check("od_4x_commits", forced[0], f"of {forced[1]} from the known state; "
                       f"{m.od4x_ok - forced[0]}/{m.od4x_n - forced[1]} in the random run")
        self.check("underruns", None if not (k0 and k1) else self.underruns(k1) - self.underruns(k0))
        # the monkey's settings (a muted track, the monitor off, ...) would be
        # saved and reloaded: back to the known state, and let the autosave run
        self.card.ping(5.0)
        self.prepare()
        self.card.idle(5.0)

    # -- driver
    def run_stage(self, name):
        self.stage = name
        self.st = self.fw["stages"][name] = {"measure": {}, "checks": [], "nacks": 0}
        self.log(f"== {self.fw['label']}: {name}")
        t0 = time.time()
        err = None
        try:
            getattr(self, f"s_{name}")()
        except StageAbort as e:
            err = str(e)
        except KeyboardInterrupt:
            raise
        except Exception as e:
            err = f"{type(e).__name__}: {e}"
            self.st["traceback"] = traceback.format_exc()
            self.log(self.st["traceback"].rstrip())
        if err:
            self.check("error", err)
        if self.st["nacks"]:
            self.check("cmd_acks", self.st["nacks"])
        alive = self.counters() is not None
        self.check("responsive", alive)
        self.st["seconds"] = round(time.time() - t0, 1)
        return alive

    def connect(self):
        if self.a.dry_run:
            self.log("dry run: fake card, fake audio, virtual time")
            return
        if self.a.no_cycle:
            self.card = rig.connect(30)
        else:
            self.card = rig.wait_power_cycle(900, self.log)
        self.log(f"connected to {rig.find_port()}")
        self.audio = M6Audio(self.a.device, self.a.out_ch, self.a.in_ch)

    def run(self, stages):
        self.connect()
        for uf2 in (self.a.flash or [None]):
            label = os.path.splitext(os.path.basename(uf2))[0] if uf2 else "card"
            self.fw = {"label": label, "uf2": uf2, "stages": {}}
            self.firmwares.append(self.fw)
            if uf2:
                self.log(f"== flashing {uf2}")
                if not self.a.dry_run:
                    self.card = rig.flash_uf2(self.card, uf2)
                self.log("   reconnected")
            for name in stages:
                if not self.run_stage(name):
                    self.log(f"card stopped answering after {name}: skipping the rest for {label}")
                    break

    # -- report
    def report(self):
        rows = [(fw["label"], stage, c) for fw in self.firmwares for stage, st in fw["stages"].items()
                for c in st["checks"]]
        passed = all(c["pass"] for _, _, c in rows) and bool(rows)
        multi = len(self.firmwares) > 1
        self.log("")
        self.log("== summary")
        head = (f"{'firmware':16s} " if multi else "") + f"{'stage':8s} {'check':24s} {'value':>14s}  {'limit':16s} result"
        self.log(head)
        self.log("-" * len(head))
        for label, stage, c in rows:
            lim = f"{c['op']} {fmt(c['limit'])}"
            self.log((f"{label[:16]:16s} " if multi else "") +
                     f"{stage:8s} {c['check']:24s} {fmt(c['value'])[:14]:>14s}  {lim:16s} {'pass' if c['pass'] else 'FAIL'}")
        n_fail = sum(not c["pass"] for _, _, c in rows)
        self.log("-" * len(head))
        self.log(f"{'PASS' if passed else 'FAIL'}: {len(rows) - n_fail}/{len(rows)} checks passed; report {self.run_dir}")
        with open(os.path.join(self.run_dir, "report.json"), "w") as f:
            json.dump({"time": time.strftime("%Y-%m-%d %H:%M:%S"), "args": vars(self.a), "passed": passed,
                       "limits": {k: [v[0], v[1], v[2]] for k, v in LIMITS.items()},
                       "firmwares": self.firmwares}, f, indent=1, default=_json)
        self.text.close()
        return passed


def _json(o):
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, np.ndarray):
        return o.tolist()
    return str(o)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--flash", action="append", metavar="UF2",
                    help="reflash through the rig bootloader first; repeat to chain firmwares")
    ap.add_argument("--fw", metavar="UF2", help="the UF2 already on the card (firmware version check)")
    ap.add_argument("--version", default="1.3.3", help="expected firmware version in the UF2")
    ap.add_argument("--only", default="", help=f"comma list of stages ({','.join(STAGES[1:])}); connect always runs")
    ap.add_argument("--monkey", type=float, default=0, metavar="MIN", help="add a monkey stage of MIN minutes")
    ap.add_argument("--monkey-seed", type=int)
    ap.add_argument("--rate", type=int, default=CARD_RATE, help="expected firmware sample rate (0 = any)")
    ap.add_argument("--device", default="M6", help="audio device name")
    ap.add_argument("--out-ch", type=int, default=2, help="device output index feeding card In 2")
    ap.add_argument("--in-ch", type=int, default=4, help="device input index fed by card Out 2")
    ap.add_argument("--cpu-seconds", type=float, default=8.0, help="seconds per cpu.py load")
    ap.add_argument("--no-cycle", action="store_true", help="connect without waiting for a power cycle")
    ap.add_argument("--save-audio", action="store_true", help="save every capture as .npy")
    ap.add_argument("--dry-run", action="store_true", help="fake card and audio, virtual time")
    ap.add_argument("--dry-fail", action="append", choices=DRY_FAILS, help="dry run: break this stage")
    ap.add_argument("--runs-dir", default=os.path.join(HERE, "runs"))
    a = ap.parse_args(argv)

    LIMITS["connect.sample_rate"] = ("==", a.rate, LIMITS["connect.sample_rate"][2])
    LIMITS["connect.fw_version"] = ("==", a.version, LIMITS["connect.fw_version"][2])
    only = [s.strip() for s in a.only.split(",") if s.strip()]
    bad = [s for s in only if s not in STAGES]
    if bad:
        ap.error(f"unknown stage(s) {bad}; stages: {STAGES}")
    stages = [s for s in STAGES if s == "connect" or not only or s in only]
    if not a.monkey:
        stages = [s for s in stages if s != "monkey"]
    elif only and "monkey" not in only:
        stages.append("monkey")

    base = os.path.join(a.runs_dir, time.strftime("%Y%m%d-%H%M%S") + "-cardtest" + ("-dry" if a.dry_run else ""))
    run_dir, n = base, 1
    while os.path.exists(run_dir):
        run_dir, n = f"{base}-{n}", n + 1
    os.makedirs(run_dir)
    s = Session(a, run_dir)
    s.log(f"cardtest (Mono): stages {','.join(stages)}" + (f"; firmwares {a.flash}" if a.flash else ""))
    try:
        s.run(stages)
    except KeyboardInterrupt:
        s.log("interrupted")
    except SystemExit as e:
        s.log(f"aborted: {e}")
        if not s.firmwares:
            s.firmwares.append({"label": "card", "uf2": None, "stages": {"connect": {
                "measure": {}, "nacks": 0, "checks": [{"check": "error", "value": str(e), "op": "==",
                                                        "limit": None, "pass": False, "what": "connect"}]}}})
    finally:
        try:
            if s.card is not None and not a.dry_run:
                for t in range(6):
                    s.card.cmd(STOP, t)
        except Exception:
            pass
    return 0 if s.report() else 1


if __name__ == "__main__":
    sys.exit(main())
