#!/usr/bin/env python3
"""MLRws card test: one full hardware session after one power cycle.

Waits for the card's USB port to drop and come back (power-cycle the module
when asked), connects at once (the rig port only works right after boot),
optionally reflashes through the rig bootloader, then runs the stages below
and writes report.json + report.txt to tools/rig/runs/<time>-cardtest/.

  cardtest.py                              # all stages on the firmware on the card
  cardtest.py --flash a.uf2 --flash b.uf2  # same stages on each firmware in turn
  cardtest.py --only monitor,quality       # connect always runs
  cardtest.py --monkey 10                  # add 10 minutes of monkey testing
  cardtest.py --dry-run [--dry-fail cpu]   # fake card and audio, virtual time

Stages: connect, monitor, tracks, quality, flash, overdub, cpu, monkey (only
with --monkey). Pass/fail limits are in LIMITS below. Exit code 1 on any
failure.

Audio: a MOTU M6 (48 kHz). M6 output --out-ch feeds card In 2, card Out 2
comes back on M6 input --in-ch (0-based). The loop loses about 12 dB.
Recording overwrites all six tracks. Needs a perf build (rig commands).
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
from scipy.signal import butter, filtfilt, iirnotch, sosfilt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rig  # noqa: E402
from rig import DEFAULTS, LPF, OVERDUB, PAN, PLAY, REC_START, REC_STOP, STOP  # noqa: E402

FS = 48000                       # M6 rate
PAN_CENTRE, LPF_OPEN, SPEED_1X = 6, 4, 3
TAKE_GAP = 3.5                   # s after REC_STOP: flush + header write
TAKE_WAIT_GIVE_UP = 15.0         # s: a take that may not start by then counts as never
BAND = (20, 16000)               # SINAD / noise band (DAC images sit at fs - 1 kHz)
HF_BAND = (4000, 15500)
RESP_BANDS = [100, 250, 500, 1000, 2000, 4000, 6000, 8000, 10000, 12000, 14000, 15000, 16000]
RESP_CHECK_MAX = 12000           # response compared up to here
TRACK_FREQS = [500, 1000, 2000, 3000, 4000, 6000]
LEVELS = [("m1", 0.89), ("m21", 0.089), ("m41", 0.0089)]   # 1 kHz at -1/-21/-41 dBFS peak
STAGES = ["connect", "monitor", "tracks", "quality", "flash", "overdub", "cpu", "monkey"]
OD_TONE_A, OD_TONE_B = 500, 1500  # overdub stage: the base take, the overdubbed tone (Hz)
OD_LOOPS = 4                      # loops of tone B in full; the record stop comes halfway through the next
OD_DUB_SLOT = 1                   # dub 50 %: each pass halves what was there (-6 dB of tone A a loop)

# ------------------------------------------------------------------ limits
# key: "<stage>.<check>" or "*.<check>" (any stage) -> (op, limit, what)
# ops: "<=", ">=", "==", "range" (lo, hi), "abs<=".
LIMITS = {
    "connect.counters": ("==", True, "card answers the rig counters request"),
    "connect.sample_rate": ("==", 32000, "firmware sample rate, Hz (--rate; 0 = any)"),
    "*.responsive": ("==", True, "card answers counters after the stage"),
    "*.error": ("==", None, "stage ran without an exception"),
    "*.cmd_acks": ("==", 0, "rig commands not acknowledged"),

    "monitor.silence_dbfs": ("<=", -65.0, "silence floor 20 Hz-16 kHz, dBFS"),
    "monitor.silence_hf_dbfs": ("<=", -70.0, "silence floor 4-15.5 kHz, dBFS"),
    "monitor.level_m1_dbfs": ("range", (-22.0, -10.0), "1 kHz -1 dBFS in: output RMS, dBFS"),
    "monitor.sinad_m1_db": (">=", 40.0, "SINAD 1 kHz -1 dBFS, dB (20 Hz-16 kHz)"),
    "monitor.sinad_m21_db": (">=", 22.0, "SINAD 1 kHz -21 dBFS, dB"),
    "monitor.sinad_m41_db": (">=", 5.0, "SINAD 1 kHz -41 dBFS, dB"),
    "monitor.resp_4k_db": ("range", (-3.0, 1.5), "sweep response at 4 kHz re 1 kHz, dB"),
    "monitor.resp_8k_db": ("range", (-6.0, 1.5), "sweep response at 8 kHz re 1 kHz, dB"),
    "monitor.resp_12k_db": ("range", (-10.0, 1.5), "sweep response at 12 kHz re 1 kHz, dB"),
    "monitor.glitch_ms": ("<=", 0, "1 ms glitch windows in 5 s of -6 dBFS 1 kHz"),

    "tracks.headers_changed": ("==", 6, "tracks whose header changed after their take"),
    "tracks.others_unchanged": ("==", 6, "takes that left the other tracks' headers alone"),
    "tracks.own_tone": ("==", 6, "tracks that play back their own tone (+-20 Hz, > -40 dBFS)"),
    "tracks.takes_started": ("==", 6, "takes the card started on REC_START once it said a take may start"),
    "tracks.take_wait_max_s": ("<=", 2.0, "longest wait for a take to be allowed to start (rec_state), s"),

    "quality.sinad_m1_loss_db": ("<=", 5.0, "monitor minus playback SINAD at -1 dBFS, dB"),
    "quality.sinad_m21_loss_db": ("<=", 5.0, "monitor minus playback SINAD at -21 dBFS, dB"),
    "quality.noise_rise_db": ("<=", 6.0, "playback minus monitor noise 20 Hz-16 kHz, dB"),
    "quality.noise_hf_rise_db": ("<=", 6.0, "playback minus monitor noise 4-15.5 kHz, dB"),
    "quality.level_m1_diff_db": ("abs<=", 6.0, "playback minus monitor level at -1 dBFS, dB"),
    "quality.resp_diff_db": ("abs<=", 1.5, "worst playback-monitor response difference <= 12 kHz, dB"),
    "quality.glitch_ms": ("<=", 0, "1 ms glitch windows in a 5 s steady tone take"),
    "quality.underruns": ("<=", 0, "growth of underruns_t0..5"),
    "quality.takes_started": ("==", 6, "takes the card started on REC_START once it said a take may start"),
    "quality.take_wait_max_s": ("<=", 2.0, "longest wait for a take to be allowed to start (rec_state), s"),

    "flash.verify_retries": ("<=", 0, "growth of flash_verify_retries"),
    "flash.verify_failures": ("<=", 0, "growth of flash_verify_failures"),
    "flash.rec_page_drops": ("<=", 0, "growth of rec_page_drops"),
    "flash.underruns": ("<=", 0, "growth of underruns_t0..5"),
    "flash.headers_changed": ("==", 12, "takes (6 tracks x 2) whose header changed"),
    "flash.answered": ("==", 12, "takes after which the card answered counters"),
    "flash.takes_started": ("==", 12, "takes the card started on REC_START once it said a take may start"),
    "*.take_wait_stereo_max_s": ("<=", 3.0, "longest wait for a stereo take to be allowed to start (rec_state), s"),
    "flash.rec_busy": ("<=", 0, "REC_STARTs refused as busy after the card said the take may start (s18 on)"),
    "flash.take_wait_max_s": ("<=", 2.0, "after a 6.2 s mono take: REC_STOP until the next take may start "
                                          "(landed, re-arm delay over, spare erased far enough to write behind it), s"),

    "overdub.base_started": ("==", True, "the base take (tone A) started"),
    "overdub.od_started": ("==", True, "the overdub started on REC_START in Overdub mode"),
    "overdub.passes": ("==", OD_LOOPS + 1, "growth of od_passes: one per loop, the finishing one included"),
    "overdub.lands": ("==", OD_LOOPS + 1, "growth of od_lands: every pass landed"),
    "overdub.commits": ("==", 1, "growth of od_commits (the record stop's)"),
    "overdub.junctions": ("<=", 0, "growth of od_junctions (a pass cut short)"),
    "overdub.od_starves": ("<=", 0, "growth of od_starves"),
    "overdub.od_overflows": ("<=", 0, "growth of od_overflows"),
    "overdub.rec_page_drops": ("<=", 0, "growth of rec_page_drops"),
    "overdub.underruns": ("<=", 0, "growth of underruns_t0..5"),
    "overdub.loops_heard": ("==", OD_LOOPS + 1, "loops after which tone A came back 4-8 dB lower (dub 50 %)"),
    "overdub.tone_b_db": (">=", -40.0, "tone B in the track's playback after the session, dBFS"),
    "overdub.glitch_ms": ("<=", 0, "1 ms glitch windows in the playback after the session (tone B)"),

    "cpu.defer_underruns": ("<=", 0, "worst cycles().defer_underruns over the cpu.py loads"),
    "cpu.defer_min_level": (">=", 4, "lowest cycles().defer_min_level over the loads"),

    "monkey.failure": ("==", None, "monkey run ended without a failure"),
}

# take: one REC_START refused for 3 s while rec_state says a mono take may
# start (card run 8: the firmware asked the spare for a stereo take's erase)
DRY_FAILS = ["connect", "monitor", "tracks", "quality", "flash", "overdub", "cpu", "monkey", "take"]


# ------------------------------------------------------------------ analysis

def rms_db(x):
    return 20 * math.log10(math.sqrt(float(np.mean(np.square(x)))) + 1e-12)


def band(x, lo, hi):
    return sosfilt(butter(6, [lo, hi], "bandpass", fs=FS, output="sos"), x)


def sinad(x, f):
    """SINAD of a tone, counting only 20 Hz-16 kHz (the DAC images above
    16 kHz would otherwise dominate)."""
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
    and last 5 ms (filter edges) are ignored. A least-squares fitted sine
    is taken out first: without it the notch's edge transient outlasts
    5 ms when the noise floor is low and reads as a glitch. The capture
    is cut to the tone first: the loop's latency (~10 ms on the rig) puts
    silence ahead of it, which isn't a dropout."""
    w = FS // 1000
    m = len(x) // w
    env = np.sqrt(np.mean(x[:m * w].reshape(m, w) ** 2, axis=1))
    on = np.where(env >= 0.5 * float(np.median(env)))[0]
    if len(on):
        x = x[on[0] * w:(on[-1] + 1) * w]
    b, a = iirnotch(f, 8, FS)
    r = filtfilt(b, a, remove_sine(x, f))
    w = FS // 1000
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


def sweep_signal(pre=0.75, length=4.0, post=0.75, f0=20.0, f1=16000.0, amp=0.5):
    t = np.arange(int(length * FS)) / FS
    k = math.log(f1 / f0)
    s = amp * np.sin(2 * np.pi * f0 * length / k * (np.exp(t / length * k) - 1))
    return np.concatenate([np.zeros(int(pre * FS)), s, np.zeros(int(post * FS))]).astype(np.float32)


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
        runs in a thread meanwhile (rig commands)."""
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
    """Stands in for rig.Card. Models the card as: input -> ADC chain ->
    (monitor | record into a track); output = DAC chain(monitor + playing
    tracks) - 12 dB + noise. REC_STOP starts the track playing, like the
    real card. `fails` holds the stages whose failure to inject."""
    IN_SOS = butter(8, 15000, fs=FS, output="sos")      # anti-alias edge
    OUT_SOS = butter(1, 6000, fs=FS, output="sos")      # mild output roll-off

    def __init__(self, clock, bus, fails=(), rate=32000):
        self.clock, self.bus, self.fails = clock, bus, set(fails)
        self.rng = np.random.default_rng(7)
        self.takes = [None] * 6
        self.rec = {}                  # track -> start sample
        self.plays = []                # [track, i_start, i_stop, take]
        self.held = set()
        self.monkey_fail_at = None
        self.k = {n: 0 for n in rig.COUNTER_NAMES}
        self.k.update(layout=1, sample_rate=24000 if "connect" in self.fails else rate)
        self.ready_at = 0.0            # a new take may start from then (the spare's erase)
        self.refuse_until = 0.0        # injected (take): REC_START refused until then, rec_state ready
        self.stops = 0
        self.od_mode, self.dub = False, 1.0
        self.od = None                 # overdub session: track, REC_START sample

    def _i(self):
        return int(round(self.clock.now() * FS))

    def idle(self, s):
        self.clock.sleep(s)

    def key(self, x, y, down):
        (self.held.add if down else self.held.discard)((x, y))

    def tap(self, x, y, hold=0.03):
        self.key(x, y, True); self.idle(hold); self.key(x, y, False)

    def reset(self):
        self.idle(0.01)
        return True

    def bootloader(self):
        pass

    def close(self):
        pass

    def _stop(self, t):
        for p in self.plays:
            if p[0] == t and p[2] is None:
                p[2] = self._i()

    def _overdub(self, t, i_rs, i_st):
        """An overdub session on track t from REC_START (sample i_rs) to
        REC_STOP (i_st), as the card runs it: the passes start at the
        track's wraps, each mixes dub x what is there + the input; the stop
        mutes the input and the pass runs on to the wrap, where it commits.
        Playback reads the track as it was before the pass running. The
        plays of t are rewritten to match. Injected: every other pass
        skipped (the 2.0 step 7 stereo policy)."""
        cur = next(p for p in self.plays if p[0] == t and p[2] is None)
        a, c = cur[1], cur[3]
        n = len(c)
        w = a + ((i_rs - a) // n + 1) * n          # the first pass starts at the next wrap
        cur[2] = w
        lead = FS // 20
        skip = "overdub" in self.fails
        k = 0
        while w < i_st:
            src = 0.7 * sosfilt(self.IN_SOS, self.bus.get(w - lead, n + lead))[lead:]
            live = np.arange(w, w + n) < i_st        # input muted from the stop on
            self.plays.append([t, w, w + n, c])      # the loop plays what was there
            if skip and k % 2:
                self.k["od_skips"] += 1
            else:
                c = np.where(live, self.dub * c + src, c)
                self.k["od_passes"] += 1
                self.k["od_lands"] += 1
            w, k = w + n, k + 1
        self.k["od_commits"] += 1
        self.takes[t] = c
        self.plays.append([t, w, None, c])
        self.ready_at = self.clock.now() + (w - self._i()) / FS + 0.3

    def cmd(self, op, track=0, arg=0):
        self.idle(0.01)
        if op == OVERDUB:
            self.od_mode = bool(arg & 1)
            self.dub = [0.0, 0.5, 0.75, 0.9, 1.0][min((arg >> 1) & 7, 4)]
        elif op == REC_START and self.od_mode and self.takes[track] is not None and not self.rec and not self.od:
            if not any(p[0] == track and p[2] is None for p in self.plays):
                self.plays.append([track, self._i(), None, self.takes[track]])
            self.od = (track, self._i())
        elif op == REC_STOP and self.od and self.od[0] == track:
            t, i_rs = self.od
            self.od = None
            self._overdub(t, i_rs, self._i())
        elif op == PLAY and self.takes[track] is not None:
            self._stop(track)
            self.plays.append([track, self._i(), None, self.takes[track]])
        elif op == STOP:
            self._stop(track)
        elif op == REC_START:
            if self.rec or self.clock.now() < max(self.ready_at, self.refuse_until):
                self.k["rec_busy"] += 1        # busy: ignored, like the card
            else:
                self._stop(track)
                self.rec[track] = self._i()
        elif op == REC_STOP and track in self.rec:
            i0 = self.rec.pop(track)
            # landing + the erase of what the last take used, ~230 KB/s for
            # 48 KB/s of mono; injected: a slow erase
            secs = (self._i() - i0) / FS
            self.ready_at = self.clock.now() + (secs * 0.6 if "flash" in self.fails else secs * 0.2)
            self.stops += secs > 6.0                         # the flash stage's 6.2 s takes
            if "take" in self.fails and self.stops == 7 and secs > 6.0:   # its round 2 t1
                self.refuse_until = self.ready_at + 3.0
            lead = FS // 20
            x = sosfilt(self.IN_SOS, self.bus.get(i0 - lead, self._i() - i0 + lead))[lead:]
            take = 0.7 * x + 10 ** (-82 / 20) * self.rng.standard_normal(len(x))
            dst = 1 if ("tracks" in self.fails and track == 2) else track   # injected: take lands on t2
            self.takes[dst] = take
            if "flash" in self.fails:
                self.k["flash_verify_retries"] += 1
            self.plays.append([dst, self._i(), None, take])   # plays by itself after REC_STOP
        return True

    def render(self, i0, n):
        """Card output over samples [i0, i0 + n)."""
        lead = FS // 20
        x = sosfilt(self.IN_SOS, self.bus.get(i0 - lead, n + lead) +
                    10 ** (-84 / 20) * self.rng.standard_normal(n + lead))[lead:]
        play = np.zeros(n)
        for t, a, b, take in self.plays:
            b = i0 + n if b is None else b
            lo, hi = max(a, i0), min(b, i0 + n)
            if lo < hi:
                play[lo - i0:hi - i0] += take[(np.arange(lo, hi) - a) % len(take)]
        if "quality" in self.fails:
            play += 10 ** (-50 / 20) * self.rng.standard_normal(n) * (play != 0)
        y = 10 ** (-12 / 20) * sosfilt(self.OUT_SOS, x + play) + 10 ** (-77 / 20) * self.rng.standard_normal(n)
        if "monitor" in self.fails and not any(p[2] is None for p in self.plays):
            y[n // 2] += 0.3                      # one click in every monitor capture
        return y

    def counters(self):
        self.idle(0.003)
        self.k["samples"] = int(self.clock.now() * self.k["sample_rate"])
        rt = self.od[0] if self.od else next(iter(self.rec), -1)
        ready = not self.rec and not self.od and self.clock.now() >= self.ready_at
        stereo = ready and self.clock.now() >= self.refuse_until
        # v2: In 2 plugged in stereo mode, mono takes; bit 8 (REC_START's
        # test) as the mono bit, so --dry-fail take refuses while it says ready
        self.k["rec_state"] = ((rt + 1) | (0x20 | 0x40 | 0x100 if ready else 0) | (0x80 if stereo else 0) |
                               0x800 | 0x1000 | 0x8000)
        self.k["overruns"] += 37             # 2.0: grows, not a failure
        if self.monkey_fail_at is not None and self.clock.now() > self.monkey_fail_at:
            self.k["rec_page_drops"] += 1
        return dict(self.k)

    def cycles(self):
        self.idle(0.003)
        bad = "cpu" in self.fails
        return {"isr_max": 2400, "isr_avg": 1500, "mix_max": 900, "mix_avg": 600, "filt_max": 300,
                "filt_avg": 200, "work_max": 4000, "work_avg": 2500,
                "defer_underruns": 3 if bad else 0, "defer_min_level": 2 if bad else 7, "pwm_avg": 100}

    def core1(self):
        return {"io_pct": 12.0, "io_max_us": 900, "idle_call_us": 3, "iters": 1000, "seek_underruns": [0] * 6,
                "seek_waits": [0] * 6, "seek_wait_episodes": 0, "seek_wait_max": 0, "seek_yields": 0,
                "wrap_fades": 0}

    def verify_last(self):
        return dict(off=0, diff=0, blank=0, extra=0, sum_before=0, sum_after=0)

    def tracks(self):
        self.idle(0.003)
        out = []
        for t, take in enumerate(self.takes):
            playing = any(p[0] == t and p[2] is None for p in self.plays)
            if take is None:
                out.append(dict(length=0, content=0, playing=0, magic="0x0", frames=0, sum="0x0"))
            else:
                out.append(dict(length=len(take), content=1, playing=int(playing), magic="0x4d4c5232",
                                frames=len(take), sum=hex(int(np.abs(take[:512]).sum() * 1e5) & 0xFFFFFFFF)))
        return out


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
            self.card = FakeCard(self.clock, self.bus, a.dry_fail or (), a.rate or 32000)
            self.audio = FakeAudio(self.card, self.clock, self.bus)
        else:
            self.clock = RealClock()
            self.audio = None   # opened after the card connects (M6 errors come early enough)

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
        self.log(f"  {'ok  ' if ok else 'FAIL'} {name:22s} {fmt(value):>14s}  ({op} {fmt(lim)})"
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

    def take_wait(self):
        """Wait until the card says a mono take may start (rec_state: no
        take running, landed, spare erased far enough; from s9 on also the
        0.5 s re-arm delay after the flush). Two polls in a row must say so:
        between core 1 ending a flush and core 0's next control tick
        noticing it (and starting the re-arm delay) one poll can read
        ready. Seconds waited (TAKE_WAIT_GIVE_UP + 1 if it never did); None
        if the firmware doesn't report it (then wait TAKE_GAP instead)."""
        t0 = self.clock.now()
        seen = 0
        while True:
            rs = rig.rec_state(self.counters())
            if rs is None:
                self.card.idle(TAKE_GAP)
                return None
            waited = self.clock.now() - t0
            seen = seen + 1 if rs["take_ready"] and not rs["flushing"] and rs["rec_track"] < 0 else 0
            if seen >= 2:
                self.note_plan(rs)
                return waited
            if waited > TAKE_WAIT_GIVE_UP:
                return TAKE_WAIT_GIVE_UP + 1
            self.card.idle(0.02)

    @staticmethod
    def rs_text(rs):
        """A rec_state snapshot, for the log."""
        return (f"rec_track {rs['rec_track'] + 1 if rs['rec_track'] >= 0 else '-'} "
                f"flushing {int(rs['flushing'])} spare_ready {int(rs['spare_ready'])} "
                f"take_ready mono {int(rs['take_ready_mono'])} stereo {int(rs['take_ready_stereo'])} "
                f"takes_behind {rs['takes_behind']}"
                + (f" take_ready {int(rs['take_ready'])} waiting {int(rs['rec_waiting'])} "
                   f"held {int(rs['held'])}; {rig.take_plan_text(rs)}" if rs["v2"] else ""))

    def rec_start(self, track):
        """REC_START, confirmed through rec_state (the card ignores it while
        busy): resent for up to 2 s. main.cpp also holds record starts off
        for 0.5 s after a take's flush (RECORD_REARM_DELAY_SAMPLES), which
        rec_state shows from s9 on (take_wait covers it), not before. True
        started, False not (logged: the card's rec_state then and the
        REC_STARTs it refused as busy), None the firmware doesn't say."""
        t0 = self.clock.now()
        k0 = self.counters()
        sends, rs, k = 0, None, None
        while self.clock.now() - t0 < 2.0:
            self.cmd(REC_START, track)
            sends += 1
            for _ in range(5):
                k = self.counters()
                rs = rig.rec_state(k)
                if rs is None:
                    return None
                if rs["rec_track"] == track:
                    return True
                self.card.idle(0.02)
        busy = (k["rec_busy"] - k0["rec_busy"]) if k and k0 and "rec_busy" in k0 else None
        self.log(f"  take on t{track + 1} not started: {sends} REC_START in 2 s, {busy} refused busy; "
                 + (self.rs_text(rs) if rs else "no rec_state"))
        return False

    def note_plan(self, rs):
        """The take the card will record (v2 rec_state): logged when it
        changes, stereo takes counted for take_checks."""
        if not rs["v2"]:
            return
        plan = rig.take_plan_text(rs)
        if plan != self.st.get("take_plan"):
            self.log(f"  {plan}")
            self.st["take_plan"] = plan
        self.st["takes_stereo"] = self.st.get("takes_stereo", 0) + rs["take_stereo"]

    def note_take(self, wait, started):
        """Collect a take's wait and start for take_checks."""
        tw = self.st.setdefault("take_waits", [])
        if wait is not None:
            tw.append(round(wait, 3))
        if started is not None:
            self.st["takes_started"] = self.st.get("takes_started", 0) + bool(started)

    def take_checks(self):
        """takes_started and take_wait_max_s, if the firmware reports
        rec_state (2.0 release-candidate builds before step 8 don't)."""
        tw = self.st.get("take_waits")
        if not tw:
            self.log("  (no rec_state counter: take waits not measured)")
            return
        self.measure(take_waits_s=tw)
        self.check("takes_started", self.st.get("takes_started", 0))
        # a stereo take waits for more of the spare's erase (~60 % of the
        # old take, mlr.c take_admit) than a mono one
        stereo = self.st.get("takes_stereo", 0)
        if "take_plan" in self.st:
            self.measure(take_plan=self.st["take_plan"], takes_stereo=stereo)
        self.check("take_wait_stereo_max_s" if stereo else "take_wait_max_s", round(max(tw), 3),
                   f"mean {sum(tw) / len(tw):.2f} s over {len(tw)}" + (f", {stereo} stereo" if stereo else ""))

    def wait_flush(self, limit=60.0):
        """Wait while the card flushes (rec_state), up to limit seconds;
        the seconds waited (0 if it wasn't, or the firmware doesn't say)."""
        t0 = self.clock.now()
        while self.clock.now() - t0 < limit:
            rs = rig.rec_state(self.counters())
            if not rs or not rs["flushing"]:
                break
            self.card.idle(0.5)
        return self.clock.now() - t0 if self.clock.now() - t0 >= 0.5 else 0.0

    def stop_all(self):
        for t in range(6):
            self.cmd(STOP, t)
        self.card.idle(0.3)

    def prepare(self):
        """Known state: all stopped, Replace mode, filters open, pans centred.
        DEFAULTS (s11 on; older firmware acks it and does nothing) first
        undoes what the card saved from its last session: the third card run
        booted with the second run's monkey settings (monitor off, track 1
        muted, track 2 at 1/4x, track 5 at -6 dB), so the monitor, track 1's
        takes and the overdub on track 1 all played silent."""
        self.card.idle(1.0)
        self.cmd(DEFAULTS, 0)
        for t in range(6):
            self.cmd(STOP, t)
            self.cmd(LPF, t, LPF_OPEN)
            self.cmd(PAN, t, PAN_CENTRE)
        self.cmd(OVERDUB, 0, 0)
        self.card.idle(0.3)

    def headers(self):
        tr = self.card.tracks()
        return None if tr is None else [(t["magic"], t["frames"], t["sum"]) for t in tr]

    def take(self, track, sig, seconds, start, length):
        """Record `track` from `start` for `length` s while sig plays, wait
        out the flush, stop the track (REC_STOP starts it playing).
        Returns the host-timed take length."""
        times = {}
        wait = self.take_wait()

        def during():
            self.sleep(start)
            a = self.rec_start(track)
            times["a"] = self.clock.now()
            self.sleep(length)
            b = self.cmd(REC_STOP, track)
            times["b"] = self.clock.now()
            times["acks"] = a is not False and b
            times["started"] = a
        self.audio.run(sig, seconds, during)
        self.note_take(wait, times["started"])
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
        self.prepare()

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
        m = self.measure_monitor()
        self.fw["monitor"] = m
        self.measure(**m)
        if m["level_m1_dbfs"] < -60:
            self.log("  monitor silent: the input monitor is off (grid Col 15, or DELETE + REC; "
                     "DEFAULTS turns it on from s11), Knob X is at 0, or nothing reaches In 2")
        for k in ("silence_dbfs", "silence_hf_dbfs", "level_m1_dbfs", "sinad_m1_db", "sinad_m21_db", "sinad_m41_db"):
            self.check(k, m[k])
        for f in ("4k", "8k", "12k"):
            self.check(f"resp_{f}_db", m["resp"][str(int(f[:-1]) * 1000)])
        g = m["glitch"]
        self.check("glitch_ms", g["count"], f"at ms {g['at_ms']}" if g["count"] else "")

    def s_tracks(self):
        self.stop_all()
        self.cmd(OVERDUB, 0, 0)
        changed = others = 0
        before = self.headers()
        for i, f in enumerate(TRACK_FREQS):
            self.take(i, tone(0.5, f, 4.0), 4.0, 0.5, 3.0)
            after = self.headers()
            if before and after:
                ch = after[i] != before[i] and after[i][1] > 0
                ot = all(after[j] == before[j] for j in range(6) if j != i)
                changed += ch
                others += ot
                self.log(f"  take t{i + 1} {f} Hz: header {'changed' if ch else 'UNCHANGED'} {after[i]}"
                         + ("" if ot else "; another track's header changed too"))
            before = after
        got = []
        for i, f in enumerate(TRACK_FREQS):
            x = self.play(i, 2.5)[FS // 4:]
            self.save(f"t{i + 1}", x)
            pf, lv = peak_freq(x), rms_db(x)
            good = abs(pf - f) < 20 and lv > -40
            got.append({"track": i + 1, "expect_hz": f, "got_hz": round(pf, 1), "level_dbfs": round(lv, 1), "ok": good})
            self.log(f"  play t{i + 1}: expect {f} Hz, got {pf:.0f} Hz at {lv:.1f} dBFS {'' if good else '<- WRONG'}")
        self.measure(playback=got, headers=self.headers())
        self.check("headers_changed", changed)
        self.check("others_unchanged", others)
        self.check("own_tone", sum(g["ok"] for g in got))
        self.take_checks()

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

        def took(i, name):
            # diagnostics (card run 10: t2's silence take played back as
            # loud noise): the track's header, the card's flash verify and
            # page drop counters over the take
            nonlocal kp, hp
            k, h = self.counters(), self.headers()
            extra = ""
            if k and kp:
                extra += " verify retries {} failures {} drops {}".format(
                    *(k[n] - kp[n] for n in ("flash_verify_retries", "flash_verify_failures", "rec_page_drops")))
                if k["flash_verify_retries"] > kp["flash_verify_retries"]:
                    extra += f" last {self.card.verify_last()}"
            if h and hp:
                extra += f"; header {'changed' if h[i] != hp[i] else 'UNCHANGED'} {h[i]}"
            self.log(f"  take t{i + 1} {name}: {lens[name]:.2f} s{extra}")
            kp, hp = k, h
        kp, hp = k0, self.headers()
        for i, (name, s) in enumerate(sigs):
            lens[name] = self.take(i, s, 5.8, 0.3, 4.9)
            took(i, name)
        lens["steady"] = self.take(5, tone(0.5, 1000, 7.0), 7.0, 0.5, 5.5)
        took(5, "steady")

        p = {}
        # sweep: capture over two loop periods, analyse exactly one (a short
        # capture cuts the sweep's top and looks like a roll-off)
        x = self.play(0, 2 * lens["sweep"] + 2.0)[FS // 4:]
        self.save("play_sweep", x)
        per = loop_period(x, lens["sweep"])
        p["sweep_period_s"] = round(per / FS, 3)
        p["resp"] = response(x[:per])
        # silence and tones: inside one period (no loop junction)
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

        self.check("sinad_m1_loss_db", round(mon["sinad_m1_db"] - p["sinad_m1_db"], 1),
                   f"monitor {mon['sinad_m1_db']} play {p['sinad_m1_db']}")
        self.check("sinad_m21_loss_db", round(mon["sinad_m21_db"] - p["sinad_m21_db"], 1),
                   f"monitor {mon['sinad_m21_db']} play {p['sinad_m21_db']}")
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
        self.take_checks()

    def s_flash(self):
        self.stop_all()
        self.cmd(OVERDUB, 0, 0)
        k0 = self.counters()
        if not k0:
            raise StageAbort("no counters before the stress")
        changed = answered = 0
        rows = []
        before = self.headers()
        kp = k0
        with self.audio.tone_stream():
            for rnd in range(2):
                for t in range(6):
                    # back to back: the next take as soon as the card allows
                    started = self.rec_start(t)
                    self.card.idle(6.2)
                    self.cmd(REC_STOP, t)
                    wait = self.take_wait()
                    self.note_take(wait, started)
                    self.cmd(STOP, t)
                    k = self.counters()
                    after = self.headers()
                    if k:
                        answered += 1
                    ch = bool(before and after and after[t] != before[t])
                    changed += ch
                    before = after or before
                    row = {"round": rnd + 1, "track": t + 1, "header_changed": ch, "started": started,
                           "wait_s": None if wait is None else round(wait, 3)}
                    if k:
                        row.update({n: k[n] - k0[n] for n in ("flash_verify_retries", "flash_verify_failures",
                                                              "rec_page_drops")})
                        row.update(page_ring_max=k["page_ring_max"], prog_max_us=k["flash_program_max_us"],
                                   erase_max_us=k["flash_erase_max_us"])
                        if k["flash_verify_retries"] > k0["flash_verify_retries"]:
                            row["verify_last"] = self.card.verify_last()
                        if "rec_busy" in k:
                            # REC_STARTs refused as busy since the last take
                            # (0 when rec_state's take bit matches the card)
                            row["rec_busy"] = k["rec_busy"] - kp["rec_busy"]
                        kp = k
                    rows.append(row)
                    self.log(f"  round {rnd + 1} t{t + 1}: " + ("NO REPLY" if not k else
                             f"retries {row['flash_verify_retries']} failures {row['flash_verify_failures']} "
                             f"drops {row['rec_page_drops']} ring_max {row['page_ring_max']} "
                             f"prog_max {row['prog_max_us']} us erase_max {row['erase_max_us']} us"
                             + (f" busy {row['rec_busy']}" if row.get("rec_busy") else "")
                             + ("" if wait is None else f" next take after {wait:.2f} s")
                             + ("" if started is not False else " NOT STARTED")
                             + f"{'' if ch else ' header UNCHANGED'}"))
        self.stop_all()
        k1 = self.counters()
        self.measure(takes=rows)
        d = (lambda n: None if not k1 else k1[n] - k0[n])
        self.check("verify_retries", d("flash_verify_retries"))
        self.check("verify_failures", d("flash_verify_failures"))
        self.check("rec_page_drops", d("rec_page_drops"))
        self.check("underruns", None if not k1 else self.underruns(k1) - self.underruns(k0))
        self.check("headers_changed", changed)
        self.check("answered", answered)
        rs = rig.rec_state(k1)
        if rs:
            self.measure(takes_behind=rs["takes_behind"], rec_busy=k1["rec_busy"] - k0["rec_busy"])
            if rs["v2"]:
                # REC_START takes what rec_state bit 8 says (it waits for
                # the erase block in flight): none refused
                self.check("rec_busy", k1["rec_busy"] - k0["rec_busy"])
        self.take_checks()

    def s_overdub(self):
        """Overdub records every loop (2.0: mono and stereo alike). Track 1
        gets a 3 s take of tone A; it plays from the start, Overdub mode
        goes on at dub 50 %, REC_START overdubs it while tone B plays for
        OD_LOOPS loops; the record stop comes halfway through the next
        loop, whose pass runs on to the wrap without input and commits. So
        OD_LOOPS + 1 passes, one a loop. Each loop plays what the pass
        before it left: tone A 6 dB lower every loop (a skipped pass: the
        same level twice). Then the track plays alone: tone B in it, no
        glitch in the part before the record stop's point (the wrap and
        that point are junctions)."""
        self.stop_all()
        self.cmd(OVERDUB, 0, 0)
        k0 = self.counters()
        if not k0:
            raise StageAbort("no counters before the overdub")
        times = {}
        wait = self.take_wait()

        def base():
            self.sleep(0.5)
            times["started"] = self.rec_start(0)
            times["a"] = self.clock.now()
            self.sleep(3.0)
            self.cmd(REC_STOP, 0)
            times["b"] = self.clock.now()
        self.audio.run(tone(0.5, OD_TONE_A, 4.0), 4.0, base)
        self.check("base_started", times["started"] is not False)
        self.note_take(wait, times["started"])
        self.card.idle(TAKE_GAP)
        self.cmd(STOP, 0)
        self.take_wait()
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
            ev["od"] = self.rec_start(0)
            self.sleep(t_st - (self.clock.now() - t0))
            self.cmd(REC_STOP, 0)
            ev["stop"] = self.clock.now() - t0
        x = self.audio.run(sig, secs, during)
        self.save("od_session", x)
        self.check("od_started", ev["od"] is not False)
        self.card.idle(0.5)
        wait2 = self.take_wait()
        k2 = self.counters()

        # tone A per loop, in the part before the record stop's point
        tb = ev["play"]
        lv = []
        for j in range(OD_LOOPS + 3):
            lo, hi = int((tb + (j + 0.1) * L) * FS), int((tb + (j + 0.4) * L) * FS)
            if hi > len(x):
                break
            lv.append(round(rms_db(band(x[lo:hi], OD_TONE_A / 1.25, OD_TONE_A * 1.25)), 1))
        drops = [round(lv[j] - lv[j + 1], 1) for j in range(1, len(lv) - 1)]
        heard = sum(4.0 <= d <= 8.0 for d in drops)

        # the track alone after the session
        y = self.play(0, 0.42 * L)[FS // 4:]
        self.save("od_after", y)
        tb_db = round(rms_db(band(y, OD_TONE_B / 1.25, OD_TONE_B * 1.25)), 1)
        g = glitch_scan(y, OD_TONE_B)
        self.cmd(OVERDUB, 0, 0)

        d = (lambda n: None if not (k1 and k2) else k2[n] - k1[n])
        self.measure(loop_s=round(L, 3), tone_a_db_per_loop=lv, tone_a_drops_db=drops, events=ev,
                     wait_after_s=None if wait2 is None else round(wait2, 3),
                     od_skips=d("od_skips"), od_erase_waits=d("od_erase_waits"),
                     page_ring_max=None if not k2 else k2["page_ring_max"],
                     tracks=self.card.tracks())
        self.log(f"  loop {L:.2f} s; tone A per loop {lv} dBFS; drops {drops} dB")
        self.check("passes", d("od_passes"))
        self.check("lands", d("od_lands"))
        self.check("commits", d("od_commits"))
        self.check("junctions", d("od_junctions"))
        self.check("od_starves", d("od_starves"))
        self.check("od_overflows", d("od_overflows"))
        self.check("rec_page_drops", d("rec_page_drops"))
        self.check("underruns", None if not (k0 and k2) else self.underruns(k2) - self.underruns(k0))
        self.check("loops_heard", heard, f"drops {drops} dB")
        self.check("tone_b_db", tb_db)
        self.check("glitch_ms", g["count"], f"at ms {g['at_ms']}" if g["count"] else "")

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
            if not y:
                rows.append({"load": name, "error": "no cycles reply"})
                self.log(f"  {name:22s} no cycles reply")
                continue
            us = lambda v: round(v / 192, 1)  # noqa: E731
            r = {"load": name, "isr_max_us": us(y["isr_max"]), "isr_avg_us": us(y["isr_avg"]),
                 "work_max_us": us(y["work_max"]), "work_avg_us": us(y["work_avg"]),
                 "load_us": us(y["isr_avg"] + y["work_avg"]), "defer_underruns": y["defer_underruns"],
                 "defer_min_level": y["defer_min_level"],
                 "ring_underruns": None if not k else self.underruns(k),
                 "core1_io_pct": None if not c1 else round(c1["io_pct"], 1)}
            rows.append(r)
            self.log(f"  {name:22s} load {r['load_us']:5.1f} us  isr max {r['isr_max_us']:5.1f}  "
                     f"work max {r['work_max_us']:5.1f}  dac underruns {r['defer_underruns']}  "
                     f"min level {r['defer_min_level']}  ring underruns {r['ring_underruns']}")
        self.measure(loads=rows)
        good = [r for r in rows if "error" not in r]
        self.check("defer_underruns", max((r["defer_underruns"] for r in good), default=None) if len(good) == len(rows) else None)
        self.check("defer_min_level", min((r["defer_min_level"] for r in good), default=None) if len(good) == len(rows) else None)

    def s_monkey(self):
        import monkey as mk
        mk.OUT_CH, mk.IN_CH = self.a.out_ch, self.a.in_ch
        self.stop_all()
        seed = self.a.monkey_seed if self.a.monkey_seed is not None else int(time.time()) % 100000
        mdir = os.path.join(self.run_dir, f"monkey-{self.fw['label']}")
        os.makedirs(mdir, exist_ok=True)
        clock = self.clock if self.a.dry_run else mk.RealClock()
        m = mk.Monkey(self.card, clock, random.Random(seed), seed, mdir, fail_overruns=False)
        check = mk.AudioCheck(m.log, save_dir=mdir)
        audio = (mk.FakeAudio(check, random.Random(seed + 2)) if self.a.dry_run
                 else mk.M6Audio(check, "sine"))
        m.attach_audio(audio)
        if self.a.dry_run and "monkey" in self.card.fails:
            self.card.monkey_fail_at = self.clock.now() + 30.0
        self.log(f"  monkey: seed {seed}, {self.a.monkey} min, log {mdir}/actions.jsonl")
        failure = None
        audio.start()
        try:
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
        self.measure(seed=seed, actions=m.n_actions, seconds=round(m.t(), 1),
                     warnings=m.n_warn + check.warnings, log=os.path.join(mdir, "actions.jsonl"),
                     clicks_isolated=check.clicks_isolated, clicks_at_keys=check.clicks_expected,
                     clicks_keeping_time=check.clicks_periodic, clicks_in_patterns=check.clicks_pattern,
                     smooth_changes=check.clicks_smooth, cluster_parts=check.clicks_cluster,
                     clicks_on_loud_crests=check.clicks_knee,
                     content_changes=check.changes)
        self.log(f"  audio: {check.summary()}")
        self.check("failure", failure)
        # The card takes no rig command while it flushes (main.cpp: the UI
        # tick, where they are served, pauses): after an overdub that
        # overflowed it completes the pass from the old audio first, seconds
        # for a long track. Commands sent meanwhile time out (run 6).
        waited = self.wait_flush()
        if waited:
            self.log(f"  waited {waited:.1f} s for the card's flush before stopping the tracks")
        self.stop_all()
        # leave the card as the next run expects it: the monkey's settings
        # (a muted track, the monitor off, ...) would be saved and reloaded
        self.cmd(DEFAULTS, 0)
        self.card.idle(5.0)  # the settings autosave (4 s) writes it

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
        head = (f"{'firmware':16s} " if multi else "") + f"{'stage':8s} {'check':22s} {'value':>14s}  {'limit':16s} result"
        self.log(head)
        self.log("-" * len(head))
        for label, stage, c in rows:
            lim = f"{c['op']} {fmt(c['limit'])}"
            self.log((f"{label[:16]:16s} " if multi else "") +
                     f"{stage:8s} {c['check']:22s} {fmt(c['value'])[:14]:>14s}  {lim:16s} {'pass' if c['pass'] else 'FAIL'}")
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
    ap.add_argument("--only", default="", help=f"comma list of stages ({','.join(STAGES[1:])}); connect always runs")
    ap.add_argument("--monkey", type=float, default=0, metavar="MIN", help="add a monkey stage of MIN minutes")
    ap.add_argument("--monkey-seed", type=int)
    ap.add_argument("--rate", type=int, default=32000, help="expected firmware sample rate (0 = any)")
    ap.add_argument("--device", default="M6", help="audio device name")
    ap.add_argument("--out-ch", type=int, default=2, help="device output index feeding card In 2")
    ap.add_argument("--in-ch", type=int, default=4, help="device input index fed by card Out 2")
    ap.add_argument("--cpu-seconds", type=float, default=8.0, help="seconds per cpu.py load")
    ap.add_argument("--no-cycle", action="store_true", help="connect without waiting for a power cycle")
    ap.add_argument("--save-audio", action="store_true", help="save every capture as .npy")
    ap.add_argument("--dry-run", action="store_true", help="fake card and audio, virtual time")
    ap.add_argument("--dry-fail", action="append", choices=DRY_FAILS, help="dry run: break this stage (take: a REC_START refused while rec_state says ready)")
    ap.add_argument("--runs-dir", default=os.path.join(HERE, "runs"))
    a = ap.parse_args(argv)

    LIMITS["connect.sample_rate"] = ("==", a.rate, LIMITS["connect.sample_rate"][2])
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
    s.log(f"cardtest: stages {','.join(stages)}" + (f"; firmwares {a.flash}" if a.flash else ""))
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
