#!/usr/bin/env python3
"""Hardware monkey test for MLRws Mono: random grid gestures and rig commands.

Drives a perf build of MLRws Mono through the test rig (rig.py: virtual 16x8
grid over USB, rig commands, counters) with seeded random gestures weighted
toward what players do: taps, holds, two-key loops, fast flurries on a row,
arm + record (col 0 = Out 1, col 1 = Out 2), lane switches while recording,
cuts while recording, overdub toggles, page switches, mixer, filter, pan
mode, speed, reverse, patterns and recalls; also speed work (cuts and short
loops on tracks at 2x / 4x / 2/3x / 3/2x / 1/2x / 1/4x, reversed too, pattern
replays of such cuts) and overdubs that must commit while other tracks play
at 4x. Every few seconds it reads the
counters and fails on a hung card, overruns, growing underruns / record
page drops / overdub overflows. Optionally it plays a 1 kHz tone (or noise)
into card In 2 through a MOTU M6 and checks card Out 2 for dead air and
clicks: the click detector is the Stereo card's (AudioCheck below, copied
from releases/15b_MLRws_stereo/tools/rig/monkey.py). Clicks are warnings;
--fail-clicks (and cardtest.py's monkey stage) fails on unexplained ones.

  monkey.py --minutes 30 [--seed 7] [--no-audio] [--fail-clicks]
  monkey.py --replay runs/<time>/actions.jsonl     # same primitives, same timing
  monkey.py --dry-run --minutes 2                  # fake card + fake audio, fast

Every action is logged with its time and the seed to
tools/rig/runs/<time>/actions.jsonl (counters and audio levels too). On a
failure it prints the last 50 actions and exits 1. It never sends the
bootloader command and holds DELETE for 5 s (the reset) only rarely.
"""
import argparse, json, math, os, random, sys, time
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

COLS, ROWS = 16, 8
TRACK_ROWS = range(1, 7)          # grid rows 1..6 = tracks 1..6
# row 0 (16-wide): 0 = REC page, 1 = CUT page, 2 = record flow, 3 = record
# mode (overdub), 4..7 = patterns, 9..12 = recalls, 14 = DELETE, 15 = monitor
COL_REC_PAGE, COL_CUT_PAGE, COL_FLOW, COL_MODE, COL_DELETE, COL_MONITOR = 0, 1, 2, 3, 14, 15
PATTERN_COLS, RECALL_COLS = range(4, 8), range(9, 13)
# REC page track rows: 0 arm (plays on Out 1), 1 arm (plays on Out 2; both held
# = pan mode, cols 2..15 the pan), 2..6 mixer (filter while 7 is held, dub
# level while armed in Overdub mode), 7 reverse, 8..14 speed (11 = 1x), 15 play
COL_ARM, COL_ARM2, MIXER_COLS, COL_REV, SPEED_COLS, COL_PLAY = 0, 1, range(2, 7), 7, range(8, 15), 15
MASTER_ROW = 7
SEEK_WAIT_MAX_MS = 20.0   # longest silent wait of a faded-out cut (Stereo perf builds; Mono lacks it)

# rig.py perf commands (main.cpp PERF_CMD_*), repeated so --dry-run needs no rig.py
PLAY, STOP, REC_START, REC_STOP, TOUCH, LOOP, PAN, LPF, OVERDUB = 1, 2, 3, 4, 5, 7, 9, 11, 13
CMD_NAMES = {PLAY: "PLAY", STOP: "STOP", REC_START: "REC_START", REC_STOP: "REC_STOP", TOUCH: "TOUCH",
             LOOP: "LOOP", PAN: "PAN", LPF: "LPF", OVERDUB: "OVERDUB"}

SR = 48000            # M6 rate
OUT_CH, IN_CH = 2, 4  # M6 output 3 -> card In 2; card Out 2 -> M6 input 5 (0-based indices)


class Failure(Exception):
    pass


# ---------------------------------------------------------------- clocks

class RealClock:
    def now(self):
        return time.monotonic()


class VirtualClock:
    """Dry run: time only moves when the fake card idles."""
    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t


# ---------------------------------------------------------------- fake card

class FakeCard:
    """Stands in for rig.Card: takes keys and commands, keeps counters that
    grow like a healthy card's, and (fail_at) can go wrong to test the checks."""
    def __init__(self, clock, rng, fail_at=None, fail_kind="hang"):
        self.clock, self.rng = clock, rng
        self.fail_at, self.fail_kind = fail_at, fail_kind
        self.held = set()
        self.c = {"layout": 2, "sample_rate": 24000, "samples": 0, "overruns": 0,
                  "rec_page_drops": 0, "od_overflows": 0, "od_commits": 0,
                  **{f"underruns_t{t}": 0 for t in range(6)}}
        self.od_mode = False

    def _broken(self):
        return self.fail_at is not None and self.clock.now() >= self.fail_at

    def key(self, x, y, down):
        assert 0 <= x < COLS and 0 <= y < ROWS, (x, y)
        (self.held.add if down else self.held.discard)((x, y))

    def tap(self, x, y, hold=0.03):
        self.key(x, y, True); self.idle(hold); self.key(x, y, False)

    def cmd(self, op, track=0, arg=0):
        assert op in CMD_NAMES and 0 <= track < 6 and 0 <= arg < 256
        self.idle(0.005)
        if op == OVERDUB:
            self.od_mode = bool(arg & 1)
        elif op == REC_STOP and self.od_mode:
            self.c["od_commits"] += 1
        return True

    def counters(self):
        self.idle(0.003)
        if self._broken():
            if self.fail_kind == "hang":
                self.idle(1.0)  # request timeout
                return None
            self.c[self.fail_kind] = self.c.get(self.fail_kind, 0) + 1
        self.c["samples"] = int(self.clock.now() * 24000)
        return dict(self.c)

    def reset(self):
        return True

    def idle(self, seconds):
        self.clock.t += max(0.0, seconds)


# ---------------------------------------------------------------- audio

class AudioCheck:
    """Per-second level log and click detection on the card's output.

    Clicks: notch the strongest tones (up to MAX_TONES spectral peaks within
    TONE_RANGE_DB of the strongest: the tracks play the 1 kHz test tone at
    their speeds, so several pitches sound at once), then flag 1 ms windows
    whose residual RMS is more than 8x the median of the chunk's non-silent
    windows. A run of flagged windows up to CLICK_MAX_MS long is a click;
    a longer one is a change of content (a track starting or stopping, a
    pitch the notches don't cover), logged, not a click. Run 6 warned 22
    times, all but a few on such changes (a tone starting after silence,
    a second pitch for part of the second): the old detector notched one
    tone and took the median over silence too.
    A click within GESTURE_BEFORE_S / GESTURE_AFTER_S of a key or rig
    command (events(): its cut, fade, crossfade, speed or volume change is
    meant to be heard) is logged as expected; one with no key or command
    near is a warning, and its second of audio is saved to
    save_dir/click-<t>.npy (48 kHz float) for a look. Warnings only.

    Run 7 warned 101 times (689 clicks with no key near). Looked at one by
    one (8-15 kHz content against the 30 ms around it, the waveform), they
    were of four kinds, and three are now told apart from a click:
    - smooth: no sharp edge, only a level or pitch change of a tone over a
      few ms (a fade, a crossfade, beating); the notches leave such a change
      in the residual. Not a click (counted, no warning).
    - cluster: one run of a longer event broken up by quiet windows (a 4 ms
      train inside a 15-30 ms change, tones beating against the mixer's soft
      clip): another run within CLUSTER_S. Counted as part of a change.
    - pattern: a sharp click while a pattern plays (patterns(t): the grid's
      pattern keys lit steady, read from the card's LEDs): its replayed
      cuts and loops are keys nobody pressed. Counted, no warning.
    - the rest stay warnings: there were sharp single-frame steps at every
      reverse loop wrap and some fractional-speed wraps (mlr.c, fixed) and
      at cuts at 2x / 4x / 1/2x (a 1x crossfade preview, fixed). A warning
      names a period when the click keeps time with the ones before it (a
      loop wrapping).

    Run 8 warned once, 4 clicks 12-24 ms apart with three tones playing
    (1 kHz, 666 Hz, 250 Hz: their sum repeats about every 12 ms). Each sat
    on a crest of that sum, the 8-15 kHz burst centred on it within a
    sample or two, and such bursts came every 12 ms on the loudest crest
    of the period (output samples at 0.43-0.52, none below 0.40), moving
    to another crest as the tones' slow beat made that one the loudest;
    x[n] - x[n - 12 ms] had nothing at them, and the tones' phase and
    level were the same either side (no frame skipped or held). The
    mixer's soft clip (mlr.c, knees at 80/95/98 % of full scale) bends the
    crests that reach it, a kink each time: broadband, but no glitch.
    - knee: the 8-15 kHz burst within KNEE_S of a crest of the tones
      (below 6 kHz), with such bursts on many of the chunk's crests as high
      and on few of those a little lower (at_knee). Still warned (it can't
      be told from a glitch that lands on such a crest by chance), but the
      warning says how many look so. On run 8's chunk 3 of the 4; on run
      7's 1107 unexplained clicks (wrap clicks since fixed) 32; on steps,
      held or dropped frames injected into run 8's chunk 1 in 450."""
    MAX_TONES = 4
    TONE_RANGE_DB = 30.0
    CLICK_MAX_MS = 3
    GESTURE_BEFORE_S = 0.03   # a click this long before the key (timing slack)
    GESTURE_AFTER_S = 0.15    # ... or this long after it (USB, the UI tick, a block, a fade)
    CLUSTER_S = 0.008         # another flagged run this close: one longer event
    SHARP_MIN = 6.0           # 8-15 kHz peak over the 30 ms around it: below, a smooth change
    PERIOD_TOL_S = 0.004      # a click keeping time with the two before it within this (chunk times jitter ~3 ms)
    KNEE_S = 0.0003           # 8-15 kHz burst this close to a crest of the tones: the soft clip's kink
    KNEE_PEERS = 0.3          # ... and that share of the crests as high have one (the card's samples
    KNEE_LOWER = 0.1          # ... land anywhere on a crest), of the lower ones at most this share
    KNEE_PEERS_MIN = 5        # crests needed either side to tell
    KNEE_BURST = 0.4          # a burst at a crest: this share of the click's
    KNEE_BELOW = 0.9          # lower crests: below this share of the click's level

    def __init__(self, log, signal="sine", events=None, save_dir=None, patterns=None):
        self.log, self.signal = log, signal
        self.events, self.save_dir = events, save_dir
        self.patterns = patterns  # patterns(t): a pattern was playing at monkey time t
        self.silent_s = 0
        self.warnings = 0
        self.clicks_expected = 0
        self.clicks_isolated = 0  # unexplained: warned
        self.clicks_smooth = 0
        self.clicks_cluster = 0
        self.clicks_pattern = 0
        self.clicks_knee = 0      # of the isolated ones: on a loud crest (at_knee)
        self.clicks_periodic = 0  # of the isolated ones
        self.changes = 0
        self.recent_isolated = deque(maxlen=64)

    def find_clicks(self, x):
        """(clicks, changes): runs of flagged 1 ms windows as (start ms,
        length ms), the short ones and the long ones; None if the chunk is
        too quiet or short to tell."""
        import numpy as np
        if len(x) < 4096:
            return None
        spec = np.abs(np.fft.rfft(x * np.hanning(len(x))))
        spec[0] = 0
        top = float(spec.max())
        if top <= 0:
            return None
        y = x
        for _ in range(self.MAX_TONES):
            k = int(np.argmax(spec))
            if spec[k] < top * 10 ** (-self.TONE_RANGE_DB / 20):
                break
            spec[max(0, k - 8): k + 9] = 0
            w = 2 * math.pi * k / len(x)
            y = y[2:] - 2 * math.cos(w) * y[1:-1] + y[:-2]  # zeros at +-w: that tone is gone
        win = SR // 1000
        n = len(y) // win
        e = np.sqrt(np.mean(y[: n * win].reshape(n, win) ** 2, axis=1))
        raw = np.sqrt(np.mean(x[: n * win].reshape(n, win) ** 2, axis=1))
        live = raw > 10 ** (-60 / 20)
        if live.sum() < n // 4:
            return None
        med = float(np.median(e[live])) + 1e-9
        hits = np.nonzero(e > 8 * med)[0]
        clicks, changes = [], []
        i = 0
        while i < len(hits):
            j = i
            while j + 1 < len(hits) and hits[j + 1] - hits[j] <= 2:
                j += 1
            run = (int(hits[i]), int(hits[j] - hits[i] + 1))
            (clicks if run[1] <= self.CLICK_MAX_MS else changes).append(run)
            i = j + 1
        return clicks, changes

    @staticmethod
    def sharpness(x, ms):
        """Peak 8-15 kHz level within -1..+4 ms of the flagged window at ms,
        over the median of the windows 3-15 ms either side: a step, a
        dropout or a skipped frame is broadband (10-90 when injected into
        run 7's audio); a fade, a crossfade or a level change of the tones
        (all below 4 kHz) is not (~1-6). inf when there is too little
        around to tell."""
        import numpy as np
        f = np.fft.rfftfreq(len(x), 1.0 / SR)
        X = np.fft.rfft(x)
        X[(f < 8000) | (f > 15000)] = 0
        h = np.fft.irfft(X, len(x))
        w = SR // 4000                       # 0.25 ms windows
        n = len(h) // w
        e = np.sqrt(np.mean(h[: n * w].reshape(n, w) ** 2, axis=1))
        c = ms * 4
        ev = e[max(0, c - 4): c + 20]
        around = np.concatenate([e[max(0, c - 60): max(0, c - 12)], e[c + 24: c + 72]])
        if len(ev) == 0 or len(around) < 20:
            return float("inf")
        return float(ev.max() / (np.median(around) + 1e-7))

    @classmethod
    def at_knee(cls, x, ms):
        """True if the click flagged at ms is the soft clip bending a crest.
        Its 8-15 kHz peak (within -1..+4 ms) sits within KNEE_S of a crest of
        the signal below 6 kHz, and over the chunk such bursts follow the
        output's level at the crests (the largest sample within KNEE_S: the
        clip acts on the card's samples): among the crests at least as high
        as this one (KNEE_PEERS_MIN of them, 1 ms or more away) a share of
        KNEE_PEERS have one at least KNEE_BURST of its size, among the lower
        ones (KNEE_BELOW of its level down to 0.8 of it) at most KNEE_LOWER.
        A glitch of the engine has no such company: the crests as high
        around it carry nothing."""
        import numpy as np
        f = np.fft.rfftfreq(len(x), 1.0 / SR)
        X = np.fft.rfft(x)
        lo = np.abs(np.fft.irfft(np.where(f < 6000, X, 0), len(x)))
        hi = np.abs(np.fft.irfft(np.where((f >= 8000) & (f <= 15000), X, 0), len(x)))
        a, b = max(0, (ms - 1) * SR // 1000), min(len(x), (ms + 4) * SR // 1000)
        r = int(cls.KNEE_S * SR)
        if b - a < 8 or len(x) < 4 * r:
            return False
        k = a + int(np.argmax(hi[a:b]))
        crests = np.nonzero((lo[1:-1] >= lo[:-2]) & (lo[1:-1] > lo[2:]) & (lo[1:-1] > 0.3 * float(lo.max())))[0] + 1
        near = crests[np.abs(crests - k) <= r]
        if len(near) == 0:
            return False
        ax = np.abs(x)
        peak = lambda i: float(ax[max(0, i - r): i + r + 1].max())
        burst = lambda i: float(hi[max(0, i - r): i + r + 1].max())
        c = int(near[np.argmax(lo[near])])
        level, size = peak(c), burst(c)
        far = crests[np.abs(crests - c) >= SR // 1000]
        lv = np.array([peak(int(i)) for i in far])
        peers = far[lv >= level * 0.98]
        lower = far[(lv < level * cls.KNEE_BELOW) & (lv >= level * 0.8)]
        if len(peers) < cls.KNEE_PEERS_MIN or len(lower) < cls.KNEE_PEERS_MIN:
            return False
        hit = lambda idx: float(np.mean([burst(int(i)) >= cls.KNEE_BURST * size for i in idx]))
        return hit(peers) >= cls.KNEE_PEERS and hit(lower) <= cls.KNEE_LOWER

    def periodic(self, at):
        """Period (s) if the click at `at` keeps time with two of the recent
        unexplained ones (a loop wrapping with a click), else None."""
        prev = [p for p in self.recent_isolated if 0.004 < at - p < 4.0]
        for i in range(len(prev) - 1, -1, -1):   # the shortest period first
            d = at - prev[i]
            if any(abs((prev[i] - p2) - d) <= self.PERIOD_TOL_S for p2 in prev[:i]):
                return d
        return None

    def near_gesture(self, t):
        if not self.events:
            return False
        return any(t - self.GESTURE_AFTER_S <= e <= t + self.GESTURE_BEFORE_S for e in self.events())

    def analyse(self, t, x, t0=None):
        """One chunk of output, received by monkey time t; t0: the monkey
        time of its first sample (None: unknown, every click counts as
        isolated)."""
        import numpy as np
        x = np.asarray(x, dtype=float)
        rms = float(np.sqrt(np.mean(x * x))) + 1e-12
        db = 20 * math.log10(rms)
        self.log("audio", level_db=round(db, 1))
        if db < -70:
            self.silent_s += 1
            if self.silent_s == 3:
                self.warn(t, "output silent for 3 s (fine if nothing plays)")
        else:
            self.silent_s = 0
        if db < -60:
            return
        found = self.find_clicks(x)
        if not found:
            return
        clicks, changes = found
        if not clicks and not changes:
            return
        isolated, expected, smooth, cluster, pattern, knee, periods = [], [], [], [], [], [], []
        runs = clicks + changes
        for ms, ln in clicks:
            at = None if t0 is None else t0 + ms / 1000.0
            tag = round(at, 3) if at is not None else ms
            if at is not None and self.near_gesture(at):
                expected.append(tag)
            elif any(r[0] != ms and (r[0] - (ms + ln)) * 0.001 < self.CLUSTER_S and
                     (ms - (r[0] + r[1])) * 0.001 < self.CLUSTER_S for r in runs):
                cluster.append(tag)
            elif self.sharpness(x, ms) < self.SHARP_MIN:
                smooth.append(tag)
            elif at is not None and self.patterns and self.patterns(at):
                pattern.append(tag)
            else:
                isolated.append(tag)
                if self.at_knee(x, ms):
                    knee.append(tag)
                if at is not None:
                    per = self.periodic(at)
                    if per:
                        periods.append(round(per * 1000, 1))
                    self.recent_isolated.append(at)
        self.clicks_expected += len(expected)
        self.clicks_isolated += len(isolated)
        self.clicks_smooth += len(smooth)
        self.clicks_cluster += len(cluster)
        self.clicks_pattern += len(pattern)
        self.clicks_knee += len(knee)
        self.clicks_periodic += len(periods)
        self.changes += len(changes)
        self.log("audio_clicks", t0=None if t0 is None else round(t0, 3), isolated=isolated, expected=expected,
                 smooth=smooth, cluster=cluster, pattern=pattern, knee=knee, periods_ms=periods,
                 changes=[[ms, ln] for ms, ln in changes])
        if isolated:
            saved = ""
            if self.save_dir:
                try:
                    os.makedirs(self.save_dir, exist_ok=True)
                    path = os.path.join(self.save_dir, f"click-{t:09.3f}.npy")
                    np.save(path, x.astype(np.float32))
                    saved = f", audio {os.path.basename(path)}"
                except OSError:
                    pass
            where = "s" if t0 is not None else "ms into the chunk"
            per = f", keeping time ({sorted(set(periods))[:3]} ms: a loop wrap?)" if periods else ""
            kn = f", {len(knee)} on loud crests (the soft clip?)" if knee else ""
            self.warn(t, f"click: {len(isolated)} with no key or command near (at {where} {isolated[:5]}){per}{kn}{saved}")

    def warn(self, t, msg):
        self.warnings += 1
        self.log("warn", what="audio", msg=msg)
        print(f"[{t:8.1f}s] warning: {msg}")

    def summary(self):
        return (f"clicks {self.clicks_isolated} isolated ({self.clicks_periodic} keeping time, "
                f"{self.clicks_knee} on loud crests), "
                f"{self.clicks_expected} at a key or command, {self.clicks_pattern} during pattern playback; "
                f"not clicks: {self.clicks_smooth} smooth changes, {self.clicks_cluster} parts of longer ones; "
                f"{self.changes} content changes")


class M6Audio:
    """Plays the test signal on M6 output OUT_CH and records M6 input IN_CH."""
    def __init__(self, check, signal):
        import numpy as np
        import queue
        import sounddevice as sd
        self.np, self.check, self.q = np, check, queue.Queue()
        dev = None
        for i, d in enumerate(sd.query_devices()):
            if "M6" in d["name"] and d["max_input_channels"] > IN_CH and d["max_output_channels"] > OUT_CH:
                dev = i
                break
        if dev is None:
            raise SystemExit("MOTU M6 not found (use --no-audio)")
        self.phase, self.signal, self.rng = 0, signal, np.random.default_rng(1)
        self.buf = []
        self.buf_t0 = None      # time.monotonic() of the buffered audio's first sample
        self.t_base = None      # time.monotonic() at monkey time 0 (set by the monkey)
        self.stream = sd.Stream(device=(dev, dev), samplerate=SR, channels=(IN_CH + 1, OUT_CH + 1),
                                dtype="float32", callback=self._cb)

    def _cb(self, indata, outdata, frames, tinfo, status):
        np = self.np
        outdata[:] = 0
        if self.signal == "noise":
            outdata[:, OUT_CH] = 0.25 * self.rng.standard_normal(frames)
        else:
            n = np.arange(self.phase, self.phase + frames)
            outdata[:, OUT_CH] = 0.5 * np.sin(2 * np.pi * 1000 * n / SR)
            self.phase = (self.phase + frames) % SR
        # when this buffer's first sample was captured (the stream's input
        # latency before the callback, the buffer itself)
        lat = self.stream.latency[0] if isinstance(self.stream.latency, (tuple, list)) else self.stream.latency
        self.q.put((time.monotonic() - lat - frames / SR, indata[:, IN_CH].copy()))

    def start(self):
        self.stream.start()

    def stop(self):
        self.stream.stop(); self.stream.close()

    def poll(self, t):
        while not self.q.empty():
            ta, data = self.q.get()
            if not self.buf:
                self.buf_t0 = ta
            self.buf.append(data)
            n = sum(len(b) for b in self.buf)
            if n >= SR:
                x = self.np.concatenate(self.buf)
                t0 = None if self.t_base is None else self.buf_t0 - self.t_base
                self.buf = [x[SR:]] if n > SR else []
                self.buf_t0 += 1.0
                self.check.analyse(t, x[:SR], t0)


class FakeAudio:
    """Dry run: one second of 'card output' per virtual second, now and then
    with a click or a dropout, through the same analysis. click_p: chance
    per second of a click anywhere (often near a key: expected); far_click_from:
    from this monkey time on, every second with room for it gets a click
    0.3 s or more from any key or command (an unexplained one)."""
    def __init__(self, check, rng, click_p=0.05, far_click_from=None):
        import numpy as np
        self.np, self.check, self.rng, self.next_t = np, check, rng, 1.0
        self.click_p, self.far_click_from = click_p, far_click_from

    def start(self):
        pass

    def stop(self):
        pass

    def poll(self, t):
        np = self.np
        while t >= self.next_t:
            n = np.arange(SR)
            x = 0.3 * np.sin(2 * np.pi * 1000 * n / SR) + 1e-4 * np.random.default_rng(int(self.next_t)).standard_normal(SR)
            r = self.rng.random()
            if r < self.click_p:
                x[self.rng.randrange(SR)] += 0.8   # a click
            elif r < self.click_p + 0.03:
                x[:] = 0                           # silence
            if self.far_click_from is not None and self.next_t - 1.0 >= self.far_click_from:
                ev = self.check.events() if self.check.events else []
                t0 = self.next_t - 1.0
                for k in range(50, 950, 10):       # a spot 0.3 s from every event
                    tc = t0 + k / 1000.0
                    if all(abs(tc - e) > 0.3 for e in ev):
                        x = 0.3 * np.sin(2 * np.pi * 1000 * n / SR) + \
                            1e-4 * np.random.default_rng(int(self.next_t)).standard_normal(SR)
                        x[k * SR // 1000] += 0.8
                        break
            self.check.analyse(self.next_t, x, self.next_t - 1.0)
            self.next_t += 1.0


# ---------------------------------------------------------------- monkey

class Monkey:
    def __init__(self, card, clock, rng, seed, run_dir, poll_s=2.0, audio=None, replaying=False,
                 fail_overruns=True):
        self.card, self.clock, self.rng, self.seed = card, clock, rng, seed
        self.fail_overruns = fail_overruns  # 2.0 block rendering makes long calls: not a failure there
        self.poll_s, self.audio, self.replaying = poll_s, audio, replaying
        self.t0 = clock.now()
        self.last = deque(maxlen=50)
        self.recent = deque(maxlen=400)   # monkey times of the last keys and commands (AudioCheck)
        self.log_f = open(os.path.join(run_dir, "actions.jsonl"), "w")
        self.held = set()
        self.page = None
        self.recording = None        # track row of a Direct take in progress
        self.next_poll = 0.0
        self.last_ok = 0.0
        self.base = None
        self.prev = None
        self.n_actions = 0
        self.n_warn = 0
        self.delete_resets = 0
        self.od4x_n = self.od4x_ok = 0    # g_od_4x sessions, and those that committed
        self.pat_mask = 0                 # patterns playing (pattern keys lit steady)
        self.pat_not15 = [0.0] * len(PATTERN_COLS)
        self.pat_hist = deque([(0.0, 0)], maxlen=400)   # (monkey time, mask) changes

    # -- log and primitives (only these touch the card; replay re-sends them)
    def t(self):
        return self.clock.now() - self.t0

    def log(self, kind, **kw):
        rec = {"t": round(self.t(), 4), "seed": self.seed, "kind": kind, **kw}
        self.log_f.write(json.dumps(rec) + "\n")
        if kind in ("key", "cmd", "gesture"):
            self.last.append(rec)
            self.n_actions += kind != "gesture"
            if kind != "gesture":
                self.recent.append(rec["t"])

    def event_times(self):
        """Monkey times of the recent keys and rig commands (AudioCheck)."""
        return list(self.recent)

    def attach_audio(self, audio):
        """Use this audio check; M6 audio gets the monkey's time base so its
        chunks carry monkey times."""
        self.audio = audio
        audio.t_base = self.t0
        audio.check.events = self.event_times
        audio.check.patterns = self.pattern_playing

    def watch_patterns(self):
        """Patterns playing, from the card's pattern key LEDs (rig.Card
        mirrors the grid): main.cpp draw_row0_nav lights a playing pattern
        15 steady; recording flashes 15 / 0 every 100 ms, armed 12 / 0,
        stopped 6, idle 4. Lit 15 for over 0.25 s = playing. Changes are
        logged ("patterns")."""
        leds = getattr(self.card, "leds", None)
        if not leds:
            return
        t = self.t()
        mask = 0
        for p, x in enumerate(PATTERN_COLS):
            if leds[0][x] != 15:
                self.pat_not15[p] = t
            elif t - self.pat_not15[p] > 0.25:
                mask |= 1 << p
        if mask != self.pat_mask:
            self.pat_mask = mask
            self.pat_hist.append((t, mask))
            self.log("patterns", playing=mask)

    def pattern_playing(self, t):
        """A pattern played at monkey time t (or within 0.3 s before, the
        time the LEDs take to tell)."""
        before = 0
        for ht, m in self.pat_hist:
            if ht <= t - 0.3:
                before = m
            elif ht <= t + 0.3 and m:
                return True
        return bool(before)

    def key(self, x, y, down):
        assert 0 <= x < COLS and 0 <= y < ROWS
        self.log("key", x=x, y=y, down=bool(down))
        self.card.key(x, y, down)
        (self.held.add if down else self.held.discard)((x, y))

    def cmd(self, op, track=0, arg=0):
        self.log("cmd", op=CMD_NAMES[op], code=op, track=track, arg=arg)
        if not self.card.cmd(op, track, arg):
            self.log("warn", what="cmd", msg=f"{CMD_NAMES[op]} not acknowledged")

    def wait(self, seconds):
        """Idle in slices, polling counters and audio when due."""
        end = self.clock.now() + seconds
        while True:
            now = self.clock.now()
            self.watch_patterns()
            if now >= self.next_poll:
                self.poll()
            if self.audio:
                self.audio.poll(self.t())
            left = end - self.clock.now()
            if left <= 0:
                return
            self.card.idle(min(left, 0.05, max(0.0, self.next_poll - self.clock.now()) or 0.05))

    def tap(self, x, y, hold=None):
        self.key(x, y, True)
        self.wait(hold if hold is not None else self.rng.uniform(0.02, 0.08))
        self.key(x, y, False)

    def release_all(self):
        for (x, y) in sorted(self.held):
            self.key(x, y, False)

    # -- counters
    def underrun_context(self, what="underrun"):
        """Log what the card says about a failure (perf builds: 0xED, the
        first underrun's time and what core 1 and the overdub were doing at
        each underrun; since s15 the same for record page drops, with the
        erase in flight at the first one; 0xE9, the underruns with a seek
        pending, per track, core 1's longest call and its seek yields; the
        counters' page ring, erase and overdub state). what: "underrun" or
        "record_drop" (page drops, overdub overflows)."""
        req = getattr(self.card, "request", None)
        core1 = getattr(self.card, "core1", None)
        try:
            ur = req([0xED], 0xED) if req else None
            c1 = core1() if core1 else None
        except Exception:
            return
        ctx = {}
        if ur and len(ur) >= 10 and what == "underrun":
            ctx.update(first_ms=ur[0] - 1 if ur[0] else None, core1_idle_erase_program_seek_refill=list(ur[1:6]),
                       od_idle_wait_active_finish=list(ur[6:10]))
        if ur and len(ur) >= 22 and what == "record_drop":
            ctx.update(first_drop_ms=ur[10] - 1 if ur[10] else None,
                       drops_core1_idle_erase_program_seek_refill=list(ur[11:16]),
                       erase_at_first_drop=dict(len=ur[16], slices=ur[17], running_us=ur[18]),
                       core1_gap_us=ur[19], e4_us=ur[20], deadline_slices=ur[21])
        if c1:
            ctx.update(seek_underruns=list(c1["seek_underruns"]), core1_io_max_us=c1["io_max_us"],
                       core1_io_pct=round(c1["io_pct"], 1))
            if "seek_yields" in c1:
                ctx.update(seek_yields=c1["seek_yields"])
        c = self.prev or {}
        if what == "record_drop":
            ctx.update({k: c[k] for k in ("page_ring_max", "erase_holds", "erase_forced", "od_passes", "od_lands",
                                          "od_erase_waits", "od_overflows", "od_ring_max", "bg_erases",
                                          "sus_suspends", "rec_state") if k in c})
        if ctx:
            self.log(f"{what}_context", **ctx)
            print(f"[{self.t():8.1f}s] {what.replace('_', ' ')} context: {ctx}")

    def check_seek_waits(self, c):
        """Cuts that faded out and waited silent for core 1 (perf builds since
        s12, 0xE9): logged; the longest must stay under SEEK_WAIT_MAX_MS. Since
        s19 also the wraps faded for a late wrap preview (logged, no limit)."""
        core1 = getattr(self.card, "core1", None)
        try:
            c1 = core1() if core1 else None
        except Exception:
            return
        if not c1 or "seek_wait_max" not in c1:
            return
        ms = 1000.0 * c1["seek_wait_max"] / (c.get("sample_rate") or 32000)
        waits = (c1["seek_wait_episodes"], sum(c1["seek_waits"]), c1.get("wrap_fades", 0))
        if waits != getattr(self, "last_waits", None):
            self.last_waits = waits
            self.log("seek_waits", episodes=waits[0], frames=c1["seek_waits"], max_ms=round(ms, 2),
                     **({"yields": c1["seek_yields"]} if "seek_yields" in c1 else {}),
                     **({"wrap_fades": c1["wrap_fades"]} if "wrap_fades" in c1 else {}))
        if ms > SEEK_WAIT_MAX_MS:
            raise Failure(f"a cut waited {ms:.1f} ms silent for core 1 (limit {SEEK_WAIT_MAX_MS:.0f} ms)")

    def poll(self):
        now = self.clock.now()
        c = self.card.counters()
        self.next_poll = self.clock.now() + self.poll_s
        if c is None:
            if self.clock.now() - self.last_ok > 3.0:
                raise Failure(f"card hung: no counters reply for {self.clock.now() - self.last_ok:.1f} s")
            self.next_poll = self.clock.now() + 0.5
            return
        self.last_ok = self.clock.now()
        self.log("counters", **{k: v for k, v in c.items()})
        if self.base is None:
            self.base = dict(c)
        p = self.prev or self.base
        def grew(name):
            return c.get(name, 0) - p.get(name, 0)
        ur = sum(grew(f"underruns_t{t}") for t in range(6))
        for name in ("overruns", "audio_overruns") if self.fail_overruns else ():
            if c.get(name, 0) > self.base.get(name, 0):
                raise Failure(f"{name}: {c[name] - self.base.get(name, 0)} since the start")
        if c.get("flash_verify_failures", 0) > self.base.get("flash_verify_failures", 0):
            raise Failure(f"flash verify failures: {c['flash_verify_failures']}")
        if grew("rec_page_drops") > 0 or grew("od_overflows") > 0:
            self.prev = c   # the context shows these counters as they are now
            self.underrun_context("record_drop")
            if grew("rec_page_drops") > 0:
                raise Failure(f"record page drops grew by {grew('rec_page_drops')}"
                              + (f" (overdub overflows +{grew('od_overflows')})" if grew("od_overflows") else ""))
            raise Failure(f"overdub overflows grew by {grew('od_overflows')}")
        if ur > 0:
            self.underrun_context()
            raise Failure(f"playback underruns grew by {ur}")
        self.check_seek_waits(c)
        if grew("flash_verify_retries") > 0:
            self.n_warn += 1
            msg = f"flash verify retries +{grew('flash_verify_retries')} (total {c['flash_verify_retries']})"
            self.log("warn", what="counters", msg=msg)
            print(f"[{self.t():8.1f}s] warning: {msg}")
        self.prev = c

    # -- gestures (each logs its name, then primitives)
    def gesture(self, name, **kw):
        self.log("gesture", g=name, **kw)

    def goto(self, page):
        if self.page != page:
            self.tap(COL_CUT_PAGE if page == "cut" else COL_REC_PAGE, 0)
            self.page = page

    def row(self):
        return self.rng.choice(TRACK_ROWS)

    def g_cut(self):
        self.goto("cut"); r = self.row(); x = self.rng.randrange(COLS)
        self.gesture("cut", row=r, x=x); self.tap(x, r)

    def g_hold_cut(self):
        self.goto("cut"); r = self.row(); x = self.rng.randrange(COLS)
        self.gesture("hold_cut", row=r, x=x); self.tap(x, r, self.rng.uniform(0.3, 2.0))

    def g_loop(self):
        self.goto("cut"); r = self.row()
        a, b = sorted(self.rng.sample(range(COLS), 2))
        self.gesture("loop", row=r, a=a, b=b)
        self.key(a, r, True); self.wait(self.rng.uniform(0.02, 0.15))
        self.key(b, r, True); self.wait(self.rng.uniform(0.1, 1.0))
        first = self.rng.choice([a, b])
        self.key(first, r, False); self.wait(self.rng.uniform(0.0, 0.1))
        self.key(a + b - first, r, False)

    def g_flurry(self):
        self.goto(self.rng.choice(["cut", "rec"])); r = self.row()
        n = self.rng.randint(5, 20)
        self.gesture("flurry", row=r, n=n, page=self.page)
        cols = range(COLS) if self.page == "cut" else list(MIXER_COLS) + list(SPEED_COLS)
        for _ in range(n):
            self.tap(self.rng.choice(cols), r, self.rng.uniform(0.01, 0.04))
            self.wait(self.rng.uniform(0.01, 0.06))

    def g_record(self):
        """Direct flow: tap the arm key, play with cuts meanwhile, tap again."""
        self.goto("rec"); r = self.row()
        arm = COL_ARM if self.rng.random() < 0.8 else COL_ARM2
        dur = self.rng.uniform(0.3, 5.0)
        self.gesture("record", row=r, arm=arm, seconds=round(dur, 2))
        self.tap(arm, r)
        end = self.clock.now() + dur
        while self.clock.now() < end:
            self.wait(self.rng.uniform(0.1, 0.6))
            if self.rng.random() < 0.35:   # cuts on other rows while recording
                self.goto("cut"); rr = self.rng.choice([x for x in TRACK_ROWS if x != r])
                self.tap(self.rng.randrange(COLS), rr)
        self.goto("rec")
        self.tap(arm, r)

    def g_quick_hold_arm(self):
        self.goto("rec"); r = self.row()
        self.gesture("hold_arm", row=r); self.tap(COL_ARM, r, self.rng.uniform(0.3, 2.0))

    def g_overdub_toggle(self):
        self.gesture("overdub_mode"); self.tap(COL_MODE, 0)

    def g_flow_toggle(self):
        self.gesture("record_flow"); self.tap(COL_FLOW, 0)

    def g_page(self):
        p = self.rng.choice(["cut", "rec"]); self.gesture("page", page=p)
        self.page = None; self.goto(p)

    def g_mixer(self):
        self.goto("rec"); r = self.row(); x = self.rng.choice(MIXER_COLS)
        self.gesture("mixer", row=r, x=x); self.tap(x, r)

    def g_filter(self):
        self.goto("rec"); r = self.row(); x = self.rng.choice(MIXER_COLS)
        self.gesture("filter", row=r, x=x)
        self.key(COL_REV, r, True); self.wait(self.rng.uniform(0.35, 0.8))
        self.tap(x, r); self.wait(self.rng.uniform(0.05, 0.4))
        self.key(COL_REV, r, False)

    def g_pan(self):
        """Pan mode: both arm keys held, a pan key (cols 2..15), release.
        Released quickly without a pan key it records A+B (Direct flow)."""
        self.goto("rec"); r = self.row(); x = self.rng.randrange(2, COLS)
        self.gesture("pan", row=r, x=x)
        self.key(COL_ARM, r, True); self.wait(self.rng.uniform(0.0, 0.08))
        self.key(COL_ARM2, r, True); self.wait(self.rng.uniform(0.1, 0.5))
        if self.rng.random() < 0.85:
            self.tap(x, r); self.wait(self.rng.uniform(0.02, 0.2))
        self.key(COL_ARM2, r, False); self.key(COL_ARM, r, False)

    def g_lane_switch(self):
        """Arm on one output, tap the other arm key while it listens or
        records (moves the take there), stop with that key."""
        self.goto("rec"); r = self.row()
        a = self.rng.choice([COL_ARM, COL_ARM2]); b = COL_ARM + COL_ARM2 - a
        self.gesture("lane_switch", row=r, first=a)
        self.tap(a, r); self.wait(self.rng.uniform(0.3, 2.0))
        self.tap(b, r); self.wait(self.rng.uniform(0.3, 2.0))
        self.tap(b, r)

    def g_reverse(self):
        self.goto("rec"); r = self.row(); self.gesture("reverse", row=r); self.tap(COL_REV, r)

    def g_speed(self):
        self.goto("rec"); r = self.row(); x = self.rng.choice(SPEED_COLS)
        self.gesture("speed", row=r, x=x); self.tap(x, r)

    def g_play(self):
        self.goto("rec"); r = self.row()
        hold = 1.2 if self.rng.random() < 0.08 else None   # long press = gated playback
        self.gesture("play", row=r, hold=hold); self.tap(COL_PLAY, r, hold)

    def g_group(self):
        self.goto("rec"); a, b = self.rng.sample(list(TRACK_ROWS), 2)
        self.gesture("group", rows=[a, b])
        self.key(COL_PLAY, a, True); self.wait(0.1); self.key(COL_PLAY, b, True); self.wait(0.2)
        self.key(COL_PLAY, a, False); self.key(COL_PLAY, b, False)

    def g_pattern(self):
        x = self.rng.choice(PATTERN_COLS); self.gesture("pattern", x=x); self.tap(x, 0)

    def g_recall(self):
        x = self.rng.choice(RECALL_COLS); self.gesture("recall", x=x); self.tap(x, 0)

    def g_master(self):
        x = self.rng.randrange(COLS); self.gesture("master", x=x); self.tap(x, MASTER_ROW)

    def g_delete_combo(self):
        """DELETE + a pattern, recall, arm or cut key (clears it)."""
        targets = [(x, 0) for x in list(PATTERN_COLS) + list(RECALL_COLS)]
        if self.page == "rec":
            targets += [(COL_ARM, r) for r in TRACK_ROWS]
        else:
            targets += [(self.rng.randrange(COLS), r) for r in TRACK_ROWS]
        x, y = self.rng.choice(targets)
        self.gesture("delete_combo", x=x, y=y)
        self.key(COL_DELETE, 0, True); self.wait(self.rng.uniform(0.1, 0.4))
        self.tap(x, y); self.wait(0.05)
        self.key(COL_DELETE, 0, False)

    def g_delete_reset(self):
        """DELETE alone for 5 s: resets the REC page parameters (rare)."""
        self.delete_resets += 1
        self.gesture("delete_reset"); self.tap(COL_DELETE, 0, 5.3)

    def g_monitor(self):
        self.gesture("monitor"); self.tap(COL_MONITOR, 0)

    def g_rig(self):
        t = self.rng.randrange(6)
        op = self.rng.choice([PLAY, PLAY, STOP, LOOP, LOOP, PAN, LPF, OVERDUB, TOUCH, REC_START])
        if op == PLAY:
            self.cmd(PLAY, t, self.rng.randrange(7) | (0x80 if self.rng.random() < 0.3 else 0))
        elif op == LOOP:
            a, b = sorted(self.rng.sample(range(16), 2))
            self.cmd(LOOP, t, (a << 4) | b if self.rng.random() < 0.7 else 0)
        elif op == PAN:
            self.cmd(PAN, t, self.rng.randrange(13))
        elif op == LPF:
            self.cmd(LPF, t, self.rng.randrange(5))
        elif op == OVERDUB:
            self.cmd(OVERDUB, 0, (self.rng.randrange(2)) | (self.rng.randrange(5) << 1))
        elif op == REC_START:
            self.cmd(REC_START, t)
            self.wait(self.rng.uniform(0.2, 4.0))
            self.cmd(REC_STOP, t)
        else:
            self.cmd(op, t)

    # -- speed work: wraps and cuts at 2x / 4x / fractional / reverse
    FAST_SPEEDS = [5, 6, 6, 2, 4, 1, 0]   # PLAY arg: 2x, 4x, 4x, 2/3x, 3/2x, 1/2x, 1/4x

    def fast(self, t):
        """Play track t at a random non-1x speed, reverse 40 % of the time."""
        sp = self.rng.choice(self.FAST_SPEEDS) | (0x80 if self.rng.random() < 0.4 else 0)
        self.cmd(PLAY, t, sp)
        return sp

    def g_fast_cuts(self):
        """A track at 2x / 4x / 2/3x / 3/2x / 1/2x / 1/4x (or reversed), then
        cuts and short two-key loops on it: the loops wrap every few tens of
        ms at 4x, the cuts land mid-fade."""
        t = self.rng.randrange(6)
        sp = self.fast(t)
        self.goto("cut")
        n = self.rng.randint(4, 12)
        self.gesture("fast_cuts", row=t + 1, speed=sp, n=n)
        for _ in range(n):
            if self.rng.random() < 0.35:
                a = self.rng.randrange(COLS - 1)
                b = min(COLS - 1, a + self.rng.randint(1, 3))
                self.key(a, t + 1, True); self.wait(self.rng.uniform(0.02, 0.08))
                self.key(b, t + 1, True); self.wait(self.rng.uniform(0.3, 1.5))
                self.key(b, t + 1, False); self.key(a, t + 1, False)
            else:
                self.tap(self.rng.randrange(COLS), t + 1)
            self.wait(self.rng.uniform(0.05, 0.8))
        if self.rng.random() < 0.5:
            self.cmd(LOOP, t, 0)

    def g_fast_pattern(self):
        """Record a pattern of cuts on tracks at 2x / 4x / fractional /
        reverse speeds, let it replay a few times, sometimes stop it."""
        x = self.rng.choice(PATTERN_COLS)
        rows = self.rng.sample(range(6), self.rng.randint(1, 3))
        speeds = [self.fast(t) for t in rows]
        self.gesture("fast_pattern", x=x, rows=[t + 1 for t in rows], speeds=speeds)
        self.key(COL_DELETE, 0, True); self.wait(0.15)      # clear the slot first
        self.tap(x, 0); self.wait(0.05)
        self.key(COL_DELETE, 0, False); self.wait(0.2)
        self.goto("cut")
        self.tap(x, 0)                                       # arm: the next key records
        for _ in range(self.rng.randint(5, 15)):
            self.tap(self.rng.randrange(COLS), self.rng.choice(rows) + 1)
            self.wait(self.rng.uniform(0.05, 0.5))
        self.tap(x, 0)                                       # stop recording: loop playback
        self.wait(self.rng.uniform(2.0, 8.0))
        if self.rng.random() < 0.6:
            self.tap(x, 0)                                   # playback off

    def g_od_4x(self):
        """An overdub that must commit while other tracks play at 4x (some
        reversed): a fresh 2.5-4 s take on one track (Replace), the others at
        4x, then Overdub mode, REC_START, a few loops, REC_STOP, the finish
        pass. od_commits must grow (counted in od4x_ok / od4x_n)."""
        t = self.rng.randrange(6)
        others = self.rng.sample([u for u in range(6) if u != t], self.rng.randint(2, 5))
        length = self.rng.uniform(2.5, 4.0)
        self.gesture("od_4x", track=t + 1, others=[u + 1 for u in others], seconds=round(length, 2))
        self.cmd(OVERDUB, 0, 0)
        self.cmd(LOOP, t, 0)
        self.cmd(REC_START, t)
        self.wait(length)
        self.cmd(REC_STOP, t)
        self.wait(3.5)                                       # flush + header write
        for u in others:
            self.cmd(LOOP, u, 0)
            self.cmd(PLAY, u, 6 | (0x80 if self.rng.random() < 0.4 else 0))
        self.cmd(PLAY, t, 3)                                 # overdub needs 1x forward, no loop
        self.cmd(OVERDUB, 0, 1 | (self.rng.randrange(1, 5) << 1))
        k0 = self.card.counters()
        self.cmd(REC_START, t)
        self.wait(length * self.rng.uniform(1.5, 3.5))
        self.cmd(REC_STOP, t)
        self.wait(length + 1.5)                              # the finish pass runs to the wrap
        k1 = self.card.counters()
        self.cmd(OVERDUB, 0, 0)
        self.od4x_n += 1
        if k0 and k1 and k1.get("od_commits", 0) > k0.get("od_commits", 0):
            self.od4x_ok += 1
            self.log("od_4x", track=t + 1, committed=True)
        else:
            self.n_warn += 1
            self.log("warn", what="od_4x", msg=f"overdub on t{t + 1} with {len(others)} tracks at 4x: no commit")
            print(f"[{self.t():8.1f}s] warning: overdub on t{t + 1} with tracks at 4x did not commit")

    GESTURES = [  # (weight, method)
        (30, "g_cut"), (8, "g_hold_cut"), (10, "g_loop"), (5, "g_flurry"), (8, "g_record"),
        (3, "g_quick_hold_arm"), (2, "g_overdub_toggle"), (1, "g_flow_toggle"), (4, "g_page"),
        (5, "g_mixer"), (4, "g_filter"), (2, "g_pan"), (2, "g_lane_switch"), (5, "g_reverse"), (6, "g_speed"),
        (6, "g_play"), (1, "g_group"), (4, "g_pattern"), (4, "g_recall"), (2, "g_master"),
        (1, "g_delete_combo"), (1, "g_monitor"), (8, "g_rig"),
        (6, "g_fast_cuts"), (2, "g_fast_pattern"), (2, "g_od_4x"),
    ]

    def step(self):
        total = sum(w for w, _ in self.GESTURES)
        r = self.rng.uniform(0, total)
        for w, name in self.GESTURES:
            r -= w
            if r <= 0:
                break
        # the 5 s DELETE reset clears a lot: at most about once per 20 minutes
        if self.rng.random() < 0.002 and self.t() > 1200 * self.delete_resets:
            name = "g_delete_reset"
        getattr(self, name)()
        # between gestures: mostly short gaps, sometimes a listen
        self.wait(self.rng.choice([self.rng.uniform(0.02, 0.3)] * 4 + [self.rng.uniform(0.5, 4.0)]))

    def run(self, minutes):
        self.last_ok = self.clock.now()
        self.poll()
        end = self.clock.now() + minutes * 60
        while self.clock.now() < end:
            self.step()

    def replay(self, path):
        """Re-send the primitives of a log with their original timing."""
        self.last_ok = self.clock.now()
        self.poll()
        for line in open(path):
            rec = json.loads(line)
            if rec["kind"] not in ("key", "cmd", "gesture"):
                continue
            delay = rec["t"] - self.t()
            if delay > 0:
                self.wait(delay)
            if rec["kind"] == "gesture":
                self.log("gesture", **{k: v for k, v in rec.items() if k not in ("t", "seed", "kind")})
            elif rec["kind"] == "key":
                self.key(rec["x"], rec["y"], rec["down"])
            else:
                self.cmd(rec["code"], rec["track"], rec["arg"])
        self.wait(self.poll_s + 0.1)

    def print_last(self):
        print(f"last {len(self.last)} actions (seed {self.seed}):")
        for rec in self.last:
            extra = {k: v for k, v in rec.items() if k not in ("t", "seed", "kind")}
            print(f"  {rec['t']:9.3f}  {rec['kind']:7s} {json.dumps(extra)}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--minutes", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--no-audio", action="store_true", help="don't use the M6")
    ap.add_argument("--signal", choices=["sine", "noise"], default="sine")
    ap.add_argument("--poll", type=float, default=2.0, help="counter poll interval, s")
    ap.add_argument("--replay", help="replay an actions.jsonl")
    ap.add_argument("--dry-run", action="store_true", help="fake card and audio, virtual time")
    ap.add_argument("--dry-fail", choices=["hang", "overruns", "rec_page_drops", "underruns_t0", "click"],
                    help="dry run: make the fake card fail this way after a minute (click: unexplained "
                         "clicks in the fake audio from then on)")
    ap.add_argument("--runs-dir", default=os.path.join(HERE, "runs"))
    ap.add_argument("--allow-overruns", action="store_true", help="don't fail on overruns")
    ap.add_argument("--fail-clicks", action="store_true",
                    help="exit 1 if the audio check found clicks with no key or command near")
    a = ap.parse_args(argv)

    seed = a.seed if a.seed is not None else int(time.time()) % 100000
    base = os.path.join(a.runs_dir, time.strftime("%Y%m%d-%H%M%S") + f"-s{seed}" + ("-dry" if a.dry_run else ""))
    run_dir, n = base, 1
    while os.path.exists(run_dir):  # two runs in the same second
        run_dir, n = f"{base}-{n}", n + 1
    os.makedirs(run_dir)
    rng = random.Random(seed)

    if a.dry_run:
        clock = VirtualClock()
        card = FakeCard(clock, random.Random(seed + 1),
                        fail_at=60.0 if a.dry_fail and a.dry_fail != "click" else None,
                        fail_kind=a.dry_fail or "hang")
    else:
        import rig
        clock = RealClock()
        card = rig.connect()
        card.reset()

    m = Monkey(card, clock, rng, seed, run_dir, poll_s=a.poll, fail_overruns=not a.allow_overruns)
    audio = None
    if not a.no_audio:
        check = AudioCheck(m.log, a.signal, save_dir=run_dir)
        # dry run: with --fail-clicks no random clicks, so only --dry-fail click fails
        audio = (FakeAudio(check, random.Random(seed + 2), click_p=0.0 if a.fail_clicks else 0.05,
                           far_click_from=60.0 if a.dry_fail == "click" else None)
                 if a.dry_run else M6Audio(check, a.signal))
        m.attach_audio(audio)
        audio.start()
    print(f"monkey: seed {seed}, {a.minutes} min{' (dry run)' if a.dry_run else ''}, log {run_dir}/actions.jsonl")
    status = 0
    try:
        if a.replay:
            m.replay(a.replay)
        else:
            m.run(a.minutes)
    except Failure as e:
        status = 1
        m.log("fail", msg=str(e))
        print(f"\nFAIL at {m.t():.1f} s: {e}")
        m.print_last()
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        try:
            m.release_all()
        except Exception:
            pass
        if audio:
            audio.stop()
        warns = m.n_warn + (audio.check.warnings if audio else 0)
        if audio:
            print(audio.check.summary())
            bad = audio.check.clicks_isolated
            if a.fail_clicks and bad and status == 0:
                status = 1
                print(f"FAIL: {bad} clicks with no key or command near ({audio.check.clicks_knee} on loud crests)")
        print(f"{m.n_actions} actions in {m.t():.1f} s, {warns} warnings; "
              f"overdubs with tracks at 4x: {m.od4x_ok}/{m.od4x_n} committed; log {run_dir}/actions.jsonl")
        m.log_f.close()
    return status


if __name__ == "__main__":
    sys.exit(main())
