#!/usr/bin/env python3
"""Hardware monkey test: random grid gestures and rig commands on the card.

Drives a perf build of MLRws through the test rig (rig.py: virtual 16x8 grid
over USB, rig commands, counters) with seeded random gestures weighted
toward what players do: taps, holds, two-key loops, fast flurries on a row,
arm + record, cuts while recording, overdub toggles, page switches, mixer,
filter, speed, reverse, patterns and recalls. Every few seconds it reads the
counters and fails on a hung card, overruns, flash verify failures,
growing underruns / record page drops / overdub overflows, or (perf builds
since s12) a cut that waited silent for core 1 longer than SEEK_WAIT_MAX_MS:
a cut whose old audio would run dry first fades out and waits for the
handoff (mlr.c seek_wait_check), a declicked gap counted apart from the
underruns, allowed while short. Optionally it
plays a 1 kHz tone (or noise) into the card through a MOTU M6 and checks
the card's output for dead air and clicks (warnings only).

  monkey.py --minutes 30 [--seed 7] [--no-audio]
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
# REC page track rows: 0 arm (1 balance in stereo / In 2 arm in dual mono),
# 2..6 mixer (filter while 7 is held), 7 reverse, 8..14 speed (11 = 1x), 15 play
COL_ARM, COL_ARM2, MIXER_COLS, COL_REV, SPEED_COLS, COL_PLAY = 0, 1, range(2, 7), 7, range(8, 15), 15
MASTER_ROW = 7
SEEK_WAIT_MAX_MS = 20.0   # longest silent wait of a faded-out cut (the sim's limit too)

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
        self.c = {"layout": 1, "sample_rate": 32000, "samples": 0, "overruns": 0,
                  "rec_page_drops": 0, "od_overflows": 0, "flash_verify_retries": 0,
                  "flash_verify_failures": 0, **{f"underruns_t{t}": 0 for t in range(6)}}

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
        return True

    def counters(self):
        self.idle(0.003)
        if self._broken():
            if self.fail_kind == "hang":
                self.idle(1.0)  # request timeout
                return None
            self.c[self.fail_kind] = self.c.get(self.fail_kind, 0) + 1
        self.c["samples"] = int(self.clock.now() * 32000)
        if self.rng.random() < 0.01:
            self.c["flash_verify_retries"] += 1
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
    save_dir/click-<t>.npy (48 kHz float) for a look. Warnings only."""
    MAX_TONES = 4
    TONE_RANGE_DB = 30.0
    CLICK_MAX_MS = 3
    GESTURE_BEFORE_S = 0.03   # a click this long before the key (timing slack)
    GESTURE_AFTER_S = 0.15    # ... or this long after it (USB, the UI tick, a block, a fade)

    def __init__(self, log, signal="sine", events=None, save_dir=None):
        self.log, self.signal = log, signal
        self.events, self.save_dir = events, save_dir
        self.silent_s = 0
        self.warnings = 0
        self.clicks_expected = 0
        self.clicks_isolated = 0
        self.changes = 0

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
        isolated, expected = [], []
        for ms, ln in clicks:
            at = None if t0 is None else t0 + ms / 1000.0
            (expected if at is not None and self.near_gesture(at) else isolated).append(
                round(at, 3) if at is not None else ms)
        self.clicks_expected += len(expected)
        self.clicks_isolated += len(isolated)
        self.changes += len(changes)
        self.log("audio_clicks", t0=None if t0 is None else round(t0, 3), isolated=isolated, expected=expected,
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
            self.warn(t, f"click: {len(isolated)} with no key or command near (at {where} {isolated[:5]}){saved}")

    def warn(self, t, msg):
        self.warnings += 1
        self.log("warn", what="audio", msg=msg)
        print(f"[{t:8.1f}s] warning: {msg}")

    def summary(self):
        return (f"clicks {self.clicks_isolated} isolated, {self.clicks_expected} at a key or command; "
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
    with a click or a dropout, through the same analysis."""
    def __init__(self, check, rng):
        import numpy as np
        self.np, self.check, self.rng, self.next_t = np, check, rng, 1.0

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
            if r < 0.05:
                x[self.rng.randrange(SR)] += 0.8   # a click
            elif r < 0.08:
                x[:] = 0                           # silence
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
        s12, 0xE9): logged; the longest must stay under SEEK_WAIT_MAX_MS."""
        core1 = getattr(self.card, "core1", None)
        try:
            c1 = core1() if core1 else None
        except Exception:
            return
        if not c1 or "seek_wait_max" not in c1:
            return
        ms = 1000.0 * c1["seek_wait_max"] / (c.get("sample_rate") or 32000)
        waits = (c1["seek_wait_episodes"], sum(c1["seek_waits"]))
        if waits != getattr(self, "last_waits", None):
            self.last_waits = waits
            self.log("seek_waits", episodes=waits[0], frames=c1["seek_waits"], max_ms=round(ms, 2),
                     **({"yields": c1["seek_yields"]} if "seek_yields" in c1 else {}))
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

    def g_balance(self):
        self.goto("rec"); r = self.row(); x = self.rng.choice(MIXER_COLS)
        self.gesture("balance", row=r, x=x)
        self.key(COL_ARM2, r, True); self.wait(self.rng.uniform(0.1, 0.5))
        self.tap(x, r); self.key(COL_ARM2, r, False)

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

    GESTURES = [  # (weight, method)
        (30, "g_cut"), (8, "g_hold_cut"), (10, "g_loop"), (5, "g_flurry"), (8, "g_record"),
        (3, "g_quick_hold_arm"), (2, "g_overdub_toggle"), (1, "g_flow_toggle"), (4, "g_page"),
        (5, "g_mixer"), (4, "g_filter"), (2, "g_balance"), (5, "g_reverse"), (6, "g_speed"),
        (6, "g_play"), (1, "g_group"), (4, "g_pattern"), (4, "g_recall"), (2, "g_master"),
        (1, "g_delete_combo"), (1, "g_monitor"), (8, "g_rig"),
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
    ap.add_argument("--dry-fail", choices=["hang", "overruns", "rec_page_drops", "underruns_t0"],
                    help="dry run: make the fake card fail this way after a minute")
    ap.add_argument("--runs-dir", default=os.path.join(HERE, "runs"))
    ap.add_argument("--allow-overruns", action="store_true", help="don't fail on overruns (2.0 firmware)")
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
        card = FakeCard(clock, random.Random(seed + 1), fail_at=60.0 if a.dry_fail else None,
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
        audio = FakeAudio(check, random.Random(seed + 2)) if a.dry_run else M6Audio(check, a.signal)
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
        print(f"{m.n_actions} actions in {m.t():.1f} s, {warns} warnings; log {run_dir}/actions.jsonl")
        m.log_f.close()
    return status


if __name__ == "__main__":
    sys.exit(main())
