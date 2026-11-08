#!/usr/bin/env python3
"""MLRws test rig: talk to the card over USB as a virtual 16x8 grid.

The card picks its USB mode at boot. Open the port within ~2 s of boot and
stay silent: the card then runs grid (mext) mode and sends its discovery
queries, which this answers. The perf build also answers the rig messages
(mext address 0xE, see main.cpp). Standard library only.
"""
import glob
import os
import select
import struct
import termios
import time

COLS, ROWS = 16, 8
COUNTER_NAMES = [
    "layout", "sample_rate", "samples", "max_us", "overruns",
    "audio_max_us", "audio_overruns", "ui_max_us", "ui_overruns",
    *[f"underruns_t{t}" for t in range(6)],
    *[f"ring_min_t{t}" for t in range(6)],
    "page_ring_max", "rec_page_drops", "erase_holds", "erase_forced",
    "flash_erase_max_us", "flash_program_max_us", "refill_max_us", "seek_max_us",
    "od_passes", "od_commits", "od_junctions", "od_starves", "od_overflows",
    "od_ring_max", "grid_event_drops", "cmd_ack",
    "flash_verify_retries", "flash_verify_failures",
    # step 7: overdub passes into the spare, background erase (appended)
    "od_skips", "od_erase_waits", "od_lands", "bg_erases", "bg_fallbacks",
    "sus_suspends", "sus_xip_off_max_us",
    # step 8: takes behind the spare's erase (appended; see rec_state())
    "rec_state", "rec_busy",
]


def rec_state(k):
    """Decode the rec_state counter word: the track recording (-1 none),
    flushing, spare erased, a mono / stereo take may start now, takes
    started behind the spare's erase. From s18 on (v2) also the take
    REC_START records: take_ready (the card's own REC_START test),
    take_stereo, the plugged inputs, stereo input mode, held off (overdub
    session, record limit), a REC_START waiting to start. Before v2
    take_ready is the mono bit, take_stereo None. None if the firmware
    lacks rec_state."""
    if not k or "rec_state" not in k:
        return None
    w = k["rec_state"]
    v2 = bool(w & 0x8000)
    return {"rec_track": (w & 0xF) - 1, "flushing": bool(w & 0x10), "spare_ready": bool(w & 0x20),
            "take_ready_mono": bool(w & 0x40), "take_ready_stereo": bool(w & 0x80),
            "v2": v2, "take_ready": bool(w & (0x100 if v2 else 0x40)),
            "take_stereo": bool(w & 0x200) if v2 else None,
            "in1": bool(w & 0x400) if v2 else None, "in2": bool(w & 0x800) if v2 else None,
            "stereo_mode": bool(w & 0x1000) if v2 else None, "held": bool(w & 0x2000),
            "rec_waiting": bool(w & 0x4000), "takes_behind": w >> 16}


def take_plan_text(rs):
    """The take REC_START records and why (v2 rec_state), for the log."""
    if not rs or not rs["v2"]:
        return "take plan unknown (rec_state before s18)"
    jacks = "+".join(n for n, on in (("In 1", rs["in1"]), ("In 2", rs["in2"])) if on) or "none"
    return (f"{'stereo' if rs['stereo_mode'] else 'dual mono'} mode, plugged: {jacks}: "
            f"{'stereo' if rs['take_stereo'] else 'mono'} takes")

# perf commands (main.cpp PERF_CMD_*)
PLAY, STOP, REC_START, REC_STOP, TOUCH = 1, 2, 3, 4, 5
LOOP, PAN, LPF, OVERDUB = 7, 9, 11, 13
DEFAULTS = 14  # s11 on: the known state (REC page reset, monitor on, Replace, Direct)


def card_ports():
    """Serial ports of MLRws cards only (USB 2E8A:10C2), via ioreg."""
    import subprocess
    out = subprocess.run(["ioreg", "-r", "-c", "IOUSBHostDevice", "-l", "-w0"],
                         capture_output=True, text=True).stdout
    ports, vid, pid = [], None, None
    for line in out.splitlines():
        if '"idVendor" =' in line:
            vid = int(line.split("=")[1])
        elif '"idProduct" =' in line:
            pid = int(line.split("=")[1])
        elif '"IOCalloutDevice" =' in line and (vid, pid) == (0x2E8A, 0x10C2):
            ports.append(line.split('"')[3])
        elif line.lstrip("| ").startswith("+-o"):
            if "IOUSBHostDevice" in line:
                vid = pid = None
    return sorted(set(ports))


def find_port():
    ports = card_ports()
    return ports[0] if ports else None


class Card:
    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(self.fd)
        a[0] = 0
        a[1] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[3] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, a)
        self.buf = b""
        self.leds = [[0] * COLS for _ in range(ROWS)]
        self.replies = {}

    def close(self):
        os.close(self.fd)

    def write(self, data):
        os.write(self.fd, bytes(data))

    def _read(self, timeout):
        r, _, _ = select.select([self.fd], [], [], timeout)
        if r:
            try:
                self.buf += os.read(self.fd, 4096)
            except BlockingIOError:
                pass

    def _need(self, n):
        return len(self.buf) >= n

    def pump(self, timeout=0.05):
        """Read and parse what the card sent; answer grid discovery."""
        self._read(timeout)
        while self.buf:
            h = self.buf[0]
            if h == 0xFF:
                self.buf = self.buf[1:]
            elif h == 0x00:          # query caps -> one led-grid subsystem
                self.buf = self.buf[1:]
                self.write([0x00, 0x01, 0x01])
            elif h == 0x01:          # query id
                self.buf = self.buf[1:]
                self.write(bytes([0x01]) + b"m-rig-vgrid".ljust(32, b"\0"))
            elif h == 0x05:          # query size
                self.buf = self.buf[1:]
                self.write([0x03, COLS, ROWS])
            elif h in (0x17, 0x19):  # intensity / all level
                if not self._need(2):
                    return
                self.buf = self.buf[2:]
            elif h == 0x18:          # led level set x y l
                if not self._need(4):
                    return
                x, y, lv = self.buf[1:4]
                if x < COLS and y < ROWS:
                    self.leds[y][x] = lv
                self.buf = self.buf[4:]
            elif h == 0x1A:          # led level map x y + 32 bytes (packed 4-bit)
                if not self._need(35):
                    return
                xo, yo = self.buf[1], self.buf[2]
                d = self.buf[3:35]
                for i in range(64):
                    lv = (d[i >> 1] >> 4) if (i & 1) == 0 else (d[i >> 1] & 0x0F)
                    x, y = xo + (i & 7), yo + (i >> 3)
                    if x < COLS and y < ROWS:
                        self.leds[y][x] = lv
                self.buf = self.buf[35:]
            elif h in (0xE0, 0xE1, 0xE2, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xEB, 0xEC, 0xED,
                       0xEE, 0xEF):
                if not self._need(2):
                    return
                n = self.buf[1]
                if not self._need(2 + 4 * n):
                    return
                self.replies[h] = list(struct.unpack(f"<{n}I", self.buf[2:2 + 4 * n]))
                self.buf = self.buf[2 + 4 * n:]
            else:                    # unknown: drop a byte and resync
                self.buf = self.buf[1:]

    def request(self, msg, hdr, timeout=1.0):
        self.replies.pop(hdr, None)
        self.write(msg)
        end = time.time() + timeout
        while time.time() < end:
            self.pump(0.02)
            if hdr in self.replies:
                return self.replies[hdr]
        return None

    def counters(self):
        w = self.request([0xE0], 0xE0)
        return dict(zip(COUNTER_NAMES, w)) if w else None

    def hist(self):
        return self.request([0xE5], 0xE5)

    def cycles(self):
        """Core-0 cycles per sample: max and mean of the audio ISR, the
        mixer, the filters and (deferred DSP) the worker's ProcessSample
        (192 MHz: 8000 cycles = 41.7 us). Load = isr_avg + work_avg."""
        w = self.request([0xE7], 0xE7)
        if not w:
            return None
        n = max(w[2], 1)
        return {"isr_max": w[0], "isr_avg": w[1] * 16 // n,
                "mix_max": w[3], "mix_avg": w[4] * 16 // n,
                "filt_max": w[5], "filt_avg": w[6] * 16 // n,
                # deferred DSP: ProcessSample in the worker, ISR time left out
                "work_max": w[7] if len(w) > 7 else 0,
                "work_avg": w[8] * 16 // n if len(w) > 8 else 0,
                "defer_underruns": w[9] if len(w) > 9 else 0,
                "defer_min_level": w[10] if len(w) > 10 else 0,
                "pwm_avg": w[11] * 16 // n if len(w) > 11 else 0}

    PROBES = ["card pre", "knob/dispatch", "UI+rec+CV", "master knob",
              "mixer rest", "monitor+out", "after mix to end", "card post",
              "mix per-track pre", "mix fetch+vol+fade", "mix route", "unused"]

    def probes(self, count):
        """Per-probe cycles: {name: (max, avg)} over `count` ISR calls."""
        w = self.request([0xE8], 0xE8)
        if not w:
            return None
        n, h = max(count, 1), len(w) // 2
        return {name: (w[i], w[h + i] * 16 // n) for i, name in enumerate(self.PROBES[:h])}

    def core1(self):
        """Core 1 load: share of loop time spent in mlr_io_task, and the
        longest single call (a flash erase blocks core 1 for its length)."""
        w = self.request([0xE9], 0xE9)
        if not w:
            return None
        io, loop, n, mx, mn = w[:5]
        r = {"io_pct": 100.0 * io / max(loop, 1), "io_max_us": mx,
             "idle_call_us": mn, "iters": n, "seek_underruns": w[5:11]}
        if len(w) >= 19:  # since s12: cuts faded out, silent until core 1 hands them over
            # since s19 the longest wait's high half counts wraps faded for a late
            # wrap preview (mlr.c wrap_fade_check; 0 before)
            r.update(seek_waits=w[11:17], seek_wait_episodes=w[17], seek_wait_max=w[18] & 0xFFFF,
                     wrap_fades=w[18] >> 16)
        if len(w) >= 20:  # since s14: cuts serve_seeks left pending for a ring due a refill
            r.update(seek_yields=w[19])
        return r

    def profile(self, wait=0.4, core=0):
        """One profiler batch: the card's PC samples (1024 since s10, 2048 before;
        RAM offset / 4, 0xFFFF = flash)."""
        hdr = 0xEC if core else 0xEB
        self.request([hdr], hdr)
        self.idle(wait)
        out = []
        for k in range(32):
            w = self.request([0xEA, k], 0xEA)
            if not w:
                return out
            for v in w[1:]:
                out += [v & 0xFFFF, v >> 16]
            if len(out) >= w[0]:
                break
        return out[:w[0]]

    def input_lpf(self, hz):
        """Set the input low-pass cutoff (100 Hz steps, 0 = off); returns it."""
        w = self.request([0xE4, min(255, int(round(hz / 100)))], 0xE4)
        return w[0] if w else None

    def stereo_bench(self, stereo, filt, frac, block, kernel=False):
        """Stereo-engine CPU test (core 1): cycles per output frame, six tracks.
        kernel: through the block mixer kernel (mix_block.c) instead of the
        inline sketch."""
        mode = ((1 if stereo else 0) | (2 if filt else 0) | (4 if frac else 0) |
                (8 if kernel else 0) | (block << 8))
        w = self.request([0xEE, mode & 0xFF, mode >> 8], 0xEE, timeout=3.0)
        return w[0] / 16 if w else None

    def flashchar(self, sub, a=0, b=0, c=0, d=0, timeout=30.0):
        """Flash characterization (rig EF, flashchar.c). Blocks core 1 for up
        to seconds; word 0 is the status (0 ok, 1 refused: chip not 16 MB,
        2 bad args, 3 timeout). sub 0 = ID + SFDP, 1 = erase times (a kind
        0/1/2 = 4/32/64 KB, b runs), 2 = page program times (a pages),
        3 = erase suspend (a kind, b suspends, c gap x100 us, d hold x20 us),
        0x10 = flash_sus.c erase with XIP reads (a kind, b slice x50 us,
        c period x100 us, d reads per pause, bit 7 = resume/poll/pause),
        0x11 = flash_sus.c overdub pattern (a kind, b slice x50 us,
        c rate KB/s, d erase units); see flashsus.py. 4 = driver error."""
        return self.request([0xEF, sub, a, b, c, d], 0xEF, timeout=timeout)

    def verify_last(self):
        """Last flash verify mismatch: off, diff, blank, extra, sum before, sum after."""
        w = self.request([0xEF, 0x80, 0, 0, 0, 0], 0xEF)
        return dict(zip(("off", "diff", "blank", "extra", "sum_before", "sum_after"), w)) if w else None

    def tracks(self):
        """Per track: RAM length, has_content, playing, header magic, header frames, sum of 1 KB of audio."""
        w = self.request([0xEF, 0x81, 0, 0, 0, 0], 0xEF)
        if not w:
            return None
        return [dict(length=w[i], content=w[i+1] & 1, playing=w[i+1] >> 1 & 1, magic=hex(w[i+2]),
                     frames=w[i+3], sum=hex(w[i+4])) for i in range(0, len(w), 5)]

    def sections(self):
        return self.request([0xE6], 0xE6)

    def reset(self):
        return self.request([0xE1], 0xE1) is not None

    def cmd(self, op, track=0, arg=0):
        """Run a perf command; waits for the card to take it."""
        before = self.request([0xE2, 0, 0, 0, 0], 0xE2)
        word = (op << 24) | (track << 16) | (arg << 8)
        self.request([0xE2] + list(struct.pack("<I", word)), 0xE2)
        end = time.time() + 1.0
        while time.time() < end:
            ack = self.request([0xE2, 0, 0, 0, 0], 0xE2)
            if ack and before and ack[0] > before[0]:
                return True
        return False

    def key(self, x, y, down):
        self.write([0x21 if down else 0x20, x, y])

    def tap(self, x, y, hold=0.03):
        self.key(x, y, True)
        self.idle(hold)
        self.key(x, y, False)

    def idle(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.pump(0.02)

    def bootloader(self):
        self.write([0xE3])


def connect(wait=30.0):
    """Wait for the card's port and open it at once (keeps grid mode)."""
    end = time.time() + wait
    while time.time() < end:
        p = find_port()
        if p:
            try:
                card = Card(p)
                card.idle(3.0)  # detection window + discovery
                return card
            except OSError:
                pass
        time.sleep(0.05)
    raise SystemExit("card port not found")


BOOTSEL_VOLUME = "/Volumes/RPI-RP2"


def wait_power_cycle(timeout=900.0, log=print):
    """Wait for the card's port to go away and come back, then open it at
    once: the rig port only works when opened right after the card boots."""
    if find_port():
        log("power-cycle the module now (waiting for its USB port to drop)")
        while find_port():
            time.sleep(0.05)
    else:
        log("waiting for the card to boot")
    return connect(timeout)


def flash_uf2(card, uf2, timeout=20.0):
    """Reboot the card into its bootloader through the rig, copy a UF2 and
    reconnect inside the new firmware's boot window. Returns the new Card."""
    import subprocess
    card.bootloader()
    end = time.time() + timeout
    while not os.path.isdir(BOOTSEL_VOLUME) and time.time() < end:
        time.sleep(0.1)
    if not os.path.isdir(BOOTSEL_VOLUME):
        raise RuntimeError("no BOOTSEL drive after the rig bootloader command")
    try:
        card.close()
    except OSError:
        pass
    time.sleep(2.0)
    # the drive ejects itself once the copy lands, so cp may report an error
    subprocess.run(["cp", "-X", uf2, BOOTSEL_VOLUME + "/"], stderr=subprocess.DEVNULL)
    return connect(60)


if __name__ == "__main__":
    c = connect()
    print(c.counters())
    print(c.hist())
