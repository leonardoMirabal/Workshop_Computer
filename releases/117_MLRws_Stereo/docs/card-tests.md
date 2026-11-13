# Card tests (`tools/rig/cardtest.py`)

One command runs a full hardware session on the card after a single power
cycle and writes `report.json` and `report.txt` to
`tools/rig/runs/<time>-cardtest/`. The exit code is 1 when any check fails.

```
cd tools/rig
python3 cardtest.py                              # all stages, firmware already on the card
python3 cardtest.py --flash ~/build/a.uf2        # reflash through the rig first
python3 cardtest.py --flash a.uf2 --flash b.uf2  # same stages on each firmware in turn
python3 cardtest.py --only monitor,quality       # connect always runs
python3 cardtest.py --only overdub               # overdub records every loop
python3 cardtest.py --monkey 10                  # add 10 minutes of monkey testing
python3 cardtest.py --dry-run                    # fake card + fake audio, virtual time
python3 cardtest.py --dry-run --dry-fail flash   # prove a stage's checks catch a fault
```

Other options: `--rate` (expected sample rate, 0 = any), `--device` (default
`M6`), `--out-ch` / `--in-ch` (default 2 / 4), `--cpu-seconds` (per cpu.py
load, default 8), `--no-cycle` (connect without waiting for a power cycle),
`--save-audio` (every capture as `.npy`), `--monkey-seed`.

The card needs a perf build (rig commands). The test records over all six
tracks.

**What the rig can't cover.** The rig emulates the grid (keys, LEDs, the
monome protocol) over the card's USB with the card as a USB *device*. A real
grid plugged into the Computer makes the card the USB *host*, a different USB
stack on core 1. A hang that only showed with a real grid (2.0.0: core 1
stopped at the 2nd take, fixed by starting the host role alone) passed every
rig run. So a release also needs a session on a real grid.

**Crash reports.** A build with `-DMLR_CRASH_REPORT=ON` plays the last crash
on Out 2 for about 22 s after the reboot (the kind, the panic message or
faulting PC, the core, the USB interrupt status or LR). Record card Out 2
and decode it with `tools/rig/crash_decode.py capture.npy MLRws.elf`.

**Open, rare, seen once:** one flash page failed its verify in a 30-minute
monkey run (seed 25643, at 606 s): a stereo take on track 6 started just
after a pattern, the page ring filled to 127 pages within a second (2781
frames dropped, no erase running), and one page read back wrong three
times. It did not come back on a replay. (A silent grid-key take on row 2,
once listed here, came from a build with the background erase off, not the
release.)

## Rig facts the tool relies on

- The rig port only works if it is opened right after the card boots. The
  tool waits for the card's USB port to disappear and come back (power-cycle
  the module when it asks), then connects at once (`rig.wait_power_cycle`).
- `--flash`: after connecting, the rig sends the bootloader command, waits
  for `/Volumes/RPI-RP2`, copies the UF2 with `cp -X` and reconnects inside
  the new firmware's boot window (`rig.flash_uf2`). Several `--flash`
  arguments chain firmwares in one session.
- Audio runs through a MOTU M6 at 48 kHz (6 in / 4 out). M6 output index 2
  feeds card In 2; card Out 2 comes back on M6 input index 4. The loop loses
  about 12 dB.
- The card saves its settings (volumes, speeds, loops, the monitor, ...)
  and reloads them at boot, so a run starts from what the last session left,
  a monkey session included. The connect stage sends DEFAULTS (rig command
  14, s11 on) to undo it, and the monkey stage sends it again at the end and
  waits for the autosave. Older firmware acks DEFAULTS and does nothing:
  there, a muted track, a slow track or the monitor off from an earlier
  monkey run fails the monitor, tracks and overdub stages (the third card
  run).
- After REC_STOP a track starts playing by itself. The tool stops every
  track before each measurement and waits 3.5 s after each take (flush and
  header write) before the next record start; the flash stage starts the
  next take as soon as the card allows it.
- The card ignores REC_START while a take may not start (landing, the spare
  still being erased too far behind). Since step 8 E0 ends with `rec_state`
  (`rig.rec_state()`: the track recording, a mono / stereo take may start,
  takes started behind the erase) and `rec_busy` (REC_START commands
  refused). Before each take the tool polls until a mono take may start
  (`take_wait`, up to 15 s), then sends REC_START and confirms the take
  started, resending for up to 2 s (`rec_start`). Since s9 the take bits
  also wait for the flush and the 0.5 s re-arm delay after it
  (`RECORD_REARM_DELAY_SAMPLES`), like the armed key's flicker; before
  that, the resends covered the delay. Firmware without `rec_state` gets
  the old fixed wait and no take checks.
- Since s18 (`rec_state` bit 15 set) bit 8 says the take REC_START records
  may start, by the card's own REC_START test, and bits 9-14 say what
  that take is: stereo or mono, In 1 / In 2 plugged (jack detect), stereo
  input mode, held off (overdub session, record limit), a REC_START
  waiting. REC_START then takes the take even while a 32 / 64 KB block of
  the spare's erase is still in flight (`mlr_take_soon`), and starts it
  when the block is done (up to ~0.3 s): before, the take bits were true
  only near the end of each block, so a REC_START sent after them mostly
  landed in the next block and was refused (card runs 8, 9: up to 10
  refusals a take; with two polls in a row required, run 9's `take_wait`
  missed those short windows and waited 1-2.4 s). `take_wait` polls bit 8
  and logs the take plan; the flash stage checks `rec_busy` is 0; stereo
  takes are held to `take_wait_stereo_max_s` (3 s) as they wait for more
  of the erase. Pulse In 2 on the card does the same: a rising edge while
  the take may not start yet starts it once it may, while the gate is high.
- PAN 6 is centre, LPF slot 4 is open, PLAY argument 3 is 1x.
- Overruns are not a failure in 2.0 (block rendering makes long calls). Real
  output dropouts show in `cycles()` `defer_underruns` and
  `defer_min_level`.

## Measurements

- SINAD counts only 20 Hz-16 kHz: the DAC images at fs - 1 kHz dominate
  otherwise.
- Noise is the RMS of a silent input in 20 Hz-16 kHz and in 4-15.5 kHz.
- Frequency response comes from a 20 Hz-16 kHz log sweep, per 1/3-octave
  band re 1 kHz. For playback the capture covers two loop periods; the
  period is found by autocorrelation and exactly one period is analysed. A
  capture shorter than the take once cut the sweep's top and looked like a
  14 kHz roll-off.
- Glitch scan: a fitted sine is subtracted, the tone is notched (iirnotch,
  Q 8), and 1 ms windows are flagged when the residual is > 8x the median or
  the envelope is < 0.5x the median. The first and last 5 ms are ignored.
  Tone playback captures stay inside one loop period, so the loop junction
  is never scanned.

## Stages and limits

All limits live in the `LIMITS` table at the top of `cardtest.py`. Every
stage also checks that the card still answers the counters request
(`responsive`), that no rig command went unacknowledged (`cmd_acks`) and that
the stage raised no exception (`error`). When the card stops answering, the
remaining stages for that firmware are skipped.

| Stage | What it does | Checks |
|---|---|---|
| connect | power cycle, optional reflash, read counters, set a known state (DEFAULTS from s11: the REC page reset, loops cleared, monitor on, Direct flow; then all stopped, Replace mode, filters open, pans centred) | counters answer; `sample_rate` == `--rate` (32000) |
| monitor | live input to output, no track playing: silence, 1 kHz at -1/-21/-41 dBFS, sweep, 5 s steady tone | silence <= -65 dBFS (20-16k), <= -70 dBFS (4-15.5k); -1 dBFS level in -22..-10 dBFS; SINAD >= 40 / 22 / 5 dB; response re 1 kHz at 4k in -3..+1.5, 8k in -6..+1.5, 12k in -10..+1.5 dB; 0 glitch ms |
| tracks | a different tone per track (500, 1k, 2k, 3k, 4k, 6k Hz), record all six, then play each alone | header (magic, frames, audio sum) changed after its own take: 6; other tracks' headers unchanged: 6; each track plays its own tone within 20 Hz above -40 dBFS: 6; takes started: 6; longest wait for a take to be allowed <= 2 s |
| quality | takes on tracks 1-6: sweep, silence, 1 kHz at -1/-21/-41 dBFS, 5.5 s steady tone; compared with the monitor | playback SINAD within 5 dB of the monitor at -1 and -21 dBFS; noise within 6 dB (both bands); level within 6 dB; response within 1.5 dB of the monitor up to 12 kHz; 0 glitch ms on the steady take; no growth of `underruns_t*`; takes started: 6; longest wait for a take <= 2 s |
| flash | 1 kHz + noise streamed in, all six tracks recorded twice (6.2 s each), back to back: each take as soon as the card allows | growth of `flash_verify_retries`, `flash_verify_failures`, `rec_page_drops`, `underruns_t*` all 0; header changed after all 12 takes; card answered after all 12 takes; takes started: 12; REC_STOP to the next take allowed <= 2 s (`take_wait_max_s`; measured: `take_waits_s`, `takes_behind`, `rec_busy`). `verify_last` (EF 0x80) is logged on any retry |
| overdub | track 1: a 3 s take of 500 Hz (tone A), played from the start; Overdub mode at dub 50 % (`OVERDUB` 1 \| slot 1 << 1); REC_START overdubs it while 1.5 kHz (tone B) plays for 4 loops, REC_STOP halfway through the 5th (its pass runs on to the wrap without input and commits); then the track plays alone | growth of `od_passes` and `od_lands` == 5 (one per loop); `od_commits` 1, `od_junctions`, `od_starves`, `od_overflows`, `rec_page_drops`, `underruns_t*` 0; tone A 4-8 dB lower after each of the 5 loops (`loops_heard` 5: a skipped pass leaves it at the same level); tone B in the playback after the session >= -40 dBFS; 0 glitch ms in that playback before the record stop's point (measured: tone A per loop, `od_skips`, `od_erase_waits`, `page_ring_max`) |
| cpu | the `cpu.py` loads (idle, 6x 1x / 3/2 / 4x reverse, filter on/off) | worst `defer_underruns` == 0; lowest `defer_min_level` >= 4 |
| monkey | `--monkey N`: `monkey.py`'s gestures on the same connection (overruns allowed), log in `monkey-<firmware>/actions.jsonl` | the run ends without a monkey failure (hung card, verify failures, page drops, overdub overflows, underruns) |

The monitor numbers feed the quality comparison. With `--only quality` the
monitor is measured first inside the quality stage.

## Report

`report.txt` is the console log: per-take lines, per-check lines and the
summary table. `report.json` holds the arguments, the limits, and per
firmware and stage the measurements (levels, SINAD, responses, glitch
positions, per-take flash counters, per-load CPU cycles, header snapshots)
and every check with its value, limit and result.

## Dry run

`--dry-run` replaces the card and the M6 with a model: input goes through an
anti-alias filter into the monitor or into a track; the output is a mild
first-order roll-off, -12 dB, plus noise; a take plays at -3 dB with its own
noise; REC_STOP starts the track playing as on the card, and the next take
may start 0.2 x the take's length later (REC_START before that counts in
`rec_busy` and is ignored, as on the card). In Overdub mode REC_START on a
track with audio overdubs it: each pass starts at the track's wrap and
mixes dub x the track + the input, the loop playing what was there before
the pass; REC_STOP mutes the input and the pass runs on to the wrap. Time is virtual, so
a full session with a 2-minute monkey stage takes about 2 s.

`--dry-fail <stage>` breaks the model in one way per stage (can repeat):

| Stage | Injected fault | Caught by |
|---|---|---|
| connect | card reports 24000 Hz | `connect.sample_rate` |
| monitor | a click in every monitor capture | `monitor.glitch_ms` (and floor checks) |
| tracks | track 3's take lands on track 2 | `tracks.*` (later stages fail too, the fault persists) |
| quality | -50 dBFS noise on playback | `quality.noise_*`, `quality.sinad_*` |
| flash | a verify retry per take; the spare erase 3x slower (a take may start 0.6 x the last take's length after it) | `flash.verify_retries`, `flash.take_wait_max_s` |
| overdub | every other pass skipped (2.0 step 7's stereo policy) | `overdub.passes`, `overdub.lands`, `overdub.loops_heard` |
| cpu | `defer_underruns` 3, `defer_min_level` 2 | `cpu.defer_*` |
| monkey | record page drops after 30 s | `monkey.failure` |
