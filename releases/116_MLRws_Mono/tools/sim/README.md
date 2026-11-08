# MLRws host simulator

Builds the track engine (`mlr.c`) on a computer, with the flash chip as a RAM
array and core 1's `mlr_io_task()` run between output samples. It is
single-threaded and deterministic, so two versions of the engine can be
compared sample by sample without a card. Default rate 24 kHz, like the
firmware.

`adpcm_model.h` builds what a track in flash must hold (the 6-bit ADPCM
codes and the keyframes) with the engine's own codec: a take is its input
encoded from a fresh encoder; an overdub pass decodes the old codes from
keyframe 0, mixes the input in and re-encodes from keyframe 0, and a pass
that ends early keeps the old codes and keyframes after that point.

## Scenarios (`sim`)

- `make` builds `sim` (`make RATE=32000` for 32 kHz).
- `sim <scenario> <in.raw> <out.raw>` records `in.raw` (int16 mono) onto
  track 1, then plays it back and writes the DAC values (int16 L/R).
  Scenarios: `play`, `open` (filter open), `revopen` (filter open, reverse
  from the start), `cuts`, `speed`, `reverse`, `overdub` (two passes, then
  the finishing pass), `odjunction` (record stop mid-pass, then a cut that
  commits early), `odstall` (core 1 stops mid-pass: the page ring overflows
  and the pass commits early; `SIM_STALL=<samples>` moves the stall).
  Afterwards it checks track 1's codes and keyframes in flash against the
  model and prints underruns, page drops and the overdub counters; exit
  status 3 if anything is off.
- Lane scenarios check that the arm key's lane (`recorded_channel`) routes
  the output: `lane` (lane 2 picked on the empty track: its pan moves to
  Out 2 at once, so the monitor follows), `lanemid` (lane switched halfway
  through the take), `odlane` (switched while an overdub runs),
  `odlanearm` (picked just before the overdub starts), `odlaneab` (an A+B
  track overdubbed on lane 1 plays on Out 1 only), `odpankeep` (a pan set
  after the pick wins) and `odsame` (an overdub on the track's own lane
  keeps its pan).
- `wraps`: a 1 kHz tone looped (two columns, the whole take) and cut every
  2500 frames at eight speeds, both directions, filter open; `wraps.py
  [sim] [-v]` records the tone, runs it and fails on a click (the tone's
  second-difference residual over 0.06 of its amplitude; the designed
  crossfades leave under 0.05). `wrapslate`: the same with core 1 late to
  the wrap previews (one only in the first ms of every 200), so most wraps
  have no crossfade ready and fade out to the seam and back in instead;
  `wraps.py sim wrapslate` also needs at least one such faded wrap.
  `wrapsfade`: no wrap preview at all, so every wrap fades out to the
  seam and back in, whatever core 1's timing (two more speeds, 1.2 s
  each).
  `seamcuts`: short loops (columns 8-9, 3-4) cut just before their seam at
  every speed, both directions, core 1 slow to come back (`SIM_LOOP_US`
  1500, `SIM_FILL_NS` 1000), so the old place crosses its seam inside some
  of the cuts' crossfades: it must fade out to the seam there, not jump
  past it (1.3.3: 6 of 32 conditions clicked, worst 0.41 of the
  amplitude); `wraps.py sim seamcuts` also needs at least one such cut.
- Seek scenarios, with core 1 timed (each frame a ring fill decodes takes
  `SIM_FILL_NS`, 1000 unless set; its loop outside `mlr_io_task`
  `SIM_LOOP_US`): `seekrace` (track 1 at 4x, a second cut 64 frames into
  the first one's prime: no underrun, the second lands), `seekrush`
  (tracks 2-6 recorded too, 4x/2x/3/2 both ways, changes on track 2 every
  15-60 ms, a take on track 6), `replayrush` (bursts of recalls one event a
  millisecond on six tracks, core 0 running on during core 1's fills: no
  underrun, no `mlr_io_task` call over 40 ms). `SIM_SEED` picks the seed.
- `revxfade`: a direction change asked for during a cut's crossfade, or
  right after a cut core 1 hasn't served yet, lands at the cut's place,
  not where the old place was (1x, 2x, 1/2x, 1.5x, each way; 1.3.3: all 16
  landed back at the old place). Then the direction flipped and flipped
  back before core 1 serves the first change: the track plays on in its
  first direction (1.3.3: the flip back was ignored). A cut asked for with
  a change pending lands in its column as the new direction plays it, and
  a cut that starts a stopped track followed by a change starts it, in
  the new direction (before: the cut landed in the next or previous
  column; the track never started).
- `odrush` (not in `test.py`): an overdub on track 1, six passes, while
  tracks 2-6 play (three at 4x) and get a cut, loop or direction change
  every 100-400 ms, with flash latency (`SIM_ERASE_US` 45000, `SIM_PROG_US`
  700). The in-place pass never overflows its page ring here.
- `odhdr`: six overdub commits on track 1 while tracks 2, 4 and 6 play at
  4x (3 and 5 at 1/2), with flash latency (45 ms an erase, 0.7 ms a page)
  and core 1 taking 1000 ns a decoded frame; no underrun from the commit
  to 0.3 s past the header. The header write's erase and 4 KB program done
  back to back (~56 ms) outlasted the 50 ms erase guard (1.3.3: four of
  the six commits ran a 4x ring dry); its pages now go one per
  `mlr_io_task()` call, the refills in between.
- `copyhdr`: track 1 copied to track 5, four times, while tracks 2 and 4
  play at 4x, cut as the copy's last audio page goes in, same flash
  latency and core 1 as `odhdr`: no underrun, the copy's header and audio
  as track 1's. The copy's header erase and 4 KB program done back to back
  ran a 4x ring dry (the first copy); they now go through the header
  write's steps.
- `python3 test.py` runs every scenario and also checks that, with the
  filter open, playback matches the input to within the ADPCM error.
- `python3 check.py [scenario]` runs one scenario on a test tone and prints
  levels and the match against the input.
- `python3 regress.py [ref]` builds the engine at a git ref (with that ref's
  `sim.c`, or this one if the ref has none) and from the working tree and
  checks every scenario is identical. Against a ref without the simulator
  hooks in `mlr.c` (1.3.0) the overdub scenarios differ: they wait for the
  engine's pass counter, which that build doesn't keep.

It doesn't model timing: core 1 never falls behind (except in `odstall`),
flash writes are instant, and there is no UI (`main.cpp`).

## Host card (`card/`)

`main.cpp` itself (the `MLRCard` grid keys, the record state machine, the
Direct flow) around the engine, with a stand-in `ComputerCard` (jacks,
knobs, switch as plain fields), a virtual 16x8 grid in place of
`monome_ws` (key events in, LED frames out) and the flash busy for 30 ms per
sector erase and 0.5 ms per page (core 0 sees the flush flags as on a
card). `make -C card`, then `card/card <scenario>` (exit 3 on a failure);
`test.py` runs it too.

- `odlanekey`: the card's lane test key for key (the rig's grid keys, the
  outputs measured in bands): a lane picked on an empty track, the lane
  switched during a take, then in Overdub mode a track armed with the other
  key moves to that side when the overdub starts and a tap on the unlit
  key during the overdub moves it back. `DUB=<q8>` sets the saved dub
  level: at 0 % each pass replaces the old audio, so only the overdubbed
  tone shows the lane (a test that measures the old audio's band then reads
  silence on both outputs whatever the pan). `PHASE=<s>` arms at another
  point in the loop.
- `odreplacekey`: Replace mode, Direct flow, on a track with audio that plays
  on Out 2: the other lane's arm key (col 0) overdubs it and moves it to
  Out 1 with the old audio kept; then the lane's own key replaces it; then,
  reversed, the other key is refused (four flickers, no take, the audio as
  it was, and its lane, header lane, pan and pending bits as they were), in
  Replace mode and in Overdub mode.

A take's header write spans several `mlr_io_task()` calls (its erase, then
a page a call); the flush flag is held up until the modelled flash is done,
so core 0 sees it as on a card (a Direct arm is dropped after its take only
while the flag is up).

## Monkey (`monkey`)

A seeded random test of the engine through its public API (`mlr.h`), the
way `main.cpp` drives it: takes (Direct and Switch flows), overdub, cuts,
loops, speed, reverse, pan, filter, volume, copy, clear, header rewrites,
sample-manager rescans, patterns, recalls, groups, scene save, reboot,
random input audio, random core-1 starvation and an optional flash latency
model (45 ms per sector erase, 0.7 ms per page). After every sample and op
it checks invariants: playheads, loops and ring indices in range, silence
when nothing plays, no flash write outside the track/scene area or over
unerased bytes, counters quiet unless core 1 was starved, and, whenever the
engine is idle, each track's header and its ADPCM codes and keyframes
against the model (`audio`), plus scene save + reboot bringing everything
back (`scene`).

```
python3 tools/sim/monkey.py --seeds 500 --steps 1500 --jobs 8
python3 tools/sim/monkey.py --asan --seeds 200 --jobs 8      # ASan + UBSan
python3 tools/sim/monkey.py --seeds 200 --keep-going          # every seed, failures grouped by kind
python3 tools/sim/monkey.py --replay tools/sim/runs/seed-1.ops [--shrink]
```

A failing seed leaves its ops in `tools/sim/runs/seed-<n>.ops`; `--shrink`
removes ops while the replay still fails the same way. `--ignore a,b` counts
failures of those kinds instead of stopping; `--lat 0|1` forces the latency
model. Debug aids: the `trace t n` op, `MONKEY_URDBG=1`, `MONKEY_ODDBG=N`.

The engine hooks it uses: `mlr_track_seek_pending()`,
`mlr_track_flash_pending()`, `mlr_get_reverse()`, and
`mlr_flash_verify_retries` / `mlr_flash_verify_failures`.
