# MLRws host simulator

Builds the track engine (`mlr.c`) on a computer, with the flash chip as a RAM
array and core 1's `mlr_io_task()` run between output samples. It is
single-threaded and deterministic, so two versions of the engine can be
compared sample by sample without a card.

- `make` builds `sim` (32 kHz; `make RATE=24000` for 24 kHz) with the 2 MB
  card layout; `make FLASH_MB=16` builds `sim16` with the 16 MB one.
- `sim <scenario> <in.raw> <out.raw>` records `in.raw` (int16 mono) onto
  track 1, then plays it back and writes the DAC values (int16 L/R).
  Scenarios: `play`, `open` (filter open), `revopen` (filter open, reverse
  from the start), `cuts`, `speed`, `reverse`, `overdub` (two passes, then
  the finishing pass), `odjunction` (record stop mid-pass, then a cut that
  commits early), `odstall` (core 1 stops mid-pass: the page ring overflows
  and the pass commits early; `SIM_STALL=<samples>` moves the stall),
  and more (sim.c): `seekrush` / `stereoseekrush` (rapid cuts, loops and
  direction changes on one track while the others play at 4x, 3/2 and 2x
  and another records), `replayrush` / `stereoreplayrush` (a pattern
  replaying recalls: a cut every few ms on every track; core 0 runs on
  while core 1 reads a fill or a cut's prime, and no `mlr_io_task` call may
  take longer than 40 ms), `odrush` / `stereoodrush` (an overdub, six
  passes, while the other tracks play at the card's sixth run's speeds
  with cuts and loops: no record page may drop) and `seekrace` (a cut that comes in while core 1
  hands the one before it over), with core 1's flash reads and loop time
  modelled.
  Afterwards it checks track 1's audio in flash against what it should hold
  (the input at 12 bits, plus the overdub passes) and prints underruns,
  page drops and the overdub counters; exit status 3 if anything is off.
- `python3 test.py` runs every scenario and also checks that, with the
  filter open, playback matches the input to within 12-bit quantization
  (`python3 test.py 16`, or `FLASH_MB=16`: on the 16 MB layout).
- `python3 check.py [scenario]` runs one scenario on a test tone and prints
  levels and the match against the input.
- `python3 regress.py [ref]` builds the engine at a git ref (with that ref's
  `sim.c`) and from the working tree and checks every scenario is identical.

The engine renders playback in blocks of 16 frames (`render_block`), so
against a per-sample engine (refs before step 4) a change that waits for
core 1 (a cut, a reverse) lands up to 15 samples later: `revopen`, `cuts`
and `reverse` then match the old output delayed by 15 frames, except the
~140-frame crossfade at each such change; `speed` differs by 3 LSB in the
wrap crossfade (core 1 renders the wrap preview with the accumulator it
sees, which is now a block boundary).

It doesn't model timing: core 1 never falls behind (except in `odstall`),
flash writes are instant, and there is no UI (`main.cpp`).
