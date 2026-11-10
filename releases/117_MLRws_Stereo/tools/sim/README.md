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
  with cuts and loops: no record page may drop), `stereoodstress` (a 2 s
  loop overdubbed 10 passes, three tracks at 4x and two at 1/2, cuts every
  100-400 ms, scene saves asked for; prints the page ring's peak, the least
  ring time and the pages programmed in the erase's suspends; `SIM_SPEEDS`
  sets tracks 2-6, `SIM_NO_PDS=1` is a chip that refuses a program in a
  suspend), `startguard` (a 4x start in the call that erases a header
  sector: the erase guard counts it) and `seekrace` (a cut that comes in while core 1
  hands the one before it over), with core 1's flash reads and loop time
  modelled.
  Afterwards it checks track 1's audio in flash against what it should hold
  (the input at 12 bits, plus the overdub passes) and prints underruns,
  page drops and the overdub counters; exit status 3 if anything is off.
- `python3 test.py` runs every scenario and also checks that, with the
  filter open, playback matches the input to within 12-bit quantization
  (`python3 test.py 16`, or `FLASH_MB=16`: on the 16 MB layout).
- `python3 wraps.py [sim]` (test.py runs it too): the `wraps` scenario loops
  a 1 kHz tone at every speed, both directions, then cuts it every 2500
  frames; no wrap or cut may leave a sharp edge in the output (a skipped
  frame, a pitch jump), only the 128-frame crossfades. `wrapslate`: the
  same with the wrap previews late. `wrapsfade`: no wrap preview at all, so
  every wrap fades out to the seam and back in, whatever core 1's timing
  (two more speeds, 1.2 s each). `seamcuts`: short loops cut just before
  their seam, core 1 slow to come back, so the old place crosses its seam
  inside some of the cuts' crossfades (it fades out to the seam there).
- `revxfade` (sim scenario, run by test.py): a direction change asked for
  during a cut's crossfade, or right after a cut core 1 hasn't served yet,
  lands at the cut's place, not where the old place was. Also: a flip and
  a flip back before core 1 serves the first (the first direction stays),
  a cut with a change pending (lands in its column as the new direction
  plays it) and a cut that starts a stopped track followed by a change
  (the track starts, in the new direction).
- `stereohdr` (sim scenario, run by test.py): header rewrites in place
  while five stereo tracks play at 4x (2x with plain erases), each just
  cut, slow page programs and refills: the header's pages go one per
  `mlr_io_task` call once the rings hold 20 ms; no underrun.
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

## Host card (`card/`)

`main.cpp` itself (the `MLRCard` grid keys, the record state machine, the
Direct flow, Pulse In 2, the take plans from the jacks and the input mode,
the monitor, overdub arming, and the perf build's rig commands with
`rec_state`) around the engine, on the 16 MB layout at 32 kHz. A stand-in
`ComputerCard` (jacks, knobs, switch, pulses as plain fields), a virtual
16x8 grid in place of `monome_ws` (key events in, LED frames out, rig
replies kept), and the rig's USB messages (E2 commands, E0 counters) called
as core 1 would. main.cpp builds as in the perf firmware
(`MLR_PERF_PROFILING`); mlr.c as here (`MLR_SIM`, background erase). Core 1
is blocked for each erase and page program as long as the card's chip takes
(`sim_timing.h`, the spare's erase in slices through `sim_flash_sus.h`) and
330 ns per byte it reads (`SIM_READ_NS`), with 50 us of loop per pass.
`make -C card`, then `card/card <scenario>` (exit 3 on a failure);
`test.py 16` runs them all.

- `takes_rig`: the card test's flash stage (REC_START, a 6.2 s take,
  REC_STOP, `rec_state` polled until two polls say ready, STOP, the next
  REC_START), 6 tracks, two rounds, the slots holding old audio. `JACKS=in2`
  (mono takes), `both` or `none` (stereo takes). No REC_START refused
  (`rec_busy`), all 12 started, no page dropped, each wait from REC_STOP to
  the next take ready at most 0.7 s (mono) / 3.0 s (stereo).
- `pulse2_during_erase`: Pulse In 2 goes high while the spare's erase block is in
  flight (`mlr_take_soon`, not `mlr_take_ready`): the take starts once it
  may (at most 0.4 s), the falling edge stops it; high during the re-arm
  delay it starts after it; a gate let go in the delay starts nothing.
- `grid_direct_takes`: Direct flow by grid keys: an empty row listens and starts
  on the input level, its key stops it, a tap on another row stops the take
  and arms that one (lane to lane), a row with audio records on the tap.
  Stereo mode with both jacks (In 1 plays on Out 1, In 2 on Out 2), In 2
  only (mono take from In 2, centred), dual mono (col 0 = In 1 on Out 1,
  col 1 = In 2 on Out 2).
- `odlanekey`: dual mono, the Mono card's lane test key for key (a lane
  picked on an empty track, switched during a take; in Overdub mode a track
  armed with the other key moves to that side when the overdub starts, a tap
  on the unlit key during the overdub moves it back; a pan set after the pick
  wins). `DUB=<q8>` the saved dub level (0: only the overdubbed tone shows
  the lane).
- `odreplacekey`: dual mono, Replace mode, Direct flow, on a track with
  audio that plays on Out 2: the other lane's arm key (col 0) overdubs it
  and moves it to Out 1 with the old audio kept; then the lane's own key
  replaces it; then, reversed, the other key is refused (four flickers, no
  take, the audio as it was).
- `defaults_cmd`: the rig's DEFAULTS refused while a take runs or a track
  is armed, then monitor, speeds, directions, volumes, pans, filters, loops,
  gates, groups, record mode, dub level, flow, CV and splice overrides and
  pattern recording back to the documented state; the audio stays.

A take's header write ends inside one `mlr_io_task()` call; the flush flag
is held up until the modelled flash op is done, so core 0 sees it as on a
card (a Direct arm is dropped after its take only while the flag is up).
