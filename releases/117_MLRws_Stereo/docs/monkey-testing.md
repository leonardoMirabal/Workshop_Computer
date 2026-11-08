# Monkey testing

Two random ("monkey") tests look for the bugs that scripted tests miss:
odd orders of operations, bad timing, and states that only arise after
hundreds of gestures.

| Layer | Where | What it drives | Speed |
|---|---|---|---|
| 1. Engine monkey | `tools/sim/monkey.c`, `monkey.mk`, `monkey.py` | `mlr.c` on the host, through the public `mlr.h` API | about 9000 ops/s (fast build, 8 jobs) |
| 2. Hardware monkey | `tools/rig/monkey.py` | the real card, through the rig (virtual grid + perf commands) | real time |

Both are seeded. A seed and its log replay the same run.

## Layer 1: engine monkey (host)

### What it does

`monkey.c` builds `mlr.c` with `MLR_SIM` like `tools/sim/sim.c` does. The
flash is a RAM array of the card's size (2 MB, or 16 MB with `FLASH_MB=16`:
the same 7-slot layout as the firmware), and core 1's `mlr_io_task()` runs
between output samples, single-threaded and deterministic. A seeded generator
issues ops the way `main.cpp` does:

- record (Direct and Switch flows), stop, and overdub (with dub levels):
  mono takes from In 1 or In 2, and stereo takes (`rec` d = 2, only in the
  stereo input mode; the input mode is `set 7`). In 2 is In 1 delayed by 37
  samples and inverted, so the two channels differ. A stereo track's
  overdub takes In 1 into L and In 2 into R in the stereo input mode, the
  mono source into both in dual mono;
- cut, stop, group stop, resume, loops (by key, by sample, cleared);
- speed (steps, free, negative), reverse, gate, splice;
- volume, pan, pan CV, filter (steps, CV position, masks), master;
- channel layout change, copy, clear, header rewrite, sample-manager rescan;
- patterns, recalls, grid events through the pattern recorder;
- scene save, parameter reset, reboot (`mlr_init` on the same flash);
- power loss (`power a b`): at the a-th flash erase or program from then on
  (a = 0: at once), that one is left half done (an erase: some sectors
  erased, one partly, bytes or bits going to 1; a program: a prefix, one byte
  partly, sometimes random bits of the rest), the op unwinds and the card
  boots again from flash (`mlr_init`);
- random input audio: silence, sine, noise, full-scale square, DC, clicks;
- random core-1 starvation (`io` op) and random waits.

Core 1 runs at a seeded rate. When the latency model is on (`-l 1`, or chosen
by the seed), each erase and page program costs core 1 a time drawn from the
card chip's measured range (`sim_timing.h`: 4 KB 50-58 ms, page 0.45-0.8 ms),
and each ring refill or blank check its flash read time (150 and 60 ns per
byte; `MONKEY_READ_NS=300` makes the refill as slow as the second card run
saw it, with the background erase running).

With `MLR_ERASE_SUSPEND` 1 (the default build) the erase-suspend driver is
simulated (`sim_flash_sus.h`): a 4 / 32 / 64 KB erase takes 50-58 / 150-175 /
230-245 ms of chip time (plus 3-14 us per suspend) and runs in the slices
`mlr.c` asks for (with the latency model
off it ends after 1 to 3 slices). While it is in flight the block reads as
garbage, so anything that reads it shows up in the audio checks. Each slice
counts as a flash op for `power`: a cut there leaves the block half erased.

The playback ring counters start 16384 frames below the point where core 0
rebases them (`MLR_RING_BASE` in `monkey.mk`), so the rebase runs whenever a
track plays for half a second after a ring reset.

### Invariants

After every sample:

- `ring`: a track's PCM ring never holds more than its size.
- `zero-length`: no track plays with length 0.
- `playhead`: an active playhead is below the track length.
- `loop-bounds`: loop start < end <= length.
- `page-ring`: the record page ring indices stay in range.
- `output-range`, `output-nonzero`: the output stays in range, and is 0 when nothing plays.
- `od-sync`, `od-ring`: the overdub packer writes the frame under the playhead, and the old frame it mixes (both channels of a stereo track) is the one that is in flash.
- `od-skip`: every loop is a pass. Once a pass has begun, a session never goes back to Wait, and every wrap while Active ends a pass (`od_passes` grows).
- `counters`: underruns, record page drops, overdub starves and overflows do
  not grow unless core 1 was starved in the last 2 s. With the latency model
  on this holds too, except for underruns that are by design with plain
  erases (`--sus 0`): a playing track whose ring (15/16 of it) lasts less than
  a 58 ms erase + 12 ms at its speed (stereo past ~3x), a speed, cut, start,
  stop or loop change while a plain erase runs (until 150 ms after it), and a
  forced erase (held past 1 s). Those count as warnings. Also by design
  with plain erases: a stereo overdub pass can't keep up (4 KB erases clear
  70-80 KB/s less the page programs, the pass writes 96 KB/s), so its page
  ring overflows (or the urgent erases starve its playback ring first, one
  underrun) and the session commits; the playing rings may run dry while
  that session's backlog flushes. Also warnings.
  `MONKEY_ERDBG=1` logs every plain erase and every long core-1 call,
  `MONKEY_URDBG=1` every underrun.
- `verify`: no flash verify retries or failures.
- `sus-block`: a background erase in flight is inside the spare slot (no
  track reads it).

After every op:

- `filter-range`: filter states stay inside the 2^23 range `lpf_mul` assumes.
- `fill-pos`: a playing track's fill position stays inside the track.
- `volume`: volumes stay in range.
- `slot-map`: the six track slots and the spare are seven distinct slots.

On every flash write:

- `flash-oob`: no write outside the scene and slot area.
- `flash-overprogram`: no program over bytes that are not erased.
- `flash-sus`: no SDK erase or program while a background erase is in flight
  (the chip would refuse it), and no program through the driver.
- guard bytes over the firmware area and after the last slot stay intact.

When the engine is idle (no flush, copy, save, record or overdub pending):

- `ram-flash`: a track has content exactly when the header in its slot is valid and names it, with the same length.
- `slot-claims`: any other header naming a track has a lower sequence number than the one in the track's slot, and sits in the spare (waiting for its erase).
- `spare`: when the engine says the spare is ready, all of it reads erased (the failure names the bytes that don't).
- `take-length`, `take-channels`: the length equals the number of frames the model recorded, and the header and RAM channels the take's.
- `audio`: the samples in flash equal the model, each channel of a stereo track on its own (input rounded to 12 bits, plus each overdub pass: `sat(old * dub >> 8 + in << 4)`).
- `hang`: the engine gets idle within 60 s of simulated time.
- `scene`: after save + reboot, every saved track field, global, pattern and recall comes back the same.
- `rec-during-copy`: `mlr_start_record` must refuse while a copy runs.

After a power loss (the monkey's own reading of the headers, not `mlr.c`'s):

- `power-map`: seven distinct slots; each track with audio is in the slot
  whose valid header names it with the highest sequence number.
- `power-content`: a track has content exactly when some valid header names it.
- `power-audio`: each track holds one of the states it may hold: what it held
  at the last idle check, or what an op since then was writing, complete (a
  take, a copy, an overdub pass). A clear or an in-place header rewrite may
  leave it empty. An overdub lands pass by pass into the spare, so the track
  must hold the audio before the session or after one of its passes (each
  pass that ends or commits adds the model's state as a candidate; up to 24
  per track, the oldest after the first dropped). The audio found becomes
  the model.
- `power-claims`: as `slot-claims`, right after the boot.
- `power-spare`: the spare gets erased (within 120 s) and then reads erased.

A sanitizer build (`--asan`, ASan + UBSan) also aborts on memory errors and on
any undefined behaviour.

### How to run

From `releases/117_MLRws_Stereo/`:

```
python3 tools/sim/monkey.py --seeds 200 --steps 1500            # stops at the first failure
python3 tools/sim/monkey.py --seeds 200 --keep-going            # every seed, failures grouped by kind
python3 tools/sim/monkey.py --seeds 500 --jobs 8
python3 tools/sim/monkey.py --asan --seeds 200 --jobs 8
```

- `--ignore a,b` counts failures of those kinds instead of stopping on them
  (useful for kinds that don't cascade, while a fix is under way).
- `--lat 0|1` forces the flash latency model off or on.
- `--flash-mb 16` runs the 16 MB card layout (`monkey16`; ops files go to
  `tools/sim/runs16/`). The default is 2 MB.
- `--sus 0` builds `mlr.c` with `MLR_ERASE_SUSPEND=0` (plain 4 KB erases,
  binaries `monkey_plain` / `monkey16_plain`, ops files in
  `tools/sim/runs_plain/` / `runs16_plain/`). The default is 1.

The result line counts power losses (`power=`) and how many cut a flash
write or erase (`torn=`); `monkey.py` sums them.

The script builds the binaries with `make -f monkey.mk`. A failing seed leaves
its ops in `tools/sim/runs/seed-<n>.ops`. The script prints the FAIL line, the
last 50 ops, a state dump and the replay command.

### Replay and shrink

```
python3 tools/sim/monkey.py --replay tools/sim/runs/seed-1.ops
python3 tools/sim/monkey.py --replay tools/sim/runs/seed-1.ops --shrink   # writes seed-1.min.ops
tools/sim/monkey -r tools/sim/runs/seed-1.min.ops                         # the binary directly
```

Use the same `--ignore` and `--asan` options as the run that failed.
`--shrink` (also allowed on a seed run) removes ops while the replay still fails
with the same kind. For example, seed 1 shrinks from 729 ops to 11.

The ops file is plain text, one op per line (`name a b c d`), so you can edit
it by hand. Debug aids:

- `trace t n` (an op) prints per-sample state.
- `MONKEY_URDBG=1` logs underruns.
- `MONKEY_ODDBG=N` logs the overdub packer.

### Engine bugs it found (fixed)

The first runs found these in `mlr.c`. Each fix is its own commit; the
generator used to steer around them (`--avoid`), which is gone now.

| Kind seen | Bug | Fix |
|---|---|---|
| zero-length, ram-flash | A take stopped before any sample was stored played with length 0 and an invalid header; a cut then worked out `length - 1` = UINT_MAX. | `mlr_stop_record`: nothing to write, the track stays empty and the old header is erased. |
| playhead, ring | `mlr_start_record`, `mlr_clear_track`, `copy_prepare_destination_ram`, `write_track_header` and `mlr_rescan_track` reset the ring but left a cut/loop in flight, which then landed on the new audio. | `drop_pending_seek()` at each of them. |
| audio, take-length | `mlr_start_record` reset the page ring while the previous take was still flushing (the Switch record start in `main.cpp` didn't check `mlr_flushing`). | `mlr_start_record` refuses while flushing; `main.cpp` waits. |
| rec-during-copy | `mlr_start_record` didn't refuse during a copy. | It refuses while copying. |
| zero-length | Clearing a copy source mid-copy gave the target a 0-sample header. | The copy takes the source header when it begins. |
| ram-flash, scene | One `clear_pending` slot: two quick clears lost the first header erase. | One pending erase per track. |
| zero-length | Clearing a take before its header was written started it with length 0. | `write_track_header` skips a cleared track. |
| hang | (slot layout) A copy waited for the spare, whose eraser waited for a header rewrite or scene save, which waited for the copy. | The eraser runs while a copy waits for the spare. |
| od-ring | At 2x/4x a wrap without a crossfade (integer fast step) snapped the playhead to the loop start; with a length that isn't a multiple of the step, the ring was a frame ahead. | The playhead lands where the single steps would. |
| playhead | After a seek preview the handoff playhead could equal `wrap_end` (`mlr_get_column` 16). | The handoff playhead wraps to the window start. |
| od-ring, audio | The wrap crossfade's `seek_handoff_r` assumed the wrap was exactly `source_span` ahead; at 2x/4x it can be one less, so each wrap skewed the ring by a sample and each overdub pass shifted the loop. | The handoff uses the actual distance. |
| scene | `scene_serialize` saved the old direction while a reverse change was pending. | It saves `mlr_get_reverse()`. |
| counters | A cut on the overdub track during its commit flush waits for the flush, but the refill kept picking that track (its ring draining, nothing to fill) and starved a just-cut 4x track, whose low ring then held the flush's erase: the cut track ran dry. | The refill and the erase hold-off skip a track whose cut is still pending. |
| take-channels | (stereo) Clearing a track while a stereo take ran on it set it back to mono, so the take landed with a mono header over stereo audio. | The take lands with its own channel count; a clear keeps it while the take runs. |
| fill-pos | `fill_seam_pos` only handled seams inside the loop window; outside it with CV rotation the fill read past the recording. | Seams between the fill and the window count too. |
| filter-range, UBSan | Near the open end of the filter CV range the ladder states grew past 2^23 and `s * gl` overflowed (a click). | Overflow guard: a guarded ladder past 2^20, states held inside 2^23, exact pan multiply; bit for bit the same wherever nothing overflowed. |
| UBSan (shift-base) | Left shifts of negative values (`mlr_od_input << 4`, `sample << 4`). | `* 16`. |

Engine hooks the monkey uses instead of poking internals:
`mlr_track_seek_pending()`, `mlr_track_flash_pending()`, `mlr_get_reverse()`,
and `mlr_flash_verify_retries` / `mlr_flash_verify_failures` (declared in
`mlr.h` for every build).

## Layer 2: hardware monkey (rig)

### What it does

`tools/rig/monkey.py` drives a perf build through `rig.py`. It sends weighted
random grid gestures, mixed with rig perf commands:

- cuts and held cuts;
- two-key loops;
- fast flurries on one row;
- Direct-flow takes with cuts on other rows while recording;
- arm holds, overdub and flow toggles, page switches;
- mixer, filter (hold reverse + mixer key), balance, reverse, speed;
- play toggles and long presses (gate), play-key groups;
- patterns, recalls, master volume, DELETE combos, monitor;
- rig `PLAY` / `STOP` / `LOOP` / `PAN` / `LPF` / `OVERDUB` / `TOUCH` / `REC_START` + `REC_STOP`.

The DELETE 5 s reset happens at most about once every 20 minutes. The monkey
never sends the bootloader command.

It reads `counters()` every 2 s (`--poll`). The rig resets the counters at the
start.

With audio on, it plays a 1 kHz sine (or `--signal noise`) from M6 output
index 2 into card In 2. It records card Out 2 on M6 input index 4, at 48 kHz.
Each second it logs the level and looks for clicks:

1. Notch the strongest tones: up to 4 spectral peaks within 30 dB of the
   strongest (the test tone at each speed the tracks play it).
2. Flag 1 ms windows whose residual RMS is more than 8x the median of the
   second's non-silent windows (above -60 dB).
3. A run of flagged windows up to 3 ms long is a click. A longer one is a
   content change (a track starting after silence, a pitch the notches
   don't cover), logged as `changes`, not warned about.
4. A click from 30 ms before to 150 ms after a key or rig command is
   expected (the cut, fade, speed or volume change it makes is heard) and
   only logged. A click with no key or command near warns, and its second
   of audio is saved to the run directory as `click-<t>.npy` (48 kHz
   float32) for a look.
5. Before it warns, a click with no key near is sorted: a `cluster` (another
   flagged run within 8 ms: part of a longer event, such as tones beating
   against the mixer's soft clip), `smooth` (its 8-15 kHz level over the
   30 ms around it stays under 6: a fade, crossfade or level change, no
   edge) or `pattern` (a pattern plays: its pattern key lit 15 steady in
   the rig's LED mirror; its replayed cuts are keys nobody pressed). These
   are counted, not warned about. A warning says when the click keeps time
   with two before it (within 4 ms): a loop wrapping with a click.

The card run 6 detector (one notch, the median over silence too) warned 22
times, nearly all on content changes. Card run 7 warned 170 times (1438
clicks with no key near). Looked at one by one, most were sharp
single-frame steps keeping time with a loop: every reverse loop wrap
skipped a frame, fractional-speed wraps handed over with the accumulator
of the wrong frame, and cuts at 2x / 4x / 1/2x crossfaded into a 1x
preview (all three fixed in mlr.c; tools/sim/wraps.py checks them). The
rest were fragments of longer events (315), smooth changes (15) and, by a
model of the pattern keys from the taps (run 7 logged no LEDs), clicks
during pattern playback (359). The summary line counts isolated clicks
(and how many keep time), clicks at a key or command, clicks during
pattern playback, smooth changes, cluster parts and content changes. It also warns
after 3 s of silence. Audio findings are warnings, not failures, because
playback content depends on what was recorded.

### What counts as a failure

- No counters reply for more than 3 s (the card is hung or USB is gone).
- `overruns` or `audio_overruns` above 0.
- `flash_verify_failures` above 0.
- `rec_page_drops` or `od_overflows` grew since the last poll.
- Any `underruns_t*` grew since the last poll.
- A cut waited silent for core 1 longer than `SEEK_WAIT_MAX_MS` (20 ms;
  perf builds since s12, 0xE9). A cut whose old audio would run dry before
  core 1 hands it over fades out (2.5 ms) and waits silent, then the new
  place fades in: a declicked gap, counted apart from the underruns
  (`seek_waits` in the log) and allowed while short. The sim's scenarios
  hold it to the same limit.

Growth of `flash_verify_retries` is a warning.

On a failure it prints the last 50 actions and exits with status 1. An
underrun failure first logs `underrun_context`: the card's 0xED reply (the
first underrun's time, what core 1 and the overdub were doing at each one)
and the per-track underruns with a seek pending (0xE9). Since s14 0xE9 also
counts `seek_yields`: the times core 1 left a pending cut waiting because a
playing ring was due a refill first (or the call had primed its six cuts).
Underruns with core 1 in "seek" but none with a seek pending mean the
rings of the other tracks ran dry while core 1 primed cuts (the fifth card
run: one 118 ms mlr_io_task call).
Since s15 a record page drop (or an overdub overflow) logs
`record_drop_context` the same way: 0xED words 10-21 add the first drop's
time, what core 1 was doing at each, the erase in flight at the first one
(length, slices run, us since it started, core 1's measured time between
slices, the 4 KB erase time) and the deadline slices run. After a pass
overflows the card flushes the session (the rest of the pass from the old
audio) and pauses the grid's tick meanwhile, so rig commands wait: the
card test waits for the flush before its next command.

### How to run

From `releases/117_MLRws_Stereo/`, with a perf build on the card and the grid
emulation port free:

```
python3 tools/rig/monkey.py --minutes 30                  # random seed, audio on
python3 tools/rig/monkey.py --minutes 30 --seed 7 --no-audio
python3 tools/rig/monkey.py --replay tools/rig/runs/<dir>/actions.jsonl
python3 tools/rig/monkey.py --dry-run --minutes 5         # no hardware: fake card and audio
python3 tools/rig/monkey.py --dry-run --dry-fail hang     # check the failure path
```

Audio needs `numpy` and `sounddevice`, plus the M6.

Each run writes `tools/rig/runs/<time>-s<seed>/actions.jsonl`. Each line has
`t` (seconds from the start), `seed` and `kind`:

- `gesture`: the gesture name and its parameters;
- `key`: x, y, down;
- `cmd`: op, track, arg;
- `counters`;
- `audio`: level_db;
- `warn`;
- `fail`.

`--replay` sends the `key` and `cmd` lines again with the same timing. The
card does not see the same audio input, and core timing differs, so a replay
reproduces the gestures, not always the failure.

The module is importable (`import monkey`; `Monkey`, `FakeCard`,
`AudioCheck`), so other rig scripts can reuse the gestures.
