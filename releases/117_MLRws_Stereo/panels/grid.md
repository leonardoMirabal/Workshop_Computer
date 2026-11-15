# Grid mode

This is the main MLRws performance interface: six tracks of looping audio, all driven from a monome or DIY grid / midigrid.

Everything here works the same whether the grid is plugged straight into the Computer (USB host) or reaches it through a norns running gridproxy (USB device). The README covers setting up each one.

## Hardware in and out

In grid mode the interface on the Computer itself is intentionally minimal. Tracks are stored as 12-bit PCM at 32 kHz, mono or stereo (see [Input mode](#input-mode-stereo-or-dual-mono)). A mono track can be [panned](#pan) anywhere between **Audio Out 1** and **Audio Out 2**, a stereo track has a [balance](#balance-stereo-mode) instead, and every track runs through its own [low-pass filter](#filter). **Knob X** is the input gain and the [monitor](#input-monitor) level. **Knob Main** is the master output volume, the [filter](#filter) knob while you hold a reverse key, and the track's level while you hold its [balance](#balance-stereo-mode) key.

**Audio In 1 / Audio In 2** are the record sources. What a recording takes from them depends on the [input mode](#input-mode-stereo-or-dual-mono): in **stereo** mode (the default) Audio In 1 to the left and Audio In 2 to the right of a stereo track, in **dual mono** mode the input picked with the arm keys (see [Record arm and output](#record-arm-and-output)).

**CV In 1 / CV In 2** modulate pan and the filter cutoff (or rotation) of chosen tracks (see [CV inputs](#cv-inputs) below).

**Pulse In 1 / Pulse In 2** act as transport-style triggers (see [Pulse inputs](#pulse-inputs) below).

**CV and pulse outputs are driven by output-enabled cut/gate activity** (manual taps on the CUT page, pattern playback that replays cut press/release timing, and recall playback that replays cuts):

- **CV Out 1**: chromatic note (sample-and-hold). Output-enabled CUT keys map to pitch chromatically left-to-right, with adjacent rows tuned like guitar strings: mostly perfect fourths, with a major-third break between track rows 3 and 2. On 16-row grids the bottom half repeats the same pitch map as the top half. **Knob X** adds a continuous ±24-semitone (~±2 V) offset on top of the held note.
- **CV Out 2**: ASR envelope that attacks from its current value to roughly +5 V when an output-enabled CUT key is pressed, sustains while the key/gate is held, and releases back toward the resting −1 V floor when the gate drops. **Knob Y** sets the release time when the gate releases (10 ms at fully left, ~3 s at fully right). Hold the front-panel switch Down with no track armed or recording, then move **Knob Y** to set attack time (instant to ~1 s).
- **Pulse Out 1**: 20 ms trigger fired by output-enabled CUT-page track-row keys, including taps on empty track rows
- **Pulse Out 2**: gate. High while any output-enabled CUT-page track-row key is held, including held keys on empty track rows, or while an output-enabled gate-mode track is playing

While the [clock](#clock) outputs are on, Pulse Out 1 and Pulse Out 2 carry the clock and the reset instead. With the clock source on auto (the default) and a cable in Pulse In 1, Pulse In 1 and Pulse In 2 are the clock and reset inputs.

For populated tracks, CV1 pitch updates, CV2 envelope gates, Pulse Out 1 triggers, and Pulse Out 2 gates are disabled by default and can be enabled per track with the sample-manager web app's **CV output** toggle. Empty tracks always drive CV/pulse outputs so they can be used as pitch/envelope/gate rows before audio is loaded.


## Input mode: stereo or dual mono

MLRws has two input modes. The mode is saved with your other settings, and **stereo** is the default.

- **Stereo**: one arm key per track (col 0). On 16-wide grids col 1 is the track's [balance](#balance-stereo-mode) key. A recording makes a stereo track: Audio In 1 is its left channel and Audio In 2 its right, and it plays them on Audio Out 1 and Audio Out 2 (balance centred). With only one input plugged when you arm the track, the recording is mono from that input instead, at the centre. A stereo track holds half as much time as a mono one. To record mono with both inputs plugged, turn on [mono takes](#takes-mono-or-stereo-stereo-mode) (bottom row, col 10).
- **Dual mono**: each recording is mono from one input, picked with the arm keys: on 16-wide grids col 0 records Audio In 1 and col 1 records Audio In 2 (both keys: the two summed, A+B). [Pan](#pan) works as in earlier versions, with pan mode on both arm keys.

**Changing the mode**: hold the switch **Down** while the Computer powers up. The mode swaps and is saved, so later power-ups keep it. Power up with the switch in the middle to keep the saved mode.

At every power-up (grid and gridless modes) the six card LEDs show the mode for about a second: **all six lit = stereo**, **left and right columns flashing in turn = dual mono**. The switch you held Down does nothing until you let it go: it doesn't record, arm or set the CV2 attack. Tracks you already recorded keep playing as they are in either mode.

## CV inputs

Both CV inputs act on the **last-touched track** (the last track row you pressed on the CUT or REC page) unless you choose otherwise. In the [sample-manager web app](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/sample-manager.md) you can tick any set of tracks for each input instead, to modulate several tracks at once.

- **CV In 1**: *pan offset* (balance offset in stereo mode). Shifts the target tracks' pan away from where you set it on the grid: 5 V covers the full width (12 pan steps), so 0 to +5 V sweeps a hard-left track all the way right and −5 to 0 V sweeps a hard-right track all the way left. It's clamped at the edges.
- **CV In 2**: *filter cutoff* (the default) or *rotation*, chosen in the web app:
  - **Filter cutoff**: 0 V (or below) is the darkest setting and +5 V is fully open, continuously and with no glide. While CV In 2 is plugged in, the [filter keys](#filter) are ignored on its target tracks.
  - **Rotation**: turns the target tracks' whole recording. The playhead still wraps to the first column (or the loop start), but "the start" of the audio moves by a share of the track length, so a loop scrubs through the material. 0 V is normal and +5 V turns it by the **range** set in the web app (100% is almost a full turn). New rotations land at the next wrap or cut.

When a track stops being a target, or you unplug the cable, the track keeps the last value the CV gave it. Hold DELETE for 5 seconds (see [Delete](#delete)) to put them all back. CV moves are live only: they aren't recorded into patterns or saved.

## Pulse inputs

Both pulse-in jacks act as transport-style triggers in grid mode:

- **Pulse In 1**: *loop reset*. A rising edge resets the playhead of every track that is currently playing **and** has an active CUT-page loop, jumping each one to the loop's start column. The loop remains active; only the playhead jumps. Tracks without an active loop, and stopped tracks, are unaffected. (Matches gridless mode, where Pulse In 1 is also the reset trigger.)
- **Pulse In 2**: *gated record*. While a track is armed via the REC page, holding Pulse In 2 high records into that track for as long as the gate is high. Recording starts on the rising edge and stops on the falling edge. The usual record gates still apply (a track must be armed, recording must not already be in progress, and the per-recording sample limit must not have been reached). While pulse-gated recording is active, the front-panel switch will not interrupt it. Recording automatically stops if the time limit is reached.

Pulse Out 1 and Pulse Out 2 follow output-enabled cut/gate activity as described in [Hardware in / out](#hardware-in-and-out) above.

## Track layout

Central to the grid layout on both pages is that the middle six rows of the grid are organized into horizontal tracks, one row per track for tracks 1–6 (top to bottom). The top row is reserved for navigation/patterns/recalls and the bottom row holds the master-volume gradient bar and the [settings keys](#settings-keys-bottom-row).

![Track layout](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/tracks.jpg)

## The top and bottom keys

The keys at each of the four grid edges have common functionality no matter which page you are on in MLRws.

![Row 0 chrome](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/chrome.jpg)

The top row has the original MLRws layout. On 16-wide grids: col 0 REC page, col 1 CUT page, cols 4–7 Pattern 1–4, cols 9–12 Recall 1–4, col 15 DELETE (col 14 in 1.2.1). Cols 2, 3, 8, 13 and 14 are dark and do nothing. On 8x8 grids: col 0 REC, col 1 CUT, cols 3–6 Pattern 1–4, col 7 DELETE, and col 2 is dark. Every setting added since then sits on the bottom row, to the right of the volume keys (see [Settings keys](#settings-keys-bottom-row)).

### Settings keys (bottom row)

The settings keys sit at the right end of the bottom row, on both pages:

| Key | 16-wide | 8x8 | Lit | Dim |
|---|---|---|---|---|
| [Clock](#clock) | col 15 | col 7 | outputs on (flashes on the beat) | outputs off |
| [Sync](#sync) | col 14 | col 6 | sync on (flashes on the beat) | sync off |
| [Monitor](#input-monitor) | col 13 | col 5 | monitor on | monitor off |
| [Record mode](#record-mode) | col 12 | none | Overdub | Replace |
| [Record flow](#record-flow) | col 11 | col 4 | Direct | Switch |
| [Takes](#takes-mono-or-stereo-stereo-mode) | col 10 | none | mono | stereo |

The rest of the row is the [main volume](#grid-based-main-volume-control): cols 0–9 on 16-wide grids, cols 0–3 on 8x8. The takes key is dark and does nothing in dual mono mode.

- **Tap** a settings key (release it within half a second) to toggle the setting. The new value then stands on the grid for 3 seconds, for example `ON`.
- **Hold** a settings key to see the setting's name and value, written across the track rows. The text never scrolls: the name and the value take turns, a second each, for example `SYNC` then `ON`. A longer hold only shows it; nothing changes. Holding the clock key shows the tempo instead (see [Clock](#clock)).
- The words are short so they fit: `CLK` (or `EXT` while following Pulse In 1) `ON` / `OFF`, `SRC AUTO` / `INT`, `SYNC ON` / `OFF`, `MON ON` / `OFF`, `REC DUB` / `REPL`, `FLOW DIR` / `SW`, `TAKE MONO` / `ST`, and `DIV /1`, `/2` or `/4`. On 8x8 a word longer than two letters comes in two-letter pieces (`SY`, `NC`).


### Page selection

The two grid keys at the top left of the grid control which page is selected between page 1: [CUT](#cut-page-playhead-cutting-and-loop-a-section) and page 2: [REC](#rec-page-input-pan-mixer-reverse-filter-and-speed).

### Record flow

The record flow key (bottom row, col 11; col 4 on 8x8) chooses how recording works. **Lit = Direct flow** (the default): a tap on a track's arm key records, as on mlr/mlre for norns. **Dim = Switch flow**: arm a track, then move the switch to record (as in earlier versions). See [Recording](#recording). Tap it to toggle; hold it to see the setting (see [Settings keys](#settings-keys-bottom-row)). The setting works on both pages, is saved with your other settings, and patterns and recalls never change it.

### Record mode

The record mode key (bottom row, col 12, **16-wide grids only**) chooses what a recording does to a track that already has audio. **Dim = Replace**: the new recording replaces it (as in earlier versions), except in dual mono mode when you arm a mono track with the arm key of the other output (the side it doesn't play on): that recording is an overdub that moves the track to that side, as in Overdub mode. **Lit = Overdub**: the input is layered onto the track while it plays. See [Overdub](#overdub). A tap toggles it, on either page. It's saved with your other settings, and patterns, recalls and the 5-second DELETE reset never change it. On 8x8 grids there's no key for it and recording always replaces.

### Takes: mono or stereo (stereo mode)

The takes key (bottom row, col 10, **16-wide grids, stereo mode only**) chooses what a new recording makes when both inputs are plugged (or neither). **Dim = stereo** (the default): Audio In 1 is the left channel, Audio In 2 the right. **Lit = mono**: Audio In 1 and Audio In 2 are summed into one channel, which plays at the centre on both outputs (pan and balance are ignored, like A+B in dual mono mode) and holds twice as long as a stereo recording. With exactly one input plugged a recording is mono from that input either way. A tap toggles it, on either page; it also changes the recording of a track that's armed and waiting. A recording in progress, and overdubs (which keep the track's format), don't change. It's saved with your other settings, and patterns, recalls and the 5-second DELETE reset never change it. [Gridless mode](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/gridless.md) follows it too. In dual mono mode the key is dark and does nothing.

### Pattern looper

Patterns are **timed motion recorders**. They capture every grid-based event you
generate (cuts, loops, speed changes, reverse toggles, volume, pan and filter
changes, master moves, even other patterns/recalls firing) and play them back in a
free-running loop.

CUT-page key releases are recorded too, so output-enabled pattern playback
recreates both the Pulse Out 2 gate length and the CV2 ASR envelope sustain.
On 16-row grids, the bottom-half keyboard layer is recorded into patterns as
CV/pulse gestures as well, without affecting audio track playback.
Overlapping keys are treated monophonically per row/layer: a newer press
replaces the previous held key without dropping the gate.

You interact with patterns using the group of 4 dim LEDs to the right of page selection in the top row. A dim pattern slot indicates an empty one. press an empty pattern slot to arm the looper. Your next grid gesture starts the recording and recording continues until you press the recording pattern button again, at which point loop playback starts immediately.

Once recorded, pattern playback can be toggled on/off in the patter looper area of the grid. To record a fresh pattern over an existing one, first clear the old one by holding the DELETE key and then touching the pattern you want to overwrite, which will clear it.

Multiple patterns can play simultaneously. Each pattern's loop length is
determined by the time between record-start and record-stop, so you can
layer different-length loops.

### Recall

Recalls are **instant snapshots** of every track's state (current cut
position, loop region, speed, reverse, volume, pan, filter, gate flags). They have no
timing: pressing a recall instantly places all tracks into the snapshot
state.

Recall are controlled by using the second group of 4 dim LEDs to the right of the pattern looper in the top row. Touch an empty recall slot to capture the current configuration as a recall. Recall a captured recall from any other grid state by touching the corresponding recall key. Note that when you are in a grid state that does not correspond to any recorded recall and you switch to a recall with the recall keys, pressing the same recall key will switch you back to your previous state without having to capture that state- so you can easily have momentary switches to recalls without losing progress.

Recalls are themselves recorded into patterns, so you can build a pattern
that triggers different recalls at different times.

Overwriting a recall requires that you clear the old one by holding the delete key then pressing the recall key that you want to clear.

### Delete

The delete key is used to clear data from various places in MLRws. Hold it down and then press a pattern or recall to clear it. Hold it down and press the record-arm button for any track with audio on it and that audio will be cleared.

Hold the delete key by itself for 5 seconds to reset the current REC page parameters to defaults. The delete key flashes three times quickly to confirm. This resets current speed, reverse, loop, mixer level, gate mode, track groups, and active recall state, puts every track's pan back hard to its output side (to the centre in stereo mode), sets every filter back to open, and clears held CV pan offsets and rotations, then saves those defaults to flash. Currently playing patterns are stopped so they do not immediately re-apply old automation. It does **not** reset master volume, or delete audio, patterns, or saved recall slots.

### Input monitor

MLRws can mix the input into the outputs so you can hear what you record. **Knob X** sets its level. The monitor is on or off:

- **On** (the default): the input, at all times. While nothing is armed or recording it plays Audio In 1 and Audio In 2 summed on both outputs. While a track is armed or recording it plays what the track records (in dual mono mode, the picked input; for a stereo recording, Audio In 1 and Audio In 2 through the track's balance) and follows that track's level and output, and the change fades over in about a millisecond, so it doesn't click.
- **Off**: nothing from the inputs reaches the outputs. Knob X still sets the record gain, and recording, Direct auto-start and playback work as usual.

Tap the monitor key (bottom row, col 13; col 5 on 8x8) to turn the monitor on and off; it's lit while the monitor is on. On any grid, you can also hold DELETE and press the REC page key (top left) to do the same. The page doesn't change. The REC key confirms the new setting: three quick flashes = on, one long flash = off. The setting is saved with your other settings. Settings saved by earlier firmware in Armed or Always mode load as on. [Gridless mode](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/gridless.md) monitors only while it records; off silences it there too.

The card has no analog through-path. The monitor is the input after the card has digitized it at 32 kHz, so it doesn't sound quite like the source. To hear the untouched source, split it before the card with a mult or a stackable cable, send one copy to Audio In and the other to your mixer, and turn the monitor off.

### Saving

MLRws saves your settings to the card by itself, so they come back after a power cycle: speed, reverse, loops, levels, pan, filter, gate modes and the master level are written to flash within about 4 seconds of a change, and patterns, recalls and groups are saved as soon as you record, capture or clear them. Recorded audio is written to flash when the recording finishes.

### Grid-based main volume control

The bottom row on the grid is used to represent the main volume (also controlled by the Main knob on the Computer). After the grid, a pattern or a recall changes the volume, **Knob Main picks it up**: the volume stays where it is until you turn the knob to that level (or past it), and from then on the knob sets it. So the volume never jumps. The same goes after the knob has been setting a [filter](#filter) or a track's [level](#balance-stereo-mode). While you're turning the knob, a pattern's or a recall's volume step doesn't take the volume away from it (a press on the bottom row always does), and turning it a little during a quick reverse tap keeps it on the volume. The right end of the bottom row holds the [settings keys](#settings-keys-bottom-row), not volume keys: the volume keys are cols 0–9 (cols 0–3 on 8x8), loudest on the left. Col 9 (col 3 on 8x8) is silent.

### Clock

The last two keys of the bottom row are the **sync** key (col 14, col 6 on 8x8) and the **clock** key (col 15, col 7 on 8x8). The clock always runs inside the card, so [sync](#sync) works whether or not its outputs are on.

- **Tap the clock key** (shorter than half a second) to turn the clock outputs on or off. While they're on, **Pulse Out 1** gives four 10 ms pulses per beat (16th notes: one sequencer step each, 8 per second at 120 BPM), and **Pulse Out 2** is the **reset**: one pulse as the outputs go on, for your sequencers' reset inputs. Turning them on also restarts the bar, and every playing track jumps back to its start (its loop's start, in a loop). The clock key flashes on the beat while the outputs are on. The pulse outputs stop following the CUT page while the clock outputs are on; turn them off and they go back to it.
- **Hold the clock key** to see the tempo: the track rows show it in big digits (bright while the outputs are on, dim while off; on 8x8 grids the hundreds are one or two dots on the left).
- **Hold the clock key and turn Knob Main** to move the tempo from its current value: turning right speeds it up, turning left slows it down, gently (about 128 BPM per full turn), between 40 and 240 BPM. Where the knob starts doesn't matter, and the master volume stays.
- **Hold the clock key and tap the monitor key** to step the Pulse Out 1 divider: DIV 1 (a pulse every 16th), DIV 2 (every 8th, half speed), DIV 4 (every beat), then back to DIV 1. The grid shows the new value (`/1`, `/2` or `/4`) for 3 s. The divided pulses line up with the bar (the first one is on the reset), and the reset on Pulse Out 2 stays the same. With an external clock, the copy on Pulse Out 1 is divided too. The monitor doesn't change, and the divider is saved. A hold that changed something doesn't turn the outputs on or off.
- **Clock source: auto (default) or internal.** On auto, the card follows **Pulse In 1** whenever clock pulses come in there (16th notes, 4 pulses per beat), with **Pulse In 2** as the reset (the next Pulse In 1 pulse starts a bar). The first pulse starts a bar, and playing tracks jump to their start on it. With nothing plugged, or no pulse for 2 seconds, the internal clock runs at the set tempo, so the clock outputs never stop and sync keeps working. **Hold the clock key and tap the sync key** to switch between auto and internal only; the grid shows `AUTO` or `INT` for 3 s. Internal only ignores Pulse In 1 as a clock and gives Pulse In 1 and 2 their old jobs back.
- While it follows Pulse In 1, the card measures the tempo from the pulses, and holding the clock key shows it over a line along the bottom of the track rows (`EXT` until the second pulse). Knob Main doesn't set the tempo then. With the clock outputs on, Pulse Out 1 copies the incoming clock (divided, if the divider is set) and Pulse Out 2 the incoming reset, so the rest of your rack can follow it through the card. On auto with a cable in Pulse In 1, Pulse In 1's loop reset (and its CV Out 2 envelope trigger) and Pulse In 2's record gate are off. Until two pulses have come in the tempo isn't known yet, so patterns recorded in that moment keep their own length.
- The clock settings (outputs, tempo, divider, source, sync) are saved. Patterns and recalls don't record them. Gridless mode has no clock.

### Sync

**Tap the sync key** (bottom row, col 14; col 6 on 8x8) to lock the loopers to the [clock](#clock). Lit = sync on, flashing on the beat; dim = off.

- **Recordings are whole bars** (4/4). A new recording waits for the next bar to start (its arm key flickers, as while it waits for the flash), and when you stop it, it records on to the next bar. Whatever starts it (an arm-key tap, the input level in Direct flow, the switch, Pulse In 2) and whatever stops it, it lines up with the clock, so it loops in time with the clock and your other gear. Whole bars win over length: left running, a recording stops at the longest whole number of bars that fits in a track at the tempo (at 120 BPM: 24 bars mono, 12 stereo). A new recording started on the same bar another one stops on starts a bar later, once the first is written. In Switch flow, arming a track stops it at once, as always; only the recording waits for the bar.
- **CUT presses land on the next 16th note.** Gate-mode tracks still cut at once, so their release follows.
- **Play keys land on the next beat**: a tap on a play key starts or stops the track on the beat (a second tap before it cancels the first). Long presses (gate mode) and group gestures work as before.
- **Patterns are whole beats**: when you stop recording one, its length goes to the nearest whole number of beats (at least one).
- Overdubs aren't changed: they follow the track, which is already whole bars if you recorded it with sync on.

The setting is saved. With sync off, everything works as before.

## CUT page: playhead cutting and loop-a-section

The CUT page is the performance heart of MLR. Each track row is a scrub bar that spans the full width of the grid (16 cells on a 16-wide grid, 8 cells on an 8x8). The grid column you tap maps proportionally to a position in that track's audio.

- **Tap any column on the row**: jump the playhead to that position and (re-)start the
  track. The bright cell tracks the playhead in real time.
- **Hold 2+ keys on a row**: define a loop region between the lowest and
  highest held keys. The loop region stays dimly lit while looping. Releasing
  all keys leaves the loop in place.
- **Tap a single key inside or outside an active loop**: clears the loop and
  cuts to that position.
- **Delete + any cut key on a row**: if the track is playing, stop it (the loop, if any, is left in place so a second Delete + key clears it). If the track is already stopped and has a loop, that press clears the loop instead.

Output-enabled CUT keys update CV1, gate the CV2 ASR envelope, trigger Pulse Out 1, and hold Pulse Out 2 high while held. Empty track rows are always output-enabled and act as chromatic CV keyboards. Pitch runs left-to-right by semitone with guitar-like row tuning. Empty top-half rows show a dim major scale guide with brighter root notes while active or lingering; populated rows never show the guide. On 16-row grids, lower-half rows 9-14 provide the same CV/pulse keyboard and always-visible guide; the bottom corner keys, pressed simultaneously, toggles that guide.


![CUT page](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/cut.jpg)

## REC page: input, pan, mixer, reverse, filter, and speed

The REC page (page 2) is the per-track parameter editor. We will break this page into parts for simplicity below.

![REC page overview](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/rec_overview.jpg)

### Record arm and output

On all grids, col 0 arms a track for recording. What else the arm keys do depends on the [input mode](#input-mode-stereo-or-dual-mono).

**Stereo mode** (the default): col 0 is the only arm key, on every grid. A recording is stereo: Audio In 1 is the left channel, Audio In 2 the right. What gets recorded is decided when you arm the track (or when the recording starts, for a track you didn't arm) and kept for the whole recording: with both inputs plugged, or neither, a stereo track; with exactly one plugged, a mono track from that input. A new recording starts at the centre: a stereo track plays its left channel on Audio Out 1 and its right channel on Audio Out 2. On 16-wide grids col 1 doesn't arm: hold it to set the track's [balance](#balance-stereo-mode). Col 0 carries the record-arm flash; col 1 is dim, and bright while held. The A+B, hop and pan-mode gestures below are dual mono only.

**Dual mono mode**: on 16-wide grids, cols 0 and 1 both arm, and choose the input the track records: col 0 = Audio In 1, col 1 = Audio In 2. A new recording starts hard to its input's side (Audio In 1 on Audio Out 1, Audio In 2 on Audio Out 2), and you can [pan](#pan) it anywhere from there. The key also sets the side when you switch it on an empty armed track, during a recording or during an overdub; on a track with audio armed in Overdub mode the track moves when the overdub starts (a pan you set after picking the key wins). In Replace mode the other side's key on a mono track with audio arms an overdub too (see [Overdub](#overdub)); its own side's key replaces it. While a track is armed or actively recording, the selected key's LED carries the record-arm flash. On 8x8 grids there is one arm key, and the input is picked from the plugged jacks (below).

**Both inputs (A+B)**, dual mono only: a track can also record Audio In 1 and Audio In 2 summed and play at full level on **both** Audio Out 1 and Audio Out 2. [Pan](#pan) is ignored for it: the pan mode, the hop and the CV In 1 pan offset have no effect. Filter, level, speed, reverse and loops work as usual. The two inputs are summed at unity, so two hot signals can clip; turn **Knob X** down to tame them.

- **16-wide grids**: hold one arm key (col 0 or col 1) and press the other on the same row. Both keys light, and both carry the record-arm flash while armed or recording. Tapping either key of an armed A+B track disarms it; tapping a single key on an unarmed track arms it on that one input, as usual. On an unarmed A+B track, holding both keys arms it as A+B (there's no pan mode for it). With the switch in a record position, the first key starts the recording on its own input and the second key switches it to A+B the moment it goes down, so press them together. Releasing either key ends a key-gated recording.
- **8x8 grids**: there is only one arm key, so the input is automatic. With both inputs plugged, arming a track picks A+B, unless an input was picked for it since power-up (on a 16-wide grid, or by a pattern or recall).

In dual mono mode, when a track isn't armed, the two keys show its [pan](#pan) instead: key 1 alone is hard to Audio Out 1, key 2 alone is hard to Audio Out 2, and both at half brightness is centre. The display includes any [CV In 1](#cv-inputs) offset, so you can watch it move. An A+B track shows both keys fully lit instead.

In dual mono mode, if you have not manually picked an input for a track, MLRws picks the plugged input when exactly one of Audio In 1 or Audio In 2 is connected. With both connected, 8x8 grids pick A+B and 16-wide grids keep the track's previous input; with neither connected, it keeps the track's previous input. A new recording starts hard to its input's side (A+B tracks play on both). In stereo mode nothing is picked: a recording takes both inputs as a stereo track, or the one plugged input (see above).

The sample manager lists A+B tracks as Audio In 1 tracks for now.

More details in [Recording](#recording)

![rec_arm](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/rec_arm.jpg)

### Pan

On 16-wide grids each track can sit anywhere between Audio Out 1 and Audio Out 2, using an equal-power pan law (13 positions, from hard Out 1 through centre to hard Out 2). Pan mode and the hop below are for **dual mono** mode; in stereo mode you set the pan with the [balance](#balance-stereo-mode) key instead.

- **Pan mode**: with the switch in the middle and nothing armed or recording, hold **both** keys in cols 0 and 1 on a track row. The rest of that row turns into a pan display: cols 2–7 are the six steps toward Out 1, cols 8 and 9 together are centre, and cols 10–15 are the six steps toward Out 2. Press a key to move the pan there. Release either arm key to leave pan mode (it doesn't arm or record).
- **Hop**: when a track is panned hard to one side, a single press on the *other* side's key (col 0 or col 1) hops it across to the opposite side, without arming and without interrupting playback. Pressing the key on the side it's already on arms as usual. In [Direct record flow](#direct-recording) there is no hop: a single press records.
- In Direct record flow, a quick tap of both keys (released within about 0.3 s without pressing a pan key) records A+B instead of leaving pan mode.
- **Glide**: on a playing track, pan moves glide at 100 ms per step, so a full hop takes about 1.2 seconds. Stopped tracks jump straight there.

Pan is saved, recorded into patterns, and captured by recalls. [CV In 1](#cv-inputs) can offset it.

### Balance (stereo mode)

On 16-wide grids in stereo mode, col 1 is the track's balance key, used like the [filter](#filter) on the reverse key:

- **Hold col 1** on a track row. The mixer keys (cols 2–6) on that row turn into the balance: from left to right **hard Out 1, halfway to Out 1, centre, halfway to Out 2, hard Out 2** (pan positions L6, L3, centre, R3, R6). The bright key shows the current position, sliding between keys as it moves, [CV In 1](#cv-inputs) offset included.
- **While holding**, press one of those keys to move the balance there. Release col 1 and the mixer keys go back to what they were showing. A tap on col 1 does nothing else; it never arms.
- **Knob Main as the level knob**: while you hold col 1, Knob Main sets the track's level continuously, silent fully left, about +3 dB fully right (unity at about 70 %), and leaves the master volume alone. It picks the level up first: nothing changes until you turn the knob to the current level (or past it), so the level never jumps. Holding several rows, the knob picks up the topmost one and sets them all together. The exact level is saved, and goes into a recording pattern (and a recall) as one step when you let go of col 1. The mixer keys show the nearest slot. When you let go, the knob picks the master volume up again the same way.
- It glides like [pan](#pan) (100 ms per step on a playing track) and works at any time, also while the track is armed or recording. You can hold col 1 on several rows at once. Holding col 1 and the reverse key on the same row: the one pressed last wins.
- On a **stereo track**, centre plays both channels at full level, left on Audio Out 1 and right on Audio Out 2. Moving toward Out 1 turns the right channel down (to silent at hard Out 1) and leaves the left one at full level; toward Out 2 the other way round. The channels are never swapped or mixed.
- A **mono track** (recorded with one input plugged, or in dual mono mode) pans between the outputs as described under [Pan](#pan).
- There is no hop in stereo mode. A+B tracks recorded in dual mono mode ignore the balance, as they ignore pan.

The balance is the track's pan: it's saved, recorded into patterns, and captured by recalls.

### Mixer

Five discrete level slots. From left to right they are about +3 dB, unity (the default), -6 dB, -12 dB, and silent. In stereo mode on 16-wide grids, hold col 1 and turn Knob Main to set any level in between (see [Balance](#balance-stereo-mode)); the lit key is then the nearest slot.

While a track is **actively recording**, the mixer area turns into a record-progress
bar instead of a mixer, indicating how much recording time remains at the current recording speed.

In [Overdub](#overdub) mode (16-wide), on a track with audio that is armed or overdubbing, the five keys set the **dub level** instead, and the selected one is lit. The track's mixer level doesn't change. When nothing on the row is armed or overdubbing, they are the mixer again. Holding the row's reverse key still shows and sets the [filter](#filter) there, and in stereo mode holding col 1 the [balance](#balance-stereo-mode).

![REC mixer](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/rec_mixer.jpg)


### Reverse

Tap to flip playback direction. LED is bright when reverse is on. On 16-wide grids, holding the reverse key instead shows and sets the track's [filter](#filter); a quick tap (under about 0.3 s, with no filter key pressed) is still a reverse toggle.

![REC reverse](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/rec_reverse.jpg)

### Filter

On 16-wide grids every track has its own 3-pole (−18 dB/octave) low-pass filter, modelled on the classic Moog ladder with a gentle fixed resonance (a slight lift just below the cutoff).

- **Hold the reverse key** (col 7) on a track row. The mixer keys (cols 2–6) on that row turn into the filter: from left to right **100 Hz, 400 Hz, 1.5 kHz, 5 kHz, and open** (no filtering). At 100 Hz the track is nearly silent: only sub-bass is left. Every track starts **open** (full bandwidth); with 12-bit PCM there is no codec hiss to filter away, so the filter is purely a sound choice. The bright key shows the current cutoff, sliding between keys as it moves.
- **While holding**, press one of those keys to set the cutoff. Release the reverse key and the mixer keys go back to setting the level.
- **Knob Main as the filter knob**: while you hold the reverse key, Knob Main sets the cutoff continuously, darkest fully left, open fully right, and leaves the master volume alone. It picks the cutoff up first: nothing changes until you turn the knob to the current cutoff (or past it), so the filter never jumps. Holding several rows, the knob picks up the topmost one and sets them all together. Saves and patterns keep the nearest key. When you let go, the knob picks the master volume up again the same way. On rows that [CV In 2](#cv-inputs) drives, the knob does nothing (and still leaves the volume alone).
- **Glide**: on a playing track the cutoff glides at 50 ms per key, so a sweep from the darkest setting to open takes about 0.2 seconds. Stopped tracks jump straight there.
- You can hold the reverse keys on **several rows at once** to watch or set several filters together.

The filter is saved, recorded into patterns, and captured by recalls. With [CV In 2](#cv-inputs) in filter mode, the CV sets the cutoff of its target tracks directly and their filter keys are ignored while it's plugged in.

### Speed

Seven discrete pitch slots, symmetric around 1× speed. From the left, with the corresponding music interval you will hear based on a track recorded at 1x speed, the options are:

- 1/4x speed (-2 oct)
- 1/2x speed (−1 oct)
- 2/3x speed (−5th)
- 1×
- 3/2x speed (+5th)
- 2x speed (+1 oct)
- 4x speed (+2 oct)

Note that these intervals change depending on what speed you originally recorded the track.

![REC speed](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/rec_speed.jpg)

### Playback toggle and gated playback

The right most grid column on the REC page controls the playback state of each track. Short press any key in the this column and the corresponding track playback is toggled on/off. Long press one of these and the playback key will flash, indicating "gated playback" mode. In this mode, playback will only occur while a key in the CUT page is held down. Very useful for percussive sounds and very fun to record with the pattern looper. 

Gate mode is per-track, so you can have some rows in gate mode and others
in normal playback mode. Gate-mode state is saved alongside the recall, so each track returns to its last gated/normal setting after a power cycle.

![rec_play](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/rec_play.jpg)

### Track groups

Multiple tracks can be linked into a **group** so that play/pause behaves as a single choke voice across every member.

- **Create a group**: hold two or more populated play keys (right-most column) at the same time. Tracks without recorded audio are ignored for grouping. As soon as a second populated play key joins, MLRws cancels the pending gated-playback long-press timer on every held key, so none of them will accidentally enter gated playback. When you start releasing the keys, the **first release** commits the group: every populated play key that was simultaneously held at that moment becomes a group, and their play LEDs flash rapidly to confirm. (The remaining held keys' releases are absorbed silently.) Hold just one play key by itself and the original long-press → gated-playback behaviour is unchanged.
- **Dissolve a group**: hold the **DELETE** key (row 0 ALT). While DELETE is held, MLRws cycles through every existing group, fast-blinking each group's play keys in turn. Each group flashes twice before moving to the next one so you can see which tracks belong to which group. Touch any key on any member row to dissolve that group; the former members' play LEDs blink twice quickly to confirm.
- **Choke playback**: a group can host at most one playing member at a time. Tapping a stopped member starts it and chokes any sibling that was playing (the playing member stops instantly). Tapping the playing member stops the whole group. 
- **Persistence**: groups survive a power cycle and are saved to the recall blob when created or dissolved.

### Recording

Recording is **speed-linked up to 1×**. Slower settings on the REC page become
the record rate, so half-speed recording captures twice as many seconds of
maximum audio length and trades quality for more time. The slower the recording
speed, the more noise and distortion will be introduced. Settings above 1× are
playback-only; recording is capped at 1×.

While a track is armed or recording, **Knob X** controls how loud the input
is recorded. The same level is applied to the monitor mix so what you hear
matches what you'll capture. The track level from the grid mixer is applied to monitoring and playback, but recording captures the input using only the input gain.

When the maximum recording length is reached the track auto-stops.

Every recording keeps the 10 ms of input just before it starts (a short
pre-roll), so the attack that started it isn't cut off.

The card writes the new audio to flash when the recording stops, and recordings are therefore persisted on the card itself.

The [record flow](#record-flow) key (bottom row, col 11; col 4 on 8x8) picks how you record. In **Switch flow** (dim) there are two ways, armed and quick recording. **Direct flow** (lit) adds tap-to-record, and armed and quick recording still work with the switch.

#### Armed recording

1. On the REC page, while the switch is at **Middle**, tap col 0 on the desired track row.
   The arm LED starts a slow flash. Any track that was playing on that row
   stops so you do not record over itself, and input monitoring is enabled.
2. Move the switch **Up or Down**. Recording starts immediately, the arm LED
   goes to a fast blink, and the mixer area (REC page) or cols 1–14 (CUT page) become a progress bar. You can also trigger an armed recording by sending a gate high signal to **pulse input 2**.
3. Return the switch to Middle to stop. The track is automatically disarmed and playback starts immediately. Other tracks that were already playing keep playing while you record.

#### Quick recording

If no track is armed and the switch is already Up or Down, go to the REC page and **press and hold**
col 0 on a track row. Recording runs for as long as you hold the key (or
until the switch returns to middle, or the track fills up). This is the
fastest way to grab a quick stab.

#### Direct recording

With the record flow key lit and the switch at **Middle**, the arm keys on the REC page record by themselves:

- **A track with audio**: tap its arm key and a new recording starts over it at once. Holding that key and touching an empty track's arm key copies the track there instead, so the recording starts when you **release** the key. The LED goes to a fast blink. Tap the lit key again to stop: the track plays at once, as when the switch returns to Middle.
- **An empty track**: tap its arm key to arm it and listen. The LED double-blinks. The recording starts by itself the first time the input passes about −45 dBFS (measured before Knob X, so the knob doesn't change the sensitivity; a DC offset on the input never counts). It works with the monitor on or off. The first 50 ms after arming never start it. Tap the key again while it listens to disarm it, or while it records to stop it.
- **Input**: in stereo mode there is one arm key (col 0), and it records Audio In 1 and Audio In 2 as a stereo track (one input plugged: a mono track from it). In dual mono mode, on 16-wide grids, col 0 records Audio In 1 and col 1 Audio In 2. While a track listens or records, a tap on its unlit key moves it to that input. For both inputs (A+B), hold one key and press the other on a listening or recording track, or, on a track with audio, tap both keys together (release them within about 0.3 s without pressing a pan key; a longer hold is [pan mode](#pan)). On 8x8 grids the input is picked automatically, as when arming.
- While a direct recording runs, the switch doesn't stop it. Tapping an arm key on another row stops it and arms that row in the same press, so you can go row to row: an empty row listens and starts on its input level as soon as the last take is written.
- With a track armed or listening, moving the switch Up or Down starts it as an armed recording, and Pulse In 2 records it for as long as the gate is high. Quick recording works as usual. The [hop](#pan) is off in Direct flow (and in stereo mode), so a tap always records.
- When the maximum length is reached the recording stops, as usual. After any recording the card writes it to flash. Direct starts don't wait any longer than that write: a tap, or an input level crossing on a listening track, during the write starts the take as soon as it's done. Switch and quick recordings also wait about 0.5 s after it.

#### Overdub

With the [record mode](#record-mode) key lit (16-wide grids), any recording on a track that already has audio becomes an overdub: the track keeps playing and the input is layered onto it. Empty tracks record normally, including the Direct-flow level trigger.

In Replace mode (the key dim), in dual mono mode, a mono track with audio armed with the arm key of the side it doesn't play on (col 0 = Audio Out 1, col 1 = Audio Out 2; for a track panned off centre, the side its pan leans to) also overdubs, exactly as below: the whole track moves to that side when the overdub starts, the dub level applies, and if the overdub can't start the key flickers four times and nothing is recorded (the audio is never replaced instead). The key of the side it plays on, both keys (A+B), any key on an A+B or centred track, and stereo tracks still replace. In Switch flow, with the switch in the middle, the other side's key on a hard-panned track still hops the pan instead of arming it.

- **Start**: arm and move the switch (Switch flow), tap the arm key (Direct flow), use quick recording, or Pulse In 2. Arming doesn't stop the track. If the track is playing, the overdub starts at its next loop point (sample 0); the arm key flickers fast while it waits. If it's stopped, it starts playing from the beginning and the overdub starts at once. The arm key then blinks as for a recording.
- **Passes**: each pass goes once through the whole track. While you keep recording, passes follow one another, one every loop, each on top of the previous one, on mono and stereo tracks alike. Each pass is written to a free area of flash, which the card erases just ahead of it while the track plays on.
- **Stop**: as for a recording (the switch back to Middle, a tap in Direct flow, Pulse In 2 low, releasing a quick-record key, or disarming). The input is muted at once, and the rest of the pass is rewritten unchanged up to the loop point. Meanwhile the arm key swells slowly. At the loop point the card writes the track to flash. Playback carries on throughout.
- **Dub level**: how much of the old audio each pass keeps, 0 %, 50 %, 75 %, 90 % (the default) or 100 %. Set it with the [mixer keys](#mixer) of an armed or overdubbing row; it applies at once, also during a pass. One level for all tracks, saved with your other settings. At 100 % the old audio stays at full level; at 0 % each pass replaces what it passes over.
- **What the overdub needs**: speed 1× (col 11), forward, no loop, no CV rotation, not gated playback, and at least 2 s of audio. Otherwise the start is refused: the arm key flickers four times, the track is disarmed, and nothing changes. While you record, changes that would break that are ignored on the track: cuts, stops, loops, speed and reverse, from the grid, patterns, recalls and group actions (group cuts skip it). Pan, level and filter still work.
- **Stopping early**: during the silent finish, a cut, a stop, or a pattern or recall that moves the track ends the overdub at once, and then the cut or stop happens. The track keeps the new audio up to that point and the previous audio after it. Continuous playback across that point can have a short glitch (a small level or DC step) until the end of that loop; cuts after it are clean. Let the finish reach the loop point for a seamless result.
- **Monitoring and input**: the overdub records the live input (no pre-roll, so it lines up with what you hear), at the Knob X level, from the same input as any grid recording. In stereo mode a stereo track takes Audio In 1 into its left channel and Audio In 2 into its right; a mono track takes Audio In 1 and Audio In 2 summed. In dual mono mode the track's picked input goes into a mono track, or into both channels of a stereo track. The [monitor](#input-monitor) works as for any recording.
- **Sound**: tracks are plain 12-bit PCM, so a pass adds no codec noise: the old audio, scaled by the dub level, and the input are mixed and stored at 12 bits again. With a dub level below 100 % older layers fade away.
- **Flash wear**: every pass rewrites the whole track in flash (one erase per 4 KB per pass). A 4 s loop overdubbed nonstop reaches the flash's rated 100,000 erases in about 110 hours; shorter loops wear faster. That's fine for overdubbing by hand, but don't leave it recording for days.
- **Power loss**: a pass replaces the track only once it is all in flash. If power is lost during an overdub, the track comes back as the last complete pass left it.
- **Gridless** mode and 8x8 grids always replace, whichever key.
