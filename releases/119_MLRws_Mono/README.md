# MLRws Mono

**MLRws Mono 1.3.3, for the stock 2 MB program card.** Based on [MLRws](../15_MLRws) by Dune Desormeaux; Mono and Stereo versions by Leonardo Mirabal. This is not the official MLRws card: that one is [15_MLRws](../15_MLRws) (MLRws 1.2.1).

MLRws Mono keeps the six mono tracks, grid and gridless modes of MLRws 1.2.1 and changes how the card records and stores audio: tracks are stored as 6-bit ADPCM (instead of 4-bit) at 24 kHz, with less hiss and up to 17.5 s per track; both audio inputs are DC-blocked; grid recordings take Audio In 1 and Audio In 2 summed; there is a direct record flow, overdub on 16-wide grids, an input monitor switch and new filter slots; and 1.3.1 and 1.3.2 fix a long list of recording, overdub and flash bugs (see below). Tracks recorded with 1.2.1 don't load (settings carry over). For true stereo tracks on a 16 MB program card, see [MLRws Stereo](../117_MLRws_Stereo).

**Sample manager:** the hosted MLRws web app only writes the 4-bit tracks of 1.2.1. Use the web editor of the [MLRws Stereo](../117_MLRws_Stereo) card page instead (the Web Editor button there, or [`117_MLRws_Stereo/web`](../117_MLRws_Stereo/web) run locally): it reads and writes MLRws Mono 1.3.x cards (6-bit ADPCM) too.

## About MLRws

![title pic](docs/images/title.jpg)

MLRws is a remix of the classic MLR [grid](https://monome.org/docs/grid/)-based performance-oriented sample-cutting instrument originally developed by [tehn](https://nnnnnnnn.co) at monome as a Max MSP patch and subsequently ported to [norns](https://github.com/tehn/mlr). MLR has had many generations and was one of the original instruments implemented for the grid interface, as evidenced by this great video of tehn [performing on a grid prototype in 2007](https://hyper8.monome.org/tehn-with-monome-prototype/). In a way that is relatively unique to electronic instruments, MLR also has several virtuoso instrumentalists who have spent years learning its ins and outs such as [Daedelus who you can see absolutely shredding in this KEXP video](https://www.youtube.com/watch?v=Z_zIvFYQWig)

MLRws is my own six-track, grid-optional spin on MLR that works within the constraints of the Workshop Computer and also gave me an oppotunity to demonstrate a few things that I hadn't tried yet on the Computer and provide example code for these things, namely:

- Sample storage, recording, and playback using the on-card flash. This allows busting out of those goldfish-style time limits.

- [ADPCM](https://en.wikipedia.org/wiki/Adaptive_differential_pulse-code_modulation-based) audio encoding, further reducing the number of bits needed to store a sample of audio (technically MLRws stores 6 bits per sample since 1.3.0, 4 before). This is the same tech that Brian Dorsey's excellent [Backyard Rain](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/42_backyard_rain) card uses for playback. I also noticed working on this project that ADPCM has additional compression, saturation, and noise-removal characteristics that I kind of love the sound of.

- USB Serial host-mode communication with a monome or DIY grid device via the monome mext [serial protocol](https://monome.org/docs/serialosc/serial.txt). You plug a grid right into the front of the computer. I'm hoping that the code for this problems can be leveraged to create more cards that have grid interfaces. [There is a detailed monome device protocol api doc here for those interested](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/grid-api.md)

## Changelog

### MLRws Mono 1.3.3 compared with MLRws 1.2.1

- **Track format:** 6-bit ADPCM at 24 kHz (1.2.1: 4-bit ADPCM at 24 kHz), with less hiss. Up to 17.5 s per track at 1x, 70.1 s at 0.25x. Tracks recorded with 1.2.1 load empty; settings carry over.
- **Inputs:** both audio inputs are DC-blocked. Every grid recording takes Audio In 1 and Audio In 2 summed. On 16-wide grids the arm key you use picks the output (col 0 = Audio Out 1, col 1 = Audio Out 2, both = A+B on both outputs), and since 1.3.2 it always sets where the track plays. In gridless mode, with both inputs plugged, a take records them summed (A+B) instead of Audio In 1 only.
- **Direct record flow** (the new default): tap an arm key to record; an empty track listens and starts by itself when the input passes about -45 dBFS. The old arm-then-switch flow is still there (Switch flow, top row col 2).
- **Overdub** (16-wide grids, top row col 3): layer the input onto a playing track. Passes run back to back while you keep recording, each on top of the last, with a dub level (0, 50, 75, 90 or 100 %, default 90 %) for the old audio.
- **Input monitor switch:** on (the default) or off, from row 0 col 15 on 16-wide grids or DELETE + REC on any grid.
- **Filter:** slots at 600 Hz, 1.5 kHz, 4 kHz, 8 kHz and open; every track starts at 8 kHz.
- **Flash:** recorded pages are checked as they are written; many recording, overdub, copy and clear fixes (1.3.1).
- **Sample manager:** use the web editor bundled with [MLRws Stereo](../117_MLRws_Stereo); the hosted MLRws web app only writes 1.2.1 tracks.

### 1.3.4

Fixes for a grid plugged straight into the Computer, and the filter of
MLRws Stereo 2.0. Tracks and settings from 1.3.x carry over.

- **Filter:** a 3-pole ladder (−18 dB/octave, was 4-pole) with slots at 100 Hz, 400 Hz, 1.5 kHz, 5 kHz and open (was 600 Hz to 8 kHz), so the darkest slot nearly closes the track. New tracks and the 5-second DELETE reset start open (was 8 kHz). Saved filters, and the filter steps in saved patterns and recalls, move to the nearest new cutoff (8 kHz becomes open, 4 kHz 5 kHz, 600 Hz 400 Hz). The cutoff glides 50 ms per key (was 500 ms).
- **Knob Main is the filter knob while you hold a reverse key**, and it picks values up instead of jumping: after the grid, a pattern or a recall moved the volume (or the knob was setting a filter), nothing changes until the knob reaches the current value. While you turn it, a pattern's or recall's volume step doesn't take the volume away.

- **A grid plugged straight into the Computer no longer freezes.** In grid
  mode (USB host) the card now starts only the USB host stack. Before, the
  device stack started on the same port too, and its interrupt handler
  could stop core 1 for good: the grid went dark while audio played on.
- **A crash reboots the card instead of freezing it.** If the firmware ever
  crashes, the Computer restarts within about four seconds. It first lets
  any flash erase in progress finish, so it never comes back up in the USB
  bootloader instead.

### 1.3.3

Playback fixes found on the MLRws Stereo card and in its simulator, which
share this engine. Tracks and settings from 1.3.x carry over.

- No click where a loop wraps in reverse, at 2x / 4x after a speed change,
  or at a fractional speed (each wrap used to skip or repeat a frame, or
  hand over a fraction of a frame off).
- A cut at 2x, 4x or a fractional speed crossfades into the new place at the
  track's speed (it used to blend in a short burst at 1x, then jump).
- A wrap that comes before the card has its crossfade ready fades out to the
  loop point and back in, instead of jumping at full level.
- A cut that lands during another crossfade (a loop wrap's, or a cut just
  before it) lets that one finish instead of dropping it halfway.
- A cut on a short loop just before its loop point no longer clicks when
  the loop point comes up during the cut's crossfade: the old place fades
  out to it instead of jumping past it.
- A direction change pressed during a cut's crossfade, or right after a
  cut, now reverses from the cut's place; it used to jump back to where
  the track was before the cut. Pressing the direction key again before
  a change has landed now takes it back (it used to be ignored, so the
  track ended up reversed anyway).
- A cut pressed while the card is still setting up the one before it is no
  longer lost or played for a few milliseconds and then dropped out; when
  several tracks are cut at once (a pattern replaying recalls), the one
  about to run out of audio goes first, and the other tracks' audio is kept
  topped up meanwhile.
- Ending an overdub (or a take) while other tracks play at 4x no longer
  makes them drop out for a moment: the track's header is now written a
  page at a time, with the other tracks' audio topped up in between (the
  page that marks the track as valid goes last).
- Replace mode (16-wide grids): arming a track that has audio with the arm
  key of the other output (the side it doesn't play on) now overdubs it, as
  in Overdub mode: the whole track moves to that side when the overdub
  starts and keeps the old audio at the dub level. If the overdub can't
  start (under 2 s, reversed, looped, not 1x) the key flickers four times
  and nothing is recorded. The key of the side it plays on still replaces
  it, and an empty track records as before.
- A refused overdub (in Overdub mode, or with the other output's key in
  Replace mode) leaves the track as it was: it used to stay switched to the
  other output's key, and its next overdub moved it to that side.

### 1.3.2

Bug fixes. Tracks and settings from 1.3.x carry over.

- The arm key's output (col 0 = Audio Out 1, col 1 = Audio Out 2) now always decides where the track plays. Picking it on an empty track that listens moves the monitor there at once; switching it during a take moves the take; and an overdub armed with the other key (or with one key on an A+B track) moves the track to that side when it starts. Before, the track kept its old pan: an A+B track overdubbed on col 0 played on both outputs, and a lane switch during a take or overdub didn't change the output.
- A track is still one mono recording: col 0 and col 1 pick where it plays, they don't hold two separate takes. In Replace mode a new take replaces the whole track; in Overdub mode it's layered onto it.

### 1.3.1

Bug fixes. Tracks and settings from 1.3.0 carry over.

- Recordings should no longer get the occasional blank or garbled stretch: the card now holds everything else off for the moment it writes to flash.
- Overdub: a layer that ends early (a cut while it finishes, or the card falling behind) no longer leaves a loud burst or a broken sample where the new layer ends.
- A take stopped before it recorded anything, or cleared before it finished saving, leaves the track empty instead of a broken track that cuts can't play.
- Clearing two tracks in quick succession clears both (one of them used to come back after a power cycle).
- A new take waits until the last one is saved and no track copy is running (the last take lost its end, or the copy was corrupted).
- Clearing the source of a track copy while it runs no longer leaves a broken copy.
- A cut or loop pressed just before a take, clear, copy or sample-manager session no longer lands on the new audio.
- Cuts on very short tracks or at slow speeds no longer put the playhead past the end of the row for a moment.
- Overdub at 2x and 4x no longer drifts by a sample every time the loop comes round.
- Saving right after a reverse toggle stores the new direction.
- With the CV rotating a track, playing outside its loop no longer reads past the end of the recording (a noise burst).
- The filter no longer clicks or runs away near the open end of the CV range; everywhere else it sounds exactly as before.

### 1.3.0

**Breaking change: 1.3.0 can't read tracks recorded with earlier firmware, and the [hosted sample manager web app](https://dessertplanet.github.io/MLRws-web/) doesn't support 1.3.x. Use the web editor of the [MLRws Stereo](../117_MLRws_Stereo) card, which does.** After the update every track loads empty, so play out or record anything you want to keep before you flash it. Your settings carry over.

- Cleaner audio: tracks are stored as 6-bit ADPCM (up from 4-bit), with less hiss, and every track's filter starts at 8 kHz, which takes the top off what hiss is left. The maximum time per track is 17.5 s.
- Both audio inputs are DC-blocked, and recordings are checked as they are written to flash.
- Grid recordings take Audio In 1 and Audio In 2 summed; the arm keys pick the output (Out 1, Out 2 or both).
- Direct record flow (the default): tap an arm key to record, as on mlr/mlre for norns. An empty track listens and starts on its own when the input passes −45 dBFS. Tapping the next row stops the take and arms that row in one press.
- Overdub (16-wide grids): layer the input onto a playing track, with a dub level for the old audio.
- Input monitor on/off: row 0 col 15 on 16-wide grids, or DELETE + REC.
- Filter slots are now 600 Hz, 1.5 kHz, 4 kHz, 8 kHz and open.

All of it is in the [grid docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/grid.md).

### 1.2.1 (official MLRws, by Dune Desormeaux)

- Tracks are stored at 24 kHz, which doubles the maximum time per track. The first time you boot 1.2.1, samples from earlier versions are converted automatically (the LEDs show progress). This is one-way, so don't go back to 1.1.x afterwards or your samples will play at the wrong speed.
- Settings save themselves to the card a few seconds after you change them.
- Fixes for 2021-era grids.
- Per-track pan. Hold both arm keys on a REC page row to place a track anywhere between Audio Out 1 and 2, or tap the other side's arm key to hop a hard-panned track across. Pan moves glide.
- Per-track low-pass filter, a 4-pole ladder in the Moog style (1.3.4: 3-pole). Hold a track's reverse key and use the mixer keys to pick the cutoff. It glides too, and you can hold several rows at once.
- CV In 1 offsets pan and CV In 2 sets the filter cutoff (or rotates the whole recording, if you prefer). Each one can follow the last track you touched or any set of tracks you choose.
- Gridless mode plays every track with the pan and filter you last set on the grid.
- The sample manager gets pan and filter controls, previews them, and has a new settings box for the CV inputs.

Everything is in the [grid docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/grid.md) and [sample manager docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/sample-manager.md).

## Known limits

- A track at 4x that is cut again and again (a pattern of cuts, say) while
  another track records or overdubs can drop out for a few milliseconds.
  The take needs a flash erase, which stops all playback refills for about
  40 ms. The card holds the erase while any track's buffer is low, but only
  for 100 ms, so the take isn't held forever, and every cut empties that
  track's buffer again. MLRws Stereo erases in the background and doesn't
  have this limit.

## Sample manager web app

You are going to need source materials on your MLRws travels. It is totally possible to record your own sounds via the audio input(s) on the module but you may also want to upload samples from your (non-workshop) computer. For this there is a basic web app.

For MLRws Mono 1.3.x, use the web editor that comes with the [MLRws Stereo](../117_MLRws_Stereo) card (the Web Editor button on its card page, or the files in [`117_MLRws_Stereo/web`](../117_MLRws_Stereo/web) served from `localhost`). It detects the card's firmware version and writes 6-bit ADPCM tracks for 1.3.x. The [hosted web app](https://dessertplanet.github.io/MLRws-web/) only writes the 4-bit tracks of 1.2.1, which 1.3.x can't read. There is a variable resampling/recording speed (equivalent to recording in grid mode at slower-than-1x) allowing you to trade fidelity for more maximum sample time per track: from 17.5 s per track at 1x up to 70.1 s at 0.25x.

Via the grid it is possible to record at faster than 1x but **you will encounter potentially interesting weirdness**- only recommended if you like strange digital noise. The resampling trips over itself and encodes who-knows-what.

[Detailed sample manager docs are here](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/sample-manager.md)

## Modes

MLRws has several modes of operation that are all determined by what is connected to the computer when it powers up. Each one has a subtly different startup LED animation so that you can tell what mode you're in.

Note that MLRws does NOT use [iii](https://monome.org/docs/iii), and any grid device should work. If you find your device does not work then please file a GitHub issue!

### Grid mode (USB host)

![grid_host_mov](docs/images/Grid_host.mov)

[Detailed grid docs are here](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/grid.md)

The primary mode of MLRws is USB host with a grid device connected. This mode will be on you power-on the Workshop Computer (and/or system) with a grid plugged directly into the Computer via the USB-C port. Depending on your grid version you may need a specialized cable for this- older FTDI grids with USB Mini ports were tested using [this cable](https://www.amazon.com/dp/B00UUBS0SS?ref=ppx_pop_mob_ap_share) from amazon.

Note that the Workshop Computer determines whether it is in USB Host or USB Device mode when the module powers-on. so you may need to power-cycle your system to get into USB Host mode so that Computer can communicate with your grid.

### Grid mode (USB device)

![grid_device_mov](docs/images/Grid_device.mov)

In order to support the broadest-possible range of grid devices, MLRws has a Grid-interaction mode that uses exactly the same protocol as the host-mode but allows a different usb host. The primary use case for this would be using a norns device as a host running the midigrid mod that allows you to use alternative grid controllers. To do this you will also need my purpose-built [gridproxy](https://github.com/dessertplanet/gridproxy) mod, that passes grid device traffic over to the Workshop Computer. install the mod from maiden with `;install https://github.com/dessertplanet/gridproxy` and then restart norns.

Once you have your devices communicating, everything else is identical to the USB host grid mode. [The detailed grid doc applies here too.](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/grid.md)

### Gridless mode (no USB device required)

![gridless_mov](docs/images/Gridless.mov)

I wanted to make MLRws fun even for folks who don't have a grid- and also thought it would be interesting to design an interface for 6 tracks of audio using only the things on the Computer panel. For this I consulted the discord community and some very wild ideas came in! Where this mode landed is something like if a minimal MTM Radio Music (thanks Tom!) and a Make Noise RxMx had a baby. It's weird and modulatable and fun! Oh and of course it has a built in Turing Machine since that is of the Workshop idiom (thanks again Tom!)

[Detailed gridless docs are here](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/119_MLRws_Mono/panels/gridless.md)

## Credits / Thank yous

A huge thank you to [tehn](https://nnnnnnnn.co) for the original MLR, the norns version of which MLRws is the closest sibling, for open sourcing the serial protocol used by grid and arc devices, and for your encouragement and support on this project.

Thank you to [Tom Whitwell](https://github.com/tomwhitwell) for the Workshop Computer and System, as well as Radio Music and Turing Machine that influenced the gridless mode.

Thank you to **Chris Johnson** for the ComputerCard framework on which this is built as well as explaining many many things to me.

Thank you to **Brian Dorsey** for proving that ADPCM is a cool option with his excellent Backyard Rain card.

Thank you to the many members of the Workshop Computer discord for their feedback, testing, time, ideas and patience! In no particular order, thank you to **@emho**, **@q*ben**, **@TSG**, **@philmillman**, **@gnomon**, and **@eclectics**.

Thank you to [Tyler Etters](https://github.com/tyleretters) for his excellent [GridStation](https://tyleretters.github.io/GridStation/) tool that was used heavily in the production of docs for MLRws.

Thank you to [Daedelus](https://www.instagram.com/daedelus/) for fielding my cold-message on instagram and providing some feedback on an early MLRws video. They are also responsible for the cool video in the intro.
