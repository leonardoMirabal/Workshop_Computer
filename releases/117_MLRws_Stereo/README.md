# MLRws Stereo

**MLRws Stereo 2.0.1, for the 16 MB program card only.** Based on [MLRws](../15_MLRws) by Dune Desormeaux (MLRws 1.2.1); Mono and Stereo versions by Leonardo Mirabal. This is not the official MLRws card: that one is [15_MLRws](../15_MLRws).

MLRws Stereo turns the six mono tracks of MLRws into six true stereo tracks (Audio In 1 left, Audio In 2 right, played on Audio Out 1 and 2), stored as plain 12-bit PCM at 32 kHz instead of ADPCM at 24 kHz. A track holds 49.1 s mono or 24.5 s stereo at 1x on a 16 MB card. Recordings and overdub passes go to a spare flash slot first, so a power cut keeps the last complete take. The sample manager web app comes with the card (the Web Editor button on the card page) and handles stereo WAVs. Tracks and settings from earlier MLRws firmware don't load. For the stock 2 MB card, see [MLRws Mono](../116_MLRws_Mono) (1.3.2, mono, 6-bit ADPCM).

## About MLRws

![title pic](docs/images/title.jpg)

MLRws is a remix of the classic MLR [grid](https://monome.org/docs/grid/)-based performance-oriented sample-cutting instrument originally developed by [tehn](https://nnnnnnnn.co) at monome as a Max MSP patch and subsequently ported to [norns](https://github.com/tehn/mlr). MLR has had many generations and was one of the original instruments implemented for the grid interface, as evidenced by this great video of tehn [performing on a grid prototype in 2007](https://hyper8.monome.org/tehn-with-monome-prototype/). In a way that is relatively unique to electronic instruments, MLR also has several virtuoso instrumentalists who have spent years learning its ins and outs such as [Daedelus who you can see absolutely shredding in this KEXP video](https://www.youtube.com/watch?v=Z_zIvFYQWig)

MLRws is my own six-track, grid-optional spin on MLR that works within the constraints of the Workshop Computer and also gave me an oppotunity to demonstrate a few things that I hadn't tried yet on the Computer and provide example code for these things, namely:

- Sample storage, recording, and playback using the on-card flash. This allows busting out of those goldfish-style time limits: on the 16 MB program card a track holds almost a minute of mono audio.

- Since 2.0, audio is stored as plain 12-bit PCM at 32 kHz, in true stereo. Up to 1.3.x MLRws stored [ADPCM](https://en.wikipedia.org/wiki/Adaptive_differential_pulse-code_modulation) (4 bits per sample, then 6 bits from 1.3.0), the same tech that Brian Dorsey's excellent [Backyard Rain](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/42_backyard_rain) card uses for playback. ADPCM has compression, saturation, and noise-removal characteristics that I kind of love the sound of, but plain PCM is cleaner, especially when you overdub, and it needs no encoder in the audio loop, which leaves room for six stereo tracks.

- USB Serial host-mode communication with a monome or DIY grid device via the monome mext [serial protocol](https://monome.org/docs/serialosc/serial.txt). You plug a grid right into the front of the computer. I'm hoping that the code for this problems can be leveraged to create more cards that have grid interfaces. [There is a detailed monome device protocol api doc here for those interested](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/grid-api.md)

## Firmware and track lengths

MLRws Stereo needs a 16 MB program card. Flash `UF2/MLRws-Stereo-16MB-2.0.1.uf2`:

| Program card | Firmware | Mono track at 1× | Stereo track at 1× |
|---|---|---|---|
| 16 MB | `MLRws-Stereo-16MB-2.0.1.uf2` | 49.1 s | 24.5 s |

Recording slower than 1× (on the grid's REC page or in the sample manager) trades fidelity for time: at 0.25× a track holds four times as long (196.3 s mono).

The firmware checks the size of the flash chip at power-up. Flashed onto a 2 MB card by mistake, it refuses to write tracks: recordings, copies and sample-manager uploads are refused, so it can never write over the firmware. For the 2 MB card, use [MLRws Mono](../116_MLRws_Mono).

## Changelog

### MLRws Stereo 2.0.1 compared with MLRws 1.2.1

- **Program card:** 16 MB only (1.2.1: the stock 2 MB card). On a 2 MB card the firmware refuses to write tracks, and the bundled web app warns when it connects.
- **Track format:** 12-bit PCM at 32 kHz, mono or true stereo (1.2.1: 4-bit ADPCM, mono, at 24 kHz). Up to 49.1 s mono or 24.5 s stereo per track at 1x (196.3 s mono at 0.25x). Tracks and settings from earlier firmware load empty and start from the defaults.
- **Stereo input mode** (the default): Audio In 1 is a track's left channel and Audio In 2 its right; col 0 is the only arm key, and on 16-wide grids col 1 sets the track's balance. With one input plugged a take is mono from that input. **Dual mono mode** (hold the switch Down at power-up to swap): mono takes from the input picked with the arm keys, with pan, pan mode and the hop, as in 1.2.1, plus A+B (both inputs summed, on both outputs).
- **Crash-safe recording:** six tracks plus a hidden spare slot. Takes, copies and overdub passes go to the spare first and replace a track only once complete, so a power cut keeps the last complete take or pass.
- **Direct record flow** (the new default): tap an arm key to record; an empty track listens and starts by itself when the input passes about -45 dBFS. The arm-then-switch flow is still there (Switch flow).
- **Overdub** (16-wide grids): layer the input onto a playing track, mono or stereo, with a dub level for the old audio. A pass records on every loop while you keep recording.
- **Input monitor switch:** on (the default) or off; it runs at 32 kHz.
- **Filter:** slots at 600 Hz, 1.5 kHz, 4 kHz, 8 kHz and open; every track starts at 8 kHz. Both audio inputs are DC-blocked.
- **Sample manager bundled** (`web/`, the Web Editor button): reads and writes 2.0 and MLRws Mono 1.3.x cards, uploads and downloads stereo WAVs, and shows the card's firmware, format and flash size on connect.

### 2.0.1

- **Filter:** a 3-pole ladder (−18 dB/octave, was 4-pole) with slots at 100 Hz, 400 Hz, 1.5 kHz, 5 kHz and open (was 600 Hz to 8 kHz), so the darkest slot nearly closes the track. The cutoff glides 50 ms per key (was 500 ms). Saved filters, and the filter steps in saved patterns and recalls, move to the nearest new cutoff.
- **Knob Main is the filter knob while you hold a reverse key**, and it picks values up instead of jumping: after the grid, a pattern or a recall moved the volume (or the knob was setting a filter), nothing changes until the knob reaches the current value. While you turn it, a pattern's or recall's volume step doesn't take the volume away.
- **Knob Main is the track level knob while you hold a balance key** (col 1, stereo mode, 16-wide grids): any level from silent to +3 dB, not just the five mixer slots, with the same pickup. The exact level is saved, and goes into patterns and recalls.
- **Mono takes key** (bottom row col 10, stereo mode, 16-wide grids): lit = new recordings sum Audio In 1 and Audio In 2 into one mono channel, played at the centre, twice as long as a stereo take; dim = stereo, as before. Saved.
- **Clock**: always running: internal, or following Pulse In 1 when clock pulses come in there (auto, the default). Tap the last key of the grid's bottom row to turn its outputs on or off: Pulse Out 1 gives 16th notes (4 pulses per beat), Pulse Out 2 a reset pulse as they go on (playing tracks jump to their start). Hold the key to see the tempo on the grid, and turn Knob Main to move it from where it is (40–240 BPM, about 1 BPM per small step, 128 BPM per full turn). Hold it and tap the monitor key to divide Pulse Out 1: every 16th, every 8th (/2) or every beat (/4). Hold it and tap the key to its left to switch the source between auto (Pulse In 1 = clock in 16ths, Pulse In 2 = reset, internal when no pulses come) and internal only. Saved.
- **Sync** (the bottom row's col 14): recordings start and stop on bars (whole bars long, at most the longest that fits), CUT presses land on 16th notes, play keys on beats, and patterns are whole beats. Saved.
- **Settings keys on the bottom row**: the top row is back to the MLRws 1.2.1 layout (REC, CUT, patterns, recalls; DELETE now on the top-right key, col 15), and every setting added since then sits at the right end of the bottom row. 16-wide grids: col 15 clock, col 14 sync, col 13 monitor, col 12 record mode, col 11 record flow, col 10 takes. 8x8 grids: col 7 clock, col 6 sync, col 5 monitor, col 4 record flow. A tap (shorter than half a second) toggles the setting; holding the key writes its name and value across the track rows. The volume keys are cols 0–9 (cols 0–3 on 8x8). DELETE + REC still toggles the monitor.

### 2.0.0

**Breaking change: 2.0 can't read tracks or settings from 1.3.x or earlier firmware.** The track format and the flash layout have changed, so after the update every track loads empty and your settings, patterns and recalls start from their defaults. To keep your tracks, download them as WAVs with the [bundled sample manager](#sample-manager-web-app) *before* you flash 2.0 (it reads 1.3.x cards), then upload them again afterwards.

- **Six true stereo tracks.** Every track can hold two channels: Audio In 1 is its left channel and Audio In 2 its right, played on Audio Out 1 and Audio Out 2. Each track keeps its own cuts, loops, speed, reverse, level, balance, filter and overdub. With only one input plugged when you arm a track, the recording is mono from that input instead, and a mono track holds twice as long as a stereo one.
- **12-bit PCM at 32 kHz**, no codec. Tracks are stored at 32 kHz (up from 24 kHz), and the input monitor runs at 32 kHz too.
- **Two input modes: stereo (the default) and dual mono.** Hold the switch **Down** while the Computer powers up to swap them; the mode is saved, so later power-ups keep it. At every power-up the card LEDs show the mode for about a second: all six lit = stereo, left and right columns flashing in turn = dual mono.
  - **Stereo**: one arm key per track (col 0) on every grid. On 16-wide grids col 1 is the track's **balance** key: hold it and pick the balance on the mixer keys, like the filter on the reverse key. At the centre a stereo track plays both channels at full level. CV In 1 offsets the balance.
  - **Dual mono**: each recording is mono from one input, picked with the arm keys as in 1.2.1 (col 0 = Audio In 1, col 1 = Audio In 2; both keys = A+B on 16-wide grids), with pan mode and the hop on both arm keys. (MLRws Mono 1.3.x instead records both inputs summed, and its arm keys pick the output.)
  - Tracks keep their own format: a stereo track plays in stereo in either mode.
- **Seven flash slots: six tracks and a spare.** A new recording (or a copy) is written into the erased spare slot, and only when it's complete does it replace the track's audio. The old slot then becomes the spare and is erased in the background (with erase suspend) while playback carries on. If the power goes out mid-recording, the track comes back with its previous audio. A new take waits until the spare is erased; the arm key flickers fast meanwhile, as while the last take is written.
- **Overdub passes land in the spare slot too**, so a power loss during an overdub keeps the last complete pass. **An overdub records every loop**, mono and stereo, as in 1.3.x: the next pass starts at the loop point right after the last one, while the card erases the flash it is about to write in big blocks with erase suspend.
- **Built for the 16 MB program card** (see [Firmware and track lengths](#firmware-and-track-lengths)).
- **A grid plugged straight into the Computer no longer freezes.** In grid mode (USB host) the card now starts only the USB host stack. Before, the device stack started on the same port too, and its interrupt handler could stop core 1 for good: the grid went dark while audio played on.
- **A crash reboots the card instead of freezing it.** If the firmware ever crashes, the Computer restarts within about four seconds and keeps a record of what happened for debugging. It first lets any flash erase in progress finish, so it never comes back up in the USB bootloader instead.
- **The sample manager comes with the firmware.** The copy in [`web/`](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/117_MLRws_Stereo/web) reads and writes both 1.3.x cards (6-bit ADPCM) and 2.0 cards (12-bit PCM), detects the card's firmware version, track format and flash size, and uploads and downloads stereo tracks as stereo WAVs.

All of it is in the [grid docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/grid.md), the [gridless docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/gridless.md) and the [sample manager docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/sample-manager.md).

#### Changes from MLRws Mono 1.3.x

- Track format: 12-bit PCM, mono or stereo, at 32 kHz (1.3.x: 6-bit ADPCM, mono, at 24 kHz). Tracks from 1.3.x don't load.
- Flash layout: six tracks plus a spare slot, sized for the 16 MB card (1.3.x: six fixed 312 KB tracks). Settings, patterns and recalls from 1.3.x don't load.
- Maximum time per track at 1×: 49.1 s mono / 24.5 s stereo on the 16 MB card (1.3.x: 17.5 s mono on a 2 MB card).
- Recordings and overdub passes are crash-safe: a take replaces a track only once it is all in flash.
- Stereo input mode (new default): one arm key per track, col 1 sets the balance on 16-wide grids, no hop. Dual mono mode keeps pan mode, the hop and A+B; its arm keys pick the input (1.3.x: both inputs summed, the arm keys pick the output).
- Overdubs record every loop, mono and stereo, as before.
- Filter: a 3-pole ladder (−18 dB/octave; 1.3.x: 4-pole) with slots at 100 Hz, 400 Hz, 1.5 kHz, 5 kHz and open (1.3.x: 600 Hz to 8 kHz), so the darkest slot nearly closes the track. The cutoff glides 50 ms per key (1.3.x: 500 ms).
- Gridless mode with both inputs plugged records a stereo track in stereo input mode (A+B in dual mono mode, as in 1.3.x).
- The bundled sample manager handles 1.3.x and 2.0 cards. The hosted web app doesn't support 1.3.x or 2.0 yet.

### 1.3.0

These notes are kept from the 1.3.x line (now [MLRws Mono](../116_MLRws_Mono), where the 1.3.1 to 1.3.3 fixes are listed), which 2.0 builds on. In 2.0 the 1.3.0 grid input (both inputs summed, the arm keys pick the output) is replaced by the stereo and dual mono input modes.

**Breaking change: 1.3.0 couldn't read tracks recorded with earlier firmware.** After the update every track loaded empty; settings carried over. The [bundled sample manager](#sample-manager-web-app) supports 1.3.x cards.

- Cleaner audio: tracks are stored as 6-bit ADPCM (up from 4-bit), with less hiss, and every track's filter starts at 8 kHz, which takes the top off what hiss is left. The maximum time per track is 17.5 s.
- Both audio inputs are DC-blocked, and recordings are checked as they are written to flash.
- Grid recordings take Audio In 1 and Audio In 2 summed; the arm keys pick the output (Out 1, Out 2 or both).
- Direct record flow (the default): tap an arm key to record, as on mlr/mlre for norns. An empty track listens and starts on its own when the input passes −45 dBFS. Tapping the next row stops the take and arms that row in one press.
- Overdub (16-wide grids): layer the input onto a playing track, with a dub level for the old audio. In Replace mode (dual mono), the arm key of the other output on a mono track with audio overdubs it and moves it there.
- Input monitor on/off: row 0 col 15 on 16-wide grids, or DELETE + REC.
- Filter slots are now 600 Hz, 1.5 kHz, 4 kHz, 8 kHz and open.

### 1.2.1 (official MLRws, by Dune Desormeaux)

- Tracks are stored at 24 kHz, which doubles the maximum time per track. The first time you boot 1.2.1, samples from earlier versions are converted automatically (the LEDs show progress). This is one-way, so don't go back to 1.1.x afterwards or your samples will play at the wrong speed.
- Settings save themselves to the card a few seconds after you change them.
- Fixes for 2021-era grids.
- Per-track pan. Hold both arm keys on a REC page row to place a track anywhere between Audio Out 1 and 2, or tap the other side's arm key to hop a hard-panned track across. Pan moves glide.
- Per-track low-pass filter, a 4-pole ladder in the Moog style (2.0: 3-pole). Hold a track's reverse key and use the mixer keys to pick the cutoff. It glides too, and you can hold several rows at once.
- CV In 1 offsets pan and CV In 2 sets the filter cutoff (or rotates the whole recording, if you prefer). Each one can follow the last track you touched or any set of tracks you choose.
- Gridless mode plays every track with the pan and filter you last set on the grid.
- The sample manager gets pan and filter controls, previews them, and has a new settings box for the CV inputs.

Everything is in the [grid docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/grid.md) and [sample manager docs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/sample-manager.md).

## Known limits

- A stereo overdub has a budget: core 1 reads every playing track from
  flash, writes the overdub and erases ahead of it. With roughly nine
  stereo tracks' worth of playback on top (a track at 4x counts 4, a mono
  one half, the overdub track 1), with patterns cutting, the overdub can
  fall behind. It then ends where it got to and keeps what it wrote, and a
  fast track can drop out for a few milliseconds.
- Under that load a cut can wait a little over 20 ms in silence, and a
  record-mode light on the grid can take more than 0.3 s to follow its key.

## Sample manager web app

You are going to need source materials on your MLRws travels. It is totally possible to record your own sounds via the audio input(s) on the module but you may also want to upload samples from your (non-workshop) computer. For this there is a basic web app.

**For 2.0, use the copy that comes with the firmware, in [`web/`](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/117_MLRws_Stereo/web): it is the Web Editor button on this card's page.** The [hosted web app](https://dessertplanet.github.io/MLRws-web/) still writes the 4-bit tracks of 1.2.1 and doesn't support 1.3.x or 2.0 yet. The bundled app is three static files, so you can also serve them from `localhost` (`python3 -m http.server 8000` in the `web` folder) and open it in Chrome or Edge. [Running the bundled app](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/sample-manager.md#running-the-bundled-app) has the details.

When it connects, the app reads the card's firmware version, track format (12-bit PCM on 2.0, 6-bit ADPCM on 1.3.x, 4-bit ADPCM on 1.2.x and earlier) and, on 2.0, the flash layout, and encodes your audio to match. A stereo file uploads as a stereo track and a stereo track downloads as a stereo WAV. There is a variable resampling/recording speed (equivalent to recording in grid mode at slower-than-1x) allowing you to trade fidelity for more maximum sample time per track: at 0.25x four times the 1x time.

Via the grid it is possible to record at faster than 1x but **you will encounter potentially interesting weirdness**- only recommended if you like strange digital noise. The resampling trips over itself and encodes who-knows-what.

[Detailed sample manager docs are here](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/sample-manager.md)

## Modes

MLRws has several modes of operation that are all determined by what is connected to the computer when it powers up. Each one has a subtly different startup LED animation so that you can tell what mode you're in.

Note that MLRws does NOT use [iii](https://monome.org/docs/iii), and any grid device should work. If you find your device does not work then please file a GitHub issue!

### Grid mode (USB host)

![grid_host_mov](docs/images/Grid_host.mov)

[Detailed grid docs are here](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/grid.md)

The primary mode of MLRws is USB host with a grid device connected. This mode will be on you power-on the Workshop Computer (and/or system) with a grid plugged directly into the Computer via the USB-C port. Depending on your grid version you may need a specialized cable for this- older FTDI grids with USB Mini ports were tested using [this cable](https://www.amazon.com/dp/B00UUBS0SS?ref=ppx_pop_mob_ap_share) from amazon.

Note that the Workshop Computer determines whether it is in USB Host or USB Device mode when the module powers-on. so you may need to power-cycle your system to get into USB Host mode so that Computer can communicate with your grid.

### Grid mode (USB device)

![grid_device_mov](docs/images/Grid_device.mov)

In order to support the broadest-possible range of grid devices, MLRws has a Grid-interaction mode that uses exactly the same protocol as the host-mode but allows a different usb host. The primary use case for this would be using a norns device as a host running the midigrid mod that allows you to use alternative grid controllers. To do this you will also need my purpose-built [gridproxy](https://github.com/dessertplanet/gridproxy) mod, that passes grid device traffic over to the Workshop Computer. install the mod from maiden with `;install https://github.com/dessertplanet/gridproxy` and then restart norns.

Once you have your devices communicating, everything else is identical to the USB host grid mode. [The detailed grid doc applies here too.](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/grid.md)

### Gridless mode (no USB device required)

![gridless_mov](docs/images/Gridless.mov)

I wanted to make MLRws fun even for folks who don't have a grid- and also thought it would be interesting to design an interface for 6 tracks of audio using only the things on the Computer panel. For this I consulted the discord community and some very wild ideas came in! Where this mode landed is something like if a minimal MTM Radio Music (thanks Tom!) and a Make Noise RxMx had a baby. It's weird and modulatable and fun! Oh and of course it has a built in Turing Machine since that is of the Workshop idiom (thanks again Tom!)

[Detailed gridless docs are here](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/gridless.md)

## Credits / Thank yous

A huge thank you to [tehn](https://nnnnnnnn.co) for the original MLR, the norns version of which MLRws is the closest sibling, for open sourcing the serial protocol used by grid and arc devices, and for your encouragement and support on this project.

Thank you to [Tom Whitwell](https://github.com/tomwhitwell) for the Workshop Computer and System, as well as Radio Music and Turing Machine that influenced the gridless mode.

Thank you to **Chris Johnson** for the ComputerCard framework on which this is built as well as explaining many many things to me.

Thank you to **Brian Dorsey** for proving that ADPCM is a cool option with his excellent Backyard Rain card.

Thank you to the many members of the Workshop Computer discord for their feedback, testing, time, ideas and patience! In no particular order, thank you to **@emho**, **@q*ben**, **@TSG**, **@philmillman**, **@gnomon**, and **@eclectics**.

Thank you to [Tyler Etters](https://github.com/tyleretters) for his excellent [GridStation](https://tyleretters.github.io/GridStation/) tool that was used heavily in the production of docs for MLRws.

Thank you to [Daedelus](https://www.instagram.com/daedelus/) for fielding my cold-message on instagram and providing some feedback on an early MLRws video. They are also responsible for the cool video in the intro.
