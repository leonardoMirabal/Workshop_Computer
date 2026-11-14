# Sample manager

The MLRws sample manager is a tiny web app that runs in your browser and talks
to the Workshop Computer over USB-serial. You use it to upload audio files
from your (non-Workshop) computer onto the card, pull recordings *off* the
card as WAVs, audition or clear individual tracks, and trim/select regions
before upload. It is the simplest way to put curated source material on the
card without having to play it into the audio input.

> **Use the app bundled with this firmware.** Firmware 2.0 stores tracks as
> 12-bit PCM, which the hosted app below doesn't know yet (it writes the
> 4-bit ADPCM tracks of 1.2.1). The copy in [`web/`](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/117_MLRws_Stereo/web) reads and writes
> every format: 12-bit PCM for 2.0, 6-bit ADPCM for 1.3.x, 4-bit ADPCM for
> 1.2.x and earlier. See [Running the bundled app](#running-the-bundled-app).

- Bundled web app: [`releases/117_MLRws_Stereo/web/`](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/117_MLRws_Stereo/web)
- Hosted web app (firmware 1.2.1 and earlier; it doesn't support 1.3.x or 2.0): <https://dessertplanet.github.io/MLRws-web/>
- Original source: [`dessertplanet/MLRws-web`](https://github.com/dessertplanet/MLRws-web) (the bundled copy is commit `1cdc0d3` plus the new formats)

## Running the bundled app

The app is three static files (`index.html`, `MLRws.js`, `codecs.js`); it
needs no build and no install, only a local web server. Web Serial works only
in a Chromium-based browser (Chrome, Edge, Brave, ...) and only on a secure
page: `http://localhost` counts, a page opened straight from disk
(`file://`) does not.

1. In a terminal, from the repository:

   ```
   cd releases/117_MLRws_Stereo/web
   python3 -m http.server 8000
   ```

2. Open <http://localhost:8000/> in Chrome or Edge and follow
   [Getting connected](#getting-connected).

Any other static server on `localhost` or an `https://` host works too.

![MLRws sample manager](https://raw.githubusercontent.com/TomWhitwell/Workshop_Computer/main/releases/117_MLRws_Stereo/docs/images/web.png)

## Getting connected

1. Power-cycle the Workshop Computer into a **USB-device** mode. The easiest
   path is to power up with nothing else plugged into the Computer's USB-C
   port. MLRws comes up in [Gridless mode](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/gridless.md) and will transition
   to sample-manager mode automatically once the web app connects. (If you
   power up *while already plugged into your host computer*, MLRws can also
   boot straight into sample-manager mode.)
2. Plug the Computer into your laptop/desktop with USB-C.
3. Open the web app, click **Connect**, and pick the Computer's serial port
   from the browser prompt. The status line will report `Connected`, and then read
   each existing track from the card so you can see and audition them.

> [!NOTE]
> This web app requires the Web Serial API to communicate with the WS computer, so a Chromium-based browser is required. [Details below](#browser-and-web-serial-caveats)

## What you see per track

For each of the six tracks the app shows:

- A **Speed** dropdown. See [Record speed and length](#record-speed-and-length).
- With firmware 1.2.1 or later, a **Pan** slider (L6 through C to R6) and a
  **Filter** dropdown (100 Hz, 400 Hz, 1.5 kHz, 5 kHz, open with firmware
  2.0 and Mono 1.3.4; 600 Hz to 8 kHz, open with 1.3.0–1.3.3; 250 Hz to
  4 kHz, open with 1.2.1). These set the
  same per-track pan and low-pass filter as the grid's REC page, and **Preview**
  plays through them. Older firmware shows a **Channel** selector instead (see
  [Audio format](#audio-format)).
- A **CV output** toggle for tracks that already contain audio. Empty tracks
  always send CV1 pitch, gate CV2, and drive pulse outputs from CUT-page grid interactions on their row;
  populated tracks default to off until enabled here. The toggle is disabled
  while the web app is disconnected.
- A **waveform** view with the current crop selection drawn in blue.
- The action buttons described below.
- A small info line showing the current selection length, the maximum length
  at the chosen speed, (for tracks that were originally recorded on the
  Computer panel) the speed they were recorded at (e.g. `rec 0.5×`), and the
  track's storage format (e.g. `12-bit PCM 32 kHz mono`). The bottom-right
  corner shows the card's firmware version and format, and on 2.0 the card's
  flash size (the chip the firmware found at power-up) and the longest mono
  track it holds.

The **Card** line under the status names the connected card, e.g.
`MLRws Stereo 2.0.0 · 16 MB card · 12-bit PCM 32 kHz, mono or stereo · up to
49.1 s per track (24.5 s stereo)` or `MLRws Mono 1.3.3 · card size not
reported (this firmware uses 2 MB of any card) · 6-bit ADPCM 24 kHz, mono`.
The app only uploads tracks in that card's own format and length: a track
that doesn't fit is refused before anything is sent. A track whose header is
damaged shows as unreadable; the other tracks still load, and uploading or
clearing replaces it. The 16 MB MLRws Stereo firmware on a 2 MB card refuses
every upload; it tells the app the chip size, so on connect the Card line
turns red (`2 MB program card with the 16 MB MLRws Stereo firmware: use a
16 MB card, or MLRws Mono`) and the app sends no uploads. (Earlier 2.0 test
builds don't report the chip: there the card refuses the upload and the app
then says why.)

You can load source audio by clicking **Load Audio** to pick a file, or by
**dragging an audio file straight onto the track row**. Both work the same
way and accept whatever the browser can decode (WAV/AIFF/MP3/FLAC/etc.).

## Waveform interaction

The app runs a transient detector on every loaded file and draws each
transient as a small tick on the waveform. The transients become **sector
boundaries** for selection:

- **Click** a sector to select just that sector as the crop region.
- **Click-and-drag** across the waveform to expand the selection to all
  sectors between the start and end of the drag.
- **Right-click** anywhere on the waveform to add a manual sector boundary at
  that position (useful if the auto-detected transients miss a cut point).

When you change the Speed dropdown while a long file is loaded, the app will
snap the end of the crop to the nearest transient before the per-speed length
limit (or hard-clamp if no good transient is available).

## The action buttons

- **Load Audio**: open a file picker. (Drag-and-drop onto the row works too.)
- **Upload**: resample the current selection to the card's rate at the
  chosen record speed, encode it in the card's track format (see
  [Audio format](#audio-format)) and write it to the card for this track.
  Replaces any existing audio. Loaded source files are peak-normalized before
  upload and preview.
- **Download**: read whatever is currently on the card for this track,
  decode it, and save it as `trackN.wav` via your browser's download flow
  (16-bit, at the rate the track was recorded at; a stereo track saves as a
  stereo WAV).
- **Crop**: commit the current crop selection to the audio buffer in the
  browser (a destructive trim of the *working* file, not the card). Useful
  for refining the selection before re-cropping or uploading.
- **Clear**: erase this track on the card. The browser will ask you to
  confirm first.
- **Preview**: play the current track buffer through your laptop's audio
  output using Web Audio, encoded exactly the way it would be uploaded, with
  a playhead drawn on the waveform. With firmware 1.2.1 or later it's panned
  and filtered the way the card will play it (the filter's response matches
  the card's; only its soft saturation on very loud input is left out). The button becomes **Stop** while
  playing; preview loops until you stop it. Changing the speed while playing
  automatically re-starts the preview at the new setting.

## Card settings

With firmware 1.2.1 or later, a settings box above the tracks sets how the
card's CV inputs behave in grid mode (see [CV inputs](https://github.com/TomWhitwell/Workshop_Computer/blob/main/releases/117_MLRws_Stereo/panels/grid.md#cv-inputs)):

- **CV In 1**: pan offset. Tick **last touched** to follow the last track row
  you pressed on the grid, or tick any set of tracks 1–6 to offset them all.
- **CV In 2**: choose **Filter cutoff** or **Rotation**, then which tracks it
  acts on, the same way as CV In 1. In rotation mode, **range** sets how far
  +5 V turns the recording (1–100% of the track).

Changes reach the card straight away and are saved to flash when the card
leaves sample-manager mode.

## Record speed and length

The Speed dropdown controls the **record speed** the audio is encoded at, in
the same sense as recording on the grid mode REC page. Slower record speeds
fit more seconds onto the card in exchange for fidelity (a lower sample
rate). The options are **0.25×**, **0.5×**, **0.67×** and **1×**
(default).

Maximum length per track at each speed (the dropdown shows the figure for
the connected card and the loaded file):

| Record speed | 2.0 mono | 2.0 stereo | 1.3.x | 1.2.1 |
|--------------|----------|---------|--------|---------|
| 1x           | 49.1 s   | 24.5 s  | 17.5 s | 26.3 s  |
| 0.67x        | 73.6 s   | 36.8 s  | 26.2 s | 39.3 s  |
| 0.5x         | 98.1 s   | 49.1 s  | 35.0 s | 52.6 s  |
| 0.25x        | 196.3 s  | 98.1 s  | 70.1 s | 105.1 s |

(2.0 at 32 kHz on the 16 MB card: 49.07 s mono and 24.53 s stereo at 1x. A
stereo track holds half as many frames as a mono one. 1.3.x (MLRws Mono) and
1.2.1 on a 2 MB card. See [Audio format](#audio-format) for stereo uploads.)

When recording
on the Computer panel itself (grid mode REC page) you can pick faster-than-1×
speeds too. Those tracks will still be displayed and downloadable here, but
the dropdown for uploads is capped at 1× because going faster doesn't give
you anything useful for a pre-prepared sample.

## Audio format

Each track is a 4 KB header sector followed by the packed audio. The format
depends on the firmware, and the app picks it from what the card reports when
it connects:

| Firmware | Header magic | Audio | Rate at 1× |
|----------|--------------|-------|------------|
| 2.0      | `MLRP`       | 12-bit PCM, no codec: sample *n* at bit 12*n*, little-endian (two samples in three bytes). Mono, or stereo with frames stored L, R | 32 kHz (default build; the card reports its rate) |
| 1.3.x    | `MLR6`       | 6-bit ADPCM, four samples in three bytes, with a decoder keyframe every 1024 samples in the header | 24 kHz |
| 1.2.x    | `MLR4`       | 4-bit IMA ADPCM | 24 kHz (48 kHz before 1.2.0) |

A card only loads its own format: tracks written for another firmware load as
empty tracks. The app encodes exactly as the card's recorder does (the 6-bit
encoder is bit-identical to the firmware's), so an uploaded track sounds the
same as one recorded on the card, and **Preview** plays that encoded version.

12-bit PCM header fields: `sample_count` counts frames (a stereo frame is two
samples), `audio_bytes` is the packed size, and `channels` (1 or 2) takes the
place of the ADPCM keyframe count.

**Stereo.** The 2.0 firmware loads stereo tracks (it reports `MAXCH 2`): a
stereo file uploads as a stereo track (at half the mono length) and a stereo
track downloads as a stereo WAV. On the card a stereo track plays its left
channel on Audio Out 1 and its right channel on Audio Out 2, through its
balance. Firmware that reports `MAXCH 1` (earlier 2.0 builds) gets stereo
source files mixed down to mono, like before.

With firmware 1.2.1 or later, stereo source files are mixed down to mono (left + right) before encoding (except for the stereo uploads above), and each track's **Pan** places it between Audio Out 1 and Audio Out 2. A track's pan and filter are sent to the card along with each upload, so a fresh upload keeps the pan you set rather than jumping hard left.

With older firmware, each track has a Channel 1/2 selector instead; that selector chooses the stored output routing and, for multi-channel source files, which source channel is encoded. Channel 1 uses source channel 1, Channel 2 uses source channel 2 when present, and single-channel files can be assigned to either output channel.

Each populated track also has a **CV output** toggle. When it is enabled, touching CUT keys on that track row updates the CV1 pitch sample-and-hold, gates the CV2 ASR envelope, fires Pulse Out 1, and can hold Pulse Out 2 high as a gate. When it is disabled, the track still cuts and can be played normally, but it leaves the CV and pulse outputs unchanged. Empty tracks always update CV1 pitch, gate CV2, fire Pulse Out 1, gate Pulse Out 2 while held, and show the E-major keyboard guide; the pitch map runs left-to-right by semitone with guitar-like row tuning, and repeats on the bottom half of a 16-row grid. Once a track has audio, CV output defaults to off until enabled in the web app.

Uploading always writes only the selected track. With older firmware, use the Channel selector on stereo source files to choose whether source channel 1 or source channel 2 is encoded and which output channel the stored track uses.

## Serial transfer notes

The sample-manager protocol is framed so Web Serial packet boundaries do not matter:

- `I` returns a 32-bit little-endian metadata length followed by that many bytes of text metadata.
- `R <track>` returns a 32-bit little-endian track length, then streams the track blob in 1024-byte chunks. The browser acknowledges each chunk with `A`; the firmware sends `DONE\n` after the final acknowledged chunk.
- `P <track> <enabled>` updates the populated-track CV output setting.
- Firmware 1.2.1 adds settings commands. Each value byte has its top bit set
  (`0x80 | value`) so it can never be mistaken for the `X` resync, and each
  replies `OK\n` or `ERR\n`:
  - `G <0x80|percent>`: CV In 2 rotation range, 1–100%.
  - `M <0x80|mode>`: what CV In 2 drives: 0 = rotation, 1 = filter cutoff.
  - `C <0x80|input<<6|mask>`: the tracks CV In 1 (input 0) or CV In 2
    (input 1) act on; mask bit *t* = track *t*+1, 0 = last touched.
  - `N <track> <0x80|pan+6>`: a track's pan, −6 (hard Out 1) to +6 (hard Out 2).
  - `L <track> <0x80|slot>`: a track's filter, 0–4 (4 = open).

  The `I` metadata header reports these as `ROT <pct> CV2 LPF|ROT CV1M <mask> CV2M <mask>`,
  and each track line ends with its pan and filter slot.
- `W <track> <len32>` then `len` bytes writes a whole track blob (header
  sector + audio, at most `SLOTBYTES` on 2.0: 2316 KB on the 16 MB card;
  312 KB on 1.3.x and earlier); the card answers
  `OK\n` before the data and again after it, or `BUSY\n` / `ERR\n`. A 16 MB
  firmware running on a 2 MB card refuses every upload.
- The `I` metadata, in full (2.0):

  ```
  MLR1 <stored channels> FW <version> ROT <pct> CV2 LPF|ROT CV1M <mask> CV2M <mask> CODEC PCM12 RATE <Hz> MAXCH <n> FLASH <MB> CHIP <MB> SLOTS <n> SLOTBYTES <bytes> MAXFRAMES <n>
  T<t> <samples> <bytes> <field 3> <rec shift> <channel> <cv1> <rate mark> <pan> <lpf>
  ...
  END
  ```

  `CODEC PCM12 RATE <Hz> MAXCH <n>` is new in 2.0: the track format
  (`MLRP` 12-bit PCM), the stored rate at 1× in Hz, and the most channels
  per track the card loads (1 = mono only). `FLASH SLOTS SLOTBYTES
  MAXFRAMES` give the flash layout: the card size the firmware was built
  for (16 MB), the number of track slots (6 tracks and the spare, 7),
  the bytes per slot (an upload's whole length, header included, may not
  exceed it) and the longest track in mono frames (a stereo track holds
  half). `CHIP` is the card's flash chip in MB as the firmware read it at
  power-up (0 if the chip didn't answer); a `CHIP` smaller than `FLASH` is
  the 16 MB build on a 2 MB card, which refuses every upload. Earlier 2.0
  test builds don't send `CHIP`. Earlier firmware doesn't send
  these tokens; the app then goes by the version (1.3.x: 6-bit ADPCM at
  24 kHz, 1.2.x: 4-bit ADPCM at 24 kHz). Parsers that look tokens up by name,
  as the app always has, read both. On a track line, `<samples>` counts
  frames and `<field 3>` is the channel count on 2.0; on 1.3.x and earlier it
  is the keyframe count.

The web app remembers the selected serial port during the current browser session and attempts to reconnect automatically after a USB disconnect. During reconnect it clears the displayed track buffers first, then repopulates them from the card once sync succeeds.


## Browser and Web Serial caveats

The app talks to the Computer via the [Web Serial API], which is not as
universally supported as the rest of the web. Things to know:

- Use a **Chromium-based browser**: Chrome, Edge, Brave, Opera, Arc, etc.
  **Firefox and Safari do not support Web Serial** as of this writing and
  the Connect button will do nothing useful there.
- Only **one tab** can hold the serial port at a time. If a previous tab is
  still connected (or a different app like the Arduino IDE is), you'll need
  to close it before connecting.
- On Linux, your user typically needs to be in the `dialout` (or `tty`) group
  to access serial devices. macOS and Windows generally work out of the box.

[Web Serial API]: https://developer.mozilla.org/en-US/docs/Web/API/Web_Serial_API
