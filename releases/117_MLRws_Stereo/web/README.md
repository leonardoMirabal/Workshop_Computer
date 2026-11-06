A web app companion to [MLRws Stereo](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/117_MLRws_Stereo#readme) 2.0, which also handles cards running [MLRws Mono](https://github.com/TomWhitwell/Workshop_Computer/tree/main/releases/116_MLRws_Mono#readme) 1.3.x and MLRws 1.2.x and earlier. Full web app docs [here](../panels/sample-manager.md).

## Origin

This is the MLRws sample manager from
[`dessertplanet/MLRws-web`](https://github.com/dessertplanet/MLRws-web), commit
`1cdc0d3`, by the author of the MLRws firmware, licensed GPL-3.0 (see
`LICENSE`). The import commit holds it unchanged; the changes after it add the
track formats of firmware 1.3.0 and 2.0:

| Firmware      | Track magic | Format                         | Rate at 1x |
|---------------|-------------|--------------------------------|------------|
| 1.1.x         | `MLR4`      | 4-bit IMA ADPCM, mono          | 48 kHz     |
| 1.2.x         | `MLR4`      | 4-bit IMA ADPCM, mono          | 24 kHz     |
| 1.3.x         | `MLR6`      | 6-bit ADPCM, mono, keyframes   | 24 kHz     |
| 2.0           | `MLRP`      | 12-bit PCM, mono or stereo     | 32 kHz (reported) |

The app picks the format from the card's info header: firmware 2.0 reports
`CODEC PCM12 RATE <Hz> MAXCH <n>` there, plus the flash layout
(`FLASH <MB> CHIP <MB> SLOTS <n> SLOTBYTES <bytes> MAXFRAMES <n>`: the
build's layout, the chip the firmware read at power-up, the slots), so the
app follows the card's flash layout; older firmware doesn't, so its version
decides. Downloads are decoded by the magic in the track header.

The card line under the status names what is connected: the product by its
track format (`MLRP` MLRws Stereo, `MLR6` MLRws Mono, `MLR4` MLRws 1.2.x),
the version, the card size (2.0 reports the chip as `CHIP`, earlier 2.0
test builds only their build's `FLASH`; 1.x firmware doesn't report one and
uses the first 2 MB of any card), the format and the
longest track. Before anything goes to the card, the app checks the track
against it (`checkUpload` in `codecs.js`): it must be in the card's own
format, fit its track slot, have no more channels than the card plays, and
have a header that matches the data; anything else is refused. A card whose
info header names a track format the app doesn't know gets no uploads.

A 16 MB MLRws Stereo build on a 2 MB card says `FLASH 16 CHIP 2` and refuses
every upload with `ERR`: the app shows the Card line in red on connect
(`2 MB program card with the 16 MB MLRws Stereo firmware: use a 16 MB card,
or MLRws Mono`) and `checkUpload` refuses every upload before sending. A
build without `CHIP` reports only `FLASH 16`; its `ERR` is then explained
after the fact.

## Files

- `index.html`, `MLRws.js`: the app (UI, Web Serial protocol).
- `codecs.js`: the track formats (encoders, decoders, headers, info-header
  parsing, WAV). No DOM, so Node can load it too.
- `test/run-tests.js`: checks `codecs.js` against the firmware sources
  (builds `test/fw_harness.c` with `cc` around both `mlr.h` files), then runs
  `test/app-smoke.js` (the app in a stub DOM) and `test/card-detect.js`.
  Plain Node, no packages:

  ```
  node releases/117_MLRws_Stereo/web/test/run-tests.js
  ```

- `test/card-detect.js`: the app connects, in a stub DOM, to each firmware's
  own sample manager (`device_mode.c` and `mlr.c` of `15_MLRws`,
  `116_MLRws_Mono` and `117_MLRws_Stereo`, built for the host by
  `test/emu/`) booted from flash images that firmware's engine recorded: 2 MB
  1.2.1, 2 MB and 16 MB Mono 1.3.1, 16 MB and 2 MB Stereo 2.0.0 (with the
  7-slot spare map), erased cards, damaged headers, and the 16 MB build on a
  2 MB card (`CHIP 2`: the Card line is red on connect). For each it checks
  what the app calls the card, that the tracks load, that an upload lands
  and reads back, and that unsafe uploads are refused before a byte is sent.

## Running it locally

Web Serial needs Chrome, Edge or another Chromium browser, and a secure page:
`http://localhost` counts, a `file://` page does not. From this folder:

```
python3 -m http.server 8000
```

then open <http://localhost:8000/>.
