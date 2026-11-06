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
(`FLASH <MB> SLOTS <n> SLOTBYTES <bytes> MAXFRAMES <n>`), so the app follows
the card's flash layout; older firmware doesn't, so its version
decides. Downloads are decoded by the magic in the track header.

## Files

- `index.html`, `MLRws.js`: the app (UI, Web Serial protocol).
- `codecs.js`: the track formats (encoders, decoders, headers, info-header
  parsing, WAV). No DOM, so Node can load it too.
- `test/run-tests.js`: checks `codecs.js` against the firmware sources
  (builds `test/fw_harness.c` with `cc` around both `mlr.h` files), then runs
  `test/app-smoke.js` (the app in a stub DOM). Plain Node, no packages:

  ```
  node releases/117_MLRws_Stereo/web/test/run-tests.js
  ```

## Running it locally

Web Serial needs Chrome, Edge or another Chromium browser, and a secure page:
`http://localhost` counts, a `file://` page does not. From this folder:

```
python3 -m http.server 8000
```

then open <http://localhost:8000/>.
