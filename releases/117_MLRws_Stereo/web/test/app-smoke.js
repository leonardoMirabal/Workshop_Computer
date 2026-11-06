#!/usr/bin/env node
/*
 * Smoke test of MLRws.js itself (not just codecs.js): loads index.html's two
 * scripts into a Node vm with a stub DOM, feeds cmdInfo() the info frames of
 * a 1.3.0 and a 2.0 card, and checks the format it picks, the upload blob it
 * builds and how it decodes that blob back. No browser, no serial port.
 *
 *   node releases/117_MLRws_Stereo/web/test/app-smoke.js
 */
'use strict';

const fs = require('fs');
const path = require('path');
const vm = require('vm');

const WEB = path.resolve(__dirname, '..');
let failures = 0, passes = 0;
function check(cond, msg) {
  if (cond) passes++;
  else { failures++; console.log('  FAIL ' + msg); }
}

// ---- minimal DOM ----
function fakeElement(id) {
  const el = {
    id, textContent: '', value: '', hidden: false, checked: false, disabled: false,
    innerHTML: '', style: {}, dataset: {}, clientWidth: 800, clientHeight: 80,
    width: 0, height: 0,
    options: Array.from({ length: 8 }, () => ({ text: '' })),
    classList: { add() {}, remove() {}, toggle() {} },
    addEventListener() {}, appendChild() {}, click() {},
    getBoundingClientRect: () => ({ left: 0, width: 800 }),
    getContext: () => new Proxy({}, { get: () => () => {} }),
  };
  return el;
}
const elements = new Map();
const document = {
  getElementById(id) { if (!elements.has(id)) elements.set(id, fakeElement(id)); return elements.get(id); },
  querySelector(sel) { return document.getElementById('q:' + sel); },
  querySelectorAll() { return []; },
  createElement(tag) { return fakeElement('new:' + tag); },
  addEventListener() {},
};

class AudioBuffer {
  constructor({ length, sampleRate, numberOfChannels }) {
    this.length = length; this.sampleRate = sampleRate; this.numberOfChannels = numberOfChannels;
    this.duration = length / sampleRate;
    this._ch = Array.from({ length: numberOfChannels }, () => new Float32Array(length));
  }
  getChannelData(c) { return this._ch[c]; }
}

/* Web Audio: just enough for previewTrack */
class AudioContext {
  constructor({ sampleRate }) { this.sampleRate = sampleRate; this.currentTime = 0; this.destination = {}; }
  createBuffer(ch, len, rate) { return new AudioBuffer({ length: len, sampleRate: rate, numberOfChannels: ch }); }
  createBufferSource() { return { connect() {}, disconnect() {}, start() {}, stop() {} }; }
  createStereoPanner() { return { pan: { value: 0, setTargetAtTime() {} }, connect() {}, disconnect() {} }; }
  createIIRFilter() { return { connect() {}, disconnect() {} }; }
  close() {}
}

const ctx = {
  AudioContext,
  console, setTimeout, clearTimeout, TextEncoder, TextDecoder, Uint8Array, DataView, Promise,
  document, AudioBuffer,
  navigator: { serial: { addEventListener() {}, getPorts: async () => [] } },
  requestAnimationFrame() {},
  addEventListener() {},
  confirm: () => true,
};
ctx.window = ctx;
vm.createContext(ctx);
for (const f of ['codecs.js', 'MLRws.js']) {
  vm.runInContext(fs.readFileSync(path.join(WEB, f), 'utf8'), ctx, { filename: f });
}
const run = (code) => vm.runInContext(code, ctx);

function infoFrame(text) {
  const body = Buffer.from(text);
  const out = new Uint8Array(4 + body.length);
  new DataView(out.buffer).setUint32(0, body.length, true);
  out.set(body, 4);
  return out;
}

async function infoFor(text) {
  ctx.__frame = infoFrame(text);
  run('writer = { write: async () => {} }; readBuffer = __frame;');
  return run('cmdInfo({ skipSync: true })');
}

function sourceBuffer(channels, frames, rate) {
  const b = new AudioBuffer({ length: frames, sampleRate: rate, numberOfChannels: channels });
  for (let c = 0; c < channels; c++) {
    const d = b.getChannelData(c);
    for (let i = 0; i < frames; i++) d[i] = 0.5 * Math.sin(2 * Math.PI * (c ? 660 : 440) * i / rate);
  }
  return b;
}

(async () => {
  const tracks13 = [0, 1, 2, 3, 4, 5].map((t) => t === 2
    ? 'T2 24000 18000 24 -1 1 1 128 -6 3' : `T${t} 0 0 0 0 0 0 128 0 3`).join('\n');
  const tracks20 = [0, 1, 2, 3, 4, 5].map((t) => t === 2
    ? 'T2 32000 48000 1 0 0 1 128 -6 3' : `T${t} 0 0 0 0 0 0 128 0 3`).join('\n');

  const cases = [
    { name: '1.3.0 card', head: 'MLR1 1 FW 1.3.0 ROT 100 CV2 LPF CV1M 0 CV2M 0', tracks: tracks13,
      codec: 'ADPCM6', rate: 24000, maxCh: 1, stereoUpload: 1, magic: 0x4D4C5236 },
    { name: '2.0 card (mono)', head: 'MLR1 1 FW 2.0.0-dev ROT 100 CV2 LPF CV1M 0 CV2M 0 CODEC PCM12 RATE 32000 MAXCH 1', tracks: tracks20,
      codec: 'PCM12', rate: 32000, maxCh: 1, stereoUpload: 1, magic: 0x4D4C5250 },
    { name: '2.0 card (stereo)', head: 'MLR1 1 FW 2.0.0 ROT 100 CV2 LPF CV1M 0 CV2M 0 CODEC PCM12 RATE 32000 MAXCH 2', tracks: tracks20,
      codec: 'PCM12', rate: 32000, maxCh: 2, stereoUpload: 2, magic: 0x4D4C5250 },
    { name: '2.0 card, 2 MB slots', head: 'MLR1 1 FW 2.0.0-dev ROT 100 CV2 LPF CV1M 0 CV2M 0 CODEC PCM12 RATE 32000 MAXCH 1 ' +
        'FLASH 2 SLOTS 7 SLOTBYTES 262144 MAXFRAMES 172032', tracks: tracks20,
      codec: 'PCM12', rate: 32000, maxCh: 1, stereoUpload: 1, magic: 0x4D4C5250, slot: 262144, flash: '2 MB card, up to 5.4 s' },
    { name: '2.0 card, 16 MB slots (stereo)', head: 'MLR1 1 FW 2.0.0-dev ROT 100 CV2 LPF CV1M 0 CV2M 0 CODEC PCM12 RATE 32000 MAXCH 2 ' +
        'FLASH 16 SLOTS 7 SLOTBYTES 2359296 MAXFRAMES 1570133', tracks: tracks20,
      codec: 'PCM12', rate: 32000, maxCh: 2, stereoUpload: 2, magic: 0x4D4C5250, slot: 2359296, flash: '16 MB card, up to 49.1 s' },
  ];

  for (const c of cases) {
    const tracks = await infoFor(`${c.head}\n${c.tracks}\nEND\n`);
    const fmt = run('cardFormat');
    console.log(`  ${c.name}: format ${JSON.stringify(fmt)}; ${document.getElementById('firmware-version').textContent}`);
    check(fmt.codec === c.codec && fmt.rate === c.rate && fmt.maxChannels === c.maxCh, `${c.name}: card format`);
    check(fmt.slotBytes === (c.slot || 312 * 1024), `${c.name}: ${fmt.slotBytes} B per track`);
    if (c.flash) check(document.getElementById('firmware-version').textContent.includes(c.flash), `${c.name}: label names "${c.flash}"`);
    check(tracks.length === 6 && tracks[2].sampleCount > 0, `${c.name}: track lines`);
    check(c.codec !== 'PCM12' || tracks[2].channels === 1, `${c.name}: channels field`);

    // stereo 44.1 kHz file, 1 s, upload at 1x then at 0.5x
    ctx.__st = { audioBuffer: sourceBuffer(2, 44100, 44100), recordedChannel: 0, cv1PitchEnabled: false, pan: 0, lpfSlot: 4 };
    run('cardHasPan = true;');
    check(run('uploadChannels(__st)') === c.stereoUpload, `${c.name}: upload channels`);
    for (const speedIdx of [3, 1]) {
      ctx.__speedIdx = speedIdx;
      const prep = run('prepareTrackUpload(getUploadSources(__st), 44100, SPEEDS[__speedIdx], 0, 44100, 0, false)');
      const dv = new DataView(prep.blob.buffer, prep.blob.byteOffset);
      const target = Math.round(c.rate * (speedIdx === 3 ? 1 : 0.5));
      check(dv.getUint32(0, true) === c.magic, `${c.name}: magic`);
      check(Math.abs(dv.getUint32(4, true) - target) <= 1, `${c.name}: ${dv.getUint32(4, true)} frames for 1 s at ${target} Hz`);
      check(dv.getUint8(18) === 0x80, `${c.name}: rate mark`);
      check(dv.getInt8(16) === (speedIdx === 3 ? 0 : -2), `${c.name}: speed shift`);
      if (c.codec === 'PCM12') check(dv.getUint32(12, true) === c.stereoUpload, `${c.name}: channels in header`);
      ctx.__blob = prep.blob;
      const dec = run('decodeTrackBlob(__blob)');
      check(dec && dec.audioBuf.numberOfChannels === c.stereoUpload, `${c.name}: decoded channels`);
      check(dec && dec.audioBuf.sampleRate === target, `${c.name}: decoded rate ${dec && dec.audioBuf.sampleRate} (want ${target})`);
      if (speedIdx === 3) {
        console.log(`    upload 1 s stereo 44.1 kHz file at 1x: ${prep.blob.length} B blob, ${dec.audioBuf.numberOfChannels} ch, ${dec.audioBuf.sampleRate} Hz back`);
      }
    }
    // the per-track info line names the format; Preview plays the encoded audio
    ctx.__frame = infoFrame(`${c.head}\n${c.tracks}\nEND\n`);
    await run('port = {}; readBuffer = __frame; refreshInfo({ skipSync: true })');
    const infoText = document.getElementById('info-2').textContent;
    check(infoText.includes(c.codec === 'PCM12' ? '12-bit PCM 32 kHz mono' : '6-bit ADPCM 24 kHz mono'), `${c.name}: info "${infoText}"`);
    run('trackState[0] = Object.assign(trackState[0], __st, { cropStart: 0, cropEnd: 44100, speedIdx: 3 }); previewTrack(0)');
    const prev = run('previewState[0]');
    check(prev && prev.actx.sampleRate === c.rate && prev.src.buffer.numberOfChannels === c.stereoUpload,
      `${c.name}: preview ${prev && prev.actx.sampleRate} Hz ${prev && prev.src.buffer.numberOfChannels} ch`);
    console.log(`    info: "${infoText}"; status: "${document.getElementById('status').textContent}"`);
    run('stopPreview(0, false); port = null;');

    // longest upload the app allows fits on the card
    const maxFrames = run('getMaxSamples(uploadChannels(__st))');
    const srcLen = Math.floor(maxFrames / c.rate * 44100) - 1;  // what updateCropForSpeed allows
    ctx.__st.audioBuffer = sourceBuffer(2, srcLen, 44100);
    ctx.__len = srcLen;
    const big = run('prepareTrackUpload(getUploadSources(__st), 44100, SPEEDS[3], 0, __len, 0, false)');
    check(big.blob.length <= (c.slot || 312 * 1024), `${c.name}: max-length blob fits (${big.blob.length} B)`);
    check(!c.slot || big.blob.length > c.slot - 8192, `${c.name}: max-length blob fills the slot (${big.blob.length} of ${c.slot} B)`);
    console.log(`    max length at 1x: ${maxFrames} frames = ${(maxFrames / c.rate).toFixed(2)} s, blob ${big.blob.length} B`);
  }

  console.log(`\n${passes} checks passed, ${failures} failed`);
  process.exit(failures ? 1 : 0);
})().catch((e) => { console.error(e); process.exit(1); });
