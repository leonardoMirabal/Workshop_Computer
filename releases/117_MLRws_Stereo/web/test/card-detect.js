#!/usr/bin/env node
/*
 * Card detection, end to end, without a card: MLRws.js (in a stub DOM)
 * connects over a Web Serial port whose far end is the firmware's own
 * sample manager (device_mode.c + mlr.c, built for the host by emu/), booted
 * from a flash image the firmware's own engine recorded. For each card it
 * checks what the app says it is (product, version, card size, format), that
 * it loads the tracks, that an upload in the card's format lands, and that
 * unsafe uploads (another firmware's format, too long for the card's slot,
 * stereo on a mono card) are refused before anything reaches the card.
 *
 *   node releases/117_MLRws_Stereo/web/test/card-detect.js
 *
 * Firmwares: MLRws 1.2.1 (releases/15_MLRws), MLRws Mono 1.3.1
 * (116_MLRws_Mono), MLRws Stereo 2.0.0 (117_MLRws_Stereo; the 16 MB build
 * that ships, and the 2 MB development build).
 */
'use strict';

const fs = require('fs');
const os = require('os');
const path = require('path');
const vm = require('vm');
const crypto = require('crypto');
const C = require('../codecs.js');
const E = require('./emu/emu.js');

const WEB = path.resolve(__dirname, '..');
const REL = path.resolve(WEB, '..', '..');
const TMP = fs.mkdtempSync(path.join(os.tmpdir(), 'mlrws-card-detect-'));
const MB = 1024 * 1024;

let failures = 0, passes = 0;
function check(cond, msg) {
  if (cond) passes++;
  else { failures++; console.log('  FAIL ' + msg); }
}

// ---- the shipped UF2s report what the emulators report ----
function uf2Payload(file) {
  const b = fs.readFileSync(file);
  const parts = [];
  for (let o = 0; o + 512 <= b.length; o += 512) {
    if (b.readUInt32LE(o) !== 0x0A324655 || b.readUInt32LE(o + 4) !== 0x9E5D5157) continue;
    parts.push(b.subarray(o + 32, o + 32 + b.readUInt32LE(o + 16)));
  }
  return Buffer.concat(parts);
}
console.log('Shipped UF2s');
for (const [file, version, pcm] of [
  ['15_MLRws/UF2/MLRws.1.2.1.uf2', '1.2.1', false],
  ['116_MLRws_Mono/UF2/MLRws-Mono-2MB-1.3.4.uf2', '1.3.4', false],
  ['117_MLRws_Stereo/UF2/MLRws-Stereo-16MB-2.0.1.uf2', '2.0.1', true],
]) {
  const p = uf2Payload(path.join(REL, file));
  const has = (s) => p.includes(Buffer.from(s + '\0'));
  check(has(version) && p.includes(Buffer.from('MLR1 ')), `${file}: reports FW ${version}`);
  check(p.includes(Buffer.from(' CODEC PCM12 RATE ')) === pcm && p.includes(Buffer.from(' FLASH ')) === pcm,
    `${file}: ${pcm ? 'sends' : 'does not send'} the CODEC and FLASH tokens`);
  console.log(`  ${file}: FW ${version}, ${pcm ? 'CODEC/FLASH tokens' : 'no CODEC/FLASH tokens'}`);
}

// ---- emulators and fixtures ----
console.log('\nBuilding the card emulators (firmware sources, host build)');
const BIN = {};
for (const name of Object.keys(E.FIRMWARES)) BIN[name] = E.build(name, TMP);

const fx = (name) => path.join(TMP, name + '.bin');
function record(bin, out, takes, extra = []) {
  return E.run(bin, ['--map', '--out', out, ...extra, ...takes.flatMap((t) => ['--record', t])]);
}
function mapOf(stderr) {
  const m = {};
  for (const line of stderr.trim().split('\n')) { const [t, off] = line.split(' '); m[t] = Number(off); }
  return m;
}

/* tracks: [index, channels, frames] as recorded */
const FIXTURES = [];
function fixture(f) { FIXTURES.push(f); return f; }

// 2 MB card, MLRws 1.2.1 (official release): tracks 1 and 4
record(BIN['1.2.1'], fx('2mb-121'), ['0:1:24000:1', '3:1:12000:2']);
fixture({ name: '2 MB card, MLRws 1.2.1', bin: '1.2.1', image: fx('2mb-121'), codec: 'ADPCM4', flashMb: null,
  label: ['MLRws 1.2.1', 'card size not reported', '4-bit ADPCM 24 kHz, mono'],
  tracks: [[0, 1, 24000], [3, 1, 12000]] });

// 2 MB card, MLRws Mono 1.3.1: tracks 1 and 3
const m131 = mapOf(record(BIN['1.3.1'], fx('2mb-131'), ['0:1:24000:1', '2:1:30000:2']));
fixture({ name: '2 MB card, MLRws Mono 1.3.1', bin: '1.3.1', image: fx('2mb-131'), codec: 'ADPCM6', flashMb: null,
  label: ['MLRws Mono 1.3.1', 'card size not reported', '6-bit ADPCM 24 kHz, mono'],
  tracks: [[0, 1, 24000], [2, 1, 30000]] });

// 2 MB card, MLRws Mono 1.3.1, erased track area (fresh card)
record(BIN['1.3.1'], fx('2mb-131-blank'), []);
fixture({ name: '2 MB card, MLRws Mono 1.3.1, no tracks', bin: '1.3.1', image: fx('2mb-131-blank'), codec: 'ADPCM6',
  flashMb: null, label: ['MLRws Mono 1.3.1'], tracks: [] });

// 16 MB card running MLRws Mono 1.3.1: the firmware uses the first 2 MB
record(BIN['1.3.1'], fx('16mb-131'), ['1:1:20000:3'], ['--chip-mb', '16']);
check(fs.statSync(fx('16mb-131')).size === 16 * MB, '16 MB Mono image is 16 MB');
fixture({ name: '16 MB card, MLRws Mono 1.3.1', bin: '1.3.1', image: fx('16mb-131'), codec: 'ADPCM6', flashMb: null,
  label: ['MLRws Mono 1.3.1', 'card size not reported'], tracks: [[1, 1, 20000]] });

// 2 MB card, MLRws Mono 1.3.1 with a damaged header on track 3 (magic intact, lengths junk)
{
  const img = fs.readFileSync(fx('2mb-131'));
  const off = m131.T2;
  img.writeUInt32LE(0x0FFFFFFF, off + 4);   // sample_count
  img.writeUInt32LE(0x7FFFFFF0, off + 8);   // adpcm_bytes
  fs.writeFileSync(fx('2mb-131-corrupt'), img);
}
fixture({ name: '2 MB card, MLRws Mono 1.3.1, track 3 header damaged', bin: '1.3.1', image: fx('2mb-131-corrupt'),
  codec: 'ADPCM6', flashMb: null, label: ['MLRws Mono 1.3.1'], tracks: [[0, 1, 24000]], damaged: [2] });

// 16 MB card, MLRws Stereo 2.0.0, empty
record(BIN['2.0.0-16mb'], fx('16mb-200-empty'), []);
fixture({ name: '16 MB card, MLRws Stereo 2.0.0, no tracks', bin: '2.0.0-16mb', image: fx('16mb-200-empty'),
  codec: 'PCM12', flashMb: 16, label: ['MLRws Stereo 2.0.0', '16 MB card', '12-bit PCM 32 kHz, mono or stereo',
    'up to 49.1 s per track (24.5 s stereo)'], tracks: [] });

// 16 MB card, MLRws Stereo 2.0.0 with tracks: track 1 recorded twice (its
// take lands in the spare, the old slot becomes the spare: the slot map
// and the headers' sequence numbers decide which is track 1), stereo on 3 and 6
const m200 = mapOf(record(BIN['2.0.0-16mb'], fx('16mb-200'),
  ['0:1:32000:1', '2:2:40000:2', '0:2:48000:3', '5:2:16000:4']));
{
  const slot = (off) => (off - 192512) / C.SLOT_BYTES_16MB;  // mlr.h MLR_SLOT_OFFSET on 16 MB
  check(Object.values(m200).every((o) => Number.isInteger(slot(o))), 'track offsets on 16 MB slot starts');
  check(slot(m200.T0) !== 0, `track 1 moved off slot 0 (slot ${slot(m200.T0)}): spare map in use`);
  const img = fs.readFileSync(fx('16mb-200'));
  const seqs = [];
  for (let s = 0; s < 7; s++) {
    const o = 192512 + s * 2359296;
    if (img.readUInt32LE(o) === C.MAGIC_PCM12) seqs.push([img[o + 20], img.readUInt32LE(o + 24)]);
  }
  check(seqs.length === 3 && new Set(seqs.map((s) => s[1])).size === 3, `3 headers, distinct seq: ${JSON.stringify(seqs)}`);
  console.log(`  16 MB Stereo fixture: slots of tracks 1-6 ${Object.values(m200).map(slot).join(',')}; headers [track, seq] ${JSON.stringify(seqs)}`);
}
fixture({ name: '16 MB card, MLRws Stereo 2.0.0, 7-slot map', bin: '2.0.0-16mb', image: fx('16mb-200'), codec: 'PCM12',
  flashMb: 16, label: ['MLRws Stereo 2.0.0', '16 MB card'], tracks: [[0, 2, 48000], [2, 2, 40000], [5, 2, 16000]] });

// the same with track 3's header damaged (check no longer matches): the firmware reports it empty
{
  const img = fs.readFileSync(fx('16mb-200'));
  img[m200.T2 + 4] ^= 0x01;
  fs.writeFileSync(fx('16mb-200-corrupt'), img);
}
fixture({ name: '16 MB card, MLRws Stereo 2.0.0, track 3 header damaged', bin: '2.0.0-16mb',
  image: fx('16mb-200-corrupt'), codec: 'PCM12', flashMb: 16, label: ['MLRws Stereo 2.0.0', '16 MB card'],
  tracks: [[0, 2, 48000], [5, 2, 16000]] });

// 2 MB card, MLRws Stereo 2.0.0 2 MB development build
record(BIN['2.0.0-2mb'], fx('2mb-200'), ['1:2:20000:5']);
fixture({ name: '2 MB card, MLRws Stereo 2.0.0 (2 MB build)', bin: '2.0.0-2mb', image: fx('2mb-200'), codec: 'PCM12',
  flashMb: 2, label: ['MLRws Stereo 2.0.0', '2 MB card', 'up to 5.4 s per track (2.7 s stereo)'],
  tracks: [[1, 2, 20000]] });

// 2 MB card running the 16 MB MLRws Stereo build: the firmware boots, reports
// its 16 MB layout and the 2 MB chip (FLASH 16 CHIP 2) and refuses every
// upload (flash_guard.c chip check); the app says so on connect, in red,
// and sends no upload
record(BIN['1.3.1'], fx('2mb-erased'), []);
fixture({ name: '2 MB card, MLRws Stereo 2.0.0 16 MB build (wrong card)', bin: '2.0.0-16mb', image: fx('2mb-erased'),
  codec: 'PCM12', flashMb: 16, chipMb: 2,
  label: ['MLRws Stereo 2.0.0', '2 MB program card with the 16 MB MLRws Stereo firmware: use a 16 MB card, or MLRws Mono'],
  tracks: [], wrongChip: true });

// ---- the app in a stub DOM ----
function fakeElement(id) {
  const listeners = {};
  const classes = new Set();
  return {
    id, textContent: '', value: '', hidden: false, checked: false, disabled: false,
    innerHTML: '', style: {}, dataset: {}, clientWidth: 800, clientHeight: 80, width: 0, height: 0,
    options: Array.from({ length: 8 }, () => ({ text: '' })),
    classList: { add: (c) => classes.add(c), remove: (c) => classes.delete(c), toggle() {}, contains: (c) => classes.has(c) },
    addEventListener(type, fn) { (listeners[type] = listeners[type] || []).push(fn); },
    async dispatch(type, ev = {}) { for (const fn of listeners[type] || []) await fn(ev); },
    appendChild() {}, click() {},
    getBoundingClientRect: () => ({ left: 0, width: 800 }),
    getContext: () => new Proxy({}, { get: () => () => {} }),
  };
}
const elements = new Map();
const document = {
  title: '',
  getElementById(id) { if (!elements.has(id)) elements.set(id, fakeElement(id)); return elements.get(id); },
  querySelector(sel) { return document.getElementById('q:' + sel); },
  querySelectorAll() { return []; },
  createElement(tag) { return fakeElement('new:' + tag); },
  addEventListener() {},
};
const text = (id) => document.getElementById(id).textContent;
/* index.html's own text in its plain elements (status, card line, label) */
for (const m of fs.readFileSync(path.join(WEB, 'index.html'), 'utf8').matchAll(/<div id="([\w-]+)">([^<]*)<\/div>/g)) {
  document.getElementById(m[1]).textContent = m[2];
}

class AudioBuffer {
  constructor({ length, sampleRate, numberOfChannels }) {
    this.length = length; this.sampleRate = sampleRate; this.numberOfChannels = numberOfChannels;
    this.duration = length / sampleRate;
    this._ch = Array.from({ length: numberOfChannels }, () => new Float32Array(length));
  }
  getChannelData(c) { return this._ch[c]; }
}

let nextPort = null;
const ctx = {
  console: { log() {}, debug() {}, warn() {}, error() {}, info() {} },
  setTimeout, clearTimeout, TextEncoder, TextDecoder, Uint8Array, DataView, Promise,
  document, AudioBuffer,
  navigator: { serial: { addEventListener() {}, getPorts: async () => [], requestPort: async () => nextPort } },
  requestAnimationFrame() {},
  addEventListener() {},
  confirm: () => true,
};
ctx.window = ctx;
vm.createContext(ctx);
for (const f of ['codecs.js', 'MLRws.js']) vm.runInContext(fs.readFileSync(path.join(WEB, f), 'utf8'), ctx, { filename: f });
const run = (code) => vm.runInContext(code, ctx);

function sourceBuffer(channels, frames, rate) {
  const b = new AudioBuffer({ length: frames, sampleRate: rate, numberOfChannels: channels });
  for (let c = 0; c < channels; c++) {
    const d = b.getChannelData(c);
    for (let i = 0; i < frames; i++) d[i] = 0.5 * Math.sin(2 * Math.PI * (c ? 660 : 440) * i / rate);
  }
  return b;
}

/* blobs in every format, for the refusal checks */
function blobOf(codec, channels, frames, slotBytes) {
  const chans = Array.from({ length: channels }, (_, c) => {
    const a = new Int16Array(frames);
    for (let i = 0; i < frames; i++) a[i] = Math.round(8000 * Math.sin(i * (c + 1) / 40));
    return a;
  });
  return C.buildTrackBlob(C.encodeTrack(codec, chans), {}, slotBytes);
}

async function tryWrite(port, track, blob) {
  const before = port.sentBytes().length;
  ctx.__blob = blob;
  let err = null;
  try { await run(`cmdWrite(${track}, __blob)`); } catch (e) { err = e.message; }
  return { err, sent: port.sentBytes().length - before };
}

const sha = (f) => crypto.createHash('sha256').update(fs.readFileSync(f)).digest('hex');

(async () => {
  const rows = [];
  const connectBtn = document.getElementById('connect-btn');
  check(text('card-info') === 'Card: not connected', `before connecting: "${text('card-info')}"`);

  for (const f of FIXTURES) {
    console.log(`\n${f.name}`);
    const out = path.join(TMP, 'out-' + path.basename(f.image));
    const port = new E.EmuSerialPort(BIN[f.bin], f.image, out, f.wrongChip ? ['--chip-mb', '2'] : []);
    nextPort = port;
    run('selectedPort = null; selectedPortInfo = null;');  // pick this port, not the last one
    await connectBtn.dispatch('click');
    const status = text('status');
    const fmt = run('cardFormat');
    const cardLine = text('card-info');
    console.log(`  ${cardLine}`);
    console.log(`  ${text('firmware-version')}; status "${status}"`);
    check(run('isSerialConnected()'), `${f.name}: connected (status "${status}")`);
    /* CHIP: the emulated chip on 2.0 (the image's size, or --chip-mb); 1.x doesn't report it */
    const wantChip = f.chipMb !== undefined ? f.chipMb : f.codec === 'PCM12' ? f.flashMb : null;
    check(fmt.codec === f.codec && fmt.flashMb === f.flashMb && fmt.chipMb === wantChip && fmt.supported &&
      fmt.chipTooSmall === !!f.wrongChip, `${f.name}: format ${JSON.stringify(fmt)}`);
    for (const l of f.label) check(cardLine.includes(l), `${f.name}: card line names "${l}": "${cardLine}"`);
    const red = document.getElementById('card-info').classList.contains('error');
    check(red === !!f.wrongChip, `${f.name}: card line ${f.wrongChip ? 'an error on connect' : 'not an error'}`);
    check(text('firmware-version').startsWith(`Firmware: ${f.label[0]}`), `${f.name}: firmware label "${text('firmware-version')}"`);

    // tracks as recorded; damaged ones flagged, the rest loaded
    const info = run('deviceTrackInfo');
    const ts = run('trackState');
    for (let t = 0; t < 6; t++) {
      const want = f.tracks.find((x) => x[0] === t);
      if ((f.damaged || []).includes(t)) {
        check(info[t].problem && /unreadable/.test(text(`info-${t}`)) && !ts[t].audioBuffer,
          `${f.name}: track ${t + 1} flagged damaged: "${text(`info-${t}`)}"`);
        continue;
      }
      if (!want) { check(info[t].sampleCount === 0 && !ts[t].audioBuffer, `${f.name}: track ${t + 1} empty`); continue; }
      const [, ch, frames] = want;
      check(info[t].sampleCount === frames && info[t].channels === ch && !info[t].problem,
        `${f.name}: track ${t + 1} info ${JSON.stringify(info[t])}`);
      const ab = ts[t].audioBuffer;
      check(ab && ab.length === frames && ab.numberOfChannels === ch && ab.sampleRate === fmt.rate,
        `${f.name}: track ${t + 1} loaded ${ab && ab.length} x ${ab && ab.numberOfChannels} @ ${ab && ab.sampleRate}`);
      let peak = 0;
      if (ab) for (const v of ab.getChannelData(0)) peak = Math.max(peak, Math.abs(v));
      check(peak > 0.3, `${f.name}: track ${t + 1} holds the recorded tone (peak ${peak.toFixed(2)})`);
    }
    if (f.damaged) check(/unreadable/.test(status), `${f.name}: status names the unreadable track: "${status}"`);

    // unsafe uploads: refused, nothing sent
    const target = [0, 1, 2, 3, 4, 5].find((t) => !f.tracks.some((x) => x[0] === t) && !(f.damaged || []).includes(t));
    const refusals = [];
    for (const codec of ['ADPCM4', 'ADPCM6', 'PCM12'].filter((c) => c !== f.codec)) {
      refusals.push([`${codec} track`, blobOf(codec, 1, 4000)]);
    }
    if (f.codec === 'PCM12') {
      const big = C.maxFrames('PCM12', 2, fmt.slotBytes) + 1;
      refusals.push(['stereo track one frame too long', blobOf('PCM12', 2, big, 1 << 30)]);
    } else {
      refusals.push(['16 MB stereo-length track', blobOf('PCM12', 2, C.maxFrames('PCM12', 2, C.SLOT_BYTES_16MB), C.SLOT_BYTES_16MB)]);
      const big = C.maxFrames(f.codec, 1, fmt.slotBytes) + 1;
      const enc = C.encodeTrack(f.codec, [new Int16Array(big)]);
      refusals.push([`${f.codec} track one sample too long`, C.buildTrackBlob(enc, {}, 1 << 30)]);
    }
    if (f.flashMb === 2) {
      refusals.push(['16 MB-slot mono track', blobOf('PCM12', 1, C.maxFrames('PCM12', 1, C.SLOT_BYTES_16MB), C.SLOT_BYTES_16MB)]);
    }
    for (const [what, blob] of refusals) {
      const r = await tryWrite(port, target, blob);
      check(r.err && r.err.startsWith('Upload refused') && r.sent === 0, `${f.name}: ${what} refused before sending: ${r.err}, sent ${r.sent}`);
      console.log(`  refused ${what} (${blob.length} B): ${r.err}`);
    }

    // a safe upload in the card's own format
    ctx.__st = { audioBuffer: sourceBuffer(2, 11025, 44100), recordedChannel: 0, cv1PitchEnabled: false, pan: 0, lpfSlot: 4 };
    const prep = run('prepareTrackUpload(getUploadSources(__st), 44100, SPEEDS[3], 0, 11025, 0, false)');
    const wantCh = fmt.codec === 'PCM12' && fmt.maxChannels >= 2 ? 2 : 1;
    const w = await tryWrite(port, target, prep.blob);
    let upload;
    if (f.wrongChip) {
      check(w.err && w.err.startsWith('Upload refused') && /2 MB program card/.test(w.err) && w.sent === 0,
        `${f.name}: upload refused before sending: ${w.err}, sent ${w.sent}`);
      let again = null;
      try { again = await run('cmdInfo()'); } catch (e) { again = e.message; }
      check(Array.isArray(again) && again.length === 6, `${f.name}: card answers after the refusal: ${again}`);
      upload = 'refused by the app on connect (2 MB chip)';
    } else {
      check(w.err === null, `${f.name}: upload to track ${target + 1}: ${w.err}`);
      const after = await run('cmdInfo()');
      const a = after[target];
      check(a.sampleCount === Math.round(fmt.rate / 4) && a.channels === wantCh,
        `${f.name}: uploaded track ${target + 1} reads ${a.sampleCount} x ${a.channels}`);
      const back = await run(`cmdRead(${target})`);
      check(back && Buffer.compare(Buffer.from(back.subarray(0, 20)), Buffer.from(prep.blob.subarray(0, 20))) === 0 &&
        Buffer.compare(Buffer.from(back.subarray(C.HEADER_SIZE)), Buffer.from(prep.blob.subarray(C.HEADER_SIZE))) === 0,
        `${f.name}: track ${target + 1} reads back as uploaded`);
      upload = `track ${target + 1}: ${a.sampleCount} x ${a.channels} ch ${C.CODECS[fmt.codec].label}, read back identical`;
    }
    console.log(`  upload: ${upload}`);

    await connectBtn.dispatch('click');  // disconnect
    check(!run('isSerialConnected()') && text('card-info') === 'Card: not connected', `${f.name}: disconnected`);
    await port.close();
    if (f.wrongChip) check(sha(out) === sha(f.image), `${f.name}: card flash untouched`);
    rows.push([f.name, cardLine.replace(/^Card: /, ''), `${f.tracks.length} loaded${f.damaged ? `, ${f.damaged.length} flagged` : ''}`,
      `${refusals.length} refused`, upload]);
  }

  // a port that never answers (no MLRws on the card)
  {
    const silent = { open: async () => {}, readable: { getReader: () => ({ read: () => new Promise(() => {}), cancel: async () => {}, releaseLock() {} }) },
      writable: { getWriter: () => ({ write: async () => {}, releaseLock() {} }) }, close: async () => {}, getInfo: () => ({}) };
    ctx.__silent = silent;
    let err = null;
    try { await run('openSerialPort(__silent).then(() => requireInitialSync(300))'); } catch (e) { err = e.message; }
    check(err && /sample-manager mode/.test(err), `no answer: "${err}"`);
    const r = await (async () => { ctx.__blob = blobOf('PCM12', 1, 100); try { await run('cmdWrite(0, __blob)'); } catch (e) { return e.message; } return null; })();
    check(r && /no card identified/.test(r), `no card identified: upload refused: ${r}`);
    await run('serialDisconnect(false)');
    rows.push(['port that never answers', '(no MLRws sample manager)', '-', 'upload refused', '-']);
    console.log(`\nport that never answers: ${err}; upload: ${r}`);
  }

  console.log('\nSummary');
  for (const r of rows) console.log('  ' + r.join(' | '));
  fs.rmSync(TMP, { recursive: true, force: true });
  console.log(`\n${passes} checks passed, ${failures} failed`);
  process.exit(failures ? 1 : 0);
})().catch((e) => { console.error(e); process.exit(1); });
