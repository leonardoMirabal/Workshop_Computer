#!/usr/bin/env node
/*
 * Tests for web/codecs.js against the firmware sources. Plain Node, no
 * packages; needs a C compiler (`cc`) for the firmware reference harness.
 *
 *   node releases/117_MLRws_Stereo/web/test/run-tests.js
 *
 * - 12-bit PCM round trip (mono + stereo, random + sine): error <= 1 LSB of 12 bits
 * - 12-bit PCM blobs byte-identical to the 2.0 firmware's packing (pcm12.h, mlr.h)
 * - 6-bit ADPCM blobs (header, keyframes, codes) byte-identical to the 1.3.0
 *   firmware encoder (adpcm.h, mlr.h), and decoders that agree sample for sample
 * - header offsets/sizes against offsetof() on both mlr_track_header_t layouts
 * - 2.0 track slots (2 MB and 16 MB cards) against mlr.h's layout
 * - card format detection from info headers; WAV header for stereo downloads
 */
'use strict';

const fs = require('fs');
const os = require('os');
const path = require('path');
const { execFileSync } = require('child_process');
const C = require('../codecs.js');

const WEB = path.resolve(__dirname, '..');
const FW2 = path.resolve(WEB, '..');                       // releases/117_MLRws_Stereo
const FW13 = path.resolve(FW2, '..', '116_MLRws_Mono');     // releases/116_MLRws_Mono, 1.3.x (read only)
const TMP = fs.mkdtempSync(path.join(os.tmpdir(), 'mlrws-web-test-'));

let failures = 0, passes = 0;
function check(cond, msg) {
  if (cond) { passes++; return; }
  failures++;
  console.log('  FAIL ' + msg);
}
function section(name) { console.log('\n' + name); }

// ---- deterministic test signals ----
function rng(seed) {
  let s = seed >>> 0;
  return () => { s = (s * 1664525 + 1013904223) >>> 0; return s / 4294967296; };
}
function randomFloat(n, seed) {
  const r = rng(seed); const a = new Float32Array(n);
  for (let i = 0; i < n; i++) a[i] = r() * 2 - 1;
  return a;
}
function sineFloat(n, freq, rate, amp = 1) {
  const a = new Float32Array(n);
  for (let i = 0; i < n; i++) a[i] = amp * Math.sin(2 * Math.PI * freq * i / rate);
  return a;
}
function to16(f) {
  const o = new Int16Array(f.length);
  for (let i = 0; i < f.length; i++) o[i] = Math.max(-32768, Math.min(32767, Math.round(f[i] * 32767)));
  return o;
}
function int16Random(n, seed) {
  const r = rng(seed); const a = new Int16Array(n);
  for (let i = 0; i < n; i++) a[i] = Math.floor(r() * 65536) - 32768;
  return a;
}
function writeS16(file, arr) {
  fs.writeFileSync(file, Buffer.from(arr.buffer, arr.byteOffset, arr.byteLength));
}
function readS16(file) {
  const b = fs.readFileSync(file);
  return new Int16Array(b.buffer.slice(b.byteOffset, b.byteOffset + b.byteLength));
}
function firstDiff(a, b) {
  const n = Math.min(a.length, b.length);
  for (let i = 0; i < n; i++) if (a[i] !== b[i]) return i;
  return a.length === b.length ? -1 : n;
}

// ---- build the firmware harnesses ----
const harnessSrc = path.join(__dirname, 'fw_harness.c');
const H13 = path.join(TMP, 'fw13');
const H20 = path.join(TMP, 'fw20');
const H20_16 = path.join(TMP, 'fw20_16');
execFileSync('cc', ['-std=c11', '-O1', '-Wall', '-I', FW13, '-o', H13, harnessSrc], { stdio: 'inherit' });
execFileSync('cc', ['-std=c11', '-O1', '-Wall', '-DMLR_V2', '-I', FW2, '-o', H20, harnessSrc], { stdio: 'inherit' });
execFileSync('cc', ['-std=c11', '-O1', '-Wall', '-DMLR_V2', '-DMLR_FLASH_BYTES=16777216u', '-I', FW2, '-o', H20_16, harnessSrc],
  { stdio: 'inherit' });
function layoutOf(bin) {
  const out = execFileSync(bin, ['layout']).toString();
  const o = {};
  for (const line of out.trim().split('\n')) { const [k, v] = line.split('='); o[k] = Number(v); }
  return o;
}

const meta = { recordSpeedShift: -2, recordedChannel: 1, cv1PitchEnabled: false, rateMark: C.RATE_MARK_NATIVE };

// ======================================================================
section('Header layout vs offsetof() (both mlr.h)');
const L13 = layoutOf(H13), L20 = layoutOf(H20), L20_16 = layoutOf(H20_16);
console.log('  1.3.0:', JSON.stringify(L13));
console.log('  2.0  :', JSON.stringify(L20));
console.log('  2.0 16 MB:', JSON.stringify(L20_16));
check(L13.MLR_TRACK_FLASH_SIZE === C.TRACK_FLASH_SIZE, '1.3.0 track flash size');
check(L13.MLR_AUDIO_SIZE === C.AUDIO_SIZE, '1.3.0 audio size');
for (const [L, name, mb] of [[L20, '2.0 2 MB', 2], [L20_16, '2.0 16 MB', 16]]) {
  const slot = C.slotBytesFor(mb);
  check(L.MLR_FLASH_BYTES === mb * 1024 * 1024 && L.MLR_NUM_SLOTS === C.NUM_SLOTS, `${name} flash size and slots`);
  check(L.MLR_TRACK_FLASH_SIZE === slot, `${name} slot bytes ${L.MLR_TRACK_FLASH_SIZE} (JS ${slot})`);
  check(L.MLR_AUDIO_SIZE === slot - C.HEADER_SIZE, `${name} audio size`);
  check(L.MLR_MAX_SAMPLES === C.maxSamples(C.CODEC_PCM12, slot), `${name} max samples`);
  check(L.sizeof === 32 && L.off_slot_track === 20 && L.off_seq === 24 && L.off_check === 28,
    `${name} header struct: 32 bytes, slot_track@20 seq@24 check@28`);
  console.log(`  ${name}: ${C.NUM_SLOTS} slots of ${slot} B; PCM12 mono ${C.maxFrames(C.CODEC_PCM12, 1, slot)} frames = ` +
    `${(C.maxFrames(C.CODEC_PCM12, 1, slot) / 32000).toFixed(2)} s, stereo ${C.maxFrames(C.CODEC_PCM12, 2, slot)} frames = ` +
    `${(C.maxFrames(C.CODEC_PCM12, 2, slot) / 32000).toFixed(2)} s @32k`);
}
check(C.SLOT_BYTES_2MB === 262144 && C.SLOT_BYTES_16MB === 2359296, 'slot sizes 262144 / 2359296');
for (const [L, name] of [[L13, '1.3.0'], [L20, '2.0'], [L20_16, '2.0 16 MB']]) {
  check(L.MLR_HEADER_SIZE === C.HEADER_SIZE, `${name} header size`);
  check(L.off_magic === 0 && L.off_sample_count === 4, `${name} magic/sample_count offsets`);
  check(L.off_record_speed_shift === 16 && L.off_recorded_channel === 17 &&
        L.off_rate_mark === 18 && L.off_cv1_pitch_mode === 19, `${name} byte fields at 16..19`);
  check(L.MLR_RATE_MARK_24K === C.RATE_MARK_NATIVE, `${name} rate mark`);
  check(L.MLR_CV1_PITCH_DISABLED_MODE === 1, `${name} cv1 disabled = 1`);
}
check(L13.MLR_MAGIC === C.MAGIC_ADPCM6, '1.3.0 magic MLR6');
check(L13.off_adpcm_bytes === 8 && L13.off_num_keyframes === 12, '1.3.0 adpcm_bytes/num_keyframes offsets');
check(L13.off_keyframes === C.KEYFRAME_OFFSET, '1.3.0 keyframes offset');
check(L13.sizeof_keyframe === 4 && L13.off_kf_predictor === 0 && L13.off_kf_step_index === 2, '1.3.0 keyframe layout');
check(L13.MLR_KEYFRAME_INTERVAL === C.KEYFRAME_INTERVAL, '1.3.0 keyframe interval');
check(L13.MLR_MAX_KEYFRAMES === C.MAX_KEYFRAMES_ADPCM6, '1.3.0 max keyframes');
check(L13.MLR_MAX_SAMPLES === C.maxSamples(C.CODEC_ADPCM6), '1.3.0 max samples');
check(L13.MLR_SAMPLE_RATE_HZ === C.RATE_ADPCM, '1.3.0 rate 24 kHz');
check(L20.MLR_MAGIC === C.MAGIC_PCM12, '2.0 magic MLRP');
check(L20.off_audio_bytes === 8 && L20.off_channels === 12 && L20.size_channels === 4, '2.0 audio_bytes/channels');
check(L20.MLR_SAMPLE_RATE_HZ === C.RATE_PCM12, '2.0 default rate 32 kHz');
check(L20.MLR_MAX_CHANNELS === 2 && L20_16.MLR_MAX_CHANNELS === 2, '2.0 stereo tracks (MAXCH 2)');
console.log(`  max length: ADPCM6 ${C.maxFrames(C.CODEC_ADPCM6)} samples = ${(C.maxFrames(C.CODEC_ADPCM6) / 24000).toFixed(2)} s @24k`);

// ======================================================================
section('12-bit PCM round trip (JS encoder -> JS decoder)');
{
  // packing: sample n at bit 12n, little-endian
  const known = C.pcm12Pack(new Int16Array([0x123 << 4, 0x456 << 4, -16]));
  check(known.length === 5 && known[0] === 0x23 && known[1] === 0x61 && known[2] === 0x45 &&
        known[3] === 0xFF && known[4] === 0x0F, `known packing (got ${[...known].map(b => b.toString(16))})`);

  const cases = [
    ['mono random', [randomFloat(48001, 1)]],
    ['mono sine 440', [sineFloat(32000, 440, 32000)]],
    ['mono full-scale edges', [new Float32Array([1, -1, 0.99999, -0.99999, 0, 1 / 32767, -1 / 32767])]],
    ['stereo random/sine', [randomFloat(30001, 2), sineFloat(30001, 1000, 32000, 0.8)]],
    ['stereo sine/random', [sineFloat(1025, 97, 32000), randomFloat(1025, 3)]],
  ];
  for (const [name, chans] of cases) {
    const src16 = chans.map(to16);
    const enc = C.encodeTrack(C.CODEC_PCM12, src16);
    const blob = C.buildTrackBlob(enc, meta);
    const dec = C.parseTrackBlob(blob);
    check(dec && dec.codec === C.CODEC_PCM12 && dec.channels === chans.length && dec.sampleCount === chans[0].length, `${name}: header fields`);
    check(blob.length === C.HEADER_SIZE + C.pcm12BytesFor(chans[0].length * chans.length), `${name}: blob length`);
    let maxErrLsb = 0;
    for (let c = 0; c < chans.length; c++) {
      for (let i = 0; i < chans[c].length; i++) {
        // error against the float source, in 12-bit LSBs (1 LSB = 1/2048 of full scale)
        const e = Math.abs(dec.channels16[c][i] / 32768 - chans[c][i]) * 2048;
        if (e > maxErrLsb) maxErrLsb = e;
      }
    }
    check(maxErrLsb <= 1, `${name}: max error ${maxErrLsb.toFixed(4)} LSB`);
    console.log(`  ${name}: ${chans.length} ch, ${chans[0].length} frames, max error ${maxErrLsb.toFixed(4)} LSB (12-bit)`);
  }
}

// ======================================================================
section('12-bit PCM vs 2.0 firmware (pcm12.h packing, mlr_track_header_t)');
const S2 = C.SLOT_BYTES_2MB, S16 = C.SLOT_BYTES_16MB;
for (const [name, chans, H, slot] of [
  ['mono random odd', [int16Random(4097, 11)], H20, S2],
  ['mono random even', [int16Random(4096, 12)], H20, S2],
  ['mono 1 sample', [new Int16Array([-32768])], H20, S2],
  ['mono max length, 2 MB', [int16Random(C.maxFrames(C.CODEC_PCM12, 1, S2), 13)], H20, S2],
  ['stereo random', [int16Random(3001, 14), int16Random(3001, 15)], H20, S2],
  ['stereo max length, 2 MB', [int16Random(C.maxFrames(C.CODEC_PCM12, 2, S2), 16),
    to16(sineFloat(C.maxFrames(C.CODEC_PCM12, 2, S2), 220, 32000))], H20, S2],
  ['mono max length, 16 MB', [int16Random(C.maxFrames(C.CODEC_PCM12, 1, S16), 17)], H20_16, S16],
  ['stereo max length, 16 MB', [int16Random(C.maxFrames(C.CODEC_PCM12, 2, S16), 18),
    to16(sineFloat(C.maxFrames(C.CODEC_PCM12, 2, S16), 330, 32000))], H20_16, S16],
]) {
  const nch = chans.length, frames = chans[0].length;
  const inter = new Int16Array(frames * nch);
  for (let f = 0; f < frames; f++) for (let c = 0; c < nch; c++) inter[f * nch + c] = chans[c][f];
  const inFile = path.join(TMP, 'pcm.s16'), cBlobFile = path.join(TMP, 'pcm_c.bin');
  writeS16(inFile, inter);
  execFileSync(H, ['encode', inFile, cBlobFile, String(nch)]);
  const cBlob = new Uint8Array(fs.readFileSync(cBlobFile));
  const jsBlob = C.buildTrackBlob(C.encodeTrack(C.CODEC_PCM12, chans), meta, slot);
  const d = firstDiff(cBlob, jsBlob);
  check(jsBlob.length <= slot, `${name}: blob ${jsBlob.length} B fits the ${slot} B slot`);
  check(d === -1, `${name}: blob differs at byte ${d} (C ${cBlob.length} B, JS ${jsBlob.length} B)`);

  const jsFile = path.join(TMP, 'pcm_js.bin'), cDecFile = path.join(TMP, 'pcm_dec.s16');
  fs.writeFileSync(jsFile, jsBlob);
  execFileSync(H, ['decode', jsFile, cDecFile]);
  const cDec = readS16(cDecFile);
  const jsDec = C.parseTrackBlob(jsBlob);
  const jsInter = new Int16Array(frames * nch);
  for (let f = 0; f < frames; f++) for (let c = 0; c < nch; c++) jsInter[f * nch + c] = jsDec.channels16[c][f];
  check(firstDiff(cDec, jsInter) === -1, `${name}: firmware pcm12_at disagrees with JS decode`);
  console.log(`  ${name}: ${nch} ch x ${frames} frames, ${jsBlob.length} B blob ${d === -1 ? 'identical' : 'DIFFERENT'}, decode ${firstDiff(cDec, jsInter) === -1 ? 'identical' : 'DIFFERENT'}`);
}

// ======================================================================
section('6-bit ADPCM vs 1.3.0 firmware (adpcm.h encoder, keyframes, header)');
{
  const n = 50000;
  const burst = new Int16Array(n);
  for (let i = 0; i < n; i++) burst[i] = i < 20000 ? 0 : (((i >> 5) & 1) ? 32767 : -32768);
  const sweep = new Float32Array(n);
  for (let i = 0; i < n; i++) sweep[i] = 0.9 * Math.sin(2 * Math.PI * (20 + 11000 * i / n) * i / 24000);
  const cases = [
    ['1 sample', new Int16Array([12345])],
    ['1023 samples', int16Random(1023, 21)],
    ['1024 samples', int16Random(1024, 22)],
    ['1025 samples', int16Random(1025, 23)],
    ['white noise', int16Random(n, 24)],
    ['sine 440', to16(sineFloat(n, 440, 24000, 0.7))],
    ['sweep', to16(sweep)],
    ['silence + full-scale square', burst],
    ['max length (keyframe cap)', int16Random(C.maxFrames(C.CODEC_ADPCM6), 25)],
  ];
  for (const [name, s16] of cases) {
    const inFile = path.join(TMP, 'ad.s16'), cBlobFile = path.join(TMP, 'ad_c.bin');
    writeS16(inFile, s16);
    execFileSync(H13, ['encode', inFile, cBlobFile]);
    const cBlob = new Uint8Array(fs.readFileSync(cBlobFile));
    const enc = C.encodeTrack(C.CODEC_ADPCM6, [s16]);
    const jsBlob = C.buildTrackBlob(enc, meta);
    const d = firstDiff(cBlob, jsBlob);
    check(d === -1, `${name}: blob differs at byte ${d} (C ${cBlob.length} B, JS ${jsBlob.length} B)`);

    const jsFile = path.join(TMP, 'ad_js.bin'), cDecFile = path.join(TMP, 'ad_dec.s16');
    fs.writeFileSync(jsFile, jsBlob);
    execFileSync(H13, ['decode', jsFile, cDecFile]);
    const cDec = readS16(cDecFile);
    const jsDec = C.parseTrackBlob(jsBlob).channels16[0];
    const dd = firstDiff(cDec, jsDec);
    check(dd === -1, `${name}: firmware decoder disagrees with JS decode at sample ${dd}`);
    let se = 0, ss = 0;
    for (let i = 0; i < s16.length; i++) { const e = jsDec[i] - s16[i]; se += e * e; ss += s16[i] * s16[i]; }
    const snr = se > 0 ? 10 * Math.log10(ss / se) : Infinity;
    console.log(`  ${name}: ${s16.length} samples, ${enc.keyframes.length} keyframes, ${jsBlob.length} B blob ` +
      `${d === -1 ? 'identical' : 'DIFFERENT'}, decode ${dd === -1 ? 'identical' : 'DIFFERENT'}, SNR ${snr.toFixed(1)} dB`);
  }
}

// ======================================================================
section('Card format detection (info header)');
{
  const fmt = (line) => {
    const parts = line.split(' ');
    const i = parts.indexOf('FW');
    return C.cardFormatFromInfo(parts, i >= 0 ? parts[i + 1] : '1.0');
  };
  const cases = [
    ['MLR1 1 FW 2.0.0-dev ROT 100 CV2 LPF CV1M 0 CV2M 0 CODEC PCM12 RATE 32000 MAXCH 1', 'PCM12', 32000, 1],
    ['MLR1 1 FW 2.0.0-dev ROT 100 CV2 LPF CV1M 0 CV2M 0 CODEC PCM12 RATE 48000 MAXCH 2', 'PCM12', 48000, 2],
    ['MLR1 1 FW 2.0.0-dev ROT 100 CV2 LPF CV1M 0 CV2M 0', 'PCM12', 32000, 1],
    ['MLR1 1 FW 1.3.0 ROT 100 CV2 LPF CV1M 0 CV2M 0', 'ADPCM6', 24000, 1],
    ['MLR1 1 FW 1.2.1 ROT 100 CV2 LPF CV1M 0 CV2M 0', 'ADPCM4', 24000, 1],
    ['MLR1 1 FW 1.1.0', 'ADPCM4', 48000, 1],
    ['MLR1 1', 'ADPCM4', 48000, 1],
  ];
  for (const [line, codec, rate, maxCh] of cases) {
    const f = fmt(line);
    check(f.codec === codec && f.rate === rate && f.maxChannels === maxCh,
      `"${line}" -> ${JSON.stringify(f)}, want ${codec} ${rate} ${maxCh}`);
    check(f.slotBytes === C.TRACK_FLASH_SIZE && f.flashMb === null, `"${line}": 312 KB per track without FLASH`);
  }
  // the 7-slot firmware's tokens (device_mode.c), with the values mlr.h gives
  const slotCases = [];
  for (const [L, mb] of [[L20, 2], [L20_16, 16]]) {
    const line = `MLR1 1 FW 2.0.0-dev ROT 100 CV2 LPF CV1M 0 CV2M 0 CODEC PCM12 RATE 32000 MAXCH 1 ` +
      `FLASH ${mb} SLOTS ${L.MLR_NUM_SLOTS} SLOTBYTES ${L.MLR_TRACK_FLASH_SIZE} MAXFRAMES ${L.MLR_MAX_SAMPLES}`;
    const f = fmt(line);
    check(f.codec === 'PCM12' && f.flashMb === mb && f.slots === 7 && f.slotBytes === L.MLR_TRACK_FLASH_SIZE &&
          f.maxFrames === L.MLR_MAX_SAMPLES, `"${line}" -> ${JSON.stringify(f)}`);
    // FLASH alone: the slot size from the layout
    const g = fmt(`MLR1 1 FW 2.0.0-dev CODEC PCM12 RATE 32000 MAXCH 1 FLASH ${mb}`);
    check(g.slotBytes === L.MLR_TRACK_FLASH_SIZE && g.maxFrames === L.MLR_MAX_SAMPLES, `FLASH ${mb} alone -> ${JSON.stringify(g)}`);
    slotCases.push(line);
  }
  console.log(`  ${cases.length + slotCases.length} info headers classified`);

  // what the app calls each card, and the uploads it refuses
  const named = [
    ['MLR1 1 FW 1.2.1 ROT 100 CV2 LPF CV1M 0 CV2M 0', 'MLRws 1.2.1', 'card size not reported'],
    ['MLR1 1 FW 1.3.1 ROT 100 CV2 LPF CV1M 0 CV2M 0', 'MLRws Mono 1.3.1', 'card size not reported'],
    [slotCases[0].replace('2.0.0-dev', '2.0.0').replace('MAXCH 1', 'MAXCH 2'), 'MLRws Stereo 2.0.0', '2 MB card'],
    [slotCases[1].replace('2.0.0-dev', '2.0.0').replace('MAXCH 1', 'MAXCH 2'), 'MLRws Stereo 2.0.0', '16 MB card'],
  ];
  for (const [line, name, card] of named) {
    const d = C.describeCard(fmt(line), name.split(' ').pop());
    check(d.supported && d.name === name && d.summary.startsWith(name) && d.summary.includes(card), `"${line}" -> ${d.summary}`);
  }
  const unknown = fmt('MLR1 1 FW 3.0.0 CODEC PCM16 RATE 48000 MAXCH 2 FLASH 16');
  check(!unknown.supported && unknown.reportedCodec === 'PCM16' && !C.describeCard(unknown, '3.0.0').supported,
    `unknown CODEC: not supported (${C.describeCard(unknown, '3.0.0').summary})`);
  check(/PCM16/.test(C.checkUpload(unknown, C.buildTrackBlob(C.encodeTrack('PCM12', [new Int16Array(10)])), 0)),
    'unknown CODEC: uploads refused');

  // CHIP: the card's flash chip, read at boot (0 = unknown)
  const chipLine = (flash, chip) => named[3][0].replace(`FLASH 16`, `FLASH ${flash} CHIP ${chip}`);
  for (const [flash, chip, wantChip, tooSmall, card] of [[16, 16, 16, false, '16 MB card'], [2, 2, 2, false, '2 MB card'],
    [16, 0, null, false, '16 MB card'], [2, 16, 16, false, '16 MB card'], [16, 2, 2, true, '2 MB program card']]) {
    const f = fmt(chipLine(flash, chip));
    const d = C.describeCard(f, '2.0.0');
    check(f.flashMb === flash && f.chipMb === wantChip && f.chipTooSmall === tooSmall && d.supported === !tooSmall &&
          d.summary.includes(card), `FLASH ${flash} CHIP ${chip} -> chipMb ${f.chipMb}, ${d.summary}`);
  }
  const wrongChip = fmt(chipLine(16, 2));
  const wrongText = '2 MB program card with the 16 MB MLRws Stereo firmware: use a 16 MB card, or MLRws Mono';
  check(C.describeCard(wrongChip, '2.0.0').summary === `MLRws Stereo 2.0.0 · ${wrongText}`,
    `16 MB build on a 2 MB chip: "${C.describeCard(wrongChip, '2.0.0').summary}"`);
  check(C.checkUpload(wrongChip, C.buildTrackBlob(C.encodeTrack('PCM12', [new Int16Array(10)])), 0) === wrongText,
    '16 MB build on a 2 MB chip: uploads refused');

  const f16 = fmt(named[3][0]), f2 = fmt(named[2][0]), f13 = fmt(named[1][0]), f12 = fmt(named[0][0]);
  const mk = (codec, ch, n, bytes = 1 << 30) =>
    C.buildTrackBlob(C.encodeTrack(codec, Array.from({ length: ch }, () => new Int16Array(n))), {}, bytes);
  const ok = mk('PCM12', 2, 1000);
  check(C.checkUpload(f16, ok, 0) === null && C.checkUpload(f2, ok, 5) === null, 'stereo PCM12 track: ok on 2.0 cards');
  check(C.checkUpload(null, ok, 0) !== null, 'no card identified: refused');
  check(C.checkUpload(f16, ok, 6) !== null && C.checkUpload(f16, ok, -1) !== null, 'track out of range: refused');
  check(C.checkUpload(f13, mk('ADPCM6', 1, 1000), 0) === null && C.checkUpload(f12, mk('ADPCM4', 1, 1000), 0) === null,
    'ADPCM tracks: ok on their own firmware');
  for (const [f, codec] of [[f16, 'ADPCM6'], [f16, 'ADPCM4'], [f13, 'PCM12'], [f13, 'ADPCM4'], [f12, 'ADPCM6'], [f12, 'PCM12']]) {
    check(/this is a .* track; the card/.test(C.checkUpload(f, mk(codec, 1, 1000), 0) || ''), `${codec} track on a ${f.codec} card: refused`);
  }
  const s16max = C.maxFrames('PCM12', 2, C.SLOT_BYTES_16MB);
  check(C.checkUpload(f16, mk('PCM12', 2, s16max), 0) === null, '16 MB stereo track of max length: ok on 16 MB');
  check(/holds at most 262144/.test(C.checkUpload(f2, mk('PCM12', 2, s16max), 0)), '16 MB stereo track: refused on 2 MB');
  check(C.checkUpload(f16, mk('PCM12', 2, s16max + 1), 0) !== null, 'one frame over the 16 MB slot: refused');
  const monoCard = fmt(slotCases[1]);  // MAXCH 1
  check(/mono tracks only/.test(C.checkUpload(monoCard, mk('PCM12', 2, 100), 0)), 'stereo track on a mono-only card: refused');
  const lying = mk('PCM12', 1, 1000);
  new DataView(lying.buffer).setUint32(4, 5000, true);
  check(/byte count/.test(C.checkUpload(f16, lying, 0)), 'header disagreeing with the audio: refused');
  // damaged headers in 1.x info lines
  check(C.trackInfoProblem(f13, { sampleCount: 0x0FFFFFFF, audioBytes: 0x7FFFFFF0, channels: 1 }) !== null &&
        C.trackInfoProblem(f13, { sampleCount: 24000, audioBytes: 18000, channels: 1 }) === null &&
        C.trackInfoProblem(f13, { sampleCount: 0, audioBytes: 0, channels: 1 }) === null, 'damaged 1.x header lines flagged');
}

// ======================================================================
section('Legacy 4-bit ADPCM and WAV');
{
  const s16 = to16(sineFloat(5000, 300, 24000, 0.5));
  const blob = C.buildTrackBlob(C.encodeTrack(C.CODEC_ADPCM4, [s16]), meta);
  const dec = C.parseTrackBlob(blob);
  check(dec.codec === C.CODEC_ADPCM4 && dec.sampleCount === 5000 && dec.numKeyframes === 5, '4-bit blob parses');
  check(dec.recordSpeedShift === -2 && dec.recordedChannel === 1 && dec.cv1PitchEnabled === false && dec.rateMark === 0x80, 'metadata round trip');

  const wav = new DataView(C.encodeWav([new Float32Array([0.5, -0.5]), new Float32Array([-1, 1])], 32000));
  check(wav.byteLength === 44 + 8 && wav.getUint16(22, true) === 2 && wav.getUint32(24, true) === 32000 &&
        wav.getUint16(32, true) === 4 && wav.getInt16(44, true) === 16383 && wav.getInt16(46, true) === -32768 &&
        wav.getInt16(48, true) === -16384 && wav.getInt16(50, true) === 32767, 'stereo WAV header and L,R interleave');
}

fs.rmSync(TMP, { recursive: true, force: true });
console.log(`\n${passes} checks passed, ${failures} failed`);

section('App smoke test (MLRws.js in a stub DOM)');
let smokeOk = true;
try {
  execFileSync(process.execPath, [path.join(__dirname, 'app-smoke.js')], { stdio: 'inherit' });
} catch (_) {
  smokeOk = false;
}

section('Card detection (MLRws.js against the firmwares\' sample managers, card_emu)');
let detectOk = true;
try {
  execFileSync(process.execPath, [path.join(__dirname, 'card-detect.js')], { stdio: 'inherit' });
} catch (_) {
  detectOk = false;
}
process.exit(failures || !smokeOk || !detectOk ? 1 : 0);
