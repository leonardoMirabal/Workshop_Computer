/*
 * codecs.js — MLRws track formats: encoders, decoders and track blobs.
 *
 * No DOM or Web Audio in here, so the same file runs in the browser (loaded
 * by index.html before MLRws.js, exposed as the global MLRCodecs) and in
 * Node (require('./codecs.js')) for the tests in test/.
 *
 * Three track formats, told apart by the header magic:
 *   'MLR4' 4-bit IMA ADPCM, mono      firmware 1.2.x and earlier (legacy)
 *   'MLR6' 6-bit ADPCM, mono, 24 kHz  firmware 1.3.x  (adpcm.h, mlr.h)
 *   'MLRP' 12-bit PCM, 1 or 2 ch      firmware 2.0    (pcm12.h, mlr.h)
 *
 * Every track is a 4096-byte header sector (unused bytes 0xFF) followed by
 * the packed audio. Header (little-endian, matches mlr_track_header_t):
 *   0  u32 magic
 *   4  u32 sample_count   (frames for 'MLRP')
 *   8  u32 audio bytes    (adpcm_bytes / audio_bytes)
 *   12 u32 num_keyframes  (ADPCM) | channels ('MLRP')
 *   16 i8  record_speed_shift
 *   17 u8  recorded_channel
 *   18 u8  rate_mark      (0x80 = stored at the card's own rate)
 *   19 u8  cv1_pitch_mode (0 = CV/pulse outputs on, 1 = off)
 *   20 ... ADPCM keyframes, 4 bytes each: i16 predictor, i8 step index, u8 0
 *   20 u8  slot_track ('MLRP'; with seq and check, written by the card: an
 *   24 u32 seq         upload leaves them 0xFF)
 *   28 u32 check
 *
 * Track space per card: firmware 1.x and early 2.0 builds keep 312 KB per
 * track; 2.0 cards split the flash after the firmware and the scene into 7
 * equal slots (6 tracks + a spare) and report the slot size in the info
 * header (FLASH, SLOTS, SLOTBYTES, MAXFRAMES): 256 KB on a 2 MB card,
 * 2304 KB on a 16 MB card (each slot a whole number of 64 KB blocks, its
 * audio starting on one). An upload's blob must fit its slot.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option)
 * any later version. See LICENSE.
 */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.MLRCodecs = api;
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  // ---- Flash layout (mlr.h, CMakeLists.txt) ----
  const HEADER_SIZE = 4096;
  const TRACK_FLASH_SIZE = 312 * 1024;  // per track, firmware before the 7-slot layout
  const AUDIO_SIZE = TRACK_FLASH_SIZE - HEADER_SIZE;
  const FIRMWARE_RESERVE = 160 * 1024;
  const SCENE_SECTORS = 3;
  const NUM_SLOTS = 7;

  /* Bytes per slot of the 7-slot layout on a card of flashMb MB (mlr.h
   * MLR_TRACK_FLASH_SIZE, MLR_SLOT_ALIGN): 262144 on 2 MB, 2359296 on
   * 16 MB. */
  const SLOT_ALIGN = 65536;
  function slotBytesFor(flashMb) {
    const base = Math.ceil((FIRMWARE_RESERVE + SCENE_SECTORS * HEADER_SIZE + HEADER_SIZE) / SLOT_ALIGN) * SLOT_ALIGN -
      HEADER_SIZE;
    return Math.floor((flashMb * 1024 * 1024 - base) / NUM_SLOTS / SLOT_ALIGN) * SLOT_ALIGN;
  }
  const SLOT_BYTES_2MB = slotBytesFor(2);
  const SLOT_BYTES_16MB = slotBytesFor(16);
  const KEYFRAME_INTERVAL = 1024;
  const KEYFRAME_OFFSET = 20;  // bytes before keyframes[] in the ADPCM header
  const RATE_MARK_NATIVE = 0x80;  // MLR_RATE_MARK_24K: audio at the card's own rate

  const MAGIC_ADPCM4 = 0x4D4C5234;  // 'MLR4'
  const MAGIC_ADPCM6 = 0x4D4C5236;  // 'MLR6'
  const MAGIC_PCM12 = 0x4D4C5250;   // 'MLRP'

  const CODEC_ADPCM4 = 'ADPCM4';
  const CODEC_ADPCM6 = 'ADPCM6';
  const CODEC_PCM12 = 'PCM12';

  const RATE_LEGACY = 48000;  // firmware before 1.2.0
  const RATE_ADPCM = 24000;   // firmware 1.2.0 .. 1.3.x
  const RATE_PCM12 = 32000;   // firmware 2.0 default (MLR_SAMPLE_RATE_HZ)

  const CODECS = {
    [CODEC_ADPCM4]: { codec: CODEC_ADPCM4, magic: MAGIC_ADPCM4, bits: 4, label: '4-bit ADPCM' },
    [CODEC_ADPCM6]: { codec: CODEC_ADPCM6, magic: MAGIC_ADPCM6, bits: 6, label: '6-bit ADPCM' },
    [CODEC_PCM12]: { codec: CODEC_PCM12, magic: MAGIC_PCM12, bits: 12, label: '12-bit PCM' },
  };

  function codecForMagic(magic) {
    for (const k of Object.keys(CODECS)) if (CODECS[k].magic === magic) return k;
    return null;
  }

  // MLR_MAX_SAMPLES per codec ((trackBytes - header) * 8 / bits, C integer
  // division); trackBytes: the card's bytes per track (default 312 KB).
  function maxSamples(codec, trackBytes = TRACK_FLASH_SIZE) {
    return Math.floor((trackBytes - HEADER_SIZE) * 8 / CODECS[codec].bits);
  }
  const MAX_KEYFRAMES_ADPCM4 = Math.floor(maxSamples(CODEC_ADPCM4) / KEYFRAME_INTERVAL) + 1;
  const MAX_KEYFRAMES_ADPCM6 = Math.floor(maxSamples(CODEC_ADPCM6) / KEYFRAME_INTERVAL) + 1;

  /* Longest track in frames: 'MLRP' stores frames * channels samples. */
  function maxFrames(codec, channels = 1, trackBytes = TRACK_FLASH_SIZE) {
    if (codec === CODEC_PCM12) return Math.floor(maxSamples(codec, trackBytes) / Math.max(1, channels));
    return maxSamples(codec, trackBytes);
  }

  // ---- Step table shared by both ADPCM codecs (adpcm.h) ----
  const IMA_STEP_TABLE = [
    7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,
    50,55,60,66,73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,
    337,371,408,449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,
    1707,1878,2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,
    6484,7132,7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,
    22385,24623,27086,29794,32767
  ];

  function clampIndex(i) { return i < 0 ? 0 : (i > 88 ? 88 : i); }
  function clamp16(v) { return v > 32767 ? 32767 : (v < -32768 ? -32768 : v); }

  // ---- 4-bit IMA ADPCM, 'MLR4' (unchanged from the original web app) ----
  const IMA_INDEX_TABLE = [-1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8];

  function adpcm4Encode(samples16) {
    const nSamples = samples16.length;
    const bytes = new Uint8Array(Math.ceil(nSamples / 2));
    const keyframes = [];
    let predictor = 0, stepIndex = 0;
    for (let i = 0; i < nSamples; i++) {
      if ((i % KEYFRAME_INTERVAL) === 0) keyframes.push({ predictor, stepIndex });
      const sample = samples16[i];
      const step = IMA_STEP_TABLE[stepIndex];
      let diff = sample - predictor;
      let nybble = 0;
      if (diff < 0) { nybble = 8; diff = -diff; }
      if (diff >= step)     { nybble |= 4; diff -= step; }
      if (diff >= step/2)   { nybble |= 2; diff -= step/2; }
      if (diff >= step/4)   { nybble |= 1; }
      let delta = step >> 3;
      if (nybble & 4) delta += step;
      if (nybble & 2) delta += step >> 1;
      if (nybble & 1) delta += step >> 2;
      predictor = clamp16(predictor + ((nybble & 8) ? -delta : delta));
      stepIndex = clampIndex(stepIndex + IMA_INDEX_TABLE[nybble & 0xF]);
      if ((i & 1) === 0) bytes[i >> 1] = nybble & 0xF;
      else bytes[i >> 1] |= (nybble & 0xF) << 4;
    }
    return { codec: CODEC_ADPCM4, channels: 1, audioBytes: bytes, keyframes, sampleCount: nSamples };
  }

  function adpcm4Decode(bytes, sampleCount) {
    let predictor = 0, stepIndex = 0;
    const out = new Int16Array(sampleCount);
    for (let i = 0; i < sampleCount; i++) {
      const b = bytes[i >> 1];
      const nybble = (i & 1) ? (b >> 4) : (b & 0xF);
      const step = IMA_STEP_TABLE[stepIndex];
      let delta = step >> 3;
      if (nybble & 4) delta += step;
      if (nybble & 2) delta += step >> 1;
      if (nybble & 1) delta += step >> 2;
      predictor = clamp16(predictor + ((nybble & 8) ? -delta : delta));
      stepIndex = clampIndex(stepIndex + IMA_INDEX_TABLE[nybble & 0xF]);
      out[i] = predictor;
    }
    return out;
  }

  // ---- 6-bit ADPCM, 'MLR6' (bit-exact with releases/116_MLRws_Mono/adpcm.h) ----
  const ADPCM6_SIGN = 0x20;
  const ADPCM6_MAG_MASK = 0x1F;
  const ADPCM6_INDEX_TABLE = [
    -1, -1, -1, -1, -1,  1,  2,  2,  3,  3,  4,  4,  5,  6,  6,  7,
     7,  8,  8,  9,  9, 10, 10, 11, 12, 12, 13, 13, 14, 14, 15, 15
  ];

  function adpcm6Delta(step, mag) {
    let delta = step >> 5;
    if (mag & 16) delta += step;
    if (mag & 8)  delta += step >> 1;
    if (mag & 4)  delta += step >> 2;
    if (mag & 2)  delta += step >> 3;
    if (mag & 1)  delta += step >> 4;
    return delta;
  }

  function adpcm6BytesFor(samples) { return Math.floor((samples * 6 + 7) / 8); }

  /* One sample -> 6-bit code; s = { predictor, stepIndex } is updated. */
  function adpcm6EncodeSample(sample, s) {
    const step = IMA_STEP_TABLE[s.stepIndex];
    let diff = sample - s.predictor;
    let code = 0;
    if (diff < 0) { code = ADPCM6_SIGN; diff = -diff; }
    if (diff >= step)      { code |= 16; diff -= step; }
    if (diff >= step >> 1) { code |= 8;  diff -= step >> 1; }
    if (diff >= step >> 2) { code |= 4;  diff -= step >> 2; }
    if (diff >= step >> 3) { code |= 2;  diff -= step >> 3; }
    if (diff >= step >> 4) { code |= 1; }
    const delta = adpcm6Delta(step, code & ADPCM6_MAG_MASK);
    s.predictor = clamp16(s.predictor + ((code & ADPCM6_SIGN) ? -delta : delta));
    s.stepIndex = clampIndex(s.stepIndex + ADPCM6_INDEX_TABLE[code & ADPCM6_MAG_MASK]);
    return code;
  }

  function adpcm6DecodeSample(code, s) {
    const step = IMA_STEP_TABLE[s.stepIndex];
    const delta = adpcm6Delta(step, code & ADPCM6_MAG_MASK);
    s.predictor = clamp16(s.predictor + ((code & ADPCM6_SIGN) ? -delta : delta));
    s.stepIndex = clampIndex(s.stepIndex + ADPCM6_INDEX_TABLE[code & ADPCM6_MAG_MASK]);
    return s.predictor;
  }

  /* Encode like the firmware's recorder (mlr.c rec_push16): encoder starts at
   * predictor 0 / step index 0, code n at bit 6n little-endian, keyframe 0 is
   * the start state and keyframe k the state after k * 1024 samples (taken
   * while fewer than MLR_MAX_KEYFRAMES are stored). */
  function adpcm6Encode(samples16) {
    const n = samples16.length;
    const bytes = new Uint8Array(adpcm6BytesFor(n));
    const s = { predictor: 0, stepIndex: 0 };
    const keyframes = [{ predictor: 0, stepIndex: 0 }];
    for (let i = 0; i < n; i++) {
      const code = adpcm6EncodeSample(samples16[i], s);
      const bit = i * 6;
      const v = code << (bit & 7);
      bytes[bit >> 3] |= v & 0xFF;
      if (v > 0xFF) bytes[(bit >> 3) + 1] |= v >> 8;
      if (((i + 1) % KEYFRAME_INTERVAL) === 0 && keyframes.length < MAX_KEYFRAMES_ADPCM6) {
        keyframes.push({ predictor: s.predictor, stepIndex: s.stepIndex });
      }
    }
    return { codec: CODEC_ADPCM6, channels: 1, audioBytes: bytes, keyframes, sampleCount: n };
  }

  /* The code of sample n (adpcm_code_at); a byte past the end reads as 0xFF. */
  function adpcm6CodeAt(bytes, n) {
    const bit = n * 6;
    const p = bit >> 3;
    const hi = p + 1 < bytes.length ? bytes[p + 1] : 0xFF;
    return ((bytes[p] | (hi << 8)) >> (bit & 7)) & 0x3F;
  }

  function adpcm6Decode(bytes, sampleCount, start = { predictor: 0, stepIndex: 0 }) {
    const s = { predictor: start.predictor, stepIndex: start.stepIndex };
    const out = new Int16Array(sampleCount);
    for (let i = 0; i < sampleCount; i++) out[i] = adpcm6DecodeSample(adpcm6CodeAt(bytes, i), s);
    return out;
  }

  // ---- 12-bit PCM, 'MLRP' (bit-exact with releases/117_MLRws_Stereo/pcm12.h) ----
  function pcm12BytesFor(samples) { return Math.floor((samples * 12 + 7) / 8); }

  /* 16-bit-scale sample -> 12-bit code (pcm12_from16: round to a step of 16, clamp). */
  function pcm12From16(s16) {
    let v = (s16 + 8) >> 4;
    if (v > 2047) v = 2047;
    if (v < -2048) v = -2048;
    return v & 0xFFF;
  }

  /* Sample n of a packed stream at 16-bit scale (pcm12_at). */
  function pcm12At(bytes, n) {
    const p = n + (n >> 1);
    const hi = p + 1 < bytes.length ? bytes[p + 1] : 0xFF;
    let v = bytes[p] | (hi << 8);
    if (n & 1) v >>= 4;
    return ((v & 0xFFF) << 20) >> 16;
  }

  /* Pack interleaved 16-bit-scale samples: sample n at bit 12n, little-endian. */
  function pcm12Pack(samples16) {
    const n = samples16.length;
    const bytes = new Uint8Array(pcm12BytesFor(n));
    for (let i = 0; i < n; i++) {
      const c = pcm12From16(samples16[i]);
      const p = i + (i >> 1);
      if (i & 1) {
        bytes[p] |= (c & 0x0F) << 4;
        bytes[p + 1] = c >> 4;
      } else {
        bytes[p] = c & 0xFF;
        bytes[p + 1] |= c >> 8;
      }
    }
    return bytes;
  }

  /* channels16: one Int16Array per channel (1 or 2, equal lengths). Frame f
   * holds channel c at sample f * channels + c (stereo: L then R). */
  function pcm12Encode(channels16) {
    const ch = channels16.length;
    if (ch < 1 || ch > 2) throw new Error('12-bit PCM tracks hold 1 or 2 channels');
    const frames = channels16[0].length;
    const inter = new Int16Array(frames * ch);
    for (let f = 0; f < frames; f++) {
      for (let c = 0; c < ch; c++) inter[f * ch + c] = channels16[c][f];
    }
    return { codec: CODEC_PCM12, channels: ch, audioBytes: pcm12Pack(inter), keyframes: [], sampleCount: frames };
  }

  /* -> one Int16Array per channel, 16-bit scale (code << 4). */
  function pcm12Decode(bytes, frames, channels) {
    const out = [];
    for (let c = 0; c < channels; c++) out.push(new Int16Array(frames));
    for (let f = 0; f < frames; f++) {
      for (let c = 0; c < channels; c++) out[c][f] = pcm12At(bytes, f * channels + c);
    }
    return out;
  }

  // ---- Encode / blobs ----

  /* channels16: Int16Array per channel. ADPCM formats are mono: pass one. */
  function encodeTrack(codec, channels16) {
    switch (codec) {
      case CODEC_ADPCM4: return adpcm4Encode(channels16[0]);
      case CODEC_ADPCM6: return adpcm6Encode(channels16[0]);
      case CODEC_PCM12: return pcm12Encode(channels16);
      default: throw new Error('Unknown codec ' + codec);
    }
  }

  /* encoded: from encodeTrack. meta: recordSpeedShift, recordedChannel,
   * cv1PitchEnabled, rateMark. trackBytes: the card's bytes per track.
   * Returns header sector + audio. */
  function buildTrackBlob(encoded, meta = {}, trackBytes = TRACK_FLASH_SIZE) {
    const { codec, audioBytes, keyframes, sampleCount, channels } = encoded;
    const {
      recordSpeedShift = 0,
      recordedChannel = 0,
      cv1PitchEnabled = false,
      rateMark = RATE_MARK_NATIVE,
    } = meta;
    const header = new Uint8Array(HEADER_SIZE).fill(0xFF);
    const hdr = new DataView(header.buffer);

    hdr.setUint32(0, CODECS[codec].magic, true);
    hdr.setUint32(4, sampleCount, true);
    hdr.setUint32(8, audioBytes.length, true);
    if (codec === CODEC_PCM12) {
      hdr.setUint32(12, channels, true);
    } else {
      const maxKf = codec === CODEC_ADPCM6 ? MAX_KEYFRAMES_ADPCM6 : MAX_KEYFRAMES_ADPCM4;
      const nKf = Math.min(keyframes.length, maxKf);
      hdr.setUint32(12, nKf, true);
      for (let i = 0; i < nKf; i++) {
        const off = KEYFRAME_OFFSET + i * 4;
        hdr.setInt16(off, keyframes[i].predictor, true);
        hdr.setInt8(off + 2, keyframes[i].stepIndex);
        hdr.setUint8(off + 3, 0);
      }
    }
    hdr.setInt8(16, recordSpeedShift);
    hdr.setUint8(17, recordedChannel & 0x01);
    hdr.setUint8(18, rateMark);
    hdr.setUint8(19, cv1PitchEnabled ? 0 : 1);

    const total = new Uint8Array(HEADER_SIZE + audioBytes.length);
    total.set(header, 0);
    total.set(audioBytes, HEADER_SIZE);
    if (total.length > trackBytes) {
      throw new Error(`data too large (${total.length} > ${trackBytes})`);
    }
    return total;
  }

  /* Parse a track blob (as read from the card) into its fields and audio:
   * channels16 = one Int16Array per channel at 16-bit scale. Null if the
   * magic is unknown or the track is empty. */
  function parseTrackBlob(data) {
    if (!data || data.length < HEADER_SIZE) return null;
    const dv = new DataView(data.buffer, data.byteOffset, data.byteLength);
    const codec = codecForMagic(dv.getUint32(0, true));
    if (!codec) return null;
    const sampleCount = dv.getUint32(4, true);
    const audioByteCount = dv.getUint32(8, true);
    const field12 = dv.getUint32(12, true);
    const info = {
      codec,
      sampleCount,
      audioByteCount,
      channels: codec === CODEC_PCM12 ? field12 : 1,
      numKeyframes: codec === CODEC_PCM12 ? 0 : field12,
      recordSpeedShift: dv.getInt8(16),
      recordedChannel: dv.getUint8(17) & 0x01,
      rateMark: dv.getUint8(18),
      cv1PitchEnabled: dv.getUint8(19) !== 1,
    };
    if (sampleCount === 0) return null;
    const audio = data.subarray(HEADER_SIZE);
    if (codec === CODEC_ADPCM4) {
      info.channels16 = [adpcm4Decode(audio, sampleCount)];
    } else if (codec === CODEC_ADPCM6) {
      const kf0 = info.numKeyframes > 0
        ? { predictor: dv.getInt16(KEYFRAME_OFFSET, true), stepIndex: clampIndex(dv.getInt8(KEYFRAME_OFFSET + 2)) }
        : { predictor: 0, stepIndex: 0 };
      info.channels16 = [adpcm6Decode(audio, sampleCount, kf0)];
    } else {
      if (info.channels < 1 || info.channels > 2) return null;
      if (audio.length < pcm12BytesFor(sampleCount * info.channels)) return null;
      info.channels16 = pcm12Decode(audio, sampleCount, info.channels);
    }
    return info;
  }

  // ---- Card format from the sample-manager info header ----

  function parseVersion(version) {
    const [maj = 0, min = 0] = String(version || '').split('.').map((n) => parseInt(n, 10) || 0);
    return { maj, min };
  }

  /* headerParts: the 'MLR1 ...' line split on spaces. The 2.0 firmware
   * reports 'CODEC PCM12 RATE <hz> MAXCH <n>'; older firmware doesn't, so
   * the version decides: 2.x 12-bit PCM, 1.3.x 6-bit ADPCM at 24 kHz, 1.2.x
   * 4-bit ADPCM at 24 kHz, earlier 4-bit ADPCM at 48 kHz. The 7-slot
   * firmware adds 'FLASH <MB> SLOTS <n> SLOTBYTES <bytes> MAXFRAMES <n>';
   * without them a track has 312 KB. maxFrames: longest mono track.
   * FLASH is the build's layout; 'CHIP <MB>' (later 2.0 builds) is the
   * card's flash chip as read at boot (0 = unknown). chipTooSmall: a 16 MB
   * build on a 2 MB card, which refuses every upload. */
  function cardFormatFromInfo(headerParts, firmwareVersion) {
    const token = (name) => {
      const i = headerParts.indexOf(name);
      return i >= 0 ? headerParts[i + 1] : undefined;
    };
    const { maj, min } = parseVersion(firmwareVersion);
    let codec;
    const reported = token('CODEC');
    /* A track format this app doesn't know (newer firmware): keep a guess
     * for the display, but write nothing (supported: false). */
    const supported = !reported || !!CODECS[reported];
    if (reported && CODECS[reported]) codec = reported;
    else if (maj >= 2) codec = CODEC_PCM12;
    else if (maj === 1 && min >= 3) codec = CODEC_ADPCM6;
    else codec = CODEC_ADPCM4;

    let rate = parseInt(token('RATE'), 10);
    if (!(rate >= 8000 && rate <= 96000)) {
      if (codec === CODEC_PCM12) rate = RATE_PCM12;
      else if (maj > 1 || (maj === 1 && min >= 2)) rate = RATE_ADPCM;
      else rate = RATE_LEGACY;
    }
    let maxChannels = parseInt(token('MAXCH'), 10);
    if (!(maxChannels >= 1)) maxChannels = 1;
    if (codec !== CODEC_PCM12) maxChannels = 1;
    maxChannels = Math.min(2, maxChannels);

    const flashMb = parseInt(token('FLASH'), 10) || null;
    const chipMb = parseInt(token('CHIP'), 10) || null;
    const chipTooSmall = !!(flashMb && chipMb && chipMb < flashMb);
    const slots = parseInt(token('SLOTS'), 10) || null;
    let slotBytes = parseInt(token('SLOTBYTES'), 10);
    if (!(slotBytes > HEADER_SIZE)) slotBytes = flashMb ? slotBytesFor(flashMb) : TRACK_FLASH_SIZE;
    let frames = parseInt(token('MAXFRAMES'), 10);
    if (!(frames > 0)) frames = maxFrames(codec, 1, slotBytes);
    return {
      codec, rate, maxChannels, reported: !!reported, supported, reportedCodec: reported || null,
      flashMb, chipMb, chipTooSmall, slots, slotBytes, maxFrames: frames,
    };
  }

  // ---- What the app tells the user about the connected card ----

  /* Product per track format: 'MLRP' tracks are MLRws Stereo (2.0, releases/
   * 117_MLRws_Stereo), 'MLR6' MLRws Mono (1.3.x, 116_MLRws_Mono), 'MLR4'
   * MLRws 1.2.x and earlier (15_MLRws). */
  const PRODUCTS = { [CODEC_PCM12]: 'MLRws Stereo', [CODEC_ADPCM6]: 'MLRws Mono', [CODEC_ADPCM4]: 'MLRws' };

  /* fmt: from cardFormatFromInfo; version: the FW token. Card size: the
   * chip (CHIP) when the firmware reports it, else the build's flash layout
   * (FLASH, earlier 2.0 builds); 1.x firmware reports neither, and keeps its
   * tracks in the first 2 MB on any card. */
  function describeCard(fmt, version) {
    const product = PRODUCTS[fmt.codec] || 'MLRws';
    const name = `${product} ${version || '?'}`;
    const cardMb = fmt.chipMb || fmt.flashMb;
    const card = cardMb ? `${cardMb} MB card` : null;
    const cardText = card || 'card size not reported (this firmware uses 2 MB of any card)';
    const ch = fmt.maxChannels >= 2 ? 'mono or stereo' : 'mono';
    const format = `${CODECS[fmt.codec].label} ${+(fmt.rate / 1000).toFixed(1)} kHz, ${ch}`;
    const secs = (n) => (n / fmt.rate).toFixed(1);
    const mono = maxFrames(fmt.codec, 1, fmt.slotBytes);
    const maxText = fmt.maxChannels >= 2
      ? `up to ${secs(mono)} s per track (${secs(maxFrames(fmt.codec, 2, fmt.slotBytes))} s stereo)`
      : `up to ${secs(mono)} s per track`;
    if (fmt.chipTooSmall) {
      return {
        product, name, card, supported: false,
        summary: `${name} · ${chipTooSmallText(fmt)}`,
      };
    }
    if (!fmt.supported) {
      return {
        product, name, card, supported: false,
        summary: `${name}: track format ${fmt.reportedCodec} is not one this app knows. Uploads are off; update the app.`,
      };
    }
    return { product, name, card, supported: true, format, maxText, summary: `${name} · ${cardText} · ${format} · ${maxText}` };
  }

  /* A build bigger than the card's chip (16 MB firmware on a 2 MB card). */
  function chipTooSmallText(fmt) {
    return `${fmt.chipMb} MB program card with the ${fmt.flashMb} MB ${PRODUCTS[fmt.codec] || 'MLRws'} firmware: ` +
      `use a ${fmt.flashMb} MB card, or MLRws Mono`;
  }

  /* Bytes of packed audio for a track of `frames` frames. */
  function audioBytesFor(codec, frames, channels = 1) {
    if (codec === CODEC_PCM12) return pcm12BytesFor(frames * channels);
    if (codec === CODEC_ADPCM6) return adpcm6BytesFor(frames);
    return Math.ceil(frames / 2);
  }

  /* An info-header track line (sampleCount, audioBytes, channels) the card
   * can't hold: a damaged header. 2.0 firmware checks its headers and
   * reports those empty; 1.x reports what the header says. -> reason or null. */
  function trackInfoProblem(fmt, t) {
    if (!t || !(t.sampleCount > 0)) return null;
    const ch = t.channels || 1;
    if (ch > fmt.maxChannels) return `${ch} channels on a ${fmt.maxChannels === 1 ? 'mono' : 'stereo'} card`;
    const max = maxFrames(fmt.codec, ch, fmt.slotBytes);
    if (t.sampleCount > max) return `${t.sampleCount} samples, more than a track holds (${max})`;
    if (!(t.audioBytes > 0) || t.audioBytes > fmt.slotBytes - HEADER_SIZE) return `${t.audioBytes} audio bytes, more than a track holds`;
    return null;
  }

  /* Refuse a track blob this card can't take: another firmware's format,
   * longer than the card's track slot, more channels than it plays, or a
   * header that disagrees with the data. fmt: from cardFormatFromInfo (null:
   * no card identified). -> reason or null (safe to send). */
  function checkUpload(fmt, blob, track) {
    if (!fmt) return 'no card identified yet: connect and wait for its tracks to load';
    if (fmt.chipTooSmall) return chipTooSmallText(fmt);
    if (!fmt.supported) return `the card stores tracks as ${fmt.reportedCodec}, a format this app doesn't write`;
    if (!(Number.isInteger(track) && track >= 0 && track < 6)) return `no track ${track}`;
    if (!blob || blob.length < HEADER_SIZE) return 'the track has no header';
    const dv = new DataView(blob.buffer, blob.byteOffset, blob.byteLength);
    const codec = codecForMagic(dv.getUint32(0, true));
    const want = CODECS[fmt.codec];
    if (codec !== fmt.codec) {
      const what = codec ? `${CODECS[codec].label} (${PRODUCTS[codec]})` : 'unknown-format';
      return `this is a ${what} track; the card (${PRODUCTS[fmt.codec]}) stores ${want.label} tracks`;
    }
    if (blob.length > fmt.slotBytes) {
      return `the track takes ${blob.length} bytes; a track on this ${fmt.flashMb ? fmt.flashMb + ' MB ' : ''}card holds at most ${fmt.slotBytes}`;
    }
    const frames = dv.getUint32(4, true), audio = dv.getUint32(8, true);
    const ch = codec === CODEC_PCM12 ? dv.getUint32(12, true) : 1;
    if (ch < 1 || ch > 2) return `${ch} channels`;
    if (ch > fmt.maxChannels) return 'a stereo track, but this card plays mono tracks only';
    const max = maxFrames(codec, ch, fmt.slotBytes);
    if (frames < 1 || frames > max) return `${frames} frames; a track on this card holds 1 to ${max}`;
    if (audio !== blob.length - HEADER_SIZE || audio !== audioBytesFor(codec, frames, ch)) {
      return 'the header\'s byte count disagrees with the audio';
    }
    return null;
  }

  // ---- Resampling and WAV ----

  /* Linear-interpolation resample of float samples (-1..1) to 16-bit scale. */
  function resampleTo16(srcData, srcRate, targetRate, gain = 1.0) {
    const ratio = targetRate / srcRate;
    const outLen = Math.floor(srcData.length * ratio);
    const out = new Int16Array(outLen);
    for (let i = 0; i < outLen; i++) {
      const srcPos = i / ratio;
      const idx = Math.floor(srcPos);
      const frac = srcPos - idx;
      const s0 = srcData[Math.min(idx, srcData.length - 1)];
      const s1 = srcData[Math.min(idx + 1, srcData.length - 1)];
      const val = (s0 + (s1 - s0) * frac) * gain;
      out[i] = Math.max(-32768, Math.min(32767, Math.round(val * 32767)));
    }
    return out;
  }

  /* 16-bit PCM WAV of float channels (one Float32Array each). */
  function encodeWav(channels, sampleRate) {
    const nCh = channels.length;
    const numFrames = nCh ? channels[0].length : 0;
    const dataSize = numFrames * nCh * 2;
    const buf = new ArrayBuffer(44 + dataSize);
    const dv = new DataView(buf);
    dv.setUint32(0, 0x52494646);                        // 'RIFF'
    dv.setUint32(4, 36 + dataSize, true);
    dv.setUint32(8, 0x57415645);                        // 'WAVE'
    dv.setUint32(12, 0x666d7420);                       // 'fmt '
    dv.setUint32(16, 16, true);
    dv.setUint16(20, 1, true);                          // PCM
    dv.setUint16(22, nCh, true);
    dv.setUint32(24, sampleRate, true);
    dv.setUint32(28, sampleRate * nCh * 2, true);       // byte rate
    dv.setUint16(32, nCh * 2, true);                    // block align
    dv.setUint16(34, 16, true);                         // bits per sample
    dv.setUint32(36, 0x64617461);                       // 'data'
    dv.setUint32(40, dataSize, true);
    for (let i = 0; i < numFrames; i++) {
      for (let ch = 0; ch < nCh; ch++) {
        const s = Math.max(-1, Math.min(1, channels[ch][i]));
        dv.setInt16(44 + (i * nCh + ch) * 2, s < 0 ? s * 32768 : s * 32767, true);
      }
    }
    return buf;
  }

  return {
    HEADER_SIZE, TRACK_FLASH_SIZE, AUDIO_SIZE, KEYFRAME_INTERVAL, KEYFRAME_OFFSET,
    NUM_SLOTS, SLOT_BYTES_2MB, SLOT_BYTES_16MB, slotBytesFor,
    RATE_MARK_NATIVE, MAGIC_ADPCM4, MAGIC_ADPCM6, MAGIC_PCM12,
    CODEC_ADPCM4, CODEC_ADPCM6, CODEC_PCM12, CODECS,
    RATE_LEGACY, RATE_ADPCM, RATE_PCM12,
    MAX_KEYFRAMES_ADPCM4, MAX_KEYFRAMES_ADPCM6,
    codecForMagic, maxSamples, maxFrames,
    adpcm4Encode, adpcm4Decode,
    adpcm6Encode, adpcm6Decode, adpcm6EncodeSample, adpcm6DecodeSample, adpcm6BytesFor, adpcm6CodeAt,
    pcm12From16, pcm12At, pcm12Pack, pcm12Encode, pcm12Decode, pcm12BytesFor,
    encodeTrack, buildTrackBlob, parseTrackBlob,
    cardFormatFromInfo, parseVersion,
    PRODUCTS, describeCard, audioBytesFor, trackInfoProblem, checkUpload,
    resampleTo16, encodeWav,
  };
});
