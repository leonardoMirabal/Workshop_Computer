// ---- Constants (must match firmware mlr.h) ----
// Track formats, encoders and decoders live in codecs.js (MLRCodecs).
const MLRC = window.MLRCodecs;
const MLR_NUM_TRACKS = 6;

/**
 * The connected card's track format, from its info header (see
 * MLRCodecs.cardFormatFromInfo): codec ADPCM4 ('MLR4', firmware 1.2.x and
 * earlier), ADPCM6 ('MLR6', 1.3.x) or PCM12 ('MLRP', 2.0), the stored rate
 * at 1x, the most channels per track the card loads, and its bytes per
 * track (slotBytes: 7 slots over the flash on 2.0 cards, 312 KB before).
 * Before a card connects, assume this bundle's own firmware on a 2 MB card
 * (2.0, mono): it has the shortest max length, so connecting a card only
 * ever raises the limit. After a disconnect, keep the last connected
 * card's format.
 */
let cardFormat = {
  codec: MLRC.CODEC_PCM12, rate: MLRC.RATE_PCM12, maxChannels: 1, reported: false,
  flashMb: null, slots: null, slotBytes: MLRC.SLOT_BYTES_2MB,
  maxFrames: MLRC.maxFrames(MLRC.CODEC_PCM12, 1, MLRC.SLOT_BYTES_2MB),
};

/** Channels an upload of this track stores: stereo only on a card that
 *  loads stereo 12-bit PCM tracks, with a stereo source; else mono. */
function uploadChannels(st) {
  return cardFormat.codec === MLRC.CODEC_PCM12 && cardFormat.maxChannels >= 2 &&
    st && st.audioBuffer && st.audioBuffer.numberOfChannels >= 2 ? 2 : 1;
}

/** Longest upload in frames (at the record rate) for this many channels. */
function getMaxSamples(channels = 1) {
  return MLRC.maxFrames(cardFormat.codec, channels, cardFormat.slotBytes);
}

function formatLabel(codec, rate, channels) {
  const c = MLRC.CODECS[codec];
  const ch = channels === 2 ? 'stereo' : 'mono';
  return `${c ? c.label : codec} ${+(rate / 1000).toFixed(1)} kHz ${ch}`;
}

const SPEEDS = [
  { name: '0.25×', ratio: 0.25,  frac: 64,   shift: -3 },
  { name: '0.5×',  ratio: 0.5,   frac: 128,  shift: -2 },
  { name: '0.67×', ratio: 171/256, frac: 171, shift: -1 },
  { name: '1×',    ratio: 1.0,   frac: 256,  shift:  0 },
];
function speedShiftToRatio(shift) {
  const clamped = Math.max(-3, Math.min(3, shift | 0));
  switch (clamped) {
    case -3: return 64 / 256;
    case -2: return 128 / 256;
    case -1: return 171 / 256;
    case  1: return 384 / 256;
    case  2: return 512 / 256;
    case  3: return 1024 / 256;
    default: return 1.0;
  }
}
function speedShiftToLabel(shift) {
  const clamped = Math.max(-3, Math.min(3, shift | 0));
  switch (clamped) {
    case -3: return '0.25×';
    case -2: return '0.5×';
    case -1: return '0.67×';
    case  1: return '1.5×';
    case  2: return '2×';
    case  3: return '4×';
    default: return '1×';
  }
}
function speedShiftToIdx(shift) {
  if (shift > 0) shift = 0;  // clamp faster-than-1x to 1x
  return Math.max(0, Math.min(SPEEDS.length - 1, shift + 3));
}
/**
 * Card audio sample rate at 1x: 48 kHz before firmware 1.2.0, 24 kHz for
 * 1.2.x and 1.3.x (ADPCM), 32 kHz by default for 2.0 (12-bit PCM; the 2.0
 * info header reports it as RATE).
 */
const MLR_SAMPLE_RATE_LEGACY = MLRC.RATE_LEGACY;
const MLR_SAMPLE_RATE_CURRENT = MLRC.RATE_ADPCM;  // the rate the filter coefficient tables below are for
function getCardSampleRate() {
  return cardFormat.rate;
}
/**
 * Track header byte 18 (rate_mark). Firmware 1.2.0+ marks tracks stored at
 * the card's own rate with 0x80 (24 kHz for ADPCM tracks, the card's RATE for
 * 12-bit PCM ones); anything else (0..2, the old pan_class byte) is 48 kHz
 * audio from earlier firmware, which 1.2.0 converts at boot.
 */
const MLR_RATE_MARK_24K = MLRC.RATE_MARK_NATIVE;
function sampleRateForMark(rateMark, codec = cardFormat.codec) {
  if (rateMark !== MLR_RATE_MARK_24K) return MLR_SAMPLE_RATE_LEGACY;
  if (codec === MLRC.CODEC_PCM12) {
    return cardFormat.codec === MLRC.CODEC_PCM12 ? cardFormat.rate : MLRC.RATE_PCM12;
  }
  return MLRC.RATE_ADPCM;
}
/** Recording target rate follows the selected varispeed directly. */
function recTargetRate(speed) {
  return getCardSampleRate() * speed.ratio;
}

// ---- Transient detection ----
function detectTransients(audioBuffer, threshold = 0.15, channelIndex = 0) {
  const ch = Math.max(0, Math.min(audioBuffer.numberOfChannels - 1, channelIndex | 0));
  const data = audioBuffer.getChannelData(ch);
  const sr = audioBuffer.sampleRate;
  const windowSize = Math.floor(sr * 0.01); // 10ms windows
  const transients = [0]; // always include start

  let prevEnergy = 0;
  for (let i = 0; i < data.length - windowSize; i += windowSize) {
    let energy = 0;
    for (let j = 0; j < windowSize; j++) {
      energy += data[i + j] * data[i + j];
    }
    energy /= windowSize;

    const diff = energy - prevEnergy;
    if (diff > threshold * threshold && i > 0) {
      // Don't add transients too close together (< 50ms)
      const lastT = transients[transients.length - 1];
      if ((i - lastT) > sr * 0.05) {
        transients.push(i);
      }
    }
    prevEnergy = energy;
  }

  transients.push(data.length); // always include end
  return transients;
}

function snapToTransient(sample, transients) {
  let closest = transients[0];
  let minDist = Math.abs(sample - closest);
  for (const t of transients) {
    const d = Math.abs(sample - t);
    if (d < minDist) { minDist = d; closest = t; }
  }
  return closest;
}

// ---- Resampling (linear interpolation, MLRC.resampleTo16) ----

// ---- Serial communication ----
let port = null;
let reader = null;
let writer = null;
let readBuffer = new Uint8Array(0);
let readBufferWaiters = [];
let isDisconnecting = false;
let selectedPort = null;
let selectedPortInfo = null;
let autoReconnectEnabled = false;
let autoReconnectTimer = null;
let isManualDisconnect = false;
let reconnectInProgress = false;
let firmwareVersion = null;
let cardRotRange = null;  /* CV In 2 rotation range (%) reported by firmware 1.2.1+, else null */
let cardCv2Mode = null;   /* CV In 2 target: 1 = filter cutoff, 0 = rotation; null if not reported */
let cardCvTargets = null; /* [CV In 1, CV In 2] track masks (bit t = track t+1, 0 = last touched); null if not reported */
let cardHasPan = false;   /* firmware reports per-track pan + filter: show those instead of channel */

/* Per-track pan (-6 hard Out 1 .. +6 hard Out 2) and low-pass slot (4 = open). */
const MLR_PAN_STEPS = 6;
const MLR_LPF_OPEN = 4;
/* Filter slots: firmware 1.2.x; 1.3.0 and later moved every slot up one
 * (600 Hz .. 8 kHz, mlr.c lpf_coef). Firmware TPT one-pole coefficients G
 * (Q15) at 24 kHz; at other card rates the firmware solves for the same
 * cutoffs, so the 24 kHz table still gives the cutoff to preview. */
const LPF_LABELS_12 = ['250 Hz', '600 Hz', '1.5 kHz', '4 kHz', 'open'];
const LPF_COEF_Q15_12 = [1062, 2441, 5539, 12165, 32768];
const LPF_LABELS_13 = ['600 Hz', '1.5 kHz', '4 kHz', '8 kHz', 'open'];
const LPF_COEF_Q15_13 = [2441, 5539, 12165, 20947, 32768];
/* Firmware 2.0 and Mono 1.3.4: a 3-pole ladder, 100 Hz .. 5 kHz. */
const LPF_LABELS_20 = ['100 Hz', '400 Hz', '1.5 kHz', '5 kHz', 'open'];
const LPF_COEF_Q15_20 = [371, 1434, 4848, 13152, 32768];
function firmwareAtLeast(maj, min, patch) {
  const v = String(firmwareVersion || '').split('.').map(n => parseInt(n, 10) || 0);
  for (const [have, want] of [[v[0] || 0, maj], [v[1] || 0, min], [v[2] || 0, patch]])
    if (have !== want) return have > want;
  return true;
}
function lpfTables() {
  if (cardFormat.codec === MLRC.CODEC_ADPCM4)
    return { labels: LPF_LABELS_12, coef: LPF_COEF_Q15_12, poles: 4 };
  if (cardFormat.codec === MLRC.CODEC_PCM12 || firmwareAtLeast(1, 3, 4))
    return { labels: LPF_LABELS_20, coef: LPF_COEF_Q15_20, poles: 3 };
  return { labels: LPF_LABELS_13, coef: LPF_COEF_Q15_13, poles: 4 };
}
function lpfLabel(slot) {
  return lpfTables().labels[slot];
}

function panLabel(pan) {
  return pan === 0 ? 'C' : (pan < 0 ? `L${-pan}` : `R${pan}`);
}

/* The card's ladder low-pass as an IIR filter at sample rate fs: N (4, or 3
 * from 2.0 / Mono 1.3.4) TPT one-poles H1 = G(1+z^-1)/(1+(2G-1)z^-1) in a k = 1 loop, x2
 * makeup, so H = 2 H1^N / (1 + H1^N). The tanh drive is left out. Returns
 * null when the slot is open (or the cutoff is past Nyquist at fs). */
function ladderIIRCoefficients(slot, fs) {
  const tables = lpfTables();
  const G24 = tables.coef[slot] / 32768;
  if (slot >= MLR_LPF_OPEN || G24 >= 1) return null;
  const fc = Math.atan(G24 / (1 - G24)) * MLR_SAMPLE_RATE_CURRENT / Math.PI;
  if (fc >= 0.49 * fs) return null;
  const g = Math.tan(Math.PI * fc / fs);
  const G = g / (1 + g);
  const a = 2 * G - 1, GN = G ** tables.poles;
  const n = tables.poles === 3 ? [1, 3, 3, 1] : [1, 4, 6, 4, 1];
  const d = n.map((c, i) => c * a ** i);
  return {
    feedforward: n.map(c => 2 * GN * c),
    feedback: d.map((c, i) => c + GN * n[i]),
  };
}
const reconnectDelayMs = 900;
const READ_CHUNK_SIZE = 1024;
const READ_CHUNK_ACK = 0x41; // 'A'

function notifyReadBufferWaiters() {
  if (readBufferWaiters.length === 0) return;
  const waiters = readBufferWaiters;
  readBufferWaiters = [];
  for (const resolve of waiters) resolve();
}

/* Wait for the next chunk from the read loop. Always waits, even if the buffer
 * already holds bytes: callers loop until they have what they need, and
 * returning early on a partial reply spins without yielding, which starves
 * the read loop until the caller times out. */
async function waitForIncomingData(timeoutMs = 10000) {
  if (!port || !reader) throw new Error('Disconnected');

  await new Promise((resolve, reject) => {
    const onData = () => {
      clearTimeout(timer);
      resolve();
    };
    const timer = setTimeout(() => {
      readBufferWaiters = readBufferWaiters.filter(fn => fn !== onData);
      reject(new Error('Timeout waiting for data'));
    }, Math.max(1, timeoutMs));
    readBufferWaiters.push(onData);
  });
}

function isSerialConnected() {
  return !!port && !!writer && !!reader;
}

function updateConnectButton() {
  const btn = document.getElementById('connect-btn');
  const connected = isSerialConnected();
  if (btn) btn.textContent = connected ? 'Disconnect' : 'Connect';

  for (let t = 0; t < MLR_NUM_TRACKS; t++) {
    const cvSel = document.getElementById(`cv1pitch-${t}`);
    const info = getDeviceTrackInfo(t);
    const hasContent = !!(info && info.sampleCount > 0);
    if (cvSel) cvSel.disabled = !connected || !hasContent;
  }
}

function getPortInfo(serialPort) {
  try {
    return serialPort?.getInfo?.() || null;
  } catch (_) {
    return null;
  }
}

function isSamePort(portA, portB, preferredInfo = null) {
  if (!portA || !portB) return false;
  if (portA === portB) return true;

  const infoA = getPortInfo(portA);
  const infoB = preferredInfo || getPortInfo(portB);
  if (!infoA || !infoB) return false;

  return infoA.usbVendorId === infoB.usbVendorId &&
         infoA.usbProductId === infoB.usbProductId;
}

function findMatchingPort(ports, preferredPort, preferredInfo = null) {
  if (!Array.isArray(ports) || ports.length === 0) return null;

  const exactMatch = ports.find(serialPort => serialPort === preferredPort);
  if (exactMatch) return exactMatch;

  if (!preferredInfo) return null;

  return ports.find(serialPort => {
    const info = getPortInfo(serialPort);
    if (!info) return false;
    return info.usbVendorId === preferredInfo.usbVendorId &&
           info.usbProductId === preferredInfo.usbProductId;
  }) || null;
}

function clearAutoReconnectTimer() {
  if (!autoReconnectTimer) return;
  clearTimeout(autoReconnectTimer);
  autoReconnectTimer = null;
}

function scheduleAutoReconnect(delay = reconnectDelayMs) {
  if (!autoReconnectEnabled || isSerialConnected() || !selectedPort || autoReconnectTimer || reconnectInProgress) {
    return;
  }

  autoReconnectTimer = setTimeout(async () => {
    autoReconnectTimer = null;
    if (!autoReconnectEnabled || isSerialConnected() || reconnectInProgress) return;
    await reconnectToSelectedPort();
  }, delay);
}

async function serialDisconnect(showStatusMessage = true) {
  isDisconnecting = true;

  const currentPort = port;
  const currentReader = reader;
  const currentWriter = writer;

  port = null;
  reader = null;
  writer = null;
  readBuffer = new Uint8Array(0);
  firmwareVersion = null;
  cardRotRange = null;
  cardCv2Mode = null;
  cardCvTargets = null;
  cardHasPan = false;
  updateTrackControlsMode();
  notifyReadBufferWaiters();
  updateFirmwareVersionLabel();
  updateCardSettingsUI();
  updateConnectButton();

  try {
    if (currentReader) await currentReader.cancel();
  } catch (_) {}

  try {
    if (currentReader) currentReader.releaseLock();
  } catch (_) {}

  try {
    if (currentWriter) currentWriter.releaseLock();
  } catch (_) {}

  try {
    if (currentPort) await currentPort.close();
  } catch (_) {}

  isDisconnecting = false;
  if (showStatusMessage) setStatus('Disconnected');
}

async function manualSerialDisconnect() {
  isManualDisconnect = true;
  autoReconnectEnabled = false;
  clearAutoReconnectTimer();
  await serialDisconnect();
}

function clearDeviceVisualsAndBuffers() {
  deviceTrackInfo = [];
  stopAllPreviews();

  for (let t = 0; t < MLR_NUM_TRACKS; t++) {
    const st = trackState[t];
    if (st) {
      st.audioBuffer = null;
      st.transients = [];
      st.cropStart = 0;
      st.cropEnd = 0;
      st.recordSpeedShift = 0;
      st.cv1PitchEnabled = false;
    }

    const info = document.getElementById(`info-${t}`);
    if (info) info.textContent = 'empty';

    const pbar = document.getElementById(`pbar-${t}`);
    if (pbar) pbar.style.width = '0%';

    const fileInput = document.getElementById(`file-${t}`);
    if (fileInput) fileInput.value = '';

    const cvSel = document.getElementById(`cv1pitch-${t}`);
    if (cvSel) cvSel.checked = false;

    const ph = document.getElementById(`playhead-${t}`);
    if (ph) ph.style.display = 'none';

    drawWaveform(t);
  }
}

async function handleUnexpectedDisconnect(message) {
  await serialDisconnect(false);
  clearDeviceVisualsAndBuffers();
  setStatus(message);
  if (autoReconnectEnabled && !isManualDisconnect && selectedPort) {
    scheduleAutoReconnect();
  }
}

async function chooseReconnectPort() {
  if (!selectedPort) return null;

  if (navigator.serial && typeof navigator.serial.getPorts === 'function') {
    try {
      const availablePorts = await navigator.serial.getPorts();
      const matchingPort = findMatchingPort(availablePorts, selectedPort, selectedPortInfo);
      if (matchingPort) return matchingPort;
    } catch (_) {}
  }

  return selectedPort;
}

async function openSerialPort(nextPort, auto = false) {
  port = nextPort;
  await port.open({ baudRate: 115200 });
  writer = port.writable.getWriter();
  const r = port.readable.getReader();
  reader = r;
  readBuffer = new Uint8Array(0);
  notifyReadBufferWaiters();
  readLoop(r);
  if (!auto) setStatus('Connected — preparing device...');
  updateConnectButton();
}

async function serialConnect(options = {}) {
  const { auto = false } = options;

  if (isSerialConnected()) {
    await serialDisconnect(false);
  }

  const rememberedPort = await chooseReconnectPort();
  if (rememberedPort) {
    try {
      await openSerialPort(rememberedPort, auto);
      return;
    } catch (e) {
      if (port || reader || writer) {
        await serialDisconnect(false);
      }
      if (auto) throw e;
    }
  }

  if (auto) throw new Error('No previously permitted serial port found');

  const requestedPort = await navigator.serial.requestPort();
  await openSerialPort(requestedPort, false);
}

async function rememberConnectedPort() {
  selectedPort = port;
  selectedPortInfo = getPortInfo(port);
  autoReconnectEnabled = true;
  isManualDisconnect = false;
  clearAutoReconnectTimer();
}

async function reconnectToSelectedPort() {
  if (reconnectInProgress || isSerialConnected()) return;

  reconnectInProgress = true;
  try {
    setStatus('Attempting to reconnect...');
    await serialConnect({ auto: true });
    await initialiseDeviceConnection();
    await rememberConnectedPort();
  } catch (e) {
    if (port || reader || writer) {
      await serialDisconnect(false);
    }
    if (autoReconnectEnabled && selectedPort) {
      setStatus('Attempting to reconnect...');
    }
  } finally {
    reconnectInProgress = false;
    if (autoReconnectEnabled && !isSerialConnected() && selectedPort) {
      scheduleAutoReconnect();
    }
  }
}

async function readLoop(r) {
  try {
    while (true) {
      const { value, done } = await r.read();
      if (done) break;
      if (value) {
        const merged = new Uint8Array(readBuffer.length + value.length);
        merged.set(readBuffer);
        merged.set(value, readBuffer.length);
        readBuffer = merged;
        notifyReadBufferWaiters();
      }
    }
  } catch (e) {
    if (!isDisconnecting) {
      await handleUnexpectedDisconnect('Disconnected: ' + e.message);
      return;
    }
  } finally {
    try { r.releaseLock(); } catch (_) {}
    if (!isDisconnecting && reader === r) {
      await handleUnexpectedDisconnect('Disconnected');
    }
  }
}

async function serialWrite(data) {
  if (typeof data === 'string') {
    await writer.write(new TextEncoder().encode(data));
  } else {
    await writer.write(data);
  }
}

async function waitForBytes(n, timeoutMs = 30000) {
  const deadline = Date.now() + timeoutMs;
  while (readBuffer.length < n) {
    const remaining = deadline - Date.now();
    if (remaining <= 0) throw new Error('Timeout waiting for data');
    await waitForIncomingData(remaining);
  }
  const result = readBuffer.slice(0, n);
  readBuffer = readBuffer.slice(n);
  return result;
}

async function waitForLine(timeoutMs = 10000) {
  const deadline = Date.now() + timeoutMs;
  while (true) {
    const idx = readBuffer.indexOf(10); // newline
    if (idx >= 0) {
      const line = new TextDecoder().decode(readBuffer.slice(0, idx)).trim();
      readBuffer = readBuffer.slice(idx + 1);
      return line;
    }
    const remaining = deadline - Date.now();
    if (remaining <= 0) throw new Error('Timeout waiting for line');
    await waitForIncomingData(remaining);
  }
}

async function yieldToUi() {
  await new Promise(resolve => setTimeout(resolve, 0));
}

// ---- Protocol sync ----
function findByteSequence(haystack, needle) {
  for (let i = 0; i <= haystack.length - needle.length; i++) {
    let match = true;
    for (let j = 0; j < needle.length; j++) {
      if (haystack[i + j] !== needle[j]) { match = false; break; }
    }
    if (match) return i;
  }
  return -1;
}

/**
 * Send 'X' sync/cancel command and wait for firmware to respond with "SYNC\n".
 * Drains any stale data (e.g. from a stuck read stream) in the process.
 * Falls back gracefully if firmware is older and doesn't support 'X'.
 */
async function cmdSync(required = true) {
  if (!port || !writer) return;
  readBuffer = new Uint8Array(0);
  await serialWrite('X');
  const syncMarker = new TextEncoder().encode('SYNC\n');
  const deadline = Date.now() + 2000;
  while (Date.now() < deadline) {
    const idx = findByteSequence(readBuffer, syncMarker);
    if (idx >= 0) {
      readBuffer = readBuffer.slice(idx + syncMarker.length);
      // Brief drain to catch duplicate SYNCs from pipelined requests
      await new Promise(r => setTimeout(r, 30));
      readBuffer = new Uint8Array(0);
      return true;
    }
    try {
      await waitForIncomingData(Math.max(10, deadline - Date.now()));
    } catch (_) {
      break;
    }
  }
  readBuffer = new Uint8Array(0);
  if (required) throw new Error('Device did not acknowledge command sync');
  return false;
}

async function requireInitialSync(timeoutMs = 5000) {
  if (!port || !writer) throw new Error('Disconnected');

  const syncMarker = new TextEncoder().encode('SYNC\n');
  const deadline = Date.now() + timeoutMs;
  readBuffer = new Uint8Array(0);

  while (Date.now() < deadline) {
    await serialWrite('X');
    const attemptDeadline = Math.min(Date.now() + 500, deadline);

    while (Date.now() < attemptDeadline) {
      const idx = findByteSequence(readBuffer, syncMarker);
      if (idx >= 0) {
        readBuffer = readBuffer.slice(idx + syncMarker.length);
        await new Promise(r => setTimeout(r, 30));
        readBuffer = new Uint8Array(0);
        return;
      }

      try {
        await waitForIncomingData(Math.max(10, attemptDeadline - Date.now()));
      } catch (_) {
        break;
      }
    }
  }

  readBuffer = new Uint8Array(0);
  throw new Error('Device did not enter sample-manager mode');
}

async function initialiseDeviceConnection() {
  let lastError = null;
  for (let attempt = 0; attempt < 5; attempt++) {
    try {
      console.debug(`Connection init attempt ${attempt + 1}/5: waking sample manager`);
      setStatus('Waking sample manager...');
      await requireInitialSync();
      setStatus('Reading device metadata...');
      await refreshInfo({ skipSync: true });
      updateUIForDeviceMode();
      setStatus('Loading tracks from device...');
      await readAllTracks();
      console.debug(`Connection init attempt ${attempt + 1}/5 succeeded`);
      return;
    } catch (e) {
      lastError = e;
      console.warn(`Connection init attempt ${attempt + 1}/5 failed:`, e);
      readBuffer = new Uint8Array(0);
      if (attempt < 4) {
        setStatus('Waiting for device to settle...');
        await new Promise(r => setTimeout(r, 250 * (attempt + 1)));
      }
    }
  }
  throw lastError || new Error('Unable to initialise device connection');
}

let deviceTrackInfo = [];

// ---- Track commands ----
async function cmdInfo(options = {}) {
  const { skipSync = false } = options;
  if (!skipSync) await cmdSync();
  await serialWrite('I');

  let infoBytes;
  try {
    const lenBytes = await waitForBytes(4, 2500);
    const infoLen = new DataView(lenBytes.buffer, lenBytes.byteOffset, 4).getUint32(0, true);
    if (infoLen === 0 || infoLen > 512) throw new Error('Invalid metadata length: ' + infoLen);
    infoBytes = await waitForBytes(infoLen, 2500);
  } catch (e) {
    throw new Error('Timed out waiting for metadata frame');
  }

  const lines = new TextDecoder().decode(infoBytes).trim().split('\n');
  const header = lines.shift() || '';
  const headerParts = header.split(' ');
  if (headerParts[0] !== 'MLR1') throw new Error('Bad info response: ' + header);

  firmwareVersion = '1.0';
  const firmwareTokenIndex = headerParts.indexOf('FW');
  if (firmwareTokenIndex >= 0 && headerParts[firmwareTokenIndex + 1]) {
    firmwareVersion = headerParts[firmwareTokenIndex + 1];
  }
  const rotTokenIndex = headerParts.indexOf('ROT');
  cardRotRange = rotTokenIndex >= 0 ? parseInt(headerParts[rotTokenIndex + 1], 10) || null : null;
  const cv2TokenIndex = headerParts.indexOf('CV2');
  const cv2Token = cv2TokenIndex >= 0 ? headerParts[cv2TokenIndex + 1] : null;
  cardCv2Mode = cv2Token === 'LPF' ? 1 : (cv2Token === 'ROT' ? 0 : null);
  /* CV1M/CV2M: track masks. (Earlier 1.2.1 builds sent CV1T/CV2T with one
   * track in a different command format, so those get no target UI.) */
  const cvTargetToken = (name) => {
    const i = headerParts.indexOf(name);
    const v = i >= 0 ? parseInt(headerParts[i + 1], 10) : NaN;
    return v >= 0 && v <= 63 ? v : null;
  };
  const cv1Target = cvTargetToken('CV1M'), cv2Target = cvTargetToken('CV2M');
  cardCvTargets = cv1Target !== null && cv2Target !== null ? [cv1Target, cv2Target] : null;
  /* Track format: the CODEC/RATE/MAXCH tokens (firmware 2.0), else the version. */
  const newFormat = MLRC.cardFormatFromInfo(headerParts, firmwareVersion);
  const formatChanged = newFormat.codec !== cardFormat.codec || newFormat.rate !== cardFormat.rate ||
    newFormat.maxChannels !== cardFormat.maxChannels || newFormat.slotBytes !== cardFormat.slotBytes;
  cardFormat = newFormat;
  updateFirmwareVersionLabel();
  updateCardSettingsUI();
  if (formatChanged) updateUIForDeviceMode();

  const tracks = [];
  let sawEnd = false;
  for (const line of lines) {
    if (line === 'END') {
      sawEnd = true;
      break;
    }

    const parts = line.split(' ');
    if (!/^T\d+$/.test(parts[0]) || parts.length < 4) {
      throw new Error('Bad track line: ' + line);
    }

    /* Field 3 is the keyframe count on ADPCM firmware and the channel count
     * (frames of 1 or 2 samples) on 12-bit PCM firmware. */
    const field3 = parseInt(parts[3], 10);
    const isPcm = cardFormat.codec === MLRC.CODEC_PCM12;
    tracks.push({
      index: parseInt(parts[0].substring(1), 10),
      sampleCount: parseInt(parts[1], 10),
      audioBytes: parseInt(parts[2], 10),
      numKeyframes: isPcm ? 0 : field3,
      channels: isPcm ? (field3 === 2 ? 2 : 1) : 1,
      recordSpeedShift: parts.length > 4 ? parseInt(parts[4], 10) : 0,
      recordedChannel: parts.length > 5 ? (parseInt(parts[5], 10) & 0x01) : null,
      cv1PitchEnabled: parts.length > 6 ? (parseInt(parts[6], 10) !== 0) : true,
      rateMark: parts.length > 7 ? parseInt(parts[7], 10) : null,
      pan: parts.length > 9 ? Math.max(-MLR_PAN_STEPS, Math.min(MLR_PAN_STEPS, parseInt(parts[8], 10) || 0)) : null,
      lpfSlot: parts.length > 9 ? Math.max(0, Math.min(MLR_LPF_OPEN, parseInt(parts[9], 10) || 0)) : null,
    });
  }

  if (!sawEnd) {
    throw new Error('Metadata frame missing END');
  }
  /* 1.x firmware reports a damaged header as it reads: don't try to load
   * such a track (its read length is junk), say so instead. */
  for (const t of tracks) t.problem = MLRC.trackInfoProblem(cardFormat, t);

  deviceTrackInfo = tracks;
  const hadPan = cardHasPan;
  cardHasPan = tracks.length > 0 && tracks.every(t => t.pan !== null);
  if (cardHasPan) {
    for (const t of tracks) {
      const st = trackState[t.index];
      if (!st) continue;
      st.pan = t.pan;
      st.lpfSlot = t.lpfSlot;
    }
  }
  updateTrackControlsMode(hadPan !== cardHasPan);
  return tracks;
}

async function cmdErase(track) {
  await cmdSync();
  await serialWrite(new Uint8Array([0x45, track])); // 'E' + track
  const resp = await waitForLine();
  if (resp !== 'OK') throw new Error('Erase failed: ' + resp);
}

/** 'N' + track + (0x80 | pan + 6): track pan; 'L' + track + (0x80 | slot): low-pass. */
async function cmdSetTrackValue(cmd, track, value, what) {
  await cmdSync();
  await serialWrite(new Uint8Array([cmd, track, 0x80 | value]));
  const resp = await waitForLine();
  if (resp !== 'OK') throw new Error(`${what} update failed: ` + resp);
}
const cmdSetTrackPan = (track, pan) => cmdSetTrackValue(0x4E, track, pan + MLR_PAN_STEPS, 'Pan');
const cmdSetTrackLpf = (track, slot) => cmdSetTrackValue(0x4C, track, slot, 'Filter');

/* Retry like the card settings: resending a pan/filter value is harmless. */
async function syncTrackSetting(fn, label) {
  let lastError = null;
  for (let attempt = 0; attempt < 5; attempt++) {
    try {
      await fn();
      return;
    } catch (err) {
      lastError = err;
      console.warn(`${label} attempt ${attempt + 1}/5 failed:`, err);
      readBuffer = new Uint8Array(0);
      if (attempt < 4) await new Promise(resolve => setTimeout(resolve, 250 * (attempt + 1)));
    }
  }
  throw lastError || new Error(`${label} failed`);
}

async function cmdSetCv1Pitch(track, enabled) {
  await cmdSync();
  await serialWrite(new Uint8Array([0x50, track, enabled ? 1 : 0])); // 'P' + track + enabled
  const resp = await waitForLine();
  if (resp !== 'OK') throw new Error('CV output update failed: ' + resp);
}

/** 'G' + (0x80 | percent): card-wide CV In 2 rotation range (high bit keeps the
 *  value byte from ever reading as the 'X' resync). */
async function cmdSetRotRange(pct) {
  await cmdSync();
  await serialWrite(new Uint8Array([0x47, 0x80 | pct]));
  const resp = await waitForLine();
  if (resp !== 'OK') throw new Error('Rotation range update failed: ' + resp);
}

function updateCardSettingsUI() {
  const box = document.getElementById('card-settings');
  if (!box) return;
  box.hidden = cardRotRange === null;
  if (cardRotRange !== null) {
    document.getElementById('rot-range').value = cardRotRange;
    document.getElementById('rot-range-val').textContent = `${cardRotRange}%`;
  }
  /* Firmware without the CV2 token only does rotation: hide the selector. */
  const modeSel = document.getElementById('cv2-mode');
  modeSel.hidden = cardCv2Mode === null;
  if (cardCv2Mode !== null) modeSel.value = String(cardCv2Mode);
  const rotationActive = cardCv2Mode === null || cardCv2Mode === 0;
  document.getElementById('rot-controls').hidden = !rotationActive;
  document.querySelector('label[for="cv2-mode"]').textContent = cardCv2Mode === null ? 'CV In 2 rotation' : 'CV In 2';
  /* Firmware without CV targets always uses the last-touched track. */
  const hasTargets = cardCvTargets !== null;
  document.getElementById('cv1-row').hidden = !hasTargets;
  document.getElementById('cv2-target-wrap').hidden = !hasTargets;
  if (hasTargets) {
    renderCvTargetBoxes(0, cardCvTargets[0]);
    renderCvTargetBoxes(1, cardCvTargets[1]);
  }
}

function cvTargetBoxes(input) {
  return [...document.querySelectorAll(`input[data-cv="${input}"]`)];
}

/* "last touched" is checked exactly when no track is. */
function renderCvTargetBoxes(input, mask) {
  for (const box of cvTargetBoxes(input)) {
    const t = parseInt(box.dataset.track, 10);
    box.checked = t === 0 ? mask === 0 : !!(mask & (1 << (t - 1)));
  }
}

function cvTargetLabel(mask) {
  if (!mask) return 'the last touched track';
  const tracks = [];
  for (let t = 0; t < MLR_NUM_TRACKS; t++) if (mask & (1 << t)) tracks.push(t + 1);
  return (tracks.length === 1 ? 'track ' : 'tracks ') + tracks.join(', ');
}

/** 'C' + (0x80 | input << 6 | mask): which tracks CV In 1 (input 0) or
 *  CV In 2 (input 1) act on; mask bit t = track t+1, 0 = last touched. */
async function cmdSetCvTarget(input, mask) {
  await cmdSync();
  await serialWrite(new Uint8Array([0x43, 0x80 | (input << 6) | (mask & 0x3F)]));
  const resp = await waitForLine();
  if (resp !== 'OK') throw new Error('CV target update failed: ' + resp);
}

/* Same retry pattern as syncCv2Mode; resending the target is harmless. */
async function syncCvTarget(input, target) {
  let lastError = null;
  setStatus(`Saving CV In ${input + 1} target...`);
  for (let attempt = 0; attempt < 5; attempt++) {
    try {
      await cmdSetCvTarget(input, target);
      await refreshInfo({ quietErrors: true });
      setStatus(`CV In ${input + 1} now acts on ${cvTargetLabel(target)} (saved when the card leaves sample-manager mode)`);
      return;
    } catch (err) {
      lastError = err;
      console.warn(`CV In ${input + 1} target sync attempt ${attempt + 1}/5 failed:`, err);
      readBuffer = new Uint8Array(0);
      if (attempt < 4) await new Promise(resolve => setTimeout(resolve, 250 * (attempt + 1)));
    }
  }
  throw lastError || new Error('CV target sync failed');
}

/** 'M' + (0x80 | mode): what CV In 2 drives (0 rotation, 1 filter cutoff). */
async function cmdSetCv2Mode(mode) {
  await cmdSync();
  await serialWrite(new Uint8Array([0x4D, 0x80 | mode]));
  const resp = await waitForLine();
  if (resp !== 'OK') throw new Error('CV In 2 mode update failed: ' + resp);
}

/* Same pattern as syncRotRange: the follow-up info read can miss right after a
 * command, so retry with a clean buffer. Setting the mode again is harmless. */
async function syncCv2Mode(mode) {
  let lastError = null;
  setStatus('Saving CV In 2 mode...');
  for (let attempt = 0; attempt < 5; attempt++) {
    try {
      await cmdSetCv2Mode(mode);
      await refreshInfo({ quietErrors: true });
      setStatus(`CV In 2 now drives ${mode ? 'filter cutoff' : 'rotation'} (saved when the card leaves sample-manager mode)`);
      return;
    } catch (err) {
      lastError = err;
      console.warn(`CV In 2 mode sync attempt ${attempt + 1}/5 failed:`, err);
      readBuffer = new Uint8Array(0);
      if (attempt < 4) await new Promise(resolve => setTimeout(resolve, 250 * (attempt + 1)));
    }
  }
  throw lastError || new Error('CV In 2 mode sync failed');
}

async function syncRotRange(pct) {
  let lastError = null;
  setStatus('Saving rotation range...');
  for (let attempt = 0; attempt < 5; attempt++) {
    try {
      await cmdSetRotRange(pct);
      await refreshInfo({ quietErrors: true });
      setStatus(`Rotation range set to ${pct}% (saved when the card leaves sample-manager mode)`);
      return;
    } catch (err) {
      lastError = err;
      console.warn(`Rotation range sync attempt ${attempt + 1}/5 failed:`, err);
      readBuffer = new Uint8Array(0);
      if (attempt < 4) await new Promise(resolve => setTimeout(resolve, 250 * (attempt + 1)));
    }
  }
  throw lastError || new Error('Rotation range sync failed');
}

async function syncCv1PitchSetting(track, enabled) {
  let lastError = null;
  setStatus('Syncing metadata...');

  for (let attempt = 0; attempt < 5; attempt++) {
    try {
      await cmdSetCv1Pitch(track, enabled);
      await refreshInfo({ quietErrors: true });
      setStatus('Metadata synced successfully');
      return;
    } catch (err) {
      lastError = err;
      console.warn(`CV output metadata sync attempt ${attempt + 1}/5 failed:`, err);
      readBuffer = new Uint8Array(0);
      if (attempt < 4) {
        await new Promise(resolve => setTimeout(resolve, 250 * (attempt + 1)));
      }
    }
  }

  throw lastError || new Error('Metadata sync failed');
}

/* Why the card refused a write ('ERR'): the app only sends what the card's
 * info header allows, so on a 16 MB firmware it is most likely a 2 MB card
 * (the firmware checks the chip at boot and then refuses every upload).
 * Builds that report CHIP are caught before sending; this covers the ones
 * that don't. */
function writeRejectedMessage() {
  if (cardFormat.flashMb && cardFormat.flashMb > 2) {
    return `Write rejected by the card. ${MLRC.describeCard(cardFormat, firmwareVersion).name} is the ` +
      `${cardFormat.flashMb} MB build: on a card with less flash (a 2 MB program card) it refuses every upload. ` +
      `Use a ${cardFormat.flashMb} MB card, or MLRws Mono on a 2 MB card.`;
  }
  return 'Write rejected by device';
}

async function cmdWrite(track, blob, progressCb) {
  /* Last check before the card's flash is touched: the blob must be in the
   * connected card's own format and fit its track slot. */
  const problem = MLRC.checkUpload(firmwareVersion ? cardFormat : null, blob, track);
  if (problem) throw new Error('Upload refused: ' + problem);
  await cmdSync();
  const lenBuf = new Uint8Array(4);
  new DataView(lenBuf.buffer).setUint32(0, blob.length, true);

  await serialWrite(new Uint8Array([0x57, track])); // 'W' + track
  await serialWrite(lenBuf);

  // Wait for write-ready ACK before streaming data
  const ack = await waitForLine(5000);
  if (ack === 'BUSY' || ack === 'ERR') {
    /* The card now discards the next blob.length bytes (device_mode.c
     * SAMPLE_RX_DRAIN_DATA) and ignores commands until they arrive or 10 s
     * pass: send them, so it answers again straight away. 0xFF is an
     * ignored command byte too, should the card not be draining. */
    const filler = new Uint8Array(4096).fill(0xFF);
    for (let i = 0; i < blob.length; i += filler.length) {
      await serialWrite(filler.subarray(0, Math.min(filler.length, blob.length - i)));
    }
    throw new Error(ack === 'BUSY' ? 'Device busy' : writeRejectedMessage());
  }
  if (ack !== 'OK') throw new Error('Unexpected write response: ' + ack);

  // Send in chunks
  const chunkSize = 256;
  for (let i = 0; i < blob.length; i += chunkSize) {
    const end = Math.min(i + chunkSize, blob.length);
    await serialWrite(blob.slice(i, end));
    if (progressCb) progressCb(end / blob.length);
    // Small delay every 4KB to let device process
    if ((i & 0xFFF) === 0 && i > 0) {
      await new Promise(r => setTimeout(r, 5));
    }
  }

  const resp = await waitForLine(60000);
  if (resp !== 'OK') throw new Error('Write failed: ' + resp);
}

async function cmdRead(track, progressCb) {
  await cmdSync();

  await serialWrite(new Uint8Array([0x52, track])); // 'R' + track

  const lenBytes = await waitForBytes(4);
  const totalLen = new DataView(lenBytes.buffer, lenBytes.byteOffset, 4).getUint32(0, true);
  if (totalLen === 0) return null;
  if (totalLen > cardFormat.slotBytes) {
    const looksAscii = lenBytes.every((b) => b >= 0x20 && b <= 0x7e);
    if (looksAscii) {
      const merged = new Uint8Array(lenBytes.length + readBuffer.length);
      merged.set(lenBytes, 0);
      merged.set(readBuffer, lenBytes.length);
      readBuffer = merged;
      notifyReadBufferWaiters();
      const resp = await waitForLine(2000);
      throw new Error('Read failed: ' + resp);
    }
    throw new Error('Invalid read length: ' + totalLen);
  }

  const data = new Uint8Array(totalLen);
  let received = 0;
  let nextAckAt = Math.min(READ_CHUNK_SIZE, totalLen);
  const deadline = Date.now() + 60000;
  let idleDeadline = Date.now() + 15000;
  while (received < totalLen) {
    if (Date.now() > deadline) {
      throw new Error(`Timeout waiting for track ${track + 1} data (${received}/${totalLen} bytes)`);
    }

    if (readBuffer.length === 0) {
      const remaining = deadline - Date.now();
      if (remaining <= 0) {
        throw new Error(`Timeout waiting for track ${track + 1} data (${received}/${totalLen} bytes)`);
      }
      const idleRemaining = idleDeadline - Date.now();
      if (idleRemaining <= 0) {
        throw new Error(`Stalled reading track ${track + 1} data (${received}/${totalLen} bytes)`);
      }
      try {
        await waitForIncomingData(Math.min(remaining, idleRemaining));
      } catch (_) {
        throw new Error(`Stalled reading track ${track + 1} data (${received}/${totalLen} bytes)`);
      }
      continue;
    }

    const chunk = Math.min(readBuffer.length, totalLen - received);
    data.set(readBuffer.slice(0, chunk), received);
    readBuffer = readBuffer.slice(chunk);
    received += chunk;
    idleDeadline = Date.now() + 15000;

    while (received >= nextAckAt) {
      await serialWrite(new Uint8Array([READ_CHUNK_ACK]));
      if (nextAckAt >= totalLen) break;
      nextAckAt = Math.min(nextAckAt + READ_CHUNK_SIZE, totalLen);
    }

    if (progressCb) progressCb(received / totalLen, received, totalLen);
  }

  // Verify end-of-stream marker from firmware
  try {
    const doneLine = await waitForLine(5000);
    if (doneLine !== 'DONE') {
      console.warn('Expected DONE after read, got:', doneLine);
    }
  } catch (_) {
    console.warn('No DONE marker received after read (old firmware?)');
  }

  await yieldToUi();
  return data;
}

// ---- UI ----
function setUnsupportedBrowserError(message) {
  const status = document.getElementById('status');
  if (status) {
    status.textContent = message;
    status.classList.add('error');
  }

  const btn = document.getElementById('connect-btn');
  if (btn) btn.disabled = true;
}

function assertSupportedBrowser() {
  if (!('serial' in navigator)) {
    throw new Error('Unsupported browser: Web Serial is required. Use Chrome, Edge, Brave, or another Chromium-based browser.');
  }
}

/* The bottom-right label and the card line under the status: which
 * firmware (MLRws Stereo 2.0, MLRws Mono 1.3.x, MLRws 1.2.x), the card
 * size, the track format and the longest track. In red when the app won't
 * write to the card: an unknown track format, or a build bigger than the
 * card's chip (cmdWrite refuses through MLRC.checkUpload). */
function updateFirmwareVersionLabel() {
  const el = document.getElementById('firmware-version');
  const line = document.getElementById('card-info');
  if (!firmwareVersion) {
    if (el) el.textContent = 'Firmware: --';
    if (line) { line.textContent = 'Card: not connected'; line.classList.remove('error'); }
    return;
  }
  const d = MLRC.describeCard(cardFormat, firmwareVersion);
  if (el) {
    const ch = cardFormat.maxChannels >= 2 ? ', stereo' : '';
    /* 7-slot cards: the flash size (the chip when reported) and the longest
     * (mono) track; a build bigger than the chip takes no uploads */
    const cardMb = cardFormat.chipMb || cardFormat.flashMb;
    const flash = cardFormat.chipTooSmall
      ? `, ${cardFormat.flashMb} MB build on a ${cardFormat.chipMb} MB card, uploads off`
      : cardMb
        ? `, ${cardMb} MB card, up to ${(cardFormat.maxFrames / cardFormat.rate).toFixed(1)} s per track`
        : '';
    el.textContent = `Firmware: ${d.name} (${MLRC.CODECS[cardFormat.codec].label}, ${+(cardFormat.rate / 1000).toFixed(1)} kHz${ch}${flash})`;
  }
  if (line) {
    line.textContent = 'Card: ' + d.summary;
    if (d.supported) line.classList.remove('error');
    else line.classList.add('error');
  }
}

function setStatus(msg) {
  const status = document.getElementById('status');
  status.textContent = msg;
  status.classList.remove('error');
}

const trackState = [];

function getRecordedChannel(t) {
  const st = trackState[t];
  return st && st.recordedChannel === 1 ? 1 : 0;
}

function getSourceChannelIndex(st) {
  if (!st || !st.audioBuffer || cardHasPan) return 0;
  return (st.recordedChannel === 1 && st.audioBuffer.numberOfChannels > 1) ? 1 : 0;
}

function selectedSourceChannelLabel(st) {
  if (uploadChannels(st) === 2) return 'source L and R (stereo)';
  if (cardHasPan && st.audioBuffer && st.audioBuffer.numberOfChannels > 1) return 'source L+R';
  const sourceChannel = getSourceChannelIndex(st);
  return `source ${sourceChannel + 1}`;
}

/* With pan there's no channel to pick a side of a stereo file: use the mono
 * sum (cached per buffer). Otherwise the recorded channel picks the side. */
function getSelectedChannelData(st) {
  const buf = st.audioBuffer;
  if (cardHasPan && buf.numberOfChannels > 1) {
    if (st.monoSumFor !== buf) {
      const l = buf.getChannelData(0), r = buf.getChannelData(1);
      const sum = new Float32Array(buf.length);
      for (let i = 0; i < sum.length; i++) sum[i] = 0.5 * (l[i] + r[i]);
      st.monoSum = sum;
      st.monoSumFor = buf;
    }
    return st.monoSum;
  }
  return buf.getChannelData(getSourceChannelIndex(st));
}

/* Pan firmware: swap the channel select for pan + filter controls. */
function updateTrackControlsMode(redraw = false) {
  for (let t = 0; t < MLR_NUM_TRACKS; t++) {
    const st = trackState[t];
    const chWrap = document.getElementById(`channel-wrap-${t}`);
    if (!st || !chWrap) continue;
    chWrap.hidden = cardHasPan;
    document.getElementById(`pan-wrap-${t}`).hidden = !cardHasPan;
    document.getElementById(`lpf-wrap-${t}`).hidden = !cardHasPan;
    document.getElementById(`pan-${t}`).value = String(st.pan);
    document.getElementById(`pan-val-${t}`).textContent = panLabel(st.pan);
    document.getElementById(`lpf-${t}`).value = String(st.lpfSlot);
    if (redraw && st.audioBuffer) drawWaveform(t);
  }
}

function trackRoutingLabel(t) {
  const st = trackState[t];
  if (cardHasPan && st) return `pan ${panLabel(st.pan)}, filter ${lpfLabel(st.lpfSlot)}`;
  return `ch ${getRecordedChannel(t) + 1}`;
}

function getDeviceTrackInfo(t) {
  return deviceTrackInfo.find(info => info.index === t) || deviceTrackInfo[t] || null;
}

function setTrackChannel(t, recordedChannel) {
  if (!trackState[t]) return;
  trackState[t].recordedChannel = recordedChannel & 0x01;
  const chSel = document.getElementById(`channel-${t}`);
  if (chSel) chSel.value = trackState[t].recordedChannel;
}

function createTrackUI() {
  const container = document.getElementById('tracks');
  container.innerHTML = '';

  for (let t = 0; t < MLR_NUM_TRACKS; t++) {
    trackState[t] = trackState[t] || {
      audioBuffer: null,
      transients: [],
      cropStart: 0,
      cropEnd: 0,
      speedIdx: 3, // normal
      recordSpeedShift: 0,
      recordedChannel: 0,
      cv1PitchEnabled: false,
      pan: -MLR_PAN_STEPS,
      lpfSlot: MLR_LPF_OPEN,
    };

    const div = document.createElement('div');
    div.className = 'track';
    div.id = `track-${t}`;

    const maxSecs = (s) => (getMaxSamples() / recTargetRate(s)).toFixed(1);

    div.innerHTML = `
      <div class="track-header">
        <label>Track ${t + 1}</label>
        <select id="speed-${t}">
          ${SPEEDS.map((s, i) => `<option value="${i}" ${i === 3 ? 'selected' : ''}>${s.name} (${maxSecs(s)}s)</option>`).join('')}
        </select>
        <span id="channel-wrap-${t}" class="ctl-wrap">
          <label class="control-label">Channel:</label>
          <select id="channel-${t}">
            <option value="0" ${trackState[t].recordedChannel === 0 ? 'selected' : ''}>1</option>
            <option value="1" ${trackState[t].recordedChannel === 1 ? 'selected' : ''}>2</option>
          </select>
        </span>
        <span id="pan-wrap-${t}" class="ctl-wrap" hidden>
          <label class="control-label">Pan:</label>
          <input type="range" id="pan-${t}" class="pan-slider" min="-6" max="6" step="1" value="${trackState[t].pan}">
          <span id="pan-val-${t}" class="pan-val">${panLabel(trackState[t].pan)}</span>
        </span>
        <span id="lpf-wrap-${t}" class="ctl-wrap" hidden>
          <label class="control-label">Filter:</label>
          <select id="lpf-${t}">
            ${lpfTables().labels.map((l, i) => `<option value="${i}" ${i === trackState[t].lpfSlot ? 'selected' : ''}>${l}</option>`).join('')}
          </select>
        </span>
        <label class="control-label">CV/pulse outputs:</label>
        <input type="checkbox" id="cv1pitch-${t}" ${trackState[t].cv1PitchEnabled ? 'checked' : ''}>
        <span id="info-${t}" class="track-info">empty</span>
      </div>
      <div class="waveform-container" id="wave-container-${t}">
        <canvas id="wave-${t}"></canvas>
        <div class="crop-region" id="crop-region-${t}"></div>
        <div class="playhead" id="playhead-${t}"></div>
      </div>
      <div class="track-actions">
        <input type="file" id="file-${t}" accept="audio/*,.aif,.aiff" style="display:none">
        <button onclick="document.getElementById('file-${t}').click()">Load Audio</button>
        <button onclick="uploadTrack(${t})">Upload</button>
        <button onclick="downloadTrack(${t})">Download</button>
        <button onclick="cropToSelection(${t})">Crop</button>
        <button onclick="eraseTrack(${t})">Clear</button>
        <button id="preview-btn-${t}" onclick="previewTrack(${t})">Preview</button>
      </div>
      <div class="progress" id="progress-${t}"><div class="progress-bar" id="pbar-${t}"></div></div>
    `;
    container.appendChild(div);

    // File input handler
    document.getElementById(`file-${t}`).addEventListener('change', (e) => loadAudioFile(t, e.target.files[0]));

    // Drag-and-drop loading
    setupTrackDropTarget(t);

    // Speed change — restart preview if playing
    document.getElementById(`speed-${t}`).addEventListener('change', (e) => {
      trackState[t].speedIdx = parseInt(e.target.value);
      if (trackState[t].audioBuffer) {
        updateCropForSpeed(t);
        drawWaveform(t);
      }
      if (previewState[t]) {
        previewTrack(t, true);
      }
    });

    document.getElementById(`channel-${t}`).addEventListener('change', (e) => {
      trackState[t].recordedChannel = parseInt(e.target.value, 10) & 0x01;
      if (trackState[t].audioBuffer) {
        trackState[t].transients = detectTransients(
          trackState[t].audioBuffer,
          0.15,
          getSourceChannelIndex(trackState[t])
        );
        updateCropForSpeed(t);
        drawWaveform(t);
      }
      if (previewState[t]) previewTrack(t, true);
    });

    document.getElementById(`pan-${t}`).addEventListener('input', (e) => {
      const pan = parseInt(e.target.value, 10) || 0;
      trackState[t].pan = pan;
      document.getElementById(`pan-val-${t}`).textContent = panLabel(pan);
      const ps = previewState[t];
      if (ps && ps.panner) ps.panner.pan.setTargetAtTime(pan / MLR_PAN_STEPS, ps.actx.currentTime, 0.01);
    });
    document.getElementById(`pan-${t}`).addEventListener('change', async () => {
      if (!port || !cardHasPan) return;
      const pan = trackState[t].pan;
      try {
        await syncTrackSetting(() => cmdSetTrackPan(t, pan), `Track ${t + 1} pan`);
        setStatus(`Track ${t + 1} pan ${panLabel(pan)} (saved when the card leaves sample-manager mode)`);
      } catch (err) {
        setStatus('Pan update error: ' + err.message);
      }
    });

    document.getElementById(`lpf-${t}`).addEventListener('change', async (e) => {
      const slot = Math.max(0, Math.min(MLR_LPF_OPEN, parseInt(e.target.value, 10) || 0));
      trackState[t].lpfSlot = slot;
      setPreviewFilter(t);
      if (!port || !cardHasPan) return;
      try {
        await syncTrackSetting(() => cmdSetTrackLpf(t, slot), `Track ${t + 1} filter`);
        setStatus(`Track ${t + 1} filter ${lpfLabel(slot)} (saved when the card leaves sample-manager mode)`);
      } catch (err) {
        setStatus('Filter update error: ' + err.message);
      }
    });

    document.getElementById(`cv1pitch-${t}`).addEventListener('change', async (e) => {
      if (e.target.disabled) return;
      const enabled = !!e.target.checked;
      trackState[t].cv1PitchEnabled = enabled;
      if (port) {
        try {
          await syncCv1PitchSetting(t, enabled);
        } catch (err) {
          e.target.checked = !enabled;
          trackState[t].cv1PitchEnabled = !enabled;
          setStatus('CV output update error: ' + err.message);
        }
      }
    });

    // Set up crop interaction once (handlers check for audioBuffer)
    setupCropInteraction(t);
  }
}

// ---- AIFF parser (Chrome doesn't support AIFF via decodeAudioData) ----
function parseAIFF(arrayBuf) {
  const dv = new DataView(arrayBuf);
  const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
  if (magic !== 'FORM') return null;
  const form = String.fromCharCode(dv.getUint8(8), dv.getUint8(9), dv.getUint8(10), dv.getUint8(11));
  if (form !== 'AIFF' && form !== 'AIFC') return null;

  let numChannels = 0;
  let numFrames = 0;
  let bitsPerSample = 0;
  let sampleRate = 0;
  let soundDataOffset = -1;
  let soundDataSize = 0;
  let compressionType = 'NONE';

  function readChunkId(offset) {
    return String.fromCharCode(
      dv.getUint8(offset),
      dv.getUint8(offset + 1),
      dv.getUint8(offset + 2),
      dv.getUint8(offset + 3)
    );
  }

  // Parse 80-bit IEEE 754 extended precision float.
  function readExtended(offset) {
    const sign = (dv.getUint8(offset) >> 7) & 1;
    const exponent = ((dv.getUint8(offset) & 0x7F) << 8) | dv.getUint8(offset + 1);
    let mantissa = 0;
    for (let i = 0; i < 8; i++) {
      mantissa = mantissa * 256 + dv.getUint8(offset + 2 + i);
    }
    if (exponent === 0 && mantissa === 0) return 0;
    const f = mantissa / Math.pow(2, 63);
    return (sign ? -1 : 1) * Math.pow(2, exponent - 16383) * f;
  }

  function readPcmSample(offset, bytesPerSample, littleEndian) {
    switch (bytesPerSample) {
      case 1:
        return dv.getInt8(offset) / 128;
      case 2:
        return dv.getInt16(offset, littleEndian) / 32768;
      case 3: {
        let value;
        if (littleEndian) {
          value = dv.getUint8(offset) |
            (dv.getUint8(offset + 1) << 8) |
            (dv.getUint8(offset + 2) << 16);
        } else {
          value = (dv.getUint8(offset) << 16) |
            (dv.getUint8(offset + 1) << 8) |
            dv.getUint8(offset + 2);
        }
        if (value & 0x800000) value -= 0x1000000;
        return value / 8388608;
      }
      case 4:
        return dv.getInt32(offset, littleEndian) / 2147483648;
      default:
        throw new Error(`Unsupported AIFF PCM width: ${bytesPerSample * 8} bits`);
    }
  }

  // Walk chunks.
  let pos = 12;
  while (pos + 8 <= arrayBuf.byteLength) {
    const ckID = readChunkId(pos);
    const ckSize = dv.getUint32(pos + 4, false);
    const ckData = pos + 8;

    if (ckData + ckSize > arrayBuf.byteLength) break;

    if (ckID === 'COMM') {
      numChannels = dv.getUint16(ckData, false);
      numFrames = dv.getUint32(ckData + 2, false);
      bitsPerSample = dv.getUint16(ckData + 6, false);
      sampleRate = readExtended(ckData + 8);
      if (form === 'AIFC' && ckSize >= 22) {
        compressionType = readChunkId(ckData + 18);
      }
    } else if (ckID === 'SSND') {
      const dataOffset = dv.getUint32(ckData, false);
      soundDataOffset = ckData + 8 + dataOffset;
      soundDataSize = ckSize - 8 - dataOffset;
    }

    pos = ckData + ckSize;
    if (pos & 1) pos++; // chunks are 2-byte aligned
  }

  if (soundDataOffset < 0 || numFrames === 0 || numChannels === 0) return null;

  const littleEndian = compressionType === 'sowt';
  if (!['NONE', 'sowt'].includes(compressionType)) {
    throw new Error(`Unsupported AIFF compression: ${compressionType}`);
  }

  const bytesPerSample = Math.ceil(bitsPerSample / 8);
  const frameStride = numChannels * bytesPerSample;
  if (soundDataSize < numFrames * frameStride) {
    throw new Error('AIFF sound data is truncated');
  }

  const channels = Array.from({ length: numChannels }, () => new Float32Array(numFrames));
  for (let f = 0; f < numFrames; f++) {
    for (let ch = 0; ch < numChannels; ch++) {
      const offset = soundDataOffset + (f * numChannels + ch) * bytesPerSample;
      channels[ch][f] = readPcmSample(offset, bytesPerSample, littleEndian);
    }
  }

  return { channels, sampleRate, numFrames };
}

function createAudioBufferFromChannels(channels, sampleRate) {
  const audioBuf = new AudioBuffer({
    length: channels[0].length,
    sampleRate,
    numberOfChannels: channels.length
  });
  for (let ch = 0; ch < channels.length; ch++) {
    audioBuf.getChannelData(ch).set(channels[ch]);
  }
  return audioBuf;
}

function setupTrackDropTarget(t) {
  const trackEl = document.getElementById(`track-${t}`);
  if (!trackEl) return;

  let dragDepth = 0;

  function hasFiles(e) {
    return Array.from(e.dataTransfer?.types || []).includes('Files');
  }

  function clearDragState() {
    dragDepth = 0;
    trackEl.classList.remove('drag-over');
  }

  trackEl.addEventListener('dragenter', (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    dragDepth++;
    trackEl.classList.add('drag-over');
  });

  trackEl.addEventListener('dragover', (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    e.dataTransfer.dropEffect = 'copy';
    trackEl.classList.add('drag-over');
  });

  trackEl.addEventListener('dragleave', (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    dragDepth = Math.max(0, dragDepth - 1);
    if (dragDepth === 0) trackEl.classList.remove('drag-over');
  });

  trackEl.addEventListener('drop', async (e) => {
    if (!hasFiles(e)) return;
    e.preventDefault();
    clearDragState();

    const [file] = Array.from(e.dataTransfer.files || []);
    if (!file) return;

    try {
      await loadAudioFile(t, file);
    } catch (err) {
      setStatus(`Load error: ${err.message}`);
    }
  });
}

async function loadAudioFile(t, file) {
  if (!file) return;
  setStatus(`Loading ${file.name}...`);
  const arrayBuf = await file.arrayBuffer();

  let audioBuf;
  // Try AIFF parser first (Chrome doesn't support AIFF via decodeAudioData)
  const aiff = parseAIFF(arrayBuf);
  if (aiff) {
    audioBuf = createAudioBufferFromChannels(aiff.channels, aiff.sampleRate);
  } else {
    const actx = new AudioContext();
    audioBuf = await actx.decodeAudioData(arrayBuf);
    actx.close();
  }

  // Peak-normalize all channels to 0 dBFS
  let peak = 0;
  for (let ch = 0; ch < audioBuf.numberOfChannels; ch++) {
    const data = audioBuf.getChannelData(ch);
    for (let i = 0; i < data.length; i++) {
      const abs = Math.abs(data[i]);
      if (abs > peak) peak = abs;
    }
  }
  if (peak > 0 && peak < 1) {
    const gain = 1.0 / peak;
    for (let ch = 0; ch < audioBuf.numberOfChannels; ch++) {
      const data = audioBuf.getChannelData(ch);
      for (let i = 0; i < data.length; i++) {
        data[i] *= gain;
      }
    }
  }

  trackState[t].audioBuffer = audioBuf;
  trackState[t].transients = detectTransients(audioBuf, 0.15, getSourceChannelIndex(trackState[t]));
  trackState[t].cropStart = 0;
  trackState[t].cropEnd = audioBuf.length;

  updateCropForSpeed(t);
  drawWaveform(t);

  const dur = audioBuf.duration.toFixed(2);
  const sourceNote = audioBuf.numberOfChannels > 1
    ? (uploadChannels(trackState[t]) === 2
      ? ', uploads as a stereo track'
      : `, upload uses ${selectedSourceChannelLabel(trackState[t])} for selected channel`)
    : '';
  setStatus(`Loaded ${file.name}: ${dur}s, ${audioBuf.sampleRate}Hz${sourceNote}`);
}

function updateCropForSpeed(t) {
  const st = trackState[t];
  if (!st.audioBuffer) return;

  const speed = SPEEDS[st.speedIdx];
  const targetRate = recTargetRate(speed);
  const maxSourceSamples = Math.floor(getMaxSamples(uploadChannels(st)) / targetRate * st.audioBuffer.sampleRate) - 1;

  // If audio is longer than max, snap crop end to nearest transient
  if (st.cropEnd - st.cropStart > maxSourceSamples) {
    const idealEnd = st.cropStart + maxSourceSamples;
    st.cropEnd = snapToTransient(idealEnd, st.transients);
    if (st.cropEnd <= st.cropStart) st.cropEnd = Math.min(st.cropStart + maxSourceSamples, st.audioBuffer.length);
    // Hard clamp — transient snap may overshoot
    if (st.cropEnd - st.cropStart > maxSourceSamples) {
      st.cropEnd = st.cropStart + maxSourceSamples;
    }
  }

  // Update info
  const croppedDur = ((st.cropEnd - st.cropStart) / st.audioBuffer.sampleRate).toFixed(2);
  const maxDur = (getMaxSamples(uploadChannels(st)) / recTargetRate(speed)).toFixed(1);
  const recLabel = `, rec ${speedShiftToLabel(st.recordSpeedShift ?? 0)}`;
  const fmt = formatLabel(cardFormat.codec, Math.round(targetRate), uploadChannels(st));
  document.getElementById(`info-${t}`).textContent = `${croppedDur}s / ${maxDur}s max at ${speed.name}${recLabel}, ${fmt}`;
  updateSpeedLabels(t);
}

/* Speed dropdown: max length per speed for this track's upload format. */
function updateSpeedLabels(t) {
  const sel = document.getElementById(`speed-${t}`);
  if (!sel) return;
  const frames = getMaxSamples(uploadChannels(trackState[t]));
  for (let i = 0; i < SPEEDS.length && i < sel.options.length; i++) {
    sel.options[i].text = `${SPEEDS[i].name} (${(frames / recTargetRate(SPEEDS[i])).toFixed(1)}s)`;
  }
}

function drawWaveform(t) {
  const canvas = document.getElementById(`wave-${t}`);
  const container = document.getElementById(`wave-container-${t}`);
  const ctx = canvas.getContext('2d');
  canvas.width = container.clientWidth;
  canvas.height = container.clientHeight;
  const w = canvas.width, h = canvas.height;

  ctx.clearRect(0, 0, w, h);

  const st = trackState[t];
  if (!st.audioBuffer) {
    ctx.fillStyle = '#eee';
    ctx.fillRect(0, 0, w, h);
    return;
  }

  const data = getSelectedChannelData(st);
  const len = data.length;

  // Draw waveform (always full width, no zoom)
  ctx.fillStyle = '#f8f8f8';
  ctx.fillRect(0, 0, w, h);

  ctx.fillStyle = '#999';
  const samplesPerPixel = len / w;
  for (let x = 0; x < w; x++) {
    const start = Math.floor(x * samplesPerPixel);
    const end = Math.floor((x + 1) * samplesPerPixel);
    let min = 1, max = -1;
    for (let i = start; i < end && i < len; i++) {
      const s = data[i];
      if (s < min) min = s;
      if (s > max) max = s;
    }
    // Clamp to [-1, 1] to show clipping visually
    const y1 = ((1 - Math.min(1, max)) / 2) * h;
    const y2 = ((1 - Math.max(-1, min)) / 2) * h;
    ctx.fillRect(x, y1, 1, y2 - y1);
  }

  // Draw crop region
  const cropRegion = document.getElementById(`crop-region-${t}`);
  const startPx = (st.cropStart / len) * w;
  const endPx = (st.cropEnd / len) * w;
  cropRegion.style.left = Math.max(0, startPx) + 'px';
  cropRegion.style.width = Math.max(0, endPx - startPx) + 'px';

  // Draw transients as ticks
  ctx.fillStyle = 'rgba(255,0,0,0.3)';
  for (const tr of st.transients) {
    const x = (tr / len) * w;
    if (x >= 0 && x < w) ctx.fillRect(x, 0, 1, h);
  }
}

function setupCropInteraction(t) {
  const container = document.getElementById(`wave-container-${t}`);
  let dragging = false;
  let dragStartSample = -1;

  function pixelToSample(e) {
    const rect = container.getBoundingClientRect();
    const xRatio = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
    const st = trackState[t];
    if (!st.audioBuffer) return 0;
    return Math.floor(xRatio * st.audioBuffer.length);
  }

  function findSector(sample) {
    const st = trackState[t];
    // Find surrounding transients as sector boundaries
    let sectorStart = 0, sectorEnd = st.audioBuffer.length;
    for (const tr of st.transients) {
      if (tr <= sample) sectorStart = tr;
      if (tr > sample) { sectorEnd = tr; break; }
    }
    return { start: sectorStart, end: sectorEnd };
  }

  container.addEventListener('contextmenu', (e) => {
    e.preventDefault();
    const st = trackState[t];
    if (!st.audioBuffer) return;
    const sample = pixelToSample(e);

    // Add manual sector boundary (insert into sorted transients list)
    if (!st.transients.includes(sample)) {
      st.transients.push(sample);
      st.transients.sort((a, b) => a - b);
    }
    drawWaveform(t);
  });

  container.addEventListener('mousedown', (e) => {
    const st = trackState[t];
    if (!st.audioBuffer) return;
    e.preventDefault();
    const sample = pixelToSample(e);
    const sector = findSector(sample);

    // Click selects this sector
    st.cropStart = sector.start;
    st.cropEnd = sector.end;
    dragStartSample = sample;
    dragging = true;

    updateCropForSpeed(t);
    drawWaveform(t);
  });

  document.addEventListener('mousemove', (e) => {
    if (!dragging) return;
    const st = trackState[t];
    if (!st.audioBuffer) return;
    const sample = pixelToSample(e);

    // Expand selection to include all sectors from drag start to current
    const sector1 = findSector(dragStartSample);
    const sector2 = findSector(sample);
    st.cropStart = Math.min(sector1.start, sector2.start);
    st.cropEnd = Math.max(sector1.end, sector2.end);

    // Enforce max length
    const speed = SPEEDS[st.speedIdx];
    const targetRate = recTargetRate(speed);
    const maxSourceSamples = Math.floor(getMaxSamples(uploadChannels(st)) / targetRate * st.audioBuffer.sampleRate) - 1;
    if (st.cropEnd - st.cropStart > maxSourceSamples) {
      if (sample > dragStartSample) st.cropEnd = st.cropStart + maxSourceSamples;
      else st.cropStart = st.cropEnd - maxSourceSamples;
    }

    updateCropForSpeed(t);
    drawWaveform(t);
  });

  document.addEventListener('mouseup', () => { dragging = false; });
}

function cropToSelection(t) {
  const st = trackState[t];
  if (!st.audioBuffer) { setStatus('No audio loaded'); return; }
  if (st.cropStart >= st.cropEnd) { setStatus('No selection to crop'); return; }

  const channels = [];
  for (let ch = 0; ch < st.audioBuffer.numberOfChannels; ch++) {
    channels.push(st.audioBuffer.getChannelData(ch).slice(st.cropStart, st.cropEnd));
  }

  const newBuf = createAudioBufferFromChannels(channels, st.audioBuffer.sampleRate);

  st.audioBuffer = newBuf;
  st.transients = detectTransients(newBuf, 0.15, getSourceChannelIndex(st));
  st.cropStart = 0;
  st.cropEnd = newBuf.length;

  updateCropForSpeed(t);
  drawWaveform(t);
  setStatus(`Cropped to ${newBuf.duration.toFixed(2)}s`);
}

/* The source channels an upload of this track encodes: L and R for a stereo
 * upload, else the one mono channel (mix or chosen side, as drawn). */
function getUploadSources(st) {
  if (uploadChannels(st) === 2) return [st.audioBuffer.getChannelData(0), st.audioBuffer.getChannelData(1)];
  return [getSelectedChannelData(st)];
}

/* Resample the selection to the record rate and encode it in the card's
 * format (MLRC.encodeTrack): 6-bit ADPCM for 1.3.x, 12-bit PCM (mono or
 * stereo) for 2.0, 4-bit ADPCM for older cards. */
function prepareTrackUpload(sources, sourceRate, speed, cropStart, cropEnd, recordedChannel, cv1PitchEnabled) {
  const targetRate = recTargetRate(speed);
  const channels16 = sources.map((data) =>
    MLRC.resampleTo16(data.subarray(cropStart, cropEnd), sourceRate, targetRate, 1.0));

  const maxSamples = getMaxSamples(channels16.length);
  if (channels16[0].length > maxSamples) {
    throw new Error(`too many samples (${channels16[0].length} > ${maxSamples})`);
  }

  const encoded = MLRC.encodeTrack(cardFormat.codec, channels16);
  /* 0x80: stored at the card's own rate; 0 marks 48 kHz audio for old cards */
  const rateMark = getCardSampleRate() === MLR_SAMPLE_RATE_LEGACY && cardFormat.codec === MLRC.CODEC_ADPCM4
    ? 0 : MLR_RATE_MARK_24K;
  const blob = MLRC.buildTrackBlob(encoded, {
    recordSpeedShift: speed.shift, recordedChannel, cv1PitchEnabled, rateMark,
  }, cardFormat.slotBytes);

  return { blob, encoded, speed, recordedChannel, cv1PitchEnabled };
}

async function writePreparedTrack(t, prepared) {
  const { blob, encoded, speed, recordedChannel, cv1PitchEnabled } = prepared;
  setStatus(`Uploading track ${t + 1} (${blob.length} bytes)...`);
  const pbar = document.getElementById(`pbar-${t}`);
  await cmdWrite(t, blob, (pct) => { pbar.style.width = (pct * 100) + '%'; });
  pbar.style.width = '100%';
  if (cardHasPan) {
    /* New audio would otherwise start hard to its channel side: send the
     * track's pan (the card keeps it over the upload) and filter. */
    const st = trackState[t];
    await syncTrackSetting(() => cmdSetTrackPan(t, st.pan), `Track ${t + 1} pan`);
    await syncTrackSetting(() => cmdSetTrackLpf(t, st.lpfSlot), `Track ${t + 1} filter`);
  }

  // Update the UI from the exact blob we just wrote, instead of
  // immediately re-reading the whole track back over serial.
  if (previewState[t]) {
    stopPreview(t, false);
  }
  const decoded = decodeTrackBlob(blob);
  if (decoded) {
    const st = trackState[t];
    st.audioBuffer = decoded.audioBuf;
    st.transients = detectTransients(decoded.audioBuf);
    st.cropStart = 0;
    st.cropEnd = decoded.audioBuf.length;
    st.speedIdx = speedShiftToIdx(decoded.recordSpeedShift);
    st.recordSpeedShift = decoded.recordSpeedShift;
    st.recordedChannel = decoded.recordedChannel;
    st.cv1PitchEnabled = decoded.cv1PitchEnabled;
    document.getElementById(`speed-${t}`).value = st.speedIdx;
    document.getElementById(`channel-${t}`).value = st.recordedChannel;
    document.getElementById(`cv1pitch-${t}`).checked = st.cv1PitchEnabled;
    updateCropForSpeed(t);
    drawWaveform(t);
  }

  const dur = (encoded.sampleCount / recTargetRate(speed)).toFixed(2);
  document.getElementById(`info-${t}`).textContent =
    `${encoded.sampleCount} ${encoded.channels === 2 ? 'frames' : 'samples'} (${(encoded.sampleCount / getCardSampleRate()).toFixed(2)}s at 1x), ${encoded.audioBytes.length} bytes, ${formatLabel(encoded.codec, getCardSampleRate(), encoded.channels)}, rec ${speedShiftToLabel(speed.shift)}, ${cardHasPan ? trackRoutingLabel(t) : 'ch ' + (recordedChannel + 1)}, cv ${cv1PitchEnabled ? 'on' : 'off'}`;
  setTimeout(() => { pbar.style.width = '0%'; }, 2000);
  return { dur, encoded };
}

async function uploadTrack(t) {
  const st = trackState[t];
  if (!st.audioBuffer) { setStatus('No audio loaded'); return; }
  if (!port) { setStatus('Not connected'); return; }

  const speed = SPEEDS[st.speedIdx];
  const cropStart = st.cropStart;
  const cropEnd = st.cropEnd;

  setStatus(`Encoding track ${t + 1} at ${speed.name}...`);
  try {
    // Channel 2 uses source channel 2 when present; mono files use their only
    // channel for either output channel. A stereo-capable 12-bit PCM card
    // gets both channels of a stereo file.
    const sources = getUploadSources(st);
    const recordedChannel = getRecordedChannel(t);
    const info = getDeviceTrackInfo(t);
    const hadContent = !!(info && info.sampleCount > 0);
    const cv1PitchEnabled = hadContent ? (st.cv1PitchEnabled === true) : false;
    const prepared = prepareTrackUpload(sources, st.audioBuffer.sampleRate, speed, cropStart, cropEnd, recordedChannel, cv1PitchEnabled);
    const result = await writePreparedTrack(t, prepared);

    // Refresh compact device metadata without blocking the UI.
    refreshInfo().catch(() => {});
    setStatus(`Track ${t + 1} uploaded${cardHasPan ? ` (${trackRoutingLabel(t)})` : ` to channel ${recordedChannel + 1}`}: ${result.dur}s, ${result.encoded.sampleCount} samples`);
  } catch (e) {
    setStatus('Upload error: ' + e.message);
    const pbar = document.getElementById(`pbar-${t}`);
    if (pbar) pbar.style.width = '0%';
  }
}

/** Encode an AudioBuffer as a 16-bit WAV blob. */
function audioBufferToWavBlob(audioBuf) {
  const channels = [];
  for (let ch = 0; ch < audioBuf.numberOfChannels; ch++) channels.push(audioBuf.getChannelData(ch));
  return new Blob([MLRC.encodeWav(channels, audioBuf.sampleRate)], { type: 'audio/wav' });
}

async function downloadTrack(t) {
  if (!port) { setStatus('Not connected'); return; }
  setStatus(`Reading track ${t + 1}...`);
  try {
    const data = await cmdRead(t);
    if (!data) { setStatus(`Track ${t + 1} is empty`); return; }

    const decoded = decodeTrackBlob(data);
    if (!decoded) { setStatus(`Track ${t + 1} decode failed`); return; }
    const audioBuf = decoded.audioBuf;

    const wavBlob = audioBufferToWavBlob(audioBuf);
    const url = URL.createObjectURL(wavBlob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `track${t + 1}.wav`;
    a.click();
    URL.revokeObjectURL(url);
    setStatus(`Track ${t + 1} downloaded as WAV (${audioBuf.numberOfChannels}ch, ${audioBuf.length} frames, ${audioBuf.sampleRate} Hz; stored as ${MLRC.CODECS[decoded.codec].label})`);
  } catch (e) {
    setStatus('Download error: ' + e.message);
  }
}

async function eraseTrack(t) {
  if (!port) { setStatus('Not connected'); return; }
  if (!confirm(`Clear track ${t + 1}?`)) return;
  setStatus(`Erasing track ${t + 1}...`);
  try {
    await cmdErase(t);
    trackState[t].audioBuffer = null;
    trackState[t].cropStart = 0;
    trackState[t].cropEnd = 0;
    trackState[t].transients = [];
    trackState[t].cv1PitchEnabled = false;
    drawWaveform(t);
    document.getElementById(`info-${t}`).textContent = 'empty';
    document.getElementById(`cv1pitch-${t}`).checked = false;
    updateConnectButton();
    setStatus(`Track ${t + 1} cleared`);
  } catch (e) {
    setStatus('Erase error: ' + e.message);
  }
}

// Per-track preview state
const previewState = [];

function setPreviewButtonActive(t, active) {
  const btn = document.getElementById(`preview-btn-${t}`);
  if (!btn) return;
  btn.classList.toggle('active', active);
  btn.textContent = active ? 'Stop' : 'Preview';
}

/* (Re)wire a running preview through the track's filter: src -> filter -> panner. */
function setPreviewFilter(t) {
  const ps = previewState[t];
  if (!ps || !ps.panner) return;
  const coeffs = ladderIIRCoefficients(trackState[t].lpfSlot, ps.actx.sampleRate);
  const next = coeffs ? ps.actx.createIIRFilter(coeffs.feedforward, coeffs.feedback) : null;
  try { ps.src.disconnect(); } catch (_) {}
  if (ps.filter) { try { ps.filter.disconnect(); } catch (_) {} }
  if (next) {
    ps.src.connect(next);
    next.connect(ps.panner);
  } else {
    ps.src.connect(ps.panner);
  }
  ps.filter = next;
}

function stopPreview(t, updateStatus = false) {
  const ps = previewState[t];
  if (!ps) return false;

  try { ps.src.onended = null; } catch (_) {}
  try { ps.src.stop(); } catch (_) {}
  try { ps.actx.close(); } catch (_) {}

  previewState[t] = null;
  const ph = document.getElementById(`playhead-${t}`);
  if (ph) ph.style.display = 'none';
  setPreviewButtonActive(t, false);
  if (updateStatus) setStatus(`Preview stopped for track ${t + 1}`);
  return true;
}

function stopAllPreviews(exceptTrack = -1) {
  for (let i = 0; i < previewState.length; i++) {
    if (i !== exceptTrack && previewState[i]) stopPreview(i, false);
  }
}

function previewTrack(t, forceRestart = false) {
  const st = trackState[t];
  if (!st.audioBuffer) { setStatus('No audio loaded'); return; }

  // Stop any existing preview on this track
  if (previewState[t]) {
    stopPreview(t, !forceRestart);
    if (!forceRestart) return;
  }

  stopAllPreviews(t);

  const speed = SPEEDS[st.speedIdx];
  const targetRate = recTargetRate(speed);
  const cropLen = st.cropEnd - st.cropStart;
  if (cropLen <= 0) { setStatus('No selection'); return; }

  /* Encode exactly as Upload would, then decode what the card would store. */
  let parsed;
  try {
    const prepared = prepareTrackUpload(getUploadSources(st), st.audioBuffer.sampleRate, speed,
      st.cropStart, st.cropEnd, getRecordedChannel(t), false);
    parsed = MLRC.parseTrackBlob(prepared.blob);
  } catch (e) {
    setStatus('Preview error: ' + e.message);
    return;
  }
  if (!parsed) { setStatus('No selection'); return; }

  // Play at the TARGET rate so pitch matches the original
  const numFrames = parsed.sampleCount;
  const actx = new AudioContext({ sampleRate: Math.round(targetRate) });
  const buf = actx.createBuffer(parsed.channels, numFrames, Math.round(targetRate));
  for (let c = 0; c < parsed.channels; c++) {
    const src16 = parsed.channels16[c], out = buf.getChannelData(c);
    for (let i = 0; i < numFrames; i++) out[i] = src16[i] / 32768;
  }
  const src = actx.createBufferSource();
  src.buffer = buf;
  src.loop = true;
  let panner = null;
  if (cardHasPan) {
    /* Same equal-power law as the card; the filter sits between (see setPreviewFilter). */
    panner = actx.createStereoPanner();
    panner.pan.value = st.pan / MLR_PAN_STEPS;
    panner.connect(actx.destination);
  } else {
    src.connect(actx.destination);
  }
  src.onended = () => {
    actx.close();
    previewState[t] = null;
    const ph = document.getElementById(`playhead-${t}`);
    if (ph) ph.style.display = 'none';
    setPreviewButtonActive(t, false);
    setStatus('Preview ended');
  };
  const startTime = actx.currentTime;
  const duration = numFrames / targetRate;
  previewState[t] = { src, actx, startTime, duration, track: t, panner, filter: null };
  if (panner) setPreviewFilter(t);
  setPreviewButtonActive(t, true);
  src.start();

  // Animate playhead
  function animatePlayhead() {
    const ps = previewState[t];
    if (!ps) return;
    const elapsed = ps.actx.currentTime - ps.startTime;
    const progress = ps.duration > 0 ? ((elapsed % ps.duration) / ps.duration) : 0;
    const st2 = trackState[t];
    const len = st2.audioBuffer ? st2.audioBuffer.length : 1;
    const samplePos = st2.cropStart + progress * (st2.cropEnd - st2.cropStart);
    const container = document.getElementById(`wave-container-${t}`);
    const ph = document.getElementById(`playhead-${t}`);
    if (container && ph) {
      const px = (samplePos / len) * container.clientWidth;
      ph.style.left = px + 'px';
      ph.style.display = 'block';
    }
    requestAnimationFrame(animatePlayhead);
  }
  requestAnimationFrame(animatePlayhead);
  setStatus(`Preview ${trackRoutingLabel(t)}: ${duration.toFixed(2)}s, ${formatLabel(parsed.codec, Math.round(targetRate), parsed.channels)} (${speed.name}, rec ${speedShiftToLabel(st.recordSpeedShift ?? 0)})`);
}

async function refreshInfo(options = {}) {
  const { quietErrors = false } = options;
  if (!port) return;
  try {
    const tracks = await cmdInfo(options);
    for (const t of tracks) {
      const el = document.getElementById(`info-${t.index}`);
      if (trackState[t.index] && t.recordedChannel !== null) {
        trackState[t.index].recordedChannel = t.recordedChannel;
        trackState[t.index].cv1PitchEnabled = t.cv1PitchEnabled !== false;
        const chSel = document.getElementById(`channel-${t.index}`);
        const cvSel = document.getElementById(`cv1pitch-${t.index}`);
        if (chSel) chSel.value = t.recordedChannel;
        if (cvSel) cvSel.checked = trackState[t.index].cv1PitchEnabled;
      }
      if (t.problem) {
        el.textContent = `unreadable (damaged header: ${t.problem}); upload or clear to replace it`;
      } else if (t.sampleCount > 0) {
        const rate = t.rateMark !== null ? sampleRateForMark(t.rateMark) : getCardSampleRate();
        const dur = (t.sampleCount / rate).toFixed(2);
        const spd = speedShiftToLabel(t.recordSpeedShift);
        const routing = trackState[t.index] ? trackRoutingLabel(t.index) : `ch ${(t.recordedChannel || 0) + 1}`;
        const cv = t.cv1PitchEnabled === false ? 'off' : 'on';
        const unit = t.channels === 2 ? 'frames' : 'samples';
        el.textContent = `${t.sampleCount} ${unit} (${dur}s at 1x), ${t.audioBytes} bytes, ${formatLabel(cardFormat.codec, rate, t.channels)}, rec ${spd}, ${routing}, cv ${cv}`;
      } else {
        el.textContent = 'empty';
      }
    }
    updateConnectButton();
    return tracks;
  } catch (e) {
    if (!quietErrors) setStatus('Info error: ' + e.message);
    throw e;
  }
}

/** Decode a track blob into an AudioBuffer. The header magic picks the
 *  decoder: 'MLR4' 4-bit ADPCM, 'MLR6' 6-bit ADPCM, 'MLRP' 12-bit PCM
 *  (mono, or stereo as a 2-channel buffer). */
function decodeTrackBlob(data) {
  const parsed = MLRC.parseTrackBlob(data);
  if (!parsed) return null;
  const { codec, sampleCount, channels, channels16, recordSpeedShift, recordedChannel, rateMark, cv1PitchEnabled } = parsed;
  const storedSampleRate = Math.max(3000, Math.round(sampleRateForMark(rateMark, codec) * speedShiftToRatio(recordSpeedShift)));

  const buf = new AudioBuffer({ length: sampleCount, sampleRate: storedSampleRate, numberOfChannels: channels });
  for (let c = 0; c < channels; c++) {
    const src = channels16[c], out = buf.getChannelData(c);
    for (let i = 0; i < sampleCount; i++) out[i] = src[i] / 32768;
  }
  return { audioBuf: buf, codec, channels, recordSpeedShift, recordedChannel, cv1PitchEnabled };
}

/** Read all tracks from device and populate waveform displays */
async function readAllTracks() {
  if (!port) return;
  const trackInfo = deviceTrackInfo.length === MLR_NUM_TRACKS ? deviceTrackInfo : await cmdInfo();
  const nonEmptyTracks = trackInfo.filter(t => t.sampleCount > 0 && !t.problem);
  const unreadable = [];
  let nonEmptyIndex = 0;

  for (let t = 0; t < MLR_NUM_TRACKS; t++) {
    const info = trackInfo[t];
    if (info && info.problem) unreadable.push(t + 1);
    if (!info || info.sampleCount === 0 || info.problem) {
      if (info && info.recordedChannel !== null) {
        trackState[t].recordedChannel = info.recordedChannel;
        trackState[t].cv1PitchEnabled = info.cv1PitchEnabled !== false;
        const chSel = document.getElementById(`channel-${t}`);
        const cvSel = document.getElementById(`cv1pitch-${t}`);
        if (chSel) chSel.value = info.recordedChannel;
        if (cvSel) cvSel.checked = trackState[t].cv1PitchEnabled;
      }
      trackState[t].audioBuffer = null;
      trackState[t].cropStart = 0;
      trackState[t].cropEnd = 0;
      trackState[t].transients = [];
      drawWaveform(t);
      continue;
    }

    nonEmptyIndex++;
    setStatus(`Reading track ${t + 1} (${nonEmptyIndex} of ${nonEmptyTracks.length})...`);
    await yieldToUi();
    let data = null;
    let lastProgressTime = 0;
    let lastProgressPercent = -1;
    for (let attempt = 0; attempt < 3; attempt++) {
      try {
        data = await cmdRead(t, (pct, received, totalLen) => {
          const percent = Math.round(pct * 100);
          const now = Date.now();
          if (percent !== lastProgressPercent && (percent === 100 || now - lastProgressTime >= 150)) {
            lastProgressTime = now;
            lastProgressPercent = percent;
            if (percent % 10 === 0 || percent === 100) {
              console.debug(`Track ${t + 1} read progress: ${received}/${totalLen} bytes (${percent}%)`);
            }
            setStatus(`Reading track ${t + 1} (${nonEmptyIndex} of ${nonEmptyTracks.length})... ${percent}%`);
          }
        });
        break;
      } catch (e) {
        console.warn(`Track ${t + 1} read attempt ${attempt + 1}/3 failed:`, e);
        if (attempt < 2) {
          setStatus(`Track ${t + 1} read interrupted, retrying...`);
          await new Promise(r => setTimeout(r, 500));
        } else if (/^(Invalid read length|Read failed)/.test(e.message)) {
          /* the card answered, but not with this track: leave it out and
           * load the rest (a transport error still fails the connection) */
          console.error(`Track ${t + 1} read failed after 3 attempts:`, e);
          unreadable.push(t + 1);
          const el = document.getElementById(`info-${t}`);
          if (el) el.textContent = `unreadable (${e.message}); upload or clear to replace it`;
        } else {
          console.error(`Track ${t + 1} read failed after 3 attempts:`, e);
          throw e;
        }
      }
    }
    if (data === null) {
      trackState[t].audioBuffer = null;
      trackState[t].cropStart = 0;
      trackState[t].cropEnd = 0;
      trackState[t].transients = [];
    } else {
      setStatus(`Processing track ${t + 1} (${nonEmptyIndex} of ${nonEmptyTracks.length})...`);
      await yieldToUi();
      const decoded = decodeTrackBlob(data);
      if (decoded) {
        trackState[t].audioBuffer = decoded.audioBuf;
        trackState[t].transients = detectTransients(decoded.audioBuf);
        trackState[t].cropStart = 0;
        trackState[t].cropEnd = decoded.audioBuf.length;
        trackState[t].speedIdx = speedShiftToIdx(decoded.recordSpeedShift);
        trackState[t].recordSpeedShift = decoded.recordSpeedShift;
        trackState[t].recordedChannel = decoded.recordedChannel;
        trackState[t].cv1PitchEnabled = decoded.cv1PitchEnabled;
        document.getElementById(`speed-${t}`).value = trackState[t].speedIdx;
        document.getElementById(`channel-${t}`).value = trackState[t].recordedChannel;
        document.getElementById(`cv1pitch-${t}`).checked = trackState[t].cv1PitchEnabled;
        updateCropForSpeed(t);
        drawWaveform(t);
      } else {
        throw new Error(`Track ${t + 1} decode failed`);
      }
    }
    drawWaveform(t);
    await yieldToUi();
  }
  setStatus(unreadable.length
    ? `Tracks loaded; track${unreadable.length > 1 ? 's' : ''} ${unreadable.join(', ')} unreadable`
    : 'All tracks loaded');
}

/** Update speed dropdowns and heading after connection. */
function updateUIForDeviceMode() {
  document.querySelector('h1').textContent = 'MLRws Sample Manager';
  document.title = 'MLRws Sample Manager';
  for (let t = 0; t < MLR_NUM_TRACKS; t++) {
    const sel = document.getElementById(`speed-${t}`);
    if (!sel) continue;
    updateSpeedLabels(t);
    /* filter slot names depend on the firmware (1.3.0 moved them up) */
    const lpfSel = document.getElementById(`lpf-${t}`);
    if (lpfSel) lpfTables().labels.forEach((l, i) => { if (lpfSel.options[i]) lpfSel.options[i].text = l; });
    if (trackState[t] && trackState[t].audioBuffer) {
      updateCropForSpeed(t);
    }
  }
}

// ---- Init ----
let browserSupported = true;
try {
  assertSupportedBrowser();
} catch (e) {
  browserSupported = false;
  setUnsupportedBrowserError(e.message);
  console.error(e);
}

/* Checkbox clicks settle for a moment, then the whole set goes to the card;
 * sends queue one after another so quick clicks never overlap on the port. */
const cvTargetTimers = [null, null];
let cvTargetQueue = Promise.resolve();
for (const input of [0, 1]) {
  for (const box of cvTargetBoxes(input)) {
    box.addEventListener('change', () => {
      const t = parseInt(box.dataset.track, 10);
      let mask = 0;
      if (t !== 0) {
        for (const b of cvTargetBoxes(input)) {
          const bt = parseInt(b.dataset.track, 10);
          if (bt && b.checked) mask |= 1 << (bt - 1);
        }
      }
      renderCvTargetBoxes(input, mask);  /* "last touched" clears the tracks; no tracks = last touched */
      if (!port || cardCvTargets === null) return;
      clearTimeout(cvTargetTimers[input]);
      cvTargetTimers[input] = setTimeout(() => {
        cvTargetQueue = cvTargetQueue.then(async () => {
          try {
            await syncCvTarget(input, mask);
          } catch (err) {
            setStatus(`CV In ${input + 1} target error: ` + err.message);
            /* the card may have switched even if confirming it failed: re-read */
            try { await refreshInfo({ quietErrors: true }); } catch (_) { updateCardSettingsUI(); }
          }
        });
      }, 400);
    });
  }
}

document.getElementById('cv2-mode').addEventListener('change', async (e) => {
  const mode = parseInt(e.target.value, 10) === 0 ? 0 : 1;
  if (!port || cardCv2Mode === null) return;
  /* Show the chosen mode's controls straight away; a failure re-reads the card. */
  document.getElementById('rot-controls').hidden = mode !== 0;
  try {
    await syncCv2Mode(mode);
  } catch (err) {
    setStatus('CV In 2 mode error: ' + err.message);
    /* the card may have switched even if confirming it failed: re-read */
    try { await refreshInfo({ quietErrors: true }); } catch (_) { updateCardSettingsUI(); }
  }
});

document.getElementById('rot-range').addEventListener('input', (e) => {
  document.getElementById('rot-range-val').textContent = `${e.target.value}%`;
});
document.getElementById('rot-range').addEventListener('change', async (e) => {
  const pct = Math.max(1, Math.min(100, parseInt(e.target.value, 10) || 100));
  if (!port || cardRotRange === null) return;
  try {
    await syncRotRange(pct);
  } catch (err) {
    setStatus('Rotation range error: ' + err.message);
    updateCardSettingsUI();  // snap back to the card's value
  }
});

document.getElementById('connect-btn').addEventListener('click', async () => {
  if (!browserSupported) return;

  if (isSerialConnected()) {
    await manualSerialDisconnect();
    return;
  }

  try {
    isManualDisconnect = false;
    clearAutoReconnectTimer();
    await serialConnect();
    await initialiseDeviceConnection();
    await rememberConnectedPort();
  } catch (e) {
    if (port || reader || writer) {
      await serialDisconnect(false);
    }
    setStatus('Connection error: ' + e.message);
  }
});

createTrackUI();
updateConnectButton();

document.addEventListener('dragover', (e) => {
  if (Array.from(e.dataTransfer?.types || []).includes('Files')) {
    e.preventDefault();
  }
});

document.addEventListener('drop', (e) => {
  if (Array.from(e.dataTransfer?.types || []).includes('Files')) {
    e.preventDefault();
  }
});

if (navigator.serial && typeof navigator.serial.addEventListener === 'function') {
  navigator.serial.addEventListener('connect', (event) => {
    if (!autoReconnectEnabled || isSerialConnected() || !selectedPort) return;

    const eventPort = event?.port || event?.target;
    if (eventPort && !isSamePort(eventPort, selectedPort, selectedPortInfo)) return;

    scheduleAutoReconnect(150);
  });

  navigator.serial.addEventListener('disconnect', async (event) => {
    const eventPort = event?.port || event?.target;
    if (eventPort && selectedPort && !isSamePort(eventPort, selectedPort, selectedPortInfo)) return;

    if (!eventPort || eventPort === port || isSamePort(eventPort, port, selectedPortInfo)) {
      await handleUnexpectedDisconnect('Device disconnected');
    }
  });
}

window.addEventListener('resize', () => {
  for (let t = 0; t < MLR_NUM_TRACKS; t++) drawWaveform(t);
});
