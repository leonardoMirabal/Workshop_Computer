/*
 * emu.js — builds card_emu.c against each firmware's own sources and runs
 * it: flash-image fixtures recorded by the firmware's engine, and a Web
 * Serial port (for MLRws.js) whose far end is the firmware's sample
 * manager serving such an image. Plain Node and `cc`.
 */
'use strict';

const fs = require('fs');
const path = require('path');
const { execFileSync, spawn, spawnSync } = require('child_process');

const REL = path.resolve(__dirname, '..', '..', '..', '..');  // releases/
const EMU = __dirname;
const SIM_STUBS = path.join(REL, '117_MLRws_Stereo', 'tools', 'sim', 'stubs');

/* The firmwares, with the defines their CMakeLists.txt passes. */
const FIRMWARES = {
  '1.2.1': { dir: '15_MLRws', fw: 121, version: '1.2.1', rate: 24000,
    defs: ['MLR_TRACK_FLASH_SIZE=319488'] },
  '1.3.1': { dir: '119_MLRws_Mono', fw: 131, version: '1.3.1', rate: 24000,
    defs: ['MLR_TRACK_FLASH_SIZE=319488'] },
  '2.0.0-2mb': { dir: '117_MLRws_Stereo', fw: 200, version: '2.0.0', rate: 32000, flashMb: 2,
    defs: ['MLR_FLASH_BYTES=2097152u', 'MLR_ERASE_SUSPEND=0'], guard: true, mixBlock: true },
  '2.0.0-16mb': { dir: '117_MLRws_Stereo', fw: 200, version: '2.0.0', rate: 32000, flashMb: 16,
    defs: ['MLR_FLASH_BYTES=16777216u', 'MLR_ERASE_SUSPEND=0'], guard: true, mixBlock: true },
};

function build(name, outDir) {
  const f = FIRMWARES[name];
  const src = path.join(REL, f.dir);
  const bin = path.join(outDir, `card_emu_${name}`);
  const common = ['-O1', '-std=gnu11', '-w', '-I', path.join(EMU, 'stubs'), '-I', SIM_STUBS, '-I', src,
    `-DEMU_FW=${f.fw}`, `-DMLR_FIRMWARE_VERSION="${f.version}"`, `-DMLR_SAMPLE_RATE_HZ=${f.rate}u`,
    '-DMLR_FIRMWARE_RESERVE=163840', '-DMLR_MONITOR_DEFAULT_MODE=2', '-DMLR_COLD_FUNC=', '-DCONV_FLASH_FUNC=',
    '-DMLR_SIM', ...f.defs.map((d) => '-D' + d)];
  /* mlr.c and device_mode.c call flash_guard.c's wrappers on 2.0 (-Wl,--wrap on the card) */
  const wrap = f.guard ? ['-Dflash_range_erase=__wrap_flash_range_erase',
    '-Dflash_range_program=__wrap_flash_range_program'] : [];
  const objs = [];
  /* The card's linker sections (section(".flashdata...")) aren't valid
   * Mach-O names: compile a copy without them, the code unchanged. */
  const cc = (file, extra) => {
    const base = path.basename(file, '.c');
    const copy = path.join(outDir, `${name}_${base}.c`);
    fs.writeFileSync(copy, `#line 1 "${file}"\n` +
      fs.readFileSync(file, 'utf8').replace(/section\("\.[^"]*"\)/g, 'used'));
    const o = path.join(outDir, `${name}_${base}.o`);
    execFileSync('cc', [...common, ...extra, '-c', copy, '-o', o], { stdio: 'inherit' });
    objs.push(o);
  };
  cc(path.join(src, 'mlr.c'), wrap);
  cc(path.join(src, 'device_mode.c'), wrap);
  if (f.mixBlock) cc(path.join(src, 'mix_block.c'), []);
  if (f.guard) cc(path.join(src, 'flash_guard.c'), []);
  cc(path.join(EMU, 'card_emu.c'), []);
  /* (macOS ld warns that the 16 MB flash array's alignment is reduced: harmless) */
  execFileSync('cc', ['-o', bin, ...objs, '-lm'], { stdio: ['ignore', 'inherit', 'pipe'] });
  return bin;
}

/* Run the emulator to completion (fixtures): returns stderr. */
function run(bin, args) {
  const r = spawnSync(bin, args, { stdio: ['ignore', 'ignore', 'pipe'] });
  if (r.status !== 0) throw new Error(`${path.basename(bin)} ${args.join(' ')}: exit ${r.status}: ${r.stderr}`);
  return r.stderr.toString();
}

/* A Web Serial port whose device is `bin --serve` on `image`. The image the
 * session leaves is written to `outImage` when the port closes. */
class EmuSerialPort {
  constructor(bin, image, outImage, extra = []) {
    this.bin = bin; this.image = image; this.outImage = outImage; this.extra = extra;
    this.sent = [];  // what the app wrote, for checks
  }
  getInfo() { return { usbVendorId: 0x2e8a, usbProductId: 0x10c1 }; }
  async open() {
    const args = ['--serve', ...(this.image ? ['--in', this.image] : []),
      ...(this.outImage ? ['--out', this.outImage] : []), ...this.extra];
    this.child = spawn(this.bin, args, { stdio: ['pipe', 'pipe', 'inherit'] });
    this.exited = new Promise((res) => this.child.on('exit', res));
    const queue = [];
    let waiting = null, ended = false;
    this.child.stdout.on('data', (b) => {
      const chunk = new Uint8Array(b);
      if (waiting) { const w = waiting; waiting = null; w({ value: chunk, done: false }); } else queue.push(chunk);
    });
    this.child.stdout.on('end', () => {
      ended = true;
      if (waiting) { const w = waiting; waiting = null; w({ value: undefined, done: true }); }
    });
    const port = this;
    this.readable = {
      getReader() {
        return {
          read() {
            if (queue.length) return Promise.resolve({ value: queue.shift(), done: false });
            if (ended || port.closed) return Promise.resolve({ value: undefined, done: true });
            return new Promise((res) => { waiting = res; });
          },
          async cancel() { port.closed = true; if (waiting) { const w = waiting; waiting = null; w({ value: undefined, done: true }); } },
          releaseLock() {},
        };
      },
    };
    this.writable = {
      getWriter() {
        return {
          async write(data) {
            const buf = Buffer.from(data);
            port.sent.push(buf);
            await new Promise((res) => port.child.stdin.write(buf, res));
          },
          releaseLock() {},
        };
      },
    };
  }
  /* bytes the app sent, as one buffer */
  sentBytes() { return Buffer.concat(this.sent); }
  async close() {
    this.closed = true;
    if (this.child && !this.child.stdin.destroyed) this.child.stdin.end();
    if (this.child) await this.exited;
  }
}

module.exports = { FIRMWARES, build, run, EmuSerialPort };
