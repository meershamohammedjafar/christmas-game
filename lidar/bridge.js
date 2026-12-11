'use strict';
// The LiDAR bridge: sensor packets in, game hits out, plus everything a technician needs
// to commission the wall (background capture, calibration, verify, throw test, quiet check).
//
//   const bridge = new Bridge({ dataDir, source: { type: 'udp', port: 2368, address } });
//   bridge.on('msg', (topic, data) => ...);     // see the topic list below
//   bridge.start();
//   bridge.command({ cmd: 'calibrate', preset: 'reach' });
//
// Topics sent through 'msg':
//   cmd         { c: 'hit', x, y }   a hit for the game (run mode only), x and y in 0..1
//   lidar       status, four times a second
//   lidar.cal   calibration session state, on every change and 10 times a second while live
//   lidar.hit   every detection with its details (all modes that detect)
//   lidar.live  what is in the plane right now, for the wall marker in verify mode (20 Hz)
//   lidar.scan  decimated raw scan with foreground flags, for a plan view (8 Hz)
//   nav         { to: 'calibrate' | 'game' }   which page the wall browser should show
//
// A sensor is known by the address its packets come from; background, calibration and
// statistics are kept per sensor, so a second unit can be added for redundancy. One sensor
// is the tested path. Nothing in here has run against the real wall yet.

const fs = require('fs');
const path = require('path');
const dgram = require('dgram');
const EventEmitter = require('events');
const pavo = require('./pavo.js');
const calib = require('./calib.js');
const detect = require('./detect.js');

const DEG = Math.PI / 180;
const MAX_SENSORS = 4;
const STATUS_PERIOD = 0.25;
const CAL_PERIOD = 0.1;
const LIVE_PERIOD = 0.05;
const PLAN_PERIOD = 0.125;
const IDLE_TIMEOUT = 20 * 60;       // a forgotten technician session returns to the game

// Every setting: [default, min, max] for numbers, a list for choices, true/false for switches.
// "nullable" numbers accept null, meaning "derive it" (see detect.resolve).
const SETTINGS = {
  ballDiameter: [0.15, 0.04, 0.5],
  planeOffset: [0.10, 0.01, 0.4],
  margin: [0.04, 0.01, 0.3],
  edgeMargin: [0.20, 0.02, 1],
  minPoints: [2, 1, 8, 'int'],
  minWidth: [null, 0, 0.3, 'nullable'],
  singlePoint: ['confirm', 'off', 'fire'],
  singlePointRange: [4, 0, 30],
  minIntensity: [0, 0, 255, 'int'],
  edgeLeft: [0.03, -0.5, 0.5],
  edgeRight: [0.03, -0.5, 0.5],
  edgeTop: [0.03, -0.5, 0.5],
  bottomStrip: [0, 0, 2, 'nullable'],
  mergeWindow: [0.15, 0.05, 2],
  mergeGate: [null, 0.05, 2, 'nullable'],
  obstructionAfter: [0.25, 0.1, 5],
  clearTime: [0.5, 0.1, 10],
  maskMargin: [0.30, 0, 2],
  absorbAfter: [20, 0, 3600],
  maxHitsPerSecond: [8, 1, 100, 'int'],
  bounceGuard: [0, 0, 10],
  wallWidth: [5, 1, 50],            // real width of the picture, metres
  wallHeight: [2, 0.5, 20],         // real height of the picture, metres
  wallBottom: [0.4, 0, 3],          // bottom edge of the picture above the floor the technician stands on, metres
  reachHeight: [1.8, 0.8, 4],       // how high above the floor the technician can press the probe
  probe: ['ball', 'tube', 'hand'],  // what is held on the calibration targets: the game ball, a tube or
                                    // bottle held end-on (for when the ball does not reach the beam), a fist
  probeDiameter: [null, 0.03, 0.5, 'nullable'],   // null = the ball diameter
  sensorBelow: [null, 0, 3, 'nullable'],          // taped: sensor below the picture's bottom edge, metres (null = not measured)
  sensorFromLeft: [null, -2, 52, 'nullable'],     // taped: sensor from the picture's left edge, metres (null = not measured)
  stretchFit: false,                // let the calibration fit a stretched picture (affine); off: a tilted probe looks the same
  dwellTime: [1.0, 0.3, 5],
  backgroundSeconds: [3, 1, 30],
  backgroundDelay: [3, 0, 30],
  fastPath: true,                   // detect per packet instead of per revolution (lower latency)
};

const NO_DATA_HINTS = [
  'Windows Firewall: allow node.exe on the sensor\'s network.',
  'Another program is using UDP port 2368 (PavoView, the Python tools): close it.',
  'This PC\'s network port for the sensor must have the address the sensor sends to (the one set for it in PavoView; on a new sensor 10.10.10.100). Do not change an address that worked before.',
  'Vendor software may have left the sensor in passive mode: switch the sensor off and on.',
  'Wireshark shows 126-byte packets going to another port: set the destination port back to 2368 in PavoView.',
];

const own = (obj, key) => Object.prototype.hasOwnProperty.call(obj, key);

function defaults() {
  const out = {};
  for (const key of Object.keys(SETTINGS)) {
    const spec = SETTINGS[key];
    out[key] = Array.isArray(spec) ? spec[0] : spec;
  }
  return out;
}

// One value checked against its spec. Returns { ok, value }.
function checkSetting(key, value) {
  // Own keys only: "constructor" or "toString" are not settings.
  if (!own(SETTINGS, key)) return { ok: false };
  const spec = SETTINGS[key];
  if (typeof spec === 'boolean') return typeof value === 'boolean' ? { ok: true, value } : { ok: false };
  if (typeof spec[0] === 'string') return spec.includes(value) ? { ok: true, value } : { ok: false };
  if (value === null) return spec[3] === 'nullable' ? { ok: true, value: null } : { ok: false };
  if (typeof value !== 'number' || !isFinite(value)) return { ok: false };
  let v = Math.min(spec[2], Math.max(spec[1], value));
  if (spec[3] === 'int') v = Math.round(v);
  return { ok: true, value: v };
}

// { data } from a JSON file, data null when it is missing or unreadable. A leading byte order
// mark (Notepad's "UTF-8 with BOM", PowerShell 5) is ignored.
function parseFile(file) {
  let text;
  try { text = fs.readFileSync(file, 'utf8'); } catch (e) { return { data: null, missing: e.code === 'ENOENT' }; }
  try { return { data: JSON.parse(text.replace(/^﻿/, '')), missing: false }; } catch (e) { return { data: null, missing: false }; }
}

function modified(file) {
  try { return fs.statSync(file).mtimeMs; } catch (e) { return 0; }
}
function dateOf(file) {
  const ms = modified(file);
  if (!ms) return '';
  try { return new Date(ms).toLocaleString([], { day: 'numeric', month: 'short', hour: '2-digit', minute: '2-digit' }); } catch (e) { return ''; }
}

// problems: an array that gets a line (text starting with the file name) when the file exists
// but cannot be used, or when another copy had to be used: the .tmp of a save whose last step
// was refused or interrupted, or the .bak kept by the last save.
// valid: an optional test of the content's shape; a file that fails it counts as unusable.
function readJson(file, problems, valid) {
  const good = (r) => !!(r.data && typeof r.data === 'object' && (!valid || valid(r.data)));
  const name = path.basename(file);
  const main = parseFile(file), tmp = parseFile(file + '.tmp');
  // A complete .tmp that is newer than the main file is a save that was written but could not
  // replace the file (on Windows a virus scanner or the indexer can hold it for a moment). It
  // is the newest data: use it, and try once more to put it in place.
  if (good(tmp) && (!good(main) || modified(file + '.tmp') > modified(file))) {
    let placed = false;
    try { if (good(main)) fs.copyFileSync(file, file + '.bak'); fs.renameSync(file + '.tmp', file); placed = true; } catch (e) { /* the next save tries again */ }
    if (problems) problems.push(name + ': the last save had not been finished, so the newer copy in ' + name + '.tmp was used' + (placed ? ' and put in its place.' : '.'));
    return tmp.data;
  }
  if (good(main)) return main.data;
  const what = main.missing ? ' was missing' : main.data ? ' does not hold what this program expects' : ' could not be read';
  const bak = parseFile(file + '.bak');
  if (good(bak)) {
    const date = dateOf(file + '.bak');
    if (problems) problems.push(name + what + ': the copy in ' + name + '.bak' + (date ? ' (from ' + date + ')' : '') + ' was used instead. That is the save before the last one: check that it is still right.');
    return bak.data;
  }
  if (!main.missing && problems) problems.push(name + what + ' (damaged file?): it was ignored and the sensor started without it.');
  return null;
}

function sleepSync(ms) {
  try { Atomics.wait(new Int32Array(new SharedArrayBuffer(4)), 0, 0, ms); } catch (e) { const end = Date.now() + ms; while (Date.now() < end) { /* wait */ } }
}

// Replace a file by another. On Windows this can be refused for a moment while a virus scanner
// or the search indexer has the old file open: try a few times over about a second.
function renameOver(from, to) {
  for (let i = 0; ; i++) {
    try { return fs.renameSync(from, to); } catch (e) {
      if (i >= 5 || !['EPERM', 'EBUSY', 'EACCES'].includes(e.code)) throw e;
      sleepSync(60 * (i + 1));
    }
  }
}

// Write through a temporary file that is flushed to disk before it replaces the old one, so a
// crash or a power cut never leaves half a calibration behind. The previous file is kept as .bak.
function writeJson(file, data) {
  fs.mkdirSync(path.dirname(file), { recursive: true });
  const tmp = file + '.tmp';
  const fd = fs.openSync(tmp, 'w');
  try {
    fs.writeFileSync(fd, JSON.stringify(data, null, 1));
    fs.fsyncSync(fd);
  } finally {
    fs.closeSync(fd);
  }
  try { fs.copyFileSync(file, file + '.bak'); } catch (e) { /* no earlier file */ }
  renameOver(tmp, file);
}

// A stored fit the detector can use: six finite numbers that can be inverted.
function usableFit(f) {
  return !!(f && typeof f === 'object' && Array.isArray(f.matrix) && f.matrix.length === 6 && f.matrix.every(Number.isFinite) &&
    Math.abs(f.matrix[0] * f.matrix[4] - f.matrix[1] * f.matrix[3]) > 1e-12);
}
const sensorsObject = (d) => !!(d.sensors && typeof d.sensors === 'object' && !Array.isArray(d.sensors));

// The picture is drawn as large as fits the browser window, in the stage's shape. When the
// window has another shape (a normal window with tabs and an address bar, not full screen)
// the picture is smaller than the window and black bars fill the rest. Returns null when the
// picture fills the window, otherwise how much narrower (kW) or lower (kH) it is drawn.
function letterbox(vp) {
  if (!vp || !(vp.w > 0 && vp.h > 0)) return null;
  const k = (vp.h / calib.STAGE_H) / (vp.w / calib.STAGE_W);
  if (Math.abs(k - 1) <= 0.01) return null;
  return { kW: Math.min(1, k), kH: Math.min(1, 1 / k), pictureW: Math.round(vp.w * Math.min(1, k)), pictureH: Math.round(vp.h * Math.min(1, 1 / k)) };
}
// Two reported window sizes, compared in device pixels: zooming a page changes its size in
// page units but not the picture on the wall.
function sizeDiffers(a, b) {
  const ka = a.dpr > 0 ? a.dpr : 1, kb = b.dpr > 0 ? b.dpr : 1, tol = 2 * Math.max(ka, kb) + 0.5;
  return Math.abs(a.w * ka - b.w * kb) > tol || Math.abs(a.h * ka - b.h * kb) > tol;
}
const sizeText = (v) => v.w + ' x ' + v.h;

// Settings files written before SETTINGS_VERSION held every setting, defaults included, so an
// old checkout's defaults stayed pinned. These were the defaults then that have changed since.
const SETTINGS_VERSION = 2;
const OLD_DEFAULTS = { wallWidth: 10, wallBottom: 0, bottomStrip: null, mergeWindow: 0.25 };

const r3 = (v) => Math.round(v * 1000) / 1000;
const r1 = (v) => Math.round(v * 10) / 10;

function median(list) {
  const s = list.slice().sort((a, b) => a - b);
  return s[s.length >> 1];
}

// Why a background capture failed, in words, from Bridge._finishCapture's results.
function tooFewScans(results) {
  const r = Object.values(results || {})[0];
  if (!r || r.need === undefined) return 'The sensor sent too few scans for a background.';
  if (r.stopped) return 'The sensor stopped sending during the background capture. Check its power and network cable, then start again.';
  let text = 'The sensor sent too few complete scans for a background: ' + r.scans + ' in ' + r.seconds + ' s, ' + r.need + ' needed.';
  if (r.scansPerS > 0 && r.scansPerS < 28) text += ' It turns at ' + r.scansPerS + ' Hz; set it to 30 Hz in PavoView.';
  if (r.completeShare < 0.95) text += ' ' + Math.round((1 - r.completeShare) * 100) + '% of the scans arrive incomplete: packets are lost on the way. Check the network cable and close other programs.';
  return text;
}

// Follows blobs from scan to scan during calibration and tells how long each has held still.
class Dwell {
  constructor() { this.tracks = []; }
  reset() { this.tracks = []; }
  update(clusters, t, stepRad) {
    // flags: seen (1) or missed (0) for each of the last 90 scans; seen = how many 1s it holds.
    for (const tr of this.tracks) {
      tr.hit = false; tr.scans++; tr.missed++;
      tr.flags.push(0);
      if (tr.flags.length > 90) tr.seen -= tr.flags.shift();
    }
    for (const c of clusters) {
      let best = null, bd = 0.10;
      for (const tr of this.tracks) {
        const d = Math.hypot(c.x - tr.mx, c.y - tr.my);
        if (!tr.hit && d < bd) { best = tr; bd = d; }
      }
      if (!best) {
        this.tracks.push({ xs: [c.x], ys: [c.y], mx: c.x, my: c.y, first: t, since: t, last: t, scans: 1,
          flags: [1], seen: 1, hit: true, missed: 0, restarts: 0, range: c.range, width: c.width, spread: 0 });
        continue;
      }
      // The same beams hit a held probe every scan, so the estimate jumps by part of a beam
      // step when the hand trembles; far away that is more than 3 cm.
      const tol = Math.max(0.03, 0.8 * stepRad * c.range);
      if (bd > tol) {
        best.xs = [c.x]; best.ys = [c.y]; best.since = t; best.scans = 1; best.restarts++; best.spread = 0;
        best.flags = [1]; best.seen = 1;
      } else {
        best.xs.push(c.x); best.ys.push(c.y);
        // Keep the last 90 positions. The share of scans that saw the probe comes from the
        // flags, a window of the last 90 scans, so misses of long ago stop counting.
        if (best.xs.length > 90) { best.xs.shift(); best.ys.shift(); }
        if (bd > best.spread) best.spread = bd;
        if (!best.flags[best.flags.length - 1]) { best.flags[best.flags.length - 1] = 1; best.seen++; }
      }
      best.mx = median(best.xs); best.my = median(best.ys);
      best.last = t; best.hit = true; best.missed = 0; best.range = c.range; best.width = c.width;
    }
    // Gone for three scans means gone: if the probe comes back, the hold starts again.
    this.tracks = this.tracks.filter((tr) => tr.missed < 3);
  }
}
// Share of the last 90 scans (or of all, when there were fewer) in which a track was seen.
const seenShare = (tr) => tr.seen / tr.flags.length;

// Until a first fit exists nothing tells where the probe should be, except this: a target is
// never level with the sensor. Whatever sits less than this far in front of the line through
// the sensor (a ball on the carpet beside a floor-level sensor, the tip of a shoe) is not
// taken for the probe on the first two targets.
const FLOOR_BAND = 0.15;
// Something that was taken for the probe and then did not move at all for this long after
// "take it off the wall" is lying or leaning there.
const LYING_AFTER = 10;

class Bridge extends EventEmitter {
  // options:
  //   dataDir   where calibration.json, settings.json, background.json and recordings/ live
  //   source    { type: 'udp', port, address } | { type: 'replay', file, loop, clock, id } | { type: 'none' }
  //             replay clock 'real' plays at recorded speed; 'recorded' runs as fast as the
  //             machine allows on the recording's own clock (tests, offline analysis)
  constructor(options) {
    super();
    const o = options || {};
    this.dataDir = o.dataDir || path.join(__dirname, '..', 'lidar-data');
    this.source = Object.assign({ type: 'none' }, o.source);
    if (this.source.type === 'udp' && !this.source.port) this.source.port = pavo.PORT;
    this.sourceState = { state: this.source.type === 'none' ? 'off' : 'starting', error: null };
    this.files = {
      settings: path.join(this.dataDir, 'settings.json'),
      calibration: path.join(this.dataDir, 'calibration.json'),
      background: path.join(this.dataDir, 'background.json'),
      recordings: path.join(this.dataDir, 'recordings'),
    };

    this.fileProblems = [];
    this.settings = defaults();
    this.settingsMigrated = [];
    let oldSettings = false;
    const saved = readJson(this.files.settings, this.fileProblems);
    if (saved && typeof saved === 'object') {
      // A whole-object file from a checkout before the 5 m wall (no wallHeight yet): its
      // untouched old defaults give way to today's.
      const old = oldSettings = !saved.version && !('wallHeight' in saved) && Object.keys(OLD_DEFAULTS).every((k) => k in saved);
      for (const key of Object.keys(saved)) {
        if (old && key in OLD_DEFAULTS && saved[key] === OLD_DEFAULTS[key]) { this.settingsMigrated.push(key); continue; }
        const c = checkSetting(key, saved[key]);
        if (c.ok) this.settings[key] = c.value;
      }
    }
    const cal = readJson(this.files.calibration, this.fileProblems, sensorsObject);
    this.calibration = cal || { version: 1, sensors: {} };
    // An entry without a usable fit (a hand-edited or damaged file) would break every page
    // that asks for the status: leave it out and say so.
    for (const id of Object.keys(this.calibration.sensors)) {
      const c = this.calibration.sensors[id];
      if (c && typeof c === 'object' && usableFit(c.fit)) continue;
      delete this.calibration.sensors[id];
      this.fileProblems.push('calibration.json: the entry for sensor ' + id + ' holds no usable calibration and was ignored. Calibrate again (step 2).');
    }
    const bgs = readJson(this.files.background, this.fileProblems, sensorsObject);
    this.backgrounds = bgs || { version: 1, sensors: {} };

    this.sensors = new Map();
    this.merger = new detect.HitMerger(this.settings);
    this.mode = this._restMode();
    this.wallPage = 'game';
    this.clock = 0;
    this.virtual = false;
    this.stray = 0;                 // datagrams that were not PAVO packets
    this.faults = 0;                // exceptions caught while handling sensor data
    this.lastError = null;
    if (oldSettings) this._saveSettings();

    this.capture = null;            // background capture in progress
    this.lastBackground = null;
    this.session = null;            // calibration session
    this.calSeq = 0;
    this.lastCal = null;
    this.test = { on: false, hits: 0, thrown: null, pct: null };
    this.quiet = { running: false, seconds: 0, remaining: 0, hits: 0, result: null };
    this.recording = { on: false, files: [], remaining: 0, packets: 0 };
    this.hits = { total: 0, last: null };
    this.latency = [];
    this.viewports = { game: null, calibrate: null };
    this.viewportAt = { game: -1, calibrate: -1 };   // when each was last reported (bridge clock)
    this.wallVisible = null;        // what the game page last said about itself: shown or in the background
    this.pages = null;              // how many game and set-up pages are connected; null = not known (no server)
    this.hidden = null;             // part of the wall hidden behind something right now: { percent, dark }
    this._hiddenAt = -1;
    this.lastActivity = 0;

    this._holder = pavo.createPacket();
    this._statusAt = -1;
    this._calAt = -1;
    this._calDirty = false;
    this._liveAt = -1;
    this._rateAt = -1;
    this._timer = null;
    this._sock = null;
    this._retry = null;
    this._replay = null;
    this._stopped = true;
  }

  // ------------------------------------------------------------------------------------
  // Lifecycle and sources

  start() {
    this._stopped = false;
    this._timer = setInterval(() => { try { this.tick(); } catch (e) { this._fault(e); } }, 50);
    if (this._timer.unref) this._timer.unref();
    if (this.source.type === 'udp') this._openUdp();
    else if (this.source.type === 'replay') this._openReplay();
    return this;
  }

  stop() {
    this._stopped = true;
    clearInterval(this._timer);
    clearTimeout(this._retry);
    if (this._sock) { try { this._sock.close(); } catch (e) { /* already closed */ } this._sock = null; }
    if (this._replay) {
      clearTimeout(this._replay.timer);
      clearImmediate(this._replay.timer);
      if (this._replay.gen) this._replay.gen.return();     // closes the file
      this._replay = null;
    }
    this._stopRecording();
  }

  _now() { return this.virtual ? this.clock : pavo.monotonic(); }

  // A fault in the sensor code must never take the game server down with it: note it,
  // show it in the status, carry on with the next packet.
  _fault(e) {
    this.faults++;
    this.lastError = 'Internal error in the sensor bridge: ' + (e && e.message ? e.message : e);
    for (const s of this.sensors.values()) { s.revOpen = false; s.det.abortRevolution(); }
  }

  _openUdp() {
    if (this._stopped) return;
    const src = this.source;
    let sock;
    try {
      sock = dgram.createSocket({ type: 'udp4', recvBufferSize: 1 << 20 });
    } catch (e) {
      sock = dgram.createSocket('udp4');
    }
    this._sock = sock;
    sock.on('error', (err) => {
      // Port taken (PavoView still open?) or the bind address is not on this PC yet: say so
      // in the status and keep trying.
      this.sourceState = { state: 'error', error: (err.code || 'ERROR') + ': ' + err.message, code: err.code || null };
      this.emit('source-error', err);
      try { sock.close(); } catch (e) { /* not open */ }
      if (this._sock === sock) this._sock = null;
      clearTimeout(this._retry);
      this._retry = setTimeout(() => this._openUdp(), 3000);
      if (this._retry.unref) this._retry.unref();
    });
    sock.on('listening', () => {
      const a = sock.address();
      this.source.port = a.port;
      this.sourceState = { state: 'listening', error: null };
      this.emit('listening', a);
    });
    // Keep this handler light: about a thousand packets arrive every second.
    sock.on('message', (msg, rinfo) => {
      try { this.feed(rinfo.address, msg, pavo.monotonic()); } catch (e) { this._fault(e); }
    });
    sock.bind(src.port, src.address || undefined);
  }

  _openReplay() {
    const src = this.source;
    if (!fs.existsSync(src.file)) {
      this.sourceState = { state: 'error', error: 'file not found: ' + src.file };
      return;
    }
    this.virtual = src.clock === 'recorded';
    this._replay = { gen: null, next: null, last: 0, due: 0, base: this.virtual ? this.clock : 0, timer: null, loops: 0 };
    this.sourceState = { state: 'replay', error: null };
    this._replayOpen();
    this._pump();
  }

  _replayOpen() {
    const rp = this._replay;
    try {
      rp.gen = pavo.readRecording(this.source.file);
      rp.next = rp.gen.next();
    } catch (e) {
      this.sourceState = { state: 'error', error: e.message };
      rp.gen = null; rp.next = { done: true };
    }
    rp.last = rp.next.done ? 0 : rp.next.value.t;
    rp.start = pavo.monotonic();
    rp.due = 0;
    rp.tickAt = 0;
  }

  _pump() {
    const rp = this._replay;
    if (!rp || this._stopped) return;
    const id = this.source.id || 'replay';
    const elapsed = pavo.monotonic() - rp.start;
    try { this._pumpSome(rp, id, elapsed); } catch (e) { this._fault(e); if (!rp.next.done) rp.next = rp.gen.next(); }
    if (rp.next.done) {
      rp.loops++;
      if (this.source.loop === false || !rp.gen) {
        if (this.sourceState.state === 'replay') this.sourceState = { state: 'ended', error: null };
        this.emit('replay-end');
        return;
      }
      // Start over. The sensor clock jumps back, so the stream is treated as new.
      const s = this.sensors.get(id);
      if (s) { s.asm.reset(); s.revOpen = false; s.lastStreamAz = -1; s.det.abortRevolution(); }
      rp.base += rp.due + 0.5;
      this._replayOpen();
    }
    rp.timer = this.virtual ? setImmediate(() => this._pump()) : setTimeout(() => this._pump(), 4);
  }

  _pumpSome(rp, id, elapsed) {
    let budget = 4000;
    while (!rp.next.done && budget-- > 0) {
      const rec = rp.next.value;
      // Long pauses in a recording are shortened to a second, as the Python viewer does.
      const due = rp.due + Math.min(Math.max(rec.t - rp.last, 0), 1);
      if (!this.virtual && due > elapsed) break;
      rp.due = due; rp.last = rec.t;
      this.feed(id, rec.data, this.virtual ? rp.base + due : pavo.monotonic());
      // On the recording's clock nothing else makes time pass: tick as the real timer would.
      if (this.virtual && due - rp.tickAt >= 0.05) { rp.tickAt = due; this.tick(rp.base + due); }
      rp.next = rp.gen.next();
    }
    if (this.virtual) this.tick(rp.base + rp.due);
  }

  // ------------------------------------------------------------------------------------
  // Sensors

  _addSensor(id) {
    const s = {
      id,
      asm: new pavo.Assembler(),
      det: new detect.Detector({ id, settings: this.settings }),
      bg: null,
      cap: null,                    // background being captured
      dwell: new Dwell(),
      view: { progress: 0, hint: null, blob: null },
      firstPacket: this.clock, lastPacket: this.clock,
      packets: 0, scans: 0, incomplete: 0,
      pps: 0, sps: 0, points: 0, beams: 0, step: 0,
      _p: 0, _s: 0, _i: 0, completeShare: 1,
      mismatch: false,
      revOpen: false, lastStreamAz: -1,
      rec: null,
      live: [],
      planAt: -1,
      shadow: new detect.Shadow(),
      shaded: null,                 // { key, fraction }: wall hidden by something in the stored background
    };
    const bg = detect.Background.fromJSON(this.backgrounds.sensors[id]);
    if (bg) { s.bg = bg; s.det.setBackground(bg); }
    const cal = own(this.calibration.sensors, id) ? this.calibration.sensors[id] : null;
    if (cal && usableFit(cal.fit)) s.det.setTransform(cal.fit);
    this.sensors.set(id, s);
    if (this.capture && this.capture.phase === 'capture') { s.cap = new detect.Background(); s.cap.begin(); }
    return s;
  }

  _cal(id) { return own(this.calibration.sensors, id) ? this.calibration.sensors[id] : null; }

  _calibrated(s) { const c = this._cal(s.id); return !!(c && c.fit); }

  // Told by the server: how many pages of each kind hold an event stream right now.
  setPages(counts) { this.pages = counts ? { wall: counts.wall | 0, setup: counts.setup | 0, other: counts.other | 0 } : null; this._statusAt = -1; }

  _ready(s) { return this._calibrated(s) && s.bg && s.bg.ready && !s.mismatch && s.det.tf; }

  _online(s) { return this.clock - s.lastPacket < 1; }

  _restMode() { return Object.keys(this.calibration.sensors).length ? 'run' : 'idle'; }

  _detecting() { return (this.mode === 'run' || this.mode === 'test' || this.mode === 'quiet') && !this.capture; }

  // One datagram from a sensor. now: seconds on the monotonic clock.
  feed(id, buf, now) {
    if (now === undefined) now = this._now();
    if (now > this.clock) this.clock = now;
    let s = this.sensors.get(id);
    if (!s) {
      if (!pavo.isPacket(buf) || this.sensors.size >= MAX_SENSORS) { this.stray++; return; }
      s = this._addSensor(id);
    }
    const before = s.asm.packets;
    const scan = s.asm.add(buf, now);
    if (s.asm.packets === before) return;        // not a data packet
    s.lastPacket = now;
    s.packets++;
    if (s.rec) { s.rec.write(buf); this.recording.packets++; }
    const streamed = this._detecting() && this.settings.fastPath && this._ready(s);
    if (streamed) this._stream(s, buf, now);
    else if (s.revOpen) { s.revOpen = false; s.det.abortRevolution(); }
    if (scan) this._scan(s, scan, now, streamed);
  }

  // Low-latency path: look at each point as its packet arrives and let a finished cluster
  // leave at once, instead of waiting for the revolution to end.
  _stream(s, buf, now) {
    const p = pavo.parsePacket(buf, this._holder);
    const stamp = s.asm.stamp, dt = s.asm.pointDt, det = s.det;
    for (let k = 0; k < pavo.POINTS; k++) {
      const az = p.az[k];
      const inside = az >= pavo.FOV_MIN && az <= pavo.FOV_MAX;
      if (s.revOpen && (!inside || az < s.lastStreamAz)) {
        det.endRevolution();
        s.revOpen = false;
        this._candidates(det.drain(), now);
      }
      s.lastStreamAz = az;
      if (!inside) continue;
      if (!s.revOpen) { det.startRevolution(s.asm.step); s.revOpen = true; }
      det.point(az, p.intensity[k] > 0 ? p.dist[k] : 0, p.intensity[k], stamp - (pavo.POINTS - 1 - k) * dt);
      if (det.waiting) this._candidates(det.drain(), now);
    }
  }

  _candidates(list, now) {
    for (const c of list) this._apply(this.merger.add(c), now);
  }

  // One finished scan (also the way in for tests and offline tools that have scans already).
  feedScan(id, scan, now) {
    if (now === undefined) now = scan.stamp;
    if (now > this.clock) this.clock = now;
    let s = this.sensors.get(id);
    if (!s) s = this._addSensor(id);
    s.lastPacket = now;
    s.packets += Math.round(scan.beams / pavo.POINTS) || 1;
    this._scan(s, scan, now, false);
  }

  // streamed: the points of this scan already went through the per-packet path.
  _scan(s, scan, now, streamed) {
    s.scans++;
    if (!scan.complete) s.incomplete++;
    s.points = s.points ? s.points * 0.9 + scan.n * 0.1 : scan.n;
    s.beams = scan.beams;
    s.step = scan.step;
    // A different step means someone changed the sensor's speed or merge setting: the
    // stored background no longer describes these beams.
    s.mismatch = !!(s.bg && s.bg.ready && scan.step > 0 && s.bg.step !== scan.step);

    let result = null;
    if (this.capture) {
      if (this.capture.phase === 'capture') {
        if (!s.cap) { s.cap = new detect.Background(); s.cap.begin(); }
        s.cap.add(scan);
      }
    } else if (this.mode === 'calibrate' && this.session) {
      result = this._calScan(s, scan, now);
    } else if (this.mode === 'verify') {
      if (s.bg && s.bg.ready && !s.mismatch) {
        result = s.det.process(scan);
        s.live = result.clusters.filter((c) => c.kind && c.X > -0.5 && c.X < c.W + 0.5 && c.Y > -0.5 && c.Y < c.H + 0.5);
      }
    } else if (this._detecting() && this._ready(s) && !streamed) {
      result = s.det.process(scan);
      this._candidates(result.candidates, now);
    }
    if (this._detecting()) this._apply(this.merger.tick(scan.stamp), now);
    // What stays in front of the wall hides the wall behind it, whether it counts as a ball
    // or lies outside the picture (a ball on the carpet beside a floor-level sensor).
    if (!this.capture && !this.session && s.bg && s.bg.ready && !s.mismatch) s.shadow.add(scan, s.det);
    else s.shadow.reset();

    if (now - s.planAt >= PLAN_PERIOD) {
      s.planAt = now;
      this._plan(s, scan, result);
    }
  }

  // The raw scan for a plan view: x, y in centimetres (sensor frame) and a flag per point
  // (0 background, 1 foreground). Background points are thinned to about 300.
  _plan(s, scan, result) {
    const fg = result && result.ready ? result.fg : s.det.flags(scan);
    const stride = Math.max(1, Math.ceil(scan.n / 300));
    const pts = [];
    for (let i = 0; i < scan.n; i++) {
      if (!fg[i] && i % stride) continue;
      pts.push(Math.round(scan.x[i] * 100), Math.round(scan.y[i] * 100), fg[i]);
    }
    this._send('lidar.scan', { sensor: s.id, seq: scan.seq, n: scan.n, step: scan.step / 100, pts });
  }

  _apply(events, now) {
    for (const e of events) {
      if (e.type === 'hit') this._hit(e, now);
      else if (e.type === 'absorb') {
        for (const id of Object.keys(e.seenBy)) {
          const s = this.sensors.get(id), seen = e.seenBy[id];
          if (s && s.bg) s.bg.absorb(seen.az0, seen.az1, seen.range, this.clock);
        }
      }
    }
  }

  _hit(e, now) {
    const x = Math.round(e.x * 10000) / 10000, y = Math.round(e.y * 10000) / 10000;
    // The game first: nothing may sit between the detection and the burst.
    if (this.mode === 'run') this._send('cmd', { c: 'hit', x, y });
    const latencyMs = r1((now - e.tSeen) * 1000);
    this.hits.total++;
    this.hits.last = { x, y, at: Date.now() };
    this.latency.push(latencyMs);
    if (this.latency.length > 200) this.latency.shift();
    // A throw test that runs long is not a forgotten session: keep the idle timeout away.
    if (this.mode === 'test') { this.test.hits++; this._testPct(); this.lastActivity = this.clock; }
    if (this.mode === 'quiet') this.quiet.hits++;
    this._send('lidar.hit', {
      id: e.id, x, y, u: r1(e.u), v: r1(e.v), mode: this.mode, sensor: e.sensor,
      points: e.n, core: e.core, widthM: r3(e.width), rangeM: r3(e.range), kind: e.kind, confirmed: e.confirmed,
      intensity: r1(e.intensity), latencyMs,
      count: this.mode === 'test' ? this.test.hits : this.mode === 'quiet' ? this.quiet.hits : this.hits.total,
    });
  }

  // ------------------------------------------------------------------------------------
  // Clock: everything that depends on time passing

  tick(now) {
    if (now === undefined) now = this._now();
    if (now > this.clock) this.clock = now;
    now = this.clock;

    if (now - this._rateAt >= 1) {
      const dt = now - this._rateAt;
      for (const s of this.sensors.values()) {
        s.pps = this._rateAt < 0 ? 0 : (s.packets - s._p) / dt;
        s.sps = this._rateAt < 0 ? 0 : (s.scans - s._s) / dt;
        const scans = s.scans - s._s;
        s.completeShare = scans > 0 ? 1 - (s.incomplete - s._i) / scans : s.completeShare;
        s._p = s.packets; s._s = s.scans; s._i = s.incomplete;
      }
      this._rateAt = now;
    }

    const cap = this.capture;
    if (cap) {
      if (cap.phase === 'delay' && now - cap.at >= cap.delay) {
        cap.phase = 'capture'; cap.at = now;
        for (const s of this.sensors.values()) { s.cap = new detect.Background(); s.cap.begin(); }
        this._calDirty = true;
      } else if (cap.phase === 'capture' && now - cap.at >= cap.seconds) {
        this._finishCapture();
      }
    }
    if (this.session) this._calTick(now);
    if (this.quiet.running) {
      this.quiet.remaining = Math.max(0, r1(this.quiet.seconds - (now - this.quiet.startedAt)));
      if (now - this.quiet.startedAt >= this.quiet.seconds) this._finishQuiet();
    }
    if (this.recording.on) {
      this.recording.remaining = Math.max(0, r1(this.recording.until - now));
      if (now >= this.recording.until) this._stopRecording();
    }
    if (this._detecting()) this._apply(this.merger.tick(now - 0.1), now);
    if (this.wallPage === 'calibrate' && now - this.lastActivity > IDLE_TIMEOUT && !this.quiet.running) {
      this.command({ cmd: 'game' });
    }

    if (this.mode === 'verify' && now - this._liveAt >= LIVE_PERIOD) {
      this._liveAt = now;
      const blobs = [];
      for (const s of this.sensors.values()) {
        if (!this._online(s)) continue;
        for (const c of s.live) {
          blobs.push({ sensor: s.id, x: r3(c.u / calib.STAGE_W), y: r3(c.v / calib.STAGE_H), widthM: r3(c.width), points: c.n, kind: c.kind });
        }
      }
      // A touch check that is being used is not a forgotten session.
      if (blobs.length) this.lastActivity = now;
      this._send('lidar.live', { mode: this.mode, blobs });
    }
    if (now - this._hiddenAt >= 1) {
      this._hiddenAt = now;
      let worst = null;
      for (const s of this.sensors.values()) {
        // Only while balls are being watched for: during the touch check the technician holds
        // things on the wall on purpose.
        if (!this._online(s) || !this._ready(s) || !this._detecting()) continue;
        const h = s.shadow.hidden(s.det);
        if (h && (!worst || h.fraction > worst.fraction)) worst = h;
      }
      // With two sensors one may see behind what blocks the other; the smaller figure would
      // be the truth then. One sensor is the tested path, so the larger one is reported.
      this.hidden = worst && worst.fraction >= 0.02 ? { percent: Math.round(worst.fraction * 100), dark: worst.dark } : null;
    }
    if (this.session || this.capture ? (this._calDirty || now - this._calAt >= CAL_PERIOD) : this._calDirty) {
      this._calDirty = false; this._calAt = now;
      this._send('lidar.cal', this.calState());
    }
    if (now - this._statusAt >= STATUS_PERIOD) {
      this._statusAt = now;
      this._send('lidar', this.status());
    }
  }

  _send(topic, data) { this.emit('msg', topic, data); }

  _setMode(mode) {
    if (mode === this.mode) return;
    this.mode = mode;
    this.merger.reset();
    for (const s of this.sensors.values()) {
      s.revOpen = false; s.det.abortRevolution(); s.live = [];
      s.det.radius = null;
    }
    this._statusAt = -1;
  }

  _nav(to) {
    this.wallPage = to;
    this._send('nav', { to });
  }

  // ------------------------------------------------------------------------------------
  // Background capture

  _startCapture(delay, then) {
    this.capture = { phase: delay > 0 ? 'delay' : 'capture', at: this.clock, delay, seconds: this.settings.backgroundSeconds, then };
    for (const s of this.sensors.values()) {
      s.cap = null;
      if (this.capture.phase === 'capture') { s.cap = new detect.Background(); s.cap.begin(); }
      s.revOpen = false; s.det.abortRevolution();
    }
    this.merger.reset();
  }

  _finishCapture() {
    const cap = this.capture;
    this.capture = null;
    const results = {};
    let good = 0;
    // Only complete scans count (one lost packet drops a scan), so ask for a sixth of what a
    // healthy 30 Hz sensor sends: enough for the statistics, and still reachable at 15 Hz with
    // some packet loss, or at 30 Hz with 5 % of the packets lost.
    const need = Math.max(10, Math.floor(cap.seconds * 5));
    for (const s of this.sensors.values()) {
      if (!s.cap) continue;
      const bg = s.cap;
      s.cap = null;
      // A sensor that stopped sending during the capture (cable pulled) gives no background,
      // however many scans it sent before.
      const sum = this._online(s) ? bg.finish(need) : { ok: false, scans: bg._cap ? bg._cap.scans : 0, stopped: true };
      if (!sum.ok) Object.assign(sum, { need, seconds: cap.seconds, scansPerS: r1(s.sps), completeShare: Math.round(s.completeShare * 100) / 100 });
      results[s.id] = sum;
      if (!sum.ok) continue;
      good++;
      s.bg = bg;
      s.mismatch = false;
      s.det.setBackground(bg);
      this.backgrounds.sensors[s.id] = bg.toJSON();
    }
    if (good) this._save('background', Object.assign(this.backgrounds, { version: 1, savedAt: new Date().toISOString() }));
    this.lastBackground = { at: new Date().toISOString(), ok: good > 0, sensors: results };
    this._statusAt = -1;
    this._calDirty = true;
    if (cap.then) cap.then(good > 0, results);
  }

  _save(name, data) {
    const what = 'Could not write ' + this.files[name] + ': ';
    try {
      writeJson(this.files[name], data);
      if (this.lastError && this.lastError.startsWith(what)) this.lastError = null;
      // A fresh file is in place: remarks about the old one no longer apply.
      const base = path.basename(this.files[name]);
      this.fileProblems = this.fileProblems.filter((text) => !text.startsWith(base));
      return true;
    } catch (e) {
      this.lastError = what + e.message;
      return false;
    }
  }

  // Only the settings that differ from the defaults are stored, so a later change of a
  // default reaches a PC that has saved its settings before.
  _saveSettings() {
    const def = defaults();
    const out = { version: SETTINGS_VERSION };
    for (const key of Object.keys(this.settings)) if (this.settings[key] !== def[key]) out[key] = this.settings[key];
    return this._save('settings', out);
  }

  // ------------------------------------------------------------------------------------
  // Calibration session

  _probe() {
    const s = this.settings;
    return { type: s.probe, diameter: s.probeDiameter === null ? s.ballDiameter : s.probeDiameter };
  }

  // The angle between two beams, radians, as the sensor sends them now (0.48 degrees as delivered).
  _stepRad() {
    for (const s of this.sensors.values()) if (s.step > 0 && this._online(s)) return s.step / 100 * DEG;
    return 0.48 * DEG;
  }

  // How far the farthest corner of the picture is from the sensor, metres: from the stored
  // calibration when there is one, otherwise for a sensor at the middle of the bottom edge,
  // at floor level.
  _farRange() {
    const st = this.settings, W = st.wallWidth, H = st.wallHeight;
    let far = 0;
    for (const id of Object.keys(this.calibration.sensors)) {
      const f = this.calibration.sensors[id].fit, p = f.sensor;
      if (!p || !Number.isFinite(p.u) || !Number.isFinite(p.v)) continue;
      const x = p.u / calib.STAGE_W * W, y = p.v / calib.STAGE_H * H;
      for (const [cx, cy] of [[0, 0], [W, 0], [0, H], [W, H]]) far = Math.max(far, Math.hypot(cx - x, cy - y));
    }
    return far > 0 ? far : Math.hypot(W / 2, H + st.wallBottom);
  }

  // Can the thing held on the targets work at all? The sensor only sees what reaches its
  // beam, which passes planeOffset in front of the wall, and it needs two neighbouring beams
  // on it wherever a target is.
  //   problem 'cannot-reach'  a ball pressed on the wall ends short of the beam, or reaches
  //                           less than 1.5 cm into it: the hand behind it would be measured
  //           'too-thin'      a tube thinner than two beam spacings at the far corners
  _probeCheck() {
    const st = this.settings, probe = this._probe();
    const spacing = this._stepRad() * this._farRange();
    // Two beams always land on something two spacings wide; a little less still works.
    const min = Math.ceil(2 * spacing * 100 - 0.3 - 1e-6) / 100;
    const out = { type: probe.type, diameter: probe.diameter, planeOffset: st.planeOffset, ballDiameter: st.ballDiameter,
      minThickness: min, minLength: Math.ceil((st.planeOffset + 0.03) * 100 - 1e-6) / 100, problem: null };
    // A game ball that only just reaches the beam is no probe either way.
    out.ballReaches = st.ballDiameter >= st.planeOffset + 0.015 - 1e-9;
    if (probe.type === 'ball' && probe.diameter < st.planeOffset + 0.015 - 1e-9) out.problem = 'cannot-reach';
    else if (probe.type === 'tube' && probe.diameter < 2 * spacing - 0.003 - 1e-9) out.problem = 'too-thin';
    return out;
  }

  _probeText(p) {
    const c = (m) => r1(m * 100) + ' cm';
    if (p.problem === 'cannot-reach') {
      // With a size entered by hand it may well be a tube that is held, under the wrong name.
      const what = this.settings.probeDiameter === null ? 'A ' + c(p.diameter) + ' ball pressed on the wall does not reach'
        : '"What you hold on the targets" is set to the game ball, with a size of ' + c(p.diameter) + '. Pressed on the wall, that does not reach';
      return what + ' the sensor beam, which passes ' + c(p.planeOffset) +
        ' from the wall, so the set-up cannot be done with it. Hold a stiff tube or a bottle end-on on the targets instead: ' + c(p.minThickness) +
        ' thick or more and at least ' + c(p.minLength) + ' long. In Settings choose "A tube or bottle held end-on" and enter its thickness.';
    }
    if (p.problem === 'too-thin') {
      return 'A ' + c(p.diameter) + ' tube is too thin for the far targets: the sensor needs two of its beams on it, and out there they are ' +
        c(p.minThickness / 2) + ' apart. Use something ' + c(p.minThickness) + ' thick or more (a wider tube, a bottle, a roll of tape on its side) and enter its thickness in Settings.';
    }
    return '';
  }

  // The size of the wall browser's window as last reported, by the game or by the set-up page.
  _wallViewport() {
    const v = this.viewports, at = this.viewportAt;
    return at.calibrate > at.game ? v.calibrate || v.game : v.game || v.calibrate;
  }

  // Why a calibration cannot start, as the reply to the command, or null when it can. Asked
  // before anything is touched, so a refusal leaves a running session alone.
  _calRefusal(c) {
    if (!calib.targets(c.preset || 'reach', this.settings)) return { ok: false, error: 'unknown-preset' };
    if (![...this.sensors.values()].some((s) => this._online(s))) return { ok: false, error: 'no-sensor-data' };
    if (c.background === false && ![...this.sensors.values()].some((s) => s.bg && s.bg.ready && !s.mismatch)) return { ok: false, error: 'no-background' };
    // A probe that cannot work is refused here, with the way out, instead of a session that
    // can only ever say "not seen".
    const check = this._probeCheck();
    if (check.problem) return { ok: false, error: 'probe-' + check.problem, text: this._probeText(check), probe: check };
    // Targets shown in a window that the picture does not fill are not where they will be
    // in full screen: ask before calibrating like that.
    const vp = this._wallViewport(), bars = letterbox(vp);
    if (bars && !c.anyWindow) {
      return { ok: false, error: 'wall-not-full-screen', wall: { w: vp.w, h: vp.h },
        text: 'The wall browser is not full screen: its window is ' + sizeText(vp) + ', so the picture is shrunk to ' + bars.pictureW + ' x ' + bars.pictureH +
          ' with black bars. Press F11 on the wall, or start it with start.bat, then calibrate.' };
    }
    return null;
  }

  _calStart(c) {
    const refusal = this._calRefusal(c);
    if (refusal) return refusal;
    const preset = c.preset || 'reach';
    const list = calib.targets(preset, this.settings);
    const background = c.background !== false;
    const bars = letterbox(this._wallViewport());
    if (this.quiet.running) this._finishQuiet();
    this.capture = null;
    this.test.on = false;
    this.session = {
      id: ++this.calSeq, preset, phase: 'target', index: -1,
      targets: list.map((t) => ({ id: t.id, u: t.u, v: t.v, state: 'pending', captures: {} })),
      fits: {}, primary: null, hint: null, progress: 0, restarts: 0,
      returnToReview: false, firstCaptureAt: -1, lastNear: -1, capturedAt: -1,
      startedAt: this.clock, probe: this._probe(),
      ignore: [],                   // things lying in view that were once taken for the probe
      still: false, stillSeen: -1,  // the thing just captured has not moved since
      note: null, noteUntil: -1,    // a hint that stays for a while after its cause
      viewport: null, mixed: null,  // window size while the targets were shown
      // Started on purpose in a window the picture does not fill: the rings are closer
      // together on the wall by this factor.
      shrink: bars && c.anyWindow ? bars.kW : 1,
      minThickness: this._probeCheck().minThickness,
    };
    this._setMode('calibrate');
    const probe = this.session.probe;
    for (const s of this.sensors.values()) {
      s.dwell.reset();
      s.det.radius = probe.type === 'hand' ? 'auto' : probe.diameter / 2;
      s.view = this._newView();
    }
    this._nav('calibrate');
    if (background) {
      this.session.phase = this.settings.backgroundDelay > 0 ? 'clear' : 'background';
      this._startCapture(this.settings.backgroundDelay, (ok, results) => {
        if (!this.session) return;
        if (!ok) return this._calEnd('failed', tooFewScans(results));
        this._calNext();
      });
    } else {
      this._calNext();
    }
    this._calDirty = true;
    return { ok: true, id: this.session.id };
  }

  _newView() { return { progress: 0, hint: null, blob: null, thin: 0, small: 0, wide: 0, seen: null }; }

  // The push-out radius for the touch check: what the technician holds on the wall there.
  _verifyRadius() {
    const p = this._probe();
    return p.type === 'hand' ? 'auto' : p.type === 'tube' ? p.diameter / 2 : null;
  }

  _calEnd(result, reason, extra) {
    this.session = null;
    this.capture = null;
    this.lastCal = Object.assign({ result, reason: reason || null, at: new Date().toISOString() }, extra);
    this._setMode(result === 'accepted' ? 'verify' : this._restMode());
    if (this.mode === 'verify') for (const s of this.sensors.values()) s.det.radius = this._verifyRadius();
    this._calDirty = true;
  }

  // Move to the next target that still needs a point, or to the review.
  _calNext() {
    const ses = this.session;
    ses.firstCaptureAt = -1; ses.progress = 0; ses.hint = null; ses.restarts = 0;
    ses.note = null; ses.still = false;
    for (const s of this.sensors.values()) { s.dwell.reset(); s.view = this._newView(); }
    let next = -1;
    if (!ses.returnToReview) {
      for (let i = 0; i < ses.targets.length; i++) if (ses.targets[i].state === 'pending') { next = i; break; }
    }
    if (next < 0) { ses.phase = 'review'; ses.index = -1; ses.returnToReview = false; }
    else { ses.phase = 'target'; ses.index = next; ses.targetAt = this.clock; }
    this._calFit();
    this._calDirty = true;
  }

  // Back to a target: forget its point and wait for the probe again. What was captured there
  // is ignored for as long as it stays, so a thing that is lying in view is not taken again.
  _calRetake(i, note) {
    const ses = this.session, t = ses.targets[i], now = this.clock;
    for (const id of Object.keys(t.captures)) ses.ignore.push({ sensor: id, x: t.captures[id].x, y: t.captures[id].y, seenAt: now });
    t.state = 'pending'; t.captures = {};
    ses.phase = 'target'; ses.index = i; ses.targetAt = now; ses.firstCaptureAt = -1; ses.progress = 0; ses.hint = null; ses.restarts = 0;
    ses.still = false;
    if (note) { ses.note = note; ses.noteUntil = now + 20; }
    for (const s of this.sensors.values()) { s.dwell.reset(); s.view = this._newView(); }
    this._calFit();
    this._calDirty = true;
  }

  _calFit() {
    const ses = this.session;
    ses.fits = {};
    let most = 0;
    ses.primary = null;
    // The window the targets were shown in: the first capture's, and whether a later capture
    // was made in a window of another size (full screen switched on or off in between).
    ses.viewport = null; ses.mixed = null;
    for (const t of ses.targets) {
      if (!Object.keys(t.captures).length || !t.viewport) continue;
      if (!ses.viewport) ses.viewport = t.viewport;
      else if (sizeDiffers(ses.viewport, t.viewport)) ses.mixed = t.viewport;
    }
    for (const s of this.sensors.values()) {
      const pts = [];
      for (const t of ses.targets) {
        const c = t.captures[s.id];
        if (c) pts.push({ id: t.id, x: c.x, y: c.y, u: t.u, v: t.v });
      }
      if (pts.length > most) { most = pts.length; ses.primary = s.id; }
      if (pts.length >= 2) {
        // A held probe that leans differently on the two rows looks exactly like a stretched
        // picture, so the fit keeps square pixels unless the setting asks otherwise.
        ses.fits[s.id] = this._remarks(calib.solve(pts, { wallWidth: this.settings.wallWidth, wallHeight: this.settings.wallHeight,
          probe: ses.probe.type === 'hand' ? 'hand' : 'ball', allowAffine: this.settings.stretchFit === true }), ses);
      }
    }
    // Residuals onto the targets, from the sensor with the most points.
    const fit = ses.primary && ses.fits[ses.primary];
    for (const t of ses.targets) {
      const p = fit && fit.ok ? fit.points.find((q) => q.id === t.id) : null;
      t.residualCm = p ? p.residualCm : null;
      t.flagged = p ? p.flagged : false;
    }
  }

  // What only the bridge knows about a fit: the window the targets were shown in, and the
  // sensor's place as taped by the technician.
  _remarks(fit, ses) {
    if (!fit || !fit.ok) return fit;
    const st = this.settings;
    const set = (id, level, text) => {
      const c = fit.checks.find((k) => k.id === id);
      if (c) { c.level = level; c.text = text; } else fit.checks.push({ id, level, text });
    };
    // A picture that did not fill the window measures narrower by exactly that much.
    const vp = ses.viewport || this.viewports.calibrate, bars = letterbox(vp);
    const width = fit.checks.find((k) => k.id === 'width');
    if (bars && width && width.level !== 'green' && Math.abs(fit.widthM / st.wallWidth - bars.kW) < 0.03 && bars.kW < 0.985) {
      set('width', 'red', 'Measured wall width ' + fit.widthM.toFixed(2) + ' m (setting: ' + Number(st.wallWidth).toFixed(2) + ' m): the wall browser was not full screen. Its window was ' +
        sizeText(vp) + ', so the picture was shrunk to ' + bars.pictureW + ' x ' + bars.pictureH + ' with black bars. Do not change the width setting: press F11 on the wall or start it with start.bat, then calibrate again.');
    }
    if (ses.mixed) {
      set('window', 'red', 'The wall picture changed size during the set-up (' + sizeText(ses.viewport) + ', then ' + sizeText(ses.mixed) +
        '), so the targets were not all shown at the same place. Start the set-up again and leave the wall browser as it is until it is saved.');
    }
    // Every target off by the same amount (a tube that droops the same way each time, a wrong
    // size entry) fits together perfectly. Only the sensor's place gives it away.
    const p = fit.sensor, cm = (m) => Math.round(Math.abs(m) * 100) + ' cm';
    if (p && p.plausible && p.side === 'bottom') {
      const parts = [];
      if (st.sensorBelow !== null && Math.abs(p.belowBottomM - st.sensorBelow) > 0.03) {
        parts.push('the calibration puts the sensor ' + p.belowBottomM.toFixed(2) + ' m below the bottom edge, the tape measure says ' + st.sensorBelow.toFixed(2) +
          ' m: hits will land about ' + cm(p.belowBottomM - st.sensorBelow) + ' too ' + (p.belowBottomM < st.sensorBelow ? 'high' : 'low'));
      }
      if (st.sensorFromLeft !== null && Math.abs(p.fromLeftM - st.sensorFromLeft) > 0.03) {
        parts.push('it puts the sensor ' + p.fromLeftM.toFixed(2) + ' m from the left edge, the tape measure says ' + st.sensorFromLeft.toFixed(2) +
          ' m: hits will land about ' + cm(p.fromLeftM - st.sensorFromLeft) + ' too far ' + (p.fromLeftM < st.sensorFromLeft ? 'right' : 'left'));
      }
      if (parts.length) {
        const text = parts.join('; ');
        set('sensor', 'amber', text[0].toUpperCase() + text.slice(1) + '. The probe was held off square the same way on every target, or "Size of what you hold on the targets" is wrong.');
      }
    }
    fit.level = fit.checks.some((k) => k.level === 'red') ? 'red' : fit.checks.some((k) => k.level === 'amber') ? 'amber' : 'green';
    return fit;
  }

  // A blob the size of the probe? Wide things (arms, bodies) and specks are not. Returns
  // null when it is, otherwise why not:
  //   'wide'   wider than the probe and a hand's width
  //   'small'  seen well enough, but clearly narrower than the size entered for the probe
  //   'thin'   too thin for the sensor at this distance: two beams do not fit on it
  _probeWhy(c, stepRad) {
    const probe = this.session.probe;
    const d = probe.type === 'hand' ? 0.12 : probe.diameter;
    const need = Math.max(2, Math.min(8, Math.floor(0.5 * d / (stepRad * c.range))));
    // At least 4 cm across, or six tenths of a probe that is thinner than that would allow.
    const floor = Math.min(0.04, 0.6 * d);
    if (c.width > d + 0.10) return 'wide';
    if (c.core >= need && c.width >= floor - 1e-9) return null;
    return need > 2 && c.core >= 2 && c.width >= 0.02 ? 'small' : 'thin';
  }

  _probeSized(c, stepRad) { return this._probeWhy(c, stepRad) === null; }

  _calScan(s, scan, now) {
    const ses = this.session;
    if (!s.bg || !s.bg.ready || s.mismatch) return null;
    if (ses.phase !== 'target' && ses.phase !== 'lift') return null;
    const result = s.det.process(scan);
    const stepRad = scan.step / 100 * DEG;
    const target = ses.targets[ses.index];
    // Things that were taken for the probe once and turned out to be lying there are left
    // out for as long as they stay.
    let clusters = result.clusters;
    if (ses.ignore.length) {
      const mine = ses.ignore.filter((g) => g.sensor === s.id);
      if (mine.length) {
        clusters = clusters.filter((c) => {
          let hit = false;
          for (const g of mine) if (Math.hypot(c.x - g.x, c.y - g.y) < 0.15) { g.seenAt = now; hit = true; }
          return !hit;
        });
        ses.ignore = ses.ignore.filter((g) => g.sensor !== s.id || now - g.seenAt < 1.5);
      }
    }
    if (ses.phase === 'lift') {
      // Wait until the probe (or the hand that held it) has left the last target.
      const c = target && target.captures[s.id];
      if (c) {
        if (clusters.some((k) => Math.hypot(k.x - c.x, k.y - c.y) < 0.5)) ses.lastNear = now;
        // Still exactly where it was captured? A probe that is taken away is not.
        if (clusters.some((k) => Math.hypot(k.x - c.x, k.y - c.y) < 0.08)) ses.stillSeen = now;
        else if (now - ses.stillSeen > 0.3) ses.still = false;
      }
      return result;
    }
    s.dwell.update(clusters.filter((c) => this._probeSized(c, stepRad)), scan.stamp, stepRad);
    if (target.captures[s.id]) return result;

    // Which of the blobs can be the probe on this target?
    const mine = [];
    for (const t of ses.targets) if (t.captures[s.id]) mine.push({ t, c: t.captures[s.id] });
    let tracks = s.dwell.tracks.filter((tr) => scan.stamp - tr.since >= 0.3 && tr.missed <= 1);
    const fit = ses.fits[s.id];
    let here = () => true;           // is a blob where the probe on this target would be?
    let why = null;                  // why nothing can be taken, when it is not "nothing is there"
    if (mine.length === 0) {
      // The first target: anything probe-sized, except what lies level with the sensor.
      const up = tracks.filter((tr) => tr.my >= FLOOR_BAND);
      if (!up.length && tracks.length) why = 'floor-object';
      tracks = up;
      here = (c) => c.y >= FLOOR_BAND;
    } else if (mine.length === 1) {
      // One point so far: the probe must be the right distance from it. That distance comes
      // from the wall width setting.
      const pxPerM = calib.STAGE_W / this.settings.wallWidth;
      const want = Math.hypot(target.u - mine[0].t.u, target.v - mine[0].t.v) / pxPerM * ses.shrink;
      const dist = (p) => Math.hypot(p.x - mine[0].c.x, p.y - mine[0].c.y);
      const inGate = (d) => Math.abs(d - want) <= 0.06 * want + 0.15;
      // Still no fit, so still nothing level with the sensor: a ball on the carpet under the
      // second target is the right distance from the first.
      tracks = tracks.filter((tr) => tr.my >= FLOOR_BAND);
      const near = tracks.filter((tr) => inGate(dist({ x: tr.mx, y: tr.my })));
      // One steady probe-sized blob, but at another distance: either the setting is wrong,
      // the first point was taken from something else, or the picture does not fill the
      // window. It is never taken (a probe resting on the wall on the way, or a ball on the
      // carpet, would spoil the fit); the hint says what to check.
      const others = tracks.filter((tr) => dist({ x: tr.mx, y: tr.my }) >= 0.5);
      if (!near.length && others.length === 1) {
        const bars = letterbox(this.viewports.calibrate || this.viewports.game);
        const ratio = dist({ x: others[0].mx, y: others[0].my }) / want;
        why = ses.shrink === 1 && bars && bars.kW < 0.985 && Math.abs(ratio - bars.kW) < 0.05 ? 'not-full-screen' : 'wall-width';
      }
      tracks = near;
      here = (c) => c.y >= FLOOR_BAND && inGate(dist(c));
    } else if (mine.length >= 2 && fit && fit.ok) {
      // A provisional fit says where the target is in the sensor's frame.
      const maps = fit.mirrorDecided === 'undecided' ? [fit.alternatives.plain, fit.alternatives.mirrored] : [fit.matrix];
      const gate = mine.length >= 4 ? 0.30 : 0.35;
      const spots = maps.map((m) => { const inv = calib.invert(m); return inv ? calib.apply(inv, target.u, target.v) : null; }).filter(Boolean);
      const at = (p) => spots.some((q) => Math.hypot(p.x - q.u, p.y - q.v) <= gate);
      tracks = tracks.filter((tr) => at({ x: tr.mx, y: tr.my }));
      here = at;
      // Something wide between the sensor and the ring (a leg, with a sensor at floor level)?
      if (!tracks.length && spots.length === 1) {
        const q = spots[0], range = Math.hypot(q.u, q.v);
        const az = ((Math.atan2(q.u, q.v) / DEG + 180) % 360) * 100;
        if (clusters.some((c) => c.range < range - 0.25 && c.extent >= 0.05 && az >= c.az0 - 100 && az <= c.az1 + 100)) why = 'blocked';
      }
    }
    const view = s.view;
    view.blob = null;
    // What sits where the probe should be, and is it the probe's size? Counted over the last
    // second or so, because a thing at the limit is taken in one sweep and not in the next.
    let thin = null, small = null, wide = null;
    for (const c of clusters) {
      if (!here(c)) continue;
      const w = this._probeWhy(c, stepRad);
      if (w === 'thin' && (!thin || c.width > thin.width)) thin = c;
      else if (w === 'small' && (!small || c.width > small.width)) small = c;
      else if (w === 'wide' && (!wide || c.width < wide.width)) wide = c;
    }
    view.thin = view.thin * 0.93 + (thin ? 1 : 0);
    view.small = view.small * 0.93 + (small ? 1 : 0);
    view.wide = view.wide * 0.93 + (wide && !thin && !small ? 1 : 0);
    const odd = small || thin || wide;
    // needCm: the thickness that works at every target of this wall, not only at this one.
    if (odd) view.seen = { widthCm: r1(odd.width * 100), rangeM: r3(odd.range), needCm: r1(ses.minThickness * 100) };
    // Two blobs that could both be the probe: take neither and say so. Guessing here would
    // put a wrong point into the fit.
    if (tracks.length !== 1) {
      view.progress = 0;
      const waited = now - ses.targetAt;
      view.hint = tracks.length > 1 ? 'two-objects'
        : waited > 3 && view.small > 6 ? 'size-smaller'
          : waited > 3 && view.thin > 6 ? 'too-thin'
            : waited > 3 && view.wide > 6 ? 'too-wide'
              // Nothing usable for a while: the probe may not reach into the scan plane at all.
              : waited > 6 ? (why || 'not-seen') : null;
      return result;
    }
    const tr = tracks[0];
    const held = scan.stamp - tr.since - 0.3;
    const share = seenShare(tr);
    view.hint = tr.restarts >= 3 ? 'brace-the-probe' : null;
    view.progress = Math.max(0, Math.min(1, held / this.settings.dwellTime));
    if (fit && fit.ok && fit.mirrorDecided !== 'undecided') {
      const q = calib.apply(fit.matrix, tr.mx, tr.my);
      view.blob = { x: r3(q.u / calib.STAGE_W), y: r3(q.v / calib.STAGE_H) };
    }
    ses.restarts = Math.max(ses.restarts, tr.restarts);
    if (view.progress >= 1 && share >= 0.8) {
      target.captures[s.id] = { x: tr.mx, y: tr.my, spreadCm: r1(tr.spread * 100), scans: tr.xs.length, rangeM: r3(tr.range), widthM: r3(tr.width) };
      target.viewport = this.viewports.calibrate || null;
      if (ses.firstCaptureAt < 0) ses.firstCaptureAt = now;
      this.lastActivity = now;
    } else if (view.progress >= 1) {
      // Held long enough, but the sensor saw it in too few of its sweeps.
      view.hint = 'seen-on-and-off';
    }
    return result;
  }

  _calTick(now) {
    const ses = this.session;
    if (ses.phase === 'clear' && this.capture && this.capture.phase === 'capture') ses.phase = 'background';
    if (ses.phase === 'target') {
      const target = ses.targets[ses.index];
      const active = [...this.sensors.values()].filter((s) => this._online(s) && s.bg && s.bg.ready && !s.mismatch);
      let progress = 0, hint = active.length ? null : 'no-data';
      for (const s of active) { progress = Math.max(progress, target.captures[s.id] ? 1 : s.view.progress); hint = hint || s.view.hint; }
      if (ses.note && now > ses.noteUntil) ses.note = null;
      // What happened a moment ago (a thing lying there was taken for the probe) stays on
      // show until the probe is being held or the sensor has something more exact to say.
      if (ses.note && progress === 0 && (!hint || hint === 'not-seen')) hint = ses.note;
      ses.progress = progress; ses.hint = hint;
      // Done when every sensor has the point; a sensor that cannot see it is not waited
      // for longer than a second and a half.
      if (ses.firstCaptureAt >= 0 && (active.every((s) => target.captures[s.id]) || now - ses.firstCaptureAt > 1.5)) {
        target.state = 'done';
        ses.phase = 'lift'; ses.capturedAt = now; ses.lastNear = now; ses.progress = 1; ses.hint = null;
        ses.still = true; ses.stillSeen = now;
        this._calFit();
        this._calDirty = true;
      }
    } else if (ses.phase === 'lift') {
      if (now - ses.lastNear >= 0.5) this._calNext();
      else if (ses.still && now - ses.capturedAt > LYING_AFTER) {
        // Nobody holds a probe that still for that long after "take it off": it is something
        // lying in the sensor's view (a ball on the carpet, a foot). Drop the point, ignore
        // the thing, and ask for the same target again.
        this._calRetake(ses.index, 'lying-object');
      } else if (now - ses.capturedAt > 3) ses.hint = 'remove-probe';
    }
  }

  // The sensor's network port could not be opened because another program has it.
  _portTaken() {
    return this.source.type === 'udp' && this.sourceState.state === 'error' && this.sourceState.code === 'EADDRINUSE';
  }

  // Why the sensor input does not work, as a sentence that names the cause.
  _sourceText() {
    const e = this.sourceState, src = this.source;
    if (src.type !== 'udp') return 'Sensor input: ' + e.error;
    const again = ' The server tries again every 3 seconds and carries on by itself.';
    if (e.code === 'EADDRINUSE') {
      return 'Another program on this PC is using the sensor\'s network port (UDP ' + src.port + '), so the game server cannot hear the sensor. ' +
        'Close PavoView and any Python sensor tool. If the game server was started twice, close the extra server window.' + again;
    }
    if (e.code === 'EADDRNOTAVAIL') {
      return 'The address ' + src.address + ', given after --lidar, does not belong to this PC: give the PC\'s sensor network port that address, or start the server with --lidar alone.' + again;
    }
    return 'The sensor\'s network port (UDP ' + src.port + ') could not be opened: ' + e.error + '.' + again;
  }

  // What the wall and the phone show during calibration (topic lidar.cal).
  calState() {
    const ses = this.session;
    const cap = this.capture;
    if (!ses) {
      // A background capture on its own also needs the wall to say "step away".
      const capture = cap ? { phase: cap.phase, countdown: r1(Math.max(0, (cap.phase === 'delay' ? cap.delay : cap.seconds) - (this.clock - cap.at))) } : null;
      // How the last empty-wall measurement on its own went, so the wall can say so.
      const lb = this.lastBackground;
      return { active: false, last: this.lastCal, capture, background: lb ? { at: lb.at, ok: lb.ok } : null };
    }
    let countdown = null;
    if (cap) countdown = r1(Math.max(0, (cap.phase === 'delay' ? cap.delay : cap.seconds) - (this.clock - cap.at)));
    const fit = ses.primary ? ses.fits[ses.primary] : null;
    const primary = ses.primary ? this.sensors.get(ses.primary) : null;
    const done = ses.targets.filter((t) => t.state === 'done').length;
    const out = {
      active: true,
      id: ses.id,
      preset: ses.preset,
      phase: ses.phase,
      countdown,
      index: ses.index,
      progress: Math.round(ses.progress * 100) / 100,
      hint: ses.hint,
      restarts: ses.restarts,
      blob: ses.phase === 'target' && primary ? primary.view.blob : null,
      // With the hints too-thin, size-smaller and too-wide: what the sensor measured there.
      seen: ses.phase === 'target' ? this._seenNow() : null,
      probe: ses.probe,
      done,
      targets: ses.targets.map((t, i) => ({
        index: i, u: t.u, v: t.v, x: r3(t.u / calib.STAGE_W), y: r3(t.v / calib.STAGE_H),
        state: i === ses.index && (ses.phase === 'target') ? 'current' : t.state,
        residualCm: t.residualCm === undefined ? null : t.residualCm,
        flagged: !!t.flagged,
        sensors: Object.keys(t.captures),
      })),
      fit: fit ? this._fitSummary(fit) : null,
      canAccept: ses.phase === 'review' && !!(fit && fit.ok),
      needForce: !!(fit && fit.ok && fit.level === 'red'),
    };
    if (Object.keys(ses.fits).length > 1) {
      out.fits = {};
      for (const id of Object.keys(ses.fits)) out.fits[id] = this._fitSummary(ses.fits[id]);
    }
    return out;
  }

  // The odd-sized thing the sensors see where the probe should be (see _calScan).
  _seenNow() {
    for (const s of this.sensors.values()) if (s.view && s.view.seen && s.view.hint && /^(too-thin|size-smaller|too-wide)$/.test(s.view.hint)) return s.view.seen;
    return null;
  }

  _fitSummary(fit) {
    if (!fit || !fit.ok) return { ok: false, error: fit ? fit.error : 'no-fit' };
    return {
      ok: true, n: fit.n, model: fit.model, reason: fit.reason, mirror: fit.mirror, mirrorDecided: fit.mirrorDecided,
      rmsCm: fit.rmsCm, looRmsCm: fit.looRmsCm, worstCm: fit.worstCm, widthM: fit.widthM, heightM: fit.heightM,
      scale: r3(fit.scale), rotationDeg: fit.rotationDeg, stretch: fit.stretch, sensor: fit.sensor,
      outliers: fit.outliers, level: fit.level, checks: fit.checks, compare: fit.compare,
      points: fit.points.map((p) => ({ id: p.id, residualCm: p.residualCm, duCm: p.duCm, dvCm: p.dvCm, looCm: p.looCm, flagged: p.flagged })),
    };
  }

  _calAccept(c) {
    const ses = this.session;
    if (!ses) return { ok: false, error: 'no-session' };
    if (ses.phase !== 'review') return { ok: false, error: 'not-in-review' };
    const fit = ses.primary && ses.fits[ses.primary];
    if (!fit || !fit.ok) return { ok: false, error: 'no-fit' };
    if (fit.level === 'red' && !c.force) return { ok: false, error: 'needs-force', checks: fit.checks.filter((k) => k.level === 'red') };
    const saved = [];
    for (const id of Object.keys(ses.fits)) {
      const f = ses.fits[id];
      if (!f.ok || (id !== ses.primary && f.level === 'red')) continue;
      this.calibration.sensors[id] = {
        fit: f, preset: ses.preset, probe: ses.probe, acceptedAt: new Date().toISOString(),
        // The window size while the targets were on the wall, not the size at this moment:
        // full screen may have been switched since.
        forced: f.level === 'red', viewport: ses.viewport || this.viewports.calibrate,
      };
      const s = this.sensors.get(id);
      if (s) s.det.setTransform(f);
      saved.push(id);
    }
    this.calibration.version = 1;
    this.calibration.savedAt = new Date().toISOString();
    this.calibration.stage = { w: calib.STAGE_W, h: calib.STAGE_H };
    const written = this._save('calibration', this.calibration);
    this._calEnd('accepted', null, { sensors: saved, fit: this._fitSummary(fit) });
    return this._saved({ ok: true, sensors: saved, mode: this.mode }, written);
  }

  // ------------------------------------------------------------------------------------
  // Quiet check, throw test, recording

  _testPct() {
    const t = this.test;
    t.pct = t.thrown > 0 ? Math.round(t.hits / t.thrown * 1000) / 10 : null;
  }

  _finishQuiet() {
    const q = this.quiet;
    if (!q.running) return;
    q.running = false;
    let short = 0, long = 0, disturbed = 0;
    for (const s of this.sensors.values()) {
      short = Math.max(short, s.det.maxShort); long = Math.max(long, s.det.maxLong);
      disturbed += s.det.disturbed - (s._disturbedAtQuiet || 0);
    }
    q.result = {
      seconds: r1(Math.min(q.seconds, this.clock - q.startedAt)), hits: q.hits, pass: q.hits === 0,
      // How far steady background directions strayed from what was learned. Compare the
      // "nearer" figure with the margin: it should stay well below it.
      worstNearerCm: r1(short * 100), worstFartherCm: r1(long * 100), marginCm: r1(this.settings.margin * 100),
      disturbedScans: disturbed, singleBeamSightings: this.merger.counters.weak - q.weakAtStart,
      finishedAt: new Date().toISOString(),
    };
    q.remaining = 0;
    this._setMode(q.prevMode === 'quiet' ? this._restMode() : q.prevMode);
  }

  // A reply to a command that wrote a file: says so when the file could not be written, so
  // the page can tell the technician at the button instead of in a remark elsewhere.
  _saved(reply, written) {
    if (!written) { reply.saved = false; reply.saveError = this.lastError; }
    return reply;
  }

  _stopRecording() {
    for (const s of this.sensors.values()) if (s.rec) { s.rec.close(); s.rec = null; }
    this.recording.on = false;
    this.recording.remaining = 0;
  }

  // ------------------------------------------------------------------------------------
  // Commands (POST /api/lidar/cmd)

  command(c) {
    if (!c || typeof c.cmd !== 'string') return { ok: false, error: 'bad-command' };
    if (c.cmd !== 'viewport') this.lastActivity = this.clock;
    this._statusAt = -1;
    const anyReady = () => [...this.sensors.values()].some((s) => this._ready(s));
    switch (c.cmd) {
      case 'background': {
        if (this.session) return { ok: false, error: 'calibration-running' };
        if (![...this.sensors.values()].some((s) => this._online(s))) return { ok: false, error: 'no-sensor-data' };
        if (this.quiet.running) this._finishQuiet();
        const delay = typeof c.delay === 'number' ? Math.max(0, Math.min(30, c.delay)) : this.settings.backgroundDelay;
        this._startCapture(delay, null);
        this._nav('calibrate');
        return { ok: true, delay, seconds: this.settings.backgroundSeconds };
      }
      case 'calibrate': {
        const refusal = this._calRefusal(c);
        if (refusal) return refusal;
        if (this.session) this._calEnd('cancelled', 'restarted');
        return this._calStart(c);
      }
      case 'skip': {
        const ses = this.session;
        if (!ses || (ses.phase !== 'target' && ses.phase !== 'lift')) return { ok: false, error: 'no-target' };
        const t = ses.targets[ses.index];
        if (t.state !== 'done') { t.state = 'skipped'; t.captures = {}; }
        this._calNext();
        return { ok: true };
      }
      case 'redo': {
        const ses = this.session;
        if (!ses || !['target', 'lift', 'review'].includes(ses.phase)) return { ok: false, error: 'no-session' };
        const i = c.index === undefined ? ses.index : c.index;
        if (!Number.isInteger(i) || i < 0 || i >= ses.targets.length) return { ok: false, error: 'bad-index' };
        if (ses.phase === 'review') ses.returnToReview = true;
        // Whatever gave the old point is not taken again while it stays where it is: after a
        // redo the probe has to come off the wall for a moment, and a thing lying there is out.
        this._calRetake(i, null);
        return { ok: true, index: i };
      }
      case 'finish': {
        const ses = this.session;
        if (!ses || (ses.phase !== 'target' && ses.phase !== 'lift')) return { ok: false, error: 'no-target' };
        ses.returnToReview = true;
        this._calNext();
        return { ok: true };
      }
      case 'cancel':
        if (this.session) { this._calEnd('cancelled'); return { ok: true }; }
        if (this.capture) { this.capture = null; for (const s of this.sensors.values()) s.cap = null; return { ok: true }; }
        return { ok: false, error: 'nothing-to-cancel' };
      case 'accept':
        return this._calAccept(c);
      case 'verify':
        if (this.session) return { ok: false, error: 'calibration-running' };
        if (c.on === false) { if (this.mode === 'verify') this._setMode(this._restMode()); return { ok: true, mode: this.mode }; }
        if (!anyReady()) return { ok: false, error: 'not-calibrated' };
        if (this.quiet.running) this._finishQuiet();
        this.test.on = false;
        this._setMode('verify');
        for (const s of this.sensors.values()) s.det.radius = this._verifyRadius();
        this._nav('calibrate');
        return { ok: true, mode: this.mode };
      case 'test':
        if (this.session) return { ok: false, error: 'calibration-running' };
        if (typeof c.thrown === 'number' && c.thrown >= 0) { this.test.thrown = Math.round(c.thrown); this._testPct(); }
        if (c.on === true) {
          if (!anyReady()) return { ok: false, error: 'not-calibrated' };
          if (this.quiet.running) this._finishQuiet();
          this.test = { on: true, hits: 0, thrown: null, pct: null };
          this._setMode('test');
          this._nav('calibrate');
        } else if (c.on === false) {
          this.test.on = false;
          if (this.mode === 'test') this._setMode(this._restMode());
        } else if (c.reset) {
          this.test.hits = 0; this.test.thrown = null; this.test.pct = null;
        }
        return { ok: true, mode: this.mode, test: this.test };
      case 'quiet': {
        if (c.stop) { this._finishQuiet(); return { ok: true, quiet: this.quiet }; }
        if (this.session) return { ok: false, error: 'calibration-running' };
        if (!anyReady()) return { ok: false, error: 'not-calibrated' };
        if (this.quiet.running) this._finishQuiet();
        const seconds = Math.max(5, Math.min(7200, Number(c.seconds) || 60));
        this.test.on = false;
        const prev = this.mode === 'test' || this.mode === 'verify' ? this._restMode() : this.mode;
        this.quiet = { running: true, seconds, remaining: seconds, hits: 0, result: null, startedAt: this.clock, prevMode: prev, weakAtStart: this.merger.counters.weak };
        for (const s of this.sensors.values()) { s.det.resetDeviation(); s._disturbedAtQuiet = s.det.disturbed; }
        this._setMode('quiet');
        return { ok: true, seconds };
      }
      case 'record': {
        if (c.stop) { this._stopRecording(); return { ok: true, files: this.recording.files.map((f) => path.basename(f)) }; }
        if (this.recording.on) this._stopRecording();
        const seconds = Math.max(1, Math.min(3600, Number(c.seconds) || 30));
        // The PC's own date and time, so the name matches what the technician noted.
        const d = new Date(), two = (v) => String(v).padStart(2, '0');
        const stamp = d.getFullYear() + two(d.getMonth() + 1) + two(d.getDate()) + '-' + two(d.getHours()) + two(d.getMinutes()) + two(d.getSeconds());
        const files = [];
        for (const s of this.sensors.values()) {
          if (!this._online(s)) continue;
          const file = path.join(this.files.recordings, stamp + '-' + s.id.replace(/[^A-Za-z0-9]+/g, '_') + '.pavo');
          try { s.rec = new pavo.Recorder(file); files.push(file); } catch (e) { this.lastError = 'Could not record to ' + file + ': ' + e.message; }
        }
        if (!files.length) return { ok: false, error: 'no-sensor-data' };
        this.recording = { on: true, files, remaining: seconds, until: this.clock + seconds, packets: 0 };
        return { ok: true, seconds, files: files.map((f) => path.basename(f)), folder: this.files.recordings };
      }
      case 'settings': {
        const rejected = [];
        if (c.reset) this.settings = defaults();
        if (c.set && typeof c.set === 'object') {
          for (const key of Object.keys(c.set)) {
            const r = checkSetting(key, c.set[key]);
            if (r.ok) this.settings[key] = r.value; else rejected.push(key);
          }
        }
        const written = this._saveSettings();
        this.merger.configure(this.settings);
        for (const s of this.sensors.values()) { s.det.configure(this.settings); if (this.mode === 'verify') s.det.radius = this._verifyRadius(); }
        return this._saved({ ok: true, settings: this.settings, rejected }, written);
      }
      case 'game':
        if (this.session) this._calEnd('cancelled', 'left for the game');
        if (this.quiet.running) this._finishQuiet();
        this.capture = null;
        this.test.on = false;
        this._setMode(this._restMode());
        this._nav('game');
        return { ok: true, mode: this.mode };
      case 'nav':
        if (c.to !== 'calibrate' && c.to !== 'game') return { ok: false, error: 'bad-page' };
        this._nav(c.to);
        return { ok: true };
      case 'viewport': {
        if (c.page !== 'game' && c.page !== 'calibrate') return { ok: false, error: 'bad-page' };
        const w = Number(c.w), h = Number(c.h);
        if (!(w > 0 && h > 0)) return { ok: false, error: 'bad-size' };
        this.viewports[c.page] = { w: Math.round(w), h: Math.round(h), dpr: Number(c.dpr) || 1 };
        this.viewportAt[c.page] = this.clock;
        // The game page also says whether it is on show or in a background tab.
        if (c.page === 'game' && typeof c.visible === 'boolean') this.wallVisible = c.visible;
        return { ok: true };
      }
      case 'adopt': {
        // Move a stored calibration to another sensor address (the unit got a new address,
        // or a recording of it is being replayed).
        const from = typeof c.from === 'string' ? this._cal(c.from) : null;
        if (!from || typeof c.to !== 'string' || !c.to || c.to === '__proto__') return { ok: false, error: 'bad-sensor' };
        this.calibration.sensors[c.to] = from;
        delete this.calibration.sensors[c.from];
        this._save('calibration', this.calibration);
        const s = this.sensors.get(c.to);
        if (s) s.det.setTransform(from.fit);
        const old = this.sensors.get(c.from);
        if (old) old.det.setTransform(null);
        if (this.mode === 'idle') this._setMode(this._restMode());
        return { ok: true };
      }
      case 'forget': {
        if (typeof c.sensor !== 'string' || !this._cal(c.sensor)) return { ok: false, error: 'bad-sensor' };
        delete this.calibration.sensors[c.sensor];
        this._save('calibration', this.calibration);
        const s = this.sensors.get(c.sensor);
        if (s) s.det.setTransform(null);
        if (!this.session && this.mode !== 'idle' && !Object.keys(this.calibration.sensors).length) this._setMode('idle');
        return { ok: true };
      }
      default:
        return { ok: false, error: 'unknown-command' };
    }
  }

  // ------------------------------------------------------------------------------------
  // Status (topic lidar) and the full snapshot (GET /api/lidar/state)

  status() {
    const now = this.clock;
    const sensors = [];
    const warnings = [];
    const warn = (code, text, sensor) => warnings.push(sensor ? { code, text, sensor } : { code, text });
    for (const s of this.sensors.values()) {
      const online = this._online(s);
      const cal = this._cal(s.id);
      const bg = s.bg && s.bg.ready ? s.bg : null;
      const codes = [];
      const w = (code, text) => { codes.push(code); warn(code, text, s.id); };
      if (!online) w('no-data', 'No packets from this sensor.');
      else {
        if (s.sps > 0 && s.sps < 28) w('slow-scan', 'Scan rate is ' + s.sps.toFixed(1) + ' Hz. Set the motor to 30 Hz in PavoView: slower scans miss more balls.');
        if (s.completeShare < 0.95) w('packet-loss', 'Packets are being lost (' + Math.round((1 - s.completeShare) * 100) + '% of scans incomplete).');
        if (!s.asm.trusted) w('clock', 'Packets arrive late; the sensor clock is not being used.');
      }
      if (!bg) w('no-background', 'No background yet: capture one with the wall area empty.');
      else if (s.mismatch) w('background-mismatch', 'The sensor resolution changed since the background was captured: capture it again.');
      else if (s.det.stale) w('background-stale', 'The empty scene no longer matches the background: capture it again.');
      if (!cal) w('not-calibrated', 'This sensor is not calibrated.');
      // Something that stood close to the sensor while the empty wall was measured is part
      // of the background now, and the wall behind it is not watched.
      const shaded = cal && bg && !s.mismatch ? this._shaded(s, cal, bg) : 0;
      if (shaded >= 0.02) {
        w('background-hides', 'When the empty wall was measured, something stood in the sensor\'s view and hid about ' + Math.round(shaded * 100) +
          '% of the picture; balls landing behind it are not seen. Clear the floor at the foot of the wall (balls, feet, cables), then measure the empty wall again (step 1).');
      }
      sensors.push({
        id: s.id, online, ageS: r1(now - s.lastPacket),
        packetsPerS: Math.round(s.pps), scansPerS: r1(s.sps), pointsPerScan: Math.round(s.points),
        beams: s.beams, stepDeg: s.step / 100, completeShare: Math.round(s.completeShare * 100) / 100,
        lostPackets: s.asm.gaps, clockTrusted: s.asm.trusted,
        background: bg ? { ready: true, scans: bg.scans, capturedAt: bg.capturedAt, absorbed: bg.patches.length, matches: !s.mismatch, stale: s.det.stale } : { ready: false },
        calibrated: !!cal,
        fit: cal ? { model: cal.fit.model, mirror: cal.fit.mirror, rmsCm: cal.fit.rmsCm, widthM: cal.fit.widthM, level: cal.fit.level, points: cal.fit.n, acceptedAt: cal.acceptedAt } : null,
        disturbedScans: s.det.disturbed,
        recording: !!s.rec,
        warnings: codes,
      });
    }
    for (const id of Object.keys(this.calibration.sensors)) {
      if (!this.sensors.has(id)) warn('sensor-missing', 'The calibrated sensor ' + id + ' has not sent anything since the server started.', id);
    }
    if (this.stray > 200 && !this.sensors.size) warn('unknown-packets', 'Data is arriving on the sensor port but it is not in the PAVO packet format.');
    if (this.sourceState.state === 'error') warn('source', this._sourceText());
    if (this.lastError) warn(this.faults ? 'internal' : 'disk', this.lastError);
    for (const text of this.fileProblems) warn('file', text);
    if (this.settingsMigrated.length) warn('settings-migrated', 'The settings file came from an older version of this program: ' + this.settingsMigrated.join(', ') + ' went back to today\'s defaults. Check the wall size settings.');
    const ball = this.settings.ballDiameter, offset = this.settings.planeOffset;
    // Fewest balls are missed with the plane about 0.78 ball diameters out
    // (docs/detection-study.md). From 0.87 on the ball barely reaches the plane and the rate
    // falls off quickly; much closer in, fast balls spend too little time in it.
    const cmOf = (m) => r1(m * 100) + ' cm';
    if (offset > 0.87 * ball) {
      // Where the sensor cannot be moved, the ball is what can change: say both ways out.
      // The shares are from the simulator (docs/SENSOR.md, "When the beam cannot be moved").
      const beyond = offset >= ball;
      warn('plane-offset', 'The sensor beam passes ' + cmOf(offset) + ' from the wall, which is far out for ' + cmOf(ball) + ' balls: ' +
        (beyond ? 'a ball on the wall does not reach the beam at all and is only seen in flight. Expect roughly two in three ordinary throws and half of the hard ones to count.'
          : 'a ball on the wall barely reaches the beam. Expect roughly nine in ten ordinary throws and three in four hard ones to count.') +
        ' Either move the beam closer to the wall (best for this ball: ' + cmOf(ball * 0.78) + '), or, where the sensor is fixed, use balls of ' +
        Math.round(offset / 0.78 * 100) + ' cm or more; softer balls that bounce less are also seen more often.');
    } else if (offset < 0.6 * ball) {
      warn('plane-offset', 'The sensor beam passes ' + cmOf(offset) + ' from the wall, which is close in for ' + cmOf(ball) + ' balls: fast balls pass between two looks of the sensor more often. Fewest are missed with the beam about three quarters of a ball from the wall (' + cmOf(ball * 0.78) + ').');
    }
    // The thing held on the targets must be able to work before a set-up is started.
    const probe = this._probeCheck();
    if (probe.problem) warn('probe-' + probe.problem, this._probeText(probe));
    const noData = !sensors.some((s) => s.online);
    const lat = this.latency.slice().sort((a, b) => a - b);
    const vp = this._layout();
    if (vp.changed) warn('layout-changed', 'The game page is ' + vp.game.w + ' x ' + vp.game.h + ' but the wall was calibrated at ' + vp.calibrated.w + ' x ' + vp.calibrated.h + ': hits will be off. Use the same full-screen mode for both.');
    if (vp.bars) {
      warn('not-full-screen', 'The wall browser is not full screen: its window is ' + sizeText(vp.bars.window) + ', so the picture is shrunk to ' + vp.bars.pictureW + ' x ' + vp.bars.pictureH +
        ' with black bars. Press F11 on the wall, or start it with start.bat. A calibration holds only for the picture size it was made at.');
    }
    if (vp.open > 1) warn('two-walls', 'The game is open ' + vp.open + ' times on the wall PC. Every copy plays and counts on its own: close the extra tab or window.');
    if (this.hidden) {
      warn('wall-hidden', this.hidden.dark
        ? 'The sensor gets nothing back from a wide part of its view, ' + this.hidden.percent + '% of the wall or more: something is lying on the sensor or right against it. Balls landing behind it are not seen.'
        : 'Something close to the sensor hides about ' + this.hidden.percent + '% of the wall from it; balls landing behind it are not seen. Look for a ball or another object lying at the foot of the wall near the sensor and take it away.');
    }
    const cap = this.capture;
    return {
      enabled: true,
      mode: this.mode,
      wallPage: this.wallPage,
      source: { type: this.source.type, port: this.source.port || null, address: this.source.address || null, file: this.source.file || null, state: this.sourceState.state, error: this.sourceState.error, code: this.sourceState.code || null },
      calibrated: Object.keys(this.calibration.sensors).length > 0,
      detecting: this._detecting() && [...this.sensors.values()].some((s) => this._ready(s) && this._online(s)),
      sensors,
      noData,
      hints: noData && !this._portTaken() ? NO_DATA_HINTS : [],
      capture: cap ? { phase: cap.phase, remaining: r1(Math.max(0, (cap.phase === 'delay' ? cap.delay : cap.seconds) - (now - cap.at))) } : null,
      hits: { total: this.hits.total, last: this.hits.last },
      latency: lat.length ? { lastMs: this.latency[this.latency.length - 1], medianMs: lat[lat.length >> 1], p95Ms: lat[Math.min(lat.length - 1, Math.floor(lat.length * 0.95))], n: lat.length } : null,
      obstructions: this.merger.obstructions(),
      counters: Object.assign({ stray: this.stray, faults: this.faults }, this.merger.counters),
      test: this.test,
      quiet: { running: this.quiet.running, seconds: this.quiet.seconds, remaining: this.quiet.remaining, hits: this.quiet.hits, result: this.quiet.result },
      recording: { on: this.recording.on, remaining: this.recording.remaining, packets: this.recording.packets, files: this.recording.files.map((f) => path.basename(f)) },
      wall: vp,
      probe,
      hidden: this.hidden,
      warnings,
    };
  }

  // Share of the picture that lies behind something the stored background holds well in
  // front of the wall (a ball that lay beside the sensor while the empty wall was measured).
  // Worked out once per background and calibration.
  _shaded(s, cal, bg) {
    const key = bg.capturedAt + '|' + cal.acceptedAt + '|' + bg.patches.length;
    if (!s.shaded || s.shaded.key !== key) s.shaded = { key, fraction: s.det.shadowed() };
    return s.shaded.fraction || 0;
  }

  _layout() {
    let calibrated = null;
    for (const id of Object.keys(this.calibration.sensors)) {
      const v = this.calibration.sensors[id].viewport;
      if (!calibrated && v && v.w > 0 && v.h > 0) calibrated = v;
    }
    const game = this.viewports.game;
    // Compared in device pixels, so zooming a page on the wall PC raises no false alarm.
    const changed = !!(calibrated && game && sizeDiffers(calibrated, game));
    // Does the picture fill the wall browser's window right now, and did it when calibrated?
    const now = this._wallViewport(), bars = letterbox(now);
    return {
      game, calibrate: this.viewports.calibrate, calibrated, changed,
      bars: bars ? { window: { w: now.w, h: now.h }, pictureW: bars.pictureW, pictureH: bars.pictureH } : null,
      calibratedInWindow: !!letterbox(calibrated),
      // How many game pages are connected (null: not known), and whether the game said it is
      // on show (false: it sits in a background tab; its reported size is then the last known).
      open: this.pages ? this.pages.wall : null,
      visible: this.pages && this.pages.wall === 0 ? null : this.wallVisible,
    };
  }

  state() {
    const calibration = {};
    for (const id of Object.keys(this.calibration.sensors)) {
      const c = this.calibration.sensors[id];
      const s = this.sensors.get(id);
      const inv = Array.isArray(c.fit.inverse) && c.fit.inverse.length === 6 ? c.fit.inverse : calib.invert(c.fit.matrix);
      // The wall rectangle in the sensor's own frame, for drawing it on the plan view.
      const outline = inv ? [[0, 0], [calib.STAGE_W, 0], [calib.STAGE_W, calib.STAGE_H], [0, calib.STAGE_H]].map(([u, v]) => {
        const p = calib.apply(inv, u, v);
        return [r3(p.u), r3(p.v)];
      }) : null;
      calibration[id] = {
        fit: c.fit, preset: c.preset, probe: c.probe, acceptedAt: c.acceptedAt, forced: !!c.forced, viewport: c.viewport || null,
        wallOutline: outline,
        coverage: s ? s.det.coverage() : null,
      };
    }
    const backgrounds = {};
    for (const s of this.sensors.values()) backgrounds[s.id] = s.bg ? s.bg.summary() : { ready: false };
    const d = detect.resolve(this.settings);
    return {
      status: this.status(),
      cal: this.calState(),
      settings: this.settings,
      derived: { bottomStrip: d.bottomStrip, mergeGate: d.mergeGate, probeDiameter: this._probe().diameter },
      probe: this._probeCheck(),
      settingsSpec: SETTINGS,
      calibration,
      backgrounds,
      lastBackground: this.lastBackground,
      presets: { reach: calib.targets('reach', this.settings), full: calib.targets('full', this.settings) },
      stage: { w: calib.STAGE_W, h: calib.STAGE_H },
    };
  }
}

module.exports = { Bridge, Dwell, SETTINGS, defaults, NO_DATA_HINTS, letterbox, sizeDiffers };
