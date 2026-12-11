'use strict';
// Siminics PAVO 2D LiDAR: UDP packet format, scan assembly, sensor clock and recordings.
//
// A port of the owner's Python tools (receiver.py parse(), feed.py Assembler / read_recording),
// kept bit-compatible with them: the same packets give the same points, the same frames and
// the same timestamps, and recordings written here replay in the Python viewer.
//
// Packet (126 bytes, little-endian, UDP port 2368):
//   12 firing blocks of 10 bytes: flag FF 01, azimuth in 0.01 deg, then two returns of
//   (distance in 2 mm units, intensity). The second return belongs to the direction half an
//   azimuth step later. "No return" is distance 0 with intensity 0.
//   bytes 120..123: sensor clock in microseconds, the firing time of the packet's last point.
//                   It restarts from zero every hour.
//   bytes 124..125: factory field, 37 22 on the unit this was measured on.
// Azimuth runs 0..35999; only 4500..31500 (270 degrees) is measured, the rest is sent as zeros.

const fs = require('fs');
const path = require('path');

const PORT = 2368;
const PACKET_SIZE = 126;
const FIRINGS = 12;                 // firing blocks per packet
const POINTS = 24;                  // two returns per firing
const FIRING_SIZE = 10;
const TICKS_OFFSET = 120;
const TAIL_OFFSET = 124;
const FLAG = 0x01ff;                // FF 01 on the wire
const TAIL = 0x2237;                // 37 22 on the wire
const DIST_UNIT = 0.002;            // metres per distance count
const FOV_MIN = 4500;
const FOV_MAX = 31500;
const CLOCK_WRAP = 3600000000;      // the sensor clock counts one hour of microseconds
const MAGIC = Buffer.from('PAVOREC1', 'latin1');
const RECORD_HEAD = 10;             // Python struct "<dH": float64 seconds, uint16 size

// Room for one revolution at the finest setting the sensor has (10 Hz, merge 1: 3375 points in view).
const SCAN_CAPACITY = 4096;
// A packet interval longer than this is not used for per-point timing (packets were lost).
const MAX_PACKET_INTERVAL = 0.02;
// Seconds of good behaviour before a distrusted sensor clock is used again.
const RETRUST_SECONDS = 10;

const DEG = Math.PI / 180;

// Seconds on a clock that never jumps. Use this (not Date.now) as the host time for the
// Assembler: a wall-clock adjustment would look like a sensor clock fault.
function monotonic() {
  return performance.now() / 1000;
}

// Python's % for a positive modulus: the result is never negative.
function mod(a, m) {
  return ((a % m) + m) % m;
}

// ---------------------------------------------------------------------------------------
// Packets

// Cheap test for "this datagram is a PAVO data packet": right length and the FF 01 flag in
// all twelve blocks. Command replies (8 bytes, EB 90 ...) and stray traffic fail it.
function isPacket(buf) {
  if (!buf || buf.length !== PACKET_SIZE) return false;
  for (let o = 0; o < TICKS_OFFSET; o += FIRING_SIZE) {
    if (buf[o] !== 0xff || buf[o + 1] !== 0x01) return false;
  }
  return true;
}

// A reusable holder for one parsed packet.
function createPacket() {
  return {
    flags: new Uint16Array(FIRINGS),      // block flag, 0x01FF on a real sensor
    firingAz: new Uint16Array(FIRINGS),   // azimuth of each firing as sent, 0.01 deg
    az: new Uint16Array(POINTS),          // azimuth of each point (odd points half a step later)
    dist: new Float64Array(POINTS),       // metres, 0 = no return
    intensity: new Uint8Array(POINTS),
    ticks: 0,                             // sensor clock, microseconds
    tail: TAIL,                           // last two bytes as a little-endian uint16
  };
}

// Same result as receiver.py parse(): 24 points per packet. Pass a holder from createPacket()
// to avoid allocating; returns null when the length is wrong. Flags are not judged here,
// see isPacket().
function parsePacket(buf, out) {
  if (!buf || buf.length !== PACKET_SIZE) return null;
  const p = out || createPacket();
  let step = 0;
  for (let i = 0, o = 0; i < FIRINGS; i++, o += FIRING_SIZE) {
    const az = buf[o + 2] | (buf[o + 3] << 8);
    // The last firing has no successor in the packet and reuses the previous step.
    if (i + 1 < FIRINGS) step = mod((buf[o + 12] | (buf[o + 13] << 8)) - az, 36000);
    const k = i * 2;
    p.flags[i] = buf[o] | (buf[o + 1] << 8);
    p.firingAz[i] = az;
    p.az[k] = az;
    p.dist[k] = (buf[o + 4] | (buf[o + 5] << 8)) * DIST_UNIT;
    p.intensity[k] = buf[o + 6];
    p.az[k + 1] = (az + (step >> 1)) % 36000;
    p.dist[k + 1] = (buf[o + 7] | (buf[o + 8] << 8)) * DIST_UNIT;
    p.intensity[k + 1] = buf[o + 9];
  }
  p.ticks = readTicks(buf);
  p.tail = buf[TAIL_OFFSET] | (buf[TAIL_OFFSET + 1] << 8);
  return p;
}

function readTicks(buf) {
  // Not "| buf[123] << 24": that would go negative above 2^31.
  return (buf[120] | (buf[121] << 8) | (buf[122] << 16)) + buf[123] * 16777216;
}

// The parsed packet as a list of [azimuth, metres, intensity], the shape receiver.py returns.
function packetPoints(p) {
  const list = new Array(POINTS);
  for (let k = 0; k < POINTS; k++) list[k] = [p.az[k], p.dist[k], p.intensity[k]];
  return list;
}

// Exact inverse of parsePacket: encodePacket(parsePacket(buf)) gives buf back byte for byte.
//   src.firingAz  12 firing azimuths (0.01 deg). When absent, the even entries of src.az
//                 (24 point azimuths) are used; odd-point azimuths are not on the wire.
//   src.dist      24 distances in metres, stored in 2 mm steps (max 131.07 m); 0 = no return
//   src.intensity 24 values 0..255; a no-return must also have intensity 0
//   src.ticks     sensor clock in microseconds (default 0)
//   src.flags     12 block flags, or src.flag for all of them (default 0x01FF)
//   src.tail      last two bytes (default 0x2237)
// Pass a 126-byte buffer as out to reuse it.
function encodePacket(src, out) {
  const buf = out || Buffer.alloc(PACKET_SIZE);
  if (buf.length !== PACKET_SIZE) throw new RangeError('encodePacket needs a ' + PACKET_SIZE + '-byte buffer');
  const flag = src.flag === undefined ? FLAG : src.flag;
  for (let i = 0, o = 0; i < FIRINGS; i++, o += FIRING_SIZE) {
    const k = i * 2;
    const f = src.flags ? src.flags[i] : flag;
    const az = src.firingAz ? src.firingAz[i] : src.az[k];
    const d1 = toCounts(src.dist[k]);
    const d2 = toCounts(src.dist[k + 1]);
    buf[o] = f & 0xff;
    buf[o + 1] = (f >> 8) & 0xff;
    buf[o + 2] = az & 0xff;
    buf[o + 3] = (az >> 8) & 0xff;
    buf[o + 4] = d1 & 0xff;
    buf[o + 5] = d1 >> 8;
    buf[o + 6] = src.intensity[k] & 0xff;
    buf[o + 7] = d2 & 0xff;
    buf[o + 8] = d2 >> 8;
    buf[o + 9] = src.intensity[k + 1] & 0xff;
  }
  const ticks = src.ticks || 0;
  buf[120] = ticks & 0xff;
  buf[121] = (ticks >>> 8) & 0xff;
  buf[122] = (ticks >>> 16) & 0xff;
  buf[123] = Math.floor(ticks / 16777216) & 0xff;
  const tail = src.tail === undefined ? TAIL : src.tail;
  buf[TAIL_OFFSET] = tail & 0xff;
  buf[TAIL_OFFSET + 1] = (tail >> 8) & 0xff;
  return buf;
}

// Metres to 2 mm counts. Rounding makes it the exact inverse of "counts * 0.002".
function toCounts(metres) {
  const c = Math.round(metres / DIST_UNIT);
  return c < 0 ? 0 : c > 65535 ? 65535 : c;
}

// ---------------------------------------------------------------------------------------
// Sensor frame (the one the Python tools draw): 180 deg, the front of the sensor, is +y;
// x = dist*sin(a), y = dist*cos(a) with a = azimuth - 180 deg.

function toXY(az, dist, out) {
  const a = (az / 100 - 180) * DEG;
  const p = out || { x: 0, y: 0 };
  p.x = dist * Math.sin(a);
  p.y = dist * Math.cos(a);
  return p;
}

// Inverse of toXY. az is in 0.01 deg, not rounded, in 0..36000.
function fromXY(x, y, out) {
  const p = out || { az: 0, dist: 0 };
  p.az = mod(Math.atan2(x, y) / DEG + 180, 360) * 100;
  p.dist = Math.hypot(x, y);
  return p;
}

// ---------------------------------------------------------------------------------------
// Assembler: packets in, one scan per revolution out.
//
// const scan = assembler.add(datagram, monotonic())   // null until a revolution is complete
//
// scan = {
//   seq        0, 1, 2 ... (scan 0 usually starts mid-revolution and is partial)
//   stamp      seconds: sensor time of the packet that completed the scan, on the host clock
//   n          number of valid points
//   az         Uint16Array(n)  azimuth, 0.01 deg, ascending
//   dist       Float64Array(n) metres
//   intensity  Uint8Array(n)
//   time       Float64Array(n) firing time of each point, same clock as stamp
//   x, y       Float64Array(n) sensor frame, see toXY
//   beams      directions measured inside the field of view, with or without a return;
//              lower than usual means packets were lost (0: nothing was measured at all)
//   complete   true when beams covers the whole field of view (no packet of it was lost)
//   step       azimuth step between neighbouring points, 0.01 deg (48 at 30 Hz merge 2)
// }
// The scan and its arrays belong to the caller; nothing in them is reused.
//
// Points are kept when dist > 0, intensity > 0 and FOV_MIN <= az <= FOV_MAX, as in feed.py,
// and a revolution ends when the azimuth goes down. With earlyClose (the default) the scan is
// handed over as soon as the beam leaves the field of view, about 4 ms before the azimuth
// wraps; it holds exactly the same points. earlyClose:false gives feed.py's timing.
//
// Timestamps follow feed.py: the sensor's own clock paces the points (host arrival is
// bursty), anchored to the host clock by the smallest delay seen, with a slow allowance for
// drift between the two clocks. If packets keep arriving more than 0.25 s late for over 2 s
// the sensor clock is not believed and arrival time is used instead.
// Two deliberate differences from feed.py:
//   - the hourly restart of the sensor clock is followed without a break (feed.py re-anchors
//     there; the result differs by about a millisecond once an hour);
//   - a distrusted clock is believed again after 10 s of normal behaviour (feed.py never
//     does), because this process runs for weeks and one overloaded moment should not cost
//     accuracy for good. If packets stay late, the clock stays distrusted.
class Assembler {
  constructor(options) {
    const o = options || {};
    this.fovMin = o.fovMin === undefined ? FOV_MIN : o.fovMin;
    this.fovMax = o.fovMax === undefined ? FOV_MAX : o.fovMax;
    this.earlyClose = o.earlyClose !== false;
    this.strict = o.strict !== false;     // drop 126-byte datagrams without the FF 01 flags

    this._az = new Uint16Array(SCAN_CAPACITY);
    this._dist = new Float64Array(SCAN_CAPACITY);
    this._intensity = new Uint8Array(SCAN_CAPACITY);
    this._time = new Float64Array(SCAN_CAPACITY);

    // Counters for status displays. They survive reset().
    this.packets = 0;
    this.scans = 0;
    this.badLength = 0;     // datagrams of the wrong size
    this.badFlag = 0;       // right size, wrong block flag
    this.gaps = 0;          // breaks in the azimuth sequence: lost packets
    this.reset();
  }

  // Forget the stream (after a silence or a new source). Counters are kept.
  reset() {
    this._n = 0;
    this._beams = 0;
    this._closed = false;   // this revolution was already handed over
    this._lastAz = -1;
    this._nextAz = -1;      // firing azimuth the next packet should start with
    this._done = null;
    this.step = 0;          // azimuth step per point, 0.01 deg
    this.pointDt = 0;       // seconds between neighbouring points

    // Clock state. Plain numbers and flags (no null) keep the per-packet garbage small.
    this._lastTicks = -1;
    this._hasOffset = false;
    this._lastNow = 0;
    this._behind = false;
    this._behindSince = 0;
    this._lastBehind = 0;
    this.sensor = 0;        // seconds of sensor clock since the first packet
    this.offset = 0;        // host time minus sensor time
    this.trusted = true;
    this.stamp = 0;         // time of the last packet's last point, host clock
  }

  add(buf, now) {
    if (!buf || buf.length !== PACKET_SIZE) { this.badLength++; return null; }
    if (this.strict && !isPacket(buf)) { this.badFlag++; return null; }
    if (now === undefined) now = monotonic();
    this.packets++;

    const firstAz = buf[2] | (buf[3] << 8);
    const firingStep = mod((buf[12] | (buf[13] << 8)) - firstAz, 36000);
    const contiguous = this._nextAz < 0 || firstAz === this._nextAz;
    if (!contiguous) this.gaps++;
    this.step = firingStep >> 1;

    this._clock(readTicks(buf), now, contiguous);
    const stamp = this.stamp;
    const dt = this.pointDt;

    this._done = null;
    let step = 0;
    let az = firstAz;
    for (let i = 0, o = 0; i < FIRINGS; i++, o += FIRING_SIZE) {
      az = buf[o + 2] | (buf[o + 3] << 8);
      if (i + 1 < FIRINGS) step = mod((buf[o + 12] | (buf[o + 13] << 8)) - az, 36000);
      // The packet clock is the firing time of its last point; earlier points count back.
      const t = stamp - (POINTS - 1 - 2 * i) * dt;
      this._point(az, buf[o + 4] | (buf[o + 5] << 8), buf[o + 6], t, stamp);
      this._point((az + (step >> 1)) % 36000, buf[o + 7] | (buf[o + 8] << 8), buf[o + 9], t + dt, stamp);
    }
    this._nextAz = (az + step) % 36000;
    return this._done;
  }

  _point(az, counts, intensity, t, stamp) {
    if (this._lastAz >= 0 && az < this._lastAz) {
      // Azimuth went down: a new revolution starts here.
      if (!this._closed) this._close(stamp);
      this._closed = false;
      this._n = 0;
      this._beams = 0;
    }
    this._lastAz = az;
    if (az >= this.fovMin && az <= this.fovMax) {
      this._beams++;
      // Past SCAN_CAPACITY points are dropped: no PAVO setting gets there, only a broken stream.
      if (counts > 0 && intensity > 0 && !this._closed && this._n < SCAN_CAPACITY) {
        const n = this._n++;
        this._az[n] = az;
        this._dist[n] = counts * DIST_UNIT;
        this._intensity[n] = intensity;
        this._time[n] = t;
      }
    } else if (az > this.fovMax && this.earlyClose && !this._closed) {
      // The beam has left the field of view; nothing more can join this scan.
      this._close(stamp);
      this._closed = true;
    }
  }

  _close(stamp) {
    const n = this._n;
    const dist = this._dist.slice(0, n);
    const az = this._az.slice(0, n);
    const x = new Float64Array(n);
    const y = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      const a = (az[i] / 100 - 180) * DEG;
      x[i] = dist[i] * Math.sin(a);
      y[i] = dist[i] * Math.cos(a);
    }
    this._done = {
      seq: this.scans++,
      stamp,
      n,
      az,
      dist,
      intensity: this._intensity.slice(0, n),
      time: this._time.slice(0, n),
      x,
      y,
      beams: this._beams,
      // One lost packet removes 24 directions; the grid itself varies the count by one.
      complete: this.step > 0 && this._beams >= Math.floor((this.fovMax - this.fovMin) / this.step),
      step: this.step,
    };
  }

  // feed.py Assembler.clock(), see the notes above the class.
  _clock(ticks, now, contiguous) {
    if (this._lastTicks >= 0) {
      let d = ticks - this._lastTicks;
      if (d < 0) {
        // The clock restarted: hourly by the manual. If that does not fit, assume a 32-bit wrap.
        d = d + CLOCK_WRAP >= 0 ? d + CLOCK_WRAP : d + 4294967296;
      }
      let step = d / 1e6;
      if (step > 5) {
        // Not a believable packet interval: the sensor restarted or the stream paused. Re-anchor.
        this._hasOffset = false;
        step = 0;
      }
      this.sensor += step;
      if (contiguous && step > 0 && step < MAX_PACKET_INTERVAL) this.pointDt = step / POINTS;
    }
    this._lastTicks = ticks;

    const offset = now - this.sensor;
    if (!this._hasOffset || now < this._lastNow) {
      this.offset = offset;
      this._hasOffset = true;
    } else {
      // Follow the smallest delay; let it creep up 1 ms per second for clock drift.
      this.offset = Math.min(offset, this.offset + 0.001 * (now - this._lastNow));
    }
    this._lastNow = now;

    if (offset - this.offset > 0.25) {
      if (!this._behind) { this._behind = true; this._behindSince = now; }
      if (now - this._behindSince > 2) this.trusted = false;
      this._lastBehind = now;
    } else {
      this._behind = false;
      if (!this.trusted && now - this._lastBehind > RETRUST_SECONDS) this.trusted = true;
    }
    this.stamp = this.trusted ? this.sensor + this.offset : now;
  }
}

// A scan as a list of [azimuth, metres, intensity], the shape of a feed.py frame.
function scanPoints(scan) {
  const list = new Array(scan.n);
  for (let i = 0; i < scan.n; i++) list[i] = [scan.az[i], scan.dist[i], scan.intensity[i]];
  return list;
}

// ---------------------------------------------------------------------------------------
// Recordings: "PAVOREC1", then per packet a float64 time in seconds since the start,
// a uint16 size and the packet bytes. Same file the Python tools write and replay.

// Generator of { t, data }. data is a view into a read buffer that is never reused, so it
// stays valid for as long as it is kept. A truncated last record is ignored, like feed.py.
// Run the generator to its end (or call its return()) so the file is closed.
function* readRecording(file) {
  const CHUNK = 1 << 20;
  const fd = fs.openSync(file, 'r');
  try {
    const magic = Buffer.alloc(MAGIC.length);
    if (fs.readSync(fd, magic, 0, magic.length, null) !== magic.length || !magic.equals(MAGIC)) {
      throw new Error(file + ' is not a PAVO recording');
    }
    let buf = Buffer.alloc(0);
    let pos = 0;
    let eof = false;
    // Make at least `need` bytes available at pos; false when the file ends first.
    const fill = (need) => {
      while (buf.length - pos < need && !eof) {
        const rest = buf.length - pos;
        const next = Buffer.allocUnsafe(Math.max(CHUNK, need));
        buf.copy(next, 0, pos);
        const got = fs.readSync(fd, next, rest, next.length - rest, null);
        if (got === 0) eof = true;
        buf = next.subarray(0, rest + got);
        pos = 0;
      }
      return buf.length - pos >= need;
    };
    for (;;) {
      if (!fill(RECORD_HEAD)) return;
      const size = buf.readUInt16LE(pos + 8);
      if (!fill(RECORD_HEAD + size)) return;
      const t = buf.readDoubleLE(pos);
      const data = buf.subarray(pos + RECORD_HEAD, pos + RECORD_HEAD + size);
      pos += RECORD_HEAD + size;
      yield { t, data };
    }
  } finally {
    fs.closeSync(fd);
  }
}

// Scans of a recording, timed the way feed.py recorded_frames() does it (the recorded time
// stands in for the host clock). Options go to the Assembler.
function* recordedScans(file, options) {
  const assembler = new Assembler(options);
  for (const rec of readRecording(file)) {
    const scan = assembler.add(rec.data, rec.t);
    if (scan) yield scan;
  }
}

// Writes a recording. Packets are gathered in memory and written about once a second with a
// plain synchronous write, so a recording is complete up to the last second even if the
// process is killed, and close() needs no callback.
class Recorder {
  constructor(file) {
    this.file = file;
    this.packets = 0;
    this.bytes = MAGIC.length;
    this._buf = Buffer.allocUnsafe(64 * 1024);
    this._used = 0;
    this._started = monotonic();
    this._lastFlush = 0;
    fs.mkdirSync(path.dirname(path.resolve(file)), { recursive: true });
    this._fd = fs.openSync(file, 'w');
    fs.writeSync(this._fd, MAGIC);
  }

  // t: seconds since the recording started; left out, the time since the Recorder was made.
  write(data, t) {
    if (this._fd === null) return;
    if (data.length > 0xffff) throw new RangeError('a record holds at most 65535 bytes');
    if (t === undefined) t = monotonic() - this._started;
    const size = RECORD_HEAD + data.length;
    if (this._used + size > this._buf.length) this.flush();
    if (size > this._buf.length) this._buf = Buffer.allocUnsafe(size);
    this._buf.writeDoubleLE(t, this._used);
    this._buf.writeUInt16LE(data.length, this._used + 8);
    this._buf.set(data, this._used + RECORD_HEAD);
    this._used += size;
    this.packets++;
    this.bytes += size;
    if (t - this._lastFlush >= 1 || t < this._lastFlush) { this.flush(); this._lastFlush = t; }
  }

  flush() {
    if (this._fd === null || this._used === 0) return;
    let off = 0;
    while (off < this._used) off += fs.writeSync(this._fd, this._buf, off, this._used - off);
    this._used = 0;
  }

  close() {
    if (this._fd === null) return;
    this.flush();
    fs.closeSync(this._fd);
    this._fd = null;
  }
}

module.exports = {
  PORT, PACKET_SIZE, FIRINGS, POINTS, FLAG, TAIL, DIST_UNIT, FOV_MIN, FOV_MAX, CLOCK_WRAP, MAGIC,
  monotonic, isPacket, createPacket, parsePacket, packetPoints, encodePacket,
  toXY, fromXY, Assembler, scanPoints, readRecording, recordedScans, Recorder,
};
