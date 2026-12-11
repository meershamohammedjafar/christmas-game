'use strict';
// Tests for lidar/pavo.js. The expected values in test/fixtures/pavo-packets.json and in the
// "whole recording" test were produced by the Python reference tools (receiver.py, feed.py).
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('fs');
const os = require('os');
const path = require('path');
const crypto = require('crypto');
const { spawnSync } = require('child_process');

const pavo = require('../lidar/pavo.js');
const fixture = require('./fixtures/pavo-packets.json');

// The Python tools and their reference recording are not part of this project. Tests that
// need them run only where they are found: next to this repository, or at PAVO_TOOLS_DIR.
const TOOLS = process.env.PAVO_TOOLS_DIR || path.resolve(__dirname, '..', '..', 'pavo-lidar');
const REFERENCE = path.join(TOOLS, 'recordings', 'fight1.pavo');

const hex = (s) => Buffer.from(s, 'hex');
const allPackets = fixture.singles.concat(fixture.sequence);

// Temporary directories are removed when the test process ends.
const tmpDirs = [];
process.on('exit', () => { for (const dir of tmpDirs) fs.rmSync(dir, { recursive: true, force: true }); });
function tmpDir() {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pavo-test-'));
  tmpDirs.push(dir);
  return dir;
}

// A stand-in sensor for the tests: a continuous stream of packets on a fixed azimuth grid,
// 12 firings per packet regardless of revolution boundaries, like the real one.
function makeSensor(options) {
  const o = Object.assign({ phase: 72, firingStep: 96, ticks: 1000, interval: 1033, range: () => 2, intensity: () => 10 }, options);
  let firing = 0;
  let ticks = o.ticks;
  const perRev = 36000 / o.firingStep;
  return {
    interval: o.interval,
    next() {
      const firingAz = [], dist = [], intensity = [];
      for (let i = 0; i < 12; i++, firing++) {
        const az = (o.phase + (firing % perRev) * o.firingStep) % 36000;
        firingAz.push(az);
        for (const a of [az, (az + o.firingStep / 2) % 36000]) {
          const d = a >= 4500 && a <= 31500 ? o.range(a, firing) : 0;   // blind sector is sent as zeros
          dist.push(d);
          intensity.push(d > 0 ? o.intensity(a, firing) : 0);
        }
      }
      ticks = (ticks + o.interval) % pavo.CLOCK_WRAP;
      return pavo.encodePacket({ firingAz, dist, intensity, ticks });
    },
  };
}

// Feeds `count` packets, the host clock following the sensor exactly. Returns the scans.
function run(assembler, sensor, count, start) {
  const scans = [];
  for (let i = 0; i < count; i++) {
    const scan = assembler.add(sensor.next(), (start || 0) + i * sensor.interval / 1e6);
    if (scan) scans.push(scan);
  }
  return scans;
}

test('constants describe the 126-byte packet', () => {
  assert.equal(pavo.PACKET_SIZE, 126);
  assert.equal(pavo.PORT, 2368);
  assert.equal(pavo.FIRINGS * 10 + 6, pavo.PACKET_SIZE);
  assert.equal(pavo.MAGIC.toString('latin1'), 'PAVOREC1');
});

test('parsePacket gives the same points as the Python parser on real packets', () => {
  assert.ok(allPackets.length >= 10 && allPackets.length <= 20);
  for (const p of allPackets) {
    const buf = hex(p.hex);
    assert.equal(buf.length, 126);
    assert.ok(pavo.isPacket(buf), 'packet ' + p.index + ' is recognised');
    const parsed = pavo.parsePacket(buf);
    // deepStrictEqual on numbers is exact: distances must be the very same doubles.
    assert.deepEqual(pavo.packetPoints(parsed), p.points, 'points of packet ' + p.index);
    assert.equal(parsed.ticks, p.ticks);
    assert.equal(parsed.tail, pavo.TAIL);
    assert.deepEqual(Array.from(parsed.flags), new Array(12).fill(pavo.FLAG));
  }
});

test('parsePacket reuses a holder and rejects other lengths', () => {
  const holder = pavo.createPacket();
  const a = pavo.parsePacket(hex(allPackets[0].hex), holder);
  assert.equal(a, holder);
  const b = pavo.parsePacket(hex(allPackets[1].hex), holder);
  assert.equal(b, holder);
  assert.deepEqual(pavo.packetPoints(holder), allPackets[1].points);
  assert.equal(pavo.parsePacket(Buffer.alloc(125)), null);
  assert.equal(pavo.parsePacket(Buffer.alloc(127)), null);
  assert.equal(pavo.parsePacket(Buffer.from('eb90b0f15a5a5a5a', 'hex')), null);
});

test('the second return sits half a step later, also across the azimuth wrap', () => {
  // 12 firings ending just before 360 deg: the last firing reuses the previous step.
  const firingAz = [];
  for (let i = 0; i < 12; i++) firingAz.push((34920 + i * 96) % 36000);
  const src = { firingAz, dist: new Array(24).fill(1), intensity: new Array(24).fill(5), ticks: 7 };
  const parsed = pavo.parsePacket(pavo.encodePacket(src));
  assert.equal(parsed.az[0], 34920);
  assert.equal(parsed.az[1], 34968);
  assert.equal(parsed.az[22], 35976);
  assert.equal(parsed.az[23], 24, '35976 + 48 wraps to 24');
  // A packet that crosses 360 deg between two firings.
  const cross = [];
  for (let i = 0; i < 12; i++) cross.push((35784 + i * 96) % 36000);
  const p2 = pavo.parsePacket(pavo.encodePacket({ firingAz: cross, dist: src.dist, intensity: src.intensity }));
  assert.deepEqual(Array.from(p2.az.slice(4, 8)), [35976, 24, 72, 120]);
});

test('encodePacket reproduces real packets byte for byte', () => {
  for (const p of allPackets) {
    const buf = hex(p.hex);
    const again = pavo.encodePacket(pavo.parsePacket(buf));
    assert.equal(again.toString('hex'), p.hex, 'packet ' + p.index);
  }
});

test('encodePacket is the inverse of parsePacket for every value a packet can carry', () => {
  // every distance count 0..65535 survives metres -> counts -> metres
  const dist = new Float64Array(24), intensity = new Uint8Array(24), firingAz = new Uint16Array(12);
  const holder = pavo.createPacket(), out = Buffer.alloc(126);
  let count = 0;
  while (count < 65536) {
    for (let k = 0; k < 24; k++, count++) {
      dist[k] = (count % 65536) * 0.002;
      intensity[k] = (count * 7) % 256;
    }
    for (let i = 0; i < 12; i++) firingAz[i] = (count * 13 + i * 96) % 36000;
    const ticks = (count * 65521) % 4294967296;
    const buf = pavo.encodePacket({ firingAz, dist, intensity, ticks, flag: 0xabcd, tail: 0x1234 }, out);
    assert.equal(buf, out, 'the given buffer is used');
    const p = pavo.parsePacket(buf, holder);
    assert.deepEqual(p.dist, dist);
    assert.deepEqual(p.intensity, intensity);
    assert.deepEqual(p.firingAz, firingAz);
    assert.equal(p.ticks, ticks);
    assert.equal(p.tail, 0x1234);
    assert.equal(p.flags[11], 0xabcd);
    assert.ok(pavo.encodePacket(p).equals(buf));
  }
  // clock values above 2^31 keep all 32 bits
  const high = pavo.parsePacket(pavo.encodePacket({ firingAz, dist, intensity, ticks: 3599999999 }));
  assert.equal(high.ticks, 3599999999);
});

test('encodePacket defaults: FF 01 flags, 37 22 tail, point azimuths accepted, distance limits', () => {
  const az = [];
  for (let k = 0; k < 24; k++) az.push(10000 + k * 48);
  const dist = new Array(24).fill(0), intensity = new Array(24).fill(0);
  dist[0] = 1.2345;      // stored in 2 mm steps
  dist[1] = 500;         // more than the format can hold
  dist[2] = -1;
  intensity[0] = 9;
  const buf = pavo.encodePacket({ az, dist, intensity });
  assert.ok(pavo.isPacket(buf));
  assert.equal(buf[124], 0x37);
  assert.equal(buf[125], 0x22);
  const p = pavo.parsePacket(buf);
  assert.deepEqual(Array.from(p.az), az);
  assert.equal(p.dist[0], 617 * 0.002);
  assert.equal(p.dist[1], 65535 * 0.002);
  assert.equal(p.dist[2], 0);
  assert.equal(p.ticks, 0);
  assert.throws(() => pavo.encodePacket({ az, dist, intensity }, Buffer.alloc(100)), RangeError);
});

test('Assembler matches the Python Assembler packet by packet (wrap timing)', () => {
  const a = new pavo.Assembler({ earlyClose: false });
  for (const p of fixture.sequence) {
    const scan = a.add(hex(p.hex), p.stamp);
    const want = p.assembler;
    assert.deepEqual(scan ? pavo.scanPoints(scan) : null, want.frame, 'frame after packet ' + p.index);
    assert.equal(a.stamp, want.stamp, 'stamp after packet ' + p.index);
    assert.equal(a.sensor, want.sensor);
    assert.equal(a.offset, want.offset);
    assert.equal(a.trusted, want.trusted);
    if (scan) assert.equal(scan.stamp, want.stamp);
  }
  // The frame still being collected: the field of view starts with the second return of
  // firing 4488 (azimuth 4536), so the test is per point, not per firing.
  assert.equal(fixture.pending[0][0], 4536);
  assert.deepEqual(Array.from(a._az.slice(0, a._n)), fixture.pending.map((p) => p[0]));
  assert.deepEqual(Array.from(a._dist.slice(0, a._n)), fixture.pending.map((p) => p[1]));
});

test('Assembler with early close hands over the same frame before the azimuth wraps', () => {
  const a = new pavo.Assembler();
  const got = [];
  fixture.sequence.forEach((p, i) => {
    const scan = a.add(hex(p.hex), p.stamp);
    if (scan) got.push({ i, scan });
  });
  const wrapAt = fixture.sequence.findIndex((p) => p.assembler.frame);
  assert.equal(got.length, 1);
  assert.deepEqual(pavo.scanPoints(got[0].scan), fixture.sequence[wrapAt].assembler.frame);
  assert.equal(got[0].i, 1, 'closed by the packet that passes 315 deg');
  assert.ok(wrapAt - got[0].i >= 3, 'several packets (about 4 ms) before the wrap');
  assert.equal(got[0].scan.stamp, fixture.sequence[1].assembler.stamp);
});

test('a synthetic stream gives complete scans with positions, times and bookkeeping', () => {
  const sensor = makeSensor({ range: (az) => 1 + az / 36000, intensity: (az) => 4 + (az % 20) });
  const a = new pavo.Assembler();
  const scans = run(a, sensor, 32 * 6);
  assert.ok(scans.length >= 5);
  assert.equal(a.packets, 32 * 6);
  assert.equal(a.gaps, 0);
  assert.equal(a.badLength + a.badFlag, 0);
  scans.forEach((s, i) => assert.equal(s.seq, i));
  const s = scans[2];
  // grid 72 + 48k inside 4500..31500: 4536 .. 31464
  assert.equal(s.n, 562);
  assert.equal(s.beams, 562);
  assert.equal(s.complete, true);
  assert.equal(s.step, 48);
  assert.equal(s.az[0], 4536);
  assert.equal(s.az[s.n - 1], 31464);
  for (const key of ['az', 'dist', 'intensity', 'time', 'x', 'y']) assert.equal(s[key].length, s.n, key);
  const dt = 1033e-6 / 24;
  for (let i = 0; i < s.n; i++) {
    assert.equal(s.dist[i], Math.round((1 + s.az[i] / 36000) / 0.002) * 0.002);
    assert.equal(s.intensity[i], 4 + (s.az[i] % 20));
    const p = pavo.toXY(s.az[i], s.dist[i]);
    assert.equal(s.x[i], p.x);
    assert.equal(s.y[i], p.y);
    if (i) {
      assert.equal(s.az[i] - s.az[i - 1], 48);
      assert.ok(Math.abs(s.time[i] - s.time[i - 1] - dt) < 1e-9, 'points are one firing interval apart, also across packets');
    }
  }
  assert.ok(s.time[s.n - 1] <= s.stamp && s.stamp - s.time[s.n - 1] < 0.002);
  assert.ok(Math.abs(scans[3].time[0] - s.time[0] - 0.032281) < 1e-4, 'one revolution between scans');
  // scans are independent copies
  assert.notEqual(scans[3].dist.buffer, s.dist.buffer);
});

test('early close and wrap close deliver identical scans; early close is about 4 ms sooner', () => {
  const early = run(new pavo.Assembler(), makeSensor({ phase: 13 }), 400);
  const wrap = run(new pavo.Assembler({ earlyClose: false }), makeSensor({ phase: 13 }), 400);
  assert.ok(wrap.length >= 11);
  for (let i = 0; i < wrap.length; i++) {
    assert.deepEqual(early[i].az, wrap[i].az);
    assert.deepEqual(early[i].dist, wrap[i].dist);
    assert.deepEqual(early[i].time, wrap[i].time);
    assert.equal(early[i].beams, wrap[i].beams);
    if (i) {
      const lead = wrap[i].stamp - early[i].stamp;
      assert.ok(lead > 0.003 && lead < 0.0055, 'lead ' + lead);
    }
  }
});

test('no-returns and points outside the field of view are dropped, beams still counted', () => {
  // every third direction returns nothing; a zero distance with intensity is also invalid
  const sensor = makeSensor({ range: (az) => (Math.floor(az / 48) % 3 === 0 ? 0 : 3) });
  const scans = run(new pavo.Assembler(), sensor, 100);
  const s = scans[1];
  assert.equal(s.beams, 562);
  assert.ok(s.n > 350 && s.n < 400);
  for (let i = 0; i < s.n; i++) assert.notEqual(Math.floor(s.az[i] / 48) % 3, 0);

  const a = new pavo.Assembler();
  const firingAz = [];
  for (let i = 0; i < 12; i++) firingAz.push(4392 + i * 96);   // 4392, 4488, 4584 ...
  const dist = new Array(24).fill(1), intensity = new Array(24).fill(8);
  dist[10] = 0;         // distance 0 with intensity
  intensity[12] = 0;    // distance with intensity 0
  a.add(pavo.encodePacket({ firingAz, dist, intensity, ticks: 1 }), 0);
  const kept = Array.from(a._az.slice(0, a._n));
  assert.equal(kept[0], 4536, 'second return of firing 4488 is the first point in view');
  assert.ok(!kept.includes(4392 + 5 * 96) && !kept.includes(4392 + 6 * 96));
  assert.equal(kept.length, 24 - 3 - 2);
});

test('the field of view includes both limits, 45.00 and 315.00 deg', () => {
  const low = run(new pavo.Assembler(), makeSensor({ phase: 84 }), 100)[1];     // grid hits 4500
  assert.equal(low.az[0], 4500);
  const high = run(new pavo.Assembler(), makeSensor({ phase: 12 }), 100)[1];    // grid hits 31500
  assert.equal(high.az[high.n - 1], 31500);
  const narrow = run(new pavo.Assembler({ fovMin: 9000, fovMax: 27000 }), makeSensor({ phase: 72 }), 100)[1];
  assert.equal(narrow.az[0], 9000);
  assert.equal(narrow.az[narrow.n - 1], 27000);
});

test('a point is stamped with its own firing time: the last point of a packet with the packet clock', () => {
  const a = new pavo.Assembler();
  const sensor = makeSensor({ phase: 4536 });   // every packet in view ends on a valid point
  let checked = 0;
  for (let i = 0; i < 40; i++) {
    const before = a._n;
    a.add(sensor.next(), 3 + i * 0.001033);
    if (i > 1 && a._n === before + 24) {
      assert.equal(a._time[a._n - 1], a.stamp);
      assert.ok(Math.abs(a._time[a._n - 24] - (a.stamp - 23 * 1033e-6 / 24)) < 1e-12);
      checked++;
    }
  }
  assert.ok(checked > 10);
});

test('an empty scene still produces scans', () => {
  const scans = run(new pavo.Assembler(), makeSensor({ range: () => 0 }), 100);
  assert.ok(scans.length >= 2);
  assert.equal(scans[1].n, 0);
  assert.equal(scans[1].beams, 562);
  assert.equal(scans[1].x.length, 0);
});

test('other grids and finer resolution work without configuration', () => {
  // 30 Hz merge 1: 0.24 deg per point, twice the packets per revolution
  const fine = run(new pavo.Assembler(), makeSensor({ firingStep: 48, phase: 5, interval: 516 }), 64 * 4);
  assert.equal(fine[1].step, 24);
  assert.equal(fine[1].n, 1125);
  // 10 Hz merge 1: 0.08 deg per point, the densest setting
  const dense = run(new pavo.Assembler(), makeSensor({ firingStep: 16, phase: 3, interval: 533 }), 190 * 3);
  assert.equal(dense[1].step, 8);
  assert.equal(dense[1].n, 3375);
  assert.ok(fine[1].complete && dense[1].complete);
  // a different grid phase after a power cycle
  const shifted = run(new pavo.Assembler(), makeSensor({ phase: 95 }), 100);
  assert.equal(shifted[1].az[0], 4511);
});

test('lost packets are counted and the scan is still delivered', () => {
  const sensor = makeSensor();
  const a = new pavo.Assembler();
  const scans = [];
  for (let i = 0; i < 120; i++) {
    const buf = sensor.next();
    if (i >= 50 && i < 53) continue;                 // three packets vanish mid revolution
    const scan = a.add(buf, i * 0.001033);
    if (scan) scans.push(scan);
  }
  assert.equal(a.gaps, 1);
  const short = scans.filter((s) => s.seq > 0 && s.beams < 562);
  assert.equal(short.length, 1);
  assert.equal(short[0].beams, 562 - 72);
  assert.equal(short[0].n, 562 - 72);
  assert.equal(short[0].complete, false);
  assert.equal(scans.filter((s) => s.complete).length, scans.length - 1);
  // timing stays on the sensor clock across the hole
  const all = scans.map((s) => s.stamp);
  for (let i = 1; i < all.length; i++) assert.ok(all[i] - all[i - 1] > 0.03 && all[i] - all[i - 1] < 0.035);
});

test('stray datagrams are rejected and counted', () => {
  const a = new pavo.Assembler();
  const good = makeSensor().next();
  assert.equal(a.add(Buffer.from('eb90b0f15a5a5a5a', 'hex'), 0), null);
  assert.equal(a.add(Buffer.alloc(126), 0), null, 'right size, no FF 01 flags');
  const bad = Buffer.from(good);
  bad[50] = 0;                                        // flag of the sixth block
  assert.equal(pavo.isPacket(bad), false);
  a.add(bad, 0);
  assert.deepEqual([a.packets, a.badLength, a.badFlag], [0, 1, 2]);
  a.add(good, 0);
  assert.equal(a.packets, 1);
  const lax = new pavo.Assembler({ strict: false });
  lax.add(bad, 0);
  assert.equal(lax.packets, 1);
});

test('sensor clock: the hourly restart does not disturb the timestamps', () => {
  const sensor = makeSensor({ ticks: pavo.CLOCK_WRAP - 20 * 1033 - 500 });
  const a = new pavo.Assembler();
  let last = null, crossed = false, lastTicks = 0;
  for (let i = 0; i < 60; i++) {
    const buf = sensor.next();
    const ticks = buf.readUInt32LE(120);
    if (ticks < lastTicks) crossed = true;
    lastTicks = ticks;
    a.add(buf, 100 + i * 0.001033);
    if (last !== null) assert.ok(Math.abs(a.stamp - last - 0.001033) < 1e-9, 'step at packet ' + i);
    last = a.stamp;
  }
  assert.ok(crossed, 'the test did pass the restart');
  assert.ok(Math.abs(a.sensor - 59 * 0.001033) < 1e-9);
  assert.equal(a.trusted, true);
});

test('sensor clock: a 32-bit wrap is followed too', () => {
  const a = new pavo.Assembler();
  const sensor = makeSensor();
  const stamps = [];
  [4294967296 - 2066, 4294967296 - 1033, 0, 1033, 2066].forEach((ticks, i) => {
    const buf = sensor.next();
    buf.writeUInt32LE(ticks, 120);
    a.add(buf, 5 + i * 0.001033);
    stamps.push(a.stamp);
  });
  for (let i = 1; i < stamps.length; i++) assert.ok(Math.abs(stamps[i] - stamps[i - 1] - 0.001033) < 1e-9);
});

test('sensor clock: timestamps follow the sensor, not the bursty arrival', () => {
  const sensor = makeSensor();
  const a = new pavo.Assembler();
  const stamps = [];
  for (let i = 0; i < 300; i++) {
    // packets 100..199 are held back by the host and delivered together
    const now = i >= 100 && i < 200 ? 200 * 0.001033 : i * 0.001033;
    a.add(sensor.next(), 10 + now);
    stamps.push(a.stamp);
  }
  // Arrival jumps by 100 ms and stands still for 100 packets; the stamps keep the sensor's
  // pace. The only trace is the drift allowance (1 ms per second of host time): 0.1 ms here.
  for (let i = 1; i < stamps.length; i++) assert.ok(Math.abs(stamps[i] - stamps[i - 1] - 0.001033) < 0.00011, 'packet ' + i);
  assert.ok(Math.abs(stamps[299] - (10 + 299 * 0.001033)) < 1e-9, 'back on the original anchor afterwards');
  assert.equal(a.trusted, true);
});

test('sensor clock: a long silence or a sensor restart re-anchors to the host clock', () => {
  const a = new pavo.Assembler();
  const sensor = makeSensor();
  run(a, sensor, 50, 20);
  const buf = sensor.next();
  buf.writeUInt32LE(5, 120);                           // the sensor was power-cycled
  a.add(buf, 60);
  assert.equal(a.stamp, 60);
  assert.ok(Math.abs(a.offset - (60 - a.sensor)) < 1e-12);

  // the limit is 5 s of sensor clock: a 4 s hole is bridged by the sensor clock ...
  const b = new pavo.Assembler();
  const hole = makeSensor({ ticks: 0 });
  run(b, hole, 50, 20);
  const at = b.stamp;
  const p = hole.next();
  p.writeUInt32LE(p.readUInt32LE(120) + 4000000 - 1033, 120);
  b.add(p, 30);
  // (plus the drift allowance of 1 ms per second of host time, 10 ms here)
  assert.ok(b.stamp >= at + 4 && b.stamp < at + 4.011, 'the stamp is sensor time, not the arrival at 30');
  // ... a 6 s hole is not
  p.writeUInt32LE(p.readUInt32LE(120) + 6000000, 120);
  b.add(p, 40);
  assert.equal(b.stamp, 40);
  assert.equal(b.offset, 40 - b.sensor, 'anchored afresh');
  assert.equal(b.trusted, true, 'a restart is not a reason to distrust the clock');
});

test('sensor clock: a host clock that steps back re-anchors', () => {
  const a = new pavo.Assembler();
  const sensor = makeSensor();
  a.add(sensor.next(), 10);
  a.add(sensor.next(), 10.2);                          // a late packet: the anchor does not follow it
  assert.ok(Math.abs(a.stamp - 10.001033) < 0.001);
  a.add(sensor.next(), 10.15);                         // the host clock went back: start over
  assert.equal(a.offset, 10.15 - a.sensor);
  assert.equal(a.stamp, a.sensor + a.offset);
});

test('sensor clock: distrusted after 2 s of late packets, believed again after 10 s of normal ones', () => {
  const sensor = makeSensor();
  const a = new pavo.Assembler();
  const step = 0.001033;
  let i = 0, now = 0;
  // lag: how late packets arrive. The host clock never runs backwards, so after a late
  // spell the backlog arrives in one burst.
  const feed = (seconds, lag) => {
    const end = i + Math.round(seconds / step);
    for (; i < end; i++) { now = Math.max(now, 50 + i * step + lag); a.add(sensor.next(), now); }
  };
  feed(1, 0);
  assert.equal(a.trusted, true);
  feed(1.5, 0.5);
  assert.equal(a.trusted, true, 'not yet: late for under 2 s');
  feed(1, 0.5);
  assert.equal(a.trusted, false);
  assert.equal(a.stamp, now, 'arrival time is used while the clock is not believed');
  feed(9, 0);
  assert.equal(a.trusted, false);
  feed(2, 0);
  assert.equal(a.trusted, true);
  assert.ok(Math.abs(a.stamp - (50 + (i - 1) * step)) < 0.005);
});

test('reset forgets the stream but keeps the counters', () => {
  const a = new pavo.Assembler();
  const sensor = makeSensor();
  run(a, sensor, 20);
  a.reset();
  assert.equal(a.packets, 20);
  assert.equal(a.sensor, 0);
  for (let i = 0; i < 5; i++) sensor.next();           // packets missed while disconnected
  a.add(sensor.next(), 99);
  assert.equal(a.gaps, 0, 'the first packet after a reset is not a gap');
  assert.equal(a.stamp, 99);
});

test('toXY keeps the sensor frame of the Python tools; fromXY is its inverse', () => {
  // values of dist*sin(radians(az/100-180)), dist*cos(...) computed with Python
  const cases = [
    [18000, 2, 0, 2],
    [27000, 1.5, 1.5, 9.184850993605148e-17],
    [9000, 1.5, -1.5, 9.184850993605148e-17],
    [4536, 6.4, -4.5538283341394274, -4.496959806712634],
    [31464, 0.054, 0.038422926569301415, -0.03794309836913785],
  ];
  for (const [az, dist, x, y] of cases) {
    const p = pavo.toXY(az, dist);
    assert.ok(Math.abs(p.x - x) < 1e-12 && Math.abs(p.y - y) < 1e-12, 'az ' + az + ': ' + p.x + ', ' + p.y);
    const back = pavo.fromXY(p.x, p.y);
    assert.ok(Math.abs(back.az - az) < 1e-6 && Math.abs(back.dist - dist) < 1e-12);
  }
  const out = { x: 0, y: 0 };
  assert.equal(pavo.toXY(18000, 1, out), out);
  assert.equal(out.y, 1);
});

test('Recorder writes the PAVOREC1 layout and readRecording reads it back', () => {
  const file = path.join(tmpDir(), 'made', 'on', 'demand', 'a.pavo');
  const rec = new pavo.Recorder(file);
  const packets = allPackets.map((p) => hex(p.hex));
  packets.forEach((buf, i) => rec.write(buf, i * 0.25 + 0.001));
  rec.write(Buffer.from([1, 2, 3]), 9.5);                // other sizes are allowed by the format
  assert.equal(rec.packets, packets.length + 1);
  rec.close();
  rec.close();
  const bytes = fs.readFileSync(file);
  assert.equal(bytes.length, rec.bytes);
  assert.equal(bytes.length, 8 + packets.length * 136 + 13);
  assert.equal(bytes.subarray(0, 8).toString('latin1'), 'PAVOREC1');
  assert.equal(bytes.readDoubleLE(8), 0.001);             // struct "<dH"
  assert.equal(bytes.readUInt16LE(16), 126);
  assert.ok(bytes.subarray(18, 144).equals(packets[0]));
  const back = Array.from(pavo.readRecording(file));
  assert.equal(back.length, packets.length + 1);
  back.slice(0, -1).forEach((r, i) => {
    assert.equal(r.t, i * 0.25 + 0.001);
    assert.ok(r.data.equals(packets[i]));
  });
  assert.deepEqual(Array.from(back[back.length - 1].data), [1, 2, 3]);
});

test('Recorder stamps packets itself and flushes about once a second', () => {
  const file = path.join(tmpDir(), 'b.pavo');
  const rec = new pavo.Recorder(file);
  rec.write(Buffer.alloc(126, 1));
  rec.write(Buffer.alloc(126, 2));
  assert.equal(fs.statSync(file).size, 8, 'still in memory');
  rec.write(Buffer.alloc(126, 3), 1.5);
  assert.equal(fs.statSync(file).size, 8 + 3 * 136, 'on disk without close()');
  rec.close();
  const back = Array.from(pavo.readRecording(file));
  assert.ok(back[0].t >= 0 && back[0].t < 1 && back[1].t >= back[0].t);
  rec.write(Buffer.alloc(126), 2);                        // ignored after close
  assert.equal(fs.statSync(file).size, 8 + 3 * 136);
});

test('readRecording: large files, a truncated end and wrong files', () => {
  const dir = tmpDir();
  const file = path.join(dir, 'big.pavo');
  const rec = new pavo.Recorder(file);
  const count = 20000;                                    // 2.7 MB: several read chunks
  const buf = Buffer.alloc(126);
  for (let i = 0; i < count; i++) {
    buf.writeUInt32LE(i, 0);
    buf.writeUInt32LE(i ^ 0x5a5a5a5a, 122);
    rec.write(buf, i / 1000);
  }
  rec.close();
  let n = 0;
  const kept = [];
  for (const r of pavo.readRecording(file)) {
    assert.equal(r.data.length, 126);
    assert.equal(r.data.readUInt32LE(0), n);
    assert.equal(r.data.readUInt32LE(122), (n ^ 0x5a5a5a5a) >>> 0);
    assert.equal(r.t, n / 1000);
    if (n % 5000 === 0) kept.push(r);
    n++;
  }
  assert.equal(n, count);
  kept.forEach((r, i) => assert.equal(r.data.readUInt32LE(0), i * 5000, 'records stay valid after reading on'));

  // cut in the middle of the last record, then in the middle of a header: both are ignored
  const whole = fs.readFileSync(file);
  const cut = path.join(dir, 'cut.pavo');
  fs.writeFileSync(cut, whole.subarray(0, 8 + 136 * 3 + 70));
  assert.equal(Array.from(pavo.readRecording(cut)).length, 3);
  fs.writeFileSync(cut, whole.subarray(0, 8 + 136 * 3 + 4));
  assert.equal(Array.from(pavo.readRecording(cut)).length, 3);
  fs.writeFileSync(cut, whole.subarray(0, 8));
  assert.equal(Array.from(pavo.readRecording(cut)).length, 0);

  const wrong = path.join(dir, 'wrong.pavo');
  fs.writeFileSync(wrong, 'not a recording at all');
  assert.throws(() => Array.from(pavo.readRecording(wrong)), /not a PAVO recording/);
  fs.writeFileSync(wrong, 'PAVO');
  assert.throws(() => Array.from(pavo.readRecording(wrong)), /not a PAVO recording/);
  // stopping early closes the file (on Windows the delete in cleanup would fail otherwise)
  for (const r of pavo.readRecording(file)) { assert.ok(r); break; }
});

test('recordedScans replays a recording through the Assembler', () => {
  const file = path.join(tmpDir(), 'c.pavo');
  const rec = new pavo.Recorder(file);
  const sensor = makeSensor();
  for (let i = 0; i < 200; i++) rec.write(sensor.next(), i * 0.001033);
  rec.close();
  const scans = Array.from(pavo.recordedScans(file));
  assert.ok(scans.length >= 5);
  assert.equal(scans[2].n, 562);
  assert.ok(Math.abs(scans[3].stamp - scans[2].stamp - 0.032281) < 2e-3);
});

// ---------------------------------------------------------------------------------------
// Cross-checks against the Python tools. Skipped where they are not installed.

function findPython() {
  if (!fs.existsSync(path.join(TOOLS, 'feed.py'))) return null;
  for (const exe of ['python3', 'python']) {
    const r = spawnSync(exe, ['-c', 'import sys; print(sys.version_info[0])'], { encoding: 'utf8' });
    if (r.status === 0 && r.stdout.trim() === '3') return exe;
  }
  return null;
}
const python = findPython();

function runPython(code, args) {
  // -B: leave no bytecode files behind in the tools directory
  const r = spawnSync(python, ['-B', '-c', 'import sys\nsys.path.insert(0, sys.argv[1])\n' + code, TOOLS].concat(args), { encoding: 'utf8', maxBuffer: 1 << 26 });
  assert.equal(r.status, 0, r.stderr);
  return r.stdout;
}

test('Python read_recording reads a Recorder file', { skip: !python && 'Python tools not found' }, () => {
  const file = path.join(tmpDir(), 'from-node.pavo');
  const rec = new pavo.Recorder(file);
  const sensor = makeSensor({ range: (az) => 0.5 + az / 9000 });
  const sent = [];
  for (let i = 0; i < 100; i++) {
    const buf = sensor.next();
    const stamp = i * 0.001033 + 1 / 3;
    sent.push([stamp, buf.toString('hex')]);
    rec.write(buf, stamp);
  }
  rec.close();
  const out = runPython([
    'import json',
    'from feed import read_recording, recorded_frames',
    'print(json.dumps([[s, d.hex()] for s, d in read_recording(sys.argv[2])]))',
    'print(json.dumps([[s, f] for s, f in recorded_frames(sys.argv[2])]))',
  ].join('\n'), [file]).split('\n');
  assert.deepEqual(JSON.parse(out[0]), sent);
  // and the Python Assembler sees the same frames at the same times as ours
  const frames = JSON.parse(out[1]);
  const scans = Array.from(pavo.recordedScans(file, { earlyClose: false }));
  assert.ok(frames.length >= 2);
  assert.deepEqual(scans.map((s) => [s.stamp, pavo.scanPoints(s)]), frames);
});

test('readRecording reads a file written by the Python tools', { skip: !python && 'Python tools not found' }, () => {
  const file = path.join(tmpDir(), 'from-python.pavo');
  // written the way feed.py Feed.run() writes: MAGIC, then RECORD.pack(stamp, len) + data
  const out = runPython([
    'import json, random',
    'from feed import MAGIC, RECORD',
    'random.seed(7)',
    'rows = []',
    'with open(sys.argv[2], "wb") as f:',
    '    f.write(MAGIC)',
    '    for i in range(300):',
    '        data = bytes(random.randrange(256) for _ in range(126))',
    '        stamp = i * 0.00103 + random.random() * 1e-4',
    '        f.write(RECORD.pack(stamp, len(data)) + data)',
    '        rows.append([stamp, data.hex()])',
    'print(json.dumps(rows))',
  ].join('\n'), [file]);
  const rows = JSON.parse(out);
  const back = Array.from(pavo.readRecording(file)).map((r) => [r.t, r.data.toString('hex')]);
  assert.equal(back.length, 300);
  assert.deepEqual(back, rows);
});

// Numbers obtained by running the Python tools over the reference recording:
// feed.recorded_frames() for frames and stamps, receiver.parse() for the points.
// The hashes cover every value as binary: stamp float64 + count uint32 per frame, then
// azimuth uint16, distance float64, intensity uint8 per point, all little-endian.
const EXPECTED = {
  packets: 145033,
  frames: 4643,
  points: 2332765,
  firstStamp: 0.04537609999533743,
  lastStamp: 150.47604691690398,
  scanRate: 30.858068868481254,          // (frames - 1) / (last stamp - first stamp); lower than the motor speed because the host lost packets
  medianPeriod: 0.032031736279122924,    // 31.2 revolutions per second
  framesSha256: '06f2941dcd5e3385c9e0089973b896c57e7553369e854c6409c37eb6322d1256',
  parseSha256: '978ae807fcee4ed78edfbb0f2c009a4fc0df4405aaabe92241bf6d485936bfe5',
  sensor: 150.49056099993416,
  offset: -0.001099099966296535,
  finalStamp: 150.48946189996786,
  completeScans: 4639,                   // revolutions with all 562 directions of the field of view
  gaps: 3,                               // places where the azimuth sequence breaks (lost packets)
};

test('whole reference recording matches the Python tools', { skip: !fs.existsSync(REFERENCE) && 'reference recording not found' }, () => {
  const frameHash = crypto.createHash('sha256');
  const parseHash = crypto.createHash('sha256');
  const wrap = new pavo.Assembler({ earlyClose: false });
  const early = new pavo.Assembler();
  const holder = pavo.createPacket();
  const pointBytes = Buffer.alloc(24 * 11);
  const encoded = Buffer.alloc(126);
  const stamps = [];
  const pending = [];        // early-close scans waiting for their wrap-close twin
  let packets = 0, points = 0, compared = 0, complete = 0;

  for (const { t, data } of pavo.readRecording(REFERENCE)) {
    packets++;
    const p = pavo.parsePacket(data, holder);
    for (let k = 0, o = 0; k < 24; k++, o += 11) {
      pointBytes.writeUInt16LE(p.az[k], o);
      pointBytes.writeDoubleLE(p.dist[k], o + 2);
      pointBytes[o + 10] = p.intensity[k];
    }
    parseHash.update(pointBytes);
    if (!pavo.encodePacket(p, encoded).equals(data)) assert.fail('packet ' + packets + ' does not survive parse and encode');

    const e = early.add(data, t);
    if (e) pending.push(e);
    const s = wrap.add(data, t);
    if (!s) continue;
    stamps.push(s.stamp);
    points += s.n;
    if (s.complete) { complete++; assert.equal(s.beams, 562); }
    const b = Buffer.alloc(12 + 11 * s.n);
    b.writeDoubleLE(s.stamp, 0);
    b.writeUInt32LE(s.n, 8);
    for (let i = 0, o = 12; i < s.n; i++, o += 11) {
      b.writeUInt16LE(s.az[i], o);
      b.writeDoubleLE(s.dist[i], o + 2);
      b[o + 10] = s.intensity[i];
    }
    frameHash.update(b);
    // the early-close scan of the same revolution holds the same points and was ready first
    const twin = pending.shift();
    if (!twin || twin.n !== s.n || twin.stamp > s.stamp) assert.fail('early-close scan ' + s.seq + ' differs');
    for (let i = 0; i < s.n; i++) {
      if (twin.az[i] !== s.az[i] || twin.dist[i] !== s.dist[i] || twin.intensity[i] !== s.intensity[i] || twin.time[i] !== s.time[i]) {
        assert.fail('early-close scan ' + s.seq + ' differs at point ' + i);
      }
    }
    compared++;
  }

  const frames = stamps.length;
  const periods = stamps.slice(1).map((s, i) => s - stamps[i]).sort((a, b) => a - b);
  const mid = periods.length >> 1;
  const medianPeriod = periods.length % 2 ? periods[mid] : (periods[mid - 1] + periods[mid]) / 2;
  assert.equal(packets, EXPECTED.packets);
  assert.equal(frames, EXPECTED.frames);
  assert.equal(compared, EXPECTED.frames);
  assert.equal(points, EXPECTED.points);
  assert.equal(stamps[0], EXPECTED.firstStamp);
  assert.equal(stamps[frames - 1], EXPECTED.lastStamp);
  assert.equal((frames - 1) / (stamps[frames - 1] - stamps[0]), EXPECTED.scanRate);
  assert.equal(medianPeriod, EXPECTED.medianPeriod);
  assert.equal(parseHash.digest('hex'), EXPECTED.parseSha256);
  assert.equal(frameHash.digest('hex'), EXPECTED.framesSha256);
  assert.equal(wrap.sensor, EXPECTED.sensor);
  assert.equal(wrap.offset, EXPECTED.offset);
  assert.equal(wrap.stamp, EXPECTED.finalStamp);
  assert.equal(wrap.trusted, true);
  assert.equal(wrap.badLength + wrap.badFlag, 0);
  assert.equal(complete, EXPECTED.completeScans);
  assert.equal(wrap.gaps, EXPECTED.gaps);
  assert.equal(early.gaps, EXPECTED.gaps);
});
