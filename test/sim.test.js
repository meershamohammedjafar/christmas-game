'use strict';
// Tests for the sensor simulator (lidar/sim.js) and its command line (tools/pavo-sim.js).
// The simulator stands in for the hardware, so these tests pin down that its packets, its
// timing and its geometry are what they claim to be. Expected values are worked out here from
// first principles (or were measured on the real recording), never taken from the simulator.
const test = require('node:test');
const assert = require('node:assert/strict');
const crypto = require('crypto');
const dgram = require('dgram');
const fs = require('fs');
const http = require('http');
const os = require('os');
const path = require('path');
const { spawn, spawnSync } = require('child_process');

const pavo = require('../lidar/pavo.js');
const { Simulator, BEAMS, MODELS } = require('../lidar/sim.js');
const tool = require('../tools/pavo-sim.js');

const DEG = Math.PI / 180;
const CLI = path.resolve(__dirname, '..', 'tools', 'pavo-sim.js');
// Measured on the reference recording by the sensor's own clock: 32.2735 ms per revolution
// (30.985 per second), 750 points per revolution, so 1032.75 microseconds per 24-point packet.
const REAL = { revHz: 30.985, pointsPerRev: 750, step: 48, beams: 562, packetMicros: 1032.75, packetsPerRev: 31.25 };

// The tests of packets, timing and ray geometry below were worked out for the first assumed
// world (10 m x 4 m wall, sensor above the top edge): they keep using it by name. The venue
// world that is now the default has its own section further down.
// A scene with nothing uncertain in it: thin beam, no noise, floor only.
const CLEAN = { world: 'top10x4', beam: 'ideal', noise: false, shake: false, background: 'open', scanner: { periodJitter: 0, tickJitter: 0 } };

const tmpDirs = [];
process.on('exit', () => { for (const dir of tmpDirs) fs.rmSync(dir, { recursive: true, force: true }); });
function tmpDir() {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'pavo-sim-test-'));
  tmpDirs.push(dir);
  return dir;
}

function scansUntil(sim, until) {
  const scans = [];
  sim.run(until, (s) => scans.push(s));
  return scans;
}

function median(list) {
  const s = Array.from(list).sort((a, b) => a - b);
  return s[s.length >> 1];
}

// The grid azimuth closest to a wanted one.
function onGrid(az, phase, step) {
  return phase + step * Math.round((az - phase) / step);
}

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

function request(method, url, body) {
  return new Promise((resolve, reject) => {
    const req = http.request(url, { method, headers: { 'content-type': 'application/json' } }, (res) => {
      let text = '';
      res.setEncoding('utf8');
      res.on('data', (c) => { text += c; });
      res.on('end', () => {
        try { resolve({ status: res.statusCode, body: JSON.parse(text) }); } catch (e) { resolve({ status: res.statusCode, body: text }); }
      });
    });
    req.on('error', reject);
    req.end(body === undefined ? undefined : JSON.stringify(body));
  });
}

// A UDP socket on a free local port that keeps what it receives.
function listener() {
  return new Promise((resolve) => {
    const sock = dgram.createSocket('udp4');
    const got = [];
    sock.on('message', (buf, from) => got.push({ at: pavo.monotonic(), buf, from }));
    sock.bind(0, '127.0.0.1', () => resolve({ sock, got, port: sock.address().port }));
  });
}

// ---------------------------------------------------------------------------------------
// Packets

test('packets are real PAVO packets and parse back to the points that were generated', () => {
  const sim = new Simulator({ world: 'top10x4', seed: 4, crowd: 30 });
  sim.throwBall({ u: 0.3, v: 0.6, at: 0.4 });
  sim.hold({ u: 0.7, v: 0.8, at: 0.1, seconds: 1 });
  const holder = pavo.createPacket();
  let lastTicks = null, halfBlind = 0, valid = 0, empty = 0;
  const deltas = [];
  for (let n = 0; n < 2000; n++) {
    const p = sim.nextPacket();
    assert.equal(p.buf.length, pavo.PACKET_SIZE);
    assert.ok(pavo.isPacket(p.buf), 'FF 01 flag in all twelve blocks');
    assert.equal(p.buf[124], 0x37);
    assert.equal(p.buf[125], 0x22);
    const parsed = pavo.parsePacket(p.buf, holder);
    for (let k = 0; k < pavo.POINTS; k++) {
      assert.equal(parsed.az[k], p.az[k], 'azimuth of point ' + k);
      assert.ok(Math.abs(parsed.dist[k] - p.dist[k]) <= 0.001 + 1e-9, 'distance within the 2 mm rounding');
      assert.equal(parsed.intensity[k], p.intensity[k]);
      const inView = p.az[k] >= pavo.FOV_MIN && p.az[k] <= pavo.FOV_MAX;
      if (!inView) assert.equal(parsed.dist[k], 0, 'the blind sector is sent as zeros');
      // A no-return is distance 0 with intensity 0; never one without the other.
      assert.equal(parsed.dist[k] > 0, parsed.intensity[k] > 0);
      if (parsed.dist[k] > 0) valid++; else if (inView) empty++;
      assert.ok(p.times[k] <= p.t);
    }
    // A firing whose first point is outside the view and whose second is inside it.
    for (let i = 0; i < pavo.FIRINGS; i++) if (p.az[2 * i] < pavo.FOV_MIN && p.az[2 * i + 1] >= pavo.FOV_MIN && parsed.dist[2 * i + 1] > 0) halfBlind++;
    assert.equal(parsed.ticks, p.ticks);
    if (lastTicks !== null) deltas.push(parsed.ticks - lastTicks);
    lastTicks = parsed.ticks;
  }
  assert.ok(valid > 20000 && empty > 1000, 'the scene has returns and no-returns (' + valid + ', ' + empty + ')');
  assert.ok(halfBlind > 30, 'the field-of-view limit applies per point, not per firing');
  const mean = deltas.reduce((a, b) => a + b, 0) / deltas.length;
  assert.ok(Math.abs(mean - REAL.packetMicros) < 1.5, 'packet clock step ' + mean + ' us, real ' + REAL.packetMicros);
  assert.ok(Math.min(...deltas) > 1000 && Math.max(...deltas) < 1065, 'steps stay close to the real 1023..1044 us');
});

test('scan rate, points per scan, azimuth step and grid match the real sensor', () => {
  const sim = new Simulator({ world: 'top10x4', seed: 2 });
  const scans = [];
  const packetsPerRev = [];
  let count = 0, lastAz = -1;
  const until = 20;
  while (sim.nextPacketTime() <= until) {
    const p = sim.nextPacket();
    if (p.az[0] < lastAz) { packetsPerRev.push(count); count = 0; }
    lastAz = p.az[0];
    count++;
    const scan = sim._assembler.add(p.buf, p.t);
    if (scan) scans.push(scan);
  }
  const full = scans.slice(1);
  assert.ok(full.every((s) => s.complete && s.step === REAL.step), 'every scan complete with a 0.48 deg step');
  assert.ok(full.every((s) => s.beams === REAL.beams), '562 directions in view per revolution');
  const rate = (full.length - 1) / (full[full.length - 1].stamp - full[0].stamp);
  assert.ok(Math.abs(rate / REAL.revHz - 1) < 0.002, 'scan rate ' + rate);
  // The fixed grid of the recording: 72 + 48 k hundredths of a degree.
  for (const s of full.slice(0, 5)) for (let i = 0; i < s.n; i++) assert.equal((s.az[i] - 72) % 48, 0);
  // 375 firings per revolution in packets of 12: 31 packets three times out of four, else 32.
  packetsPerRev.shift();
  assert.ok(packetsPerRev.every((n) => n === 31 || n === 32));
  const meanPackets = packetsPerRev.reduce((a, b) => a + b, 0) / packetsPerRev.length;
  assert.ok(Math.abs(meanPackets - REAL.packetsPerRev) < 0.01, 'packets per revolution ' + meanPackets);
  assert.ok(Math.abs(sim.packets / sim.time - REAL.revHz * REAL.packetsPerRev) < 2, 'about 968 packets per second');
  // The revolution time wanders a little, as measured (0.06 ms of 32.27 ms). Taken from one
  // direction's firing times: scan.stamp moves in whole packets.
  const periods = [];
  const timeOf = (s) => { for (let i = 0; i < s.n; i++) if (s.az[i] === 18024) return s.time[i]; return NaN; };
  for (let i = 1; i < full.length; i++) { const d = timeOf(full[i]) - timeOf(full[i - 1]); if (d === d) periods.push(d); }
  assert.ok(periods.length > 500);
  const mean = periods.reduce((a, b) => a + b, 0) / periods.length;
  const sd = Math.sqrt(periods.reduce((a, b) => a + (b - mean) * (b - mean), 0) / periods.length);
  assert.ok(sd > 0.00003 && sd < 0.0002, 'revolution time spread ' + sd);
});

test('merge 1 gives the 0.24 degree setting; a random or drifting grid still assembles', () => {
  const fine = new Simulator({ world: 'top10x4', seed: 2, scanner: { pointsPerRev: 1500 } });
  const a = scansUntil(fine, 1).slice(1);
  assert.ok(a.length >= 29);
  assert.ok(a.every((s) => s.step === 24 && s.beams === 1125 && s.complete));
  assert.ok(Math.abs(fine.packets / fine.time - 2 * REAL.revHz * REAL.packetsPerRev) < 4, 'twice the packet rate');

  const one = new Simulator({ world: 'top10x4', seed: 5, scanner: { gridPhase: 'random' } });
  const two = new Simulator({ world: 'top10x4', seed: 6, scanner: { gridPhase: 'random' } });
  const s1 = scansUntil(one, 0.3)[3], s2 = scansUntil(two, 0.3)[3];
  assert.ok(s1.complete && s2.complete);
  assert.notEqual(s1.az[0] % 48, s2.az[0] % 48, 'different seeds, different grid phase');

  const drift = new Simulator({ world: 'top10x4', seed: 2, scanner: { gridDrift: 7 } });
  const d = scansUntil(drift, 1).slice(1);
  assert.ok(d.length >= 29 && d.every((s) => s.complete && s.beams >= 562), 'a drifting grid gives complete scans');
  assert.equal((d[5].az[10] - d[4].az[10] + 48) % 48, 7, 'the azimuth set moves by 0.07 degrees per scan');
  assert.ok(d.every((s, i) => i === 0 || s.rev === d[i - 1].rev + 1), 'one scan per revolution');
  assert.throws(() => new Simulator({ world: 'top10x4', scanner: { pointsPerRev: 700 } }), /pointsPerRev/);
});

test('the sensor clock restarts after one hour like the real one', () => {
  // Start 0.2 s before the hour is full.
  const sim = new Simulator({ world: 'top10x4', seed: 1, scanner: { clockStart: pavo.CLOCK_WRAP - 200000 } });
  let wrapped = false, last = -1;
  const stamps = [];
  while (sim.nextPacketTime() <= 1) {
    const p = sim.nextPacket();
    assert.ok(p.ticks >= 0 && p.ticks < pavo.CLOCK_WRAP);
    if (p.ticks < last) wrapped = true;
    last = p.ticks;
    const scan = sim._assembler.add(p.buf, p.t);
    if (scan) stamps.push(scan.stamp);
  }
  assert.ok(wrapped, 'the clock went back to zero');
  assert.ok(sim._assembler.trusted);
  for (let i = 2; i < stamps.length; i++) assert.ok(Math.abs(stamps[i] - stamps[i - 1] - 1 / REAL.revHz) < 0.001, 'scan times stay continuous across the restart');
});

// ---------------------------------------------------------------------------------------
// Static world

test('a static world gives stable ranges with the stated noise', () => {
  // A flat surface 1 m in front of the sensor, and the floor 4.35 m below it.
  const near = new Simulator({ world: 'top10x4', seed: 9, shake: false, background: { segments: [{ ax: 3, ay: 0.75, bx: 7, by: 0.75, reflect: 0.5 }] } });
  const far = new Simulator({ world: 'top10x4', seed: 9, shake: false, background: 'open' });
  const cases = [
    { sim: near, depth: 1.0, sd: [3.1, 3.9] },      // 3 mm + 0.4 mm per metre, plus the 2 mm rounding
    { sim: far, depth: 4.35, sd: [4.4, 5.8] },      // grows with range
  ];
  for (const c of cases) {
    const scans = scansUntil(c.sim, 13).slice(1);
    const bins = new Map();
    for (const s of scans) {
      for (let i = 0; i < s.n; i++) {
        if (Math.abs(s.az[i] - 18000) > 1000) continue;          // within 10 degrees of straight ahead
        if (!bins.has(s.az[i])) bins.set(s.az[i], []);
        bins.get(s.az[i]).push(s.dist[i]);
      }
    }
    assert.ok(bins.size >= 40);
    const sds = [];
    for (const [az, list] of bins) {
      assert.ok(list.length / scans.length > 0.99, 'a smooth surface returns in over 99 % of scans');
      const mean = list.reduce((a, b) => a + b, 0) / list.length;
      const expected = c.depth / Math.cos((az / 100 - 180) * DEG);
      assert.ok(Math.abs(mean - expected) < 0.0015, 'mean range ' + mean + ' at ' + az + ', geometry says ' + expected);
      sds.push(1000 * Math.sqrt(list.reduce((a, b) => a + (b - mean) * (b - mean), 0) / list.length));
    }
    const sd = median(sds);
    assert.ok(sd > c.sd[0] && sd < c.sd[1], 'range spread ' + sd.toFixed(2) + ' mm at ' + c.depth + ' m');
  }
});

test('without noise the empty scene repeats exactly and the floor is where geometry puts it', () => {
  const sim = new Simulator(CLEAN);
  const scans = scansUntil(sim, 0.4).slice(1);
  const first = scans[0];
  for (const s of scans) {
    assert.equal(s.n, first.n);
    assert.deepEqual(Array.from(s.dist), Array.from(first.dist));
  }
  // Sensor 0.25 m above the top edge, floor 0.10 m below the 4 m wall: 4.35 m straight down.
  for (let i = 0; i < first.n; i++) {
    const a = (first.az[i] / 100 - 180) * DEG;
    if (Math.abs(a) > 50 * DEG) continue;
    assert.ok(Math.abs(first.dist[i] - 4.35 / Math.cos(a)) <= 0.0011);
    const wall = sim.sensorToWall(first.x[i], first.y[i]);
    assert.ok(Math.abs(wall.y - 4.1) < 0.002, 'floor line 10 cm below the bottom edge');
  }
});

test('the default mall scene has a floor, a pillar, a ceiling and directions with no return', () => {
  const sim = new Simulator({ world: 'top10x4', seed: 3 });
  const s = scansUntil(sim, 0.3)[4];
  assert.ok(s.n > 300 && s.n < REAL.beams, s.n + ' of 562 directions return');
  let floor = 0, pillar = 0, ceiling = 0;
  for (let i = 0; i < s.n; i++) {
    const w = sim.sensorToWall(s.x[i], s.y[i]);
    if (Math.abs(w.y - 4.1) < 0.05 && w.x > 0 && w.x < 10) floor++;
    if (Math.abs(w.x + 0.3) < 0.05 && w.y > -0.8 && w.y < 4.1) pillar++;
    if (Math.abs(w.y + 3.2) < 0.05) ceiling++;
    assert.ok(s.intensity[i] >= 3 && s.intensity[i] <= 30, 'intensities stay in the range the recording shows');
  }
  assert.ok(floor > 150 && pillar > 50 && ceiling > 30, [floor, pillar, ceiling].join(' '));
});

// ---------------------------------------------------------------------------------------
// Sensor pose

test('sensor pose: yaw and mirror map a wall point to the expected sensor coordinates', () => {
  // Sensor at (5, -0.25). The wall point 2 m straight below it is (5, 1.75).
  // Yaw 30 deg swings the sensor's front towards +X, so that point lies 30 deg off the front,
  // on the -X side: x = -2 sin 30 = -1, y = 2 cos 30 = 1.732. Mirrored, x changes sign.
  const plain = new Simulator(Object.assign({}, CLEAN, { sensor: { yawDeg: 30 } }));
  const mirrored = new Simulator(Object.assign({}, CLEAN, { sensor: { yawDeg: 30, mirror: true } }));
  const p = plain.wallToSensor(5, 1.75), m = mirrored.wallToSensor(5, 1.75);
  assert.ok(Math.abs(p.x + 1) < 1e-9 && Math.abs(p.y - Math.sqrt(3)) < 1e-9);
  assert.ok(Math.abs(m.x - 1) < 1e-9 && Math.abs(m.y - Math.sqrt(3)) < 1e-9);
  assert.ok(Math.abs(p.az - 15000) < 1e-6 && Math.abs(m.az - 21000) < 1e-6, 'azimuth 150 and 210 degrees');
  assert.ok(Math.abs(p.dist - 2) < 1e-9);
  // 3 m to the right at the sensor's height: x = 3 cos 30, y = 3 sin 30.
  const q = plain.wallToSensor(8, -0.25);
  assert.ok(Math.abs(q.x - 3 * Math.cos(30 * DEG)) < 1e-9 && Math.abs(q.y - 1.5) < 1e-9);
  // Without yaw or mirror the sensor frame is the wall frame moved to the sensor.
  const straight = new Simulator(CLEAN).wallToSensor(7, 3);
  assert.ok(Math.abs(straight.x - 2) < 1e-9 && Math.abs(straight.y - 3.25) < 1e-9);
  // And back.
  const back = mirrored.sensorToWall(m.x, m.y);
  assert.ok(Math.abs(back.x - 5) < 1e-9 && Math.abs(back.y - 1.75) < 1e-9 && Math.abs(back.u - 0.5) < 1e-9);

  // The same in the data: a 10 cm pole end held on that wall point shows up at those coordinates.
  for (const sim of [plain, mirrored]) {
    const want = sim.wallToSensor(5, 1.75);
    sim.hold({ x: 5, y: 1.75, probe: 'cylinder', diameter: 0.10, aimSd: 0, tremor: 0, tiltDeg: 0, at: 0 });
    const s = scansUntil(sim, 0.6).pop();
    let n = 0, sx = 0, sy = 0;
    for (let i = 0; i < s.n; i++) if (s.dist[i] < 2.5 && Math.abs(s.az[i] - want.az) < 500) { n++; sx += s.x[i]; sy += s.y[i]; }
    assert.ok(n >= 3, 'the pole is seen by ' + n + ' beams');
    // The beams land on the near side of the pole: up to one radius short of its centre.
    assert.ok(Math.abs(sx / n - want.x) < 0.03 && Math.abs(sy / n - want.y) < 0.06, 'pole seen at ' + sx / n + ', ' + sy / n);
  }
});

test('plane tilt moves the plane off the wall as geometry says; a plane leaning into the wall loses the floor', () => {
  const tilted = new Simulator(Object.assign({}, CLEAN, { plane: { offset: 0.10, pitchDeg: 1, rollDeg: 0.5 } }));
  // 4.25 m below the sensor the pitch adds 4.25 tan(1 deg); 5 m to the right the roll adds 5 tan(0.5 deg).
  assert.ok(Math.abs(tilted.planeOffsetAt(5, 4) - (0.10 + 4.25 * Math.tan(1 * DEG))) < 0.0005);
  assert.ok(Math.abs(tilted.planeOffsetAt(10, -0.25) - (0.10 + 5 * Math.tan(0.5 * DEG))) < 0.0005);
  assert.ok(Math.abs(tilted.planeOffsetAt(5, -0.25) - 0.10) < 1e-12);

  const level = scansUntil(new Simulator(CLEAN), 0.2).pop();
  const into = scansUntil(new Simulator(Object.assign({}, CLEAN, { plane: { offset: 0.10, pitchDeg: -2 } })), 0.2).pop();
  const down = (s) => { for (let i = 0; i < s.n; i++) if (s.az[i] === 17976) return s.dist[i]; return 0; };
  assert.ok(Math.abs(down(level) - 4.35) < 0.002);
  // Leaning 2 degrees into the wall the beam meets the LED face 2.86 m down and never reaches the floor.
  assert.ok(down(into) < 3.2, 'straight down reads ' + down(into));
});

// ---------------------------------------------------------------------------------------
// Balls

test('a ball in the plane returns the geometrically right ranges', () => {
  const sim = new Simulator(CLEAN);
  const R = 0.075, lift = 0.03;
  // Centre 3 cm further from the wall than the plane: the plane cuts a circle of radius sqrt(R^2 - 3 cm^2).
  sim.restBall({ x: 6.2, y: 2.3, z: 0.10 + lift, diameter: 2 * R });
  const centre = { x: 6.2 - 5, y: 2.3 + 0.25 };           // sensor frame: no yaw, sensor at (5, -0.25)
  const range = Math.hypot(centre.x, centre.y);
  const azimuth = (Math.atan2(centre.x, centre.y) / DEG + 180) * 100;
  const r = Math.sqrt(R * R - lift * lift);
  const s = scansUntil(sim, 0.2).pop();
  let on = 0;
  for (let i = 0; i < s.n; i++) {
    const delta = (s.az[i] - azimuth) / 100 * DEG;
    if (Math.abs(delta) > 10 * DEG) continue;
    const miss = range * Math.sin(Math.abs(delta));
    if (miss < r) {
      // Ray against circle: along the ray to the closest approach, minus the half chord.
      const expected = range * Math.cos(delta) - Math.sqrt(r * r - miss * miss);
      assert.ok(Math.abs(s.dist[i] - expected) <= 0.0011, 'beam at ' + s.az[i] + ': ' + s.dist[i] + ', expected ' + expected);
      on++;
    } else {
      const a = (s.az[i] / 100 - 180) * DEG;
      assert.ok(Math.abs(s.dist[i] - 4.35 / Math.cos(a)) <= 0.0011, 'beams that miss the ball reach the floor');
    }
  }
  // Angular width of the circle over the 0.48 degree step: 5.8, so 5 or 6 beams.
  assert.ok(on === 5 || on === 6, on + ' beams on the ball');
});

// A fast small ball that crosses the plane within about 3 ms, thrown straight at a point 3 m
// from the sensor. `lead` is the time from the beam's visit of that direction to wall contact.
function fastBall(lead) {
  const sim = new Simulator(Object.assign({}, CLEAN, { gravity: 0 }));
  const R = 0.035, speed = 25, offset = 0.10;
  // A grid direction near 20 degrees off straight down, 3 m out.
  const az = onGrid(20000, 72, 48);
  const at = pavo.toXY(az, 3);
  const wall = sim.sensorToWall(at.x, at.y);
  const visit = sim.nextVisit(az, 1.0);
  const truth = sim.throwBall({ x: wall.x, y: wall.y, at: visit + lead, speed, diameter: 2 * R, restitution: 0.5, contact: 0.004 });
  const scans = scansUntil(sim, visit + 0.5);
  return { sim, truth, scans, az, visit, R, speed, offset };
}

test('a ball that passes between two visits of the beam produces no points', () => {
  // Contact 16 ms after the visit: the ball enters the plane 4 ms before contact and has left
  // it again 12 ms after, so both the visit before and the one 32 ms later find nothing.
  const { truth, scans, az } = fastBall(0.016);
  // The plane (10 cm out) is further from the wall than the 7 cm ball is wide, so the ball
  // passes it twice: from d/v = 4 ms to (d-2R)/v = 1.2 ms before contact, and, after 4 ms on
  // the wall, from (d-2R)/(e v) = 2.4 ms to d/(e v) = 8 ms after leaving it.
  assert.equal(truth.inPlane.length, 2);
  assert.ok(Math.abs(truth.inPlane[0][0] - (truth.tContact - 0.004)) < 0.0003);
  assert.ok(Math.abs(truth.inPlane[0][1] - (truth.tContact - 0.0012)) < 0.0003);
  assert.ok(Math.abs(truth.inPlane[1][0] - (truth.tContact + 0.004 + 0.0024)) < 0.0003);
  assert.ok(Math.abs(truth.inPlane[1][1] - (truth.tContact + 0.004 + 0.008)) < 0.0003);
  assert.equal(truth.seen, false);
  assert.equal(truth.sightings.length, 0);
  assert.equal(truth.beamVisits, 0);
  // And the data agrees: that direction reads the floor in every scan.
  const floor = 4.35 / Math.cos((az / 100 - 180) * DEG);
  for (const s of scans.slice(1)) {
    for (let i = 0; i < s.n; i++) if (Math.abs(s.az[i] - az) <= 480) assert.ok(s.dist[i] > floor - 0.2, 'no short range near ' + az);
  }
});

test('a ball that is in the plane when the beam comes by produces the right points, once', () => {
  // The centre crosses the plane (d - R)/v = 2.6 ms before contact. Put that moment on the visit.
  const { truth, scans, az, visit, R, speed } = fastBall((0.10 - 0.035) / 25);
  assert.equal(truth.seen, true);
  assert.equal(truth.sightings.length, 1, 'seen in exactly one revolution');
  const sight = truth.sightings[0];
  assert.equal(sight.points, 3);
  assert.equal(sight.azMin, az - 48);
  assert.equal(sight.azMax, az + 48);
  assert.ok(Math.abs(sight.tFirst - (visit - (1 / REAL.revHz) / 750)) < 2e-6, 'first point one firing before the visit');
  const hit = scans.filter((s) => s.rev === sight.rev);
  assert.equal(hit.length, 1);
  const s = hit[0];
  const pointDt = (1 / REAL.revHz) / 750;
  let checked = 0;
  for (let i = 0; i < s.n; i++) {
    const k = (s.az[i] - az) / 48;
    if (Math.abs(k) > 3) continue;
    // Each neighbour fires 43 us later, by when the ball has moved on 1 mm: the circle the
    // plane cuts out of it has shrunk a little.
    const h = speed * k * pointDt;
    const delta = k * 0.48 * DEG;
    const miss = 3 * Math.sin(Math.abs(delta));
    const half2 = R * R - h * h - miss * miss;
    if (half2 > 0) {
      const expected = 3 * Math.cos(delta) - Math.sqrt(half2);
      assert.ok(Math.abs(s.dist[i] - expected) <= 0.0011, 'beam ' + k + ': ' + s.dist[i] + ', expected ' + expected);
      assert.ok(Math.abs(s.time[i] - (visit + k * pointDt)) < 5e-6, 'point time is its firing time');
      checked++;
    } else {
      assert.ok(s.dist[i] > 4.3, 'beam ' + k + ' misses the ball');
    }
  }
  assert.equal(checked, 3);
  // The revolutions before and after do not see it.
  for (const other of scans) {
    if (other.rev === sight.rev || other.seq === 0) continue;
    for (let i = 0; i < other.n; i++) if (Math.abs(other.az[i] - az) <= 480) assert.ok(other.dist[i] > 4.3);
  }
  // The sighting's position is the mean of those three surface points.
  assert.ok(Math.hypot(sight.x - pavo.toXY(az, 3 - R).x, sight.y - pavo.toXY(az, 3 - R).y) < 0.01);
});

test('on the wall the ball is squashed: half-way through the contact its centre is closest', () => {
  // 15 cm ball at 10 m/s, 10 ms on the wall: it would press in v t / pi = 3.2 cm, limited to
  // 0.35 R = 2.6 cm. Its centre is then 4.9 cm from the wall, 5.1 cm behind the plane, and
  // the plane cuts a circle of radius sqrt(7.5^2 - 5.1^2) = 5.5 cm.
  const sim = new Simulator(Object.assign({}, CLEAN, { gravity: 0 }));
  const az = onGrid(20000, 72, 48);
  const at = pavo.toXY(az, 3);
  const wall = sim.sensorToWall(at.x, at.y);
  const visit = sim.nextVisit(az, 1.0);
  const truth = sim.throwBall({ x: wall.x, y: wall.y, at: visit - 0.005, speed: 10, diameter: 0.15, contact: 0.010 });
  const scans = scansUntil(sim, visit + 0.1);
  const s = scans.find((x) => x.rev === truth.sightings.find((g) => Math.abs(g.tFirst - visit) < 0.001).rev);
  const press = 0.35 * 0.075;
  const behind = 0.10 - (0.075 - press);
  const expected = 3 - Math.sqrt(0.075 * 0.075 - behind * behind);
  let got = NaN;
  for (let i = 0; i < s.n; i++) if (s.az[i] === az) got = s.dist[i];
  assert.ok(Math.abs(got - expected) <= 0.0011, 'centre beam reads ' + got + ', expected ' + expected);
});

test('a sphere returns less light towards its edge', () => {
  // A 30 cm ball of 8 % reflectivity 5 m away, where the 10H is rated for 10 % targets.
  // Light needed there (see the range-limit test): half of (5 / 10.34)^3.17 = 0.050.
  // Beams 0, 4.2, 8.4 and 12.6 cm off centre meet the surface at cos 1, 0.96, 0.83 and 0.55:
  // 0.08 x 0.55 = 0.044 is too little, so the two outermost beams on the ball get nothing back.
  const sim = new Simulator(CLEAN);
  const az = onGrid(14400, 72, 48);
  const at = pavo.toXY(az, 5);
  const wall = sim.sensorToWall(at.x, at.y);
  sim.restBall({ x: wall.x, y: wall.y, z: 0.10, diameter: 0.30, reflect: 0.08 });
  const s = scansUntil(sim, 0.2).pop();
  const read = new Map();
  for (let i = 0; i < s.n; i++) read.set(s.az[i], s.dist[i]);
  for (const k of [-2, -1, 0, 1, 2]) {
    const miss = 5 * Math.sin(Math.abs(k) * 0.48 * DEG);
    const expected = 5 * Math.cos(k * 0.48 * DEG) - Math.sqrt(0.15 * 0.15 - miss * miss);
    assert.ok(Math.abs(read.get(az + 48 * k) - expected) <= 0.0011, 'beam ' + k + ' on the ball');
  }
  assert.equal(read.get(az - 144), undefined, 'the grazing beam returns nothing (and the ball hides the floor)');
  assert.equal(read.get(az + 144), undefined);
  assert.ok(read.get(az + 192) > 5.2, 'the next beam passes the ball');
});

test('time in the plane follows d (1 + 1/e) / v + contact time', () => {
  // Plane closer than the ball is wide: one continuous pass. 15 cm ball, plane at 10 cm.
  const sim = new Simulator(Object.assign({}, CLEAN, { gravity: 0 }));
  for (const [speed, e, contact] of [[8, 0.5, 0.010], [20, 0.4, 0.006], [5, 0.7, 0.012]]) {
    const truth = sim.throwBall({ u: 0.5, v: 0.5, at: sim.time + 1, speed, restitution: e, contact, diameter: 0.15 });
    const expected = 0.10 * (1 + 1 / e) / speed + contact;
    assert.equal(truth.inPlane.length, 1);
    assert.ok(Math.abs(truth.dwell - expected) < 0.0005, 'dwell ' + truth.dwell + ', formula ' + expected);
    sim.run(sim.time + 2);
  }
});

test('ground truth can be exported and ties throws to the scans that saw them', () => {
  const sim = new Simulator({ world: 'top10x4', seed: 21 });
  const scans = new Map();
  const throws = [];
  for (let i = 0; i < 30; i++) throws.push(sim.throwRandom({ at: 1 + i * 0.5, speed: [5, 10] }));
  sim.run(17, (s) => scans.set(s.rev, s));
  const out = JSON.parse(JSON.stringify(sim.exportTruth(1700000000000)));
  assert.equal(out.records.length, 30);
  let seen = 0;
  for (const r of out.records) {
    assert.equal(r.kind, 'throw');
    for (const key of ['id', 'tContact', 'x', 'y', 'u', 'v', 'diameter', 'speed', 'dwell', 'planeOffset', 'contactEpoch']) assert.equal(typeof r[key], 'number', key);
    assert.ok(Math.abs(r.u - r.x / 10) < 1e-9 && Math.abs(r.v - r.y / 4) < 1e-9);
    assert.ok(Math.abs(r.contactEpoch - (1700000000000 + r.tContact * 1000)) < 1e-3);
    assert.ok(Array.isArray(r.sightings) && Array.isArray(r.inPlane));
    if (r.seen) seen++;
    for (const sight of r.sightings) {
      if (sight.points === 0) continue;
      const scan = scans.get(sight.rev);
      assert.ok(scan, 'the revolution of a sighting was delivered as a scan');
      // That scan has points in the sighting's azimuth range, in front of the background, at
      // the time the truth gives.
      let found = 0;
      for (let i = 0; i < scan.n; i++) {
        if (scan.az[i] < sight.azMin || scan.az[i] > sight.azMax) continue;
        const w = sim.sensorToWall(scan.x[i], scan.y[i]);
        if (Math.hypot(w.x - sight.u * 10, w.y - sight.v * 4) < 0.25) { found++; assert.ok(Math.abs(scan.time[i] - sight.tFirst) < 0.002); }
      }
      assert.ok(found >= sight.points, found + ' of ' + sight.points + ' points found in scan ' + sight.rev);
      // Slow throws at the wall are seen within the ball's reach of the impact point.
      if (sight.tFirst < r.tContact + 0.05) assert.ok(Math.hypot(sight.u * 10 - r.x, sight.v * 4 - r.y) < 0.6);
    }
  }
  assert.ok(seen >= 28, 'slow 15 cm balls with the plane at 10 cm are nearly always seen (' + seen + ' of 30)');
});

test('the virtual clock run is deterministic for a fixed seed', () => {
  const digest = (seed) => {
    const sim = new Simulator({ world: 'top10x4', seed, crowd: 20, noise: { spikes: 2 } });
    const hash = crypto.createHash('sha256');
    for (let i = 0; i < 6; i++) sim.throwRandom({ at: 0.3 + i * 0.25 });
    sim.hold({ u: 0.2, v: 0.8, at: 0.5, seconds: 0.8, probe: 'hand' });
    while (sim.nextPacketTime() <= 2.5) hash.update(sim.nextPacket().buf);
    hash.update(JSON.stringify(sim.exportTruth()));
    return hash.digest('hex');
  };
  assert.equal(digest(7), digest(7));
  assert.notEqual(digest(7), digest(8));
});

test('two simulators with one seed share a world: a second sensor sees the same throws', () => {
  // Same seed and the same commands give the same balls, hands and passers-by. Each sensor
  // has its own position, its own rotor phase and its own measurement noise.
  const a = new Simulator({ world: 'top10x4', seed: 31, crowd: 30 });
  const b = new Simulator({ world: 'top10x4', seed: 31, crowd: 30, sensor: { x: 2.5 }, scanner: { startTurn: 0.37 } });
  const ta = [], tb = [];
  for (let i = 0; i < 40; i++) { ta.push(a.throwRandom({ at: 1 + i * 0.5 })); tb.push(b.throwRandom({ at: 1 + i * 0.5 })); }
  a.run(22);
  b.run(22);
  let either = 0, first = 0, differ = 0;
  for (let i = 0; i < 40; i++) {
    for (const key of ['tContact', 'x', 'y', 'speed', 'angleH', 'angleV', 'restitution', 'contactTime', 'dwell']) assert.equal(ta[i][key], tb[i][key], key);
    if (ta[i].seen) first++;
    if (ta[i].seen || tb[i].seen) either++;
    if (ta[i].seen !== tb[i].seen) differ++;
    // Not at the same instant: the two beams come by at different times.
    if (ta[i].seen && tb[i].seen) assert.notEqual(ta[i].sightings[0].tFirst, tb[i].sightings[0].tFirst);
  }
  assert.ok(either >= first && differ > 0, 'the second sensor catches some balls the first one misses (' + first + ' alone, ' + either + ' together)');
  const walkers = (sim) => sim.truth.filter((r) => r.kind === 'walker').map((r) => [r.tStart, r.x, r.vz]);
  assert.ok(walkers(a).length >= 5);
  assert.deepEqual(walkers(a), walkers(b));
});

// ---------------------------------------------------------------------------------------
// Beam footprint, range limits, shake: the assumptions are options, and they do what they say

test('the beam footprint is thin at the front and thick at the sides', () => {
  // A 10 cm sphere whose surface is 8 mm clear of the plane, 4 m from the sensor.
  // At 4 m the footprint is about 1 cm thick straight ahead and 6 cm thick at 90 degrees.
  const beam = Object.assign({}, BEAMS.normal, { edgeLoss: 0.05 });
  const seenAt = (sx, sy, az) => {
    const sim = new Simulator(Object.assign({}, CLEAN, { beam }));
    const w = sim.sensorToWall(sx, sy);
    const truth = sim.restBall({ x: w.x, y: w.y, z: 0.10 + 0.05 + 0.008, diameter: 0.10 });
    sim.run(0.3);
    return truth.points;
  };
  assert.equal(seenAt(0, 4), 0, 'straight ahead the thin fan passes the ball');
  assert.ok(seenAt(4, 0) > 0, 'at the side the fan is thick enough to touch it');
  // An infinitely thin beam misses it in both places.
  const thin = new Simulator(CLEAN);
  const truth = thin.restBall({ x: 9, y: -0.25, z: 0.158, diameter: 0.10 });
  thin.run(0.3);
  assert.equal(truth.points, 0);
});

test('a beam partly on a ball close to the floor reports a range in between', () => {
  // A 15 cm ball lying on the floor against the wall, straight below the sensor. The plane
  // (10 cm out) cuts a circle of radius sqrt(7.5^2 - 2.5^2) cm around a centre 4.275 m away.
  // The beam 0.72 degrees off centre passes 5.4 cm from that centre, near the circle's edge.
  const r = Math.sqrt(0.075 * 0.075 - 0.025 * 0.025);
  const delta = 0.72 * DEG;
  const miss = 4.275 * Math.sin(delta);
  const surface = 4.275 * Math.cos(delta) - Math.sqrt(r * r - miss * miss);
  const edge = (beam) => {
    const sim = new Simulator(Object.assign({}, CLEAN, { beam }));
    sim.restBall({ u: 0.5, diameter: 0.15 });
    const s = scansUntil(sim, 0.3).pop();
    for (let i = 0; i < s.n; i++) if (s.az[i] === 17928) return s.dist[i];
    return NaN;
  };
  assert.ok(Math.abs(edge('ideal') - surface) <= 0.0011, 'a thin beam reads the ball surface: ' + edge('ideal') + ', ' + surface);
  // The real footprint is partly on the floor 12 cm behind: the range moves towards it.
  const mixed = edge('normal');
  assert.ok(mixed > surface + 0.008 && mixed < 4.33, 'mixed range ' + mixed + ' between ball ' + surface + ' and floor 4.35');
});

test('a ball far in front of the background keeps clean edges', () => {
  const sim = new Simulator(Object.assign({}, CLEAN, { beam: 'normal' }));
  sim.hold({ u: 0.5, v: 0.5, probe: 'ball', holder: 'stick', diameter: 0.15, aimSd: 0, tremor: 0, at: 0 });
  const s = scansUntil(sim, 0.6).pop();
  let ball = 0;
  for (let i = 0; i < s.n; i++) {
    if (Math.abs(s.az[i] - 18000) > 400) continue;
    // Ball centre 2.25 m below the sensor; the floor 2.1 m behind it.
    if (s.dist[i] < 3) { ball++; assert.ok(s.dist[i] > 2.17 && s.dist[i] < 2.26, 'on the ball surface: ' + s.dist[i]); }
    else assert.ok(s.dist[i] > 4.34, 'or on the floor: ' + s.dist[i]);
  }
  assert.ok(ball >= 6, ball + ' beams on a 15 cm ball at 2.25 m');
});

test('range limits follow the datasheet: a dark ball is lost at long range by a 10H, not by a 30H', () => {
  const points = (model, x, y) => {
    const sim = new Simulator(Object.assign({}, CLEAN, { sensor: { model } }));
    const truth = sim.restBall({ x, y, z: 0.10, diameter: 0.15, reflect: 0.05 });
    sim.run(0.3);
    return truth.points;
  };
  // Bottom left corner: 6.3 m from the sensor. A 10H is rated 5 m on a 10 % target.
  assert.equal(points('10H', 0.2, 3.8), 0);
  assert.ok(points('30H', 0.2, 3.8) > 0);
  assert.ok(points('10H', 5, 2.75) > 0, 'at 3 m even the 10H sees it');
  assert.deepEqual(MODELS['10H'], { r90: 10, r10: 5 });
});

test('sensor shake after an impact moves the background for a moment, then settles', () => {
  const run = (shake) => {
    const sim = new Simulator(Object.assign({}, CLEAN, { shake }));
    sim.throwBall({ u: 0.5, v: 0.3, at: 0.5, speed: 12 });
    return scansUntil(sim, 2.5);
  };
  const still = run(false), shaken = run({ yawDeg: 0.4, tiltDeg: 0, tau: 0.1, hz: 17 });
  // Largest change of a floor reading at the right-hand bottom corner, per scan.
  const change = (i) => {
    let most = 0;
    const a = still[i], b = shaken[i];
    for (let k = 0, j = 0; k < a.n; k++) {
      if (a.az[k] < 22000 || a.az[k] > 22800) continue;
      while (j < b.n && b.az[j] < a.az[k]) j++;
      if (j < b.n && b.az[j] === a.az[k]) most = Math.max(most, Math.abs(a.dist[k] - b.dist[j]));
    }
    return most;
  };
  const at = (t) => still.findIndex((s) => s.stamp > t);
  assert.equal(change(at(0.4)), 0, 'nothing moves before the impact');
  let peak = 0;
  for (let i = at(0.5); i < at(0.7); i++) peak = Math.max(peak, change(i));
  assert.ok(peak > 0.01, 'the floor line at the corner moves by centimetres (' + peak + ')');
  assert.equal(change(at(2.0)), 0, 'and is back where it was after the ringing');
});

// ---------------------------------------------------------------------------------------
// Hands, probes, people

test('a held ball is seen at its real place while it is held, and gone after release', () => {
  const sim = new Simulator({ world: 'top10x4', seed: 12, shake: false });
  const truth = sim.hold({ u: 0.25, v: 0.8, probe: 'ball', diameter: 0.15, at: 0.2 });
  assert.ok(Math.hypot(truth.actual.x - truth.x, truth.actual.y - truth.y) < 0.08, 'a person lands within centimetres of the target');
  assert.notDeepEqual([truth.actual.x, truth.actual.y], [truth.x, truth.y]);
  const want = sim.wallToSensor(truth.actual.x, truth.actual.y);
  const near = (s) => {
    let n = 0;
    for (let i = 0; i < s.n; i++) if (Math.hypot(s.x[i] - want.x, s.y[i] - want.y) < 0.10) n++;
    return n;
  };
  const during = scansUntil(sim, 1.5);
  assert.ok(near(during[during.length - 1]) >= 2, 'beams on the ball at 5 m');
  assert.equal(near(during[2]), 0, 'not there before it arrives');
  assert.ok(truth.scans > 20 && truth.points > 40);
  assert.equal(sim.release(truth.id), 1);
  const after = scansUntil(sim, 2.5);
  assert.equal(near(after[after.length - 1]), 0);
  assert.ok(truth.tEnd > 1.5 && truth.tEnd < 1.8);
  const before = truth.scans;
  sim.run(3);
  assert.equal(truth.scans, before);
});

test('a flat hand is not in a plane 10 cm out: the sensor sees the forearm below the target', () => {
  const sim = new Simulator(Object.assign({}, CLEAN, { beam: 'normal' }));
  sim.hold({ x: 5, y: 2.0, probe: 'hand', aimSd: 0, tremor: 0, at: 0 });
  const s = scansUntil(sim, 0.6).pop();
  let n = 0, y = 0;
  for (let i = 0; i < s.n; i++) if (s.dist[i] < 3 && Math.abs(s.az[i] - 18000) < 600) { n++; y += sim.sensorToWall(s.x[i], s.y[i]).y; }
  assert.ok(n >= 2, 'something is seen');
  // Palm 3 cm thick on the wall, forearm leaving the wrist (8 cm below the palm centre) at 50 degrees.
  assert.ok(y / n - 2.0 > 0.05, 'seen ' + ((y / n - 2.0) * 100).toFixed(1) + ' cm below the palm centre');
});

test('people beyond the wall edge appear outside the wall rectangle only', () => {
  const sim = new Simulator({ world: 'top10x4', seed: 5, shake: false });
  // Walking through the plane 1.2 m right of the wall, on the open side.
  const truth = sim.walker({ x: 10.8, z: 1.0, vz: -1.2, at: 0.1, seconds: 1.6, reflect: 0.6 });
  const empty = scansUntil(new Simulator({ world: 'top10x4', seed: 5, shake: false }), 0.2).pop();
  const background = new Map();
  for (let i = 0; i < empty.n; i++) background.set(empty.az[i], empty.dist[i]);
  let foreground = 0;
  for (const s of scansUntil(sim, 2)) {
    for (let i = 0; i < s.n; i++) {
      const bg = background.get(s.az[i]);
      if (bg === undefined || s.dist[i] > bg - 0.15) continue;
      foreground++;
      const w = sim.sensorToWall(s.x[i], s.y[i]);
      assert.ok(w.x > 10.3, 'a point in front of the background at x = ' + w.x);
    }
  }
  assert.ok(foreground > 50 && truth.points > 50, 'the walker crosses the beam');
  // The crowd option keeps people outside the wall too.
  const crowd = new Simulator({ world: 'top10x4', seed: 3, crowd: 60 });
  crowd.run(20);
  const walkers = crowd.truth.filter((r) => r.kind === 'walker');
  assert.ok(walkers.length >= 5);
  assert.ok(walkers.every((r) => r.x < -0.6 || r.x > 10.4));
});

// ---------------------------------------------------------------------------------------
// The venue world (the default): 5 m x 2 m wall, sensor under the bottom centre looking up

// The venue with nothing uncertain in it.
const VENUE = { beam: 'ideal', noise: false, shake: false, scanner: { periodJitter: 0, tickJitter: 0 } };

// Range the scan reports at one azimuth (0 = no return).
function rangeAt(scan, az) {
  for (let i = 0; i < scan.n; i++) if (scan.az[i] === az) return scan.dist[i];
  return 0;
}

test('venue: the default world is the 5 m x 2 m wall with the sensor under the bottom centre, looking up', () => {
  const sim = new Simulator({ seed: 1 });
  const d = sim.describe();
  assert.equal(d.world, 'stage');
  assert.deepEqual([d.wall.width, d.wall.height], [5, 2]);
  assert.ok(Math.abs(d.wall.floorY - 2.4) < 1e-9, 'the stage floor is 0.4 m under the picture');
  assert.equal(d.sensor.mount, 'bottom');
  assert.ok(Math.abs(d.sensor.x - 2.5) < 1e-9 && Math.abs(d.sensor.y - 2.18) < 1e-9 && Math.abs(d.sensor.z - 0.10) < 1e-9);
  // Front (+y) points up the wall; with the unit's top towards the players its +x is the wall's left.
  const up = sim.wallToSensor(2.5, 1.18);
  assert.ok(Math.abs(up.x) < 1e-9 && Math.abs(up.y - 1) < 1e-9 && Math.abs(up.az - 18000) < 1e-6);
  const left = sim.wallToSensor(1.5, 2.18);
  assert.ok(Math.abs(left.x - 1) < 1e-9 && Math.abs(left.y) < 1e-9);
  const back = sim.sensorToWall(left.x, left.y);
  assert.ok(Math.abs(back.x - 1.5) < 1e-9 && Math.abs(back.y - 2.18) < 1e-9 && Math.abs(back.u - 0.3) < 1e-9);
  // The other way up, +x is the wall's right.
  const flipped = new Simulator({ seed: 1, sensor: { mirror: true } }).wallToSensor(1.5, 2.18);
  assert.ok(Math.abs(flipped.x + 1) < 1e-9 && Math.abs(flipped.y) < 1e-9);
  // Farthest picture corners: hypot(2.5, 2.18) = 3.317 m; the bottom centre is 0.18 m away.
  assert.ok(Math.abs(sim.wallToSensor(0, 0).dist - Math.hypot(2.5, 2.18)) < 1e-9);
  assert.ok(Math.abs(sim.wallToSensor(2.5, 2).dist - 0.18) < 1e-9);
  // Every picture point is inside the 270 degree field of view.
  for (const [x, y] of [[0, 0], [5, 0], [0, 2], [5, 2], [2.5, 2]]) {
    const az = sim.wallToSensor(x, y).az;
    assert.ok(az > pavo.FOV_MIN + 3000 && az < pavo.FOV_MAX - 3000, 'azimuth ' + az);
  }
  assert.throws(() => new Simulator({ world: 'nowhere' }), /unknown world/);
  assert.throws(() => new Simulator({ sensor: { mount: 'side' } }), /unknown sensor mount/);
});

test('venue: canopy above, loudspeakers at the sides, stage floor below, at the ranges geometry gives', () => {
  const sim = new Simulator(Object.assign({ seed: 2 }, VENUE));
  const scan = scansUntil(sim, 0.2).pop();
  const grid = (az) => onGrid(az, 72, 48);
  const dir = (az) => (az / 100 - 180) * DEG;
  // Straight up: the canopy, 4 cm above the top edge.
  let az = grid(18000);
  assert.ok(Math.abs(rangeAt(scan, az) - 2.22 / Math.cos(dir(az))) < 0.003, 'canopy at ' + rangeAt(scan, az));
  // Level with the sensor, to the wall's left (sensor +x): the subwoofer's face 2 cm outside the picture.
  az = grid(27000);
  assert.ok(Math.abs(rangeAt(scan, az) - 2.52 / Math.sin(dir(az))) < 0.003, 'subwoofer at ' + rangeAt(scan, az));
  az = grid(9000);
  assert.ok(Math.abs(rangeAt(scan, az) - 2.52 / Math.abs(Math.sin(dir(az)))) < 0.003, 'right subwoofer at ' + rangeAt(scan, az));
  // 30 degrees below level: the stage floor, 0.22 m under the sensor.
  az = grid(30000);
  assert.ok(Math.abs(rangeAt(scan, az) - 0.22 / Math.sin(dir(az) - Math.PI / 2)) < 0.003, 'floor at ' + rangeAt(scan, az));
  // 20 degrees above level on the left: over the subwoofer, onto the column speaker's face
  // (x = -0.25 m, from 0.75 m to 1.6 m above the picture's bottom edge).
  az = grid(25000);
  const a = dir(az);
  assert.ok(Math.abs(rangeAt(scan, az) - 2.75 / Math.sin(a)) < 0.003, 'column speaker at ' + rangeAt(scan, az));
  // Nothing in the empty scene lies inside the picture.
  for (let i = 0; i < scan.n; i++) {
    const w = sim.sensorToWall(scan.x[i], scan.y[i]);
    assert.ok(w.x < -0.015 || w.x > 5.015 || w.y < -0.03 || w.y > 2.015, 'background inside the picture at ' + w.x.toFixed(2) + ', ' + w.y.toFixed(2));
  }
  // 5 degrees above level: over the subwoofer onto the pole (x = -0.30 m). Without the
  // speakers the same beam reaches the side wall a metre out; higher up that wall is the
  // rack's glass front, which returns nothing.
  az = grid(26500);
  assert.ok(Math.abs(rangeAt(scan, az) - 2.80 / Math.sin(dir(az))) < 0.003, 'pole at ' + rangeAt(scan, az));
  const bare = scansUntil(new Simulator(Object.assign({ seed: 2, venue: { speakers: false } }, VENUE)), 0.2).pop();
  assert.ok(Math.abs(rangeAt(bare, az) - 3.5 / Math.sin(dir(az))) < 0.003, 'side wall at ' + rangeAt(bare, az));
  assert.equal(rangeAt(bare, grid(25000)), 0, 'glass');
});

test('venue: the dark canopy returns over the picture, comes and goes past its corners, and can be switched off', () => {
  const sim = new Simulator({ seed: 4 });
  const count = new Map();
  let scans = 0;
  sim.run(3, (scan) => { scans++; for (let i = 0; i < scan.n; i++) count.set(scan.az[i], (count.get(scan.az[i]) || 0) + 1); });
  const rate = (az) => (count.get(onGrid(az, 72, 48)) || 0) / scans;
  assert.ok(rate(18000) > 0.98, 'straight up: ' + rate(18000));
  assert.ok(rate(Math.round(sim.wallToSensor(0.3, -0.04).az)) > 0.95, 'over the picture near its corner');
  // 0.3 m past the top-left corner the beam meets the canopy at 3.6 m and 52 degrees off
  // square: at the limit of what a 10 m class sensor gets back from a 4 % surface.
  const corner = Math.round(sim.wallToSensor(-0.3, -0.04).az);
  assert.ok(rate(corner) > 0.1 && rate(corner) < 0.9, 'past the corner: ' + rate(corner));
  const none = scansUntil(new Simulator({ seed: 4, venue: { canopy: 0 } }), 0.3).pop();
  assert.equal(rangeAt(none, onGrid(18000, 72, 48)), 0, 'no canopy, no return');
  // A longer-range sensor model sees it everywhere.
  const strong = new Simulator({ seed: 4, sensor: { model: '30H' } });
  const seen = new Map();
  let n = 0;
  strong.run(2, (scan) => { n++; for (let i = 0; i < scan.n; i++) seen.set(scan.az[i], (seen.get(scan.az[i]) || 0) + 1); });
  assert.ok((seen.get(onGrid(corner, 72, 48)) || 0) / n > 0.98);
});

test('venue: a ball lying on the stage floor is below the sensor and hides nothing of the picture', () => {
  const empty = scansUntil(new Simulator(Object.assign({ seed: 6 }, VENUE)), 0.2).pop();
  const sim = new Simulator(Object.assign({ seed: 6 }, VENUE));
  const truth = sim.restBall({ u: 0.3 });
  assert.ok(Math.abs(truth.y - (2.4 - 0.075)) < 1e-9 && truth.y > 2.18, 'it lies under the sensor\'s level');
  const scan = scansUntil(sim, 0.2).pop();
  assert.ok(truth.points > 5, 'the sensor does see it');
  let changed = 0;
  for (let i = 0; i < scan.n; i++) {
    const before = rangeAt(empty, scan.az[i]);
    if (Math.abs(before - scan.dist[i]) < 1e-9) continue;
    changed++;
    // Every direction it changes points below the picture's bottom edge.
    const w = sim.sensorToWall(scan.x[i], scan.y[i]);
    assert.ok(w.y > 2.18, 'changed direction ends at y = ' + w.y.toFixed(3));
    assert.ok(Math.abs(w.x - 1.5) < 0.09 && w.y < 2.4);
  }
  assert.ok(changed >= 3);
});

test('venue: a ball on the wall just above the sensor fills a wide angle; one on the sensor blanks it', () => {
  const sim = new Simulator(Object.assign({ seed: 7 }, VENUE, { gravity: 0 }));
  // Held 0.30 m straight above the sensor (centre 0.075 m off the wall, plane at 0.10 m).
  sim.hold({ x: 2.5, y: 1.88, probe: 'ball', holder: 'stick', aimSd: 0, tremor: 0, at: 0 });
  const scan = scansUntil(sim, 0.6).pop();
  // The plane cuts the ball in a circle of radius sqrt(0.075^2 - 0.025^2) = 0.0707 m.
  const half = Math.asin(0.0707 / 0.30) / DEG;
  let n = 0, nearest = Infinity;
  for (let i = 0; i < scan.n; i++) {
    const a = scan.az[i] / 100 - 180;
    if (Math.abs(a) < half + 1 && scan.dist[i] < 0.5) { n++; nearest = Math.min(nearest, scan.dist[i]); }
  }
  assert.ok(Math.abs(n - 2 * half / 0.48) <= 2, n + ' beams on the ball, geometry says ' + (2 * half / 0.48).toFixed(1));
  assert.ok(Math.abs(nearest - (0.30 - 0.0707)) < 0.004, 'nearest point at ' + nearest);

  // A ball pressed over the sensor itself: closer than the 9 cm minimum range in every direction.
  const covered = new Simulator(Object.assign({ seed: 7 }, VENUE));
  covered.restBall({ x: 2.5, y: 2.18, z: 0.10, diameter: 0.15 });
  assert.equal(scansUntil(covered, 0.2).pop().n, 0, 'no direction returns anything');
});

test('venue: an impact beside the sensor shakes it far more than the same impact a metre away', () => {
  const swing = (x, y) => {
    const sim = new Simulator({ seed: 9, beam: 'ideal', noise: false, scanner: { periodJitter: 0, tickJitter: 0 } });
    const before = scansUntil(sim, 0.3).pop();
    sim.throwBall({ x, y, at: 0.5, speed: 10, diameter: 0.15 });
    // The canopy is a straight line 2.22 m up: seen 30 to 45 degrees off the vertical its
    // range changes by 1.5 to 3 m per radian the sensor turns.
    let worst = 0;
    for (const scan of scansUntil(sim, 0.75)) {
      if (scan.stamp < 0.52) continue;
      for (let i = 0; i < scan.n; i++) {
        const a = Math.abs(scan.az[i] / 100 - 180);
        if (a < 30 || a > 45) continue;
        const d = Math.abs(scan.dist[i] - rangeAt(before, scan.az[i]));
        if (rangeAt(before, scan.az[i]) > 0 && d < 0.2 && d > worst) worst = d;
      }
    }
    return worst;
  };
  // 0.05 degrees (times 0.5 to 1.5) for a 15 cm ball at 10 m/s far from the sensor: 4 mm at most.
  const far = swing(4.4, 1.0), near = swing(2.5, 1.95);
  assert.ok(far < 0.006, 'far impact moves the canopy by ' + (far * 1000).toFixed(1) + ' mm');
  assert.ok(near > 2.5 * far && near > 0.005, 'near impact: ' + (near * 1000).toFixed(1) + ' mm against ' + (far * 1000).toFixed(1) + ' mm');
});

test('venue: passers-by cross the plane beyond the loudspeakers, never inside the picture', () => {
  const crowd = new Simulator({ seed: 3, crowd: 60 });
  crowd.run(30);
  const walkers = crowd.truth.filter((r) => r.kind === 'walker');
  assert.ok(walkers.length >= 10);
  assert.ok(walkers.every((r) => r.x < -0.7 || r.x > 5.7));
  assert.ok(walkers.filter((r) => r.x > 5).length > walkers.filter((r) => r.x < 0).length, 'the right side is the open one');
});

test('the first assumed world is still there by name, and the two differ as described', () => {
  const old = new Simulator({ world: 'top10x4', seed: 1 }).describe();
  assert.equal(old.world, 'top10x4');
  assert.deepEqual([old.wall.width, old.wall.height], [10, 4]);
  assert.equal(old.sensor.mount, 'top');
  assert.ok(Math.abs(old.sensor.x - 5) < 1e-9 && Math.abs(old.sensor.y + 0.25) < 1e-9);
  assert.ok(Math.abs(old.wall.floorY - 4.1) < 1e-9);
  // Options still win over the world.
  const custom = new Simulator({ world: 'top10x4', wall: { width: 8 }, sensor: { above: 0.4 } }).describe();
  assert.equal(custom.wall.width, 8);
  assert.equal(custom.wall.height, 4);
  assert.ok(Math.abs(custom.sensor.y + 0.4) < 1e-9);
  // Clearing only the balls that landed a while ago leaves the one in the air.
  const sim = new Simulator({ seed: 2 });
  sim.throwBall({ u: 0.5, v: 0.5, at: 0.3 });
  sim.run(1.0);
  sim.throwBall({ u: 0.2, v: 0.5, at: 1.3 });
  sim.clear('throw', 1.0);
  assert.deepEqual(sim.objects.filter((o) => o.kind === 'throw').map((o) => o.truth.tContact), [1.3]);
});

// ---------------------------------------------------------------------------------------
// Command line

test('the calibration adapter reads the target to touch from a server message', () => {
  const prompt = tool.calibrationPrompt;
  assert.equal(prompt({ t: 'status', d: {} }), null);
  assert.equal(prompt({ t: 'lidar.cal' }), null);
  assert.deepEqual(prompt({ t: 'lidar.cal', d: { active: false } }), { touch: false });
  // The shape the bridge sends: stage pixels in u, v and fractions in x, y.
  const targets = [{ index: 0, u: 80, v: 720, x: 0.04, y: 0.9 }, { index: 1, u: 1920, v: 720, x: 0.96, y: 0.9 }];
  const first = prompt({ t: 'lidar.cal', d: { active: true, phase: 'target', index: 1, targets, probe: { type: 'cylinder', diameter: 0.12 } } });
  assert.equal(first.touch, true);
  assert.ok(Math.abs(first.u - 0.96) < 1e-9 && Math.abs(first.v - 0.9) < 1e-9);
  assert.equal(first.probe, 'cylinder');
  assert.equal(first.diameter, 0.12);
  const other = prompt({ t: 'lidar.cal', d: { active: true, phase: 'target', index: 0, targets } });
  assert.notEqual(other.key, first.key, 'a new target has a new key');
  for (const phase of ['lift', 'clear', 'background', 'review']) {
    assert.deepEqual(prompt({ t: 'lidar.cal', d: { active: true, phase, index: 1, targets } }), { touch: false }, phase);
  }
  // Other spellings: pixels only, or fractions in u, v.
  const px = prompt({ t: 'lidar.cal', d: { state: 'hold', target: { u: 1000, v: 200 } } });
  assert.ok(Math.abs(px.u - 0.5) < 1e-9 && Math.abs(px.v - 0.25) < 1e-9);
  const frac = prompt({ t: 'lidar.cal', d: { phase: 'target', target: { u: 0.5, v: 0.25 } } });
  assert.ok(Math.abs(frac.u - 0.5) < 1e-9 && Math.abs(frac.v - 0.25) < 1e-9);
});

test('command line options are checked', () => {
  assert.deepEqual(tool.parseArgs(['--seed', '3', '--mirror', '--to', '10.0.0.5:2368']), { seed: 3, mirror: true, to: '10.0.0.5:2368' });
  assert.throws(() => tool.parseArgs(['--sed', '3']), /unknown option/);
  assert.throws(() => tool.parseArgs(['--seed']), /needs a value/);
  assert.throws(() => tool.parseArgs(['--seed', 'x']), /needs a number/);
  const o = tool.simOptions(tool.parseArgs(['--offset', '0.06', '--yaw', '2', '--merge', '1', '--beam', 'pessimistic', '--no-noise']));
  assert.equal(o.plane.offset, 0.06);
  assert.equal(o.sensor.yawDeg, 2);
  assert.equal(o.scanner.pointsPerRev, 1500);
  assert.equal(o.beam, 'pessimistic');
  assert.equal(o.noise, false);
  const venue = tool.simOptions(tool.parseArgs(['--world', 'top10x4', '--sensor-below', '0.15', '--canopy', '0', '--width', '6', '--height', '2.4']));
  assert.equal(venue.world, 'top10x4');
  assert.equal(venue.sensor.below, 0.15);
  assert.deepEqual(venue.venue, { canopy: 0 });
  assert.deepEqual([venue.wall.width, venue.wall.height], [6, 2.4]);
  assert.equal(new Simulator(tool.simOptions(tool.parseArgs([]))).describe().world, 'stage');
  const bad = spawnSync(process.execPath, [CLI, '--scenario', 'nonsense', '--control', 'off'], { encoding: 'utf8' });
  assert.equal(bad.status, 1);
  assert.match(bad.stderr, /unknown scenario/);
});

test('--fast writes a recording the project (and the Python tools) can replay', (t) => {
  const file = path.join(tmpDir(), 'sim.pavo');
  const truthFile = path.join(path.dirname(file), 'truth.jsonl');
  const run = spawnSync(process.execPath, [CLI, '--fast', '--seconds', '6', '--record', file, '--truth', truthFile,
    '--scenario', 'grid', '--rate', '2', '--seed', '3', '--quiet'], { encoding: 'utf8' });
  assert.equal(run.status, 0, run.stderr);
  let packets = 0, lastT = -1;
  for (const rec of pavo.readRecording(file)) {
    assert.equal(rec.data.length, pavo.PACKET_SIZE);
    assert.ok(rec.t > lastT);
    lastT = rec.t;
    packets++;
  }
  assert.ok(Math.abs(packets - 6 * 968.3) < 3, packets + ' packets in 6 s');
  const scans = Array.from(pavo.recordedScans(file));
  assert.ok(Math.abs(scans.length - 6 * REAL.revHz) <= 1);
  assert.ok(scans.slice(1).every((s) => s.complete));
  // One line of truth per finished throw: the grid scenario throws at 1.3 s, 1.8 s, ...
  const lines = fs.readFileSync(truthFile, 'utf8').trim().split('\n').map((l) => JSON.parse(l));
  assert.ok(lines.length >= 8);
  assert.ok(Math.abs(lines[0].u - 0.1) < 1e-9 && Math.abs(lines[0].v - 0.2) < 1e-9);
  assert.ok(lines.filter((l) => l.seen).length >= lines.length - 1);

  // The owner's Python viewer code reads it too (skipped where those tools are not installed).
  const tools = process.env.PAVO_TOOLS_DIR || path.resolve(__dirname, '..', '..', 'pavo-lidar');
  const python = ['python3', 'python'].find((p) => spawnSync(p, ['--version']).status === 0);
  if (!python || !fs.existsSync(path.join(tools, 'feed.py'))) { t.diagnostic('Python tools not found: cross-check skipped'); return; }
  const code = 'import sys; sys.path.insert(0, sys.argv[1]); import feed; f = list(feed.recorded_frames(sys.argv[2])); ' +
    'print(len(f), sum(len(x[1]) for x in f))';
  const py = spawnSync(python, ['-B', '-c', code, tools, file], { encoding: 'utf8' });
  assert.equal(py.status, 0, py.stderr);
  const [frames, points] = py.stdout.trim().split(' ').map(Number);
  // feed.py hands a frame over at the azimuth wrap, so the last revolution is still open there.
  assert.ok(frames === scans.length || frames === scans.length - 1, frames + ' Python frames, ' + scans.length + ' scans');
  let mine = 0;
  for (let i = 0; i < frames; i++) mine += scans[i].n;
  assert.equal(points, mine, 'the same points frame for frame');
});

test('UDP output keeps real-time pace and the control port works', { timeout: 30000 }, async () => {
  const rx = await listener();
  const child = spawn(process.execPath, [CLI, '--to', '127.0.0.1:' + rx.port, '--control', '0', '--seed', '8', '--quiet'], { stdio: ['ignore', 'pipe', 'pipe'] });
  let stderr = '';
  child.stderr.on('data', (c) => { stderr += c; });
  const exited = new Promise((resolve) => child.on('exit', resolve));
  try {
    // The control port is announced on the first line.
    const base = await new Promise((resolve, reject) => {
      let text = '';
      child.stdout.on('data', (c) => { text += c; const m = /control port: (http:\S+)\//.exec(text); if (m) resolve(m[1]); });
      child.on('exit', () => reject(new Error('simulator exited early: ' + stderr)));
    });

    // --- pace: 3 seconds of packets
    while (rx.got.length === 0) await sleep(10);
    const from = rx.got.length;
    await sleep(3000);
    const slice = rx.got.slice(from);
    const first = slice[0], last = slice[slice.length - 1];
    const seconds = last.at - first.at;
    const rate = (slice.length - 1) / seconds;
    const real = REAL.revHz * REAL.packetsPerRev;
    assert.ok(Math.abs(rate / real - 1) < 0.03, rate.toFixed(1) + ' packets/s, the sensor sends ' + real.toFixed(1));
    // The sensor clock in the packets advances with real time too.
    const ticks = (pavo.parsePacket(last.buf).ticks - pavo.parsePacket(first.buf).ticks) / 1e6;
    assert.ok(Math.abs(ticks / seconds - 1) < 0.03, 'sensor clock ' + ticks + ' s in ' + seconds + ' s');
    // What arrives assembles into complete scans at the right rate, with nothing lost.
    const assembler = new pavo.Assembler();
    const scans = [];
    for (const p of slice) { assert.ok(pavo.isPacket(p.buf)); const s = assembler.add(p.buf, p.at); if (s) scans.push(s); }
    assert.equal(assembler.gaps, 0);
    assert.ok(assembler.trusted);
    assert.ok(Math.abs(scans.length - seconds * REAL.revHz) <= 2);
    assert.ok(scans.slice(1).every((s) => s.complete && s.beams === REAL.beams));

    // --- control: throw at a point, read the truth back
    const state = await request('GET', base + '/state');
    assert.equal(state.status, 200);
    assert.equal(state.body.sim.scanner.pointsPerRev, 750);
    assert.equal(state.body.paused, false);
    const thrown = await request('POST', base + '/throw', { u: 0.4, v: 0.35, speed: 6, diameter: 0.15 });
    assert.equal(thrown.status, 200);
    const id = thrown.body.throws[0].id;
    assert.ok(Math.abs(thrown.body.throws[0].contactEpoch - (Date.now() + 300)) < 150, 'contact 0.3 s from now, in wall-clock time');
    const held = await request('POST', base + '/hold', { u: 0.8, v: 0.9, probe: 'fist' });
    assert.equal(held.status, 200);
    await sleep(1100);
    const truth = (await request('GET', base + '/truth')).body;
    const record = truth.records.find((r) => r.id === id);
    assert.ok(record && record.kind === 'throw');
    assert.ok(Math.abs(record.u - 0.4) < 1e-9 && Math.abs(record.v - 0.35) < 1e-9);
    assert.equal(record.seen, true, 'a 6 m/s foam ball is in the plane for 60 ms: always seen');
    assert.ok(Math.abs(truth.epoch + record.tContact * 1000 - record.contactEpoch) < 1e-3);
    const hold = truth.records.find((r) => r.id === held.body.id);
    assert.ok(hold.scans > 10, 'the held fist is seen scan after scan');
    assert.equal((await request('POST', base + '/release', { id: held.body.id })).body.released, 1);
    // Commands also work as GET with a query string.
    const viaGet = await request('GET', base + '/throw?u=0.6&v=0.5&speed=7');
    assert.equal(viaGet.body.throws.length, 1);
    assert.ok(Math.abs(viaGet.body.throws[0].u - 0.6) < 1e-9);
    assert.equal((await request('POST', base + '/throw', { u: 0.5, v: 0.5, speed: -1 })).status, 400);
    assert.equal((await request('POST', base + '/nonsense', {})).status, 404);

    // --- pause: the stream stops, as when the sensor is unplugged, and comes back
    await request('POST', base + '/pause', {});
    await sleep(100);
    const paused = rx.got.length;
    await sleep(300);
    assert.equal(rx.got.length, paused, 'no packets while paused');
    await request('POST', base + '/resume', {});
    await sleep(300);
    assert.ok(rx.got.length > paused + 200);

    await request('POST', base + '/stop', {});
    const code = await exited;
    assert.equal(code, 0, stderr);
  } finally {
    child.kill();
    rx.sock.close();
  }
});

test('the follower holds the probe on the target the server announces, and lets go when told', { timeout: 20000 }, async () => {
  // A stand-in for the server's event stream.
  const streams = new Set();
  const server = http.createServer((req, res) => {
    if (req.url !== '/api/events') { res.writeHead(404); res.end(); return; }
    res.writeHead(200, { 'content-type': 'text/event-stream' });
    res.write('retry: 1500\n\n');
    streams.add(res);
    req.on('close', () => streams.delete(res));
  });
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
  const say = (d) => { for (const res of streams) res.write('data: ' + JSON.stringify({ t: 'lidar.cal', d }) + '\n\n'); };
  const rx = await listener();
  const runner = new tool.Runner({ to: '127.0.0.1:' + rx.port, quiet: true, reaction: 0.1, 'aim-sd': 0.01, seed: 4 });
  const running = runner.runRealTime();
  try {
    runner.follow(true, 'http://127.0.0.1:' + server.address().port);
    while (streams.size === 0) await sleep(20);
    const holds = () => runner.sim.truth.filter((r) => r.kind === 'hold');
    const targets = [{ index: 0, u: 80, v: 720, x: 0.04, y: 0.9 }, { index: 1, u: 1920, v: 720, x: 0.96, y: 0.9 }];

    say({ active: true, phase: 'background', index: -1, targets });
    await sleep(300);
    assert.equal(holds().length, 0, 'nothing to touch during the background capture');

    say({ active: true, phase: 'target', index: 0, targets, probe: { type: 'ball', diameter: 0.15 } });
    say({ active: true, phase: 'target', index: 0, targets, progress: 0.2 });   // repeats change nothing
    await sleep(900);
    assert.equal(holds().length, 1);
    const first = holds()[0];
    assert.ok(Math.abs(first.u - 0.04) < 1e-9 && Math.abs(first.v - 0.9) < 1e-9);
    assert.equal(first.probe, 'ball');
    assert.equal(first.tEnd, null, 'still held');
    assert.ok(first.scans > 5, 'and seen by the beam');
    assert.equal(runner.state().following.holding !== null, true);

    say({ active: true, phase: 'lift', index: 0, targets });
    await sleep(700);
    assert.notEqual(first.tEnd, null, 'released when the wall says so');

    say({ active: true, phase: 'target', index: 1, targets });
    await sleep(600);
    assert.equal(holds().length, 2);
    assert.ok(Math.abs(holds()[1].u - 0.96) < 1e-9);
    say({ active: false });
    await sleep(600);
    assert.notEqual(holds()[1].tEnd, null);
  } finally {
    runner.stop();
    await running;
    for (const res of streams) res.destroy();
    server.close();
    rx.sock.close();
  }
});
