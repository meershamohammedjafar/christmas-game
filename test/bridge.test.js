'use strict';
// Tests for lidar/bridge.js and its integration in server.js: the calibration session,
// run / verify / test / quiet modes, persistence, replay and UDP input, HTTP routes and
// event streams. Sensor data comes from a small flat world built here.
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('fs');
const os = require('os');
const path = require('path');
const http = require('http');
const dgram = require('dgram');

const pavo = require('../lidar/pavo.js');
const calib = require('../lidar/calib.js');
const { Background } = require('../lidar/detect.js');
const { Bridge, defaults } = require('../lidar/bridge.js');
const server = require('../server.js');

const DEG = Math.PI / 180;
const PERIOD = 0.032;

const tmpDirs = [];
process.on('exit', () => { for (const dir of tmpDirs) fs.rmSync(dir, { recursive: true, force: true }); });
function tmpDir() {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'bridge-test-'));
  tmpDirs.push(dir);
  return dir;
}

function random(seed) {
  let a = seed >>> 0;
  const next = () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
  next.gauss = () => Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next());
  return next;
}

// The session, mode and persistence tests below run on the first assumed wall: 10 m x 4 m
// reaching the floor, sensor above the top edge. Their bridges are given that wall through
// the settings file, the way a technician would enter another wall's size. The venue wall
// (5 m x 2 m, sensor under the bottom edge), which the defaults now describe, has tests of
// its own at the end of this file and in test/e2e.test.js.
const OLD_WALL = { wallWidth: 10, wallHeight: 4, wallBottom: 0, bottomStrip: null };
function oldWall(dir) {
  const file = path.join(dir, 'settings.json');
  if (!fs.existsSync(file)) fs.writeFileSync(file, JSON.stringify(OLD_WALL));
  return dir;
}

// A flat world in the scan plane: a 10 x 4 m wall (X across, Y down, metres), a floor line
// under it, a post beside each edge, open mall beyond. Balls and probes are circles.
// venue: true gives the venue instead: a 5 x 2 m wall at 400 px per metre, the stage floor
// 0.4 m under it, a loudspeaker face beside each edge, the canopy along the top, and the
// sensor 0.18 m under the bottom edge at the centre, looking up.
function makeWorld(options) {
  const venue = !!(options && options.venue);
  const o = Object.assign({ sensorX: venue ? 2.5 : 5, sensorY: venue ? 2.18 : -0.25, yaw: 0, mirror: false, step: 48, phase: 72, noise: 0.003, seed: 1 }, options);
  const rnd = random(o.seed);
  const w = { o, venue, px: venue ? 400 : 200, circles: [], seq: 0,
    segments: venue ? [[-1, 2.4, 6, 2.4], [-0.25, 0.4, -0.25, 2.4], [5.25, 0.4, 5.25, 2.4], [-1, -0.04, 6, -0.04]]
      : [[-4, 4.05, 14, 4.05], [-0.4, 1.0, -0.4, 4.05], [10.4, 1.0, 10.4, 4.05]] };
  const turn = (o.yaw + (venue ? 180 : 0)) * DEG;        // looking up is half a turn from looking down
  const c = Math.cos(turn), s = Math.sin(turn), m = o.mirror ? -1 : 1;
  w.toWall = (x, y) => ({ X: (c * x + s * y) * m + o.sensorX, Y: -s * x + c * y + o.sensorY });
  w.cast = (az) => {
    const a = (az / 100 - 180) * DEG;
    const p0 = w.toWall(0, 0), p1 = w.toWall(Math.sin(a), Math.cos(a));
    const dx = p1.X - p0.X, dy = p1.Y - p0.Y;
    let best = Infinity;
    for (const g of w.segments) {
      const ex = g[2] - g[0], ey = g[3] - g[1];
      const den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-12) continue;
      const t = ((g[0] - p0.X) * ey - (g[1] - p0.Y) * ex) / den;
      const u = ((g[0] - p0.X) * dy - (g[1] - p0.Y) * dx) / den;
      if (t > 0.05 && u >= 0 && u <= 1 && t < best) best = t;
    }
    for (const k of w.circles) {
      const fx = p0.X - k.x, fy = p0.Y - k.y;
      const b = fx * dx + fy * dy, disc = b * b - (fx * fx + fy * fy - k.r * k.r);
      if (disc < 0) continue;
      const t = -b - Math.sqrt(disc);
      if (t > 0.05 && t < best) best = t;
    }
    return best === Infinity ? 0 : best;
  };
  w.range = (az) => {
    const d = w.cast(az);
    return d > 0 ? Math.round((d + rnd.gauss() * o.noise) / 0.002) * 0.002 : 0;
  };
  // One revolution as a finished scan, the way the Assembler hands it over.
  w.scan = (t) => {
    const az = [], dist = [], time = [];
    let beams = 0;
    for (let a = o.phase + Math.ceil((pavo.FOV_MIN - o.phase) / o.step) * o.step; a <= pavo.FOV_MAX; a += o.step) {
      beams++;
      const d = w.range(a);
      if (d > 0) { az.push(a); dist.push(d); time.push(t - PERIOD * (1 - (a - pavo.FOV_MIN) / 36000)); }
    }
    const n = az.length;
    const scan = { seq: w.seq++, stamp: t, n, beams, complete: true, step: o.step,
      az: Uint16Array.from(az), dist: Float64Array.from(dist), intensity: new Uint8Array(n).fill(12), time: Float64Array.from(time),
      x: new Float64Array(n), y: new Float64Array(n) };
    for (let i = 0; i < n; i++) { const r = (az[i] / 100 - 180) * DEG; scan.x[i] = dist[i] * Math.sin(r); scan.y[i] = dist[i] * Math.cos(r); }
    return scan;
  };
  // The same world as real packets: a continuous stream of 12 firings per packet, the blind
  // sector sent as zeros, the sensor clock in the last bytes. next() returns { buf, t }.
  w.packets = (start) => {
    const firingStep = o.step * 2, perRev = 36000 / firingStep, interval = PERIOD / perRev * 12;
    let firing = 0, t = start;
    return {
      next() {
        const firingAz = [], dist = [], intensity = [];
        for (let i = 0; i < 12; i++, firing++) {
          const az = (o.phase + (firing % perRev) * firingStep) % 36000;
          firingAz.push(az);
          for (const a of [az, (az + o.step) % 36000]) {
            const d = a >= pavo.FOV_MIN && a <= pavo.FOV_MAX ? w.range(a) : 0;
            dist.push(d); intensity.push(d > 0 ? 12 : 0);
          }
        }
        t += interval;
        return { t, buf: pavo.encodePacket({ firingAz, dist, intensity, ticks: Math.round(t * 1e6) % pavo.CLOCK_WRAP }) };
      },
    };
  };
  w.truth = () => {
    const a = w.toWall(0, 0), bx = w.toWall(1, 0), by = w.toWall(0, 1);
    const k = w.px;
    return [(bx.X - a.X) * k, (by.X - a.X) * k, a.X * k, (bx.Y - a.Y) * k, (by.Y - a.Y) * k, a.Y * k];
  };
  return w;
}

const ball = (x, y, d) => ({ x, y, r: (d || 0.15) / 2 });

// A bridge fed with whole scans from a world, on a clock the test controls.
function harness(world, dir, id) {
  const h = { bridge: new Bridge({ dataDir: world.venue ? dir || tmpDir() : oldWall(dir || tmpDir()) }), t: 100, msgs: [], world, id: id || '10.10.10.101' };
  h.bridge.on('msg', (topic, data) => h.msgs.push({ t: topic, d: data }));
  h.step = (n) => {
    for (let i = 0; i < (n === undefined ? 1 : n); i++) {
      h.t += PERIOD;
      h.bridge.feedScan(h.id, world.scan(h.t), h.t);
      h.bridge.tick(h.t);
    }
  };
  h.seconds = (s) => h.step(Math.ceil(s / PERIOD));
  h.cmd = (c) => h.bridge.command(c);
  h.of = (topic) => h.msgs.filter((m) => m.t === topic).map((m) => m.d);
  h.cal = () => h.bridge.calState();
  // Run until the session reaches a phase (and target); fails after `limit` seconds.
  h.until = (phase, index, limit) => {
    const end = h.t + (limit || 15);
    while (h.t < end) {
      const c = h.cal();
      if (c.active && c.phase === phase && (index === undefined || c.index === index)) return c;
      h.step();
    }
    assert.fail('never reached ' + phase + ' ' + (index === undefined ? '' : index) + ': ' + JSON.stringify(h.cal()).slice(0, 300));
  };
  // Hold the probe on the current target until it is taken, then lift it.
  h.touch = (index, offset) => {
    const c = h.until('target', index);
    const tg = c.targets[index];
    world.circles = [ball(tg.u / world.px + (offset ? offset[0] : 0), tg.v / world.px + (offset ? offset[1] : 0))];
    h.until('lift', index);
    world.circles = [];
  };
  // A complete calibration with the given preset; leaves the bridge in verify mode.
  h.calibrate = (preset) => {
    h.step(40);
    assert.deepEqual(h.cmd({ cmd: 'calibrate', preset: preset || 'reach' }).ok, true);
    for (let i = 0; i < 8; i++) h.touch(i);
    h.until('review');
    const r = h.cmd({ cmd: 'accept' });
    assert.equal(r.ok, true, JSON.stringify(r));
    return r;
  };
  return h;
}

function matrixError(world, matrix) {
  const truth = world.truth();
  let worst = 0;
  const k = world.venue ? 0.5 : 1;                      // the venue's wall is half the size
  for (const [x, y] of [[-4, 0.3], [4, 0.3], [-5, 4], [5, 4], [0, 2]]) {
    const a = calib.apply(matrix, x * k, y * k), b = calib.apply(truth, x * k, y * k);
    worst = Math.max(worst, Math.hypot(a.u - b.u, a.v - b.v) / world.px * 100);
  }
  return worst;   // centimetres
}

test('a new bridge is idle, uncalibrated, and says so', () => {
  const b = new Bridge({ dataDir: tmpDir() });
  assert.equal(b.mode, 'idle');
  const s = b.status();
  assert.equal(s.enabled, true);
  assert.equal(s.calibrated, false);
  assert.equal(s.detecting, false);
  assert.deepEqual(s.sensors, []);
  assert.deepEqual(b.calState(), { active: false, last: null, capture: null, background: null });
  assert.equal(b.command({ cmd: 'calibrate' }).error, 'no-sensor-data');
  assert.equal(b.command({ cmd: 'verify', on: true }).error, 'not-calibrated');
  assert.equal(b.command({ cmd: 'quiet', seconds: 10 }).error, 'not-calibrated');
  assert.equal(b.command({ cmd: 'nonsense' }).error, 'unknown-command');
  assert.equal(b.command(null).error, 'bad-command');
  assert.deepEqual(b.settings, defaults());
});

test('calibration session: background, eight targets, review, accept, saved and loaded again', () => {
  const world = makeWorld({ yaw: 1.5, mirror: true, sensorX: 5.1, seed: 5 });
  const dir = tmpDir();
  const h = harness(world, dir);
  h.step(40);

  // --- start: the wall is told to show the calibration page, then "step away" ---
  assert.deepEqual(h.cmd({ cmd: 'calibrate', preset: 'reach' }), { ok: true, id: 1 });
  assert.equal(h.bridge.mode, 'calibrate');
  assert.deepEqual(h.of('nav'), [{ to: 'calibrate' }]);
  h.step(3);
  let c = h.cal();
  assert.equal(c.phase, 'clear');
  assert.ok(c.countdown > 2.5 && c.countdown <= 3);
  assert.equal(c.targets.length, 8);
  assert.equal(c.preset, 'reach');
  assert.deepEqual(c.probe, { type: 'ball', diameter: 0.15 });
  c = h.until('background');
  assert.ok(c.countdown > 2.5);
  c = h.until('target', 0);
  assert.ok(h.t - 100 > 6 && h.t - 100 < 8.5, 'three seconds to step away, three of capture');
  assert.equal(c.targets[0].state, 'current');
  assert.deepEqual([c.targets[0].u, c.targets[0].v], [80, 720]);
  assert.ok(Math.abs(c.targets[0].x - 0.04) < 1e-9 && Math.abs(c.targets[0].y - 0.9) < 1e-9);
  assert.equal(c.progress, 0);
  assert.equal(c.fit, null);
  assert.equal(h.bridge.status().sensors[0].background.ready, true);
  assert.ok(fs.existsSync(path.join(dir, 'background.json')));

  // --- target 1: the ring fills only while the probe holds still ---
  world.circles = [ball(0.4, 3.6)];
  h.seconds(0.8);
  c = h.cal();
  assert.ok(c.progress > 0.2 && c.progress < 0.8, 'ring part filled: ' + c.progress);
  world.circles = [ball(0.45, 3.6)];                     // the hand slips by 5 cm
  h.step(2);
  assert.equal(h.cal().progress, 0, 'ring empties when the probe moves');
  h.seconds(0.6);
  assert.ok(h.cal().progress > 0 && h.cal().progress < 0.5, 'and starts again from nothing');
  world.circles = [ball(0.56, 3.5)];                     // taken off and put back elsewhere
  h.step(2);
  assert.equal(h.cal().progress, 0);
  world.circles = [];
  h.step(3);
  assert.equal(h.cal().progress, 0, 'nothing on the wall, nothing in the ring');
  world.circles = [ball(0.4, 3.6)];
  c = h.until('lift', 0, 3);
  assert.equal(c.progress, 1);
  assert.equal(c.targets[0].state, 'done');
  // The next target waits until the probe has left the wall.
  h.seconds(1.5);
  assert.equal(h.cal().phase, 'lift');
  world.circles = [];
  h.seconds(0.3);
  assert.equal(h.cal().phase, 'lift', 'half a second of clear wall first');
  c = h.until('target', 1, 1);

  // --- target 2: only a blob the right distance from the first point is accepted ---
  world.circles = [ball(5, 3.6)];                        // a bystander's leg in mid wall
  h.seconds(2);
  c = h.cal();
  assert.equal(c.phase, 'target');
  assert.equal(c.progress, 0);
  world.circles = [ball(9.6, 3.6)];
  c = h.until('lift', 1, 3);
  // Two points: a provisional fit, mirror decided by where the sensor must be.
  assert.equal(c.fit.ok, true);
  assert.equal(c.fit.n, 2);
  assert.equal(c.fit.mirror, true);
  assert.equal(c.fit.mirrorDecided, 'prior');
  assert.equal(c.fit.level, 'red');
  world.circles = [];

  // --- target 3: two objects in the gate are refused, one is taken ---
  c = h.until('target', 2);
  const t3 = c.targets[2];
  world.circles = [ball(t3.u / 200, t3.v / 200), ball(t3.u / 200 - 0.25, t3.v / 200 + 0.1)];
  h.seconds(2);
  c = h.cal();
  assert.equal(c.phase, 'target');
  assert.equal(c.hint, 'two-objects');
  assert.equal(c.progress, 0);
  // Something far from where the target must be is simply ignored, alone or beside the probe.
  world.circles = [ball(2, 1)];
  h.seconds(2.5);
  assert.equal(h.cal().phase, 'target');
  assert.equal(h.cal().progress, 0);
  assert.equal(h.cal().hint, null);
  world.circles = [ball(t3.u / 200, t3.v / 200), ball(2, 1)];
  c = h.until('lift', 2, 3);
  assert.equal(c.fit.mirrorDecided, 'data');
  assert.ok(c.targets[2].residualCm < 2, 'the point taken is the one on the target: ' + c.targets[2].residualCm);
  world.circles = [];

  // --- skip one, do the rest, a centimetre or two off each time ---
  h.until('target', 3);
  assert.deepEqual(h.cmd({ cmd: 'skip' }), { ok: true });
  assert.equal(h.cal().targets[3].state, 'skipped');
  const slips = [[0.01, -0.01], [-0.015, 0.01], [0.01, 0.015], [-0.01, -0.01]];
  for (let i = 4; i < 8; i++) h.touch(i, slips[i - 4]);
  c = h.until('review');
  assert.equal(c.index, -1);
  assert.equal(c.done, 7);
  assert.equal(c.canAccept, true);
  assert.equal(c.fit.n, 7);
  assert.equal(c.fit.model, 'similarity');
  assert.ok(c.fit.rmsCm < 2.5, 'rms ' + c.fit.rmsCm);
  assert.equal(c.fit.points.length, 7);
  assert.ok(c.targets[0].residualCm !== null && c.targets[3].residualCm === null);

  // --- redo the skipped one from the review, then accept ---
  assert.deepEqual(h.cmd({ cmd: 'redo', index: 3 }), { ok: true, index: 3 });
  c = h.cal();
  assert.equal(c.phase, 'target');
  assert.equal(c.index, 3);
  assert.equal(c.canAccept, false);
  h.touch(3);
  c = h.until('review', undefined, 3);
  assert.equal(c.fit.n, 8);
  assert.equal(c.fit.level, 'green', JSON.stringify(c.fit.checks));
  assert.equal(c.needForce, false);
  assert.ok(Math.abs(c.fit.widthM - 10) < 0.05);
  assert.ok(Math.abs(c.fit.sensor.aboveTopM - 0.25) < 0.05 && Math.abs(c.fit.sensor.fromLeftM - 5.1) < 0.05);

  assert.equal(fs.existsSync(path.join(dir, 'calibration.json')), false, 'nothing is saved before accept');
  const accepted = h.cmd({ cmd: 'accept' });
  assert.deepEqual(accepted, { ok: true, sensors: [h.id], mode: 'verify' });
  c = h.cal();
  assert.equal(c.active, false);
  assert.equal(c.last.result, 'accepted');
  assert.equal(c.last.fit.n, 8);
  const saved = JSON.parse(fs.readFileSync(path.join(dir, 'calibration.json'), 'utf8'));
  assert.equal(saved.sensors[h.id].fit.model, 'similarity');
  assert.equal(saved.sensors[h.id].preset, 'reach');
  assert.ok(matrixError(world, saved.sensors[h.id].fit.matrix) < 3, 'fit error ' + matrixError(world, saved.sensors[h.id].fit.matrix).toFixed(2) + ' cm');
  // Every lidar.cal message on the way was well formed.
  for (const m of h.of('lidar.cal')) assert.equal(typeof m.active, 'boolean');
  assert.ok(h.of('lidar.cal').length > 100);

  // --- a new process: calibration and background are back, hits flow at once ---
  const again = harness(world, dir);
  assert.equal(again.bridge.mode, 'run');
  assert.equal(again.bridge.status().calibrated, true);
  again.step(5);
  const s = again.bridge.status();
  assert.equal(s.detecting, true);
  assert.equal(s.sensors[0].calibrated, true);
  assert.equal(s.sensors[0].background.ready, true);
  assert.deepEqual(s.sensors[0].warnings, []);
  world.circles = [ball(3, 1.5)];
  again.step(1);
  world.circles = [];
  again.step(5);
  const hits = again.of('cmd');
  assert.equal(hits.length, 1);
  assert.equal(hits[0].c, 'hit');
  assert.ok(Math.abs(hits[0].x - 0.3) < 0.01 && Math.abs(hits[0].y - 0.375) < 0.02, JSON.stringify(hits[0]));
});

test('calibration: cancel keeps the previous calibration; a full-wall preset works too', () => {
  const world = makeWorld({ yaw: -2, seed: 8 });
  const dir = tmpDir();
  const h = harness(world, dir);
  h.calibrate('full');
  const file = path.join(dir, 'calibration.json');
  const before = fs.readFileSync(file, 'utf8');
  assert.equal(JSON.parse(before).sensors[h.id].preset, 'full');
  assert.ok(matrixError(world, JSON.parse(before).sensors[h.id].fit.matrix) < 2);

  // A second session, abandoned half way.
  assert.equal(h.cmd({ cmd: 'calibrate', preset: 'reach', background: false }).ok, true);
  assert.equal(h.cal().phase, 'target', 'no background step when asked to keep the old one');
  h.touch(0, [0.3, 0]);                                  // and a badly placed point
  h.touch(1);
  assert.deepEqual(h.cmd({ cmd: 'cancel' }), { ok: true });
  assert.equal(h.cal().active, false);
  assert.equal(h.cal().last.result, 'cancelled');
  assert.equal(h.bridge.mode, 'run');
  assert.equal(fs.readFileSync(file, 'utf8'), before);
  world.circles = [ball(8, 1)];
  h.step(1);
  world.circles = [];
  h.step(3);
  const hit = h.of('cmd').pop();
  assert.ok(Math.abs(hit.x - 0.8) < 0.01 && Math.abs(hit.y - 0.25) < 0.02, 'still the first calibration: ' + JSON.stringify(hit));
  assert.equal(h.cmd({ cmd: 'cancel' }).error, 'nothing-to-cancel');
  assert.equal(h.cmd({ cmd: 'accept' }).error, 'no-session');
  assert.equal(h.cmd({ cmd: 'calibrate', preset: 'sideways' }).error, 'unknown-preset');
});

test('calibration: two points can be accepted only by force, and say why', () => {
  const world = makeWorld({ seed: 3 });
  const h = harness(world);
  h.step(40);
  h.cmd({ cmd: 'calibrate' });
  // Nobody comes: after a while the wall says the probe is not seen.
  h.until('target', 0);
  assert.equal(h.cal().hint, null);
  h.seconds(6.5);
  assert.equal(h.cal().hint, 'not-seen');
  // The probe is taken but left on the wall: the wall asks for it to be removed.
  world.circles = [ball(0.4, 3.6)];
  h.until('lift', 0);
  h.seconds(3.5);
  assert.equal(h.cal().phase, 'lift');
  assert.equal(h.cal().hint, 'remove-probe');
  world.circles = [];
  h.until('target', 1);
  assert.equal(h.cal().hint, null);
  assert.equal(h.cmd({ cmd: 'accept' }).error, 'not-in-review');
  h.touch(1);
  assert.deepEqual(h.cmd({ cmd: 'finish' }), { ok: true });
  const c = h.cal();
  assert.equal(c.phase, 'review');
  assert.equal(c.needForce, true);
  const refused = h.cmd({ cmd: 'accept' });
  assert.equal(refused.error, 'needs-force');
  assert.ok(refused.checks.some((k) => k.id === 'points'));
  assert.equal(h.bridge.status().calibrated, false);
  assert.equal(h.cmd({ cmd: 'accept', force: true }).ok, true);
  assert.equal(h.bridge.state().calibration[h.id].forced, true);
  assert.ok(matrixError(world, h.bridge.state().calibration[h.id].fit.matrix) < 6);
});

test('calibration: a bad point is flagged in the review and can be redone', () => {
  const world = makeWorld({ yaw: 1, seed: 21 });
  const h = harness(world);
  h.step(40);
  h.cmd({ cmd: 'calibrate', preset: 'reach' });
  for (let i = 0; i < 8; i++) h.touch(i, i === 5 ? [0.2, 0.1] : null);   // target 6 pressed 22 cm off
  let c = h.until('review');
  assert.deepEqual(c.fit.outliers, [5]);
  assert.equal(c.targets[5].flagged, true);
  assert.equal(c.fit.level, 'red');
  assert.equal(h.cmd({ cmd: 'accept' }).error, 'needs-force');
  h.cmd({ cmd: 'redo', index: 5 });
  h.touch(5);
  c = h.until('review');
  assert.deepEqual(c.fit.outliers, []);
  assert.equal(c.fit.level, 'green');
  assert.equal(h.cmd({ cmd: 'accept' }).ok, true);
});

test('calibration: a hold time of 4 s can still capture a target', () => {
  const dir = tmpDir();
  fs.writeFileSync(path.join(dir, 'settings.json'), JSON.stringify(Object.assign({ dwellTime: 4 }, OLD_WALL)));
  const world = makeWorld();
  const h = harness(world, dir);
  h.step(40);
  h.cmd({ cmd: 'calibrate', preset: 'reach' });
  const c = h.until('target', 0);
  const tg = c.targets[0];
  world.circles = [ball(tg.u / world.px, tg.v / world.px)];
  // 4 s plus the 0.3 s start: more than the 90 positions a track keeps.
  assert.equal(h.until('lift', 0, 8).targets[0].state, 'done');
});

test('a long throw test is not ended by the idle timeout; a forgotten one is', () => {
  const world = makeWorld();
  const h = harness(world);
  h.calibrate();
  assert.equal(h.cmd({ cmd: 'test', on: true }).ok, true);
  assert.equal(h.bridge.wallPage, 'calibrate');
  const hit = () => h.bridge._hit({ x: 0.5, y: 0.5, u: 1000, v: 400, tSeen: h.t, width: 0.15, range: 2, intensity: 100 }, h.t);
  // A ball every 10 minutes for 40 minutes: still the throw test.
  for (let i = 0; i < 4; i++) { h.t += 600; h.bridge.tick(h.t); hit(); }
  assert.equal(h.bridge.mode, 'test');
  assert.equal(h.bridge.test.hits, 4);
  // Then nothing for 21 minutes: back to the game.
  h.t += 21 * 60; h.bridge.tick(h.t);
  assert.equal(h.bridge.wallPage, 'game');
  assert.equal(h.bridge.mode, 'run');
});

test('calibration fails cleanly when the sensor stops during the background capture', () => {
  const world = makeWorld();
  const h = harness(world);
  h.step(40);
  h.cmd({ cmd: 'calibrate' });
  h.seconds(3.5);                                        // into the capture
  for (let i = 0; i < 150; i++) { h.t += PERIOD; h.bridge.tick(h.t); }   // cable pulled
  const c = h.cal();
  assert.equal(c.active, false);
  assert.equal(c.last.result, 'failed');
  assert.equal(h.bridge.mode, 'idle');
  assert.equal(h.bridge.status().sensors[0].online, false);
  assert.ok(h.bridge.status().noData);
  assert.ok(h.bridge.status().hints.length >= 4);
});

test('run mode: one hit per ball, sent to the game first; obstructions are reported', () => {
  const world = makeWorld({ yaw: 1 });
  const h = harness(world);
  h.calibrate();
  assert.equal(h.bridge.mode, 'verify');
  assert.deepEqual(h.cmd({ cmd: 'game' }), { ok: true, mode: 'run' });
  assert.deepEqual(h.of('nav').pop(), { to: 'game' });
  h.msgs.length = 0;

  // Twenty balls, each in the plane for one or two scans.
  const rnd = random(2);
  const thrown = [];
  for (let i = 0; i < 20; i++) {
    const X = 0.3 + rnd() * 9.4, Y = 0.2 + rnd() * 3.3;
    thrown.push([X, Y]);
    world.circles = [ball(X, Y)];
    h.step(1 + (i % 2));
    world.circles = [];
    h.step(12);
  }
  const hits = h.of('cmd'), details = h.of('lidar.hit');
  assert.equal(hits.length, 20);
  assert.equal(details.length, 20);
  hits.forEach((hit, i) => {
    assert.deepEqual(Object.keys(hit), ['c', 'x', 'y'], 'exactly the message the game already understands');
    assert.ok(hit.x >= 0 && hit.x <= 1 && hit.y >= 0 && hit.y <= 1);
    const err = Math.hypot(hit.x * 10 - thrown[i][0], hit.y * 4 - thrown[i][1]);
    assert.ok(err < 0.06, 'ball ' + i + ' off by ' + (err * 100).toFixed(1) + ' cm');
  });
  // The game message leaves before the detailed one.
  const order = h.msgs.filter((m) => m.t === 'cmd' || m.t === 'lidar.hit').map((m) => m.t);
  for (let i = 0; i < order.length; i += 2) assert.deepEqual(order.slice(i, i + 2), ['cmd', 'lidar.hit']);
  const d = details[0];
  assert.equal(d.mode, 'run');
  assert.equal(d.sensor, h.id);
  assert.equal(d.kind, 'ball');
  assert.ok(d.points >= 2 && d.widthM > 0.05 && d.rangeM > 0.3 && d.latencyMs >= 0 && d.latencyMs < 40);
  assert.equal(details[19].count, 20);
  let s = h.bridge.status();
  assert.equal(s.hits.total, 20);
  assert.equal(s.latency.n, 20);
  assert.ok(s.latency.medianMs > 0 && s.latency.p95Ms <= 40);
  assert.deepEqual(s.obstructions, []);

  // Outside the wall: nothing, however long it stays.
  world.circles = [ball(-0.3, 2.5), ball(10.8, 3.5, 0.4)];
  h.seconds(2);
  assert.equal(h.of('cmd').length, 20);

  // A hand on the wall: one hit, then an obstruction in the status until it leaves.
  world.circles = [ball(2, 2, 0.1)];
  h.seconds(2);
  assert.equal(h.of('cmd').length, 21);
  s = h.bridge.status();
  assert.equal(s.obstructions.length, 1);
  assert.ok(Math.abs(s.obstructions[0].x - 0.2) < 0.01 && Math.abs(s.obstructions[0].y - 0.5) < 0.02);
  world.circles = [];
  h.seconds(1);
  assert.deepEqual(h.bridge.status().obstructions, []);
  assert.equal(h.of('cmd').length, 21);
});

test('verify mode shows what is in the plane and sends nothing to the game', () => {
  const world = makeWorld({ mirror: true });
  const h = harness(world);
  h.calibrate();
  assert.equal(h.bridge.mode, 'verify');                  // accept leads straight into verify
  h.msgs.length = 0;
  world.circles = [ball(7, 1.2)];
  h.seconds(1);
  const live = h.of('lidar.live');
  assert.ok(live.length >= 15 && live.length <= 22, 'about 20 a second: ' + live.length);
  const last = live.pop();
  assert.equal(last.mode, 'verify');
  assert.equal(last.blobs.length, 1);
  assert.ok(Math.abs(last.blobs[0].x - 0.7) < 0.01 && Math.abs(last.blobs[0].y - 0.3) < 0.02, JSON.stringify(last.blobs[0]));
  assert.equal(last.blobs[0].sensor, h.id);
  assert.equal(h.of('cmd').length, 0);
  assert.equal(h.of('lidar.hit').length, 0);
  world.circles = [];
  h.seconds(0.3);
  assert.deepEqual(h.of('lidar.live').pop().blobs, []);
  assert.deepEqual(h.cmd({ cmd: 'verify', on: false }), { ok: true, mode: 'run' });
  h.msgs.length = 0;
  h.seconds(0.5);
  assert.equal(h.of('lidar.live').length, 0);
  assert.deepEqual(h.cmd({ cmd: 'verify', on: true }), { ok: true, mode: 'verify' });
});

test('throw test counts hits and gives a percentage; nothing reaches the game', () => {
  const world = makeWorld();
  const h = harness(world);
  h.calibrate();
  let r = h.cmd({ cmd: 'test', on: true });
  assert.equal(r.ok, true);
  assert.equal(h.bridge.mode, 'test');
  h.msgs.length = 0;
  for (let i = 0; i < 9; i++) {
    world.circles = [ball(1 + i, 1 + (i % 3))];
    h.step(1);
    world.circles = [];
    h.step(10);
  }
  assert.equal(h.of('cmd').length, 0);
  const shown = h.of('lidar.hit');
  assert.equal(shown.length, 9);
  assert.equal(shown[8].mode, 'test');
  assert.equal(shown[8].count, 9);
  r = h.cmd({ cmd: 'test', thrown: 10 });
  assert.deepEqual(r.test, { on: true, hits: 9, thrown: 10, pct: 90 });
  assert.deepEqual(h.bridge.status().test, { on: true, hits: 9, thrown: 10, pct: 90 });
  r = h.cmd({ cmd: 'test', on: false });
  assert.equal(r.mode, 'run');
  assert.equal(h.bridge.status().test.pct, 90, 'the result stays readable after the test');
});

test('quiet check: an empty scene gives zero hits and reports how close the noise came', () => {
  const world = makeWorld();
  const h = harness(world);
  h.calibrate();
  h.cmd({ cmd: 'game' });
  assert.deepEqual(h.cmd({ cmd: 'quiet', seconds: 10 }), { ok: true, seconds: 10 });
  assert.equal(h.bridge.mode, 'quiet');
  h.seconds(5);
  let q = h.bridge.status().quiet;
  assert.equal(q.running, true);
  assert.ok(q.remaining > 4 && q.remaining < 6);
  h.seconds(5.2);
  q = h.bridge.status().quiet;
  assert.equal(q.running, false);
  assert.equal(q.result.pass, true);
  assert.equal(q.result.hits, 0);
  assert.ok(q.result.worstNearerCm > 0.3 && q.result.worstNearerCm < 3, 'noise came within ' + q.result.worstNearerCm + ' cm');
  assert.equal(q.result.marginCm, 4);
  assert.equal(h.bridge.mode, 'run');

  // Something enters during the check: it fails, and the hit was not sent to the game.
  h.msgs.length = 0;
  h.cmd({ cmd: 'quiet', seconds: 5 });
  h.seconds(1);
  world.circles = [ball(4, 2)];
  h.step(1);
  world.circles = [];
  h.seconds(4.5);
  q = h.bridge.status().quiet;
  assert.equal(q.result.pass, false);
  assert.equal(q.result.hits, 1);
  assert.equal(h.of('cmd').length, 0);
  assert.equal(h.of('lidar.hit')[0].mode, 'quiet');
});

test('background on its own: captured, saved, and required to match the sensor setting', () => {
  const world = makeWorld();
  const dir = tmpDir();
  const h = harness(world, dir);
  h.calibrate();
  h.cmd({ cmd: 'game' });
  // A cabinet is rolled against the wall. It fires once, then blocks its place.
  world.segments.push([6, 3.4, 6.6, 3.4], [6, 3.4, 6, 4.05], [6.6, 3.4, 6.6, 4.05]);
  h.seconds(2);
  assert.equal(h.bridge.status().obstructions.length, 1);
  // The technician recaptures the background from the phone.
  h.msgs.length = 0;
  assert.deepEqual(h.cmd({ cmd: 'background', delay: 1 }), { ok: true, delay: 1, seconds: 3 });
  h.step(2);
  assert.deepEqual(h.cal().capture.phase, 'delay');
  assert.equal(h.bridge.status().capture.phase, 'delay');
  assert.equal(h.bridge.status().detecting, false);
  h.seconds(4.2);
  assert.equal(h.bridge.status().capture, null);
  assert.equal(h.bridge.lastBackground.ok, true);
  assert.equal(h.bridge.mode, 'run');
  h.seconds(1);
  assert.deepEqual(h.bridge.status().obstructions, []);
  world.circles = [ball(6.3, 3.0)];                      // a ball just above the cabinet
  h.step(1);
  world.circles = [];
  h.step(5);
  assert.equal(h.of('cmd').length, 1);

  // Someone sets the sensor to another resolution: the background no longer applies.
  const fine = makeWorld({ step: 24, phase: 36 });
  h.world = fine;
  for (let i = 0; i < 10; i++) { h.t += PERIOD; h.bridge.feedScan(h.id, fine.scan(h.t), h.t); h.bridge.tick(h.t); }
  const s = h.bridge.status();
  assert.deepEqual(s.sensors[0].warnings, ['background-mismatch']);
  assert.equal(s.sensors[0].stepDeg, 0.24);
  assert.equal(s.detecting, false);
});

test('settings: validated, clamped, saved, applied at once', () => {
  const world = makeWorld();
  const dir = tmpDir();
  const h = harness(world, dir);
  let r = h.cmd({ cmd: 'settings', set: { ballDiameter: 0.2, margin: 5, minPoints: 2.6, singlePoint: 'off', bottomStrip: 0.3, fastPath: false, wallWidth: 9.6, nonsense: 1, probe: 'foot', reachHeight: 'high' } });
  assert.equal(r.ok, true);
  assert.deepEqual(r.rejected.sort(), ['nonsense', 'probe', 'reachHeight']);
  assert.equal(r.settings.ballDiameter, 0.2);
  assert.equal(r.settings.margin, 0.3);                  // clamped to its upper limit
  assert.equal(r.settings.minPoints, 3);
  assert.equal(r.settings.singlePoint, 'off');
  assert.equal(r.settings.fastPath, false);
  const st = h.bridge.state();
  assert.equal(st.derived.bottomStrip, 0.3);
  assert.equal(st.derived.probeDiameter, 0.2);
  assert.ok(Math.abs(st.derived.mergeGate - 0.4) < 1e-9);
  assert.equal(st.presets.reach[1].u, 1920, 'targets are placed for the real wall width');
  assert.ok(st.settingsSpec.ballDiameter && st.stage.w === 2000);
  // A new process reads them back.
  const again = new Bridge({ dataDir: dir });
  assert.equal(again.settings.ballDiameter, 0.2);
  assert.equal(again.settings.wallWidth, 9.6);
  assert.equal(again.merger.s.singlePoint, 'off');
  r = again.command({ cmd: 'settings', set: { bottomStrip: null } });
  assert.equal(again.state().derived.bottomStrip, 0.25);
  r = again.command({ cmd: 'settings', reset: true });
  assert.deepEqual(r.settings, defaults());
  // Only what differs from the defaults is stored, with a version.
  again.command({ cmd: 'settings', set: { ballDiameter: 0.12 } });
  assert.deepEqual(JSON.parse(fs.readFileSync(path.join(dir, 'settings.json'), 'utf8')), { version: 2, ballDiameter: 0.12 });
  // A damaged settings file is not fatal: the copy kept by the last save is used, and the
  // status says so.
  fs.writeFileSync(path.join(dir, 'settings.json'), '{ not json');
  fs.writeFileSync(path.join(dir, 'calibration.json'), '[]');
  const fallback = new Bridge({ dataDir: dir });
  assert.deepEqual(fallback.settings, defaults(), 'the .bak holds the reset settings');
  assert.ok(fallback.status().warnings.some((w) => w.code === 'file' && /settings\.json could not be read.*\.bak/.test(w.text)));
  fs.rmSync(path.join(dir, 'settings.json.bak'));
  const broken = new Bridge({ dataDir: dir });
  assert.deepEqual(broken.settings, defaults());
  assert.equal(broken.mode, 'idle');
  assert.ok(broken.status().warnings.some((w) => w.code === 'file' && /settings\.json could not be read/.test(w.text)));
  // A file saved with a byte order mark (Notepad, PowerShell 5) reads normally.
  fs.writeFileSync(path.join(dir, 'settings.json'), '﻿' + JSON.stringify({ ballDiameter: 0.12, planeOffset: 0.095 }));
  const bom = new Bridge({ dataDir: dir });
  assert.equal(bom.settings.ballDiameter, 0.12);
  assert.equal(bom.settings.planeOffset, 0.095);
  assert.ok(!bom.status().warnings.some((w) => w.code === 'file' && /settings\.json/.test(w.text)));
  // The calibration file written above holds valid JSON of the wrong shape: that is said too.
  assert.ok(bom.status().warnings.some((w) => w.code === 'file' && /calibration\.json does not hold what this program expects/.test(w.text)));
});

test('settings: a whole-object file from an older checkout gives up its old defaults, nothing else', () => {
  const dir = tmpDir();
  const old = Object.assign(defaults(), { wallWidth: 10, wallBottom: 0, bottomStrip: null, mergeWindow: 0.25, ballDiameter: 0.12 });
  delete old.wallHeight; delete old.minWidth;
  fs.writeFileSync(path.join(dir, 'settings.json'), JSON.stringify(old));
  const b = new Bridge({ dataDir: dir });
  assert.equal(b.settings.wallWidth, 5);
  assert.equal(b.settings.wallBottom, 0.4);
  assert.equal(b.settings.bottomStrip, 0);
  assert.equal(b.settings.mergeWindow, 0.15);
  assert.equal(b.settings.ballDiameter, 0.12, 'a setting the technician changed stays');
  const w = b.status().warnings.find((x) => x.code === 'settings-migrated');
  assert.ok(w && /wallWidth/.test(w.text));
  assert.deepEqual(JSON.parse(fs.readFileSync(path.join(dir, 'settings.json'), 'utf8')), { version: 2, ballDiameter: 0.12 });
  // A file written by this version (it has wallHeight) keeps the same values.
  const kept = tmpDir();
  fs.writeFileSync(path.join(kept, 'settings.json'), JSON.stringify(OLD_WALL));
  assert.equal(new Bridge({ dataDir: kept }).settings.wallWidth, 10);
});

test('status: sensor health, wall layout check, moving a calibration to another address', () => {
  const world = makeWorld();
  const h = harness(world);
  h.calibrate();
  h.cmd({ cmd: 'game' });
  h.seconds(2.5);
  let s = h.bridge.status();
  const sensor = s.sensors[0];
  assert.equal(sensor.online, true);
  assert.ok(Math.abs(sensor.scansPerS - 31.25) < 1, 'scan rate ' + sensor.scansPerS);
  assert.equal(sensor.beams, 562);
  assert.equal(sensor.stepDeg, 0.48);
  assert.ok(sensor.pointsPerScan > 300);
  assert.equal(sensor.fit.model, 'similarity');
  assert.equal(s.mode, 'run');
  assert.equal(s.wallPage, 'game');
  assert.deepEqual(s.warnings, []);
  assert.ok(h.of('lidar').length >= 8, 'status goes out about four times a second');

  // The wall pages report the size they are drawn at; a game page of another size is flagged.
  assert.equal(h.cmd({ cmd: 'viewport', page: 'calibrate', w: 2000, h: 800, dpr: 1 }).ok, true);
  assert.equal(h.cmd({ cmd: 'viewport', page: 'sideways', w: 1, h: 1 }).error, 'bad-page');
  h.calibrate();                                         // the calibration remembers 2000 x 800
  h.cmd({ cmd: 'game' });
  h.cmd({ cmd: 'viewport', page: 'game', w: 2000, h: 801, dpr: 1 });
  assert.equal(h.bridge.status().wall.changed, false);
  h.cmd({ cmd: 'viewport', page: 'game', w: 1687, h: 675, dpr: 1 });
  s = h.bridge.status();
  assert.equal(s.wall.changed, true);
  assert.deepEqual(s.warnings.map((w) => w.code), ['layout-changed']);

  // Settings that fight each other are pointed out; an internal fault is shown, not fatal.
  h.cmd({ cmd: 'viewport', page: 'game', w: 2000, h: 800, dpr: 1 });
  h.cmd({ cmd: 'settings', set: { planeOffset: 0.03 } });
  assert.deepEqual(h.bridge.status().warnings.map((w) => w.code), ['plane-offset']);
  h.cmd({ cmd: 'settings', set: { planeOffset: 0.1 } });
  h.bridge._fault(new Error('boom'));
  s = h.bridge.status();
  assert.deepEqual(s.warnings.map((w) => w.code), ['internal']);
  assert.equal(s.counters.faults, 1);
  h.step(3);
  assert.equal(h.bridge.status().sensors[0].online, true);

  // The same unit under a new address: an explicit move, never a silent one.
  const other = harness(world, h.bridge.dataDir, '10.10.10.55');
  other.step(5);
  s = other.bridge.status();
  assert.equal(s.sensors[0].calibrated, false);
  assert.ok(s.warnings.some((w) => w.code === 'sensor-missing'));
  assert.equal(other.cmd({ cmd: 'adopt', from: h.id, to: '10.10.10.55' }).ok, true);
  assert.equal(other.bridge.status().sensors[0].calibrated, true);
  assert.equal(other.cmd({ cmd: 'forget', sensor: '10.10.10.55' }).ok, true);
  assert.equal(other.bridge.status().calibrated, false);
  assert.equal(other.bridge.mode, 'idle');
});

test('a forgotten technician session returns to the game after twenty minutes', () => {
  const world = makeWorld();
  const h = harness(world);
  h.calibrate();
  assert.equal(h.bridge.wallPage, 'calibrate');
  h.step(5);
  h.t += 21 * 60;
  h.step(2);
  assert.equal(h.bridge.mode, 'run');
  assert.equal(h.bridge.wallPage, 'game');
  assert.deepEqual(h.of('nav').pop(), { to: 'game' });
});

test('two sensors: calibrated together, one ball is one hit, either sensor alone is enough', () => {
  const left = makeWorld({ sensorX: 2.5, yaw: 1, seed: 11 }), right = makeWorld({ sensorX: 7.5, yaw: -1, mirror: true, seed: 12, phase: 40 });
  const dir = tmpDir();
  const bridge = new Bridge({ dataDir: oldWall(dir) });
  const msgs = [];
  bridge.on('msg', (t, d) => msgs.push({ t, d }));
  let t = 100;
  // The two units spin out of step with each other.
  const step = (n, only) => {
    for (let i = 0; i < (n || 1); i++) {
      t += PERIOD;
      if (only !== 'right') bridge.feedScan('10.10.10.101', left.scan(t), t);
      if (only !== 'left') bridge.feedScan('10.10.10.102', right.scan(t + 0.013), t + 0.013);
      bridge.tick(t + 0.013);
    }
  };
  const put = (list) => { left.circles = list; right.circles = list; };
  step(40);
  assert.equal(bridge.command({ cmd: 'calibrate', preset: 'reach' }).ok, true);
  for (let i = 0; i < 8; i++) {
    let c;
    for (let k = 0; k < 400 && !((c = bridge.calState()).phase === 'target' && c.index === i); k++) step();
    put([ball(c.targets[i].u / 200, c.targets[i].v / 200)]);
    for (let k = 0; k < 200 && bridge.calState().phase !== 'lift'; k++) step();
    assert.deepEqual(bridge.calState().targets[i].sensors.sort(), ['10.10.10.101', '10.10.10.102'], 'both sensors took target ' + i);
    put([]);
  }
  for (let k = 0; k < 100 && bridge.calState().phase !== 'review'; k++) step();
  const review = bridge.calState();
  assert.equal(review.phase, 'review');
  assert.deepEqual(Object.keys(review.fits).sort(), ['10.10.10.101', '10.10.10.102']);
  assert.equal(review.fits['10.10.10.101'].mirror, false);
  assert.equal(review.fits['10.10.10.102'].mirror, true);
  assert.deepEqual(bridge.command({ cmd: 'accept' }).sensors.sort(), ['10.10.10.101', '10.10.10.102']);
  const saved = JSON.parse(fs.readFileSync(path.join(dir, 'calibration.json'), 'utf8'));
  assert.ok(matrixError(left, saved.sensors['10.10.10.101'].fit.matrix) < 2);
  assert.ok(matrixError(right, saved.sensors['10.10.10.102'].fit.matrix) < 2);

  bridge.command({ cmd: 'game' });
  msgs.length = 0;
  const game = () => msgs.filter((m) => m.t === 'cmd');
  // Seen by both.
  put([ball(5, 2)]);
  step(2);
  put([]);
  step(10);
  assert.equal(game().length, 1);
  assert.ok(Math.abs(game()[0].d.x - 0.5) < 0.01 && Math.abs(game()[0].d.y - 0.5) < 0.02);
  // In the plane only while the left sensor's beam was elsewhere: the right one catches it.
  right.circles = [ball(8, 1)];
  step(1);
  put([]);
  step(10);
  assert.equal(game().length, 2);
  assert.equal(msgs.filter((m) => m.t === 'lidar.hit').pop().d.sensor, '10.10.10.102');
  // One unit fails: the other carries on, and the status names the silent one.
  put([ball(3, 3)]);
  step(1, 'left');
  put([]);
  step(40, 'left');
  assert.equal(game().length, 3);
  const s = bridge.status();
  assert.deepEqual(s.sensors.map((x) => x.online), [true, false]);
  assert.ok(s.warnings.some((w) => w.code === 'no-data' && w.sensor === '10.10.10.102'));
  assert.equal(s.detecting, true);
});

// ---------------------------------------------------------------------------------------
// Packets: the per-packet fast path, recordings, replay, UDP

// Calibration and background for a world, written straight into a data folder.
function seed(dir, world, id) {
  const scans = [];
  for (let i = 0; i < 94; i++) scans.push(world.scan(i * PERIOD));
  const bg = Background.fromScans(scans);
  const targets = calib.targets('full', {});
  const inv = calib.invert(world.truth());
  const fit = calib.solve(targets.map((t) => { const p = calib.apply(inv, t.u, t.v); return { id: t.id, x: p.u, y: p.v, u: t.u, v: t.v }; }), {});
  fs.mkdirSync(dir, { recursive: true });
  fs.writeFileSync(path.join(dir, 'calibration.json'), JSON.stringify({ version: 1, sensors: { [id]: { fit, preset: 'full', probe: { type: 'ball', diameter: 0.15 }, acceptedAt: new Date().toISOString() } } }));
  fs.writeFileSync(path.join(dir, 'background.json'), JSON.stringify({ version: 1, sensors: { [id]: bg.toJSON() } }));
}

// Packets of `seconds` of the world; balls = [{ at, x, y, hold }] appear at `at` seconds for
// `hold` seconds (default: one revolution).
function stream(world, seconds, balls) {
  const gen = world.packets(0);
  const out = [];
  for (;;) {
    const t = out.length ? out[out.length - 1].t : 0;
    if (t >= seconds) break;
    world.circles = (balls || []).filter((b) => t >= b.at && t < b.at + (b.hold || PERIOD)).map((b) => ball(b.x, b.y));
    out.push(gen.next());
  }
  world.circles = [];
  return out;
}

const THROWS = [{ at: 1.0, x: 2, y: 1 }, { at: 1.5, x: 8.5, y: 3.2 }, { at: 2.0, x: 5, y: 2, hold: 0.07 }, { at: 2.6, x: 0.6, y: 3.5 }, { at: 3.1, x: 9.5, y: 0.5 }];

function feedPackets(dir, world, packets, id) {
  const bridge = new Bridge({ dataDir: dir });
  const hits = [];
  bridge.on('msg', (t, d) => { if (t === 'lidar.hit') hits.push(d); });
  for (const p of packets) { bridge.feed(id, p.buf, p.t); bridge.tick(p.t); }
  return { bridge, hits };
}

test('packets: hits leave a millisecond or two after the beam passed the ball', () => {
  const world = makeWorld({ yaw: 1 });
  const dir = tmpDir();
  seed(dir, world, '10.10.10.101');
  const packets = stream(world, 4, THROWS);
  const fast = feedPackets(dir, world, packets, '10.10.10.101');
  assert.equal(fast.hits.length, THROWS.length);
  fast.hits.forEach((h, i) => assert.ok(Math.hypot(h.x * 10 - THROWS[i].x, h.y * 4 - THROWS[i].y) < 0.06, JSON.stringify(h)));
  const latency = fast.hits.map((h) => h.latencyMs);
  assert.ok(Math.max(...latency) < 3.5, 'per-packet latencies ' + latency.join(', ') + ' ms');
  const s = fast.bridge.status().sensors[0];
  assert.ok(Math.abs(s.packetsPerS - 977) < 15, 'packets per second ' + s.packetsPerS);
  assert.ok(Math.abs(s.scansPerS - 31.25) < 1);
  assert.equal(s.lostPackets, 0);

  // The same packets judged revolution by revolution: the same hits, later.
  fs.writeFileSync(path.join(dir, 'settings.json'), JSON.stringify({ fastPath: false }));
  const slow = feedPackets(dir, world, packets, '10.10.10.101');
  assert.equal(slow.hits.length, THROWS.length);
  slow.hits.forEach((h, i) => { assert.equal(h.x, fast.hits[i].x); assert.equal(h.y, fast.hits[i].y); });
  const slowLatency = slow.hits.map((h) => h.latencyMs);
  assert.ok(Math.max(...slowLatency) > 8 && Math.max(...slowLatency) < 36, 'per-revolution latencies ' + slowLatency.join(', ') + ' ms');
  assert.ok(slowLatency.reduce((a, b) => a + b) > 3 * latency.reduce((a, b) => a + b));
});

test('packets: stray datagrams are ignored, lost packets are survived', () => {
  const world = makeWorld();
  const dir = tmpDir();
  seed(dir, world, 'unit');
  const packets = stream(world, 3, [{ at: 1.0, x: 3, y: 2 }, { at: 2.0, x: 7, y: 1 }]);
  const bridge = new Bridge({ dataDir: dir });
  const hits = [];
  bridge.on('msg', (t, d) => { if (t === 'lidar.hit') hits.push(d); });
  bridge.feed('stranger', Buffer.alloc(126, 7), 0.001);   // right size, wrong content
  bridge.feed('stranger', Buffer.from('hello'), 0.002);
  packets.forEach((p, i) => {
    if (i > 100 && i % 97 === 0) return;                  // a packet lost now and then
    bridge.feed('unit', p.buf, p.t);
    if (i % 50 === 0) bridge.feed('unit', Buffer.from([0xeb, 0x90, 0xb0, 0x10, 0, 0, 0, 30]), p.t);   // a command reply on the data port
    bridge.tick(p.t);
  });
  assert.equal(bridge.sensors.size, 1);
  assert.equal(bridge.stray, 2);
  assert.equal(hits.length, 2);
  const s = bridge.status().sensors[0];
  assert.ok(s.lostPackets >= 20);
  assert.ok(s.completeShare < 0.9);
  assert.ok(s.warnings.includes('packet-loss'));
});

test('recording and replay: a .pavo file written here plays back through the bridge', async () => {
  const world = makeWorld({ yaw: -1, mirror: true });
  const dir = tmpDir();
  seed(dir, world, 'replay');
  const file = path.join(dir, 'throws.pavo');
  const rec = new pavo.Recorder(file);
  for (const p of stream(world, 4, THROWS)) rec.write(p.buf, p.t);
  rec.close();
  assert.equal(fs.readFileSync(file).subarray(0, 8).toString('latin1'), 'PAVOREC1');

  // As fast as the machine allows, on the recording's own clock.
  const bridge = new Bridge({ dataDir: dir, source: { type: 'replay', file, loop: false, clock: 'recorded' } });
  const hits = [], game = [];
  bridge.on('msg', (t, d) => { if (t === 'lidar.hit') hits.push(d); if (t === 'cmd') game.push(d); });
  await new Promise((resolve) => { bridge.once('replay-end', resolve); bridge.start(); });
  bridge.stop();
  assert.equal(hits.length, THROWS.length);
  assert.equal(game.length, THROWS.length);
  hits.forEach((h, i) => {
    assert.equal(h.sensor, 'replay');
    assert.ok(Math.hypot(h.x * 10 - THROWS[i].x, h.y * 4 - THROWS[i].y) < 0.06, JSON.stringify(h));
    assert.ok(h.latencyMs < 3.5);
  });
  const s = bridge.status();
  assert.equal(s.source.type, 'replay');
  assert.equal(s.source.state, 'ended');
  assert.equal(s.sensors[0].id, 'replay');
  assert.equal(s.hits.total, THROWS.length);

  // A missing file is reported, not thrown.
  const missing = new Bridge({ dataDir: dir, source: { type: 'replay', file: path.join(dir, 'nothing.pavo') } });
  missing.start();
  assert.equal(missing.status().source.state, 'error');
  assert.ok(missing.status().warnings.some((w) => w.code === 'source'));
  missing.stop();
});

test('packets: a ball that stays stuck is absorbed, and the wall beside it keeps working', () => {
  const world = makeWorld();
  const dir = tmpDir();
  seed(dir, world, 'unit');
  fs.writeFileSync(path.join(dir, 'settings.json'), JSON.stringify({ absorbAfter: 2 }));
  const bridge = new Bridge({ dataDir: dir });
  const game = [];
  bridge.on('msg', (t, d) => { if (t === 'cmd') game.push(d); });
  const gen = world.packets(0);
  let now = 0;
  const run = (seconds, circles) => {
    const end = now + seconds;
    world.circles = circles;
    while (now < end) { const p = gen.next(); now = p.t; bridge.feed('unit', p.buf, p.t); bridge.tick(p.t); }
  };
  const stuck = ball(6, 2.5);
  run(1, []);
  run(1.5, [stuck]);
  assert.equal(game.length, 1, 'it fires once when it arrives');
  assert.equal(bridge.status().obstructions.length, 1);
  assert.equal(bridge.status().sensors[0].background.absorbed, 0);
  run(1.5, [stuck]);                                     // two seconds without moving
  assert.equal(bridge.status().sensors[0].background.absorbed, 1);
  run(0.7, [stuck]);
  assert.deepEqual(bridge.status().obstructions, []);
  run(0.04, [stuck, ball(6.25, 2.4)]);                   // a throw landing right beside it
  run(0.5, [stuck]);
  assert.equal(game.length, 2);
  assert.ok(Math.abs(game[1].x - 0.625) < 0.01 && Math.abs(game[1].y - 0.6) < 0.02, JSON.stringify(game[1]));
  // Someone picks the stuck ball off the ledge: two seconds later that spot is live again.
  run(2.5, []);
  assert.equal(bridge.status().sensors[0].background.absorbed, 0);
  assert.equal(game.length, 2);
  run(0.04, [stuck]);
  run(0.3, []);
  assert.equal(game.length, 3);
});

test('record command: packets are written to lidar-data/recordings in the shared format', () => {
  const world = makeWorld();
  const dir = tmpDir();
  seed(dir, world, '10.10.10.101');
  const bridge = new Bridge({ dataDir: dir });
  const packets = stream(world, 3);
  assert.equal(bridge.command({ cmd: 'record', seconds: 1 }).error, 'no-sensor-data');
  let started = null;
  for (const p of packets) {
    bridge.feed('10.10.10.101', p.buf, p.t);
    bridge.tick(p.t);
    if (!started && p.t > 0.5) {
      started = bridge.command({ cmd: 'record', seconds: 1 });
      assert.equal(started.ok, true);
      assert.equal(bridge.status().recording.on, true);
    }
  }
  const rec = bridge.status().recording;
  assert.equal(rec.on, false);
  assert.equal(rec.files.length, 1);
  assert.match(rec.files[0], /^\d{8}-\d{6}-10_10_10_101\.pavo$/);
  assert.deepEqual(started.files, rec.files);
  assert.equal(started.folder, path.join(dir, 'recordings'));
  const file = path.join(started.folder, started.files[0]);
  const back = [...pavo.readRecording(file)];
  assert.ok(Math.abs(back.length - 977) < 15, 'one second of packets: ' + back.length);
  assert.equal(back.length, rec.packets);
  assert.ok(back.every((r) => pavo.isPacket(r.data)));
  assert.ok([...pavo.recordedScans(file)].length >= 30);
});

test('UDP input: packets from the network become a sensor named by its address', async () => {
  const world = makeWorld();
  const dir = tmpDir();
  seed(dir, world, '127.0.0.1');
  const bridge = new Bridge({ dataDir: dir, source: { type: 'udp', port: 0, address: '127.0.0.1' } });
  const hits = [];
  bridge.on('msg', (t, d) => { if (t === 'cmd') hits.push(d); });
  const address = await new Promise((resolve) => { bridge.once('listening', resolve); bridge.start(); });
  assert.equal(bridge.status().source.state, 'listening');
  const packets = stream(world, 1.5, [{ at: 0.8, x: 4, y: 2, hold: 0.1 }]);
  const sock = dgram.createSocket('udp4');
  // Send in bursts of 20 with a short pause, far faster than real time.
  for (let i = 0; i < packets.length; i += 20) {
    for (const p of packets.slice(i, i + 20)) sock.send(p.buf, address.port, '127.0.0.1');
    await new Promise((resolve) => setTimeout(resolve, 2));
  }
  await new Promise((resolve) => setTimeout(resolve, 150));
  sock.close();
  const s = bridge.status();
  bridge.stop();
  assert.equal(s.sensors.length, 1);
  assert.equal(s.sensors[0].id, '127.0.0.1');
  assert.equal(s.sensors[0].calibrated, true);
  assert.ok(bridge.sensors.get('127.0.0.1').packets > 0.9 * packets.length, 'packets received');
  assert.equal(hits.length, 1);
  assert.ok(Math.abs(hits[0].x - 0.4) < 0.01 && Math.abs(hits[0].y - 0.5) < 0.02);

  // A second bridge on the same port reports the conflict and keeps trying.
  const first = new Bridge({ dataDir: tmpDir(), source: { type: 'udp', port: 0, address: '127.0.0.1' } });
  const taken = await new Promise((resolve) => { first.once('listening', resolve); first.start(); });
  const second = new Bridge({ dataDir: tmpDir(), source: { type: 'udp', port: taken.port, address: '127.0.0.1' } });
  second.start();
  await new Promise((resolve) => setTimeout(resolve, 100));
  const st = second.status();
  first.stop();
  second.stop();
  assert.equal(st.source.state, 'error');
  assert.match(st.source.error, /EADDRINUSE/);
});

// ---------------------------------------------------------------------------------------
// server.js

function request(port, method, url, body, type) {
  return new Promise((resolve, reject) => {
    const data = body === undefined ? null : Buffer.isBuffer(body) ? body : Buffer.from(typeof body === 'string' ? body : JSON.stringify(body));
    const req = http.request({ host: '127.0.0.1', port, method, path: url, headers: data ? { 'content-type': type || 'application/json', 'content-length': data.length } : {} }, (res) => {
      const chunks = [];
      res.on('data', (c) => chunks.push(c));
      res.on('end', () => {
        const text = Buffer.concat(chunks).toString('utf8');
        let json = null;
        try { json = JSON.parse(text); } catch (e) { /* not JSON */ }
        resolve({ status: res.statusCode, headers: res.headers, text, json });
      });
    });
    req.on('error', reject);
    if (data) req.write(data);
    req.end();
  });
}

// An event-stream client: collects every message until closed.
function events(port, query) {
  const client = { msgs: [], req: null };
  client.ready = new Promise((resolve, reject) => {
    client.req = http.get({ host: '127.0.0.1', port, path: '/api/events' + (query || '') }, (res) => {
      let buf = '';
      res.setEncoding('utf8');
      res.on('data', (chunk) => {
        buf += chunk;
        let i;
        while ((i = buf.indexOf('\n\n')) >= 0) {
          const block = buf.slice(0, i);
          buf = buf.slice(i + 2);
          if (block.startsWith('data: ')) client.msgs.push(JSON.parse(block.slice(6)));
        }
      });
      resolve(res);
    });
    client.req.on('error', reject);
  });
  client.of = (topic) => client.msgs.filter((m) => m.t === topic).map((m) => m.d);
  client.wait = async (test, ms) => {
    const end = Date.now() + (ms || 5000);
    while (Date.now() < end) {
      if (test()) return true;
      await new Promise((resolve) => setTimeout(resolve, 20));
    }
    return false;
  };
  client.close = () => client.req.destroy();
  return client;
}

test('server without a sensor flag behaves as before', async () => {
  assert.deepEqual(server.parseArgs([]), { lidar: null });
  const app = server.start({ port: 0, quiet: true });
  await new Promise((resolve) => app.server.once('listening', resolve));
  const port = app.server.address().port;
  try {
    assert.equal(app.bridge, null);
    const page = await request(port, 'GET', '/');
    assert.equal(page.status, 200);
    assert.ok(page.text.includes('window.CSC_SERVER=true'));
    assert.ok(!page.text.includes('window.CSC_LIDAR=true'), 'the game page is not told that a sensor is on');
    assert.equal((await request(port, 'GET', '/remote')).status, 302);
    for (const url of ['/sensor', '/calibrate', '/api/lidar/state', '/nothing']) assert.equal((await request(port, 'GET', url)).status, 404, url);
    assert.equal((await request(port, 'POST', '/api/lidar/cmd', { cmd: 'game' })).status, 404);
    // The relay still relays, and a plain client gets exactly what was posted.
    const a = events(port);
    await a.ready;
    assert.deepEqual((await request(port, 'POST', '/api/send', { t: 'cmd', d: { c: 'hit', x: 0.42, y: 0.35 } })).json, { ok: true });
    assert.deepEqual((await request(port, 'POST', '/api/send', { t: 'status', d: { phase: 'idle' } })).json, { ok: true });
    assert.equal((await request(port, 'POST', '/api/send', { d: 1 })).status, 400);
    assert.ok(await a.wait(() => a.msgs.length >= 2));
    assert.deepEqual(a.msgs, [{ t: 'cmd', d: { c: 'hit', x: 0.42, y: 0.35 } }, { t: 'status', d: { phase: 'idle' } }]);
    a.close();
    // A late joiner is sent the last game status, and nothing about a sensor.
    const b = events(port);
    await b.ready;
    assert.ok(await b.wait(() => b.msgs.length >= 1));
    await new Promise((resolve) => setTimeout(resolve, 100));
    assert.deepEqual(b.msgs, [{ t: 'status', d: { phase: 'idle' } }]);
    b.close();
  } finally {
    await app.close();
  }
});

test('server keeps the wall\'s game settings in a file and hands them to a page that connects', async () => {
  const dir = tmpDir();
  const cfgFile = path.join(dir, 'game-settings.json');
  const cfg = { dur: 45, start: 'throw', prize: 'Teddy bear', prizeAsset: 'prize-abcdef123456.png' };
  let app = server.start({ port: 0, quiet: true, cfgFile });
  await new Promise((resolve) => app.server.once('listening', resolve));
  try {
    const a = events(app.server.address().port);
    await a.ready;
    await new Promise((resolve) => setTimeout(resolve, 100));
    assert.deepEqual(a.of('cfg'), [], 'nothing saved yet, nothing sent');
    a.close();
    // A wall that has just started reports its defaults: that is not a change.
    await request(app.server.address().port, 'POST', '/api/send', { t: 'status', d: { st: { state: 'idle' }, cfg: { dur: 30, prize: 'A surprise gift' } } });
    assert.equal(fs.existsSync(cfgFile), false);
    // Changes from the remote are kept, one after the other.
    await request(app.server.address().port, 'POST', '/api/send', { t: 'cfg', d: { patch: { dur: 45, start: 'throw' }, id: 'a1' } });
    await request(app.server.address().port, 'POST', '/api/send', { t: 'cfg', d: { patch: { prize: 'Teddy bear', prizeAsset: 'prize-abcdef123456.png' }, id: 'a2' } });
    await request(app.server.address().port, 'POST', '/api/send', { t: 'status', d: { st: { state: 'idle' }, cfg: { dur: 30, prize: 'A surprise gift' } } });
    assert.deepEqual(JSON.parse(fs.readFileSync(cfgFile, 'utf8')), cfg);
  } finally {
    await app.close();
  }
  // A restarted server (and a wall browser that forgot everything) gets them back.
  app = server.start({ port: 0, quiet: true, cfgFile });
  await new Promise((resolve) => app.server.once('listening', resolve));
  try {
    const b = events(app.server.address().port);
    await b.ready;
    assert.ok(await b.wait(() => b.of('cfg').length === 1));
    assert.deepEqual(b.of('cfg')[0], { patch: cfg });
    b.close();
  } finally {
    await app.close();
  }
});

test('server command line: --lidar, --replay and their options', () => {
  assert.deepEqual(server.parseArgs(['--lidar']).lidar.source, { type: 'udp', address: undefined });
  assert.deepEqual(server.parseArgs(['--lidar', '10.10.10.100', '--lidar-port', '2400']).lidar.source, { type: 'udp', address: '10.10.10.100', port: 2400 });
  const r = server.parseArgs(['--lidar-data', 'x', '--replay', 'a.pavo', '--replay-once']).lidar;
  assert.deepEqual(r.source, { type: 'replay', file: path.resolve('a.pavo'), loop: false });
  assert.equal(r.dataDir, path.resolve('x'));
  assert.equal(server.parseArgs(['--lidar-port', '2400']).lidar, null, 'options alone do not switch the sensor on');
  // a recording replayed under the address of the sensor that made it
  assert.equal(server.parseArgs(['--replay', 'a.pavo', '--replay-as', '10.10.10.101']).lidar.source.id, '10.10.10.101');
  assert.equal(server.parseArgs(['--replay-as', '10.10.10.101', '--replay', 'a.pavo']).lidar.source.id, '10.10.10.101');
  assert.equal(server.parseArgs(['--lidar', '--replay-as', '10.10.10.101']).lidar.source.id, undefined, 'only a replay takes the name');
});

test('server with a sensor: routes, event topics, and who receives the high-rate streams', async () => {
  const world = makeWorld({ yaw: 1 });
  const dir = tmpDir();
  seed(dir, world, 'replay');
  const file = path.join(dir, 'loop.pavo');
  const rec = new pavo.Recorder(file);
  for (const p of stream(world, 2.5, [{ at: 0.8, x: 2, y: 1, hold: 0.05 }, { at: 1.6, x: 7.5, y: 3, hold: 0.05 }])) rec.write(p.buf, p.t);
  rec.close();

  // The real thing: a recording replayed in real time into a server on a free port.
  const app = server.start({ port: 0, quiet: true, lidar: { dataDir: dir, source: { type: 'replay', file, loop: true } } });
  await new Promise((resolve) => app.server.once('listening', resolve));
  const port = app.server.address().port;
  const game = events(port);                             // what the game page opens
  const plan = events(port, '?scan=1');                  // the technician's plan view
  const wall = events(port, '?live=1');                  // the calibration page
  try {
    await Promise.all([game.ready, plan.ready, wall.ready]);

    // --- pages ---
    const page = await request(port, 'GET', '/');
    assert.ok(page.text.includes('window.CSC_SERVER=true') && page.text.includes('window.CSC_LIDAR=true'));
    for (const name of ['calibrate', 'sensor']) {
      const res = await request(port, 'GET', '/' + name);
      if (fs.existsSync(path.join(__dirname, '..', name + '.html'))) {
        assert.equal(res.status, 200);
        assert.match(res.headers['content-type'], /text\/html/);
      } else {
        assert.equal(res.status, 404);
        assert.match(res.text, new RegExp(name + '\\.html is missing'));
      }
    }

    // --- every client is told the state on connecting ---
    assert.ok(await game.wait(() => game.of('nav').length >= 1));
    assert.deepEqual(game.msgs.slice(0, 3).map((m) => m.t), ['lidar', 'lidar.cal', 'nav']);
    assert.deepEqual(game.of('nav')[0], { to: 'game' });
    assert.equal(game.of('lidar.cal')[0].active, false);

    // --- hits from the replayed balls reach the game as the message it already knows ---
    assert.ok(await game.wait(() => game.of('cmd').length >= 2, 6000), 'two hits within one pass of the recording');
    const hits = game.of('cmd').slice(0, 2);
    assert.deepEqual(Object.keys(hits[0]), ['c', 'x', 'y']);
    assert.ok(hits.some((h) => Math.abs(h.x - 0.2) < 0.01 && Math.abs(h.y - 0.25) < 0.02), JSON.stringify(hits));
    assert.ok(hits.some((h) => Math.abs(h.x - 0.75) < 0.01 && Math.abs(h.y - 0.75) < 0.02), JSON.stringify(hits));
    assert.ok(game.of('lidar.hit').length >= 2);
    assert.ok(game.of('lidar.hit')[0].latencyMs < 30);

    // --- status a few times a second, to everyone ---
    const status = game.of('lidar').pop();
    assert.equal(status.mode, 'run');
    assert.equal(status.calibrated, true);
    assert.equal(status.detecting, true);
    assert.equal(status.source.type, 'replay');
    assert.equal(status.sensors[0].id, 'replay');
    assert.ok(game.of('lidar').length >= 4);

    // --- the raw scan stream goes only to the client that asked ---
    assert.ok(await plan.wait(() => plan.of('lidar.scan').length >= 8));
    assert.equal(game.of('lidar.scan').length, 0, 'the game page never receives lidar.scan');
    assert.equal(wall.of('lidar.scan').length, 0);
    const scan = plan.of('lidar.scan')[0];
    assert.equal(scan.sensor, 'replay');
    assert.equal(scan.pts.length % 3, 0);
    assert.ok(scan.pts.length >= 300 && scan.pts.length <= 1200, 'thinned: ' + scan.pts.length / 3 + ' points');
    assert.ok(plan.of('cmd').length >= 2, 'a scan client still gets everything else');

    // --- state snapshot ---
    const state = (await request(port, 'GET', '/api/lidar/state')).json;
    assert.equal(state.status.mode, 'run');
    assert.equal(state.cal.active, false);
    assert.equal(state.settings.ballDiameter, 0.15);
    assert.equal(state.calibration.replay.fit.model, 'similarity');
    assert.equal(state.calibration.replay.wallOutline.length, 4);
    assert.ok(state.calibration.replay.coverage.fraction > 0.95);
    assert.equal(state.calibration.replay.coverage.cells.length, 640);
    assert.equal(state.presets.reach.length, 8);
    assert.equal(state.backgrounds.replay.ready, true);

    // --- commands ---
    assert.equal((await request(port, 'POST', '/api/lidar/cmd', '{ not json')).status, 400);
    assert.deepEqual((await request(port, 'POST', '/api/lidar/cmd', { cmd: 'nonsense' })).json, { ok: false, error: 'unknown-command' });
    assert.deepEqual((await request(port, 'POST', '/api/lidar/cmd', { cmd: 'viewport', page: 'game', w: 2000, h: 800, dpr: 1 })).json, { ok: true });
    // Verify mode: the wall page is sent for, and only the client that asked gets live blobs.
    assert.deepEqual((await request(port, 'POST', '/api/lidar/cmd', { cmd: 'verify', on: true })).json, { ok: true, mode: 'verify' });
    assert.ok(await game.wait(() => game.of('nav').some((n) => n.to === 'calibrate')));
    assert.ok(await wall.wait(() => wall.of('lidar.live').length >= 5));
    assert.equal(game.of('lidar.live').length, 0);
    assert.equal(plan.of('lidar.live').length, 0);
    assert.equal(wall.of('lidar.live')[0].mode, 'verify');
    // A browser that (re)connects now is sent to the calibration page.
    const late = events(port);
    await late.ready;
    assert.ok(await late.wait(() => late.of('nav').length >= 1));
    assert.deepEqual(late.of('nav')[0], { to: 'calibrate' });
    assert.equal(late.of('lidar')[0].mode, 'verify');
    late.close();
    // Back to the game.
    const before = game.of('cmd').length;
    assert.deepEqual((await request(port, 'POST', '/api/lidar/cmd', { cmd: 'game' })).json, { ok: true, mode: 'run' });
    assert.ok(await game.wait(() => game.of('nav').pop().to === 'game'));
    assert.ok(await game.wait(() => game.of('cmd').length > before, 6000), 'hits flow again after verify');
    // The relay is still there for the remote.
    assert.deepEqual((await request(port, 'POST', '/api/send', { t: 'cmd', d: { c: 'start' } })).json, { ok: true });
    assert.ok(await game.wait(() => game.of('cmd').some((c) => c.c === 'start')));
  } finally {
    game.close(); plan.close(); wall.close();
    await app.close();
  }
});

// ---------------------------------------------------------------------------------------
// The venue wall: what the defaults describe

test('venue: the defaults are the 5 m x 2 m wall 0.4 m above the stage, with targets to match', () => {
  const d = defaults();
  assert.deepEqual([d.wallWidth, d.wallHeight, d.wallBottom, d.reachHeight], [5, 2, 0.4, 1.8]);
  assert.equal(d.bottomStrip, 0, 'balls on the floor lie 0.4 m under the picture: no ignore strip');
  assert.deepEqual([d.ballDiameter, d.planeOffset, d.mergeWindow, d.minWidth], [0.15, 0.10, 0.15, null]);
  const b = new Bridge({ dataDir: tmpDir() });
  const st = b.state();
  assert.ok(Math.abs(st.derived.mergeGate - 0.40) < 1e-9 && st.derived.bottomStrip === 0);
  // Reach: rows 0.4 m and 1.4 m above the bottom edge. Full: the whole height.
  assert.deepEqual([...new Set(st.presets.reach.map((t) => t.v))].sort((x, y) => x - y), [240, 640]);
  assert.deepEqual([...new Set(st.presets.full.map((t) => t.v))].sort((x, y) => x - y), [80, 400, 720]);
  // No target within 0.8 m of a sensor under the bottom centre.
  for (const t of st.presets.reach.concat(st.presets.full)) assert.ok(Math.hypot(t.u / 400 - 2.5, t.v / 400 - 2.18) > 0.8, JSON.stringify(t));
  // The targets follow the wall settings.
  b.command({ cmd: 'settings', set: { reachHeight: 1.5 } });
  assert.deepEqual([...new Set(b.state().presets.reach.map((t) => t.v))].sort((x, y) => x - y), [360, 640]);
  // The plane-offset advice: about three quarters of the ball.
  const codes = () => b.status().warnings.map((w) => w.code).filter((c) => c === 'plane-offset');
  assert.deepEqual(codes(), []);
  b.command({ cmd: 'settings', set: { ballDiameter: 0.12, planeOffset: 0.095 } });
  assert.deepEqual(codes(), []);
  b.command({ cmd: 'settings', set: { planeOffset: 0.11 } });
  assert.match(b.status().warnings.find((w) => w.code === 'plane-offset').text, /barely reaches.*9\.4 cm.*balls of 14 cm or more/);
  b.command({ cmd: 'settings', set: { planeOffset: 0.06 } });
  assert.match(b.status().warnings.find((w) => w.code === 'plane-offset').text, /fast balls/);
  // The site's case: the beam fixed at 11 cm, 9 cm balls. Both ways out are named, and the
  // ball that cannot reach the beam is refused as the thing to hold on the targets.
  b.command({ cmd: 'settings', set: { ballDiameter: 0.09, planeOffset: 0.11 } });
  const site = b.status();
  assert.match(site.warnings.find((w) => w.code === 'plane-offset').text, /does not reach the beam at all.*two in three.*7 cm.*balls of 14 cm or more/);
  assert.match(site.warnings.find((w) => w.code === 'probe-cannot-reach').text, /9 cm ball.*does not reach.*11 cm.*tube or a bottle.*6 cm thick or more/);
  assert.equal(site.probe.problem, 'cannot-reach');
  assert.equal(site.probe.minThickness, 0.06);
  b.command({ cmd: 'settings', set: { probe: 'tube', probeDiameter: 0.04 } });
  assert.match(b.status().warnings.find((w) => w.code === 'probe-too-thin').text, /4 cm tube is too thin.*6 cm thick or more/);
  b.command({ cmd: 'settings', set: { probeDiameter: 0.07 } });
  assert.equal(b.status().probe.problem, null);
  assert.ok(!b.status().warnings.some((w) => /^probe-/.test(w.code)));
});

test('venue: a session with the sensor under the bottom edge; hits land where the ball is, the floor stays out', () => {
  for (const mirror of [false, true]) {
    const world = makeWorld({ venue: true, yaw: 1.5, mirror, sensorX: 2.56, seed: 21 });
    const h = harness(world);
    h.calibrate('full');
    const fit = h.bridge.calibration.sensors[h.id].fit;
    assert.equal(fit.model, 'similarity');
    assert.equal(fit.mirror, mirror);
    assert.equal(fit.sensor.side, 'bottom');
    assert.ok(Math.abs(fit.sensor.belowBottomM - 0.18) < 0.02 && Math.abs(fit.sensor.fromLeftM - 2.56) < 0.02, JSON.stringify(fit.sensor));
    assert.ok(Math.abs(fit.widthM - 5) < 0.03 && Math.abs(fit.heightM - 2) < 0.015);
    assert.equal(fit.level, 'green', JSON.stringify(fit.checks));
    assert.match(fit.checks.find((c) => c.id === 'sensor').text, /below the bottom edge/);
    assert.ok(matrixError(world, fit.matrix) < 1.5, 'fit error ' + matrixError(world, fit.matrix));

    h.cmd({ cmd: 'game' });
    h.msgs.length = 0;
    const game = () => h.of('cmd');
    // Top corner, centre, just over the sensor, and the bottom edge far out: no strip is ignored.
    const spots = [[0.3, 0.2], [2.5, 1.0], [2.5, 1.75], [4.6, 1.9]];
    for (const [X, Y] of spots) {
      world.circles = [ball(X, Y)];
      h.step(2);
      world.circles = [];
      h.step(12);
      const hits = game();
      assert.equal(hits.length, spots.indexOf(spots.find((p) => p[0] === X && p[1] === Y)) + 1, 'ball at ' + X + ', ' + Y);
      const last = hits[hits.length - 1];
      assert.ok(Math.hypot(last.x * 5 - X, last.y * 2 - Y) < 0.04, 'hit at ' + (last.x * 5).toFixed(2) + ', ' + (last.y * 2).toFixed(2) + ' for a ball at ' + X + ', ' + Y);
    }
    // A ball lying on the stage floor against the wall, and one landing on the strip beside
    // the sensor: both in the plane, both below the picture.
    const before = game().length;
    world.circles = [ball(1.2, 2.325)];
    h.step(40);
    world.circles = [ball(2.9, 2.2)];
    h.step(3);
    world.circles = [];
    h.step(20);
    assert.equal(game().length, before, 'nothing below the picture is a hit');
    assert.deepEqual(h.bridge.status().obstructions, []);
  }
});

// ---------------------------------------------------------------------------------------
// The second review: what the first days on site showed (floor-level sensor, a beam beyond
// the ball, one screen, Windows). Simulated like everything else in this file.

test('a calibration file entry without a fit is left out with a remark, and nothing a page asks for can stop the server', async () => {
  const dir = tmpDir();
  const world = makeWorld({ venue: true });
  const h = harness(world, dir);
  h.calibrate();
  h.bridge.stop();
  // A hand-edited or damaged file: one good entry, one without a fit, one that is nothing.
  const file = path.join(dir, 'calibration.json');
  const good = JSON.parse(fs.readFileSync(file, 'utf8'));
  good.sensors['192.168.10.150'] = { preset: 'reach' };
  good.sensors['192.168.10.151'] = null;
  good.sensors['192.168.10.152'] = { fit: { matrix: [1, 2, 3] } };
  fs.writeFileSync(file, JSON.stringify(good));
  const b = new Bridge({ dataDir: dir });
  assert.deepEqual(Object.keys(b.calibration.sensors), [h.id], 'the good entry stays');
  assert.equal(b.mode, 'run');
  const s = b.status();
  assert.equal(s.warnings.filter((w) => w.code === 'file' && /holds no usable calibration/.test(w.text)).length, 3);
  assert.ok(b.state().calibration[h.id].wallOutline);
  // Only bad entries: idle, and still no exception anywhere.
  fs.writeFileSync(file, JSON.stringify({ sensors: { '192.168.10.150': { preset: 'reach' } } }));
  const none = new Bridge({ dataDir: dir });
  assert.equal(none.mode, 'idle');
  none.feedScan('192.168.10.150', world.scan(1), 1);
  none.tick(1.1);
  assert.equal(none.status().calibrated, false);
  assert.equal(none.faults, 0);
  assert.ok(none.state().status);

  // The server: even if the status itself throws, the page gets an error and the server lives.
  const app = server.start({ port: 0, host: '127.0.0.1', quiet: true, lidar: { dataDir: dir } });
  await new Promise((resolve) => app.server.once('listening', resolve));
  const port = app.server.address().port;
  try {
    const real = app.bridge.status.bind(app.bridge);
    app.bridge.status = () => { throw new Error('boom'); };
    const res = await request(port, 'GET', '/api/events');
    assert.equal(res.status, 500);
    assert.equal((await request(port, 'GET', '/api/lidar/state')).status, 500);
    app.bridge.status = real;
    assert.equal((await request(port, 'GET', '/')).status, 200, 'still serving');
    assert.equal((await request(port, 'GET', '/api/lidar/state')).status, 200);
  } finally {
    await app.close();
  }
});

test('commands: names that are not settings, sensors or targets are refused', () => {
  const world = makeWorld();
  const dir = tmpDir();
  const h = harness(world, dir);
  h.calibrate();
  h.cmd({ cmd: 'game' });
  const r = h.cmd({ cmd: 'settings', set: { toString: 1, hasOwnProperty: 2, constructor: 3, valueOf: 5, __proto__: 6 } });
  assert.deepEqual(r.rejected.sort(), ['constructor', 'hasOwnProperty', 'toString', 'valueOf']);
  assert.deepEqual(Object.keys(JSON.parse(fs.readFileSync(path.join(dir, 'settings.json'), 'utf8'))).sort(), ['bottomStrip', 'version', 'wallBottom', 'wallHeight', 'wallWidth']);
  assert.equal(h.cmd({ cmd: 'adopt', from: 'constructor', to: h.id }).error, 'bad-sensor');
  assert.equal(h.cmd({ cmd: 'forget', sensor: 'toString' }).error, 'bad-sensor');
  assert.equal(h.bridge.status().sensors[0].calibrated, true, 'the calibration is still there');
  assert.ok(h.bridge.state().calibration[h.id]);
  h.step(40);
  assert.equal(h.cmd({ cmd: 'calibrate' }).ok, true);
  h.until('target', 0);
  for (const index of ['length', 'constructor', '1', 1.5, -1, 8]) assert.equal(h.cmd({ cmd: 'redo', index }).error, 'bad-index', String(index));
  assert.equal(h.cmd({ cmd: 'redo', index: 0 }).ok, true);
});

test('the share of sweeps that saw the probe is a share of the last 90: early misses do not block a target for good', () => {
  const { Dwell } = require('../lidar/bridge.js');
  const d = new Dwell();
  const step = 0.48 * DEG, at = { x: 1, y: 2, range: 2.2, width: 0.1 };
  let t = 0;
  // Missed in every fourth sweep for four seconds (a marginal probe while it is being settled)...
  for (let i = 0; i < 125; i++) { t += PERIOD; d.update(i % 4 === 3 ? [] : [at], t, step); }
  const tr = d.tracks[0];
  assert.ok(tr.seen / tr.flags.length < 0.8, 'three sweeps in four at first');
  // ...then held properly: within three seconds the share is back over the 80 % a capture needs.
  for (let i = 0; i < 94; i++) { t += PERIOD; d.update([at], t, step); }
  assert.equal(d.tracks.length, 1);
  assert.equal(d.tracks[0].flags.length, 90);
  assert.equal(d.tracks[0].seen, 90);
});

test('calibration: the second target is only taken where the wall width puts it; a probe resting short of it is not', () => {
  const world = makeWorld();
  const h = harness(world);
  h.step(40);
  assert.equal(h.cmd({ cmd: 'calibrate', preset: 'reach' }).ok, true);
  h.touch(0);
  const c = h.until('target', 1);
  const t0 = c.targets[0], t1 = c.targets[1];
  // The probe rests on the wall 70 % of the way to target 2 for ten seconds.
  world.circles = [ball((t0.u + 0.7 * (t1.u - t0.u)) / world.px, t1.v / world.px)];
  h.seconds(10);
  let cal = h.cal();
  assert.equal(cal.done, 1, 'not taken as target 2');
  assert.equal(cal.phase, 'target');
  assert.equal(cal.hint, 'wall-width', 'and the hint says what to check');
  // Held on the ring, it is taken, and the rest of the session goes through.
  world.circles = [];
  h.seconds(1);
  for (let i = 1; i < 8; i++) h.touch(i);
  const fit = h.until('review').fit;
  assert.equal(fit.level, 'green', JSON.stringify(fit.checks));
  assert.ok(Math.abs(fit.widthM - 10) < 0.05);
  // A held probe never switches the fit to a stretched picture by itself.
  assert.equal(fit.model, 'similarity');
  assert.equal(fit.reason, 'affine is switched off');
});

test('calibration: a thing lying in the sensor\'s view is not the probe: floor level is left out, and what was taken by mistake is dropped', () => {
  const world = makeWorld({ venue: true, yaw: 1.5, sensorX: 2.56, seed: 5 });
  const h = harness(world);
  h.step(40);
  assert.equal(h.cmd({ cmd: 'calibrate', preset: 'reach' }).ok, true);
  h.until('target', 0);
  // A ball on the stage floor in the scan plane, level with the sensor (0.18 m under the
  // picture, the floor 0.4 m under it): never taken as target 1, and said after a while.
  world.circles = [ball(1.2, 2.3)];
  h.seconds(8);
  let cal = h.cal();
  assert.equal(cal.done, 0);
  assert.equal(cal.phase, 'target');
  assert.equal(cal.hint, 'floor-object');
  // Something probe-sized higher up that is simply there (a ball stuck on the wall): taken at
  // first, because nothing tells where target 1 is. It does not move for ten seconds after
  // "take it off", so the point is dropped, the thing is ignored and the target asked again.
  world.circles = [ball(1.2, 2.3), ball(1.0, 1.0)];
  h.until('lift', 0);
  h.seconds(4);
  assert.equal(h.cal().hint, 'remove-probe');
  h.seconds(7);
  cal = h.cal();
  assert.equal(cal.phase, 'target');
  assert.equal(cal.index, 0);
  assert.equal(cal.done, 0, 'the wrong point is gone');
  assert.equal(cal.hint, 'lying-object');
  h.seconds(3);
  assert.equal(h.cal().done, 0, 'and the thing is not taken again');
  // The real probe on the ring is taken with both things still there, and the session completes.
  const tg = cal.targets[0];
  world.circles = [ball(1.2, 2.3), ball(1.0, 1.0), ball(tg.u / world.px, tg.v / world.px)];
  h.until('lift', 0);
  world.circles = [ball(1.2, 2.3)];
  for (let i = 1; i < 8; i++) {
    const c = h.until('target', i);
    world.circles = [ball(1.2, 2.3), ball(c.targets[i].u / world.px, c.targets[i].v / world.px)];
    h.until('lift', i);
    world.circles = [ball(1.2, 2.3)];
  }
  const fit = h.until('review').fit;
  assert.equal(fit.level, 'green', JSON.stringify(fit.checks));
  const matrix = h.bridge.session.fits[h.id].matrix;
  assert.ok(matrixError(world, matrix) < 1.5, 'fit error ' + matrixError(world, matrix));
  // Redo of a target whose probe is still on the wall: it has to come off first.
  assert.equal(h.cmd({ cmd: 'redo', index: 3 }).ok, true);
  const t3 = h.cal().targets[3];
  world.circles = [ball(t3.u / world.px, t3.v / world.px)];
  h.seconds(0.5);
  world.circles = [];
  h.seconds(2);
  assert.equal(h.cal().phase, 'target');
  h.touch(3);
  assert.equal(h.until('review').fit.n, 8);
});

test('calibration: a probe that cannot work is refused with the way out; one of the wrong size is named, not "not seen"', () => {
  const world = makeWorld({ venue: true });
  const h = harness(world);
  h.step(40);
  // The site: 9 cm balls, the beam 11 cm from the wall. The ball ends 2 cm short of it.
  h.cmd({ cmd: 'settings', set: { ballDiameter: 0.09, planeOffset: 0.11 } });
  let r = h.cmd({ cmd: 'calibrate' });
  assert.equal(r.error, 'probe-cannot-reach');
  assert.match(r.text, /9 cm ball.*does not reach.*11 cm.*tube or a bottle end-on.*6 cm thick or more.*at least 14 cm long/);
  assert.equal(h.cal().active, false);
  // A ball 1.5 cm wider than the beam distance reaches it.
  h.cmd({ cmd: 'settings', set: { ballDiameter: 0.125 } });
  assert.equal(h.bridge.status().probe.problem, null);
  // The settings as they were on the wall PC: "the game ball", with the size of a 4 cm tube.
  h.cmd({ cmd: 'settings', set: { ballDiameter: 0.09, probeDiameter: 0.04 } });
  r = h.cmd({ cmd: 'calibrate' });
  assert.equal(r.error, 'probe-cannot-reach');
  assert.match(r.text, /set to the game ball, with a size of 4 cm.*does not reach.*choose "A tube or bottle held end-on"/);
  h.cmd({ cmd: 'settings', set: { probe: 'tube', probeDiameter: 0.05 } });
  r = h.cmd({ cmd: 'calibrate' });
  assert.equal(r.error, 'probe-too-thin');
  assert.match(r.text, /5 cm tube is too thin.*6 cm thick or more/);
  // A refusal leaves a running session alone.
  h.cmd({ cmd: 'settings', set: { probeDiameter: 0.07 } });
  assert.equal(h.cmd({ cmd: 'calibrate' }).ok, true);
  const id = h.cal().id;
  h.cmd({ cmd: 'settings', set: { probeDiameter: 0.04 } });
  assert.equal(h.cmd({ cmd: 'calibrate' }).error, 'probe-too-thin');
  assert.equal(h.cal().id, id);
  assert.deepEqual(h.cal().probe, { type: 'tube', diameter: 0.07 });

  // On the ring, but not the size that was entered: the hint says what the sensor measured.
  const c = h.until('target', 0);
  const tg = c.targets[0], on = (d) => [{ x: tg.u / world.px, y: tg.v / world.px, r: d / 2 }];
  const hintAfter = (circles, seconds) => { world.circles = circles; h.seconds(seconds); const k = h.cal(); world.circles = []; h.seconds(1.5); return k; };
  let k = hintAfter(on(0.025), 5);
  assert.equal(k.hint, 'too-thin');
  assert.ok(k.seen.widthCm <= 4 && k.seen.needCm === 6, JSON.stringify(k.seen));
  k = hintAfter(on(0.30), 5);
  assert.equal(k.hint, 'too-wide');
  assert.ok(k.seen.widthCm > 20, JSON.stringify(k.seen));
  assert.equal(h.cal().done, 0);
  h.cmd({ cmd: 'cancel' });
  h.cmd({ cmd: 'settings', set: { probeDiameter: 0.3 } });
  assert.equal(h.cmd({ cmd: 'calibrate', background: false }).ok, true);
  h.until('target', 0);
  k = hintAfter(on(0.07), 5);
  assert.equal(k.hint, 'size-smaller');
  // With the size right, a 7 cm tube calibrates the wall; the touch check then uses its size too.
  h.cmd({ cmd: 'cancel' });
  h.cmd({ cmd: 'settings', set: { probeDiameter: 0.07 } });
  assert.equal(h.cmd({ cmd: 'calibrate', background: false }).ok, true);
  for (let i = 0; i < 8; i++) {
    const t = h.until('target', i).targets[i];
    world.circles = [{ x: t.u / world.px, y: t.v / world.px, r: 0.035 }];
    h.until('lift', i);
    world.circles = [];
  }
  const fit = h.until('review').fit;
  assert.equal(fit.level, 'green', JSON.stringify(fit.checks));
  const matrix = h.bridge.session.fits[h.id].matrix;
  assert.ok(matrixError(world, matrix) < 1.5, 'fit error ' + matrixError(world, matrix));
  assert.equal(h.cmd({ cmd: 'accept' }).ok, true);
  assert.equal(h.bridge.mode, 'verify');
  assert.equal(h.bridge.sensors.get(h.id).det.radius, 0.035);
});

test('the taped sensor position shows a calibration that is off by the same amount everywhere', () => {
  const world = makeWorld({ venue: true });
  const h = harness(world);
  h.step(40);
  // The sensor is 0.18 m under the picture and 2.5 m from the left. Every target is marked
  // 5 cm too low (a tube that droops the same way each time): the points fit together, the
  // sensor seems 5 cm nearer to the picture than it is, and a ball then lands 5 cm too high.
  h.cmd({ cmd: 'settings', set: { sensorBelow: 0.18, sensorFromLeft: 2.5 } });
  assert.equal(h.cmd({ cmd: 'calibrate' }).ok, true);
  for (let i = 0; i < 8; i++) h.touch(i, [0, 0.05]);
  let fit = h.until('review').fit;
  const check = fit.checks.find((c) => c.id === 'sensor');
  assert.equal(check.level, 'amber');
  assert.match(check.text, /0\.13 m below the bottom edge, the tape measure says 0\.18 m: hits will land about 5 cm too high/);
  assert.equal(fit.level, 'amber');
  h.cmd({ cmd: 'cancel' });
  // Marked properly, the same check is green.
  assert.equal(h.cmd({ cmd: 'calibrate', background: false }).ok, true);
  for (let i = 0; i < 8; i++) h.touch(i);
  fit = h.until('review').fit;
  assert.equal(fit.checks.find((c) => c.id === 'sensor').level, 'green');
  assert.equal(fit.level, 'green', JSON.stringify(fit.checks));
});

test('the wall browser\'s window: not full screen is refused and named, the size is the one the targets were shown at, zoom is no change', () => {
  const world = makeWorld();
  const h = harness(world);
  h.step(40);
  // A normal browser window with tabs on the 2000 x 800 wall: the picture has black bars.
  h.cmd({ cmd: 'viewport', page: 'game', w: 1992, h: 668, dpr: 1, visible: true });
  let s = h.bridge.status();
  assert.deepEqual(s.wall.bars, { window: { w: 1992, h: 668 }, pictureW: 1670, pictureH: 668 });
  assert.match(s.warnings.find((w) => w.code === 'not-full-screen').text, /1992 x 668.*shrunk to 1670 x 668.*F11/);
  let r = h.cmd({ cmd: 'calibrate' });
  assert.equal(r.error, 'wall-not-full-screen');
  assert.match(r.text, /not full screen.*F11/);
  assert.equal(h.cal().active, false);
  // Asked to go on all the same: the rings are closer together on the wall, the session
  // follows, and the review says why the width is off instead of "enter it in the settings".
  assert.equal(h.cmd({ cmd: 'calibrate', anyWindow: true }).ok, true);
  h.cmd({ cmd: 'viewport', page: 'calibrate', w: 1992, h: 668, dpr: 1 });
  const k = (668 / 800) / (1992 / 2000);
  for (let i = 0; i < 8; i++) {
    const t = h.until('target', i).targets[i];
    world.circles = [ball(5 + (t.u / world.px - 5) * k, 2 + (t.v / world.px - 2) * k)];
    h.until('lift', i);
    world.circles = [];
  }
  let cal = h.until('review');
  assert.equal(cal.needForce, true);
  assert.match(cal.fit.checks.find((c) => c.id === 'width').text, /the wall browser was not full screen.*Do not change the width setting.*F11/);
  h.cmd({ cmd: 'cancel' });

  // Full screen (F11 on this wall: 2000 x 799). The window changes after the targets were
  // marked, before the result is accepted: the stored size is the one the targets were shown at.
  h.cmd({ cmd: 'viewport', page: 'game', w: 2000, h: 799, dpr: 1, visible: true });
  h.cmd({ cmd: 'viewport', page: 'calibrate', w: 2000, h: 799, dpr: 1 });
  assert.equal(h.bridge.status().wall.bars, null);
  assert.equal(h.cmd({ cmd: 'calibrate', background: false }).ok, true);
  for (let i = 0; i < 8; i++) h.touch(i);
  h.until('review');
  h.cmd({ cmd: 'viewport', page: 'calibrate', w: 1992, h: 668, dpr: 1 });
  h.cmd({ cmd: 'viewport', page: 'game', w: 1992, h: 668, dpr: 1, visible: true });
  assert.equal(h.cmd({ cmd: 'accept' }).ok, true);
  assert.deepEqual(h.bridge.calibration.sensors[h.id].viewport, { w: 2000, h: 799, dpr: 1 });
  s = h.bridge.status();
  assert.equal(s.wall.changed, true, 'the game runs in another window size now');
  assert.equal(s.wall.calibratedInWindow, false);
  // Back in full screen (the kiosk window is one pixel taller than F11): no alarm.
  h.cmd({ cmd: 'viewport', page: 'game', w: 2000, h: 800, dpr: 1, visible: true });
  assert.equal(h.bridge.status().wall.changed, false);
  // Zoomed to 125 % (Ctrl and +): another size in page units, the same picture on the wall.
  h.cmd({ cmd: 'viewport', page: 'game', w: 1600, h: 640, dpr: 1.25, visible: true });
  s = h.bridge.status();
  assert.equal(s.wall.changed, false);
  assert.equal(s.wall.bars, null);
  // The game says when it is in a background tab; its size is then only the last known one.
  h.cmd({ cmd: 'viewport', page: 'game', w: 1600, h: 640, dpr: 1.25, visible: false });
  assert.equal(h.bridge.status().wall.visible, false);

  // A window that changes size between two targets: the result says so and cannot be
  // accepted without force.
  h.cmd({ cmd: 'game' });
  h.cmd({ cmd: 'viewport', page: 'game', w: 2000, h: 800, dpr: 1, visible: true });
  h.cmd({ cmd: 'viewport', page: 'calibrate', w: 2000, h: 800, dpr: 1 });
  assert.equal(h.cmd({ cmd: 'calibrate', background: false }).ok, true);
  for (let i = 0; i < 4; i++) h.touch(i);
  h.cmd({ cmd: 'viewport', page: 'calibrate', w: 2000, h: 760, dpr: 1 });
  for (let i = 4; i < 8; i++) h.touch(i);
  cal = h.until('review');
  assert.equal(cal.needForce, true);
  assert.match(cal.fit.checks.find((c) => c.id === 'window').text, /changed size during the set-up \(2000 x 800, then 2000 x 760\)/);
});

test('a touch check that is being used is not ended by the idle timeout', () => {
  const world = makeWorld();
  const h = harness(world);
  h.calibrate();
  assert.equal(h.bridge.mode, 'verify');
  world.circles = [ball(5, 2)];
  h.step(5);
  for (let i = 0; i < 3; i++) { h.t += 15 * 60; h.step(5); }
  assert.equal(h.bridge.mode, 'verify', 'three quarters of an hour of touching the wall, no button pressed');
  world.circles = [];
  h.step(5);
  h.t += 21 * 60;
  h.step(2);
  assert.equal(h.bridge.mode, 'run', 'left alone, it returns to the game');
});

test('saving: a refused replace is tried again; a failure is told at the button; the newer .tmp is used at the next start', () => {
  const world = makeWorld();
  const dir = tmpDir();
  const h = harness(world, dir);
  const file = path.join(dir, 'settings.json');
  const real = fs.renameSync;
  let refuse = 1;
  fs.renameSync = (...a) => { if (refuse > 0 && String(a[1]).endsWith('settings.json')) { refuse--; const e = new Error('EPERM: operation not permitted, rename'); e.code = 'EPERM'; throw e; } return real(...a); };
  try {
    // Refused once (a virus scanner had the file open for a moment): saved all the same.
    let r = h.cmd({ cmd: 'settings', set: { ballDiameter: 0.12 } });
    assert.equal(r.ok, true);
    assert.equal(r.saved, undefined);
    assert.equal(JSON.parse(fs.readFileSync(file, 'utf8')).ballDiameter, 0.12);
    // Refused for good: the reply says so, the old file stays, the new data waits in .tmp.
    refuse = 99;
    r = h.cmd({ cmd: 'settings', set: { ballDiameter: 0.09, planeOffset: 0.11 } });
    assert.equal(r.ok, true);
    assert.equal(r.saved, false);
    assert.match(r.saveError, /Could not write.*EPERM/);
    assert.equal(JSON.parse(fs.readFileSync(file, 'utf8')).ballDiameter, 0.12);
    assert.ok(h.bridge.status().warnings.some((w) => w.code === 'disk'));
  } finally {
    fs.renameSync = real;
  }
  // The .tmp must be the newer of the two for the next start to prefer it.
  const later = new Date(Date.now() + 5000);
  fs.utimesSync(file + '.tmp', later, later);
  const again = new Bridge({ dataDir: dir });
  assert.equal(again.settings.ballDiameter, 0.09);
  assert.equal(again.settings.planeOffset, 0.11);
  assert.ok(again.status().warnings.some((w) => w.code === 'file' && /settings\.json: the last save had not been finished.*\.tmp was used and put in its place/.test(w.text)));
  assert.equal(JSON.parse(fs.readFileSync(file, 'utf8')).ballDiameter, 0.09, 'and it is in place now');
  assert.ok(!fs.existsSync(file + '.tmp'));
  // The next good save clears the remark.
  again.command({ cmd: 'settings', set: { margin: 0.05 } });
  assert.ok(!again.status().warnings.some((w) => w.code === 'file'));
  // A missing main file: the .bak is the save before the last, and the remark says so.
  fs.rmSync(file);
  const older = new Bridge({ dataDir: dir });
  assert.equal(older.settings.margin, 0.04, 'the save before the last one');
  assert.ok(older.status().warnings.some((w) => w.code === 'file' && /settings\.json was missing.*\.bak.*save before the last one/.test(w.text)));
});

test('recordings are named after the PC\'s own date and time', () => {
  const world = makeWorld();
  const h = harness(world);
  h.step(5);
  const before = new Date();
  const r = h.cmd({ cmd: 'record', seconds: 1 });
  assert.equal(r.ok, true);
  h.cmd({ cmd: 'record', stop: true });
  const m = /^(\d{4})(\d\d)(\d\d)-(\d\d)(\d\d)(\d\d)-10_10_10_101\.pavo$/.exec(r.files[0]);
  assert.ok(m, r.files[0]);
  const named = new Date(Number(m[1]), Number(m[2]) - 1, Number(m[3]), Number(m[4]), Number(m[5]), Number(m[6]));
  assert.ok(Math.abs(named.getTime() - before.getTime()) < 3000, r.files[0] + ' against local ' + before);
});

test('server: pages say what they are; the game open twice is reported, and start.bat can ask whether it is showing', async () => {
  const dir = tmpDir();
  const app = server.start({ port: 0, host: '127.0.0.1', quiet: true, lidar: { dataDir: dir } });
  await new Promise((resolve) => app.server.once('listening', resolve));
  const port = app.server.address().port;
  const open = [];
  const connect = async (query) => { const c = events(port, query); open.push(c); await c.ready; await new Promise((resolve) => setTimeout(resolve, 30)); return c; };
  try {
    assert.equal((await request(port, 'GET', '/api/wall-open')).text, 'WALL_OPEN=0\n');
    await connect('?role=sensor');
    assert.equal(app.bridge.status().wall.open, 0, 'the sensor page is open, the game is not');
    const wall = await connect('?role=wall');
    await connect('?role=remote');
    await connect('?live=1&role=setup');
    assert.equal((await request(port, 'GET', '/api/wall-open')).text, 'WALL_OPEN=1\n');
    let s = app.bridge.status();
    assert.equal(s.wall.open, 1);
    assert.ok(!s.warnings.some((w) => w.code === 'two-walls'));
    const second = await connect('?role=wall');
    s = app.bridge.status();
    assert.equal(s.wall.open, 2);
    assert.match(s.warnings.find((w) => w.code === 'two-walls').text, /open 2 times.*close the extra tab or window/);
    second.close(); wall.close();
    await new Promise((resolve) => setTimeout(resolve, 60));
    assert.equal(app.bridge.status().wall.open, 0);
    assert.equal((await request(port, 'GET', '/api/wall-open')).text, 'WALL_OPEN=0\n');
    // A program that reads the stream (the simulator's follower) is no page at all.
    await connect('');
    assert.equal(app.bridge.status().wall.open, 0);
    // A browser page of an older build does not say what it is: then the count is not known.
    const old = http.get({ host: '127.0.0.1', port, path: '/api/events', headers: { accept: 'text/event-stream' } });
    old.on('error', () => {});
    await new Promise((resolve) => old.once('response', resolve));
    await new Promise((resolve) => setTimeout(resolve, 30));
    assert.equal(app.bridge.status().wall.open, null);
    old.destroy();
  } finally {
    for (const c of open) c.close();
    await app.close();
  }
});

test('server command line: sensor options without --lidar are noticed', () => {
  assert.deepEqual(server.parseArgs(['--lidar-port', '2369']), { lidar: null, ignored: ['--lidar-port'] });
  assert.equal(server.parseArgs(['--lidar', '--lidar-port', '2369']).ignored, undefined);
});

test('server: a page that stops reading is dropped; nothing is kept for it without limit', { timeout: 30000 }, async () => {
  const net = require('net');
  const app = server.start({ port: 0, host: '127.0.0.1', quiet: true });
  await new Promise((resolve) => app.server.once('listening', resolve));
  const port = app.server.address().port;
  // A raw client that asks for the event stream and then never reads a byte.
  const stuck = net.connect(port, '127.0.0.1');
  stuck.on('error', () => {});
  await new Promise((resolve) => stuck.once('connect', resolve));
  stuck.pause();
  stuck.write('GET /api/events?role=frozen HTTP/1.1\r\nHost: x\r\n\r\n');
  const good = events(port, '?role=reader');
  await good.ready;
  await new Promise((resolve) => setTimeout(resolve, 50));
  try {
    assert.equal(app.pages().other, 2, JSON.stringify(app.pages()));
    const big = 'x'.repeat(60000);
    let sent = 0;
    for (; sent < 1500 && app.pages().other === 2; sent++) await request(port, 'POST', '/api/send', { t: 'note', d: { i: sent, big } });
    assert.equal(app.pages().other, 1, 'the server let go of the client that did not read (after ' + sent + ' messages of 60 KB)');
    assert.ok(await good.wait(() => good.of('note').length >= sent - 1), 'the client that reads got every message');
    assert.equal((await request(port, 'GET', '/')).status, 200);
  } finally {
    stuck.destroy(); good.close();
    await app.close();
  }
});
