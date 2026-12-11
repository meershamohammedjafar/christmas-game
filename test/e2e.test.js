'use strict';
// End to end on the simulator: the venue's wall (5 m x 2 m, sensor under the bottom edge),
// the real bridge, and nothing between them but the sensor's packets.
//
// Every test calibrates the way the real flow does: through the bridge's calibration
// session, with a simulated technician pressing a ball on the targets. No test takes a
// transform from the simulator's geometry. Everything but the last test runs on a virtual
// clock (tools/detection-study.js has the stand); the last one sends real UDP packets from
// a simulator process to a bridge on a free port.
//
// The bounds asserted here are looser than what docs/detection-study.md reports for the
// same conditions, by enough that a different seed does not fail them, and tight enough
// that a broken detector does. Nothing here involves a real sensor, wall or ball.
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('fs');
const os = require('os');
const path = require('path');
const { spawn } = require('child_process');

const { Bridge } = require('../lidar/bridge.js');
const { makeRandom } = require('../lidar/sim.js');
const study = require('../tools/detection-study.js');

const CLI = path.resolve(__dirname, '..', 'tools', 'pavo-sim.js');

// The mid-size foam ball of the study: 12 cm, scan plane 9.5 cm from the wall.
const BALL = 0.12, OFFSET = 0.095;

const tmpDirs = [];
process.on('exit', () => { for (const dir of tmpDirs) fs.rmSync(dir, { recursive: true, force: true }); });
function tmpDir() {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'lidar-e2e-'));
  tmpDirs.push(dir);
  return dir;
}

// A stand with one loosely mounted sensor: a little off centre, turned a degree or two,
// either way up, with a beam grid of its own.
function stand(seed, more) {
  const rnd = makeRandom(seed * 7 + 3);
  const o = Object.assign({ diameter: BALL, offset: OFFSET }, more);
  const sensor = study.looseSensor(rnd);
  const s = new study.Stand({
    seed,
    world: Object.assign({ crowd: 10, plane: { offset: o.offset }, scanner: { gridPhase: 'random' } }, o.world),
    sensors: o.sensors || [{ sensor }],
    settings: Object.assign({ ballDiameter: o.diameter, planeOffset: o.offset }, o.settings),
  });
  s.pose = sensor;
  return s;
}

test('calibration through the session, reach targets: the whole wall is mapped to a few centimetres', () => {
  for (const seed of [1, 2, 3, 4, 5, 6]) {
    const s = stand(seed);
    try {
      const cal = s.calibrate({ preset: 'reach', diameter: BALL, aimSd: 0.015, tremor: 0.003 });
      assert.equal(cal.ok, true, 'seed ' + seed + ': ' + JSON.stringify(cal).slice(0, 300));
      const fit = s.bridge.calibration.sensors['10.10.10.101'].fit;
      assert.equal(cal.review.n, 8);
      assert.notEqual(cal.level, 'red', JSON.stringify(cal.review.checks));
      assert.equal(fit.model, 'similarity');
      // The sensor's turned and possibly mirrored mounting is found from the data.
      assert.equal(fit.mirror, s.pose.mirror, 'seed ' + seed + ': mirror');
      assert.equal(fit.mirrorDecided, 'data');
      // What the review shows the technician agrees with the truth.
      assert.ok(Math.abs(fit.widthM - 5) < 0.06, 'measured width ' + fit.widthM);
      assert.equal(fit.sensor.side, 'bottom');
      assert.ok(Math.abs(fit.sensor.belowBottomM - s.pose.below) < 0.04, 'sensor ' + fit.sensor.belowBottomM + ' m below, really ' + s.pose.below);
      assert.ok(Math.abs(fit.sensor.fromLeftM - s.pose.x) < 0.04, 'sensor ' + fit.sensor.fromLeftM + ' m from the left, really ' + s.pose.x);
      assert.ok(fit.rmsCm < 3.5, 'residual RMS ' + fit.rmsCm);
      // The fit over the whole wall, corners included, against where things really are.
      assert.ok(cal.wall.meanCm < 2.5, 'seed ' + seed + ': mean error on the wall ' + cal.wall.meanCm + ' cm');
      assert.ok(cal.wall.maxCm < 4.5, 'seed ' + seed + ': worst error on the wall ' + cal.wall.maxCm + ' cm');
      // About 36 s of the technician's time: 6 s for the background, under 4 s per target.
      assert.ok(cal.seconds < 60 && cal.retries === 0, cal.seconds + ' s, ' + cal.retries + ' retries');
      assert.equal(s.bridge.mode, 'run');
      // Saved, and a restarted bridge resumes run mode with it.
      const again = new Bridge({ dataDir: s.dir });
      assert.equal(again.mode, 'run');
      assert.deepEqual(again.calibration.sensors['10.10.10.101'].fit.matrix, fit.matrix);
    } finally {
      s.close();
    }
  }
});

test('calibration through the session, full-wall targets, ball on a stick, careless aim, tilted plane', () => {
  const cases = [
    { seed: 11, cal: { preset: 'full', diameter: BALL, holder: 'stick' }, max: 4.5 },
    { seed: 12, cal: { preset: 'full', diameter: BALL }, max: 4.5 },
    // Plane half a degree out of parallel (2 cm over the height of the wall).
    { seed: 13, cal: { preset: 'full', diameter: BALL }, world: { plane: { offset: OFFSET, pitchDeg: 0.5 } }, max: 4.5 },
    // A 15 cm ball as the probe, and a canopy that returns nothing at all.
    { seed: 14, cal: { preset: 'reach', diameter: 0.15 }, settings: { probeDiameter: 0.15 }, world: { venue: { canopy: 0 } }, max: 4.5 },
    // Aim error of 4 cm per axis: still usable, and the review says it is not clean.
    { seed: 15, cal: { preset: 'full', diameter: BALL, aimSd: 0.04 }, max: 9, sloppy: true },
  ];
  for (const c of cases) {
    const s = stand(c.seed, { world: c.world, settings: c.settings });
    try {
      const cal = s.calibrate(Object.assign({ force: true }, c.cal));
      assert.equal(cal.ok, true, 'seed ' + c.seed + ': ' + JSON.stringify(cal).slice(0, 300));
      const fit = s.bridge.calibration.sensors['10.10.10.101'].fit;
      assert.equal(fit.mirror, s.pose.mirror);
      assert.ok(cal.wall.maxCm < c.max, 'seed ' + c.seed + ': worst error on the wall ' + cal.wall.maxCm + ' cm');
      if (c.sloppy) assert.ok(fit.rmsCm > 2, 'a careless calibration shows in the residuals: ' + fit.rmsCm);
      else assert.notEqual(cal.level, 'red', JSON.stringify(cal.review.checks));
      if (c.cal.preset === 'full') assert.ok(fit.spanV > 0.75, 'the full preset covers the height: ' + fit.spanV);
    } finally {
      s.close();
    }
  }
});

test('200 throws of a 12 cm ball at 5 to 12 m/s: nearly all are hits, none twice, at the right place and time', () => {
  const s = stand(21);
  try {
    assert.equal(s.calibrate({ diameter: BALL }).ok, true);
    s.wait(1);
    const from = s.time;
    const throws = study.runThrows(s, { count: 200, boxes: study.REGIONS.wall.boxes, speed: [5, 12], diameter: BALL });
    const sc = study.score(throws, s.hits, from, s.time, s);
    const sum = study.summary(sc);
    // The study finds 99.4 to 99.6 % here; a ball that the beam never touched cannot be detected.
    assert.ok(sum.detectedPct >= 96, 'detected ' + sum.detectedPct + ' % (seen by the beam: ' + sum.seenPct + ' %)');
    assert.ok(sum.ofSeenPct >= 97, 'of the balls the beam saw, ' + sum.ofSeenPct + ' % became hits');
    assert.equal(sc.double, 0, 'no ball counted twice');
    assert.equal(sc.stray, 0, 'no hit without a ball');
    assert.ok(sc.hits <= 200);
    assert.ok(sum.errP50 < 5 && sum.errP95 < 12, 'position error ' + sum.errP50 + ' / ' + sum.errP95 + ' cm (median / 95th)');
    // A hit leaves the bridge a millisecond or two after the beam passed the ball, and within
    // one revolution of the ball touching the wall (often before: the plane is 9.5 cm out).
    assert.ok(sum.bridgeP50 < 4 && sum.bridgeP95 < 8, 'bridge delay ' + sum.bridgeP50 + ' / ' + sum.bridgeP95 + ' ms');
    assert.ok(sum.afterP5 > -60 && sum.afterP95 < 40, 'hit time against contact: ' + sum.afterP5 + ' .. ' + sum.afterP95 + ' ms');
    // The game got exactly these hits, as fractions of the stage.
    assert.equal(s.gameHits.length, sc.hits);
    for (const h of s.gameHits) assert.ok(h.x >= 0 && h.x <= 1 && h.y >= 0 && h.y <= 1);
    assert.equal(s.bridge.status().sensors[0].disturbedScans, 0);
  } finally {
    s.close();
  }
});

test('hard throws (12 to 20 m/s) are missed more often, for want of a beam on the ball, but never counted twice', () => {
  const s = stand(22);
  try {
    assert.equal(s.calibrate({ diameter: BALL }).ok, true);
    s.wait(1);
    const from = s.time;
    const throws = study.runThrows(s, { count: 150, boxes: study.REGIONS.wall.boxes, speed: [12, 20], diameter: BALL });
    const sc = study.score(throws, s.hits, from, s.time, s);
    const sum = study.summary(sc);
    // The study's offset sweep finds 88 to 90 % for these speeds: the 32 ms between two
    // visits of the beam is longer than a fast ball stays in the plane.
    assert.ok(sum.detectedPct >= 75 && sum.detectedPct < 99.5, 'detected ' + sum.detectedPct + ' %');
    assert.ok(sum.seenPct < 99.5, 'the simulator must not flatter: seen ' + sum.seenPct + ' %');
    assert.ok(sum.ofSeenPct >= 93, 'of the balls the beam saw, ' + sum.ofSeenPct + ' % became hits');
    assert.equal(sc.double + sc.stray, 0);
  } finally {
    s.close();
  }
});

test('nobody throws at the picture: no hits from passers-by, stray readings, balls on the strip, the sides or the floor', () => {
  // 0.015 h = 54 s of virtual time per scene, about 1700 scans.
  const scenes = [
    ['crowd', {}],                 // people walking past the wall edges, 30 a minute
    ['spikes', {}],                // the same plus 2 stray single readings a second
    ['strip', {}],                 // hard throws at the strip under the picture, one in four on the sensor
    ['strip', { shakeX: 5 }],      // the same with five times the shake
    ['sides', {}],                 // hard throws at the loudspeakers
    ['rest', { hours: 0.035 }],     // balls lying on the stage floor against the wall
  ];
  let seed = 30;
  for (const [scene, extra] of scenes) {
    const r = study.quietCell(Object.assign({ seed: seed++, scene, hours: 0.015, diameter: BALL }, extra));
    assert.ok(!r.failed, scene + ': ' + r.failed);
    assert.equal(r.hits, 0, scene + (extra.shakeX ? ' x5' : '') + ': ' + JSON.stringify(r.where));
    if (scene === 'strip' || scene === 'sides') assert.ok(r.events >= 25, 'balls thrown: ' + r.events);
    if (scene === 'rest') assert.ok(r.events >= 2);
  }
});

test('an arm reaching in gives one hit per reach and no more; someone walking along the wall at most one per pass', () => {
  // A hand arriving at the wall looks like a ball in a single scan: one hit per reach is
  // the documented limit, a second one from the same reach would be a fault.
  const arm = study.quietCell({ seed: 40, scene: 'arm', hours: 0.025, diameter: BALL });
  assert.ok(arm.events >= 8);
  assert.ok(arm.hits <= arm.events, arm.hits + ' hits from ' + arm.events + ' reaches');
  assert.ok(arm.counters.obstructions >= arm.events - 2, 'the held arm is reported as an obstruction');
  const staff = study.quietCell({ seed: 41, scene: 'staff', hours: 0.025, diameter: BALL });
  assert.ok(staff.events >= 4);
  assert.ok(staff.hits <= staff.events, staff.hits + ' hits from ' + staff.events + ' passes');
});

test('two sensors side by side are calibrated in one session and never count a ball twice', () => {
  const rnd = makeRandom(50);
  const a = study.looseSensor(rnd);
  const s = stand(50, { sensors: [{ sensor: Object.assign({}, a, { x: a.x - 0.15 }) },
    { sensor: Object.assign({}, a, { x: a.x + 0.15, yawDeg: a.yawDeg + 0.7 }), scanner: { startTurn: 0.41 } }] });
  try {
    const cal = s.calibrate({ diameter: BALL });
    assert.equal(cal.ok, true, JSON.stringify(cal).slice(0, 300));
    assert.deepEqual(Object.keys(cal.sensors).sort(), ['10.10.10.101', '10.10.10.102']);
    for (const id of Object.keys(cal.sensors)) assert.ok(cal.sensors[id].wall.maxCm < 4.5, id + ': ' + cal.sensors[id].wall.maxCm + ' cm');
    s.wait(1);
    const from = s.time;
    const throws = study.runThrows(s, { count: 120, boxes: study.REGIONS.wall.boxes, speed: [12, 20], diameter: BALL });
    const sc = study.score(throws, s.hits, from, s.time, s);
    const sum = study.summary(sc);
    // Either sensor seeing the ball is enough. Over 5 to 20 m/s the study finds 98.6 % with
    // two sensors against 94.2 % with one; these are the hard throws only, with the second
    // rotor 0.41 of a revolution behind the first.
    assert.ok(sum.detectedPct >= 90, 'detected ' + sum.detectedPct + ' % with two sensors');
    assert.equal(sc.double + sc.stray, 0, 'two sensors, one hit per ball');
    assert.ok(new Set(s.hits.map((h) => h.sensor)).size === 2, 'both sensors fire hits');
  } finally {
    s.close();
  }
});

test('the first assumed wall (10 m x 4 m, sensor above the top edge) still works end to end', () => {
  const r = study.throwCell({ seed: 60, venue: 'top10x4', diameter: 0.15, offset: 0.10, boxes: [[0.02, 0.98, 0.02, 0.90]], speed: [5, 12], throws: 80 });
  assert.ok(!r.failed, String(r.failed));
  const sum = study.summary(r);
  assert.ok(r.calibration.wall.maxCm < 6, 'worst error on the wall ' + r.calibration.wall.maxCm + ' cm');
  assert.ok(sum.detectedPct >= 93, 'detected ' + sum.detectedPct + ' %');
  assert.equal(r.double + r.stray, 0);
});

// ---------------------------------------------------------------------------------------
// The site as found: the sensor fixed at floor level 0.37 m under the picture, its beam
// 11 cm in front of the LED face, 9 cm balls. A ball on the wall ends short of the beam.

function siteStand(seed, more) {
  const o = Object.assign({ diameter: 0.09 }, more);
  return new study.Stand({
    seed,
    world: { crowd: 10, plane: { offset: 0.11 }, scanner: { gridPhase: 'random' } },
    sensors: [{ sensor: { x: 2.52, below: 0.37, yawDeg: 1.2, mirror: false } }],
    settings: Object.assign({ ballDiameter: o.diameter, planeOffset: 0.11 }, o.settings),
  });
}

test('site: the 9 cm ball is refused as the thing to hold; a 7 cm tube held end-on maps the wall; gentle throws count, hard ones only partly', () => {
  const s = siteStand(31);
  try {
    // The game ball: the session does not start, and says what to hold instead.
    let cal = s.calibrate({ diameter: 0.09 });
    assert.equal(cal.ok, false);
    assert.equal(cal.error, 'probe-cannot-reach');
    assert.match(s.bridge.status().warnings.find((w) => w.code === 'plane-offset').text, /only seen in flight.*balls of 14 cm or more/);
    // A tube of 7 cm, entered as such.
    s.command({ cmd: 'settings', set: { probe: 'tube', probeDiameter: 0.07 } });
    cal = s.calibrate({ preset: 'full', probe: 'cylinder', diameter: 0.07 });
    assert.equal(cal.ok, true, JSON.stringify(cal).slice(0, 300));
    assert.equal(cal.level, 'green', JSON.stringify(cal.review.checks));
    assert.equal(cal.retries, 0);
    assert.ok(cal.wall.meanCm < 2.5 && cal.wall.maxCm < 4.5, 'wall error ' + cal.wall.meanCm + ' / ' + cal.wall.maxCm + ' cm');
    const fit = s.bridge.calibration.sensors['10.10.10.101'].fit;
    assert.equal(fit.model, 'similarity');
    assert.ok(Math.abs(fit.sensor.belowBottomM - 0.37) < 0.04, 'sensor ' + fit.sensor.belowBottomM + ' m below');
    s.wait(1);
    // Gentle throws are all in the beam long enough.
    let from = s.time;
    let throws = study.runThrows(s, { count: 120, boxes: study.REGIONS.wall.boxes, speed: 5, diameter: 0.09 });
    let sc = study.score(throws, s.hits, from, s.time, s);
    assert.ok(study.summary(sc).detectedPct >= 95, 'at 5 m/s: ' + study.summary(sc).detectedPct + ' %');
    assert.equal(sc.double + sc.stray, 0);
    // Ordinary throws: the ball crosses the beam between two sweeps about one time in three.
    // No setting changes that; the documents say so, and this bound keeps them honest.
    from = s.time;
    throws = study.runThrows(s, { count: 200, boxes: study.REGIONS.wall.boxes, speed: 10, diameter: 0.09 });
    sc = study.score(throws, s.hits, from, s.time, s);
    const sum = study.summary(sc);
    assert.ok(sum.detectedPct >= 55 && sum.detectedPct <= 85, 'at 10 m/s: ' + sum.detectedPct + ' % (seen by the beam: ' + sum.seenPct + ' %)');
    assert.equal(sc.double, 0, 'no ball counted twice: the merge distance follows the beam distance');
    assert.equal(sc.stray, 0);
  } finally {
    s.close();
  }
});

test('site: a ball lying by the floor-level sensor hides part of the wall, and that is reported while it lies there', () => {
  const s = siteStand(32, { settings: { probe: 'tube', probeDiameter: 0.07 } });
  try {
    assert.equal(s.calibrate({ probe: 'cylinder', diameter: 0.07 }).ok, true);
    const sim = s.sim, sensor = sim.describe().sensor;
    const hidden = () => s.bridge.status().warnings.find((w) => w.code === 'wall-hidden');
    // Play: throws, and a hand on the wall for two seconds. Nothing is reported.
    let worst = 0;
    for (let i = 0; i < 30; i++) {
      sim.throwRandom({ at: s.time + 0.3, speed: 6, diameter: 0.09 });
      s.wait(0.5);
      if (i % 10 === 9) { sim.clear('throw'); sim.hold({ u: 0.3 + 0.02 * i, v: 0.6, probe: 'hand', at: s.time, seconds: 2 }); s.wait(3.5); }
      worst = Math.max(worst, s.bridge.hidden ? s.bridge.hidden.percent : 0);
    }
    sim.clear('throw');
    assert.equal(worst, 0);
    assert.equal(hidden(), undefined);
    // A 15 cm ball comes to rest on the carpet 20 cm beside the sensor, in the scan plane:
    // about a tenth of the picture is behind it. It is no hit and no obstruction.
    const before = s.hits.length;
    sim.restBall({ x: sensor.x - 0.20, y: sim.floorY - 0.075, z: 0.11, diameter: 0.15 });
    s.wait(8);
    assert.equal(s.hits.length, before);
    const w = hidden();
    assert.ok(w, 'reported after a few seconds');
    assert.match(w.text, /hides about \d+% of the wall.*foot of the wall near the sensor/);
    assert.ok(s.bridge.hidden.percent >= 6 && s.bridge.hidden.percent <= 14, s.bridge.hidden.percent + ' %');
    assert.equal(s.bridge.status().detecting, true, 'the rest of the wall keeps working');
    // Picked up: the remark goes away by itself.
    sim.clear('rest');
    s.wait(4);
    assert.equal(hidden(), undefined);
    // A ball that lay there while the empty wall was measured is part of that measurement:
    // said as long as that measurement is in use.
    sim.restBall({ x: sensor.x + 0.25, y: sim.floorY - 0.075, z: 0.11, diameter: 0.15 });
    s.wait(1);
    s.command({ cmd: 'background', delay: 0 });
    s.wait(5);
    s.command({ cmd: 'game' });
    s.wait(1);
    const stored = s.bridge.status().warnings.find((x) => x.code === 'background-hides');
    assert.ok(stored);
    assert.match(stored.text, /hid about \d+% of the picture.*measure the empty wall again/);
    sim.clear('rest');
    s.command({ cmd: 'background', delay: 0 });
    s.wait(5);
    assert.ok(!s.bridge.status().warnings.some((x) => x.code === 'background-hides'));
  } finally {
    s.close();
  }
});

// ---------------------------------------------------------------------------------------
// Real packets over UDP

test('UDP smoke test: a simulator process sends to a bridge on a free port; scans arrive at 31 per second and balls become hits', { timeout: 40000 }, async () => {
  // Calibrate on the virtual clock first, for a sensor that will be known by the address
  // its packets come from. The simulator process below is the same world (seed 3, defaults).
  const dir = tmpDir();
  const s = new study.Stand({ seed: 3, sensors: [{ id: '127.0.0.1' }], dataDir: dir });
  const cal = s.calibrate({ diameter: 0.15 });
  s.close();
  assert.equal(cal.ok, true, JSON.stringify(cal).slice(0, 300));

  const bridge = new Bridge({ dataDir: dir, source: { type: 'udp', port: 0, address: '127.0.0.1' } });
  const hits = [];
  bridge.on('msg', (topic, d) => { if (topic === 'cmd' && d.c === 'hit') hits.push(d); });
  const listening = new Promise((resolve) => bridge.once('listening', resolve));
  bridge.start();
  const address = await listening;
  assert.equal(bridge.mode, 'run', 'a stored calibration resumes run mode');

  // The grid scenario throws a 15 cm ball at 8.5 m/s at 15 fixed points, two a second.
  const child = spawn(process.execPath, [CLI, '--to', '127.0.0.1:' + address.port, '--control', 'off', '--scenario', 'grid', '--rate', '2', '--seed', '3', '--quiet'],
    { stdio: ['ignore', 'ignore', 'pipe'] });
  let stderr = '';
  child.stderr.on('data', (c) => { stderr += c; });
  try {
    const started = Date.now();
    let status = null;
    while (Date.now() - started < 15000) {
      await new Promise((resolve) => setTimeout(resolve, 250));
      status = bridge.status();
      if (hits.length >= 8) break;
    }
    assert.equal(stderr, '');
    assert.equal(status.sensors.length, 1);
    const sensor = status.sensors[0];
    assert.equal(sensor.id, '127.0.0.1');
    assert.equal(sensor.online, true);
    assert.ok(sensor.scansPerS > 27 && sensor.scansPerS < 35, 'scans per second: ' + sensor.scansPerS);
    assert.ok(sensor.packetsPerS > 850 && sensor.packetsPerS < 1080, 'packets per second: ' + sensor.packetsPerS);
    assert.equal(sensor.beams, 562);
    assert.equal(status.detecting, true);
    assert.equal(sensor.background.matches, true);
    // 15 cm balls at 8.5 m/s are seen nearly always: of the throws so far at most two are missing.
    assert.ok(hits.length >= 8, hits.length + ' hits after ' + (Date.now() - started) + ' ms');
    // Each hit is at one of the grid's points (u 0.1 .. 0.9, v 0.2 / 0.5 / 0.8), within 15 cm.
    for (const h of hits) {
      let best = Infinity;
      for (const v of [0.2, 0.5, 0.8]) for (const u of [0.1, 0.3, 0.5, 0.7, 0.9]) best = Math.min(best, Math.hypot((h.x - u) * 5, (h.y - v) * 2));
      assert.ok(best < 0.15, 'hit at ' + h.x + ', ' + h.y + ' is ' + best.toFixed(2) + ' m from the nearest target');
    }
    assert.ok(status.latency && status.latency.medianMs < 30, 'bridge delay ' + JSON.stringify(status.latency));
  } finally {
    child.kill();
    bridge.stop();
  }
});
