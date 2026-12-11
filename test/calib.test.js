'use strict';
// Tests for lidar/calib.js: fitting sensor metres to stage pixels.
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('fs');
const path = require('path');

const calib = require('../lidar/calib.js');

const DEG = Math.PI / 180;

// Repeatable random numbers.
function random(seed) {
  let a = seed >>> 0;
  const next = () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
  next.gauss = () => Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next());
  return next;
}

// The venue: a 5 m x 2 m wall shown at 400 px per metre, the sensor 0.18 m under the bottom
// edge at the centre, its front pointing up the wall. Wall metres: X from the left edge, Y
// down from the top edge, so the sensor is at Y = 2.18.
// Returns a function that says where the sensor sees a stage point.
// stretchV: the display shows the stage taller (or shorter) than square pixels would.
// tilt: scan plane tilted about the wall's horizontal axis, degrees.
// top: the first assumed wall instead (10 m x 4 m at 200 px per metre, sensor above the top
// edge looking down).
function rig(options) {
  const top = !!(options && options.top);
  const o = Object.assign({ yaw: 0, mirror: false, sensorX: top ? 5 : 2.5, sensorY: top ? -0.25 : 2.18, stretchV: 1, tilt: 0 }, options);
  const px = top ? 200 : 400;
  const turn = (o.yaw + (top ? 0 : 180)) * DEG;        // looking up is half a turn from looking down
  const c = Math.cos(turn), s = Math.sin(turn), m = o.mirror ? -1 : 1;
  const k = Math.cos(o.tilt * DEG);     // a tilted plane sees wall heights stretched by 1/cos
  return {
    px,
    // stage px -> sensor metres
    see(u, v) {
      const X = u / px, Y = v / px / o.stretchV;
      const dx = (X - o.sensorX) * m, dy = (Y - o.sensorY) / k;
      return { x: c * dx - s * dy, y: s * dx + c * dy };
    },
  };
}

function capture(r, targets, noise, rnd) {
  return targets.map((t, i) => {
    const p = r.see(t.u, t.v);
    return { id: i, u: t.u, v: t.v, x: p.x + (noise ? rnd.gauss() * noise : 0), y: p.y + (noise ? rnd.gauss() * noise : 0) };
  });
}

// Largest error of a fitted matrix over the four wall corners, in centimetres.
function cornerError(r, matrix) {
  let worst = 0;
  for (const [u, v] of [[0, 0], [2000, 0], [0, 800], [2000, 800]]) {
    const p = r.see(u, v);
    const q = calib.apply(matrix, p.x, p.y);
    worst = Math.max(worst, Math.hypot(q.u - u, q.v - v) / r.px * 100);
  }
  return worst;
}

const REACH = calib.targets('reach', {});
const FULL = calib.targets('full', {});

test('apply and invert are each other\'s opposite', () => {
  const m = [180, -40, 900, 35, 190, -60];
  const inv = calib.invert(m);
  const p = calib.apply(m, 1.3, 2.7);
  const back = calib.apply(inv, p.u, p.v);
  assert.ok(Math.abs(back.u - 1.3) < 1e-9 && Math.abs(back.v - 2.7) < 1e-9);
  assert.equal(calib.invert([1, 2, 0, 2, 4, 0]), null);
});

test('target presets: far-apart targets first, inside the stage, reach rows low on the wall', () => {
  for (const list of [REACH, FULL]) {
    assert.equal(list.length, 8);
    for (const t of list) assert.ok(t.u >= 40 && t.u <= 1960 && t.v >= 40 && t.v <= 760, JSON.stringify(t));
    // The first two targets are the lower corners: 4.6 m apart on one row.
    assert.ok(list[1].u - list[0].u > 1800);
    assert.equal(list[0].v, list[1].v);
    assert.ok(list[0].v >= 640);
    // Nothing low at the centre: a sensor under the bottom edge is 0.2 to 0.4 m from there.
    for (const t of list) assert.ok(Math.hypot(t.u / 400 - 2.5, t.v / 400 - 2.18) > 0.8, 'target too close to the sensor: ' + JSON.stringify(t));
  }
  // The wall is 2 m tall with its bottom edge 0.4 m above the stage floor. Reach preset at
  // the default 1.8 m: rows 0.4 m and 1.4 m above the bottom edge (0.6 m and 1.6 m below the top).
  assert.deepEqual([...new Set(REACH.map((t) => t.v))].sort((a, b) => a - b), [240, 640]);
  // Full preset: 0.2 m inside the top and bottom edges, and the middle.
  assert.deepEqual([...new Set(FULL.map((t) => t.v))].sort((a, b) => a - b), [80, 400, 720]);
  assert.deepEqual([...new Set(FULL.map((t) => t.u))].sort((a, b) => a - b), [80, 1000, 1920]);
  // A wall whose bottom edge is 1 m above the floor leaves 0.8 m of reach: rows 0.3 m and
  // 0.8 m above the bottom edge.
  const raised = calib.targets('reach', { wallBottom: 1 });
  assert.deepEqual([...new Set(raised.map((t) => t.v))].sort((x, y) => x - y), [480, 680]);
  // The rows never come closer together than 0.5 m, even for a short reach.
  const low = calib.targets('reach', { reachHeight: 0.8 });
  const rows = [...new Set(low.map((t) => t.v))].sort((x, y) => x - y);
  assert.ok(rows[1] - rows[0] >= 200 && rows[1] <= 760);
  // A tall reach never leaves the wall.
  assert.ok(Math.min(...calib.targets('reach', { reachHeight: 4 }).map((t) => t.v)) >= 80);
  assert.equal(calib.targets('nonsense', {}), null);
  // Another wall is only other numbers: 10 m x 4 m reaching the floor, as first assumed.
  const old = calib.targets('reach', { wallWidth: 10, wallBottom: 0 });
  assert.deepEqual([...new Set(old.map((t) => t.v))].sort((a, b) => a - b), [440, 720]);
  assert.deepEqual(old.slice(0, 2).map((t) => t.u), [80, 1920]);
  // A height that does not follow from the width is used for the rows.
  const tall = calib.targets('full', { wallWidth: 5, wallHeight: 2.5 });
  assert.deepEqual([...new Set(tall.map((t) => t.v))].sort((a, b) => a - b), [80, 400, 720]);
});

test('similarity: recovers a known map exactly, with and without mirroring', () => {
  for (const mirror of [false, true]) {
    for (const yaw of [0, 3.5, -4]) {
      const r = rig({ yaw, mirror, sensorX: 2.6, sensorY: 2.2 });
      const fit = calib.solve(capture(r, REACH, 0), {});
      assert.equal(fit.ok, true);
      assert.equal(fit.model, 'similarity');
      assert.equal(fit.mirror, mirror, 'mirror flag');
      assert.equal(fit.mirrorDecided, 'data');
      assert.ok(fit.rmsCm < 0.01, 'rms ' + fit.rmsCm);
      assert.ok(cornerError(r, fit.matrix) < 0.01);
      assert.ok(Math.abs(fit.scale - 400) < 1e-6);
      assert.ok(Math.abs(fit.widthM - 5) < 1e-3 && Math.abs(fit.heightM - 2) < 1e-3);
      assert.equal(fit.sensor.side, 'bottom');
      assert.ok(Math.abs(fit.sensor.belowBottomM - 0.2) < 1e-3 && Math.abs(fit.sensor.fromLeftM - 2.6) < 1e-3);
      assert.match(fit.checks.find((c) => c.id === 'sensor').text, /0\.20 m below the bottom edge, 2\.60 m from the left/);
      assert.equal(fit.level, 'green');
      assert.deepEqual(fit.outliers, []);
    }
  }
});

test('the first assumed wall still solves: 10 m wide, sensor above the top edge', () => {
  const r = rig({ top: true, yaw: 2, mirror: true, sensorX: 5.2, sensorY: -0.3 });
  const targets = calib.targets('reach', { wallWidth: 10, wallBottom: 0 });
  const fit = calib.solve(capture(r, targets, 0), { wallWidth: 10 });
  assert.equal(fit.model, 'similarity');
  assert.equal(fit.mirror, true);
  assert.ok(cornerError(r, fit.matrix) < 0.01);
  assert.ok(Math.abs(fit.scale - 200) < 1e-6 && Math.abs(fit.widthM - 10) < 1e-3);
  assert.equal(fit.sensor.side, 'top');
  assert.ok(Math.abs(fit.sensor.aboveTopM - 0.3) < 1e-3 && Math.abs(fit.sensor.fromLeftM - 5.2) < 1e-3);
  assert.equal(fit.level, 'green');
  // The same points judged against the venue's 5 m: the width check says so.
  assert.equal(calib.solve(capture(r, targets, 0), {}).checks.find((c) => c.id === 'width').level, 'red');
  // Wall settings that do not have the stage's 5:2 shape are pointed out.
  assert.ok(calib.solve(capture(r, targets, 0), { wallWidth: 10, wallHeight: 3 }).checks.some((c) => c.id === 'shape' && c.level === 'amber'));
  assert.ok(!fit.checks.some((c) => c.id === 'shape'));
});

test('two points: the sensor position decides the mirror, and the result asks for more points', () => {
  for (const mirror of [false, true]) {
    const r = rig({ yaw: 2, mirror });
    const fit = calib.solve(capture(r, REACH.slice(0, 2), 0), {});
    assert.equal(fit.ok, true);
    assert.equal(fit.mirrorDecided, 'prior');
    assert.equal(fit.mirror, mirror);
    assert.ok(cornerError(r, fit.matrix) < 0.01);
    assert.equal(fit.level, 'red');                       // nothing can be checked with 2 points
    assert.ok(fit.checks.some((c) => c.id === 'points' && c.level === 'red'));
    assert.equal(fit.rmsCm, 0);
    assert.equal(fit.looRmsCm, null);
  }
  assert.equal(calib.solve([{ x: 0, y: 1, u: 10, v: 10 }], {}).ok, false);
  assert.equal(calib.solve([{ x: 0, y: 1, u: 10, v: 10 }, { x: 0, y: 1, u: 500, v: 10 }], {}).error, 'points-coincide');
});

test('two points: when the sensor position cannot decide either, the mirror stays undecided', () => {
  // Two targets on one line fit both orientations exactly. The sensor's own position (it must
  // be just outside the wall) normally settles it; a sensor 3 m below the wall with targets on
  // the middle row looks impossible both ways, so nothing can.
  const far = rig({ sensorY: 5 });
  const und = calib.solve(capture(far, [{ u: 80, v: 400 }, { u: 1920, v: 400 }], 0), {});
  assert.equal(und.mirrorDecided, 'undecided');
  assert.ok(und.checks.some((c) => c.id === 'mirror' && c.level === 'red'));
  assert.ok(und.alternatives.plain && und.alternatives.mirrored);
  // A third target off the line settles it from the data.
  const three = calib.solve(capture(far, [{ u: 80, v: 400 }, { u: 1920, v: 400 }, { u: 1000, v: 700 }], 0), {});
  assert.equal(three.mirrorDecided, 'data');
  assert.equal(three.mirror, false);
});

test('noise: reach preset, 2 cm touch error, the similarity holds the top corners', () => {
  const rnd = random(11);
  const errors = [];
  for (let trial = 0; trial < 300; trial++) {
    const r = rig({ yaw: (rnd() - 0.5) * 10, mirror: trial % 2 === 0, sensorX: 2.5 + (rnd() - 0.5) * 0.4, sensorY: 2.15 + rnd() * 0.10 });
    const fit = calib.solve(capture(r, REACH, 0.02, rnd), {});
    assert.equal(fit.model, 'similarity');
    assert.equal(fit.mirror, trial % 2 === 0);
    errors.push(cornerError(r, fit.matrix));
  }
  errors.sort((a, b) => a - b);
  const mean = errors.reduce((a, b) => a + b, 0) / errors.length;
  const p95 = errors[Math.floor(errors.length * 0.95)];
  assert.ok(mean < 3.0, 'mean corner error ' + mean.toFixed(2) + ' cm');
  assert.ok(p95 < 6.0, '95th percentile corner error ' + p95.toFixed(2) + ' cm');
});

test('reach preset extrapolation: an affine fit is clearly worse at the corners of the wall', () => {
  const rnd = random(23);
  let sim = 0, aff = 0;
  const trials = 300;
  for (let trial = 0; trial < trials; trial++) {
    const r = rig({ yaw: (rnd() - 0.5) * 6, mirror: trial % 2 === 1 });
    const pts = capture(r, REACH, 0.02, rnd);
    sim += cornerError(r, calib.fitSimilarity(pts, trial % 2 === 1).matrix);
    aff += cornerError(r, calib.fitAffine(pts).matrix);
  }
  sim /= trials; aff /= trials;
  assert.ok(sim < 3.5, 'similarity ' + sim.toFixed(2) + ' cm');
  // On the 2 m wall the two rows are a metre apart and the corners 0.6 m beyond them: the
  // affine fit loses by half, not by the factor of two it lost by on a 4 m wall.
  assert.ok(aff > 1.4 * sim, 'affine ' + aff.toFixed(2) + ' cm against similarity ' + sim.toFixed(2) + ' cm');
  // With rows only half a metre apart (a short reach) it is far worse.
  const LOW = calib.targets('reach', { reachHeight: 1.2 });
  let simLow = 0, affLow = 0;
  for (let trial = 0; trial < trials; trial++) {
    const r = rig({ yaw: (rnd() - 0.5) * 6 });
    const pts = capture(r, LOW, 0.02, rnd);
    simLow += cornerError(r, calib.fitSimilarity(pts, false).matrix);
    affLow += cornerError(r, calib.fitAffine(pts).matrix);
  }
  assert.ok(affLow > 2 * simLow, 'short reach: affine ' + (affLow / trials).toFixed(2) + ' cm against similarity ' + (simLow / trials).toFixed(2) + ' cm');
});

test('a 2 degree plane tilt changes nothing that matters: similarity, sub-centimetre', () => {
  const r = rig({ yaw: 2, tilt: 2 });
  const fit = calib.solve(capture(r, FULL, 0), {});
  assert.equal(fit.model, 'similarity');
  assert.ok(cornerError(r, fit.matrix) < 0.5, 'corner error ' + cornerError(r, fit.matrix));
  assert.equal(fit.level, 'green');
});

test('affine case: a strong tilt or a stretched picture, seen with targets all over the wall', () => {
  const rnd = random(5);
  // 18 degrees of tilt stretches heights by 5%; so does a display with non-square pixels.
  for (const r of [rig({ yaw: 1.5, tilt: 18 }), rig({ yaw: -2, mirror: true, stretchV: 1.05 })]) {
    const pts = capture(r, FULL, 0.005, rnd);
    const fit = calib.solve(pts, {});
    assert.equal(fit.model, 'affine', fit.reason);
    assert.ok(cornerError(r, fit.matrix) < 2.5, 'affine corner error ' + cornerError(r, fit.matrix).toFixed(2));
    const sim = calib.solve(pts, { allowAffine: false });
    assert.equal(sim.model, 'similarity');
    assert.ok(cornerError(r, sim.matrix) > 2 * cornerError(r, fit.matrix));
    assert.ok(Math.abs(fit.stretch.value - 1) > 0.03);
    assert.ok(fit.checks.some((c) => c.id === 'model' && c.level === 'amber'));
    assert.ok(fit.compare.affine.looRmsCm < fit.compare.similarity.looRmsCm);
  }
});

test('model selection: affine is never chosen without cause or without span', () => {
  const rnd = random(77);
  let chosen = 0;
  for (let trial = 0; trial < 200; trial++) {
    const r = rig({ yaw: (rnd() - 0.5) * 8 });
    for (const preset of [REACH, FULL]) if (calib.solve(capture(r, preset, 0.02, rnd), {}).model === 'affine') chosen++;
  }
  assert.ok(chosen <= 4, 'affine chosen ' + chosen + ' times in 400 clean runs');

  // Stretched picture but targets on a narrow band only (a short reach: rows 0.5 m apart on
  // the 2 m wall): stay with the similarity and warn.
  const stretched = rig({ stretchV: 1.05 });
  const fit = calib.solve(capture(stretched, calib.targets('reach', { reachHeight: 1.2 }), 0.003, rnd), {});
  assert.equal(fit.model, 'similarity');
  assert.match(fit.reason, /span/);
  assert.ok(fit.stretch.warn, JSON.stringify(fit.stretch));
  assert.ok(fit.checks.some((c) => c.id === 'stretch'));

  // The default reach rows span half the height of this wall, which is enough to see it.
  assert.equal(calib.solve(capture(stretched, REACH, 0.003, rnd), {}).model, 'affine');

  // A hand is seen at a different place on each row: never fit that as stretch.
  const hand = calib.solve(capture(rig({ stretchV: 1.05 }), FULL, 0.003, rnd), { probe: 'hand' });
  assert.equal(hand.model, 'similarity');
  // Fewer than 6 points: no affine either.
  assert.equal(calib.solve(capture(rig({ stretchV: 1.05 }), FULL.slice(0, 5), 0.003, rnd), {}).model, 'similarity');
});

test('outliers: one target 20 cm off is named, clean sets are left alone', () => {
  const rnd = random(31);
  let named = 0, wrong = 0, falseFlags = 0;
  const trials = 200;
  for (let trial = 0; trial < trials; trial++) {
    const r = rig({ yaw: (rnd() - 0.5) * 6, mirror: trial % 3 === 0 });
    const clean = capture(r, REACH, 0.02, rnd);
    if (calib.solve(clean, {}).outliers.length) falseFlags++;
    const bad = trial % 8;
    const angle = rnd() * 2 * Math.PI;
    const pts = clean.map((p, i) => i === bad ? Object.assign({}, p, { x: p.x + 0.2 * Math.cos(angle), y: p.y + 0.2 * Math.sin(angle) }) : p);
    const fit = calib.solve(pts, {});
    if (fit.outliers.length === 1 && fit.outliers[0] === bad) named++;
    else if (fit.outliers.length) wrong++;
    if (fit.outliers.length) {
      assert.equal(fit.level, 'red');
      assert.equal(fit.points.filter((p) => p.flagged).length, 1);
    }
  }
  assert.ok(named >= 0.93 * trials, 'named ' + named + ' of ' + trials);
  assert.ok(wrong <= 0.03 * trials, 'wrong point blamed ' + wrong + ' times');
  assert.ok(falseFlags <= 0.02 * trials, 'clean sets flagged ' + falseFlags + ' times');
});

test('four points: a bad one cannot be named, but the set is reported as inconsistent', () => {
  const rnd = random(3);
  const r = rig({ yaw: 1 });
  const pts = capture(r, REACH.slice(0, 4), 0.01, rnd);
  pts[2].y += 0.3;
  const fit = calib.solve(pts, {});
  assert.deepEqual(fit.outliers, []);
  assert.equal(fit.inconsistent, true);
  assert.equal(fit.level, 'red');
});

test('review checks: width against the setting, sensor position, residuals in centimetres', () => {
  const r = rig({ yaw: 1 });
  const pts = capture(r, REACH, 0, null);
  // The real wall is 4.8 m wide but the setting says 5: amber, with advice.
  const narrow = pts.map((p) => ({ id: p.id, u: p.u, v: p.v, x: p.x * 0.96, y: p.y * 0.96 }));
  const fit = calib.solve(narrow, { wallWidth: 5 });
  assert.ok(Math.abs(fit.widthM - 4.8) < 0.01);
  assert.equal(fit.checks.find((c) => c.id === 'width').level, 'amber');
  assert.equal(calib.solve(narrow, { wallWidth: 4.8 }).checks.find((c) => c.id === 'width').level, 'green');
  assert.equal(calib.solve(pts.map((p) => ({ id: p.id, u: p.u, v: p.v, x: p.x * 0.9, y: p.y * 0.9 })), {}).checks.find((c) => c.id === 'width').level, 'red');

  // A residual of 3 cm on one point is reported as 3 cm.
  const one = pts.map((p) => Object.assign({}, p));
  const base = calib.solve(one, {});
  assert.equal(base.points.length, 8);
  for (const p of base.points) assert.ok(p.residualCm < 0.01 && p.looCm < 0.01);
  one[4].y += 0.03;
  const moved = calib.solve(one, {});
  assert.ok(moved.points[4].residualCm > 1.5 && moved.points[4].residualCm < 3.0, String(moved.points[4].residualCm));
  assert.ok(moved.points[4].looCm > moved.points[4].residualCm);
  assert.ok(moved.rmsCm > 0.5 && moved.rmsCm < 1.5);
  assert.ok(moved.worstCm > 0);
});

// The owner's Python tools calibrate a small touch screen with a 3x3 grid and a homography.
// Their calibration file sits next to the reference recording. The nine sensor points in it
// are real measurements: an affine fit of them must land close to that homography.
const TOOLS = process.env.PAVO_TOOLS_DIR || path.resolve(__dirname, '..', '..', 'pavo-lidar');
const REAL = path.join(TOOLS, 'recordings', 'fight1.pavo.calibration.json');

test('real calibration data: an affine fit of the nine measured points agrees with the reference homography', { skip: !fs.existsSync(REAL) && 'reference calibration not found' }, () => {
  const data = JSON.parse(fs.readFileSync(REAL, 'utf8'));
  const h = data.homography;
  const project = (x, y) => { const w = h[6] * x + h[7] * y + h[8]; return { u: (h[0] * x + h[1] * y + h[2]) / w, v: (h[3] * x + h[4] * y + h[5]) / w }; };
  // touch.py: TARGETS is the 3x3 grid row by row; the points are stored in the order the
  // targets were shown (ORDER: corners, edge centres, centre).
  const grid = [0.08, 0.5, 0.92];
  const TARGETS = [];
  for (const v of grid) for (const u of grid) TARGETS.push([u, v]);
  const ORDER = [0, 2, 8, 6, 1, 5, 7, 3, 4].map((k) => TARGETS[k]);
  const pts = data.sensor_points.map(([x, y], i) => ({ id: i, x, y, u: ORDER[i][0] * 2000, v: ORDER[i][1] * 800 }));
  // That this pairing is right: the stored homography puts every point on its target.
  for (const p of pts) {
    const q = project(p.x, p.y);
    assert.ok(Math.hypot(q.u - p.u / 2000, q.v - p.v / 800) < 0.035, 'homography misses target ' + p.id);
  }

  const aff = calib.fitAffine(pts);
  // Compare the two maps at the nine points and on a grid across the screen, as a fraction
  // of the screen (0..1) like the Python tools count.
  let atPoints = 0, overScreen = 0;
  for (const p of pts) {
    const a = calib.apply(aff.matrix, p.x, p.y), b = project(p.x, p.y);
    atPoints = Math.max(atPoints, Math.hypot(a.u / 2000 - b.u, a.v / 800 - b.v));
  }
  const inv = calib.invert(aff.matrix);
  for (let gu = 0; gu <= 10; gu++) {
    for (let gv = 0; gv <= 10; gv++) {
      const s = calib.apply(inv, gu * 200, gv * 80);
      const b = project(s.u, s.v);
      overScreen = Math.max(overScreen, Math.hypot(gu / 10 - b.u, gv / 10 - b.v));
    }
  }
  assert.ok(atPoints < 0.02, 'largest difference at the nine points: ' + atPoints.toFixed(4));
  assert.ok(overScreen < 0.03, 'largest difference over the screen: ' + overScreen.toFixed(4));
  // The affine residuals are of the size the homography leaves (its own are up to 0.03).
  const worst = Math.max(...pts.map((p) => { const a = calib.apply(aff.matrix, p.x, p.y); return Math.hypot((a.u - p.u) / 2000, (a.v - p.v) / 800); }));
  assert.ok(worst < 0.035, 'largest affine residual: ' + worst.toFixed(4));

  // The full solver on the same points. That screen is 0.62 m x 0.33 m, not the 5:2 shape of
  // the wall, so stretched onto 2000 x 800 it is 26% off square: the solver must say so and
  // must not accept such an affine map as a model of a real wall.
  const fit = calib.solve(pts, { wallWidth: 0.62 });
  assert.equal(fit.ok, true);
  assert.equal(fit.model, 'similarity');
  assert.match(fit.reason, /stretch over 10%/);
  assert.ok(fit.stretch.warn && Math.abs(fit.stretch.value - 0.744) < 0.01, JSON.stringify(fit.stretch));
  assert.ok(fit.compare.affine.looRmsCm < fit.compare.similarity.looRmsCm);
});
