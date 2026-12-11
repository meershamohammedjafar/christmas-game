'use strict';
// Tests for lidar/detect.js: background, single-scan ball detection, merging into hits.
// The scans come from a small flat world built here (the real simulator is a separate tool).
const test = require('node:test');
const assert = require('node:assert/strict');

const calib = require('../lidar/calib.js');
const { Background, Detector, HitMerger, resolve } = require('../lidar/detect.js');

const DEG = Math.PI / 180;
const FOV_MIN = 4500, FOV_MAX = 31500;
const PERIOD = 0.032;

function random(seed) {
  let a = seed >>> 0;
  const next = () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; };
  next.gauss = () => Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next());
  return next;
}

// A flat world in the scan plane. Wall coordinates: X across from the left edge, Y down from
// the top edge, metres; the wall is 10 x 4. A floor line runs just under the wall, a post
// stands beside each edge, and one piece of far mall wall is in view; the rest is open.
function makeWorld(options) {
  const o = Object.assign({ sensorX: 5, sensorY: -0.25, yaw: 0, mirror: false, step: 48, phase: 72, noise: 0.003, seed: 1 }, options);
  const rnd = random(o.seed);
  const w = { o, segments: [], circles: [], seq: 0 };
  w.segments.push([-4, 4.05, 14, 4.05], [-0.4, 1.0, -0.4, 4.05], [10.4, 1.0, 10.4, 4.05], [-9, -1, -9, 1.0]);
  const c = Math.cos(o.yaw * DEG), s = Math.sin(o.yaw * DEG), m = o.mirror ? -1 : 1;
  w.toWall = (x, y) => ({ X: (c * x + s * y) * m + o.sensorX, Y: -s * x + c * y + o.sensorY });
  // Range along a sensor azimuth (0.01 deg); 0 = nothing there.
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
  // Every beam direction of one revolution ending at time t: [{ az, dist, time }], dist 0 = no return.
  // shift turns the whole sensor by that many hundredths of a degree (a shaken mount);
  // phase moves the beam grid (a sensor that came back with different azimuth values).
  w.beams = (t, extra) => {
    const e = extra || {};
    const phase = e.phase === undefined ? o.phase : e.phase;
    const list = [];
    for (let az = phase + Math.ceil((FOV_MIN - phase) / o.step) * o.step; az <= FOV_MAX; az += o.step) {
      let d = w.cast(az + (e.shift || 0));
      if (d > 0) d = Math.round((d + rnd.gauss() * o.noise) / 0.002) * 0.002;
      list.push({ az, dist: d, time: t - PERIOD * (1 - (az - FOV_MIN) / 36000) });
    }
    return list;
  };
  // The same as a scan object, the way the Assembler hands one over.
  w.scan = (t, extra) => {
    const all = w.beams(t, extra), pts = all.filter((p) => p.dist > 0), n = pts.length;
    const scan = {
      seq: w.seq++, stamp: t, n, beams: all.length, complete: true, step: o.step,
      az: Uint16Array.from(pts, (p) => p.az), dist: Float64Array.from(pts, (p) => p.dist),
      intensity: new Uint8Array(n).fill(12), time: Float64Array.from(pts, (p) => p.time),
      x: new Float64Array(n), y: new Float64Array(n),
    };
    for (let i = 0; i < n; i++) { const a = (scan.az[i] / 100 - 180) * DEG; scan.x[i] = scan.dist[i] * Math.sin(a); scan.y[i] = scan.dist[i] * Math.cos(a); }
    return scan;
  };
  // The true calibration: sensor metres -> stage pixels at 200 px per metre.
  w.transform = () => {
    const a = w.toWall(0, 0), bx = w.toWall(1, 0), by = w.toWall(0, 1);
    const matrix = [(bx.X - a.X) * 200, (by.X - a.X) * 200, a.X * 200, (bx.Y - a.Y) * 200, (by.Y - a.Y) * 200, a.Y * 200];
    const d = calib.describe(matrix);
    return { matrix, scaleU: d.scaleU, scaleV: d.scaleV };
  };
  w.background = (extra) => {
    const scans = [];
    for (let i = 0; i < 94; i++) scans.push(w.scan(i * PERIOD, extra));
    return Background.fromScans(scans);
  };
  w.detector = (settings, id) => new Detector({ id: id || 'a', background: w.background(), transform: w.transform(), settings });
  return w;
}

const ball = (x, y, d) => ({ x, y, r: (d || 0.15) / 2 });

test('settings: derived values follow the ball and the plane offset', () => {
  const s = resolve({});
  assert.equal(s.ballDiameter, 0.15);
  // The venue wall hangs 0.4 m above the floor: no ignore strip unless one is asked for.
  assert.equal(s.bottomStrip, 0);
  assert.ok(Math.abs(resolve({ bottomStrip: null }).bottomStrip - 0.20) < 1e-9);
  assert.ok(Math.abs(s.mergeGate - 0.40) < 1e-9);
  assert.ok(Math.abs(resolve({ planeOffset: 0.05 }).mergeGate - 0.30) < 1e-9);
  assert.ok(Math.abs(resolve({ ballDiameter: 0.2, bottomStrip: null }).bottomStrip - 0.25) < 1e-9);
  assert.equal(resolve({ bottomStrip: 0, mergeGate: 0.5 }).bottomStrip, 0);
  assert.equal(resolve({ bottomStrip: 0, mergeGate: 0.5 }).mergeGate, 0.5);
  // A ball must measure a quarter of its diameter across the beams, unless told otherwise.
  assert.ok(Math.abs(s.minWidth - 0.0375) < 1e-9);
  assert.ok(Math.abs(resolve({ ballDiameter: 0.10 }).minWidth - 0.025) < 1e-9);
  assert.equal(resolve({ minWidth: 0.06 }).minWidth, 0.06);
  assert.equal(s.mergeWindow, 0.15);
});

test('background: learns the empty scene and keeps it quiet', () => {
  const w = makeWorld({ yaw: 2 });
  const bg = w.background();
  const sum = bg.summary();
  assert.equal(sum.ready, true);
  assert.equal(sum.scans, 94);
  assert.equal(sum.directions, 562);
  assert.ok(sum.returning > 300 && sum.silent > 100, JSON.stringify(sum));   // floor and posts; the rest is open mall
  assert.equal(sum.noisy, 0);
  const det = new Detector({ background: bg, transform: w.transform() });
  let fg = 0;
  for (let i = 0; i < 600; i++) {
    const r = det.process(w.scan(10 + i * PERIOD));
    fg += r.fgCount;
    assert.equal(r.candidates.length, 0);
    assert.equal(r.disturbed, false);
  }
  assert.equal(fg, 0, 'foreground points in 600 empty scans');
  // The quiet check reads this: how far steady directions strayed (3 mm noise: a centimetre or two).
  assert.ok(det.maxShort > 0.004 && det.maxShort < 0.03, String(det.maxShort));
  assert.ok(det.coverage().fraction > 0.97);
});

test('background: too few scans, incomplete scans and a changed resolution', () => {
  const w = makeWorld();
  const bg = new Background();
  bg.begin();
  for (let i = 0; i < 5; i++) bg.add(w.scan(i * PERIOD));
  assert.equal(bg.finish().ok, false);
  assert.equal(bg.ready, false);

  bg.begin();
  const partial = w.scan(1);
  partial.complete = false;
  assert.equal(bg.add(partial), false);                  // a scan with lost packets teaches nothing
  for (let i = 0; i < 20; i++) assert.equal(bg.add(w.scan(2 + i * PERIOD)), true);
  // The sensor is switched to a finer resolution mid-capture: the capture starts over.
  const fine = makeWorld({ step: 24 });
  for (let i = 0; i < 30; i++) bg.add(fine.scan(3 + i * PERIOD));
  const sum = bg.finish();
  assert.equal(sum.ok, true);
  assert.equal(sum.scans, 30);
  assert.equal(bg.step, 24);
  assert.equal(sum.directions, 1125);
});

test('background: one stray reading during capture does not become a reference', () => {
  const w = makeWorld();
  const bg = new Background();
  bg.begin();
  // Two things cross the plane for one scan each: one in front of the floor, one high on
  // the wall where nothing lies behind it (so its reading is the only one in that direction).
  for (let i = 0; i < 94; i++) {
    if (i === 40) w.circles = [ball(5, 2)];
    if (i === 60) w.circles = [ball(1, 0.3)];
    bg.add(w.scan(i * PERIOD));
    w.circles = [];
  }
  bg.finish();
  const det = new Detector({ background: bg, transform: w.transform() });
  w.circles = [ball(5, 2)];
  assert.equal(det.process(w.scan(10)).candidates.length, 1);
  // A ball flying in further out on the same line of sight as the second one is still seen.
  w.circles = [ball(0.4, 0.38)];
  const far = det.process(w.scan(11)).candidates;
  assert.equal(far.length, 1);
  assert.equal(far[0].kind, 'ball');
});

test('background: survives a shifted azimuth grid', () => {
  const w = makeWorld({ yaw: -1.5 });
  const det = w.detector();
  // After a power cycle the beams sit somewhere else between the old directions.
  for (const phase of [72 + 24, 72 + 10, 72 - 17, 3]) {
    let fg = 0;
    for (let i = 0; i < 100; i++) {
      const r = det.process(w.scan(20 + i * PERIOD, { phase }));
      fg += r.fgCount;
      assert.equal(r.disturbed, false);
    }
    assert.equal(fg, 0, 'foreground with the grid moved to phase ' + phase);
    w.circles = [ball(2.5, 3.0)];
    const r = det.process(w.scan(30, { phase }));
    w.circles = [];
    assert.equal(r.candidates.length, 1);
    assert.equal(r.candidates[0].kind, 'ball');
    assert.ok(Math.hypot(r.candidates[0].X - 2.5, r.candidates[0].Y - 3.0) < 0.05);
  }
});

test('background: saved and loaded, it makes the same decisions', () => {
  const w = makeWorld({ yaw: 1 });
  const bg = w.background();
  const copy = Background.fromJSON(JSON.parse(JSON.stringify(bg.toJSON())));
  assert.equal(copy.ready, true);
  const a = new Detector({ background: bg, transform: w.transform() });
  const b = new Detector({ background: copy, transform: w.transform() });
  w.circles = [ball(1, 3.5), ball(7, 0.8), ball(9.8, 3.7)];
  for (let i = 0; i < 20; i++) {
    const scan = w.scan(5 + i * PERIOD);
    const ra = a.process(scan), rb = b.process(scan);
    assert.deepEqual(Array.from(ra.fg), Array.from(rb.fg));
    assert.equal(ra.candidates.length, 3);
    assert.equal(rb.candidates.length, 3);
  }
  assert.equal(Background.fromJSON(null), null);
  assert.equal(Background.fromJSON({ v: 2 }), null);
  // A return rate just over 0.9 is steady, and stays steady after a save (whole per cent
  // made it 0.9, unsteady, and changed the margins on every restart).
  const base = Array.from(bg.weak);
  let j = -1;
  for (let k = 0; k < bg.p5.length && j < 0; k++) {
    if (!(bg.p5[k] > 0) || bg.rate[k] < 0.95) continue;
    const keep = bg.rate[k];
    bg.rate[k] = 0.89; bg._raster();
    if (Array.from(bg.weak).some((v, i) => v !== base[i])) j = k;
    bg.rate[k] = keep; bg._raster();
  }
  assert.ok(j >= 0, 'a direction whose rate decides a weak cell');
  bg.rate[j] = 0.903; bg._raster();
  assert.deepEqual(Array.from(bg.weak), base);
  const again = Background.fromJSON(JSON.parse(JSON.stringify(bg.toJSON())));
  assert.deepEqual(Array.from(again.weak), base);
  assert.deepEqual(Array.from(again.extra), Array.from(bg.extra));
  // Files from before, with whole per cent, still load.
  const old = bg.toJSON(); old.rate = old.rate.map(Math.round);
  assert.equal(Background.fromJSON(old).ready, true);
});

test('background: a beam that straddles an edge is not foreground', () => {
  const w = makeWorld();
  // A bracket 30 cm wide hangs in front of the wall, half a metre from the sensor. Beams at
  // its ends read the bracket, the floor 4 m behind it, or anything in between when the
  // footprint covers both.
  w.segments.push([3.0, 0.3, 3.3, 0.3]);
  const det = w.detector();
  const scan = w.scan(5);
  let changed = 0;
  for (let i = 1; i < scan.n - 1; i++) {
    const jump = Math.abs(scan.dist[i + 1] - scan.dist[i]);
    if (jump > 0.5 && scan.az[i + 1] - scan.az[i] === scan.step) {      // neighbouring beams, a range step between them
      const near = Math.min(scan.dist[i], scan.dist[i + 1]), far = Math.max(scan.dist[i], scan.dist[i + 1]);
      scan.dist[i] = near + 0.3 * (far - near);
      scan.dist[i + 1] = near + 0.7 * (far - near);
      changed++;
      i++;
    }
  }
  assert.ok(changed >= 2, 'edges found in the scene: ' + changed);
  const r = det.process(scan);
  assert.equal(r.fgCount, 0);
  assert.equal(r.candidates.length, 0);
});

// A dark surface at the limit of the sensor's range (the black canopy over the venue's wall)
// returns in some scans and not in others. Drop that share of the returns from a stretch of
// azimuths.
function thin(scan, az0, az1, keep, rnd) {
  const idx = [];
  for (let i = 0; i < scan.n; i++) if (scan.az[i] < az0 || scan.az[i] > az1 || rnd() < keep) idx.push(i);
  const pickFrom = (arr) => arr.constructor.from(idx, (i) => arr[i]);
  return Object.assign({}, scan, { n: idx.length, az: pickFrom(scan.az), dist: pickFrom(scan.dist), intensity: pickFrom(scan.intensity),
    time: pickFrom(scan.time), x: pickFrom(scan.x), y: pickFrom(scan.y) });
}

test('background: a surface that returns only now and then is "weak", not an edge, and a ball in front of it is seen', () => {
  const w = makeWorld();
  const rnd = random(8);
  // The floor line between X = 2 and X = 4 returns in 6 scans of 10.
  const azOf = (X) => Math.round((Math.atan2(X - 5, 4.3) / DEG + 180) * 100);
  const lo = azOf(2), hi = azOf(4);
  const scans = [];
  for (let i = 0; i < 94; i++) scans.push(thin(w.scan(i * PERIOD), lo, hi, 0.6, rnd));
  const bg = Background.fromScans(scans);
  let weak = 0, edge = 0;
  for (let az = lo + 100; az <= hi - 100; az += 10) { weak += bg.weak[bg.cell(az)]; edge += bg.edge[bg.cell(az)]; }
  assert.ok(weak > 0.9 * (hi - lo - 200) / 10, 'weak cells: ' + weak);
  assert.equal(edge, 0, 'no range step, so no edge');
  assert.ok(bg.summary().weakFraction > 0.05);
  const det = new Detector({ background: bg, transform: w.transform() });
  // The empty scene stays quiet whether those directions return or not.
  let t = 10, fg = 0;
  for (let i = 0; i < 300; i++) fg += det.process(thin(w.scan(t += PERIOD), lo, hi, 0.6, rnd)).fgCount;
  assert.equal(fg, 0);
  // A ball whose surface is 17 cm in front of that floor: seen, where the 20 cm edge margin
  // would have hidden it.
  w.circles = [ball(3, 3.95)];
  const r = det.process(thin(w.scan(t += 1), lo, hi, 0.6, rnd));
  assert.equal(r.candidates.length, 1);
  assert.equal(r.candidates[0].kind, 'ball');
  assert.ok(Math.hypot(r.candidates[0].X - 3, r.candidates[0].Y - 3.95) < 0.05);
  // The same ball in front of a real edge (a bracket's end) still needs the large margin:
  // see the test above. And weak directions are not used to judge a shake.
  assert.ok(det.anchors > 0);
  for (let az = lo + 100; az <= hi - 100; az += 10) assert.equal(det.anchor[bg.cell(az)], 0);
});

test('size rules: a ball caught with only a cap in the plane still counts, a speck does not', () => {
  const w = makeWorld();
  const det = w.detector();
  const small = w.detector({ ballDiameter: 0.07 });
  // At 1.25 m beams are 1 cm apart. A 15 cm ball that has just reached the plane shows a
  // slice 5 cm across: more than a quarter of the ball.
  w.circles = [ball(5, 1, 0.05)];
  let c = det.process(w.scan(10)).candidates[0];
  assert.equal(c.kind, 'ball');
  assert.ok(c.core >= 4 && c.core <= 6 && c.width >= 0.0375, 'beams ' + c.core + ', width ' + c.width);
  // Something 2.5 cm across is hit by two beams there, but it is not a quarter of a ball.
  w.circles = [ball(5, 1, 0.025)];
  c = det.process(w.scan(11)).candidates[0];
  assert.equal(c.kind, 'small');
  assert.ok(c.core >= 2 && c.width < 0.0375);
  // Told that 7 cm balls are in play, the same thing is wide enough.
  assert.equal(small.process(w.scan(12)).candidates[0].kind, 'ball');
  // Far away two beams are a ball: at 6 m they are 5 cm apart.
  w.circles = [ball(0.6, 3.6, 0.10)];
  c = det.process(w.scan(13)).candidates[0];
  assert.equal(c.kind, 'ball');
  assert.ok(c.core >= 2 && c.core <= 3);
});

test('one scan is enough: a ball anywhere on the wall, near and far', () => {
  const w = makeWorld({ yaw: 3, mirror: true, sensorX: 5.3 });
  const det = w.detector();
  const spots = [[5.3, 0.9], [5, 2], [2, 0.3], [8, 3], [0.4, 3.6], [9.6, 3.6], [0.2, 0.2], [9.8, 0.3], [5, 3.7], [0.1, 3.75], [9.9, 3.75]];
  let t = 10;
  for (const [X, Y] of spots) {
    w.circles = [ball(X, Y)];
    const r = det.process(w.scan(t += 1));
    assert.equal(r.candidates.length, 1, 'ball at ' + X + ', ' + Y);
    const c = r.candidates[0];
    assert.equal(c.kind, 'ball');
    assert.ok(Math.hypot(c.X - X, c.Y - Y) < 0.05, 'position at ' + X + ', ' + Y + ': ' + c.X.toFixed(3) + ', ' + c.Y.toFixed(3));
    assert.ok(Math.abs(c.u - X * 200) < 10 && Math.abs(c.v - Y * 200) < 10);
    assert.ok(c.width > 0.08 && c.width < 0.22, 'width ' + c.width);
    const range = Math.hypot(X - 5.3, Y + 0.25);
    // Near the sensor a ball covers many beams, in the bottom corners two or three.
    if (range < 1.5) assert.ok(c.core >= 8, 'beams at ' + range.toFixed(1) + ' m: ' + c.core);
    if (range > 6) assert.ok(c.core >= 2 && c.core <= 4, 'beams at ' + range.toFixed(1) + ' m: ' + c.core);
    assert.ok(c.t <= t && c.t > t - PERIOD, 'time of the ball\'s own points');
    // and the scan after it is clean again
    w.circles = [];
    assert.equal(det.process(w.scan(t + PERIOD)).candidates.length, 0);
  }
});

test('one scan is enough at finer resolution too (0.24 degree)', () => {
  const w = makeWorld({ step: 24, phase: 36 });
  const det = w.detector();
  w.circles = [ball(9.6, 3.6, 0.10)];
  const c = det.process(w.scan(10)).candidates[0];
  assert.equal(c.kind, 'ball');
  assert.ok(c.core >= 3);
  assert.ok(Math.hypot(c.X - 9.6, c.Y - 3.6) < 0.05);
});

test('size rules: debris is too small, an arm too wide, one far beam is only "weak"', () => {
  const w = makeWorld();
  const det = w.detector();
  // A 2.5 cm thing at 1.3 m covers 2 beams where a ball would cover 13.
  w.circles = [ball(5, 1, 0.025)];
  let r = det.process(w.scan(10));
  assert.equal(r.candidates.length, 1);
  assert.equal(r.candidates[0].kind, 'small');
  // Half a metre of arm laid along the wall.
  w.circles = [];
  for (let k = 0; k <= 10; k++) w.circles.push(ball(3 + k * 0.05, 2.0 + k * 0.004, 0.08));
  r = det.process(w.scan(11));
  assert.equal(r.candidates.length, 1);
  assert.equal(r.candidates[0].kind, 'wide');
  // A 4 cm ball in the bottom corner is hit by a single beam (pick a spot a beam passes).
  let weak = null;
  for (let k = 0; k < 12 && !weak; k++) {
    w.circles = [ball(0.5 + k * 0.01, 3.5, 0.04)];
    r = det.process(w.scan(12 + k));
    if (r.candidates.length === 1 && r.candidates[0].n === 1) weak = r.candidates[0];
  }
  assert.ok(weak, 'a single-beam sighting');
  assert.equal(weak.kind, 'weak');
  // The same single beam near the sensor, or with single beams switched off, is never a ball.
  const strict = w.detector({ singlePoint: 'off' });
  w.circles = [ball(weak.X, weak.Y, 0.04)];
  for (let k = 0; k < 5; k++) for (const c of strict.process(w.scan(30 + k)).candidates) assert.notEqual(c.kind, 'ball');
});

test('the wall rectangle: nothing outside it is ever a candidate', () => {
  const w = makeWorld({ yaw: -2 });
  const det = w.detector();
  const merger = new HitMerger();
  let t = 10, hits = 0;
  // People pass through the plane beside the wall, stand under it, reach over it.
  const outside = [[-0.2, 2], [-1.5, 3], [10.2, 1], [11.5, 3.5], [5, -0.12], [-0.3, 0.5], [10.25, 3.9], [-2, 3.9], [12, 0.5]];
  for (const [X, Y] of outside) {
    for (const d of [0.15, 0.4]) {
      w.circles = [ball(X, Y, d)];
      const r = det.process(w.scan(t += 0.5));
      assert.equal(r.candidates.length, 0, 'candidate outside the wall at ' + X + ', ' + Y);
      for (const c of r.clusters) assert.equal(c.kind, 'outside');
      hits += merger.update(r.candidates, t).filter((e) => e.type === 'hit').length;
    }
  }
  assert.equal(hits, 0);
  // A walker crossing the extended plane past the left edge, for two seconds.
  for (let i = 0; i < 60; i++) {
    w.circles = [ball(-0.25 - i * 0.02, 3.6, 0.35), ball(-0.5 - i * 0.02, 3.7, 0.12)];
    const r = det.process(w.scan(t += PERIOD));
    assert.equal(r.candidates.length, 0);
  }
  // Just inside the edge it counts; the edge margin is 3 cm.
  w.circles = [ball(0.02, 2)];
  assert.equal(det.process(w.scan(t += 1)).candidates.length, 1);
  w.circles = [ball(-0.02, 2)];
  assert.equal(det.process(w.scan(t += 1)).candidates.length, 1);
  w.circles = [ball(-0.08, 2)];
  assert.equal(det.process(w.scan(t += 1)).candidates.length, 0);
  // A side next to a walkway can be pulled in instead.
  const tight = w.detector({ edgeLeft: -0.05 });
  w.circles = [ball(0.02, 2)];
  assert.equal(tight.process(w.scan(t += 1)).candidates.length, 0);
});

test('bottom strip: a ball on the floor line is seen but never fires', () => {
  // A wall that reaches the floor (bottomStrip: null = ball + 5 cm).
  const w = makeWorld();
  const det = w.detector({ bottomStrip: null });
  const merger = new HitMerger();
  let hits = 0, t = 10;
  // A ball rolling along the bottom edge, then bouncing up out of the strip.
  for (let i = 0; i < 40; i++) {
    w.circles = [ball(3 + i * 0.03, i < 25 ? 3.92 : 3.92 - (i - 25) * 0.03)];
    const r = det.process(w.scan(t += PERIOD));
    assert.equal(r.candidates.length, 1);
    if (i < 25) assert.equal(r.candidates[0].kind, 'strip');
    hits += merger.update(r.candidates, t).filter((e) => e.type === 'hit').length;
  }
  assert.equal(hits, 0, 'a track born in the strip never fires, even when it rises out of it');
  // With the strip switched off the same ball fires.
  const open = w.detector({ bottomStrip: 0 });
  w.circles = [ball(6, 3.92)];
  const c = open.process(w.scan(t += 1)).candidates[0];
  assert.equal(c.kind, 'ball');
});

// Candidates for the merger without a detector: position and time are all it looks at.
function sighting(X, Y, t, more) {
  return Object.assign({ sensor: 'a', t, X, Y, u: X * 200, v: Y * 200, W: 10, H: 4, kind: 'ball', n: 3, core: 3, width: 0.15, span: 0.1, range: 3, az0: 17000, az1: 17100, intensity: 12 }, more);
}
const hitsOf = (events) => events.filter((e) => e.type === 'hit');

test('merger: a ball seen in one, two or three scans is one hit, fired on first sight', () => {
  for (const scans of [1, 2, 3]) {
    const m = new HitMerger();
    let hits = [];
    for (let i = 0; i < scans; i++) {
      const events = m.update([sighting(4 + i * 0.05, 2 - i * 0.04, 10 + i * PERIOD)], 10 + i * PERIOD);
      if (i === 0) assert.equal(hitsOf(events).length, 1, 'fires on the first scan');
      hits = hits.concat(hitsOf(events));
    }
    for (let i = scans; i < 40; i++) hits = hits.concat(hitsOf(m.tick(10 + i * PERIOD)));
    assert.equal(hits.length, 1);
    assert.ok(Math.abs(hits[0].x - 0.4) < 1e-9 && Math.abs(hits[0].y - 0.5) < 1e-9);
    assert.equal(hits[0].t, 10);
    assert.equal(m.tracks.length, 0);
    assert.equal(m.counters.obstructions, 0);
  }
});

test('merger: the way in and the way out of one ball merge, following the track', () => {
  const m = new HitMerger();
  // Seen entering, then 100 ms later leaving 30 cm away, then 60 ms later 30 cm further:
  // each step is inside the gate from the LATEST position, the total is not.
  const steps = [[4, 2, 10], [4.3, 2.05, 10.1], [4.6, 2.1, 10.16]];
  let hits = 0;
  for (const [X, Y, t] of steps) hits += hitsOf(m.update([sighting(X, Y, t)], t)).length;
  assert.equal(hits, 1);
  assert.equal(m.counters.merged, 2);
});

test('merger: two balls apart are two hits; the same spot again after the window too', () => {
  const m = new HitMerger();
  let events = m.update([sighting(2, 1, 10), sighting(2.6, 1, 10.001)], 10.03);
  assert.equal(hitsOf(events).length, 2);
  // A second ball on the first one's spot, 0.4 s later.
  events = m.update([sighting(2, 1, 10.4)], 10.4);
  assert.equal(hitsOf(events).length, 1);
  // ...but 0.1 s later it would have been the same ball.
  events = m.update([sighting(2, 1, 10.5)], 10.5);
  assert.equal(hitsOf(events).length, 0);
});

test('merger: the merge window is 0.15 s: a second ball at the same spot after that is a second hit', () => {
  const m = new HitMerger();
  assert.equal(hitsOf(m.update([sighting(4, 2, 10)], 10)).length, 1);
  // Three scans later (the same ball still in the plane, or seen again on its way out): merged.
  assert.equal(hitsOf(m.update([sighting(4.05, 2.02, 10.1)], 10.1)).length, 0);
  // 0.2 s after that sighting, 10 cm away: another ball.
  assert.equal(hitsOf(m.update([sighting(4.1, 2.0, 10.3)], 10.3)).length, 1);
  assert.equal(m.counters.hits, 2);
  assert.equal(m.counters.merged, 1);
});

test('merger: two sensors seeing one ball give one hit', () => {
  const wa = makeWorld({ sensorX: 2.5 }), wb = makeWorld({ sensorX: 7.5, seed: 9, phase: 40 });
  const da = wa.detector(null, 'left'), db = wb.detector(null, 'right');
  const m = new HitMerger();
  let hits = [], t = 10;
  for (const [X, Y] of [[5, 2], [1, 3.5], [9, 1], [4, 0.4]]) {
    wa.circles = wb.circles = [ball(X, Y)];
    // The two sensors spin out of step: the second sees the ball 14 ms after the first.
    const ra = da.process(wa.scan(t)), rb = db.process(wb.scan(t + 0.014));
    assert.equal(ra.candidates.length, 1);
    assert.equal(rb.candidates.length, 1);
    assert.ok(Math.hypot(ra.candidates[0].X - rb.candidates[0].X, ra.candidates[0].Y - rb.candidates[0].Y) < 0.08, 'both place the ball at the same spot');
    const events = m.update(ra.candidates, t).concat(m.update(rb.candidates, t + 0.014));
    hits = hits.concat(hitsOf(events));
    wa.circles = wb.circles = [];
    for (let i = 1; i < 30; i++) {
      t += PERIOD;
      hits = hits.concat(hitsOf(m.update(da.process(wa.scan(t)).candidates, t)), hitsOf(m.update(db.process(wb.scan(t + 0.014)).candidates, t + 0.014)));
    }
  }
  assert.equal(hits.length, 4);
  assert.deepEqual(hits.map((h) => h.sensor), ['left', 'left', 'left', 'left']);
  // One sensor alone is enough: the other may have missed the ball between two sweeps.
  wa.circles = [];
  wb.circles = [ball(6, 2)];
  t += 1;
  const events = m.update(da.process(wa.scan(t)).candidates, t).concat(m.update(db.process(wb.scan(t)).candidates, t));
  assert.equal(hitsOf(events).length, 1);
  assert.equal(hitsOf(events)[0].sensor, 'right');
});

test('merger: something that stays fires once, becomes an obstruction, and is forgotten when gone', () => {
  const w = makeWorld();
  const det = w.detector();
  const m = new HitMerger();
  let t = 10, hits = 0;
  const kinds = [];
  const step = () => {
    const events = m.update(det.process(w.scan(t += PERIOD)).candidates, t);
    for (const e of events) { kinds.push(e.type); if (e.type === 'hit') hits++; }
    return events;
  };
  // A hand pressed on the wall for three seconds.
  w.circles = [ball(4, 2, 0.10)];
  for (let i = 0; i < 94; i++) step();
  assert.equal(hits, 1, 'one hit for the whole stay');
  assert.deepEqual(kinds, ['hit', 'obstruction']);
  const list = m.obstructions();
  assert.equal(list.length, 1);
  assert.ok(Math.abs(list[0].x - 0.4) < 0.01 && Math.abs(list[0].y - 0.5) < 0.02);
  assert.ok(list[0].ageS > 2.5);

  // A ball landing right beside the hand is masked; one a metre away is not.
  w.circles = [ball(4, 2, 0.10), ball(4.25, 2.1)];
  step();
  assert.equal(hits, 1);
  w.circles = [ball(4, 2, 0.10), ball(5.2, 2)];
  step();
  assert.equal(hits, 2);
  w.circles = [ball(4, 2, 0.10)];
  for (let i = 0; i < 10; i++) step();

  // The hand moves along the wall: the obstruction follows it and still does not fire.
  for (let i = 0; i < 30; i++) { w.circles = [ball(4 + i * 0.03, 2, 0.10)]; step(); }
  assert.equal(hits, 2);
  assert.equal(m.obstructions().length, 1);

  // Hand gone: after half a second of empty wall the area works again.
  w.circles = [];
  for (let i = 0; i < 12; i++) step();
  assert.equal(m.obstructions().length, 1, 'still masked 0.4 s after it left');
  for (let i = 0; i < 6; i++) step();
  assert.equal(m.obstructions().length, 0);
  assert.equal(kinds[kinds.length - 1], 'clear');
  w.circles = [ball(4.9, 2)];
  step();
  assert.equal(hits, 3);
});

test('merger: a ball that slides down the wall is followed all the way and fires once', () => {
  const w = makeWorld();
  const det = w.detector();
  const m = new HitMerger();
  let hits = 0, t = 10;
  // A gentle lob that hardly bounces: it drops along the wall face, inside the plane,
  // faster with every scan (18 cm per scan after 0.6 s).
  for (let i = 0; i < 22; i++) {
    const fall = i * PERIOD;
    w.circles = [ball(4, 1 + 0.5 * 9.81 * fall * fall)];
    hits += hitsOf(m.update(det.process(w.scan(t += PERIOD)).candidates, t)).length;
  }
  w.circles = [];
  for (let i = 0; i < 30; i++) hits += hitsOf(m.update(det.process(w.scan(t += PERIOD)).candidates, t)).length;
  assert.equal(hits, 1);
  assert.equal(m.counters.obstructions, 1);
});

test('merger: a wide thing is an obstruction at once and never fires', () => {
  const m = new HitMerger();
  const events = m.update([sighting(3, 2, 10, { kind: 'wide', width: 0.6 })], 10);
  assert.deepEqual(events.map((e) => e.type), ['obstruction']);
  // Its mask is half its width plus the margin.
  assert.equal(hitsOf(m.update([sighting(3.5, 2, 10.1)], 10.1)).length, 0);
  assert.equal(hitsOf(m.update([sighting(3.75, 2, 10.2)], 10.2)).length, 1);
});

test('merger: a motionless obstruction is absorbed into the background and released when it leaves', () => {
  const w = makeWorld();
  const det = w.detector({ absorbAfter: 3 });
  const m = new HitMerger({ absorbAfter: 3 });
  let t = 10, hits = 0, absorbed = 0;
  const step = () => {
    for (const e of m.update(det.process(w.scan(t += PERIOD)).candidates, t)) {
      if (e.type === 'hit') hits++;
      if (e.type === 'absorb') {
        absorbed++;
        const seen = e.seenBy.a;
        det.bg.absorb(seen.az0, seen.az1, seen.range, t);
      }
    }
  };
  // A ball stuck on a ledge half way up the wall.
  w.circles = [ball(6, 2.5)];
  for (let i = 0; i < 125; i++) step();
  assert.equal(hits, 1);
  assert.equal(absorbed, 1);
  assert.equal(det.bg.summary().patches, 1);
  for (let i = 0; i < 30; i++) step();
  assert.equal(m.obstructions().length, 0, 'no longer an obstruction once it is background');
  // The wall right next to it works again, and in front of it too.
  w.circles = [ball(6, 2.5), ball(6.3, 2.4)];
  step();
  assert.equal(hits, 2);
  w.circles = [ball(6, 2.5)];
  for (let i = 0; i < 20; i++) step();
  w.circles = [ball(6, 2.5), ball(6, 1.9)];
  step();
  assert.equal(hits, 3);
  // The stuck ball is taken away: two seconds later the patch is gone and the spot is live.
  w.circles = [];
  for (let i = 0; i < 80; i++) step();
  assert.equal(det.bg.summary().patches, 0);
  assert.equal(hits, 3);
  w.circles = [ball(6, 2.5)];
  step();
  assert.equal(hits, 4);
});

test('merger: single-beam sightings need a second look, unless told otherwise', () => {
  const weak = (X, Y, t, more) => sighting(X, Y, t, Object.assign({ kind: 'weak', n: 1, core: 1, width: 0.05, range: 6 }, more));
  let m = new HitMerger();
  assert.equal(hitsOf(m.update([weak(1, 3.5, 10)], 10)).length, 0);
  assert.equal(hitsOf(m.tick(11)).length, 0, 'alone it never fires');
  assert.equal(m.counters.weak, 1);
  // Seen again in the next scan: that is a ball.
  m = new HitMerger();
  m.update([weak(1, 3.5, 10)], 10);
  const events = m.update([weak(1.05, 3.45, 10.032)], 10.032);
  assert.equal(hitsOf(events).length, 1);
  assert.equal(hitsOf(events)[0].confirmed, true);
  assert.equal(hitsOf(events)[0].t, 10, 'timed from the first sighting');
  // Two single beams in the SAME scan of one sensor do not confirm each other...
  m = new HitMerger();
  assert.equal(hitsOf(m.update([weak(1, 3.5, 10), weak(1.1, 3.5, 10.0002)], 10.03)).length, 0);
  // ...but the other sensor does.
  m = new HitMerger();
  assert.equal(hitsOf(m.update([weak(1, 3.5, 10), weak(1.05, 3.5, 10.003, { sensor: 'b' })], 10.03)).length, 1);
  // 'fire' takes them at face value.
  m = new HitMerger({ singlePoint: 'fire' });
  assert.equal(hitsOf(m.update([weak(1, 3.5, 10)], 10)).length, 1);
});

test('merger: floor-bounce guard (optional) and rate limit', () => {
  let m = new HitMerger({ bounceGuard: 1.5 });
  // A hit low on the wall; 0.6 s later the same ball comes up off the floor below it.
  assert.equal(hitsOf(m.update([sighting(5, 3.0, 10)], 10)).length, 1);
  assert.equal(hitsOf(m.update([sighting(5.1, 3.6, 10.6)], 10.6)).length, 0);
  assert.equal(m.counters.bounce, 1);
  // Elsewhere, or higher up, or later, it is a new ball.
  assert.equal(hitsOf(m.update([sighting(6, 3.6, 10.7)], 10.7)).length, 1);
  assert.equal(hitsOf(m.update([sighting(5, 2.0, 10.8)], 10.8)).length, 1);
  assert.equal(hitsOf(m.update([sighting(5, 3.6, 12.9)], 12.9)).length, 1);
  m = new HitMerger();                                   // off unless asked for
  m.update([sighting(5, 3.0, 10)], 10);
  assert.equal(hitsOf(m.update([sighting(5.1, 3.6, 10.6)], 10.6)).length, 1);

  // No more than 8 hits in any second, whatever the sensor claims to see.
  m = new HitMerger();
  let hits = 0;
  for (let i = 0; i < 20; i++) hits += hitsOf(m.update([sighting(0.5 + i * 0.45, 1, 20 + i * 0.01)], 20 + i * 0.01)).length;
  assert.equal(hits, 8);
  assert.equal(m.counters.rateLimited, 12);
});

test('guard: a shaken sensor produces no hits, and detection comes back', () => {
  const w = makeWorld();
  const det = w.detector();
  let t = 10;
  for (let i = 0; i < 10; i++) assert.equal(det.process(w.scan(t += PERIOD)).disturbed, false);
  // The mount rings after an impact, up to half a degree. The floor line
  // swings toward the sensor on one side, and a ball-sized piece of it could look like a hit.
  let suppressed = 0;
  for (const shift of [50, -40, 45, -45, 40, -40]) {
    w.circles = [ball(7, 2)];
    const r = det.process(w.scan(t += PERIOD, { shift }));
    assert.equal(r.candidates.length, 0, 'no candidates while the scene moves');
    assert.equal(r.disturbed, true);
    suppressed += r.suppressed.length;
  }
  assert.ok(suppressed >= 6);
  // The next three scans are still held back (the ringing dies away), then all is normal.
  let disturbed = 0;
  for (const shift of [8, -5, 3, 0, 0, 0]) {
    const r = det.process(w.scan(t += PERIOD, { shift }));
    if (r.disturbed) { disturbed++; assert.equal(r.candidates.length, 0); }
  }
  assert.equal(disturbed, 3, 'hold-off scans');
  w.circles = [ball(7, 2)];
  const r = det.process(w.scan(t += PERIOD));
  assert.equal(r.disturbed, false);
  assert.equal(r.candidates.length, 1);
  assert.equal(det.disturbed, 9);
});

test('guard: the edge of something in the background, moved across a few beams by a knocked sensor, is not a ball', () => {
  const w = makeWorld();
  // A bracket 30 cm wide in front of the wall, 2 m from the sensor; the floor is 5 m behind it.
  w.segments.push([3.0, 0.3, 3.3, 0.3]);
  const det = w.detector();
  const small = w.detector({ ballDiameter: 0.07 });
  const bg = det.bg;
  const azOf = (X, Y) => Math.round((Math.atan2(X - 5, Y + 0.25) / DEG + 180) * 100);
  // Beside the bracket's ends the background knows of a nearer surface within 2 degrees;
  // out in front of the open wall it does not.
  // (the bracket is 2.07 m away at its left end and 1.79 m at its right end)
  const beside = bg.wide[bg.cell(azOf(2.93, 0.3))];
  assert.ok(beside > 1.79 && beside < 2.07, 'left of the bracket: ' + beside);
  assert.equal(bg.wide[bg.cell(azOf(5, 3))], Infinity);
  assert.equal(bg.wide[bg.cell(azOf(4.0, 0.3))], Infinity, '11 degrees from the bracket');

  // The sensor turned by 1 to 1.9 degrees, either way: two to four beams now read the
  // bracket where they used to pass it. Ball-sized at 2 m, but it is the bracket.
  let t = 10;
  for (const shift of [100, -100, 150, -150, 190, -190]) {
    const r = det.process(w.scan(t += 1, { shift }));
    const at = r.clusters.filter((c) => c.X > 2.6 && c.X < 3.7 && c.Y < 0.8);
    assert.ok(at.length >= 1, 'shift ' + shift + ': the moved edge is foreground');
    for (const c of at) {
      assert.equal(c.kind, 'edge', 'shift ' + shift + ': ' + c.n + ' beams at ' + c.X.toFixed(2) + ', ' + c.Y.toFixed(2));
      assert.ok(c.n <= 5 && c.shifted === c.n);
    }
    for (const c of r.candidates.concat(r.suppressed)) assert.ok(!(c.X > 2.6 && c.X < 3.7 && c.Y < 0.8), 'never a candidate');
  }
  // Point by point (the per-packet path) it is dropped just the same, at once.
  det.startRevolution(48);
  for (const p of w.beams(t += 1, { shift: 150 })) det.point(p.az, p.dist, 12, p.time);
  det.endRevolution();
  assert.equal(det.drain().filter((c) => c.kind === 'ball' && c.Y < 0.8).length, 0);

  // (the shaken scans also tripped the scene-moved guard: let it settle)
  for (let i = 0; i < 6; i++) det.process(w.scan(t += PERIOD));
  // A ball in front of the bracket, nearer than it, is a ball.
  w.circles = [ball(3.45, 0.12)];
  let c = det.process(w.scan(t += 1)).candidates[0];
  assert.equal(c.kind, 'ball');
  assert.ok(Math.hypot(c.X - 3.45, c.Y - 0.12) < 0.05);
  // So is a ball right beside the bracket's end and farther away than it, as long as it
  // covers more beams than a moved edge could.
  // (1.6 degrees to the left of the bracket's end as the sensor sees it, 2.4 m away)
  w.circles = [ball(2.67, 0.32)];
  c = det.process(w.scan(t += 1)).candidates[0];
  assert.equal(c.kind, 'ball');
  assert.ok(c.n >= 7, 'beams: ' + c.n);
  // The price of the rule: a small ball in that same spot covers only a few beams, none of
  // them nearer than the bracket next door, and is not seen. Half a metre along it is.
  w.circles = [ball(2.72, 0.33, 0.07)];
  let r = small.process(w.scan(t += 1));
  assert.equal(r.candidates.length, 0);
  assert.equal(r.clusters.filter((k) => k.kind === 'edge').length, 1);
  w.circles = [ball(2.2, 0.32, 0.07)];
  r = small.process(w.scan(t += 1));
  assert.equal(r.candidates.length, 1);
  assert.equal(r.candidates[0].kind, 'ball');
});

test('guard: a scene that stays different is a stale background, not an endless shake', () => {
  const w = makeWorld();
  // Someone stood at the foot of the wall during the background capture...
  w.circles = [ball(3, 3.9, 0.5), ball(3.6, 3.9, 0.5)];
  const det = w.detector();
  // ...and has left: the floor behind them now reads farther than learned.
  w.circles = [];
  let t = 10, last = null;
  for (let i = 0; i < 100; i++) last = det.process(w.scan(t += PERIOD));
  assert.equal(det.stale, true);
  assert.equal(last.disturbed, false, 'detection resumes; the status asks for a new background');
  w.circles = [ball(7, 2)];
  assert.equal(det.process(w.scan(t += PERIOD)).candidates.length, 1);
});

test('guard: more ball candidates in one scan than could be balls are dropped', () => {
  const w = makeWorld();
  const det = w.detector();
  w.circles = [1, 2.5, 4, 5.5, 7, 8.5].map((X) => ball(X, 2));
  const r = det.process(w.scan(10));
  assert.equal(r.candidates.length, 0);
  assert.equal(r.suppressed.length, 6);
  w.circles = [1, 2.5, 4, 5.5].map((X) => ball(X, 2));
  for (let i = 0; i < 4; i++) det.process(w.scan(11 + i * PERIOD));
  assert.equal(det.process(w.scan(12)).candidates.length, 4);
});

test('streaming: points fed one by one give the same candidates as the whole scan, without waiting', () => {
  const w = makeWorld({ yaw: 1 });
  const whole = w.detector(), stream = w.detector();
  const rnd = random(4);
  let compared = 0;
  for (let i = 0; i < 200; i++) {
    w.circles = [];
    const n = i % 4;
    for (let k = 0; k < n; k++) w.circles.push(ball(0.3 + rnd() * 9.4, 0.2 + rnd() * 3.4, rnd() < 0.2 ? 0.5 : 0.15));
    const t = 10 + i * PERIOD;
    // Same revolution, once as a scan and once point by point (no-returns included).
    const seed = w.o.seed;
    const all = w.beams(t);
    const pts = all.filter((p) => p.dist > 0);
    const scan = { seq: i, stamp: t, n: pts.length, beams: all.length, complete: true, step: 48,
      az: Uint16Array.from(pts, (p) => p.az), dist: Float64Array.from(pts, (p) => p.dist),
      intensity: new Uint8Array(pts.length).fill(12), time: Float64Array.from(pts, (p) => p.time) };
    assert.equal(seed, w.o.seed);
    const a = whole.process(scan).candidates;
    stream.startRevolution(48);
    const b = [];
    let latest = 0;
    for (const p of all) {
      stream.point(p.az, p.dist, p.dist > 0 ? 12 : 0, p.time);
      for (const c of stream.drain()) {
        b.push(c);
        // A candidate leaves within a few beams of its last point, not at the end of the scan.
        latest = Math.max(latest, p.az - c.az1);
      }
    }
    stream.endRevolution();
    for (const c of stream.drain()) b.push(c);
    assert.equal(b.length, a.length, 'scan ' + i);
    for (let k = 0; k < a.length; k++) {
      assert.equal(b[k].kind, a[k].kind);
      assert.equal(b[k].X, a[k].X);
      assert.equal(b[k].Y, a[k].Y);
      assert.equal(b[k].n, a[k].n);
      compared++;
    }
    if (b.length) assert.ok(latest <= 2000, 'released ' + latest / 100 + ' degrees after the last point');
  }
  assert.ok(compared > 200);
});
