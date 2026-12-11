#!/usr/bin/env node
'use strict';
// Detection study: how many thrown balls does the bridge turn into hits, how often does it
// count one ball twice, how far off is the position, how late is the hit, and how many hits
// appear when nobody threw anything at the picture.
//
// Nothing here is measured on hardware. The sensor is lidar/sim.js (a virtual wall with
// balls, hands and passers-by, producing the sensor's real packets); everything after the
// packets is the production code: lidar/bridge.js is fed packet by packet on a virtual
// clock, calibrated through its own calibration session by a simulated technician who holds
// a ball on each target, and its hit messages are compared with the simulator's ground
// truth. No transform is ever taken from the simulator's geometry.
//
// The world is the venue: a 5 m x 2 m wall 0.4 m above a stage floor, one sensor under the
// bottom edge at the centre looking up (see lidar/sim.js). One part of the study repeats a
// row on the first assumed wall (10 m x 4 m, sensor above the top edge) for comparison.
//
//   node tools/detection-study.js                      the whole study (about 25 minutes on 4 cores)
//   node tools/detection-study.js --quick              a tenth of the throws, to see it work
//   node tools/detection-study.js --out docs/detection-study.md
//                                                      also write the tables into that file,
//                                                      between its "study:begin/end" markers
//   --throws n      throws per cell of the main table (default 500)
//   --hours h       length of each empty-scene run (default 1)
//   --jobs n        worker processes (default: CPU cores, at most 8)
//   --only a,b      parts to run: calibration, table, offsets, wall, sensors, variants, false
//   --seed n        same seed, same study (default 1)
//   --json file     write every number as JSON as well
//
// The module also exports its building blocks (Stand, runThrows, score, ...) for
// test/e2e.test.js.

const fs = require('fs');
const os = require('os');
const path = require('path');
const { fork } = require('child_process');

const pavo = require('../lidar/pavo.js');
const { Simulator, makeRandom } = require('../lidar/sim.js');
const { Bridge } = require('../lidar/bridge.js');

// Wall regions of the main table, as boxes [u0, u1, v0, v1] (fractions across and down).
// The sensor sits under the bottom centre, so "above the sensor" is 0.2 to 1.1 m from it,
// the top corners are the far end (2.7 to 3.3 m) and the bottom corners are seen at a
// grazing angle along the bottom edge.
const REGIONS = {
  near: { label: 'above the sensor', boxes: [[0.38, 0.62, 0.60, 0.98]] },
  centre: { label: 'centre', boxes: [[0.25, 0.75, 0.15, 0.60]] },
  top: { label: 'top corners', boxes: [[0.02, 0.14, 0.02, 0.30], [0.86, 0.98, 0.02, 0.30]] },
  bottom: { label: 'bottom corners', boxes: [[0.02, 0.14, 0.75, 0.98], [0.86, 0.98, 0.75, 0.98]] },
  wall: { label: 'whole wall', boxes: [[0.02, 0.98, 0.02, 0.98]] },
};
const TABLE_REGIONS = ['near', 'centre', 'top', 'bottom'];

const DIAMETERS = [0.07, 0.10, 0.12, 0.15];
const SPEEDS = [5, 10, 15, 20];
const OFFSETS = [0.03, 0.055, 0.08, 0.095, 0.115, 0.135, 0.15];
const BALLS = [0.07, 0.10, 0.12, 0.15, 0.20];           // what a technician may have at hand

// The plane offset the rule of thumb asks for: 0.78 ball diameters, on the 5 mm
// (5.5, 8, 9.5 and 11.5 cm for the four balls).
const ruleOffset = (d) => Math.round(0.78 * d * 200) / 200;

// The two walls. `settings` is what the technician would enter for that wall; the venue is
// what the bridge's defaults describe.
const VENUES = {
  stage: { world: 'stage', settings: {} },
  top10x4: { world: 'top10x4', settings: { wallWidth: 10, wallHeight: 4, wallBottom: 0.1, bottomStrip: null } },
};

// ---------------------------------------------------------------------------------------
// Stand: one or two simulated sensors looking at the same wall, and the real bridge, on one
// virtual clock.

class Stand {
  // options:
  //   seed       everything random follows from it
  //   world      simulator options shared by all sensors (world, plane, beam, noise, crowd, ...)
  //   sensors    one entry per sensor: { id, sensor: {...}, scanner: {...} } (default: one)
  //   settings   bridge settings to apply before anything else
  //   dataDir    where the bridge keeps its files (default: a temporary folder, removed by close())
  constructor(options) {
    const o = options || {};
    this.seed = o.seed || 1;
    this.rnd = makeRandom(this.seed * 977 + 11);
    const world = o.world || {};
    this.sims = (o.sensors || [{}]).map((s, i) => ({
      id: s.id || '10.10.10.' + (101 + i),
      // Same seed for every sensor: the simulator then gives them the same world.
      sim: new Simulator(Object.assign({}, world, {
        seed: this.seed,
        sensor: Object.assign({}, world.sensor, s.sensor),
        scanner: Object.assign({}, world.scanner, s.scanner),
      })),
      buf: Buffer.alloc(pavo.PACKET_SIZE),
    }));
    this.sim = this.sims[0].sim;
    this.W = this.sim.W;                   // wall size in metres
    this.H = this.sim.H;
    this.ownDir = !o.dataDir;
    this.dir = o.dataDir || fs.mkdtempSync(path.join(os.tmpdir(), 'lidar-study-'));
    this.bridge = new Bridge({ dataDir: this.dir, source: { type: 'none' } });
    this.bridge.virtual = true;            // the bridge's clock is the one we feed it
    if (o.settings) this.bridge.command({ cmd: 'settings', set: o.settings });
    this.time = 0;
    this._tick = 0;
    this.hits = [];                        // every lidar.hit, with the time it left the bridge
    this.gameHits = [];                    // what the game would have received
    this.bridge.on('msg', (topic, d) => {
      if (topic === 'lidar.hit') this.hits.push(Object.assign({ t: this.bridge.clock }, d));
      else if (topic === 'cmd' && d.c === 'hit') this.gameHits.push({ t: this.bridge.clock, x: d.x, y: d.y });
    });
  }

  // Advance the clock: packets of all sensors in the order they were fired, and the bridge's
  // timer every 50 ms as in the real server.
  run(until) {
    for (;;) {
      let next = null, at = Infinity;
      for (const s of this.sims) {
        const t = s.sim.nextPacketTime();
        if (t < at) { at = t; next = s; }
      }
      if (at > until) break;
      const p = next.sim.nextPacket(next.buf);
      while (this._tick + 0.05 <= p.t) { this._tick += 0.05; this.bridge.tick(this._tick); }
      this.bridge.feed(next.id, p.buf, p.t);
    }
    if (until > this.time) this.time = until;
  }

  wait(seconds) { this.run(this.time + seconds); }

  command(c) { return this.bridge.command(c); }

  // The same call on every simulator; the first one's ground truth is returned as `truth`,
  // all of them as `all`.
  each(fn) {
    const all = this.sims.map((s) => fn(s.sim));
    return { truth: all[0], all };
  }

  // A complete calibration the way a technician does it: start the session, stay away while
  // the background is captured, then press a ball on each target the session announces, lift
  // it when the wall says so, and accept the review. Aim error, hand tremor and reaction
  // times are the simulator's.
  //   preset 'reach' | 'full'; probe 'ball' | 'cylinder' | 'fist' | 'hand'; diameter of the
  //   probe; holder 'palm' | 'stick'; aimSd, tremor in metres; reaction in seconds
  //   accept: false stops at the review; force: accept even a red review
  calibrate(options) {
    const o = Object.assign({ preset: 'reach', probe: 'ball', diameter: 0.15, holder: 'palm', aimSd: 0.015, tremor: 0.003,
      reaction: 1.2, limit: 300, accept: true, force: false }, options);
    const b = this.bridge;
    if (this.time < 1.5) this.run(1.5);                   // the sensor has to be sending first
    const started = b.command({ cmd: 'calibrate', preset: o.preset });
    if (!started.ok) return { ok: false, error: started.error };
    const t0 = this.time;
    let holding = null, askedFor = -1, pressAt = 0, liftAt = -1, retries = 0, cal = null;
    const release = () => {
      this.sims.forEach((s, i) => s.sim.release(holding.ids[i], this.time));
      holding = null; liftAt = -1;
    };
    for (;;) {
      this.wait(0.05);
      cal = b.calState();
      if (!cal.active) return { ok: false, error: 'session-ended', reason: cal.last && cal.last.reason, seconds: this.time - t0 };
      if (this.time - t0 > o.limit) { b.command({ cmd: 'cancel' }); return { ok: false, error: 'timeout', phase: cal.phase, index: cal.index, hint: cal.hint, seconds: this.time - t0 }; }
      if (cal.phase === 'review') break;
      if (cal.phase === 'target' && (!holding || holding.index === cal.index)) {
        if (!holding) {
          if (askedFor !== cal.index) { askedFor = cal.index; pressAt = this.time + o.reaction; }
          if (this.time < pressAt) continue;
          const tg = cal.targets[cal.index];
          const held = this.each((sim) => sim.hold({ u: tg.x, v: tg.y, probe: o.probe, diameter: o.diameter, holder: o.holder,
            aimSd: o.aimSd, tremor: o.tremor, from: o.from, at: this.time }));
          holding = { index: cal.index, ids: held.all.map((t) => t.id), since: this.time };
        } else if (this.time - holding.since > 8) {
          // The wall has not taken the point: off, and on again.
          release(); askedFor = -1; retries++;
        }
      } else if (holding) {
        // Point taken (or the session moved on): take the probe away after a moment.
        if (liftAt < 0) liftAt = this.time + 0.3;
        if (this.time >= liftAt) release();
      }
    }
    if (holding) release();
    const review = cal.fit;
    const out = { ok: false, seconds: this.time - t0, retries, review, level: review && review.level };
    if (!review || !review.ok) return Object.assign(out, { error: 'no-fit' });
    if (!o.accept) return Object.assign(out, { ok: true, accepted: false });
    const accepted = b.command({ cmd: 'accept', force: o.force });
    if (!accepted.ok) return Object.assign(out, { error: accepted.error });
    b.command({ cmd: 'game' });
    out.ok = true;
    out.accepted = true;
    out.sensors = {};
    for (const s of this.sims) {
      const c = b.calibration.sensors[s.id];
      if (c) out.sensors[s.id] = { model: c.fit.model, mirror: c.fit.mirror, rmsCm: c.fit.rmsCm, widthM: c.fit.widthM, wall: wallError(s.sim, c.fit.matrix) };
    }
    out.wall = out.sensors[this.sims[0].id] ? out.sensors[this.sims[0].id].wall : null;
    return out;
  }

  // Staff collect the balls lying about (those that landed more than `age` seconds ago).
  collect(age) {
    this.each((sim) => sim.clear('throw', this.time - (age === undefined ? 2 : age)));
  }

  close() {
    this.bridge.stop();
    if (this.ownDir) fs.rmSync(this.dir, { recursive: true, force: true });
  }
}

// How far a calibration puts wall points from where they really are: a grid over the whole
// wall, each point taken where the scan plane passes over it. Centimetres.
function wallError(sim, matrix) {
  const errs = [];
  for (let i = 0; i <= 20; i++) {
    for (let j = 0; j <= 8; j++) {
      const X = sim.W * i / 20, Y = sim.H * j / 8;
      const p = sim.wallToSensor(X, Y);
      const u = matrix[0] * p.x + matrix[1] * p.y + matrix[2], v = matrix[3] * p.x + matrix[4] * p.y + matrix[5];
      errs.push(Math.hypot(u / 2000 * sim.W - X, v / 800 * sim.H - Y) * 100);
    }
  }
  errs.sort((a, b) => a - b);
  return { meanCm: round(errs.reduce((a, b) => a + b, 0) / errs.length, 2), p95Cm: round(quantile(errs, 0.95), 2), maxCm: round(errs[errs.length - 1], 2) };
}

function quantile(sorted, q) {
  if (!sorted.length) return null;
  return sorted[Math.min(sorted.length - 1, Math.floor(q * sorted.length))];
}

function round(v, digits) {
  if (v === null || v === undefined || !isFinite(v)) return null;
  const k = Math.pow(10, digits || 0);
  return Math.round(v * k) / k;
}

// ---------------------------------------------------------------------------------------
// Throws and their scoring

// Throw `count` balls, one every `every` seconds (with a random shift, so the moment of
// impact has no fixed relation to the sensor's rotation), each at a random point of one of
// the boxes. Every 40 throws the balls lying about are collected, as staff do between
// games. Returns the ground-truth records, one list per throw (one entry per sensor).
//   spec: { count, every, boxes, speed, diameter, incidence, restitution, contact, settle }
function runThrows(stand, spec) {
  const every = spec.every || 0.5;
  const t0 = stand.time + 0.6;
  const throws = [];
  for (let i = 0; i < spec.count; i++) {
    const at = t0 + (i + 0.8 * stand.rnd()) * every;
    stand.run(at - 0.55);                                 // the ball is created just before it arrives
    if (i % 40 === 39) stand.collect();
    const box = spec.boxes[i % spec.boxes.length];
    const made = stand.each((sim) => sim.throwRandom({
      at, u: [box[0], box[1]], v: [box[2], box[3]], speed: spec.speed, diameter: spec.diameter,
      incidence: spec.incidence, restitution: spec.restitution, contact: spec.contact,
    }));
    throws.push(made.all);
  }
  stand.run(t0 + spec.count * every + (spec.settle === undefined ? 4 : spec.settle));
  return throws;
}

// Compare hits with throws. wall: { W, H } in metres (a Stand has both).
//   detected   a hit within 0.4 m of the point of first contact, between 0.15 s before the
//              contact (a ball is often seen on its way in) and 0.4 s after it
//   extra      every other hit. "double": near a throw that was already counted (the same
//              ball again, on its way out or coming up off the floor); "stray": anything else
//   seen       the simulator says at least one laser point came back from the ball around the
//              contact (seen2: two or more in one revolution). Balls that were not seen cannot
//              be detected by any software.
// Position error is hit against point of first contact, in wall centimetres, as the game
// would show it. Timing is the moment the hit leaves the bridge against the first contact.
function score(throws, hits, from, to, wall) {
  const W = wall.W, H = wall.H;
  const used = new Array(hits.length).fill(false);
  const out = { throws: throws.length, detected: 0, seen: 0, seen2: 0, detectedOfSeen: 0, double: 0, stray: 0, hits: 0,
    errCm: [], afterMs: [], bridgeMs: [], weak: 0 };
  const near = (s, tc) => s.tFirst > tc - 0.3 && s.tFirst < tc + 0.4;
  const order = throws.map((all) => all[0]).sort((a, b) => a.tContact - b.tContact);
  const seenOf = new Map();
  for (const all of throws) {
    const tc = all[0].tContact;
    const seen = all.some((t) => t.sightings.some((s) => s.points >= 1 && near(s, tc)));
    const seen2 = all.some((t) => t.sightings.some((s) => s.points >= 2 && near(s, tc)));
    seenOf.set(all[0], seen);
    if (seen) out.seen++;
    if (seen2) out.seen2++;
  }
  for (const t of order) {
    for (let i = 0; i < hits.length; i++) {
      const h = hits[i];
      if (used[i] || h.t < t.tContact - 0.15) continue;
      if (h.t > t.tContact + 0.4) break;
      const d = Math.hypot(h.x * W - t.x, h.y * H - t.y);
      if (d > 0.4) continue;
      used[i] = true;
      out.detected++;
      if (seenOf.get(t)) out.detectedOfSeen++;
      out.errCm.push(d * 100);
      out.afterMs.push((h.t - t.tContact) * 1000);
      out.bridgeMs.push(h.latencyMs);
      if (h.kind === 'weak') out.weak++;
      break;
    }
  }
  for (let i = 0; i < hits.length; i++) {
    const h = hits[i];
    if (h.t < from || h.t > to) continue;
    out.hits++;
    if (used[i]) continue;
    // The same ball again? Balls fall more or less straight down from where they hit.
    const again = order.some((t) => h.t > t.tContact - 0.15 && h.t < t.tContact + 3.5 && Math.abs(h.x * W - t.x) < 0.8 && h.y * H > t.y - 0.5);
    if (again) out.double++; else out.stray++;
  }
  for (const key of ['errCm', 'afterMs', 'bridgeMs']) out[key].sort((a, b) => a - b);
  return out;
}

// Percentages and percentiles of a score, ready for a table.
function summary(s) {
  const pct = (n, of) => (of > 0 ? round(100 * n / of, 1) : null);
  return {
    throws: s.throws,
    detectedPct: pct(s.detected, s.throws),
    seenPct: pct(s.seen, s.throws),
    seen2Pct: pct(s.seen2, s.throws),
    ofSeenPct: pct(s.detectedOfSeen, s.seen),
    extraPct: pct(s.double + s.stray, s.throws),
    double: s.double, stray: s.stray, weak: s.weak,
    errP50: round(quantile(s.errCm, 0.5), 1), errP95: round(quantile(s.errCm, 0.95), 1), errMax: round(quantile(s.errCm, 1), 1),
    afterP5: round(quantile(s.afterMs, 0.05), 0), afterP50: round(quantile(s.afterMs, 0.5), 0), afterP95: round(quantile(s.afterMs, 0.95), 0),
    bridgeP50: round(quantile(s.bridgeMs, 0.5), 1), bridgeP95: round(quantile(s.bridgeMs, 0.95), 1),
  };
}

// Scores of several runs added up (cells pooled over speeds, for example).
function pool(list) {
  const out = { throws: 0, detected: 0, seen: 0, seen2: 0, detectedOfSeen: 0, double: 0, stray: 0, hits: 0, errCm: [], afterMs: [], bridgeMs: [], weak: 0 };
  for (const s of list) {
    for (const key of ['throws', 'detected', 'seen', 'seen2', 'detectedOfSeen', 'double', 'stray', 'hits', 'weak']) out[key] += s[key];
    for (const key of ['errCm', 'afterMs', 'bridgeMs']) out[key] = out[key].concat(s[key]);
  }
  for (const key of ['errCm', 'afterMs', 'bridgeMs']) out[key].sort((a, b) => a - b);
  return out;
}

// The ball a technician calibrates with: the play ball. Only when the plane is so far out
// that a play ball held on the wall barely reaches it (less than 1.5 cm past the plane) the
// next larger ball that does.
function calibrationBall(diameter, offset) {
  for (const d of BALLS) if (d >= diameter && offset <= d - 0.015 + 1e-9) return d;
  return BALLS[BALLS.length - 1];
}

// A sensor mounted the way a real one would be: about under the centre of the picture, not
// quite straight, possibly the other way up, with whatever beam grid it woke up with.
function looseSensor(rnd, venue) {
  if (venue === 'top10x4') return { x: 5 + rnd.between(-0.25, 0.25), above: rnd.between(0.18, 0.32), yawDeg: rnd.between(-2.5, 2.5), mirror: rnd() < 0.5 };
  return { x: 2.5 + rnd.between(-0.15, 0.15), below: rnd.between(0.15, 0.20), yawDeg: rnd.between(-2.5, 2.5), mirror: rnd() < 0.5 };
}

// One cell: a fresh world, a calibration through the session, then the throws.
//   p: { seed, diameter, offset, speed, region | boxes, throws, every, incidence, sensors,
//        world, settings, preset, venue, tell: false to keep the bridge's default ball and offset }
function throwCell(p) {
  const rnd = makeRandom(p.seed * 7 + 3);
  const venue = VENUES[p.venue || 'stage'];
  const world = Object.assign({ world: venue.world, crowd: 10 }, p.world);
  world.plane = Object.assign({ offset: p.offset }, world.plane);
  world.scanner = Object.assign({ gridPhase: 'random' }, world.scanner);
  let sensors = p.sensors;
  if (!sensors) sensors = [{ sensor: looseSensor(rnd, p.venue) }];
  else if (sensors === 2) {
    // Two units side by side on one bracket, spinning independently. The second turns 0.3 %
    // faster, so the two rotors drift through every phase relation once in 11 seconds and a
    // cell averages over all of them: whether the second unit looks half a revolution after
    // the first (best) or at the same moment (no gain) is a matter of chance on site.
    const a = looseSensor(rnd, p.venue);
    sensors = [{ sensor: Object.assign({}, a, { x: a.x - 0.15 }) },
      { sensor: Object.assign({}, a, { x: a.x + 0.15, yawDeg: a.yawDeg + rnd.between(-1, 1) }), scanner: { startTurn: rnd(), revHz: 30.985 * 1.003 } }];
  }
  const calBall = calibrationBall(p.diameter, p.offset);
  // What the technician enters: the ball in play and the plane offset measured on site.
  const settings = Object.assign({}, venue.settings, p.tell === false ? {} : { ballDiameter: p.diameter, planeOffset: p.offset },
    { probeDiameter: calBall }, p.settings);
  const stand = new Stand({ seed: p.seed, world, sensors, settings });
  try {
    const cal = stand.calibrate({ preset: p.preset || 'reach', diameter: calBall });
    if (!cal.ok) return { failed: 'calibration: ' + cal.error + (cal.hint ? ' (' + cal.hint + ')' : ''), calibration: cal };
    stand.wait(1);
    const from = stand.time;
    const boxes = p.boxes || REGIONS[p.region || 'wall'].boxes;
    const throws = runThrows(stand, { count: p.throws, every: p.every, boxes, speed: p.speed, diameter: p.diameter, incidence: p.incidence });
    const s = score(throws, stand.hits, from, stand.time, stand);
    s.calibration = { wall: cal.wall, level: cal.level, seconds: round(cal.seconds, 1), retries: cal.retries, ball: calBall };
    s.gameHits = stand.gameHits.length;
    s.counters = Object.assign({}, stand.bridge.merger.counters);
    s.disturbed = [...stand.bridge.sensors.values()].reduce((n, x) => n + x.det.disturbed, 0);
    return s;
  } finally {
    stand.close();
  }
}

// Calibration only: how good is the map the session produces, over the whole wall?
//   p: { seed, preset, probe, diameter, holder, offset, aimSd, pitchDeg, venue, world }
function calibrationCell(p) {
  const rnd = makeRandom(p.seed * 7 + 3);
  const venue = VENUES[p.venue || 'stage'];
  const world = Object.assign({ world: venue.world, crowd: 10, plane: { offset: p.offset === undefined ? 0.10 : p.offset, pitchDeg: p.pitchDeg || 0 }, scanner: { gridPhase: 'random' } }, p.world);
  const settings = Object.assign({}, venue.settings, { probe: p.probe === 'hand' || p.probe === 'fist' ? 'hand' : 'ball' });
  if (p.probe !== 'hand' && p.probe !== 'fist') settings.probeDiameter = p.diameter || 0.15;
  const stand = new Stand({ seed: p.seed, world, sensors: [{ sensor: looseSensor(rnd, p.venue) }], settings });
  try {
    const cal = stand.calibrate({ preset: p.preset, probe: p.probe, diameter: p.diameter || 0.15, holder: p.holder, aimSd: p.aimSd, force: true });
    return { ok: cal.ok, error: cal.error || null, hint: cal.hint || null, level: cal.level || null, seconds: round(cal.seconds, 1), retries: cal.retries || 0,
      rmsCm: cal.review && cal.review.ok ? cal.review.rmsCm : null, widthM: cal.review && cal.review.ok ? cal.review.widthM : null,
      model: cal.review && cal.review.ok ? cal.review.model : null, wall: cal.wall || null };
  } finally {
    stand.close();
  }
}

// Empty-scene runs: nobody throws at the picture, so every hit is a false one.
//   p: { seed, scene, hours, diameter, offset, world, shakeX, settings }
// Scenes:
//   crowd     people walk through the plane beyond both wall edges, 30 a minute
//   spikes    the same, plus two stray single short readings per second (insects, cross-talk)
//   strip     hard throws at the black strip under the picture, around the sensor and on it,
//             every two seconds: the sensor is shaken hard and the ball is in the plane, but
//             it lands 12 cm or more below the picture. shakeX multiplies the simulator's
//             shake amplitude.
//   sides     hard throws at the loudspeakers beside the picture, every two seconds
//   rest      balls lie on the stage floor against the wall, a new one every minute, each for
//             three minutes
//   arm       someone reaches into the plane every ten seconds: a fist, a flat hand or a ball
//             in the hand, on the wall for two seconds. One hit per reach is expected (a
//             hand arriving looks like a ball); more than one would be a fault.
//   staff     a person walks along the wall inside the scan plane, once every 20 seconds
function quietCell(p) {
  const rnd = makeRandom(p.seed * 13 + 1);
  const D = p.diameter || 0.15, offset = p.offset === undefined ? ruleOffset(D) : p.offset;
  const world = Object.assign({ crowd: 30, plane: { offset }, scanner: { gridPhase: 'random' } }, p.world);
  if (p.scene === 'spikes') world.noise = { spikes: 2 };
  if (p.shakeX) world.shake = { yawDeg: 0.05 * p.shakeX, tiltDeg: 0.02 * p.shakeX };
  const stand = new Stand({ seed: p.seed, world, sensors: [{ sensor: looseSensor(rnd) }],
    settings: Object.assign({ ballDiameter: D, planeOffset: offset, probeDiameter: calibrationBall(D, offset) }, p.settings) });
  try {
    const cal = stand.calibrate({ diameter: calibrationBall(D, offset) });
    if (!cal.ok) return { failed: 'calibration: ' + cal.error };
    stand.wait(2);
    const W = stand.W, H = stand.H, sx = stand.sim.describe().sensor.x;
    const from = stand.time, end = from + p.hours * 3600;
    let events = 0;
    const floorY = stand.sim.floorY;
    const step = { strip: 2, sides: 2, rest: 60, arm: 10, staff: 20 }[p.scene];
    if (!step) stand.run(end);
    else {
      for (let t = from + 1; t < end; t += step) {
        stand.run(t);
        events++;
        if (p.scene === 'strip') {
          // Every fourth ball goes straight at the sensor.
          const x = events % 4 === 0 ? sx + rnd.between(-0.05, 0.05) : sx + rnd.between(-1.2, 1.2);
          stand.each((sim) => sim.throwBall({ x, y: H + rnd.between(0.12 + D / 2, 0.36), at: t + 0.5, speed: rnd.between(12, 20), diameter: D,
            angleH: rnd.between(-20, 20), angleV: rnd.between(-20, 20) }));
          if (events % 30 === 0) stand.collect();
        } else if (p.scene === 'sides') {
          const left = events % 2 === 0;
          stand.each((sim) => sim.throwBall({ x: left ? -rnd.between(0.12 + D / 2, 0.7) : W + rnd.between(0.12 + D / 2, 0.7), y: rnd.between(0.1, H - 0.1), at: t + 0.5,
            speed: rnd.between(12, 20), diameter: D, angleH: rnd.between(-20, 20), angleV: rnd.between(-20, 20) }));
          if (events % 30 === 0) stand.collect();
        } else if (p.scene === 'rest') {
          const x = rnd.between(0.2, W - 0.2);
          stand.each((sim) => sim.restBall({ x, y: floorY - D / 2, z: rnd.between(D / 2, D / 2 + 0.06), diameter: D, at: t, seconds: 180 }));
        } else if (p.scene === 'arm') {
          const probe = ['fist', 'hand', 'ball'][events % 3];
          const u = rnd.between(0.05, 0.95), v = rnd.between(0.15, 0.9);
          stand.each((sim) => sim.hold({ u, v, probe, diameter: D, at: t, seconds: 2, from: events % 2 ? 'below' : 'above', aimSd: 0 }));
        } else if (p.scene === 'staff') {
          const leftToRight = events % 2 === 1;
          stand.each((sim) => sim.walker({ x: leftToRight ? -0.8 : W + 0.8, z: offset + rnd.between(-0.05, 0.15), vx: leftToRight ? 1.3 : -1.3, vz: 0, at: t, seconds: (W + 1.6) / 1.3 }));
        }
      }
      stand.run(end);
    }
    const hits = stand.hits.filter((h) => h.t >= from);
    const st = stand.bridge.status();
    return { scene: p.scene, hours: p.hours, hits: hits.length, perHour: round(hits.length / p.hours, 2), events,
      weak: hits.filter((h) => h.kind === 'weak').length,
      disturbed: st.sensors[0].disturbedScans, counters: st.counters,
      where: hits.slice(0, 12).map((h) => ({ t: round(h.t - from, 2), x: h.x, y: h.y, points: h.points, widthM: h.widthM, rangeM: h.rangeM, kind: h.kind })) };
  } finally {
    stand.close();
  }
}

function runJob(job) {
  if (job.kind === 'throws') return throwCell(job.p);
  if (job.kind === 'calibration') return calibrationCell(job.p);
  if (job.kind === 'quiet') return quietCell(job.p);
  throw new Error('unknown job kind: ' + job.kind);
}

// ---------------------------------------------------------------------------------------
// Running many cells on several processes

function runJobs(jobs, workers, onProgress) {
  return new Promise((resolve, reject) => {
    const results = new Array(jobs.length);
    let next = 0, done = 0, alive = 0, failed = false;
    if (!jobs.length) return resolve(results);
    const start = () => {
      const child = fork(__filename, ['--worker'], { stdio: ['ignore', 'inherit', 'inherit', 'ipc'] });
      alive++;
      let current = -1;
      const give = () => {
        if (next >= jobs.length) { child.send({ stop: true }); return; }
        current = next++;
        child.send({ job: jobs[current] });
      };
      child.on('message', (m) => {
        results[current] = m.error ? { failed: m.error } : m.result;
        done++;
        if (onProgress) onProgress(done, jobs.length, jobs[current], results[current]);
        give();
      });
      child.on('exit', (code) => {
        alive--;
        if (code && !failed) { failed = true; reject(new Error('a study worker stopped with code ' + code)); }
        if (!alive && !failed) resolve(results);
      });
      give();
    };
    for (let i = 0; i < Math.min(workers, jobs.length); i++) start();
  });
}

function workerMain() {
  process.on('message', (m) => {
    if (m.stop) { process.disconnect(); return; }
    try {
      process.send({ result: runJob(m.job) });
    } catch (e) {
      process.send({ error: String(e && e.stack ? e.stack : e) });
    }
  });
}

// ---------------------------------------------------------------------------------------
// The study itself: which cells, and the tables made from them

function parseArgs(argv) {
  const a = { throws: 500, hours: 1, jobs: Math.max(1, Math.min(8, os.cpus().length)), seed: 1, only: null, out: null, json: null, quick: false };
  for (let i = 0; i < argv.length; i++) {
    const k = argv[i];
    if (k === '--quick') a.quick = true;
    else if (k === '--help' || k === '-h') a.help = true;
    else if (k === '--only') a.only = argv[++i].split(',');
    else if (k === '--out') a.out = argv[++i];
    else if (k === '--json') a.json = argv[++i];
    else if (['--throws', '--hours', '--jobs', '--seed'].includes(k)) a[k.slice(2)] = Number(argv[++i]);
    else throw new Error('unknown option: ' + k + ' (see the top of tools/detection-study.js)');
  }
  if (a.quick) { a.throws = Math.min(a.throws, 50); a.hours = Math.min(a.hours, 0.1); }
  return a;
}

const cm = (m) => (Math.round(m * 1000) / 10) + ' cm';
const MIXES = [['children', [5, 12]], ['all', [5, 20]]];
// The fine offset sweep: plane at the ball diameter minus this many centimetres, for gentle
// and for hard throws.
const SHORT = [6, 5, 4, 3, 2, 1, 0, -1];
const BANDS = [['gentle', [5, 12]], ['hard', [12, 20]]];

function plan(a) {
  const jobs = [];
  const want = (part) => !a.only || a.only.includes(part);
  // A cell's seed depends on its part and its place in it, so --only repeats the same cells.
  const parts = ['calibration', 'table', 'wall', 'sensors', 'variants', 'false', 'offsets'];
  const count = {};
  const add = (part, key, kind, p) => {
    count[part] = (count[part] || 0) + 1;
    jobs.push({ part, key, kind, p: Object.assign({ seed: a.seed * 100000 + parts.indexOf(part) * 10000 + count[part] }, p) });
  };

  if (want('calibration')) {
    const runs = a.quick ? 4 : 20;
    const cases = [
      ['reach', '15 cm ball on the palm', { preset: 'reach', probe: 'ball' }],
      ['full', '15 cm ball on the palm', { preset: 'full', probe: 'ball' }],
      ['full', '15 cm ball on a stick', { preset: 'full', probe: 'ball', holder: 'stick' }],
      ['reach', '10 cm ball, plane at 8 cm', { preset: 'reach', probe: 'ball', diameter: 0.10, offset: 0.08 }],
      ['reach', '7 cm ball, plane at 5.5 cm', { preset: 'reach', probe: 'ball', diameter: 0.07, offset: 0.055 }],
      ['reach', '15 cm ball, careless aim (4 cm)', { preset: 'reach', probe: 'ball', aimSd: 0.04 }],
      ['reach', '15 cm ball, plane tilted 0.5 deg', { preset: 'reach', probe: 'ball', pitchDeg: 0.5 }],
      ['reach', '15 cm ball, canopy returns nothing', { preset: 'reach', probe: 'ball', world: { venue: { canopy: 0 } } }],
      ['reach', 'fist', { preset: 'reach', probe: 'fist' }],
      ['reach', 'flat hand', { preset: 'reach', probe: 'hand' }],
    ];
    for (const [preset, label, p] of cases) for (let i = 0; i < runs; i++) add('calibration', preset + ' | ' + label, 'calibration', p);
  }
  if (want('table')) {
    for (const diameter of DIAMETERS) for (const offset of OFFSETS) for (const region of TABLE_REGIONS) for (const speed of SPEEDS) {
      add('table', [diameter, offset, region, speed].join('|'), 'throws', { diameter, offset, region, speed, throws: a.throws });
    }
  }
  if (want('offsets')) {
    // Where exactly is the best plane offset? One centimetre at a time around the ball's size.
    for (const diameter of DIAMETERS) for (const short of SHORT) for (const [name, speed] of BANDS) {
      add('offsets', [diameter, short, name].join('|'), 'throws', { diameter, offset: Math.round((diameter - short / 100) * 1000) / 1000, region: 'wall', speed, throws: a.throws });
    }
  }
  if (want('wall')) {
    // The whole wall with a mix of speeds.
    for (const diameter of DIAMETERS) for (const offset of OFFSETS) for (const [name, speed] of MIXES) {
      add('wall', [diameter, offset, name].join('|'), 'throws', { diameter, offset, region: 'wall', speed, throws: a.throws });
    }
  }
  if (want('sensors')) {
    for (const diameter of DIAMETERS) for (const count of [1, 2]) for (const [name, speed] of MIXES) {
      add('sensors', [diameter, ruleOffset(diameter), count, name].join('|'), 'throws',
        { diameter, offset: ruleOffset(diameter), region: 'wall', speed, throws: a.throws, sensors: count === 2 ? 2 : undefined });
    }
  }
  if (want('variants')) {
    const base = { diameter: 0.12, offset: 0.095, region: 'wall', throws: a.throws };
    const variants = [
      ['reference: 12 cm ball, plane at 9.5 cm', {}],
      ['thin beam (simulator "ideal")', { world: { beam: 'ideal' } }],
      ['edge returns lost (simulator "pessimistic")', { world: { beam: 'pessimistic' } }],
      ['plane leaning 0.5 deg towards the wall at the top (7.6 cm there)', { world: { plane: { offset: 0.095, pitchDeg: 0.5 } } }],
      ['plane leaning 0.5 deg away from the wall at the top (11.4 cm there)', { world: { plane: { offset: 0.095, pitchDeg: -0.5 } } }],
      ['canopy returns nothing', { world: { venue: { canopy: 0 } } }],
      ['canopy barely returns (reflectivity 2 %)', { world: { venue: { canopy: 0.02 } } }],
      ['no loudspeakers at the edges', { world: { venue: { speakers: false } } }],
      ['sensor set to 0.24 deg steps', { world: { scanner: { pointsPerRev: 1500, gridPhase: 'random' } } }],
      ['three balls a second', { every: 0.33 }],
      ['calibrated on the full-wall targets', { preset: 'full' }],
      ['detection once per revolution (fastPath off)', { settings: { fastPath: false } }],
      ['settings left at their defaults (15 cm ball, 10 cm offset)', { tell: false }],
      ['plane really at 6.5 cm, settings say 9.5 cm', { offset: 0.065, settings: { planeOffset: 0.095 } }],
      ['sensor shake five times the simulator default', { world: { shake: { yawDeg: 0.25, tiltDeg: 0.10 } } }],
      ['throws at 40 to 60 degrees off the normal', { incidence: [40, 60] }],
      ['the first assumed wall: 10 m x 4 m, sensor above the top edge', { venue: 'top10x4' }],
    ];
    for (const [label, extra] of variants) for (const [name, speed] of MIXES) {
      add('variants', label + '|' + name, 'throws', Object.assign({}, base, extra, { speed }));
    }
  }
  if (want('false')) {
    const scenes = [
      ['crowd', 'People walking past the wall edges, 30 a minute', {}],
      ['spikes', 'The same, plus 2 stray single readings a second', {}],
      ['strip', 'Hard throws at the strip under the picture every 2 s, one in four straight at the sensor', {}],
      ['strip', 'The same with five times the shake', { shakeX: 5 }],
      ['sides', 'Hard throws at the loudspeakers beside the picture every 2 s', {}],
      ['rest', 'Balls lying on the stage floor against the wall, a new one every minute', {}],
      ['arm', 'An arm reaching in every 10 s (fist, flat hand, ball in hand)', {}],
      ['staff', 'A person walking along the wall inside the plane every 20 s', {}],
      ['crowd', '7 cm ball settings: people walking past the wall edges', { diameter: 0.07 }],
      ['spikes', '7 cm ball settings: plus 2 stray single readings a second', { diameter: 0.07 }],
      ['strip', '7 cm ball settings: hard throws at the strip under the picture', { diameter: 0.07 }],
    ];
    for (const [scene, label, extra] of scenes) add('false', label, 'quiet', Object.assign({ scene, hours: a.hours, diameter: 0.12 }, extra));
  }
  return jobs;
}

function table(header, rows) {
  const line = (cells) => '| ' + cells.join(' | ') + ' |';
  return [line(header), line(header.map(() => '---'))].concat(rows.map(line)).join('\n');
}

const show = (v, unit) => (v === null || v === undefined ? '-' : v + (unit || ''));

function report(a, jobs, results, seconds) {
  const by = (part) => jobs.map((j, i) => ({ job: j, r: results[i] })).filter((x) => x.job.part === part);
  const out = [];
  const failures = [];
  for (let i = 0; i < jobs.length; i++) if (!results[i] || results[i].failed) failures.push(jobs[i].part + ' ' + jobs[i].key + ': ' + (results[i] ? results[i].failed : 'no result'));
  const cell = (s) => (s ? show(s.detectedPct) + ' (' + show(s.extraPct) + ')' : 'n/a');

  out.push('Generated by `node tools/detection-study.js' + (a.quick ? ' --quick' : '') + (a.throws !== 500 && !a.quick ? ' --throws ' + a.throws : '') +
    (a.hours !== 1 && !a.quick ? ' --hours ' + a.hours : '') + (a.seed !== 1 ? ' --seed ' + a.seed : '') + (a.only ? ' --only ' + a.only.join(',') : '') +
    '` in ' + Math.round(seconds) + ' s on ' + a.jobs + ' processes. Simulation only: no real sensor, wall or ball was involved.');
  out.push('');

  let part = by('calibration');
  if (part.length) {
    out.push('### Calibration through the session');
    out.push('');
    out.push('A simulated technician presses the probe on each of the eight targets (aim error 1.5 cm per axis unless stated, hand tremor 3 mm, a different sensor position, rotation and mirroring every run; plane at 10 cm unless stated). "Error on the wall" is the distance between where the accepted calibration puts a wall point and where it is, over a grid covering the whole wall.');
    out.push('');
    const groups = new Map();
    for (const x of part) { if (!groups.has(x.job.key)) groups.set(x.job.key, []); groups.get(x.job.key).push(x.r); }
    const rows = [];
    for (const [key, list] of groups) {
      const ok = list.filter((r) => r && r.ok && r.wall);
      const mean = (f) => (ok.length ? round(ok.reduce((s, r) => s + f(r), 0) / ok.length, 1) : null);
      const worst = (f) => (ok.length ? round(Math.max(...ok.map(f)), 1) : null);
      const [preset, label] = key.split(' | ');
      rows.push([preset, label, ok.length + ' of ' + list.length, show(mean((r) => r.seconds), ' s'), show(mean((r) => r.rmsCm)),
        show(mean((r) => r.wall.meanCm)), show(mean((r) => r.wall.maxCm)), show(worst((r) => r.wall.maxCm)),
        ok.length ? round(Math.min(...ok.map((r) => r.widthM)), 2) + ' to ' + round(Math.max(...ok.map((r) => r.widthM)), 2) : '-',
        ok.filter((r) => r.level === 'green').length + ' / ' + ok.filter((r) => r.level === 'amber').length + ' / ' + ok.filter((r) => r.level === 'red').length]);
    }
    out.push(table(['Targets', 'Probe', 'Completed', 'Time', 'Residual RMS shown (cm)', 'Error on the wall, mean (cm)', 'Worst point, mean over runs (cm)', 'Worst point, worst run (cm)', 'Measured width (m)', 'Review green / amber / red'], rows));
    out.push('');
  }

  part = by('table');
  if (part.length) {
    const get = new Map(part.map((x) => [x.job.key, x.r && !x.r.failed ? x.r : null]));
    out.push('### Detection by ball, plane offset, wall region and speed');
    out.push('');
    out.push('Each cell: ' + a.throws + ' throws at one speed, 0 to 40 degrees off the wall\'s normal, restitution 0.3 to 0.7, 4 to 15 ms on the wall, two throws a second. Cells read **detected % (extra hits per 100 throws)**. With ' + a.throws + ' throws a cell is good to about +-' + round(196 * Math.sqrt(0.9 * 0.1 / a.throws), 0) + ' points at 90 %. The bridge was told the ball diameter and the plane offset of each row, and was calibrated with the play ball (with the next larger ball in the rows where a play ball held on the wall does not reach the plane). "Seen by the beam" is the share of balls from which at least one laser point came back at all: the ceiling for any software. Position error and timing are pooled over the four speeds.');
    out.push('');
    for (const diameter of DIAMETERS) {
      out.push('**' + cm(diameter) + ' ball**');
      out.push('');
      const rows = [];
      for (const offset of OFFSETS) for (const region of TABLE_REGIONS) {
        const cells = SPEEDS.map((speed) => get.get([diameter, offset, region, speed].join('|')));
        const good = cells.filter(Boolean);
        const all = good.length ? summary(pool(good)) : null;
        rows.push([cm(offset), REGIONS[region].label].concat(cells.map((c) => cell(c ? summary(c) : null)),
          all ? [show(all.seenPct), show(all.ofSeenPct), show(all.errP50) + ' / ' + show(all.errP95), show(all.afterP50) + ' / ' + show(all.afterP95)] : ['-', '-', '-', '-']));
      }
      out.push(table(['Plane offset', 'Region'].concat(SPEEDS.map((s) => s + ' m/s'), ['Seen by the beam %', 'Detected of those seen %', 'Position error cm, median / 95th', 'Hit after first contact ms, median / 95th']), rows));
      out.push('');
    }

    // The same numbers folded up: per ball and offset, all four regions together.
    out.push('### The main table folded up: ball against plane offset');
    out.push('');
    out.push('All four regions together (' + (4 * a.throws) + ' throws per speed, ' + (16 * a.throws) + ' per cell of the "all speeds" column). Cells read **detected % (extra hits per 100 throws)**. The offset in bold is 0.78 ball diameters, the rule of thumb this study arrives at.');
    out.push('');
    const rows = [];
    for (const diameter of DIAMETERS) for (const offset of OFFSETS) {
      const perSpeed = SPEEDS.map((speed) => TABLE_REGIONS.map((region) => get.get([diameter, offset, region, speed].join('|'))).filter(Boolean));
      const all = [].concat(...perSpeed);
      const s = all.length ? summary(pool(all)) : null;
      const mark = Math.abs(offset - ruleOffset(diameter)) < 0.0026 ? '**' : '';
      rows.push([cm(diameter), mark + cm(offset) + mark].concat(perSpeed.map((list) => cell(list.length ? summary(pool(list)) : null)),
        s ? [mark + cell(s) + mark, show(s.seenPct), show(s.errP50) + ' / ' + show(s.errP95)] : ['n/a', '-', '-']));
    }
    out.push(table(['Ball', 'Plane offset'].concat(SPEEDS.map((s) => s + ' m/s'), ['All speeds', 'Seen by the beam %', 'Position error cm, median / 95th']), rows));
    out.push('');
  }

  part = by('offsets');
  if (part.length) {
    const get = new Map(part.map((x) => [x.job.key, x.r && !x.r.failed ? summary(x.r) : null]));
    out.push('### The plane offset, one centimetre at a time');
    out.push('');
    out.push('Whole wall, ' + a.throws + ' throws per cell. Columns: how far the plane is from the wall, given as the ball diameter minus so many centimetres ("D - 3": a 12 cm ball with the plane at 9 cm). Cells read **detected %** for throws at 5 to 12 m/s **/** at 12 to 20 m/s. The best cells of a row are within about 2 points of each other, which is what ' + a.throws + ' throws can tell apart.');
    out.push('');
    const rows = DIAMETERS.map((diameter) => [cm(diameter)].concat(SHORT.map((short) => {
      const g = get.get([diameter, short, 'gentle'].join('|')), h = get.get([diameter, short, 'hard'].join('|'));
      return (g ? show(g.detectedPct) : 'n/a') + ' / ' + (h ? show(h.detectedPct) : 'n/a');
    })));
    out.push(table(['Ball'].concat(SHORT.map((k) => (k > 0 ? 'D - ' + k : k === 0 ? 'D' : 'D + ' + (-k)))), rows));
    out.push('');
    out.push('As a share of the ball diameter the best offsets are ' + DIAMETERS.map((d) => {
      let best = -1, at = [];
      for (const short of SHORT) {
        const g = get.get([d, short, 'gentle'].join('|')), h = get.get([d, short, 'hard'].join('|'));
        if (!g || !h) continue;
        const v = g.detectedPct + h.detectedPct;
        if (v > best) { best = v; }
      }
      for (const short of SHORT) {
        const g = get.get([d, short, 'gentle'].join('|')), h = get.get([d, short, 'hard'].join('|'));
        if (g && h && g.detectedPct + h.detectedPct >= best - 3) at.push(round((d - short / 100) / d, 2));
      }
      return cm(d) + ': ' + (at.length ? Math.min(...at) + ' to ' + Math.max(...at) : '-');
    }).join('; ') + ' (cells within 3 points of the row\'s best sum).');
    out.push('');
  }

  const mixRows = (list, label) => list.map((x) => {
    const s = x.r && !x.r.failed ? summary(x.r) : null;
    return label(x).concat(s ? [show(s.detectedPct), show(s.seenPct), show(s.ofSeenPct), show(s.extraPct) + ' (' + s.double + ' + ' + s.stray + ')', show(s.errP50) + ' / ' + show(s.errP95) + ' / ' + show(s.errMax),
      show(s.afterP5) + ' / ' + show(s.afterP50) + ' / ' + show(s.afterP95), show(s.bridgeP50) + ' / ' + show(s.bridgeP95)] : ['n/a', '', '', '', '', '', '']);
  });
  const mixHead = ['Detected %', 'Seen by the beam %', 'Detected of those seen %', 'Extra hits per 100 throws (same ball again + stray)', 'Position error cm, median / 95th / worst', 'Hit after first contact ms, 5th / median / 95th', 'Bridge delay ms, median / 95th'];
  const speedName = (n) => (n === 'children' ? '5 to 12 m/s' : '5 to 20 m/s');

  part = by('wall');
  if (part.length) {
    out.push('### Whole wall, mixed speeds');
    out.push('');
    out.push(a.throws + ' throws per row, anywhere on the wall (2 % in from the edges), speeds drawn evenly from the range. "Bridge delay" is the time from the laser shot that first touched the ball to the hit leaving the bridge, on the virtual clock: it leaves out the network, the browser and the LED processor.');
    out.push('');
    out.push(table(['Ball', 'Plane offset', 'Speeds'].concat(mixHead), mixRows(part, (x) => { const k = x.job.key.split('|'); return [cm(Number(k[0])), cm(Number(k[1])), speedName(k[2])]; })));
    out.push('');
  }

  part = by('sensors');
  if (part.length) {
    out.push('### One sensor or two');
    out.push('');
    out.push('The second unit sits 30 cm beside the first under the bottom edge, at the same plane offset, turning 0.3 % faster so that the rows average over every phase relation between the two rotors; both were calibrated together in one session and their sightings merged by the bridge. Whole wall, ' + a.throws + ' throws per row, each ball with the plane at 0.78 of its diameter. Cross-talk between two real units sharing a plane is not simulated.');
    out.push('');
    out.push(table(['Ball', 'Plane offset', 'Sensors', 'Speeds'].concat(mixHead), mixRows(part, (x) => { const k = x.job.key.split('|'); return [cm(Number(k[0])), cm(Number(k[1])), k[2], speedName(k[3])]; })));
    out.push('');
  }

  part = by('variants');
  if (part.length) {
    out.push('### What the result depends on');
    out.push('');
    out.push('Reference: 12 cm ball, plane at 9.5 cm, one sensor, whole wall, ' + a.throws + ' throws per row. One thing changed per row.');
    out.push('');
    out.push(table(['Variant', 'Speeds'].concat(mixHead), mixRows(part, (x) => { const k = x.job.key.split('|'); return [k[0], speedName(k[1])]; })));
    out.push('');
  }

  part = by('false');
  if (part.length) {
    out.push('### Hits when nobody throws at the picture');
    out.push('');
    out.push('12 cm ball settings with the plane at 9.5 cm unless the row says otherwise (7 cm ball: plane at 5.5 cm), one sensor, ' + (a.hours >= 1 ? a.hours + ' h' : Math.round(a.hours * 60) + ' min') + ' of virtual time per row (about ' + Math.round(a.hours * 3600 * 31) + ' scans). People walk past the wall edges in every row.');
    out.push('');
    const rows = part.map((x) => {
      const r = x.r;
      if (!r || r.failed) return [x.job.key, 'failed: ' + (r ? r.failed : ''), '', '', ''];
      return [x.job.key, String(r.hits), show(r.perHour), r.events ? r.events + ' (' + round(r.hits / r.events, 3) + ' hits each)' : '-', String(r.disturbed)];
    });
    out.push(table(['Scene', 'Hits', 'Hits per hour', 'Events', 'Scans dropped by the shake guard'], rows));
    out.push('');
  }

  if (failures.length) {
    out.push('### Cells that did not run');
    out.push('');
    out.push('A cell does not run when the calibration session cannot be completed, which is what happens when the ball in that row does not reach the scan plane.');
    out.push('');
    for (const f of failures) out.push('- ' + f);
    out.push('');
  }
  return out.join('\n');
}

async function main() {
  const a = parseArgs(process.argv.slice(2));
  if (a.help) { console.log(fs.readFileSync(__filename, 'utf8').split('\n').slice(2, 32).map((l) => l.replace(/^\/\/ ?/, '')).join('\n')); return; }
  const jobs = plan(a);
  const started = Date.now();
  let last = 0;
  const results = await runJobs(jobs, a.jobs, (done, total, job, r) => {
    if (r && r.failed && !/^calibration/.test(r.failed)) process.stderr.write('\n' + job.part + ' ' + job.key + ' failed: ' + r.failed + '\n');
    if (Date.now() - last > 2000 || done === total) { last = Date.now(); process.stderr.write('\r' + done + ' / ' + total + ' cells, ' + Math.round((Date.now() - started) / 1000) + ' s '); }
  });
  process.stderr.write('\n');
  const text = report(a, jobs, results, (Date.now() - started) / 1000);
  console.log(text);
  if (a.json) fs.writeFileSync(a.json, JSON.stringify(jobs.map((j, i) => ({ part: j.part, key: j.key, p: j.p, result: results[i] })), null, 1));
  if (a.out) {
    const begin = '<!-- study:begin -->', end = '<!-- study:end -->';
    let doc = fs.existsSync(a.out) ? fs.readFileSync(a.out, 'utf8') : '';
    const i = doc.indexOf(begin), j = doc.indexOf(end);
    if (i >= 0 && j > i) doc = doc.slice(0, i + begin.length) + '\n' + text + '\n' + doc.slice(j);
    else doc = (doc ? doc + '\n' : '# Detection study\n\n') + begin + '\n' + text + '\n' + end + '\n';
    fs.mkdirSync(path.dirname(path.resolve(a.out)), { recursive: true });
    fs.writeFileSync(a.out, doc);
    process.stderr.write('written to ' + a.out + '\n');
  }
}

if (require.main === module) {
  if (process.argv[2] === '--worker') workerMain();
  else main().catch((e) => { console.error(e.message); process.exit(1); });
}

module.exports = { Stand, runThrows, score, summary, pool, wallError, throwCell, calibrationCell, quietCell, calibrationBall, looseSensor, ruleOffset,
  runJobs, plan, report, parseArgs, REGIONS, TABLE_REGIONS, DIAMETERS, SPEEDS, OFFSETS, VENUES };
