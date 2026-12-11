'use strict';
// A simulated PAVO sensor on a virtual wall. It stands in for the hardware: it produces the
// same 126-byte packets the real sensor sends, from a world with the LED wall, a floor, side
// structures, thrown balls, hands on calibration targets and people walking past.
//
// The default world is the venue as photographed: a 5 m x 2 m wall whose bottom edge is 0.4 m
// above a carpeted stage floor, the sensor on the black strip under the picture at the bottom
// centre looking up, a loudspeaker stack at each side edge and a dark canopy along the top
// edge. The earlier assumption (10 m x 4 m, sensor above the top edge looking down, a mall
// around it) is kept as { world: 'top10x4' } so the two can be compared.
//
// It is the independent ground truth for the detector, so it shares no code with it. The only
// project module used is pavo.js, for the packet layout.
//
// What is modelled, and what it rests on:
//   - packet layout, azimuth grid, packet and revolution timing: measured on a real recording;
//   - range noise of a few millimetres, the no-return rate and the intensity range: measured
//     on the same recording, at ranges up to 4 m only;
//   - beam footprint (15 x 2.5 mrad ellipse that rotates with azimuth) and the range limits per
//     reflectivity: from the vendor's manual and datasheet;
//   - how a beam that is only partly on an object behaves (mixed ranges, lost edges), ball
//     bounce and contact times, sensor shake, how a hand is held: ASSUMPTIONS. They are options
//     so a study can show how much the result depends on them.
// Nothing here has been compared with a real ball on a real wall.
//
// Coordinates
//   Wall frame, metres: X from the wall's left edge to the right (as the players see it),
//   Y from the top edge down, Z out of the wall towards the players. u = X/width, v = Y/height.
//   Sensor frame: the one pavo.toXY gives. +y is the front of the sensor (azimuth 180 deg).
//
// Time is a virtual clock in seconds that starts at 0. Every laser shot is evaluated at its own
// firing time, so a fast ball can pass between two visits of the beam.
//
// Use
//   const sim = new Simulator({ seed: 1, plane: { offset: 0.10 } });      // see DEFAULTS
//   const old = new Simulator({ world: 'top10x4' });                      // see WORLDS
//   const truth = sim.throwBall({ u: 0.4, v: 0.3, speed: 8, at: 1.0 });   // or throwRandom()
//   sim.run(2.0, (scan) => { ... });        // scans as pavo.Assembler builds them, plus scan.rev
//   truth.seen, truth.sightings             // which revolutions returned points from the ball
// or packet by packet, for a UDP sender or a recording:
//   while (sim.nextPacketTime() <= until) { const p = sim.nextPacket(); send(p.buf); }
// Other objects: hold() / release() a hand or probe, restBall(), walker(), option crowd.
// The same seed and the same calls give the same run, byte for byte.

const pavo = require('./pavo.js');

const DEG = Math.PI / 180;
const TAU = Math.PI * 2;

// Range at 90 % and at 10 % reflectivity, from the datasheet. The owner's model is not known.
const MODELS = {
  '10H': { r90: 10, r10: 5 },
  '20H': { r90: 20, r10: 8 },
  '30H': { r90: 30, r10: 10 },
};

// Beam presets.
//   long, short  full widths of the footprint ellipse in radians (150 x 25 mm at 10 m)
//   subRays      9: the footprint is sampled with nine rays; 1: an infinitely thin beam
//   mixWindow    surfaces closer together than this along the beam merge into one range
//   echo         when two separate surfaces both return enough light: which one is reported
//   edgeLoss     share of the beam that must lie on a surface for it to be reported at all
const BEAMS = {
  ideal: { long: 0, short: 0, subRays: 1, mixWindow: 0, echo: 'first', edgeLoss: 0 },
  normal: { long: 0.015, short: 0.0025, subRays: 9, mixWindow: 0.3, echo: 'first', edgeLoss: 0.15 },
  pessimistic: { long: 0.015, short: 0.0025, subRays: 9, mixWindow: 0.3, echo: 'strongest', edgeLoss: 0.7 },
};

const DEFAULTS = {
  seed: 1,
  world: 'stage',            // which entry of WORLDS the wall, sensor and background start from
  wall: {
    width: 5, height: 2,
    bottomAboveFloor: 0.4,   // the floor line lies this far below the wall's bottom edge
    frame: 0.03,             // the wall face extends this far past the pixel area
    reflect: 0.08,           // LED face: dark, and only ever seen at a grazing angle
    graze: 0.02,             // light that still comes back from the face at grazing incidence
  },
  plane: {
    offset: 0.10,            // distance of the scan plane from the wall face, at the sensor
    pitchDeg: 0,             // > 0: the plane moves away from the wall towards the bottom
    rollDeg: 0,              // > 0: the plane moves away from the wall towards the right
  },
  sensor: {
    mount: 'bottom',         // 'bottom': under the bottom edge looking up; 'top': above the top edge looking down
    x: null,                 // metres from the left edge; null = centre
    below: 0.18,             // mount 'bottom': metres below the bottom edge
    above: 0.25,             // mount 'top': metres above the top edge
    yawDeg: 0,               // > 0: the front swings away from straight at the wall (top: towards +X, bottom: towards -X)
    mirror: false,           // false: the sensor's top faces the players (top: sensor +x is wall +X,
                             // bottom: sensor +x is wall -X); true: the unit is the other way up
    model: '10H',            // or { r90, r10 }
    minRange: 0.09,
  },
  scanner: {
    revHz: 30.985,           // measured: 32.27 ms per revolution on the sensor clock
    pointsPerRev: 750,       // 750 = "30 Hz, merge 2" (0.48 deg); 1500 = merge 1 (0.24 deg)
    gridPhase: 72,           // first azimuth of a revolution, 0.01 deg; 'random' picks one
    gridDrift: 0,            // the grid moves by this many 0.01 deg per revolution (whole number)
    periodJitter: 0.002,     // spread of the revolution time (measured 0.06 ms of 32.27 ms)
    clockRate: 1,            // sensor clock seconds per true second
    clockStart: 1000000000,  // sensor clock at time 0, microseconds; it wraps at one hour
    tickJitter: 4,           // spread of the packet timestamp, microseconds
    startTurn: 0,            // where the rotor is at time 0, as a fraction of a revolution
  },
  beam: 'normal',
  noise: {
    range: 0.003,            // metres, at zero range
    rangePerMetre: 0.0004,   // growth with range (4 mm median at 2 to 4 m on the recording)
    dropout: 0.0006,         // chance that a good return is missing
    intensity: 0.8,          // spread of the intensity value
    spikes: 0,               // stray single short readings per second (cross-talk, insects)
  },
  // Sensor shake for a 15 cm foam ball landing at 10 m/s a metre or more from the sensor;
  // other impacts scale with size and speed. Amplitudes in degrees, decaying with time
  // constant tau. A ball landing on or right next to the sensor shakes it far more: the
  // amplitude is multiplied by 1 + near * exp(-(distance / nearRadius)^2). All of it is an
  // assumption: nobody has measured the real mount. 0 or false turns it off.
  shake: { yawDeg: 0.05, tiltDeg: 0.02, tau: 0.15, hz: 17, near: 6, nearRadius: 0.3 },
  background: 'stage',       // 'stage', 'mall', 'open' (floor only), 'none', or { segments: [...] }
  // The 'stage' background in numbers. Reflectivities are guesses from the photos.
  venue: {
    canopy: 0.04,            // reflectivity of the black canopy along the top edge; 0 = it never returns
    canopyAbove: 0.04,       // where the scan plane meets it, metres above the top edge
    floor: 0.2,              // dark grey carpet
    speakers: true,          // loudspeaker stack (subwoofer, pole, column) at each side edge
  },
  gravity: 9.81,
  crowd: 0,                  // people per minute walking through the plane beyond the wall edges
};

// Named starting points. A world only changes the defaults; options given to the Simulator
// still win.
//   stage     the venue as photographed (see the top of this file)
//   top10x4   the first assumption: a 10 m x 4 m wall reaching almost to the floor, the sensor
//             0.25 m above the top edge looking down, a shopping mall around it
const WORLDS = {
  stage: {},
  top10x4: {
    wall: { width: 10, height: 4, bottomAboveFloor: 0.1 },
    sensor: { mount: 'top' },
    background: 'mall',
    shake: { near: 0 },
  },
};

// ---------------------------------------------------------------------------------------
// Small helpers

// Seeded random numbers (mulberry32), so a run can be repeated exactly.
function makeRandom(seed) {
  let a = (Number(seed) >>> 0) || 0x9e3779b9;
  const next = () => {
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  let spare = 0;
  let hasSpare = false;
  next.gauss = () => {
    if (hasSpare) { hasSpare = false; return spare; }
    let u = 0;
    while (u < 1e-12) u = next();
    const r = Math.sqrt(-2 * Math.log(u));
    const a2 = TAU * next();
    spare = r * Math.sin(a2);
    hasSpare = true;
    return r * Math.cos(a2);
  };
  next.between = (lo, hi) => lo + (hi - lo) * next();
  return next;
}

function isObject(v) {
  return v !== null && typeof v === 'object' && !Array.isArray(v);
}

// Defaults overlaid with the caller's options, one level deep.
function withDefaults(defaults, options) {
  const out = {};
  const given = options || {};
  for (const key of Object.keys(defaults)) {
    const d = defaults[key];
    const g = given[key];
    if (isObject(d) && isObject(g)) out[key] = Object.assign({}, d, g);
    else if (g !== undefined) out[key] = isObject(g) ? Object.assign({}, g) : g;
    else out[key] = isObject(d) ? Object.assign({}, d) : d;
  }
  return out;
}

// A value, or a random one from [lo, hi].
function pick(value, rnd) {
  return Array.isArray(value) ? rnd.between(value[0], value[1]) : value;
}

// ---------------------------------------------------------------------------------------
// Ray casting. Every function returns the distance along the ray (Infinity for a miss) and
// leaves the cosine of the angle of incidence in HIT_COS: a surface seen at a slant sends
// less light back.

let HIT_COS = 0;

function raySphere(ox, oy, oz, dx, dy, dz, cx, cy, cz, R) {
  const lx = cx - ox, ly = cy - oy, lz = cz - oz;
  const away2 = lx * lx + ly * ly + lz * lz;
  // The ray starts inside the sphere (a ball pressed on the sensor): everything is covered.
  if (away2 < R * R) { HIT_COS = 1; return 1e-4; }
  const along = lx * dx + ly * dy + lz * dz;              // to the point of closest approach
  const half2 = R * R - (away2 - along * along);
  if (half2 <= 0 || along <= 0) return Infinity;
  const half = Math.sqrt(half2);
  const t = along - half;
  if (t <= 0) return Infinity;
  HIT_COS = half / R;
  return t;
}

// Cylinder from point a along the unit axis u for length L. flat: closed with discs
// (a tube end, a pole); otherwise the ends are open and the caller adds spheres (a capsule).
function rayCylinder(ox, oy, oz, dx, dy, dz, ax, ay, az, ux, uy, uz, L, R, flat) {
  const wx = ox - ax, wy = oy - ay, wz = oz - az;
  const dPar = dx * ux + dy * uy + dz * uz;
  const wPar = wx * ux + wy * uy + wz * uz;
  const px = dx - dPar * ux, py = dy - dPar * uy, pz = dz - dPar * uz;
  const qx = wx - wPar * ux, qy = wy - wPar * uy, qz = wz - wPar * uz;
  let best = Infinity;
  let cos = 0;
  const A = px * px + py * py + pz * pz;
  if (A > 1e-12) {
    const B = px * qx + py * qy + pz * qz;
    const C = qx * qx + qy * qy + qz * qz - R * R;
    const disc = B * B - A * C;
    if (disc > 0) {
      const t = (-B - Math.sqrt(disc)) / A;
      const h = wPar + t * dPar;
      if (t > 0 && h >= 0 && h <= L) {
        best = t;
        cos = Math.abs((qx + t * px) * dx + (qy + t * py) * dy + (qz + t * pz) * dz) / R;
      }
    }
  }
  if (flat && Math.abs(dPar) > 1e-9) {
    for (let end = 0; end < 2; end++) {
      const t = ((end ? L : 0) - wPar) / dPar;
      if (t <= 0 || t >= best) continue;
      const rx = qx + t * px, ry = qy + t * py, rz = qz + t * pz;
      if (rx * rx + ry * ry + rz * rz <= R * R) { best = t; cos = Math.abs(dPar); }
    }
  }
  if (best < Infinity) HIT_COS = cos;
  return best;
}

// Box with sides along the wall axes.
function rayBox(ox, oy, oz, dx, dy, dz, x0, y0, z0, x1, y1, z1) {
  let tNear = -Infinity, tFar = Infinity, cos = 0;
  if (Math.abs(dx) < 1e-12) { if (ox < x0 || ox > x1) return Infinity; } else {
    let a = (x0 - ox) / dx, b = (x1 - ox) / dx;
    if (a > b) { const s = a; a = b; b = s; }
    if (a > tNear) { tNear = a; cos = Math.abs(dx); }
    if (b < tFar) tFar = b;
  }
  if (Math.abs(dy) < 1e-12) { if (oy < y0 || oy > y1) return Infinity; } else {
    let a = (y0 - oy) / dy, b = (y1 - oy) / dy;
    if (a > b) { const s = a; a = b; b = s; }
    if (a > tNear) { tNear = a; cos = Math.abs(dy); }
    if (b < tFar) tFar = b;
  }
  if (Math.abs(dz) < 1e-12) { if (oz < z0 || oz > z1) return Infinity; } else {
    let a = (z0 - oz) / dz, b = (z1 - oz) / dz;
    if (a > b) { const s = a; a = b; b = s; }
    if (a > tNear) { tNear = a; cos = Math.abs(dz); }
    if (b < tFar) tFar = b;
  }
  if (tNear > tFar || tNear <= 0) return Infinity;
  HIT_COS = cos;
  return tNear;
}

// ---------------------------------------------------------------------------------------
// Static background: line segments in the wall's XY plane. Each stands for a surface that runs
// straight out from the wall (the floor, a pillar, a shop front), so it looks the same wherever
// the scan plane cuts it.

function seg(ax, ay, bx, by, reflect, name) {
  const len = Math.hypot(bx - ax, by - ay);
  return { ax, ay, ex: bx - ax, ey: by - ay, nx: -(by - ay) / len, ny: (bx - ax) / len, reflect, name };
}

function rect(x0, y0, x1, y1, reflect, name) {
  return [seg(x0, y0, x1, y0, reflect, name), seg(x1, y0, x1, y1, reflect, name),
    seg(x1, y1, x0, y1, reflect, name), seg(x0, y1, x0, y0, reflect, name)];
}

// A plausible mall around the wall: a pillar hard against the left edge, the right side open
// to a walkway with a bench and a far shop front (partly glass, which returns nothing), and a
// ceiling with an opening. Fixed, not random, so tests see the same scene every time.
function mallBackground(W, H, floorY) {
  const list = [];
  list.push(seg(-14, floorY, W + 14, floorY, 0.5, 'floor'));
  list.push(...rect(-0.5, -0.8, -0.3, floorY, 0.45, 'left pillar'));
  list.push(seg(-9, -3.2, W + 1.0, -3.2, 0.6, 'ceiling'));
  list.push(seg(W + 4.0, -3.2, W + 9, -3.2, 0.6, 'ceiling'));          // opening from W+1 to W+4
  list.push(seg(-7.5, -3.2, -7.5, floorY, 0.4, 'left wall'));
  list.push(...rect(W + 2.2, floorY - 0.45, W + 3.6, floorY, 0.35, 'bench'));
  list.push(seg(W + 6.5, -3.2, W + 6.5, floorY - 2.6, 0.4, 'shop front'));
  list.push(seg(W + 6.5, floorY - 2.6, W + 6.5, floorY - 0.5, 0.02, 'shop glass'));
  list.push(seg(W + 6.5, floorY - 0.5, W + 6.5, floorY, 0.4, 'shop front'));
  return list;
}

// The venue from the owner's photos, as the scan plane a few centimetres in front of the wall
// cuts it. Looking up from the bottom centre the sensor sees:
//   - the stage floor 0.4 m under the picture (it is only 0.2 m under the sensor, so it fills
//     everything below the horizontal);
//   - at each side edge a loudspeaker stack: a subwoofer on the floor whose top is level with
//     the bottom of the picture, a thin pole, and a column speaker up to 1.6 m;
//   - past the left stack a wall with an equipment rack behind glass (the glass returns
//     nothing); past the right stack a wall panel that ends 0.9 m above the picture's bottom
//     edge, with the open venue behind it: a far wall, and people walking by;
//   - along the top edge the black canopy. It is dark and seen at a slant towards the
//     corners, so with the short-range sensor model its returns come and go there.
// Sizes are read off the photos to about 10 cm. Fixed, not random, so tests see one scene.
function stageBackground(W, H, floorY, venue) {
  const v = Object.assign({}, DEFAULTS.venue, venue);
  const list = [];
  const side = 1.0;                                    // the stage is a metre wider than the wall each side
  list.push(seg(-side, floorY, W + side, floorY, v.floor, 'stage floor'));
  if (v.speakers) {
    list.push(...rect(-0.62, H - 0.02, -0.02, floorY, 0.08, 'left subwoofer'));
    list.push(...rect(-0.34, H - 0.75, -0.30, H - 0.02, 0.3, 'left pole'));
    list.push(...rect(-0.39, H - 1.6, -0.25, H - 0.75, 0.08, 'left column speaker'));
    list.push(...rect(W + 0.02, H - 0.02, W + 0.62, floorY, 0.08, 'right subwoofer'));
    list.push(...rect(W + 0.30, H - 0.75, W + 0.34, H - 0.02, 0.3, 'right pole'));
    list.push(...rect(W + 0.25, H - 1.6, W + 0.39, H - 0.75, 0.08, 'right column speaker'));
  }
  const top = -v.canopyAbove;
  if (v.canopy > 0) list.push(seg(-side, top, W + side, top, v.canopy, 'canopy'));
  list.push(seg(-side, top, -side, H - 1.3, 0.4, 'left wall'));
  list.push(seg(-side, H - 1.3, -side, H - 0.3, 0.02, 'rack glass'));
  list.push(seg(-side, H - 0.3, -side, floorY, 0.4, 'left wall'));
  list.push(seg(W + side, top, W + side, H - 0.9, 0.4, 'right panel'));
  list.push(seg(W + side, floorY, W + side, floorY + 0.3, 0.3, 'stage side'));
  list.push(seg(W + side, floorY + 0.3, W + 7, floorY + 0.3, 0.3, 'venue floor'));
  list.push(seg(W + 5.5, top, W + 5.5, floorY + 0.3, 0.4, 'far wall'));
  return list;
}

function buildBackground(option, W, H, floorY, venue) {
  if (option === 'none' || option === false || option === null) return [];
  if (option === 'open') return [seg(-14, floorY, W + 14, floorY, 0.5, 'floor')];
  if (option === 'stage' || option === undefined) return stageBackground(W, H, floorY, venue);
  if (option === 'mall') return mallBackground(W, H, floorY);
  if (isObject(option) && Array.isArray(option.segments)) {
    return option.segments.map((s) => seg(s.ax, s.ay, s.bx, s.by, s.reflect === undefined ? 0.5 : s.reflect, s.name || 'custom'));
  }
  throw new Error('unknown background: ' + JSON.stringify(option));
}

// ---------------------------------------------------------------------------------------
// Sensor pose: where the sensor sits and which way its axes point, in wall coordinates.

function makePose() {
  return { sx: 0, sy: 0, sz: 0, fx: 0, fy: 0, fz: 0, xx: 0, xy: 0, xz: 0, nx: 0, ny: 0, nz: 1 };
}

// f* is the sensor's front (+y), x* its +x axis, n* the normal of the scan plane.
function setPose(p, sx, sy, sz, yaw, pitch, roll, mirror) {
  // Plane axes: "across" follows the wall's X with the roll, "down" follows Y with the pitch.
  const ax = Math.cos(roll), az = Math.sin(roll);
  let bx = 0, by = Math.cos(pitch), bz = Math.sin(pitch);
  const dot = bz * az;                                  // make "down" square to "across"
  bx -= dot * ax; bz -= dot * az;
  const bl = Math.hypot(bx, by, bz);
  bx /= bl; by /= bl; bz /= bl;
  p.sx = sx; p.sy = sy; p.sz = sz;
  p.nx = -az * by; p.ny = az * bx - ax * bz; p.nz = ax * by;   // across x down
  const c = Math.cos(yaw), s = Math.sin(yaw), m = mirror ? -1 : 1;
  p.fx = s * ax + c * bx; p.fy = c * by; p.fz = s * az + c * bz;
  p.xx = m * (c * ax - s * bx); p.xy = m * (-s * by); p.xz = m * (c * az - s * bz);
  return p;
}

// ---------------------------------------------------------------------------------------
// Moving objects. Each one offers:
//   t0, t1           when it can be in the beam at all
//   centre(t, out)   a point and out.r: a sphere that contains it at time t
//   place(t)         move to time t
//   cast(...)        nearest hit of a ray; reflectivity times cos(incidence) is left in HIT_Q
//   seen(...)        the simulator reports every laser point that landed on it

let HIT_Q = 0;

// Path of a thrown ball's centre: flight in, a short squash against the wall, flight out,
// floor bounces, then rolling to rest. Pieces of constant acceleration, so every position is
// exact for its time.
function buildBallPath(c) {
  const pieces = [];
  const press = Math.min(Math.abs(c.vz) * c.contact / Math.PI, 0.35 * c.R);
  pieces.push({ kind: 'in', t0: -Infinity, t1: c.tc });
  pieces.push({ kind: 'press', t0: c.tc, t1: c.tc + c.contact, press });
  // Sliding along the wall slows from full speed to `keep` during the contact.
  const slide = 0.5 * (1 + c.keep) * c.contact;
  let t = c.tc + c.contact;
  let p = [c.x + c.vx * slide, c.y + c.vy * slide, c.R];
  let v = [c.keep * c.vx, c.keep * c.vy, c.restitution * Math.abs(c.vz)];
  const floorAt = c.floorY - c.R;
  for (let bounce = 0; bounce < 12; bounce++) {
    // Time until the ball's underside reaches the floor.
    let fall = Infinity;
    if (c.g > 0) fall = (-v[1] + Math.sqrt(Math.max(0, v[1] * v[1] + 2 * c.g * (floorAt - p[1])))) / c.g;
    else if (v[1] > 0) fall = (floorAt - p[1]) / v[1];
    pieces.push({ kind: 'fly', t0: t, t1: t + fall, p, v });
    if (fall === Infinity) break;
    const down = v[1] + c.g * fall;
    p = [p[0] + v[0] * fall, floorAt, p[2] + v[2] * fall];
    t += fall;
    const up = c.floorRestitution * down;
    if (up < 0.6 || bounce === 11) {
      // Too slow to leave the floor again: roll until friction stops it.
      const vx = 0.8 * v[0], vz = 0.8 * v[2];
      const speed = Math.hypot(vx, vz);
      const time = speed / 2;
      pieces.push({ kind: 'roll', t0: t, t1: t + time, p, v: [vx, 0, vz], time });
      const end = [p[0] + vx * time / 2, floorAt, p[2] + vz * time / 2];
      pieces.push({ kind: 'rest', t0: t + time, t1: Infinity, p: end });
      break;
    }
    v = [0.8 * v[0], -up, 0.8 * v[2]];
  }
  return pieces;
}

class Ball {
  constructor(sim, c, truth) {
    this.kind = 'throw';
    this.sim = sim;
    this.c = c;
    this.truth = truth;
    this.R = c.R;
    this.reflect = c.reflect;
    this.pieces = buildBallPath(c);
    this._i = 0;
    this.cx = 0; this.cy = 0; this.cz = 0;
    this.t0 = c.tc - 1.5 / Math.abs(c.vz);
    this.t1 = Infinity;
    this.reach = c.R;
    this.speed = c.speed;
  }

  position(t, out) {
    const pieces = this.pieces;
    let i = this._i;
    if (i >= pieces.length || t < pieces[i].t0) i = 0;
    while (i + 1 < pieces.length && t >= pieces[i].t1) i++;
    this._i = i;
    const pc = pieces[i];
    const c = this.c;
    const o = out || {};
    if (pc.kind === 'in') {
      const s = t - c.tc;
      o.x = c.x + c.vx * s; o.y = c.y + c.vy * s + 0.5 * c.g * s * s; o.z = c.R + c.vz * s;
    } else if (pc.kind === 'press') {
      const s = (t - c.tc) / c.contact;
      const slide = (s - 0.5 * (1 - c.keep) * s * s) * c.contact;
      o.x = c.x + c.vx * slide; o.y = c.y + c.vy * slide; o.z = c.R - pc.press * Math.sin(Math.PI * s);
    } else if (pc.kind === 'fly') {
      const s = t - pc.t0;
      o.x = pc.p[0] + pc.v[0] * s; o.y = pc.p[1] + pc.v[1] * s + 0.5 * c.g * s * s; o.z = pc.p[2] + pc.v[2] * s;
    } else if (pc.kind === 'roll') {
      const s = Math.min(t - pc.t0, pc.time);
      const f = s - 0.5 * s * s / (pc.time || 1);        // slowing evenly to a stop
      o.x = pc.p[0] + pc.v[0] * f; o.y = pc.p[1]; o.z = pc.p[2] + pc.v[2] * f;
    } else {
      o.x = pc.p[0]; o.y = pc.p[1]; o.z = pc.p[2];
    }
    return o;
  }

  centre(t, out) { this.position(t, out); out.r = this.R; return out; }

  place(t) { this.position(t, TMP); this.cx = TMP.x; this.cy = TMP.y; this.cz = TMP.z; }

  cast(ox, oy, oz, dx, dy, dz) {
    const t = raySphere(ox, oy, oz, dx, dy, dz, this.cx, this.cy, this.cz, this.R);
    if (t < Infinity) HIT_Q = this.reflect * HIT_COS;
    return t;
  }
}

const TMP = { x: 0, y: 0, z: 0, r: 0 };

// A person's hand or a probe held on a wall point. Shapes are in local coordinates: origin at
// the wall point, y down the wall, z out of it.
//   ball      sphere pressed on the wall by a flat palm behind it, or on the end of a stick
//   cylinder  a tube or foam roller held end-on by its far end
//   fist      knuckles on the wall, forearm behind
//   hand      flat palm on the wall. With the plane 6 to 10 cm out the palm (3 cm thick) is not
//             in the plane at all and the sensor sees the wrist or forearm instead.
function probeShapes(kind, D, o) {
  const R = D / 2;
  const side = o.from === 'above' ? -1 : 1;             // where the arm comes from
  const el = (o.armAngleDeg === undefined ? (kind === 'hand' ? 50 : 80) : o.armAngleDeg) * DEG;
  const armY = side * Math.cos(el), armZ = Math.sin(el);
  const skin = 0.5;
  const shapes = [];
  const forearm = (y, z, r) => shapes.push({ type: 'capsule', ax: 0, ay: y, az: z, ux: 0, uy: armY, uz: armZ, L: 0.28, R: r, reflect: skin });
  if (kind === 'ball') {
    shapes.push({ type: 'sphere', x: 0, y: 0, z: R, R, reflect: o.reflect });
    if (o.holder === 'stick') {
      shapes.push({ type: 'capsule', ax: 0, ay: 0, az: D, ux: 0, uy: armY, uz: armZ, L: 0.6, R: 0.012, reflect: 0.4 });
    } else {
      shapes.push({ type: 'box', x0: -0.045, y0: -0.09, z0: D, x1: 0.045, y1: 0.09, z1: D + 0.03, reflect: skin });
      forearm(side * 0.08, D + 0.03, 0.028);
    }
  } else if (kind === 'cylinder') {
    // Held roughly square to the wall; tiltDeg is how far off.
    const tilt = (o.tiltDeg || 0) * DEG, dir = o.tiltDir || 0;
    const ux = Math.sin(tilt) * Math.cos(dir), uy = Math.sin(tilt) * Math.sin(dir), uz = Math.cos(tilt);
    const L = o.length || 0.35;
    shapes.push({ type: 'cylinder', ax: 0, ay: 0, az: 0, ux, uy, uz, L, R, reflect: o.reflect });
    shapes.push({ type: 'sphere', x: ux * (L + 0.03), y: uy * (L + 0.03), z: uz * (L + 0.03), R: 0.05, reflect: skin });
  } else if (kind === 'fist') {
    shapes.push({ type: 'box', x0: -0.0425, y0: -0.03, z0: 0, x1: 0.0425, y1: 0.03, z1: 0.095, reflect: skin });
    forearm(0, 0.095, 0.03);
  } else if (kind === 'hand') {
    // Palm centre on the target, fingers pointing away from the arm; wrist crease 8 cm from the centre.
    const y0 = side > 0 ? -0.105 : -0.08, y1 = side > 0 ? 0.08 : 0.105;
    shapes.push({ type: 'box', x0: -0.0425, y0, z0: 0, x1: 0.0425, y1, z1: 0.03, reflect: skin });
    forearm(side * 0.08, 0.025, 0.028);
  } else {
    throw new Error('unknown probe: ' + kind + ' (use ball, cylinder, fist or hand)');
  }
  return shapes;
}

class Rig {
  constructor(sim, kind, shapes, anchor, o, truth) {
    this.kind = kind;
    this.sim = sim;
    this.shapes = shapes;
    this.truth = truth;
    this.ax = anchor.x; this.ay = anchor.y; this.az = anchor.z || 0;
    this.vx = o.vx || 0; this.vz = o.vz || 0;           // steady walk (people); 0 for a hand
    this.t0 = o.t0;
    this.t1 = o.t1;
    this.tRef = o.t0;
    this.arrive = o.arrive || 0;                         // seconds to come in from `away`
    this.leave = o.leave || 0;
    this.away = o.away || 0;                             // metres out from the wall before and after
    this.reach = o.reach;
    this.speed = Math.hypot(this.vx, this.vz) + (this.arrive ? this.away / this.arrive : 0);
    // Tremor: a few slow sine waves per axis, amplitudes adding up to about `tremor`.
    this.waves = [];
    const amp = o.tremor || 0;
    if (amp > 0) {
      const rnd = sim._rndWorld;
      for (let i = 0; i < 3; i++) {
        this.waves.push({ ax: amp * rnd.between(0.2, 0.6), ay: amp * rnd.between(0.2, 0.6), az: amp * rnd.between(0.1, 0.3),
          w: TAU * rnd.between(0.5, 3.5), px: rnd.between(0, TAU), py: rnd.between(0, TAU), pz: rnd.between(0, TAU) });
      }
    }
    this.ox = 0; this.oy = 0; this.oz = 0;
  }

  offset(t, out) {
    let x = this.ax + this.vx * (t - this.tRef), y = this.ay, z = this.az + this.vz * (t - this.tRef);
    for (const w of this.waves) {
      x += w.ax * Math.sin(w.w * t + w.px); y += w.ay * Math.sin(w.w * t + w.py); z += Math.abs(w.az * Math.sin(w.w * t + w.pz));
    }
    if (this.away > 0) {
      // Coming in and going out happen along the wall's normal, slowing towards the wall.
      let k = 0;
      if (this.arrive > 0 && t < this.t0 + this.arrive) k = 1 - (t - this.t0) / this.arrive;
      else if (this.leave > 0 && t > this.t1 - this.leave) k = 1 - (this.t1 - t) / this.leave;
      if (k > 0) z += this.away * k * k;
    }
    out.x = x; out.y = y; out.z = z;
    return out;
  }

  centre(t, out) { this.offset(t, out); out.r = this.reach; return out; }

  place(t) { this.offset(t, TMP); this.ox = TMP.x; this.oy = TMP.y; this.oz = TMP.z; }

  cast(ox, oy, oz, dx, dy, dz) {
    ox -= this.ox; oy -= this.oy; oz -= this.oz;
    let best = Infinity;
    let q = 0;
    for (const s of this.shapes) {
      let t = Infinity;
      if (s.type === 'sphere') t = raySphere(ox, oy, oz, dx, dy, dz, s.x, s.y, s.z, s.R);
      else if (s.type === 'box') t = rayBox(ox, oy, oz, dx, dy, dz, s.x0, s.y0, s.z0, s.x1, s.y1, s.z1);
      else {
        t = rayCylinder(ox, oy, oz, dx, dy, dz, s.ax, s.ay, s.az, s.ux, s.uy, s.uz, s.L, s.R, s.type === 'cylinder');
        if (s.type === 'capsule') {
          let cos = HIT_COS;
          const a = raySphere(ox, oy, oz, dx, dy, dz, s.ax, s.ay, s.az, s.R);
          if (a < t) { t = a; cos = HIT_COS; }
          const b = raySphere(ox, oy, oz, dx, dy, dz, s.ax + s.ux * s.L, s.ay + s.uy * s.L, s.az + s.uz * s.L, s.R);
          if (b < t) { t = b; cos = HIT_COS; }
          HIT_COS = cos;
        }
      }
      if (t < best) { best = t; q = s.reflect * HIT_COS; }
    }
    if (best < Infinity) HIT_Q = q;
    return best;
  }
}

// ---------------------------------------------------------------------------------------

class Simulator {
  constructor(options) {
    const worldName = (options && options.world) || DEFAULTS.world;
    const world = WORLDS[worldName];
    if (!world) throw new Error('unknown world: ' + worldName + ' (use ' + Object.keys(WORLDS).join(' or ') + ')');
    const o = this.options = withDefaults(withDefaults(DEFAULTS, world), options);
    o.world = worldName;
    this.seed = o.seed;
    // Separate streams, so adding a throw does not change the measurement noise of the scene.
    this._rndNoise = makeRandom(o.seed * 7919 + 1);
    this._rndWorld = makeRandom(o.seed * 104729 + 2);
    this._rndTime = makeRandom(o.seed * 1299709 + 3);
    this._rndCrowd = makeRandom(o.seed * 15485863 + 4);

    this.W = o.wall.width;
    this.H = o.wall.height;
    this.floorY = this.H + o.wall.bottomAboveFloor;

    const beam = typeof o.beam === 'string' ? BEAMS[o.beam] : o.beam;
    if (!beam) throw new Error('unknown beam: ' + o.beam + ' (use ideal, normal or pessimistic)');
    this.beam = Object.assign({}, BEAMS.normal, beam);
    this._setBeamPattern();

    const model = typeof o.sensor.model === 'string' ? MODELS[o.sensor.model] : o.sensor.model;
    if (!model) throw new Error('unknown sensor model: ' + o.sensor.model);
    // Longest range for reflectivity rho: A * rho^p, through the two datasheet points.
    this._rangeP = Math.log(model.r90 / model.r10) / Math.log(9);
    this._rangeA = model.r90 / Math.pow(0.9, this._rangeP);

    this.noise = o.noise === false || o.noise === 'none'
      ? { range: 0, rangePerMetre: 0, dropout: 0, intensity: 0, spikes: 0 }
      : Object.assign({}, DEFAULTS.noise, o.noise);
    this.shake = o.shake ? Object.assign({}, DEFAULTS.shake, world.shake, o.shake === true ? {} : o.shake) : null;

    // Pose. A sensor under the wall is the same unit turned half a turn in its own plane.
    if (o.sensor.mount !== 'top' && o.sensor.mount !== 'bottom') throw new Error('unknown sensor mount: ' + o.sensor.mount + ' (use bottom or top)');
    this.mount = o.sensor.mount;
    const bottom = this.mount === 'bottom';
    this._yaw = o.sensor.yawDeg * DEG + (bottom ? Math.PI : 0);
    this._pitch = o.plane.pitchDeg * DEG;
    this._roll = o.plane.rollDeg * DEG;
    this._mirror = !!o.sensor.mirror;
    const sx = o.sensor.x === null || o.sensor.x === undefined ? this.W / 2 : o.sensor.x;
    const sy = bottom ? this.H + o.sensor.below : -o.sensor.above;
    this._pose = setPose(makePose(), sx, sy, o.plane.offset, this._yaw, this._pitch, this._roll, this._mirror);
    this._shaken = makePose();
    this._shakes = [];

    this.segments = buildBackground(o.background, this.W, this.H, this.floorY, o.venue);
    // Where passers-by cross the plane: beyond the wall edges, as X ranges left and right.
    // On the stage the left side is a narrow gap between the speakers and the rack; the
    // right side is open to the venue.
    this._crowdZones = o.background === 'stage'
      ? { left: [-0.95, -0.75], right: [this.W + 0.75, this.W + 3], leftShare: 0.2 }
      : { left: [-3, -0.9], right: [this.W + 0.6, this.W + 3], leftShare: 0.5 };
    this._static = new Map();     // per azimuth: what the empty scene returns
    this._scratch = this._newEntry();

    // Scanner timing. All azimuths are whole 0.01 deg, like the sensor's.
    const sc = o.scanner;
    this.N = sc.pointsPerRev;
    this.step = 36000 / this.N;
    if (!Number.isInteger(this.step) || this.N % 2) throw new Error('pointsPerRev must divide 36000 into whole steps (750, 1500, ...)');
    this._period = 1 / sc.revHz;
    this._phase0 = sc.gridPhase === 'random' ? Math.floor(this._rndTime() * 2 * this.step) : sc.gridPhase;
    this._clockStart = sc.clockStart === 'random' ? Math.floor(this._rndTime() * pavo.CLOCK_WRAP) : sc.clockStart;
    if (!Number.isInteger(this._phase0) || !Number.isInteger(sc.gridDrift)) throw new Error('gridPhase and gridDrift are whole hundredths of a degree');
    // The rotor angle of the next laser point, 0.01 deg, counted on without wrapping. A
    // revolution runs from one pass of azimuth 0 to the next, always inside the blind sector.
    this._theta = this._phase0 + 2 * this.step * Math.round((sc.startTurn % 1) * this.N / 2);
    this._count = 0;              // laser points fired so far
    this._slip = 0;               // grid drift waiting for the next firing
    this.rev = -1;                // revolution being measured
    this._revStart = 0;
    this._revPeriod = this._period;
    this._nextRevStart = -(this._theta / 36000) * this._period;    // the first point fires at time 0
    this.time = 0;                // firing time of the last point generated
    this.packets = 0;

    this.objects = [];
    this._live = [];              // objects that can be in the beam during this revolution
    this._cands = [];
    this.truth = [];
    this._nextId = 1;
    this._crowdNext = o.crowd > 0 ? this._rndCrowd.between(0, 60 / o.crowd) : Infinity;

    this._assembler = new pavo.Assembler();
    this._pkt = { firingAz: new Uint16Array(pavo.FIRINGS), az: new Uint16Array(pavo.POINTS),
      dist: new Float64Array(pavo.POINTS), intensity: new Uint8Array(pavo.POINTS), ticks: 0 };
    this._times = new Float64Array(pavo.POINTS);
    this._outD = 0;
    this._outI = 0;
  }

  // ----- geometry for callers (and for building ground truth)

  uvToWall(u, v) { return { x: u * this.W, y: v * this.H }; }

  // Distance of the scan plane from the wall face over wall point (x, y).
  planeOffsetAt(x, y) {
    const p = this._pose;
    return p.sz - ((x - p.sx) * p.nx + (y - p.sy) * p.ny) / p.nz;
  }

  // Where the sensor (without noise) sees something that is in the plane over wall point (x, y).
  wallToSensor(x, y) {
    const p = this._pose;
    const dx = x - p.sx, dy = y - p.sy, dz = this.planeOffsetAt(x, y) - p.sz;
    const sx = dx * p.xx + dy * p.xy + dz * p.xz;
    const sy = dx * p.fx + dy * p.fy + dz * p.fz;
    const polar = pavo.fromXY(sx, sy);
    return { x: sx, y: sy, az: polar.az, dist: polar.dist };
  }

  // The wall point under a sensor-frame point.
  sensorToWall(sx, sy) {
    const p = this._pose;
    const x = p.sx + sx * p.xx + sy * p.fx, y = p.sy + sx * p.xy + sy * p.fy, z = p.sz + sx * p.xz + sy * p.fz;
    return { x, y, z, u: x / this.W, v: y / this.H };
  }

  // The next time the beam points at azimuth az (0.01 deg), at or after time `after`.
  // Exact for revolutions already started; later ones assume the nominal period.
  nextVisit(az, after) {
    if (this.rev < 0) this._startRev();
    const frac = (((az % 36000) + 36000) % 36000) / 36000;
    let t = this._revStart + frac * this._revPeriod;
    if (t < after) t = this._nextRevStart + frac * this._period;
    while (t < after) t += this._period;
    return t;
  }

  // ----- objects

  _add(object) {
    this.objects.push(object);
    if (this.rev >= 0) this._window(object);
    return object;
  }

  _id() { return this._nextId++; }

  _wallPoint(o) {
    if (o.x !== undefined && o.y !== undefined) return { x: o.x, y: o.y };
    if (o.u !== undefined && o.v !== undefined) return this.uvToWall(o.u, o.v);
    throw new Error('give a wall point as u,v (0..1) or x,y (metres)');
  }

  // Throw a ball that first touches the wall at the given point.
  //   u, v or x, y   impact point
  //   at             time of first contact (default: 0.3 s from now)
  //   speed          m/s at impact (default 8)
  //   angleH, angleV direction at impact in degrees off the wall's normal: angleH > 0 means the
  //                  ball travels towards +X, angleV > 0 means it is coming down
  //   diameter (0.15), restitution (0.5), contact: seconds on the wall (0.010),
  //   keep: share of the sliding speed kept (0.7), reflect (0.8), floorRestitution (0.5)
  // Returns the ground-truth record; its `sightings` fill in as the simulation runs.
  throwBall(o) {
    o = o || {};
    const at = this._wallPoint(o);
    const speed = o.speed === undefined ? 8 : o.speed;
    const aH = (o.angleH || 0) * DEG, aV = (o.angleV || 0) * DEG;
    const D = o.diameter === undefined ? 0.15 : o.diameter;
    const c = {
      tc: o.at === undefined ? this.time + 0.3 : o.at,
      x: at.x, y: at.y, R: D / 2, speed,
      vx: speed * Math.sin(aH) * Math.cos(aV), vy: speed * Math.sin(aV), vz: -speed * Math.cos(aH) * Math.cos(aV),
      restitution: o.restitution === undefined ? 0.5 : o.restitution,
      contact: o.contact === undefined ? 0.010 : o.contact,
      keep: o.keep === undefined ? 0.7 : o.keep,
      reflect: o.reflect === undefined ? 0.8 : o.reflect,
      floorRestitution: o.floorRestitution === undefined ? 0.5 : o.floorRestitution,
      g: this.options.gravity, floorY: this.floorY,
    };
    if (!(c.vz < 0)) throw new Error('the ball must travel towards the wall');
    const truth = {
      id: this._id(), kind: 'throw',
      tContact: c.tc, x: at.x, y: at.y, u: at.x / this.W, v: at.y / this.H,
      diameter: D, speed, angleH: o.angleH || 0, angleV: o.angleV || 0,
      restitution: c.restitution, contactTime: c.contact, reflect: c.reflect,
      planeOffset: this.planeOffsetAt(at.x, at.y),
      inPlane: [],          // [from, to] times when the ball cuts the (thin) plane
      dwell: 0,             // how long of that around the wall contact, seconds
      beamVisits: 0,        // laser points whose footprint touched the ball
      sightings: [],        // one entry per revolution that returned points from the ball
      seen: false,
      resting: null,        // where it ended up, if it stayed in the plane
    };
    const ball = new Ball(this, c, truth);
    this._surveyBall(ball);
    if (this.shake) {
      // The sensor is in the firing line: an impact on or beside it shakes it much harder.
      const away = Math.hypot(at.x - this._pose.sx, at.y - this._pose.sy);
      const near = this.shake.near > 0 ? 1 + this.shake.near * Math.exp(-Math.pow(away / this.shake.nearRadius, 2)) : 1;
      this._addShake(c.tc + c.contact / 2, Math.min(4, Math.pow(D / 0.15, 3) * Math.abs(c.vz) / 10) * near);
    }
    this.truth.push(truth);
    this._add(ball);
    return truth;
  }

  // A random throw for studies. Every entry may be a value or a [low, high] range.
  //   speed [4, 25], diameter 0.15, incidence [0, 40] degrees off the normal in a random
  //   direction, restitution [0.3, 0.7], contact [0.004, 0.015], u [0.02, 0.98], v [0.02, 0.98]
  throwRandom(o) {
    o = o || {};
    const rnd = this._rndWorld;
    const incidence = pick(o.incidence === undefined ? [0, 40] : o.incidence, rnd) * DEG;
    const around = rnd.between(0, TAU);
    // Split the tilt off the normal into its two components.
    const tx = Math.sin(incidence) * Math.cos(around), ty = Math.sin(incidence) * Math.sin(around), tz = Math.cos(incidence);
    return this.throwBall({
      u: pick(o.u === undefined ? [0.02, 0.98] : o.u, rnd),
      v: pick(o.v === undefined ? [0.02, 0.98] : o.v, rnd),
      at: o.at,
      speed: pick(o.speed === undefined ? [4, 25] : o.speed, rnd),
      angleV: Math.asin(ty) / DEG,
      angleH: Math.atan2(tx, tz) / DEG,
      diameter: pick(o.diameter === undefined ? 0.15 : o.diameter, rnd),
      restitution: pick(o.restitution === undefined ? [0.3, 0.7] : o.restitution, rnd),
      contact: pick(o.contact === undefined ? [0.004, 0.015] : o.contact, rnd),
      reflect: o.reflect, keep: o.keep, floorRestitution: o.floorRestitution,
    });
  }

  // Walk along the ball's path once: when does it cut the plane, when is it gone for good.
  _surveyBall(ball) {
    const c = ball.c, truth = ball.truth, p = this._pose;
    const reachBeam = c.R + 0.08;       // beam thickness at long range, tilt shake, some slack
    const gone = this.options.plane.offset + Math.abs(this.H * Math.tan(this._pitch)) + Math.abs(this.W * Math.tan(this._roll)) + c.R + 0.6;
    const pos = { x: 0, y: 0, z: 0 };
    let near0 = Infinity, near1 = -Infinity, open = null, end = Infinity;
    const stop = c.tc + 30;
    for (let t = ball.t0; t < stop;) {
      ball.position(t, pos);
      const off = (pos.x - p.sx) * p.nx + (pos.y - p.sy) * p.ny + (pos.z - p.sz) * p.nz;
      if (Math.abs(off) < reachBeam) { if (t < near0) near0 = t; near1 = t; }
      if (Math.abs(off) < c.R) { if (!open) { open = [t, t]; truth.inPlane.push(open); } else open[1] = t; } else open = null;
      const piece = ball.pieces[ball._i];
      if (piece.kind === 'rest') {
        // Lying still: either in the beam for good, or out of it for good.
        if (Math.abs(off) < reachBeam) { near1 = Infinity; truth.resting = { x: pos.x, y: pos.y, z: pos.z }; }
        if (open) open[1] = Infinity;
        break;
      }
      if (t > c.tc && pos.z > gone && piece.kind === 'fly') { end = t; break; }
      // Fine steps around the wall contact, where everything happens within milliseconds.
      t += t > c.tc - 0.12 && t < c.tc + 0.3 ? 0.0002 : 0.002;
    }
    // Dwell: time in the plane around the wall contact (in, squash, out), to 0.2 ms.
    for (const iv of truth.inPlane) if (iv[0] < c.tc + 0.3 && iv[1] < Infinity) truth.dwell += iv[1] - iv[0];
    truth.dwell = Math.round(truth.dwell * 1e5) / 1e5;
    // Outside this window the ball cannot touch the beam, so it costs nothing.
    ball.t0 = near0;
    ball.t1 = Math.min(near1, end);
    ball._i = 0;
  }

  // Hold a hand or a probe on a wall point.
  //   u, v or x, y   the target
  //   probe          'ball' (default), 'cylinder', 'fist' or 'hand'; diameter for ball/cylinder
  //   holder         for a ball: 'palm' (default) or 'stick'
  //   at             when it starts to come in (default now); it is on the wall 0.25 s later
  //   seconds        how long it stays (default: until release())
  //   aimSd          how far off the target a person lands, per axis (0.015 m)
  //   tremor         hand movement while holding (0.003 m)
  //   from           'below' (default) or 'above': where the arm comes from
  //   armAngleDeg    angle between forearm and wall; tiltDeg for a cylinder off square
  // Returns the ground-truth record. `actual` is where the probe really is.
  hold(o) {
    o = o || {};
    const at = this._wallPoint(o);
    const rnd = this._rndWorld;
    const kind = o.probe || 'ball';
    const D = o.diameter === undefined ? 0.15 : o.diameter;
    const aim = o.aimSd === undefined ? 0.015 : o.aimSd;
    const actual = { x: at.x + aim * rnd.gauss(), y: at.y + aim * rnd.gauss() };
    const spec = Object.assign({ reflect: 0.8 }, o);
    if (kind === 'cylinder' && o.tiltDeg === undefined) { spec.tiltDeg = Math.abs(3 * rnd.gauss()); spec.tiltDir = rnd.between(0, TAU); }
    const t0 = o.at === undefined ? this.time : o.at;
    const truth = {
      id: this._id(), kind: 'hold', probe: kind, diameter: kind === 'ball' || kind === 'cylinder' ? D : null,
      x: at.x, y: at.y, u: at.x / this.W, v: at.y / this.H,
      actual: { x: actual.x, y: actual.y, u: actual.x / this.W, v: actual.y / this.H },
      tStart: t0, tPressed: t0 + 0.25, tEnd: o.seconds === undefined ? null : t0 + 0.25 + o.seconds + 0.2,
      scans: 0, points: 0,
    };
    const rig = new Rig(this, 'hold', probeShapes(kind, D, spec), actual, {
      t0, t1: truth.tEnd === null ? Infinity : truth.tEnd,
      arrive: 0.25, leave: 0.2, away: 0.45, reach: 0.45,
      tremor: o.tremor === undefined ? 0.003 : o.tremor,
    }, truth);
    this.truth.push(truth);
    this._add(rig);
    return truth;
  }

  // Take a held probe away (it leaves the plane within 0.2 s). Without an id: all of them.
  release(id, at) {
    const t = at === undefined ? this.time : at;
    let n = 0;
    for (const obj of this.objects) {
      if (obj.kind !== 'hold' || (id !== undefined && id !== null && obj.truth.id !== id)) continue;
      if (obj.t1 <= t + 0.2) continue;
      obj.t1 = t + 0.2;
      obj.truth.tEnd = obj.t1;
      n++;
    }
    return n;
  }

  // A ball lying on the floor against the wall (or anywhere: give x, y, z of its centre).
  restBall(o) {
    o = o || {};
    const D = o.diameter === undefined ? 0.15 : o.diameter;
    const x = o.x !== undefined ? o.x : (o.u === undefined ? 0.5 : o.u) * this.W;
    const y = o.y !== undefined ? o.y : this.floorY - D / 2;
    const z = o.z !== undefined ? o.z : D / 2;
    const t0 = o.at === undefined ? this.time : o.at;
    const truth = { id: this._id(), kind: 'rest', x, y, z, u: x / this.W, v: y / this.H, diameter: D,
      tStart: t0, tEnd: o.seconds === undefined ? null : t0 + o.seconds, scans: 0, points: 0 };
    const rig = new Rig(this, 'rest', [{ type: 'sphere', x: 0, y: 0, z: 0, R: D / 2, reflect: o.reflect === undefined ? 0.8 : o.reflect }],
      { x, y, z }, { t0, t1: truth.tEnd === null ? Infinity : truth.tEnd, reach: D / 2 + 0.01 }, truth);
    this.truth.push(truth);
    this._add(rig);
    return truth;
  }

  // A person walking in a straight line on the floor.
  //   x, z           start position (z: distance from the wall face)
  //   vx, vz         velocity, m/s
  //   seconds        how long they walk (default 10)
  //   width (0.45), height (1.7)
  walker(o) {
    o = o || {};
    const R = (o.width === undefined ? 0.45 : o.width) / 2;
    const height = o.height === undefined ? 1.7 : o.height;
    const t0 = o.at === undefined ? this.time : o.at;
    const seconds = o.seconds === undefined ? 10 : o.seconds;
    const truth = { id: this._id(), kind: 'walker', x: o.x, z: o.z, vx: o.vx || 0, vz: o.vz || 0, width: 2 * R, height,
      tStart: t0, tEnd: t0 + seconds, scans: 0, points: 0 };
    // The body is an upright capsule. Local origin at half height, so the bounding sphere fits.
    const body = [{ type: 'capsule', ax: 0, ay: height / 2 - R, az: 0, ux: 0, uy: -1, uz: 0, L: height - 2 * R, R, reflect: o.reflect === undefined ? 0.3 : o.reflect }];
    const rig = new Rig(this, 'walker', body, { x: o.x, y: this.floorY - height / 2, z: o.z },
      { t0, t1: t0 + seconds, vx: o.vx || 0, vz: o.vz || 0, reach: height / 2 + 0.05 }, truth);
    this.truth.push(truth);
    this._add(rig);
    return truth;
  }

  // Remove moving objects: all of them, or those of one kind ('throw', 'hold', 'rest', 'walker').
  // before: only those that started (for a throw: touched the wall) earlier than this time,
  // as when staff collect the balls lying about but not the one in the air.
  clear(kind, before) {
    const t = this.time;
    this.objects = this.objects.filter((obj) => {
      if (kind && obj.kind !== kind) return true;
      if (before !== undefined) {
        const since = obj.truth.tContact !== undefined ? obj.truth.tContact : obj.truth.tStart;
        if (!(since < before)) return true;
      }
      if (obj.truth.tEnd === null || obj.truth.tEnd === undefined || obj.truth.tEnd > t) obj.truth.tEnd = t;
      return false;
    });
    this._live = this._live.filter((obj) => this.objects.includes(obj));
  }

  _addShake(t0, strength) {
    const s = this.shake, rnd = this._rndWorld;
    this._shakes.push({
      t0, t1: t0 + 6 * s.tau, tau: s.tau, w: TAU * s.hz * rnd.between(0.8, 1.25),
      yaw: s.yawDeg * DEG * strength * rnd.between(0.5, 1.5) * (rnd() < 0.5 ? -1 : 1),
      pitch: s.tiltDeg * DEG * strength * rnd.between(0.5, 1.5) * (rnd() < 0.5 ? -1 : 1),
      roll: s.tiltDeg * DEG * strength * rnd.between(0, 0.7) * (rnd() < 0.5 ? -1 : 1),
    });
  }

  // Extra sensor rotation at time t, or false when nothing is ringing.
  _shakeAt(t) {
    const list = this._shakes;
    if (list.length === 0) return false;
    let yaw = 0, pitch = 0, roll = 0, active = false;
    for (let i = list.length - 1; i >= 0; i--) {
      const s = list[i];
      if (t >= s.t1) { list.splice(i, 1); continue; }
      if (t < s.t0) continue;
      const k = Math.exp(-(t - s.t0) / s.tau) * Math.sin(s.w * (t - s.t0));
      yaw += s.yaw * k; pitch += s.pitch * k; roll += s.roll * k;
      active = true;
    }
    if (!active) return false;
    const p = this._pose;
    setPose(this._shaken, p.sx, p.sy, p.sz, this._yaw + yaw, this._pitch + pitch, this._roll + roll, this._mirror);
    return true;
  }

  // ----- the beam

  // Sample points of the footprint: seven along the ellipse's long axis and two across it.
  _setBeamPattern() {
    const b = this.beam;
    if (b.subRays <= 1 || (b.long === 0 && b.short === 0)) {
      this.K = 1;
      this._subA = [0]; this._subB = [0]; this._subW = [1];
    } else {
      const along = [-0.8, -0.53, -0.27, 0, 0.27, 0.53, 0.8];
      this._subA = []; this._subB = []; this._subW = [];
      for (const a of along) { this._subA.push(a * b.long / 2); this._subB.push(0); this._subW.push(Math.exp(-2 * a * a)); }
      for (const c of [-0.6, 0.6]) { this._subA.push(0); this._subB.push(c * b.short / 2); this._subW.push(Math.exp(-2 * c * c)); }
      this.K = this._subW.length;
      const sum = this._subW.reduce((x, y) => x + y, 0);
      this._subW = this._subW.map((w) => w / sum);
    }
    const K = this.K;
    this._dx = new Float64Array(K); this._dy = new Float64Array(K); this._dz = new Float64Array(K);
    this._r = new Float64Array(K); this._q = new Float64Array(K); this._w = new Float64Array(K);
    this._who = new Int8Array(K);
    this._order = new Uint8Array(K);
    this._mix = { range: 0, energy: 0, need: 0, spread: 0, lo: 0, hi: 0, groups: 0, share: 0 };
  }

  _newEntry() {
    return { r: new Float64Array(this.K), q: new Float64Array(this.K), range: 0, energy: 0, need: 0, spread: 0, edge: false };
  }

  // Directions of the sub-rays for azimuth az. The footprint's long axis lies in the scan
  // plane at the front of the sensor and stands square to it at +-90 degrees.
  _aim(pose, az) {
    const a = (az / 100 - 180) * DEG;
    const s = Math.sin(a), c = Math.cos(a);
    const cx = s * pose.xx + c * pose.fx, cy = s * pose.xy + c * pose.fy, cz = s * pose.xz + c * pose.fz;
    if (this.K === 1) { this._dx[0] = cx; this._dy[0] = cy; this._dz[0] = cz; return; }
    // In-plane direction square to the beam, and the plane normal.
    const ex = c * pose.xx - s * pose.fx, ey = c * pose.xy - s * pose.fy, ez = c * pose.xz - s * pose.fz;
    const lx = c * ex + s * pose.nx, ly = c * ey + s * pose.ny, lz = c * ez + s * pose.nz;       // long axis
    const mx = -s * ex + c * pose.nx, my = -s * ey + c * pose.ny, mz = -s * ez + c * pose.nz;    // short axis
    for (let k = 0; k < this.K; k++) {
      const A = this._subA[k], B = this._subB[k];
      const x = cx + A * lx + B * mx, y = cy + A * ly + B * my, z = cz + A * lz + B * mz;
      const n = 1 / Math.sqrt(x * x + y * y + z * z);
      this._dx[k] = x * n; this._dy[k] = y * n; this._dz[k] = z * n;
    }
  }

  // What the empty scene returns along the sub-rays already aimed with _aim().
  _castStatic(pose, entry) {
    const W = this.W, H = this.H, wall = this.options.wall, segs = this.segments;
    const ox = pose.sx, oy = pose.sy, oz = pose.sz;
    for (let k = 0; k < this.K; k++) {
      const dx = this._dx[k], dy = this._dy[k], dz = this._dz[k];
      let best = Infinity, q = 0;
      if (dz < 0) {
        // The LED face itself: reached only when the plane leans into the wall.
        const t = -oz / dz;
        const x = ox + t * dx, y = oy + t * dy;
        if (x >= -wall.frame && x <= W + wall.frame && y >= -wall.frame && y <= H + wall.frame) { best = t; q = wall.reflect * -dz + wall.graze; }
      }
      for (let i = 0; i < segs.length; i++) {
        const s = segs[i];
        const den = dx * s.ey - dy * s.ex;
        if (den > -1e-12 && den < 1e-12) continue;
        const wx = s.ax - ox, wy = s.ay - oy;
        const t = (wx * s.ey - wy * s.ex) / den;
        if (t <= 1e-6 || t >= best) continue;
        const along = (wx * dy - wy * dx) / den;
        if (along < 0 || along > 1) continue;
        best = t;
        q = s.reflect * Math.abs(dx * s.nx + dy * s.ny);
      }
      entry.r[k] = best;
      entry.q[k] = q;
    }
  }

  // Turn what the sub-rays hit into the one range the sensor reports.
  // Surfaces within mixWindow of each other along the beam merge into one group whose range is
  // the light-weighted mean (a "mixed pixel"). A group can be reported when enough of the beam
  // lies on it and it returns at least half the light the datasheet asks for at that range:
  // at the rated range a target is seen reliably, somewhat beyond it only now and then.
  _resolve(r, q, w) {
    const K = this.K, order = this._order, m = this._mix, beam = this.beam;
    for (let i = 0; i < K; i++) order[i] = i;
    for (let i = 1; i < K; i++) {                       // insertion sort, nearest first
      const v = order[i];
      let j = i - 1;
      while (j >= 0 && r[order[j]] > r[v]) { order[j + 1] = order[j]; j--; }
      order[j + 1] = v;
    }
    m.range = 0; m.energy = 0; m.need = 0; m.spread = 0; m.groups = 0; m.share = 0;
    const invP = 1 / this._rangeP, minRange = this.options.sensor.minRange;
    let i = 0;
    while (i < K) {
      const first = r[order[i]];
      if (first === Infinity) break;
      const limit = first + beam.mixWindow;
      let energy = 0, share = 0, moment = 0, j = i;
      while (j < K && r[order[j]] <= limit) {
        const k = order[j];
        const e = w[k] * q[k];
        energy += e; share += w[k]; moment += e * r[k];
        j++;
      }
      m.groups++;
      const range = energy > 0 ? moment / energy : first;
      // Something right in front of the window is too close to be measured, and hides the rest.
      if (range < minRange && share >= 0.5) break;
      const need = Math.pow(range / this._rangeA, invP);
      if (energy >= 0.5 * need && share >= beam.edgeLoss && range >= minRange && (m.range === 0 || energy > m.energy)) {
        let spread = 0;
        for (let n = i; n < j; n++) { const k = order[n]; spread += w[k] * q[k] * (r[k] - range) * (r[k] - range); }
        m.range = range; m.energy = energy; m.need = need; m.share = share;
        m.spread = Math.sqrt(spread / energy);
        m.lo = first; m.hi = limit;
        if (beam.echo !== 'strongest') { m.groups += j < K && r[order[j]] < Infinity ? 1 : 0; break; }
      }
      i = j;
    }
    return m;
  }

  _staticEntry(pose, az, entry) {
    this._aim(pose, az);
    this._castStatic(pose, entry);
    const m = this._resolve(entry.r, entry.q, this._subW);
    entry.range = m.range; entry.energy = m.energy; entry.need = m.need; entry.spread = m.spread;
    // An edge: the beam is split between surfaces, or partly lost. Such directions flicker.
    let lost = 0;
    for (let k = 0; k < this.K; k++) if (entry.r[k] === Infinity) lost++;
    entry.edge = m.groups > 1 || (lost > 0 && lost < this.K);
    return entry;
  }

  // One laser point: sets _outD (metres, 0 = no return) and _outI (intensity).
  _measure(az, t) {
    const shaken = this._shakeAt(t);
    const pose = shaken ? this._shaken : this._pose;

    let entry;
    let aimed = false;
    if (shaken) {
      entry = this._staticEntry(pose, az, this._scratch);
      aimed = true;
    } else {
      entry = this._static.get(az);
      if (entry === undefined) {
        if (this._static.size > 20000) this._static.clear();   // a drifting grid never repeats
        entry = this._staticEntry(pose, az, this._newEntry());
        this._static.set(az, entry);
        aimed = true;
      }
    }

    // Objects that can be in this direction right now.
    const live = this._live, cands = this._cands;
    let nc = 0;
    for (let i = 0; i < live.length; i++) {
      const obj = live[i];
      if (az < obj._azLo || az > obj._azHi || t < obj.t0 || t > obj.t1) continue;
      obj.place(t);
      cands[nc++] = obj;
    }

    const noise = this.noise, rnd = this._rndNoise;
    let range = entry.range, energy = entry.energy, need = entry.need, spread = entry.spread;
    let owner = null, ownerShare = 0;
    if (nc > 0 || entry.edge) {
      const K = this.K, r = this._r, q = this._q, w = this._w, who = this._who;
      for (let k = 0; k < K; k++) { r[k] = entry.r[k]; q[k] = entry.q[k]; who[k] = -1; }
      if (nc > 0) {
        if (!aimed) this._aim(pose, az);
        let touched = -1;
        for (let k = 0; k < K; k++) {
          for (let c = 0; c < nc; c++) {
            const hit = cands[c].cast(pose.sx, pose.sy, pose.sz, this._dx[k], this._dy[k], this._dz[k]);
            if (hit < r[k]) { r[k] = hit; q[k] = HIT_Q; who[k] = c; touched = c; }
          }
        }
        if (touched >= 0) {
          for (let c = 0; c < nc; c++) {
            const truth = cands[c].truth;
            if (truth.beamVisits === undefined) continue;
            for (let k = 0; k < K; k++) if (who[k] === c) { truth.beamVisits++; break; }
          }
        }
      }
      // The beam never points at exactly the same spot twice; on an edge that moves light
      // from one surface to the other.
      if (K > 1 && noise.range > 0) for (let k = 0; k < K; k++) w[k] = this._subW[k] * (1 + 0.15 * rnd.gauss());
      else for (let k = 0; k < K; k++) w[k] = this._subW[k];
      const m = this._resolve(r, q, w);
      range = m.range; energy = m.energy; need = m.need; spread = m.spread;
      if (range > 0 && nc > 0) {
        // Whose light is it? The object with most of the reported group's energy.
        for (let c = 0; c < nc; c++) {
          let e = 0;
          for (let k = 0; k < K; k++) if (who[k] === c && r[k] >= m.lo && r[k] <= m.hi) e += w[k] * q[k];
          if (e / energy > ownerShare) { ownerShare = e / energy; owner = cands[c]; }
        }
      }
    }

    if (range > 0) {
      const margin = energy / need;                     // 1 = at the datasheet's range limit
      if (noise.dropout > 0 && rnd() < noise.dropout + (margin < 1 ? 2 * (1 - margin) : 0)) range = 0;
      else {
        // Weak returns and surfaces seen at a slant (a spread of ranges inside the beam) are noisier.
        if (noise.range > 0) range += ((noise.range + noise.rangePerMetre * range) * (1 + 0.5 / margin) + 0.25 * spread) * rnd.gauss();
        // The recording shows intensities of 4 to 29 with no clear law; this fills that span.
        let intensity = Math.round(4 + 2.5 * Math.min(10, Math.log2(margin)) + noise.intensity * rnd.gauss());
        if (intensity < 3) intensity = 3; else if (intensity > 255) intensity = 255;
        this._outI = intensity;
      }
    }
    if (noise.spikes > 0 && rnd() < this._spikeChance) {
      // A stray short reading somewhere in front of the background.
      range = rnd.between(0.3, range > 0.6 ? range : 6);
      this._outI = 4 + Math.floor(rnd() * 6);
      owner = null;
    }
    if (range > 0 && range < 131) {
      this._outD = range;
      if (owner !== null) this._credit(owner, ownerShare, az, t, range);
    } else {
      this._outD = 0;
      this._outI = 0;
    }
  }

  // Ground truth: this laser point came back from that object.
  _credit(obj, share, az, t, range) {
    const truth = obj.truth;
    if (obj.kind !== 'throw') {
      if (share >= 0.5) { truth.points++; if (obj._seenRev !== this.rev) { obj._seenRev = this.rev; truth.scans++; } }
      return;
    }
    let s = truth.sightings[truth.sightings.length - 1];
    if (!s || s.rev !== this.rev) {
      s = { rev: this.rev, points: 0, mixed: 0, tFirst: t, tLast: t, azMin: az, azMax: az, x: 0, y: 0, u: 0, v: 0, _sx: 0, _sy: 0 };
      truth.sightings.push(s);
    }
    if (share < 0.5) { s.mixed++; return; }           // mostly background light: a contaminated point
    pavo.toXY(az, Math.round(range / pavo.DIST_UNIT) * pavo.DIST_UNIT, TMP);
    s.points++; s.tLast = t; s.azMax = az;
    s._sx += TMP.x; s._sy += TMP.y;
    // Mean of the reported points (the ball's near surface), in both frames.
    const sx = s._sx / s.points, sy = s._sy / s.points;
    const on = this.sensorToWall(sx, sy);
    s.x = sx; s.y = sy; s.u = on.u; s.v = on.v;
    truth.seen = true;
  }

  // ----- revolutions, packets, scans

  _startRev() {
    this.rev++;
    const sc = this.options.scanner;
    this._revStart = this._nextRevStart;
    this._revPeriod = this._period * (1 + sc.periodJitter * this._rndTime.gauss());
    this._nextRevStart = this._revStart + this._revPeriod;
    this._spikeChance = this.noise.spikes * this._revPeriod / (this.N * 0.75);

    const t0 = this._revStart, t1 = this._nextRevStart;
    while (t1 >= this._crowdNext) this._spawnWalker();
    // Drop objects that are over; find where the others are during this revolution.
    let kept = 0;
    for (let i = 0; i < this.objects.length; i++) {
      const obj = this.objects[i];
      if (obj.t1 < t0) continue;
      this.objects[kept++] = obj;
    }
    this.objects.length = kept;
    this._live.length = 0;
    for (const obj of this.objects) if (obj.t0 <= t1) this._window(obj);
  }

  // Azimuth range in which the object can be met during the current revolution.
  _window(obj) {
    const t0 = Math.max(this._revStart, obj.t0), t1 = Math.min(this._nextRevStart, obj.t1);
    if (!(t1 >= t0)) return;
    const p = this._pose;
    let lo = Infinity, hi = -Infinity;
    for (let i = 0; i <= 4; i++) {
      obj.centre(t0 + (t1 - t0) * i / 4, TMP);
      const dx = TMP.x - p.sx, dy = TMP.y - p.sy, dz = TMP.z - p.sz;
      const sx = dx * p.xx + dy * p.xy + dz * p.xz, sy = dx * p.fx + dy * p.fy + dz * p.fz;
      const dist = Math.hypot(sx, sy);
      // Room for the object's size, its travel between samples, the beam width and shake.
      const reach = TMP.r + obj.speed * (t1 - t0) / 8 + 0.02;
      if (dist <= reach) { lo = 0; hi = 36000; break; }
      const mid = pavo.fromXY(sx, sy).az;
      const half = (Math.asin(reach / dist) / DEG + 1.5) * 100;
      if (mid - half < lo) lo = mid - half;
      if (mid + half > hi) hi = mid + half;
    }
    obj._azLo = lo;
    obj._azHi = hi;
    if (!this._live.includes(obj)) this._live.push(obj);
  }

  // The next passer-by. Their times and paths come from a random stream of their own, so the
  // crowd is the same whatever else happens in the run.
  _spawnWalker() {
    const rnd = this._rndCrowd;
    const t = this._crowdNext;
    this._crowdNext = t - Math.log(1 - rnd()) * 60 / this.options.crowd;
    const z = this._crowdZones;
    const left = rnd() < z.leftShare;
    const x = left ? rnd.between(z.left[0], z.left[1]) : rnd.between(z.right[0], z.right[1]);
    const towards = rnd() < 0.5;                        // walking towards the wall line or away
    const speed = rnd.between(0.8, 1.6);
    this.walker({ at: t, x, z: towards ? 2 : -2, vx: rnd.between(-0.2, 0.2), vz: towards ? -speed : speed,
      seconds: 4 / speed, reflect: rnd.between(0.15, 0.7) });   // dark coat to light shirt
  }

  // Firing time of the last point of the next packet: when that packet leaves the sensor.
  nextPacketTime() {
    const last = this._theta + (pavo.POINTS - 1) * this.step;
    const turn = (last % 36000) / 36000;
    if (Math.floor(last / 36000) === this.rev) return this._revStart + turn * this._revPeriod;
    // It ends in the next revolution, whose exact duration is not drawn yet.
    return this._nextRevStart + turn * this._period;
  }

  // The next 126-byte packet.
  //   { t, buf, ticks, az, dist, intensity, times }
  // t is the firing time of the packet's last point. az / dist / intensity / times hold the 24
  // points before the 2 mm rounding of the packet; these four arrays are reused by the next
  // call, the buffer is not (pass one to reuse it).
  nextPacket(out) {
    const pkt = this._pkt, times = this._times, drift = this.options.scanner.gridDrift;
    for (let k = 0; k < pavo.POINTS; k++) {
      // A drifting grid slips once per revolution, in the blind sector and between two
      // firings (a firing's second point has no azimuth of its own on the wire).
      if (this._slip !== 0 && (this._count & 1) === 0) { this._theta += this._slip; this._slip = 0; }
      const theta = this._theta;
      this._theta += this.step;
      this._count++;
      if (Math.floor(theta / 36000) > this.rev) { if (this.rev >= 0) this._slip = drift; this._startRev(); }
      const az = theta % 36000;
      // The rotor turns evenly within a revolution, so the angle gives the firing time.
      const t = this._revStart + (az / 36000) * this._revPeriod;
      times[k] = t;
      pkt.az[k] = az;
      if ((k & 1) === 0) pkt.firingAz[k >> 1] = az;
      if (az >= pavo.FOV_MIN && az <= pavo.FOV_MAX) {
        this._measure(az, t);
        pkt.dist[k] = this._outD;
        pkt.intensity[k] = this._outI;
      } else {
        pkt.dist[k] = 0;                                // the blind sector is sent as zeros
        pkt.intensity[k] = 0;
      }
      this.time = t;
    }
    const sc = this.options.scanner;
    const jitter = sc.tickJitter > 0 ? sc.tickJitter * this._rndTime.gauss() : 0;
    const ticks = this._clockStart + this.time * sc.clockRate * 1e6 + jitter;
    pkt.ticks = ((Math.round(ticks) % pavo.CLOCK_WRAP) + pavo.CLOCK_WRAP) % pavo.CLOCK_WRAP;
    this.packets++;
    return { t: this.time, buf: pavo.encodePacket(pkt, out), ticks: pkt.ticks,
      az: pkt.az, dist: pkt.dist, intensity: pkt.intensity, times };
  }

  // The next complete scan, as the project's Assembler builds it from the packets (so it is
  // exactly what a receiver gets). scan.rev is the simulator's revolution number, the one the
  // ground truth refers to; scan.time and scan.stamp are on the virtual clock.
  nextScan() {
    for (;;) {
      const p = this.nextPacket(this._scanBuf || (this._scanBuf = Buffer.alloc(pavo.PACKET_SIZE)));
      const scan = this._assembler.add(p.buf, p.t);
      if (scan) { scan.rev = this.rev; return scan; }
    }
  }

  // Run the virtual clock up to time `until`, calling onScan(scan) for every scan on the way.
  run(until, onScan) {
    let n = 0;
    while (this.nextPacketTime() <= until) {
      const p = this.nextPacket(this._scanBuf || (this._scanBuf = Buffer.alloc(pavo.PACKET_SIZE)));
      const scan = this._assembler.add(p.buf, p.t);
      if (scan) { scan.rev = this.rev; n++; if (onScan) onScan(scan); }
    }
    return n;
  }

  // ----- reporting

  // Ground truth as plain data. Times are virtual seconds; add `epoch` (the wall-clock
  // milliseconds of time 0) to get times that can be compared with a server's log.
  exportTruth(epoch) {
    const clean = (s) => ({ rev: s.rev, points: s.points, mixed: s.mixed, tFirst: s.tFirst, tLast: s.tLast,
      azMin: s.azMin, azMax: s.azMax, x: s.x, y: s.y, u: s.u, v: s.v });
    return {
      time: this.time, rev: this.rev, epoch: epoch === undefined ? null : epoch,
      wall: { width: this.W, height: this.H },
      records: this.truth.map((r) => {
        const copy = Object.assign({}, r);
        if (r.sightings) copy.sightings = r.sightings.map(clean);
        if (epoch !== undefined && r.tContact !== undefined) copy.contactEpoch = epoch + r.tContact * 1000;
        return copy;
      }),
    };
  }

  // The set-up, for a status display.
  describe() {
    const p = this._pose, o = this.options;
    const corners = [[0, 0], [this.W, 0], [0, this.H], [this.W, this.H], [this.W / 2, this.H / 2]];
    return {
      wall: { width: this.W, height: this.H, floorY: this.floorY },
      world: o.world,
      sensor: { mount: this.mount, x: p.sx, y: p.sy, z: p.sz, yawDeg: o.sensor.yawDeg, mirror: this._mirror, model: o.sensor.model },
      plane: { offset: o.plane.offset, pitchDeg: o.plane.pitchDeg, rollDeg: o.plane.rollDeg,
        offsetAt: corners.map((c) => ({ x: c[0], y: c[1], offset: this.planeOffsetAt(c[0], c[1]) })) },
      scanner: { revHz: o.scanner.revHz, pointsPerRev: this.N, stepDeg: this.step / 100, gridPhase: this._phase0 },
      beam: this.beam,
      background: this.segments.length + ' segments',
      time: this.time, rev: this.rev, packets: this.packets,
      objects: this.objects.map((obj) => ({ id: obj.truth.id, kind: obj.kind })),
    };
  }
}

module.exports = { Simulator, DEFAULTS, WORLDS, BEAMS, MODELS, makeRandom };
