'use strict';
// Ball detection on a 2D LiDAR plane in front of the wall.
//
//   Background   what the empty scene looks like, per direction
//   Detector     one scan (or a stream of points) -> foreground -> clusters -> candidates
//   HitMerger    candidates from all sensors -> hits, each ball once; things that stay
//                become obstructions
//
// Why it is built this way: a thrown ball is inside the plane for 10 to 40 ms and the beam
// comes round every 32 ms, so most balls are seen in ONE scan and some in none. Nothing here
// waits for a second scan before firing. What keeps false hits out instead: the background
// margin, a minimum number of neighbouring beams and a minimum width, a size limit, the wall
// rectangle, and a guard that drops scans in which the whole scene moved (sensor shake).
//
// The defaults are for the venue: a 5 m x 2 m wall 0.4 m above the stage floor with the
// sensor under its bottom edge, so no beam is longer than 3.5 m and balls on the floor lie
// outside the picture. tools/detection-study.js is where the numbers were tried out (on the
// simulator only; nothing here has seen a real ball yet).
//
// Units: metres and seconds. Azimuth in 0.01 degree as the sensor sends it. "Wall metres"
// (X across from the left edge, Y down from the top edge) come from the calibration.

const { FOV_MIN, FOV_MAX } = require('./pavo.js');

const DEG = Math.PI / 180;
const FINE = 10;                                    // lookup raster: 0.1 degree
const WIDE = 200;                                   // how far a knocked sensor may turn: 2 degrees
const NFINE = (FOV_MAX - FOV_MIN) / FINE + 1;
const STAGE_W = 2000;
const STAGE_H = 800;

// Detection settings. null means "derive it", see resolve().
const DEFAULTS = {
  ballDiameter: 0.15,      // m. See docs/detection-study.md for what smaller balls cost
  planeOffset: 0.10,       // m, scan plane to wall face as measured on site (best: 0.78 x ball)
  margin: 0.04,            // m nearer than the background before a point counts (+0.5% of range)
  edgeMargin: 0.20,        // m, the same for directions that look past the edge of something
  minPoints: 2,            // neighbouring beams a ball needs at any range
  minWidth: null,          // m a ball must measure across the beams; null = a quarter of the ball
  singlePoint: 'confirm',  // one-beam sightings: 'off', 'confirm' (needs a second sighting) or 'fire'
  singlePointRange: 4,     // m, one-beam sightings are only considered beyond this range
                           // (nothing on the 5 m x 2 m wall is that far from the sensor)
  minIntensity: 0,         // returns weaker than this are ignored (0 = keep all)
  edgeLeft: 0.03,          // m a hit may lie outside each wall edge (calibration error only)
  edgeRight: 0.03,
  edgeTop: 0.03,
  bottomStrip: 0,          // m along the bottom edge where nothing fires. 0 for a wall well above
                           // the floor; null = ball + 5 cm, for a wall that balls can lie against
  mergeWindow: 0.15,       // s, sightings this close in time belong to one ball
  mergeGate: null,         // m, and this close in space; null = max(0.30, 4 x planeOffset)
  obstructionAfter: 0.25,  // s in view before something counts as an obstruction
  clearTime: 0.5,          // s an obstruction's area must be empty before it is forgotten
  maskMargin: 0.30,        // m around an obstruction where nothing fires
  absorbAfter: 20,         // s a motionless obstruction stays before it joins the background
  maxHitsPerSecond: 8,
  bounceGuard: 0,          // s after a hit in which a new sighting low on the wall under it is
                           // ignored (the same ball coming up off the floor); 0 = off
};

// Fills in the derived values. Returns a new object; unknown keys are kept.
function resolve(settings) {
  const s = Object.assign({}, DEFAULTS, settings);
  if (s.bottomStrip === undefined) s.bottomStrip = DEFAULTS.bottomStrip;
  if (s.bottomStrip === null) s.bottomStrip = s.ballDiameter + 0.05;
  if (s.mergeGate === null || s.mergeGate === undefined) s.mergeGate = Math.max(0.30, 4 * s.planeOffset);
  if (s.minWidth === null || s.minWidth === undefined) s.minWidth = 0.25 * s.ballDiameter;
  return s;
}

function percentile(sorted, q) {
  return sorted[Math.min(sorted.length - 1, Math.floor(q * sorted.length))];
}

// ---------------------------------------------------------------------------------------
// Background: the empty scene.
//
// Learned from a few seconds of complete scans. Per beam direction it keeps a low percentile
// of the range (the nearest the background normally reads), the median, how often the
// direction returned at all, and its jitter. Lookups are by angle on a 0.1 degree raster
// that takes the NEAREST background within +-0.6 degree (at least 1.25 beam steps), so:
//   - a beam that straddles an edge and reads somewhere between near and far is never
//     foreground, because the near side is its reference;
//   - the sensor may come back from a power cycle with its beams shifted by a fraction of a
//     step and the background still applies.
// Directions next to a range step look past the edge of something: a small turn of the
// sensor moves that edge across the beam. They are marked "edge" and the Detector uses a
// much larger margin there. Directions that return only now and then, or that have such a
// neighbour, but show no range step are "weak": a dark surface at the limit of the sensor's
// range, like the black canopy over the wall towards its corners. When they return they
// return about the right range, so they keep the normal margin; treating them as edges
// would blind the strip of wall in front of them. They get 3 cm on top as a precaution: a
// return at the limit of detection is learned from few readings, and a real sensor may
// read such a surface a little shorter when the return happens to be stronger. Neither
// the simulator nor the one real recording shows that effect, so the 3 cm are untested.
// Directions that never return have no reference: anything seen there is foreground.
class Background {
  constructor() {
    this.ready = false;
    this.step = 0;               // 0.01 deg between beam directions
    this.az0 = 0;                // azimuth of direction 0
    this.scans = 0;
    this.capturedAt = null;      // ISO time string
    this.minIntensity = 0;
    this.p5 = null;              // per direction, metres; 0 = no usable return
    this.mid = null;
    this.rate = null;            // 0..1
    this.spread = null;          // median minus 5th percentile
    // per raster cell:
    this.ref = new Float32Array(NFINE).fill(Infinity);
    this.own = new Float32Array(NFINE).fill(NaN);    // what this angle normally reads (median)
    this.extra = new Float32Array(NFINE);            // added margin for jittery directions
    this.wide = new Float32Array(NFINE).fill(Infinity);   // nearer surface within 2 degrees, across a range step
    this.edge = new Uint8Array(NFINE);
    this.weak = new Uint8Array(NFINE);
    this.patch = new Float32Array(NFINE).fill(Infinity);   // absorbed obstructions
    this.patches = [];
    this._cap = null;
  }

  // Start (or restart) a capture.
  begin() {
    this._cap = { scans: 0, step: 0, az0: 0, lists: [], minIntensity: 255 };
  }

  get capturing() { return this._cap !== null; }

  // Add one scan of the empty scene. Scans with lost packets are skipped (returns false).
  add(scan) {
    const c = this._cap;
    if (!c || !scan.complete || !(scan.step > 0)) return false;
    if (c.step !== scan.step) {
      // First scan, or the sensor's resolution changed mid-capture: start over.
      c.step = scan.step; c.scans = 0; c.lists = []; c.minIntensity = 255;
      c.az0 = scan.n ? scan.az[0] - Math.floor((scan.az[0] - FOV_MIN) / scan.step) * scan.step : FOV_MIN;
    }
    for (let i = 0; i < scan.n; i++) {
      const j = Math.round((scan.az[i] - c.az0) / c.step);
      if (j < 0) continue;
      (c.lists[j] || (c.lists[j] = [])).push(scan.dist[i]);
      if (scan.intensity[i] < c.minIntensity) c.minIntensity = scan.intensity[i];
    }
    c.scans++;
    return true;
  }

  // End the capture. Returns a summary; ready stays false when too few scans were seen.
  finish(minScans) {
    const c = this._cap;
    this._cap = null;
    if (!c || c.scans < (minScans || 10)) return { ok: false, scans: c ? c.scans : 0 };
    const nd = Math.floor((FOV_MAX - c.az0) / c.step) + 1;
    this.step = c.step; this.az0 = c.az0; this.scans = c.scans;
    this.minIntensity = c.minIntensity === 255 ? 0 : c.minIntensity;
    this.p5 = new Float32Array(nd); this.mid = new Float32Array(nd);
    this.rate = new Float32Array(nd); this.spread = new Float32Array(nd);
    // A direction needs a few returns before it is believed: one stray reading must not
    // become a near reference that blinds a wedge of the wall.
    const need = Math.max(3, Math.ceil(0.05 * c.scans));
    for (let j = 0; j < nd; j++) {
      const list = c.lists[j];
      if (!list) continue;
      this.rate[j] = Math.min(1, list.length / c.scans);
      if (list.length < need) continue;
      list.sort((a, b) => a - b);
      this.p5[j] = percentile(list, 0.05);
      this.mid[j] = percentile(list, 0.5);
      this.spread[j] = this.mid[j] - this.p5[j];
    }
    this.capturedAt = new Date().toISOString();
    this.patches = [];
    this.patch.fill(Infinity);
    this._raster();
    return Object.assign({ ok: true }, this.summary());
  }

  _raster() {
    const nd = this.p5.length, step = this.step;
    const reach = Math.max(60, 1.25 * step);
    for (let b = 0; b < NFINE; b++) {
      const az = FOV_MIN + b * FINE;
      const lo = Math.ceil((az - reach - this.az0) / step), hi = Math.floor((az + reach - this.az0) / step);
      let near = Infinity, far = 0, jitter = 0, valid = 0, unsteady = 0;
      for (let j = lo; j <= hi; j++) {
        if (j < 0 || j >= nd) continue;
        if (this.p5[j] > 0) {
          valid++;
          if (this.p5[j] < near) near = this.p5[j];
          if (this.mid[j] > far) far = this.mid[j];
          if (this.spread[j] > jitter) jitter = this.spread[j];
          if (this.rate[j] < 0.9) unsteady++;
        } else {
          unsteady++;                       // never returns, or only now and then
        }
      }
      this.ref[b] = near;
      const stepped = far - near > Math.max(0.08, 0.03 * near);
      this.edge[b] = valid > 0 && stepped ? 1 : 0;
      this.weak[b] = valid > 0 && unsteady > 0 && !stepped ? 1 : 0;
      this.extra[b] = Math.min(0.15, 2 * Math.max(0, jitter - 0.01)) + (this.weak[b] ? 0.03 : 0);
      // What this exact angle normally reads: between two steady neighbours, a straight
      // line (a floor seen at a slant changes by centimetres per beam step).
      const f = (az - this.az0) / step;
      const j0 = Math.floor(f), j1 = j0 + 1;
      const ok0 = j0 >= 0 && j0 < nd && this.p5[j0] > 0, ok1 = j1 >= 0 && j1 < nd && this.p5[j1] > 0;
      if (ok0 && ok1) this.own[b] = this.mid[j0] + (this.mid[j1] - this.mid[j0]) * (f - j0);
      else if (ok0 && f - j0 <= 0.5) this.own[b] = this.mid[j0];
      else if (ok1 && j1 - f <= 0.5) this.own[b] = this.mid[j1];
      else this.own[b] = NaN;
    }
    // Per cell: the nearest background within 2 degrees that lies on the near side of a range
    // step (the top of a loudspeaker under a beam that passes just over it). Walking away
    // from the cell, a step is where the reference drops by more than a smooth surface ever
    // does between two cells; everything from there on counts.
    const reachWide = WIDE / FINE;
    for (let b = 0; b < NFINE; b++) {
      let near = Infinity;
      for (const dir of [-1, 1]) {
        let stepped = false, prev = this.ref[b];
        for (let n = 1; n <= reachWide; n++) {
          const k = b + dir * n;
          if (k < 0 || k >= NFINE) break;
          const r = this.ref[k];
          if (r < prev - Math.max(0.08, 0.03 * r)) stepped = true;
          if (stepped && r < near) near = r;
          prev = r;
        }
      }
      this.wide[b] = near;
    }
    this.ready = true;
  }

  // Raster cell of an azimuth, or -1 outside the field of view.
  cell(az) {
    const b = Math.round((az - FOV_MIN) / FINE);
    return b >= 0 && b < NFINE ? b : -1;
  }

  // Nearest the background reads in this direction (Infinity: nothing there).
  reference(az) {
    const b = this.cell(az);
    return b < 0 ? Infinity : Math.min(this.ref[b], this.patch[b]);
  }

  summary() {
    if (!this.p5) return { ready: false };
    let returning = 0, flicker = 0, silent = 0, noisy = 0, near = Infinity, far = 0;
    for (let j = 0; j < this.p5.length; j++) {
      if (this.p5[j] > 0 && this.rate[j] >= 0.9) returning++;
      else if (this.rate[j] > 0) flicker++;
      else silent++;
      if (this.spread[j] > 0.03) noisy++;
      if (this.p5[j] > 0) { near = Math.min(near, this.p5[j]); far = Math.max(far, this.mid[j]); }
    }
    let edges = 0, weak = 0;
    for (let b = 0; b < NFINE; b++) { edges += this.edge[b]; weak += this.weak[b]; }
    return {
      ready: this.ready, scans: this.scans, step: this.step, directions: this.p5.length,
      returning, flicker, silent,
      noisy,                                  // directions whose range jitters by over 3 cm
      edgeFraction: Math.round(edges / NFINE * 1000) / 1000,
      weakFraction: Math.round(weak / NFINE * 1000) / 1000,
      nearest: near === Infinity ? null : Math.round(near * 1000) / 1000,
      farthest: Math.round(far * 1000) / 1000,
      minIntensity: this.minIntensity,
      capturedAt: this.capturedAt,
      patches: this.patches.length,
    };
  }

  // A motionless obstruction joins the background: directions az0..az1 (0.01 deg) now read
  // `range` at the nearest. The patch is dropped when the old background shows again.
  absorb(az0, az1, range, t) {
    const reach = Math.max(60, 1.25 * this.step);
    const b0 = Math.max(0, Math.round((az0 - reach - FOV_MIN) / FINE));
    const b1 = Math.min(NFINE - 1, Math.round((az1 + reach - FOV_MIN) / FINE));
    this.patches.push({ b0, b1, range, since: t, clearSince: -1, seen: false, present: false });
    for (let b = b0; b <= b1; b++) if (range < this.patch[b]) this.patch[b] = range;
  }

  _unpatch(index) {
    this.patches.splice(index, 1);
    this.patch.fill(Infinity);
    for (const p of this.patches) for (let b = p.b0; b <= p.b1; b++) if (p.range < this.patch[b]) this.patch[b] = p.range;
  }

  toJSON() {
    if (!this.p5) return null;
    const mm = (arr) => Array.from(arr, (v) => Math.round(v * 1000));
    return {
      v: 1, step: this.step, az0: this.az0, scans: this.scans, capturedAt: this.capturedAt,
      minIntensity: this.minIntensity,
      p5: mm(this.p5), mid: mm(this.mid), spread: mm(this.spread),
      // Per cent with two decimals: whole per cent would move a rate just over 0.9 to 0.9,
      // which counts as unsteady, so a restart changed the margins (files with whole per
      // cent still read the same way).
      rate: Array.from(this.rate, (v) => Math.round(v * 10000) / 100),
    };
  }

  static fromJSON(data) {
    if (!data || data.v !== 1 || !(data.step > 0) || !Array.isArray(data.p5)) return null;
    const bg = new Background();
    const m = (arr) => Float32Array.from(arr || [], (v) => v / 1000);
    bg.step = data.step; bg.az0 = data.az0; bg.scans = data.scans || 0;
    bg.capturedAt = data.capturedAt || null; bg.minIntensity = data.minIntensity || 0;
    bg.p5 = m(data.p5); bg.mid = m(data.mid); bg.spread = m(data.spread);
    bg.rate = Float32Array.from(data.rate || [], (v) => v / 100);
    if (bg.mid.length !== bg.p5.length || bg.rate.length !== bg.p5.length || bg.spread.length !== bg.p5.length) return null;
    bg._raster();
    return bg;
  }

  static fromScans(scans) {
    const bg = new Background();
    bg.begin();
    for (const s of scans) bg.add(s);
    bg.finish(1);
    return bg;
  }
}

// ---------------------------------------------------------------------------------------
// Detector: one sensor's points -> clusters -> candidates.
//
// Two ways in, same logic:
//   process(scan)                         a whole scan from the Assembler
//   startRevolution / point / endRevolution   points as they arrive, so a hit can leave a
//                                         millisecond after the beam passed the ball instead
//                                         of when the revolution ends (up to 28 ms later)
//
// A cluster is a run of neighbouring foreground beams (one missing beam is tolerated) whose
// ranges agree within a ball diameter. Its position is taken from the points nearest the
// sensor: the middle of their angular extent, at the nearest range, pushed outward by the
// ball radius toward the ball's centre. Points that trail behind the surface (beams that
// half miss the ball and read between ball and background) are left out of it.
//
// With a calibration set, each cluster inside the wall becomes a candidate with a kind:
//   'ball'    plausible ball: fires
//   'weak'    a single beam at long range: fires only as the HitMerger settings allow
//   'small'   too few beams or too narrow for a ball (debris): never fires
//   'wide'    too wide for a ball (arm, body): an obstruction, never fires
//   'strip'   in the ignore strip along the bottom edge: never fires
//   'edge'    a sliver of the background itself, seen by a sensor that was knocked: dropped
// Clusters outside the wall rectangle are not candidates at all: people walk through the
// plane beyond the wall edges.
class Detector {
  constructor(options) {
    const o = options || {};
    this.id = o.id || 'sensor';
    this.s = resolve(o.settings);
    this.bg = o.background || null;
    this.tf = null;
    this.radius = null;            // push-out radius in metres; null = half the ball diameter; 'auto'
    this.anchor = new Uint8Array(NFINE);
    this.anchors = 0;
    // scene-moved guard
    this.holdoff = 0;              // scans still to be dropped after a disturbed one
    this.streak = 0;               // consecutive disturbed scans
    this.stale = false;            // the background itself no longer fits (not a shake)
    this.disturbed = 0;            // counter for status displays
    // largest deviations from the background on steady directions, for the quiet check
    this.maxShort = 0;
    this.maxLong = 0;
    this._rev = null;
    this._out = [];
    if (o.transform) this.setTransform(o.transform);
  }

  configure(settings) { this.s = resolve(settings); }

  setBackground(bg) { this.bg = bg; this._findAnchors(); }

  // transform: { matrix: [a,b,c,d,e,f], scaleU, scaleV } as calib.solve() returns, or null.
  setTransform(tf) {
    if (!tf || !tf.matrix) { this.tf = null; this._findAnchors(); return; }
    const m = tf.matrix;
    const su = tf.scaleU || Math.hypot(m[0], m[1]);
    const sv = tf.scaleV || Math.hypot(m[3], m[4]);
    const det = m[0] * m[4] - m[1] * m[3];
    this.tf = {
      m, su, sv, W: STAGE_W / su, H: STAGE_H / sv,
      inv: [m[4] / det, -m[1] / det, -m[3] / det, m[0] / det],
    };
    this._findAnchors();
  }

  resetDeviation() { this.maxShort = 0; this.maxLong = 0; }

  // Anchors are steady background directions that end on or near the wall rectangle: the
  // floor line and the frame. If many of them suddenly read LONGER than learned, nothing in
  // front of them can be the cause; the sensor moved (a ball shook the mount).
  _findAnchors() {
    this.anchor.fill(0);
    this.anchors = 0;
    const bg = this.bg, tf = this.tf;
    if (!bg || !bg.ready || !tf) return;
    for (let b = 0; b < NFINE; b++) {
      const d = bg.own[b];
      if (!(d > 0) || bg.edge[b] || bg.weak[b]) continue;
      const a = ((FOV_MIN + b * FINE) / 100 - 180) * DEG;
      const x = d * Math.sin(a), y = d * Math.cos(a);
      const X = (tf.m[0] * x + tf.m[1] * y + tf.m[2]) / tf.su;
      const Y = (tf.m[3] * x + tf.m[4] * y + tf.m[5]) / tf.sv;
      if (X > -0.5 && X < tf.W + 0.5 && Y > -0.5 && Y < tf.H + 0.5) { this.anchor[b] = 1; this.anchors++; }
    }
  }

  // --- streaming interface -------------------------------------------------------------

  // step: azimuth step between points (scan.step, 0.01 deg).
  startRevolution(step) {
    this._rev = {
      step, stepRad: step / 100 * DEG,
      open: null, clusters: [], fg: 0,
      seen: 0, long: 0, balls: 0,
      blocked: this.holdoff > 0,
      whole: false, complete: false,
    };
    this._out.length = 0;
    this._patchSeen();
  }

  // One measured direction. dist 0 = no return. Returns 1 when the point is foreground.
  // Finished candidates collect in the list drain() returns.
  point(az, dist, intensity, t) {
    const r = this._rev, bg = this.bg;
    this._t = t;
    if (r.open && az - r.open.azLast > r.open.maxGap) this._close();
    const b = Math.round((az - FOV_MIN) / FINE);
    if (b < 0 || b >= NFINE) return 0;
    if (bg.patches.length) this._patchPoint(b, dist);
    if (!(dist > 0) || intensity < this.s.minIntensity) return 0;
    let margin = this.s.margin + 0.005 * dist + bg.extra[b];
    if (bg.edge[b] && margin < this.s.edgeMargin) margin = this.s.edgeMargin;

    const own = bg.own[b];
    if (own > 0 && !bg.edge[b] && !bg.weak[b]) {
      const dev = own - dist;
      if (dev > this.maxShort) this.maxShort = dev;
      if (-dev > this.maxLong) this.maxLong = -dev;
      if (this.anchor[b]) { r.seen++; if (-dev > margin / 2) r.long++; }
    }

    const ref = bg.patch[b] < bg.ref[b] ? bg.patch[b] : bg.ref[b];
    if (ref !== Infinity && !(dist < ref - margin)) return 0;

    r.fg++;
    // Neighbouring foreground beams belong together while their ranges agree within a
    // ball diameter. (How far apart in angle they may be is maxGap, checked above.)
    if (r.open && Math.abs(dist - r.open.distLast) > this.s.ballDiameter) this._close();
    if (!r.open) r.open = { az: [], dist: [], t: [], inten: 0, azLast: az, distLast: dist, maxGap: 0, edge: 0, shifted: 0 };
    const c = r.open;
    c.az.push(az); c.dist.push(dist); c.t.push(t); c.inten += intensity;
    c.azLast = az; c.distLast = dist;
    // Not nearer than a surface that the background shows within 2 degrees, across a range
    // step: this point is what a turned sensor would get from that surface's edge.
    if (!(dist < bg.wide[b] - margin)) c.shifted++;
    // One missing beam is tolerated; close to the sensor, where beams are millimetres
    // apart, up to 8 cm of missing surface.
    c.maxGap = Math.max(2.5 * r.step, 0.08 / dist / DEG * 100);
    if (bg.edge[b]) c.edge = 1;
    return 1;
  }

  // Number of finished candidates waiting in drain().
  get waiting() { return this._out.length; }

  // Drop a revolution that was started but will not be finished (the caller changed mode).
  abortRevolution() { this._rev = null; this._out.length = 0; }

  // Candidates finished since the last call.
  drain() {
    const list = this._out.slice();
    this._out.length = 0;
    return list;
  }

  // Close the revolution. Returns its statistics; more candidates may be in drain().
  endRevolution() {
    const r = this._rev;
    if (!r) return null;
    if (r.open) this._close();
    const moved = r.seen >= 20 && r.long >= 3 && r.long / r.seen > 0.03;
    const tooMany = r.balls > 4;
    let disturbed = tooMany || r.blocked;
    if (moved) {
      this.streak++;
      // A shake dies away within a third of a second. Two seconds of it means the scene
      // really changed (something that was in the background capture has left): stop
      // dropping scans and ask for a new background instead.
      if (this.streak > 60) this.stale = true;
      if (!this.stale) disturbed = true;
    } else {
      this.streak = 0;
      this.stale = false;
    }
    if (this.holdoff > 0) this.holdoff--;
    if ((moved && !this.stale) || tooMany) this.holdoff = 3;
    if (disturbed) this.disturbed++;
    this._patchCheck(r);
    this._rev = null;
    return {
      disturbed, moved, stale: this.stale, fg: r.fg, clusters: r.clusters,
      anchors: { seen: r.seen, long: r.long },
    };
  }

  // --- whole scans ---------------------------------------------------------------------

  // Returns { seq, t, n, fg, fgCount, clusters, candidates, suppressed, disturbed, stale }.
  // fg is a Uint8Array flag per scan point. candidates is empty for a disturbed scan; what
  // was dropped is in suppressed.
  process(scan) {
    const out = { seq: scan.seq, t: scan.stamp, n: scan.n, fg: new Uint8Array(scan.n), fgCount: 0,
      clusters: [], candidates: [], suppressed: [], disturbed: false, stale: false, ready: false };
    if (!this.bg || !this.bg.ready) return out;
    out.ready = true;
    this.startRevolution(scan.step);
    const rev = this._rev;
    rev.whole = true;
    rev.complete = scan.complete === true;
    for (let i = 0; i < scan.n; i++) out.fg[i] = this.point(scan.az[i], scan.dist[i], scan.intensity[i], scan.time[i]);
    const end = this.endRevolution();
    const candidates = this.drain();
    out.fgCount = rev.fg;
    out.clusters = rev.clusters;
    out.disturbed = end.disturbed;
    out.stale = end.stale;
    if (end.disturbed) out.suppressed = candidates; else out.candidates = candidates;
    return out;
  }

  // Foreground flags only, without touching any state (for a display of the raw scan).
  flags(scan) {
    const fg = new Uint8Array(scan.n);
    const bg = this.bg;
    if (!bg || !bg.ready) return fg;
    for (let i = 0; i < scan.n; i++) {
      const b = Math.round((scan.az[i] - FOV_MIN) / FINE);
      if (b < 0 || b >= NFINE) continue;
      const d = scan.dist[i];
      let margin = this.s.margin + 0.005 * d + bg.extra[b];
      if (bg.edge[b] && margin < this.s.edgeMargin) margin = this.s.edgeMargin;
      const ref = Math.min(bg.ref[b], bg.patch[b]);
      fg[i] = ref === Infinity || d < ref - margin ? 1 : 0;
    }
    return fg;
  }

  // --- internals -----------------------------------------------------------------------

  _close() {
    const r = this._rev, o = r.open;
    r.open = null;
    const c = this.shape(o, r.stepRad);
    r.clusters.push(c);
    if (!this.tf) return;
    this._classify(c, r.stepRad);
    if (c.kind === 'outside' || c.kind === 'edge') return;
    if (c.kind === 'ball' || c.kind === 'weak') r.balls++;
    // While streaming, a scan cannot be judged as a whole before its candidates leave; the
    // guard works from the previous scans and from what this revolution has shown so far.
    if (!r.whole) {
      const moved = !this.stale && r.seen >= 20 && r.long >= 3 && r.long / r.seen > 0.03;
      if (r.blocked || moved || r.balls > 4) return;
    }
    this._out.push(c);
  }

  // Geometry of a run of foreground points.
  shape(o, stepRad) {
    const n = o.az.length;
    // 'auto' is for a hand or fist of unknown size: half its width, 2 to 6 cm.
    const auto = this.radius === 'auto';
    let radius = auto ? 0.06 : this.radius === null ? this.s.ballDiameter / 2 : this.radius;
    let near = Infinity;
    for (let i = 0; i < n; i++) if (o.dist[i] < near) near = o.dist[i];
    // The surface facing the sensor: points within 1.2 radii of the nearest one.
    const depth = 1.2 * Math.max(radius, 0.03);
    let a0 = Infinity, a1 = -Infinity, core = 0, t0 = Infinity, t1 = -Infinity;
    // Size is judged on the whole run, position on the near surface only: an arm seen at a
    // slant has a ball-sized near end, but it is not a ball.
    const extent = (o.az[n - 1] - o.az[0]) / 100 * DEG * near;
    for (let i = 0; i < n; i++) {
      if (o.t[i] < t0) t0 = o.t[i];
      if (o.t[i] > t1) t1 = o.t[i];
      if (o.dist[i] > near + depth) continue;
      core++;
      if (o.az[i] < a0) a0 = o.az[i];
      if (o.az[i] > a1) a1 = o.az[i];
    }
    const span = (a1 - a0) / 100 * DEG * near;
    const width = span + stepRad * near;
    if (auto) radius = Math.min(0.06, Math.max(0.02, width / 2));
    // One or two beams rarely hit the ball's nearest point, so push a little less.
    const push = core >= 3 ? radius : 0.7 * radius;
    const bearing = (a0 + a1) / 2;
    const a = (bearing / 100 - 180) * DEG;
    const rc = near + push;
    return {
      sensor: this.id,
      t: t0, tLast: t1,
      az0: a0, az1: a1, bearing,
      n, core, range: near,
      x: rc * Math.sin(a), y: rc * Math.cos(a),          // estimated centre, sensor frame
      sx: near * Math.sin(a), sy: near * Math.cos(a),    // the surface point itself
      span, width, extent,
      intensity: o.inten / n,
      edge: o.edge === 1,
      shifted: o.shifted || 0,     // points the background itself would give a turned sensor
      kind: null,
    };
  }

  _classify(c, stepRad) {
    const tf = this.tf, s = this.s;
    c.u = tf.m[0] * c.x + tf.m[1] * c.y + tf.m[2];
    c.v = tf.m[3] * c.x + tf.m[4] * c.y + tf.m[5];
    c.X = c.u / tf.su;
    c.Y = c.v / tf.sv;
    c.W = tf.W; c.H = tf.H;
    if (c.X < -s.edgeLeft || c.X > tf.W + s.edgeRight || c.Y < -s.edgeTop || c.Y > tf.H + 0.03) { c.kind = 'outside'; return; }
    // A ball on or beside the sensor turns it for a moment. Every edge in the background then
    // moves across a few beams, and those beams read the nearer surface next door: a sliver
    // of "foreground" that is ball-sized at a few metres. A run this narrow in which no point
    // is nearer than such a surface within 2 degrees is that sliver, not a ball. (The price:
    // a ball in the band a few centimetres wide beside the outline of something that stands
    // nearer to the sensor is not seen. At the venue every such thing is outside the picture.)
    if (c.shifted === c.n && c.n <= Math.ceil(WIDE / 100 * DEG / stepRad) + 1) { c.kind = 'edge'; return; }
    const D = s.ballDiameter;
    const spacing = stepRad * c.range;
    if (c.extent > 2.2 * D) c.kind = 'wide';
    else if (c.Y > tf.H - s.bottomStrip) c.kind = 'strip';
    else {
      // A ball must measure a quarter of its diameter across the beams, so close to the
      // sensor, where beams are millimetres apart, debris much smaller than a ball never
      // fires. Not more than a quarter: a fast ball is often caught while only a cap of it
      // has reached the plane, and the plane cuts even a ball on the wall off-centre.
      if (c.core >= s.minPoints && c.width >= s.minWidth - 1e-9) c.kind = 'ball';
      else if (c.core < s.minPoints && s.singlePoint !== 'off' && c.range >= s.singlePointRange) c.kind = 'weak';
      else c.kind = 'small';
    }
  }

  // Absorbed obstructions: is the thing still there, or does the old background show again?
  _patchSeen() {
    for (const p of this.bg.patches) { p.seen = false; p.present = false; }
  }

  _patchPoint(b, dist) {
    const reach = this.s.ballDiameter + this.s.margin;
    for (const p of this.bg.patches) {
      if (b < p.b0 || b > p.b1) continue;
      p.seen = true;
      if (dist > 0 && dist < p.range + reach) p.present = true;
    }
  }

  _patchCheck(r) {
    const bg = this.bg, t = this._t || 0;
    for (let i = bg.patches.length - 1; i >= 0; i--) {
      const p = bg.patches[i];
      // A whole scan holds only returns: no point in the wedge means nothing is there.
      // While streaming, every direction is pushed, so "not seen" means lost packets.
      const looked = p.seen || (r.whole && r.complete);
      if (p.present) p.clearSince = -1;
      else if (!looked) continue;
      else if (p.clearSince < 0) p.clearSince = t;
      else if (t - p.clearSince >= 2) bg._unpatch(i);
    }
  }

  // How much of the wall rectangle the sensor can watch: a grid of wall points, each
  // visible when its direction is measured and the background lies beyond it.
  coverage(cols, rows) {
    cols = cols || 40; rows = rows || 16;
    const bg = this.bg, tf = this.tf;
    if (!bg || !bg.ready || !tf) return null;
    let cells = '', seen = 0;
    for (let j = 0; j < rows; j++) {
      for (let i = 0; i < cols; i++) {
        const u = (i + 0.5) / cols * STAGE_W - tf.m[2], v = (j + 0.5) / rows * STAGE_H - tf.m[5];
        const x = tf.inv[0] * u + tf.inv[1] * v, y = tf.inv[2] * u + tf.inv[3] * v;
        const d = Math.hypot(x, y);
        let az = Math.atan2(x, y) / DEG + 180;
        az = ((az % 360) + 360) % 360 * 100;
        const b = bg.cell(az);
        const ok = b >= 0 && d >= 0.1 && d < Math.min(bg.ref[b], bg.patch[b]) - this.s.margin;
        cells += ok ? '1' : '0';
        if (ok) seen++;
      }
    }
    return { cols, rows, cells, fraction: Math.round(seen / (cols * rows) * 1000) / 1000 };
  }

  // Share of the wall rectangle (0..1) that lies well behind something the stored background
  // holds: the background along that direction ends more than 30 cm in front of the wall
  // point. That is a thing that stood near the sensor while the empty wall was measured (a
  // ball on the carpet beside a floor-level sensor), not the wall's own frame, which ends a
  // few centimetres from the picture's edge at most.
  shadowed(cols, rows) {
    cols = cols || 40; rows = rows || 16;
    const bg = this.bg, tf = this.tf;
    if (!bg || !bg.ready || !tf) return 0;
    let hid = 0;
    for (let j = 0; j < rows; j++) {
      for (let i = 0; i < cols; i++) {
        const u = (i + 0.5) / cols * STAGE_W - tf.m[2], v = (j + 0.5) / rows * STAGE_H - tf.m[5];
        const x = tf.inv[0] * u + tf.inv[1] * v, y = tf.inv[2] * u + tf.inv[3] * v;
        const d = Math.hypot(x, y);
        let az = Math.atan2(x, y) / DEG + 180;
        az = ((az % 360) + 360) % 360 * 100;
        const b = bg.cell(az);
        if (b >= 0 && d >= 0.1 && bg.ref[b] < d - 0.30) hid++;
      }
    }
    return Math.round(hid / (cols * rows) * 1000) / 1000;
  }
}

// ---------------------------------------------------------------------------------------
// Shadow: how much of the wall is hidden right now behind something that stays in the plane.
//
// The Detector only reports things on the picture. A ball that has rolled against the foot of
// the wall next to a sensor at floor level lies outside the picture, is no obstruction and is
// never absorbed, yet it hides a wedge of the wall for as long as it lies there. This class
// watches the ranges themselves: a direction that reads nearer than the background sweep
// after sweep is blocked from that range on, and a wide run of steady directions that stops
// returning anything is blocked from the sensor on (a ball lying on the sensor is inside its
// minimum range and gives no return at all).
//
// It counts per 0.1 degree cell and needs about five seconds of presence, so a thrown ball,
// a hand and a walker never show. It only reports; detection does not use it.
//
//   shadow.add(scan, detector)        once per complete scan
//   shadow.hidden(detector)           { fraction, dark } or null
const SHADOW_LIMIT = 200;      // counters stop here
const SHADOW_AFTER = 150;      // sweeps (about 5 s) before a direction counts as blocked
const SHADOW_DARK_RUN = 50;    // 5 degrees of steady directions gone dark, side by side
class Shadow {
  constructor() {
    this.count = new Uint8Array(NFINE);       // sweeps with a nearer return, minus two per sweep without
    this.range = new Float32Array(NFINE);     // where the thing is, metres
    this.dark = new Uint8Array(NFINE);        // sweeps without the return that the background has
    this._near = new Float32Array(NFINE);
    this._got = new Uint8Array(NFINE);
  }

  reset() { this.count.fill(0); this.dark.fill(0); }

  add(scan, det) {
    const bg = det.bg, s = det.s;
    // A scan with lost packets has gaps that are nobody's shadow.
    if (!bg || !bg.ready || scan.complete === false) return;
    const near = this._near, got = this._got, count = this.count, dark = this.dark;
    near.fill(Infinity); got.fill(0);
    const reach = Math.round(Math.max(60, 1.25 * scan.step) / FINE);
    for (let i = 0; i < scan.n; i++) {
      const d = scan.dist[i];
      if (!(d > 0)) continue;
      const b = Math.round((scan.az[i] - FOV_MIN) / FINE);
      if (b < 0 || b >= NFINE) continue;
      let margin = s.margin + 0.005 * d + bg.extra[b];
      if (bg.edge[b] && margin < s.edgeMargin) margin = s.edgeMargin;
      const ref = bg.patch[b] < bg.ref[b] ? bg.patch[b] : bg.ref[b];
      const fg = ref === Infinity || d < ref - margin;
      const lo = b - reach < 0 ? 0 : b - reach, hi = b + reach >= NFINE ? NFINE - 1 : b + reach;
      for (let k = lo; k <= hi; k++) { got[k] = 1; if (fg && d < near[k]) near[k] = d; }
    }
    for (let b = 0; b < NFINE; b++) {
      if (near[b] < Infinity) {
        this.range[b] = count[b] ? this.range[b] * 0.9 + near[b] * 0.1 : near[b];
        if (count[b] < SHADOW_LIMIT) count[b]++;
      } else if (count[b]) count[b] = count[b] > 2 ? count[b] - 2 : 0;
      if (!got[b] && bg.own[b] > 0 && !bg.weak[b] && !bg.edge[b]) { if (dark[b] < SHADOW_LIMIT) dark[b]++; }
      else if (dark[b]) dark[b] = dark[b] > 2 ? dark[b] - 2 : 0;
    }
  }

  // The share of the watched wall rectangle behind what has been there for five seconds.
  hidden(det, cols, rows) {
    cols = cols || 40; rows = rows || 16;
    const bg = det.bg, tf = det.tf;
    if (!bg || !bg.ready || !tf) return null;
    const count = this.count, dark = this.dark;
    // Dark directions count only in wide runs: single dark beams are the sensor's own noise.
    let block = null, any = false;
    for (let b = 0, run = 0; b <= NFINE; b++) {
      if (b < NFINE && dark[b] >= SHADOW_AFTER) { run++; continue; }
      if (run >= SHADOW_DARK_RUN) { if (!block) block = new Uint8Array(NFINE); for (let k = b - run; k < b; k++) block[k] = 1; }
      run = 0;
    }
    if (!block) {
      for (let b = 0; b < NFINE; b++) if (count[b] >= SHADOW_AFTER) { any = true; break; }
      if (!any) return { fraction: 0, dark: false };
    }
    let hid = 0, hidDark = 0;
    for (let j = 0; j < rows; j++) {
      for (let i = 0; i < cols; i++) {
        const u = (i + 0.5) / cols * STAGE_W - tf.m[2], v = (j + 0.5) / rows * STAGE_H - tf.m[5];
        const x = tf.inv[0] * u + tf.inv[1] * v, y = tf.inv[2] * u + tf.inv[3] * v;
        const d = Math.hypot(x, y);
        let az = Math.atan2(x, y) / DEG + 180;
        az = ((az % 360) + 360) % 360 * 100;
        const b = bg.cell(az);
        // Only wall the sensor could otherwise watch counts.
        if (b < 0 || d < 0.1 || !(d < Math.min(bg.ref[b], bg.patch[b]) - det.s.margin)) continue;
        if (block && block[b]) { hid++; hidDark++; }
        else if (count[b] >= SHADOW_AFTER && d > this.range[b] + 0.05) hid++;
      }
    }
    return { fraction: Math.round(hid / (cols * rows) * 1000) / 1000, dark: hidDark > hid / 2 };
  }
}

// ---------------------------------------------------------------------------------------
// HitMerger: candidates -> hits.
//
// One ball can be seen in up to three scans, on the way in and again on the way out, and by
// two sensors: all of that is ONE hit. A sighting is compared with the latest position of
// each live track, and the track follows the ball. The first sighting fires at once.
//
// Something that stays (hand, staff, a ball lying at the wall) fires at most once, becomes
// an obstruction, masks its surroundings, and is forgotten when its area has been empty for
// a moment. A motionless obstruction is reported for absorption into the background after
// absorbAfter seconds, so one forgotten object does not blind its part of the wall for good.
//
//   const events = merger.add(candidate)   // [{ type: 'hit' | 'obstruction', ... }]
//   const more = merger.tick(t)            // [{ type: 'clear' | 'absorb', ... }]
class HitMerger {
  constructor(settings) {
    this.s = resolve(settings);
    this.tracks = [];
    this.nextId = 1;
    this.now = 0;
    this.guards = [];        // floor-bounce guards: { X, until }
    this.fired = [];         // times of recent hits, for the rate limit
    this.counters = { hits: 0, merged: 0, masked: 0, strip: 0, small: 0, weak: 0, bounce: 0, rateLimited: 0, obstructions: 0, absorbed: 0 };
  }

  configure(settings) { this.s = resolve(settings); }

  reset() { this.tracks = []; this.guards = []; this.fired = []; }

  add(c) {
    const s = this.s, events = [];
    if (c.t > this.now) this.now = c.t;
    // Nearest live track whose gate holds this sighting.
    let best = null, bestD = Infinity;
    for (const tr of this.tracks) {
      const obstruction = tr.state === 'obstruction';
      const window = obstruction ? s.clearTime : s.mergeWindow;
      if (Math.abs(c.t - tr.lastT) > window) continue;
      const gate = obstruction ? tr.width / 2 + (tr.strip ? Math.min(0.15, s.maskMargin) : s.maskMargin) : s.mergeGate;
      let d = Math.hypot(c.X - tr.X, c.Y - tr.Y);
      if (obstruction) {
        // Where the object should be by now if it keeps moving as it did (a ball sliding
        // down the wall gains 30 cm per scan within a second).
        const dt = Math.max(0, c.t - tr.lastT);
        d = Math.min(d, Math.hypot(c.X - tr.X - tr.vx * dt, c.Y - tr.Y - tr.vy * dt));
      }
      if (d <= gate && d < bestD) { best = tr; bestD = d; }
    }

    if (best) {
      const tr = best;
      const sameScan = c.sensor === tr.lastSensor && Math.abs(c.t - tr.lastT) < 0.012;
      // An obstruction masks more than itself. Only a sighting on the object moves it or
      // keeps it alive; a ball landing beside it is dropped without dragging the mask along.
      if (tr.state === 'obstruction' && bestD > tr.width / 2 + 0.10) { this.counters.masked++; return events; }
      const dt = c.t - tr.lastT;
      if (dt > 0.005) {
        const k = tr.sightings > 1 ? 0.5 : 1;             // smooth after the first step
        tr.vx += k * ((c.X - tr.X) / dt - tr.vx);
        tr.vy += k * ((c.Y - tr.Y) / dt - tr.vy);
      }
      tr.X = c.X; tr.Y = c.Y; tr.u = c.u; tr.v = c.v;
      if (c.t > tr.lastT) tr.lastT = c.t;
      tr.lastSensor = c.sensor;
      tr.sightings++;
      if (c.width > tr.width) tr.width = c.width;
      tr.seenBy[c.sensor] = { az0: c.az0, az1: c.az1, range: Math.min(c.range, (tr.seenBy[c.sensor] || c).range) };
      if (Math.hypot(c.X - tr.restX, c.Y - tr.restY) > 0.03) { tr.restX = c.X; tr.restY = c.Y; tr.restSince = c.t; tr.seenBy[c.sensor].range = c.range; }
      if (tr.state === 'obstruction') {
        this.counters.masked++;
      } else {
        this.counters.merged++;
        // A single-beam sighting waits for company: a second sighting in another scan or
        // from another sensor, or a proper ball sighting, confirms it.
        if (tr.pending && (c.kind === 'ball' || (c.kind === 'weak' && !sameScan))) {
          tr.pending = false;
          this._fire(tr, c, events, true);
        }
        if (c.kind === 'wide' || c.t - tr.firstT > s.obstructionAfter) this._obstruct(tr, events);
      }
      return events;
    }

    if (c.kind === 'small') { this.counters.small++; return events; }
    const tr = {
      id: this.nextId++, state: 'new', kind: c.kind,
      X: c.X, Y: c.Y, u: c.u, v: c.v, vx: 0, vy: 0, firstT: c.t, lastT: c.t, lastSensor: c.sensor,
      sightings: 1, width: c.width, fired: false, pending: false,
      strip: c.kind === 'strip',
      restX: c.X, restY: c.Y, restSince: c.t, absorbed: false,
      seenBy: { [c.sensor]: { az0: c.az0, az1: c.az1, range: c.range } },
    };
    this.tracks.push(tr);
    if (c.kind === 'wide') this._obstruct(tr, events);
    else if (c.kind === 'strip') this.counters.strip++;
    else if (c.kind === 'weak' && s.singlePoint !== 'fire') { tr.pending = true; this.counters.weak++; }
    else this._fire(tr, c, events, false);
    return events;
  }

  // Convenience for whole scans: add every candidate, then advance the clock.
  update(candidates, t) {
    let events = [];
    for (const c of candidates) events = events.concat(this.add(c));
    return events.concat(this.tick(t));
  }

  _fire(tr, c, events, confirmed) {
    const s = this.s;
    if (tr.fired) return;
    // The same ball coming up off the floor under a hit that was just counted.
    if (s.bounceGuard > 0 && c.H !== undefined && c.Y > c.H - 0.6) {
      for (const g of this.guards) {
        if (c.t < g.until && Math.abs(c.X - g.X) < 0.4) { this.counters.bounce++; tr.strip = true; return; }
      }
    }
    while (this.fired.length && c.t - this.fired[0] > 1) this.fired.shift();
    if (this.fired.length >= s.maxHitsPerSecond) { this.counters.rateLimited++; return; }
    this.fired.push(c.t);
    tr.fired = true;
    this.counters.hits++;
    if (s.bounceGuard > 0) {
      this.guards = this.guards.filter((g) => g.until > c.t);
      this.guards.push({ X: c.X, until: c.t + s.bounceGuard });
    }
    events.push({
      type: 'hit', id: tr.id, t: tr.firstT, tSeen: c.t,
      x: Math.min(1, Math.max(0, c.u / STAGE_W)), y: Math.min(1, Math.max(0, c.v / STAGE_H)),
      u: c.u, v: c.v, X: c.X, Y: c.Y,
      sensor: c.sensor, n: c.n, core: c.core, width: c.width, range: c.range,
      intensity: c.intensity, kind: c.kind, confirmed,
    });
  }

  _obstruct(tr, events) {
    if (tr.state === 'obstruction') return;
    tr.state = 'obstruction';
    tr.pending = false;
    this.counters.obstructions++;
    events.push({ type: 'obstruction', id: tr.id, X: tr.X, Y: tr.Y, u: tr.u, v: tr.v, width: tr.width, strip: tr.strip });
  }

  // Advance the clock: forget what has gone, promote what stays, report what never moves.
  tick(t) {
    const s = this.s, events = [];
    if (t > this.now) this.now = t;
    t = this.now;
    for (let i = this.tracks.length - 1; i >= 0; i--) {
      const tr = this.tracks[i];
      const obstruction = tr.state === 'obstruction';
      if (t - tr.lastT > (obstruction ? s.clearTime : s.mergeWindow)) {
        this.tracks.splice(i, 1);
        if (obstruction) events.push({ type: 'clear', id: tr.id });
        continue;
      }
      if (obstruction && !tr.absorbed && s.absorbAfter > 0 && t - tr.restSince >= s.absorbAfter) {
        tr.absorbed = true;
        this.counters.absorbed++;
        events.push({ type: 'absorb', id: tr.id, X: tr.X, Y: tr.Y, seenBy: tr.seenBy });
      }
    }
    return events;
  }

  // Obstructions for status displays.
  obstructions() {
    const list = [];
    for (const tr of this.tracks) {
      if (tr.state !== 'obstruction') continue;
      list.push({
        id: tr.id,
        x: Math.round(tr.u / STAGE_W * 1000) / 1000, y: Math.round(tr.v / STAGE_H * 1000) / 1000,
        widthM: Math.round(tr.width * 100) / 100,
        ageS: Math.round((this.now - tr.firstT) * 10) / 10,
        strip: tr.strip, absorbed: tr.absorbed, sensors: Object.keys(tr.seenBy),
      });
    }
    return list;
  }
}

module.exports = { DEFAULTS, resolve, Background, Detector, HitMerger, Shadow, FINE, NFINE, WIDE };
