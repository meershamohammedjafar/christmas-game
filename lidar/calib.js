'use strict';
// Calibration maths: fit the map from sensor metres (x, y) to stage pixels (u, v).
//
// Every map here is a 2x3 matrix m = [a, b, c, d, e, f]:
//     u = a*x + b*y + c        v = d*x + e*y + f
// Two models:
//   similarity  rotation + one scale + shift, with or without a reflection (4 numbers and a
//               mirror flag). This is what a scan plane parallel to the wall gives. Needs 2 points.
//   affine      6 free numbers. Needs 3 points that are not in a line. The only real cause of
//               a non-similarity map is a wall that does not show the stage with square pixels
//               (a plane tilted by 2 degrees stretches one axis by 0.06%, far below the noise).
// A projective map (homography) is never physically needed and extrapolates worse, so there
// is none. A similarity is held by the long horizontal baseline and extrapolates well to the
// parts of the wall without targets; an affine fit does not. Affine is therefore chosen only
// when the targets span both axes and it wins leave-one-out clearly.
//
// The wall is 5 m x 2 m by default (2000 x 800 px, 400 px per metre) with its bottom edge
// 0.4 m above the stage floor, and the sensor sits just under the bottom edge at the centre.
// Width, height and the floor gap are options, so another wall only needs other numbers.

const STAGE_W = 2000;
const STAGE_H = 800;

function apply(m, x, y) {
  return { u: m[0] * x + m[1] * y + m[2], v: m[3] * x + m[4] * y + m[5] };
}

// The matrix of the opposite direction (stage pixels -> sensor metres), or null.
function invert(m) {
  const det = m[0] * m[4] - m[1] * m[3];
  if (!(Math.abs(det) > 1e-12)) return null;
  const a = m[4] / det, b = -m[1] / det, d = -m[3] / det, e = m[0] / det;
  return [a, b, -(a * m[2] + b * m[5]), d, e, -(d * m[2] + e * m[5])];
}

// Scale, rotation and shape of a matrix. scaleU and scaleV are pixels per metre along the
// stage axes (lengths of the two rows); for a similarity they are equal.
function describe(m) {
  const scaleU = Math.hypot(m[0], m[1]);
  const scaleV = Math.hypot(m[3], m[4]);
  const det = m[0] * m[4] - m[1] * m[3];
  const cos = (m[0] * m[3] + m[1] * m[4]) / (scaleU * scaleV || 1);
  return {
    scaleU,
    scaleV,
    scale: Math.sqrt(Math.abs(det)),
    mirror: det < 0,
    rotationDeg: Math.atan2(-m[1], m[0]) * 180 / Math.PI,
    // 0 when the stage axes are perpendicular in the sensor frame
    shearDeg: 90 - Math.acos(Math.max(-1, Math.min(1, cos))) * 180 / Math.PI,
  };
}

function sse(m, pts) {
  let s = 0;
  for (const p of pts) {
    const du = m[0] * p.x + m[1] * p.y + m[2] - p.u;
    const dv = m[3] * p.x + m[4] * p.y + m[5] - p.v;
    s += du * du + dv * dv;
  }
  return s;
}

// Least-squares similarity. Written with complex numbers: w = a*z + b, z = x + i*s*y, where
// s = -1 adds the reflection. Returns { matrix, sse } or null when the points coincide.
function fitSimilarity(pts, mirror) {
  const n = pts.length;
  if (n < 2) return null;
  const s = mirror ? -1 : 1;
  let mx = 0, my = 0, mu = 0, mv = 0;
  for (const p of pts) { mx += p.x; my += s * p.y; mu += p.u; mv += p.v; }
  mx /= n; my /= n; mu /= n; mv /= n;
  let re = 0, im = 0, zz = 0;
  for (const p of pts) {
    const x = p.x - mx, y = s * p.y - my, u = p.u - mu, v = p.v - mv;
    re += u * x + v * y;      // real part of w * conj(z)
    im += v * x - u * y;
    zz += x * x + y * y;
  }
  if (!(zz > 1e-9)) return null;
  const aRe = re / zz, aIm = im / zz;
  const matrix = [aRe, -aIm * s, mu - (aRe * mx - aIm * my), aIm, aRe * s, mv - (aIm * mx + aRe * my)];
  return { matrix, sse: sse(matrix, pts) };
}

// Least-squares affine map, or null when the points lie (nearly) on one line.
function fitAffine(pts) {
  const n = pts.length;
  if (n < 3) return null;
  let mx = 0, my = 0, mu = 0, mv = 0;
  for (const p of pts) { mx += p.x; my += p.y; mu += p.u; mv += p.v; }
  mx /= n; my /= n; mu /= n; mv /= n;
  let sxx = 0, sxy = 0, syy = 0, sxu = 0, syu = 0, sxv = 0, syv = 0;
  for (const p of pts) {
    const x = p.x - mx, y = p.y - my, u = p.u - mu, v = p.v - mv;
    sxx += x * x; sxy += x * y; syy += y * y;
    sxu += x * u; syu += y * u; sxv += x * v; syv += y * v;
  }
  const det = sxx * syy - sxy * sxy;
  // Relative test: the thin direction of the point cloud must be at least ~3% of the long one.
  if (!(det > 1e-3 * (sxx + syy) * (sxx + syy))) return null;
  const a = (sxu * syy - syu * sxy) / det, b = (syu * sxx - sxu * sxy) / det;
  const d = (sxv * syy - syv * sxy) / det, e = (syv * sxx - sxv * sxy) / det;
  const matrix = [a, b, mu - a * mx - b * my, d, e, mv - d * mx - e * my];
  return { matrix, sse: sse(matrix, pts) };
}

// Leave-one-out: for each point, fit the others and measure how far that fit puts the point
// from its target (stage pixels). Returns an array of misses, or null when a sub-fit fails.
function leaveOneOut(pts, fit) {
  const out = [];
  for (let i = 0; i < pts.length; i++) {
    const rest = pts.filter((_, k) => k !== i);
    const f = fit(rest);
    if (!f) return null;
    const q = apply(f.matrix, pts[i].x, pts[i].y);
    out.push({ miss: Math.hypot(q.u - pts[i].u, q.v - pts[i].v), fit: f, rest });
  }
  return out;
}

function rms(list) {
  let s = 0;
  for (const v of list) s += v * v;
  return Math.sqrt(s / list.length);
}

// Distance (pixels) from a stage point to the stage rectangle; 0 inside.
function outsideStage(u, v, w, h) {
  const du = u < 0 ? -u : u > w ? u - w : 0;
  const dv = v < 0 ? -v : v > h ? v - h : 0;
  return Math.hypot(du, dv);
}

const round = (v, digits) => {
  if (v === null || v === undefined || !isFinite(v)) return null;
  const k = Math.pow(10, digits);
  return Math.round(v * k) / k;
};

// The full calibration result for a set of points [{ x, y, u, v, id? }]:
// x, y in sensor metres (where the probe was seen), u, v in stage pixels (the target shown).
//
// options: stageW, stageH    stage size in pixels (2000 x 800)
//          wallWidth         the real width of the wall in metres, for the width check (5)
//          wallHeight        its real height; null = what square pixels give (2 for 5 m width)
//          allowAffine       false: never choose the affine model
//          probe             'ball' or 'hand'; a hand is seen at a different place on the
//                            upper and lower rows, which an affine fit would take for stretch
function solve(points, options) {
  const o = Object.assign({ stageW: STAGE_W, stageH: STAGE_H, wallWidth: 5, wallHeight: null, allowAffine: true, probe: 'ball' }, options);
  const pts = (points || []).filter((p) => p && [p.x, p.y, p.u, p.v].every(Number.isFinite));
  const n = pts.length;
  if (n < 2) return { ok: false, error: 'need-2-points', n };

  // --- similarity, both mirror states ---
  const plain = fitSimilarity(pts, false);
  const flipped = fitSimilarity(pts, true);
  if (!plain || !flipped) return { ok: false, error: 'points-coincide', n };
  const better = plain.sse <= flipped.sse ? plain : flipped;
  const worse = better === plain ? flipped : plain;
  // The sensor sits just outside the wall. With two points (or all points on one line) both
  // mirror states fit equally well, and this is the only thing that tells them apart.
  const plausible = (f) => {
    const d = describe(f.matrix);
    const out = outsideStage(f.matrix[2], f.matrix[5], o.stageW, o.stageH);
    return out > 0 && out / d.scale <= 1.5;
  };
  let sim = better;
  let mirrorDecided = 'data';
  if (!(worse.sse > 9 * better.sse + n * 4 * 9)) {      // 3 px of slack per coordinate
    const pb = plausible(better), pw = plausible(worse);
    if (pb !== pw) { sim = pb ? better : worse; mirrorDecided = 'prior'; }
    else mirrorDecided = 'undecided';
  }
  const mirror = sim === flipped;
  const fitSim = (list) => fitSimilarity(list, mirror);
  const simShape = describe(sim.matrix);
  const cmSim = 100 / simShape.scale;                   // centimetres per stage pixel

  const looSim = n >= 3 ? leaveOneOut(pts, fitSim) : null;
  const looSimCm = looSim ? rms(looSim.map((l) => l.miss)) * cmSim : null;
  // Scatter of one coordinate of one touch, estimated from the residuals (4 numbers fitted).
  const sdCm = n >= 3 ? Math.sqrt(sim.sse / (2 * n - 4)) * cmSim : null;

  // --- which point looks wrong (needs 5: with 4 the blame cannot be assigned) ---
  let flagged = -1;
  if (looSim && n >= 5) {
    const stats = looSim.map((l, i) => {
      let cx = 0, cy = 0;
      for (const p of l.rest) { cx += p.x; cy += p.y; }
      cx /= l.rest.length; cy /= l.rest.length;
      let spread = 0;
      for (const p of l.rest) spread += (p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy);
      const lever = 1 / l.rest.length + ((pts[i].x - cx) * (pts[i].x - cx) + (pts[i].y - cy) * (pts[i].y - cy)) / spread;
      return {
        t: l.miss * cmSim / Math.sqrt(1 + lever),
        sd: Math.sqrt(l.fit.sse / (2 * l.rest.length - 4)) * cmSim,   // scatter of the others
      };
    });
    const minSd = Math.min(...stats.map((s) => s.sd));
    let worst = 0;
    for (let i = 1; i < n; i++) if (stats[i].t > stats[worst].t) worst = i;
    const w = stats[worst];
    // Without the bad point the others must agree well, or the blame is not clear.
    if (w.t > 10 && w.t > 4 * Math.max(w.sd, 2.5) && w.sd <= 1.5 * minSd + 1e-9) flagged = worst;
  }
  const inconsistent = sdCm !== null && sdCm > 5;

  // --- affine, and whether it may replace the similarity ---
  const aff = fitAffine(pts);
  const looAff = aff && n >= 4 ? leaveOneOut(pts, fitAffine) : null;
  const affShape = aff ? describe(aff.matrix) : null;
  const looAffCm = looAff ? rms(looAff.map((l) => l.miss)) * (100 / affShape.scale) : null;
  let us = [], vs = [];
  for (const p of pts) { us.push(p.u); vs.push(p.v); }
  const spanU = (Math.max(...us) - Math.min(...us)) / o.stageW;
  const spanV = (Math.max(...vs) - Math.min(...vs)) / o.stageH;

  // Vertical stretch of the stage against real metres, with a jackknife standard error.
  let stretch = null;
  if (aff && n >= 4) {
    const value = affShape.scaleV / affShape.scaleU;
    let se = null;
    if (looAff && n >= 5) {
      const parts = looAff.map((l) => { const d = describe(l.fit.matrix); return d.scaleV / d.scaleU; });
      const mean = parts.reduce((a, b) => a + b, 0) / n;
      se = Math.sqrt((n - 1) / n * parts.reduce((a, b) => a + (b - mean) * (b - mean), 0));
    }
    stretch = { value, se, warn: se !== null && Math.abs(value - 1) > Math.max(0.015, 3 * se) };
  }

  let reason = 'similarity is the default';
  let useAffine = false;
  if (!o.allowAffine) reason = 'affine is switched off';
  else if (o.probe === 'hand') reason = 'a hand probe is seen differently on each row: similarity only';
  else if (!aff || looAffCm === null) reason = 'too few points for an affine fit';
  else if (n - (flagged >= 0 ? 1 : 0) < 6) reason = 'affine needs 6 good points';
  else if (spanU < 0.5 || spanV < 0.5) reason = 'targets do not span half of both axes, so an affine fit would extrapolate';
  else if (!(looAffCm <= 0.7 * looSimCm && looSimCm - looAffCm >= 1)) reason = 'affine does not beat similarity clearly in leave-one-out';
  else if (Math.abs(affShape.scaleV / affShape.scaleU - 1) >= 0.10 || Math.abs(affShape.shearDeg) >= 2) reason = 'the affine fit is too far from a real wall (stretch over 10% or sheared)';
  else { useAffine = true; reason = 'affine wins leave-one-out clearly and the targets span the wall'; }

  const chosen = useAffine ? aff : sim;
  const shape = useAffine ? affShape : simShape;
  const cmU = 100 / shape.scaleU, cmV = 100 / shape.scaleV;
  const loo = useAffine ? looAff : looSim;
  const outPoints = pts.map((p, i) => {
    const q = apply(chosen.matrix, p.x, p.y);
    const du = (q.u - p.u) * cmU, dv = (q.v - p.v) * cmV;
    return {
      id: p.id === undefined ? i : p.id,
      x: p.x, y: p.y, u: p.u, v: p.v,
      fitU: round(q.u, 1), fitV: round(q.v, 1),
      duCm: round(du, 2), dvCm: round(dv, 2),
      residualCm: round(Math.hypot(du, dv), 2),
      looCm: loo ? round(loo[i].miss * 100 / shape.scale, 2) : null,
      flagged: i === flagged,
    };
  });
  const rmsCm = Math.sqrt(outPoints.reduce((a, p) => a + p.residualCm * p.residualCm, 0) / n);

  // Expected 95% error at the worst wall corner: how far the fit can be off where no target is.
  let worstCm = null;
  if (sdCm !== null) {
    let cu = 0, cv = 0;
    for (const p of pts) { cu += p.u; cv += p.v; }
    cu /= n; cv /= n;
    let spread = 0;
    for (const p of pts) spread += (p.u - cu) * (p.u - cu) + (p.v - cv) * (p.v - cv);
    let far = 0;
    for (const [u, v] of [[0, 0], [o.stageW, 0], [0, o.stageH], [o.stageW, o.stageH]]) {
      far = Math.max(far, Math.sqrt(1 / n + ((u - cu) * (u - cu) + (v - cv) * (v - cv)) / spread));
    }
    worstCm = 1.15 * 2.45 * sdCm * far;
  }

  const widthM = o.stageW / shape.scaleU;
  const heightM = o.stageH / shape.scaleV;
  const sensorOut = outsideStage(chosen.matrix[2], chosen.matrix[5], o.stageW, o.stageH) / shape.scale;
  // Where the sensor is, as the fit sees it: it must sit just outside the picture.
  const sensorV = chosen.matrix[5], sensorU = chosen.matrix[2];
  const side = sensorV > o.stageH ? 'bottom' : sensorV < 0 ? 'top' : sensorU < 0 ? 'left' : sensorU > o.stageW ? 'right' : 'inside';
  const sensor = {
    u: round(sensorU, 1),
    v: round(sensorV, 1),
    side,                                               // which edge of the picture it is beyond
    fromLeftM: round(sensorU / shape.scaleU, 3),
    aboveTopM: round(-sensorV / shape.scaleV, 3),
    belowBottomM: round((sensorV - o.stageH) / shape.scaleV, 3),
    outsideM: round(sensorOut, 3),
    plausible: sensorOut > 0 && sensorOut <= 1.5,
  };

  // --- traffic lights for the review screen ---
  const checks = [];
  const add = (id, level, text) => checks.push({ id, level, text });
  if (n < 4) add('points', 'red', n + ' points: too few to check the fit. Use 4 or more, far left and far right included.');
  else add('points', 'green', n + ' points');
  if (spanU < 0.5) add('span', 'red', 'The targets cover less than half of the wall width.');
  if (mirrorDecided === 'undecided') add('mirror', 'red', 'Left/right orientation is not decided: add a target on another row.');
  else if (spanV < 0.1) add('rows', 'amber', 'All targets are on one row.');
  if (n >= 3) {
    add('rms', rmsCm <= 3.5 ? 'green' : rmsCm <= 6 ? 'amber' : 'red', 'Residual RMS ' + rmsCm.toFixed(1) + ' cm');
    add('worst', worstCm <= 5 ? 'green' : worstCm <= 8 ? 'amber' : 'red', 'Expected worst error on the wall ' + worstCm.toFixed(1) + ' cm');
  }
  const widthOff = Math.abs(widthM / o.wallWidth - 1);
  add('width', widthOff <= 0.015 ? 'green' : widthOff <= 0.04 ? 'amber' : 'red',
    'Measured wall width ' + widthM.toFixed(2) + ' m (setting: ' + Number(o.wallWidth).toFixed(2) + ' m)' +
    (widthOff > 0.015 ? '. If the measured value is the real width of the picture, enter it in the settings. Otherwise: is "Size of what you hold on the targets" right, and does the picture fill the wall (full screen, display scaling)?' : ''));
  const where = side === 'bottom' ? sensor.belowBottomM.toFixed(2) + ' m below the bottom edge'
    : side === 'top' ? sensor.aboveTopM.toFixed(2) + ' m above the top edge'
      : side === 'inside' ? 'inside the picture' : sensor.outsideM.toFixed(2) + ' m beyond the ' + side + ' edge';
  add('sensor', sensor.plausible ? 'green' : 'red',
    'Sensor ' + where + ', ' + sensor.fromLeftM.toFixed(2) + ' m from the left' + (sensor.plausible ? '' : ': that cannot be right'));
  // The picture must have the shape of the stage, or a similarity cannot fit it.
  if (o.wallHeight > 0 && Math.abs((o.wallWidth / o.wallHeight) / (o.stageW / o.stageH) - 1) > 0.02) {
    add('shape', 'amber', 'The wall settings (' + Number(o.wallWidth).toFixed(2) + ' m x ' + Number(o.wallHeight).toFixed(2) +
      ' m) do not have the shape of the ' + o.stageW + ' x ' + o.stageH + ' stage: the picture is stretched, or a setting is wrong.');
  }
  if (stretch && stretch.warn) {
    // The likely cause first: a probe that leans is seen up to planeOffset x tan(angle) away
    // from the ring, and it leans the other way on the upper row than on the lower one.
    add('stretch', 'amber', 'The rows of targets measure ' + Math.abs((stretch.value - 1) * 100).toFixed(1) + '% ' + (stretch.value > 1 ? 'closer together' : 'further apart') +
      ' than they should: the probe was not held square to the wall on one of the rows (redo that row), or the wall does not show the picture with square pixels.');
  }
  if (flagged >= 0) add('outlier', 'red', 'Target ' + (flagged + 1) + ' does not agree with the others: redo it.');
  else if (inconsistent) add('outlier', 'red', 'The points do not agree with each other (scatter ' + sdCm.toFixed(1) + ' cm). Add or redo targets.');
  if (useAffine) add('model', 'amber', 'The fit allows for a stretched picture ("Allow for a stretched picture" is on). If the picture is not really stretched, a probe held differently on the two rows makes this fit worse: switch the setting off.');
  const level = checks.some((c) => c.level === 'red') ? 'red' : checks.some((c) => c.level === 'amber') ? 'amber' : 'green';

  return {
    ok: true,
    n,
    model: useAffine ? 'affine' : 'similarity',
    reason,
    mirror: shape.mirror,
    mirrorDecided,
    matrix: chosen.matrix.slice(),
    inverse: invert(chosen.matrix),
    scale: shape.scale,           // stage pixels per metre
    scaleU: shape.scaleU,
    scaleV: shape.scaleV,
    rotationDeg: round(shape.rotationDeg, 3),
    widthM: round(widthM, 3),
    heightM: round(heightM, 3),
    rmsCm: round(rmsCm, 2),
    looRmsCm: round(useAffine ? looAffCm : looSimCm, 2),
    sdCm: round(sdCm, 2),
    worstCm: round(worstCm, 2),
    stretch: stretch ? { value: round(stretch.value, 4), se: round(stretch.se, 4), warn: stretch.warn } : null,
    sensor,
    points: outPoints,
    outliers: flagged >= 0 ? [outPoints[flagged].id] : [],
    inconsistent,
    spanU: round(spanU, 3),
    spanV: round(spanV, 3),
    // Both fits side by side, so the review screen can show why one was chosen.
    compare: {
      similarity: { rmsCm: round(Math.sqrt(sim.sse / n) * cmSim, 2), looRmsCm: round(looSimCm, 2) },
      affine: aff ? { rmsCm: round(Math.sqrt(aff.sse / n) * 100 / affShape.scale, 2), looRmsCm: round(looAffCm, 2), shearDeg: round(affShape.shearDeg, 2) } : null,
    },
    // The two similarity solutions; while the mirror is undecided a caller may need both.
    alternatives: { plain: plain.matrix.slice(), mirrored: flipped.matrix.slice() },
    checks,
    level,
  };
}

// Calibration targets in stage pixels, in the order they are shown. Far-apart targets come
// first: after two of them a provisional fit tells where the next one should appear.
//   'reach'  two rows a person can press the probe on while standing on the floor, across
//            the full width
//   'full'   the whole wall: rows near the top and bottom edges and one across the middle.
//            On the 2 m wall the top row is 2.2 m above the stage floor: an arm's stretch,
//            or the ball on a short stick.
// No target is placed low at the centre, where a sensor under the bottom edge is so close
// that the probe fills a large part of its view.
// options: wallWidth (m), wallHeight (m; null = from the stage's shape),
//          wallBottom (height of the wall's bottom edge above the floor, m),
//          reachHeight (how high above the floor the technician can press the probe, m)
function targets(preset, options) {
  const o = Object.assign({ stageW: STAGE_W, stageH: STAGE_H, wallWidth: 5, wallHeight: null, wallBottom: 0.4, reachHeight: 1.8 }, options);
  const pxPerM = o.stageW / o.wallWidth;
  const wallH = o.wallHeight > 0 ? o.wallHeight : o.stageH / pxPerM;
  const pxPerMV = o.stageH / wallH;
  const inset = Math.min(0.4, o.wallWidth * 0.04);
  const edge = Math.min(0.4, wallH * 0.1);              // rows stay this far inside the picture
  const cols = [inset, o.wallWidth * 0.347, o.wallWidth * 0.653, o.wallWidth - inset];
  let list;
  if (preset === 'full') {
    const top = edge, mid = wallH / 2, bottom = wallH - edge;
    const midCol = o.wallWidth / 2;
    list = [[cols[0], bottom], [cols[3], bottom], [cols[3], top], [cols[0], top],
      [midCol, top], [cols[0], mid], [cols[3], mid], [midCol, mid]];
  } else if (preset === 'reach') {
    // Heights above the wall's bottom edge. The upper row is as high as the technician can
    // press the probe; the lower row 0.4 m up (0.3 m when the reachable band is narrow, as on
    // a wall that starts a metre above the floor). The rows stay 0.5 m apart and on the wall.
    const reach = o.reachHeight - o.wallBottom;
    const lowerUp = Math.min(0.4, Math.max(0.3, reach - 0.5));
    const upperUp = Math.min(wallH - edge, Math.max(reach, lowerUp + 0.5));
    const lower = wallH - lowerUp, upper = wallH - upperUp;
    list = [[cols[0], lower], [cols[3], lower], [cols[3], upper], [cols[0], upper],
      [cols[1], upper], [cols[1], lower], [cols[2], lower], [cols[2], upper]];
  } else {
    return null;
  }
  return list.map(([x, y], i) => ({ id: i, u: Math.round(x * pxPerM), v: Math.round(y * pxPerMV) }));
}

module.exports = { STAGE_W, STAGE_H, apply, invert, describe, fitSimilarity, fitAffine, solve, targets };
