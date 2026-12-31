// Original procedural Airbus A320neo exterior model generator for FlightSimulator.
// License: CC0 / project-owned original geometry. No external assets are used.
// Generates models/a320.obj and models/a320.mtl only.
// Local frame: +X right, +Y up, -Z forward (nose), metres.
//
// Envelope: length 37.6 m, wingspan 35.8 m with Airbus sharklets (34.1 m bare wing),
// height 11.76 m. Livery: Airbus "neo" house scheme (white fuselage, navy swept
// rear fuselage and fin with a pale "neo" wordmark, blue "A320 AIRBUS" titles).
// Animated parts (flaps, outboard flaps, slats, spoilers, ailerons, elevators,
// rudder, gear, lights, LEAP-1A fans) are procedural attached meshes anchored by
// AircraftCatalog::makeAirbusA320(); this file provides the fixed airframe.
'use strict';

const fs = require('fs');
const path = require('path');
const OUT = path.resolve(__dirname, '..', 'models');

const rad = (d) => (d * Math.PI) / 180;
const lerp = (a, b, t) => a + (b - a) * t;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const smoothstep = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const len = (a) => Math.sqrt(dot(a, a));
const norm = (a) => { const l = len(a); return l > 1e-9 ? mul(a, 1 / l) : [0, 1, 0]; };

// ---------------------------------------------------------------------------
// Mesh container with smooth-normal lofting (same conventions as the 737 generator)
// ---------------------------------------------------------------------------
class Mesh {
  constructor() {
    this.groups = new Map();
    this.order = [];
  }
  _push(tri, mat) {
    if (!this.groups.has(mat)) { this.groups.set(mat, []); this.order.push(mat); }
    this.groups.get(mat).push(tri);
  }
  flatTri(a, b, c, mat) {
    const cr = cross(sub(b, a), sub(c, a));
    if (len(cr) < 1e-10) return;
    const n = norm(cr);
    this._push({ a, b, c, na: n, nb: n, nc: n }, mat);
  }
  triOut(a, b, c, mat, outward) {
    const cr = cross(sub(b, a), sub(c, a));
    if (len(cr) < 1e-10) return;
    const n = norm(cr);
    if (dot(n, outward) >= 0) this._push({ a, b, c, na: n, nb: n, nc: n }, mat);
    else { const nn = mul(n, -1); this._push({ a, b: c, c: b, na: nn, nb: nn, nc: nn }, mat); }
  }
  // Triangle with a separate normal at each corner (smooth shading); winding is flipped
  // when needed so the face stays front-facing for the given outward normals.
  triSmooth(a, b, c, mat, na, nb, nc) {
    const cr = cross(sub(b, a), sub(c, a));
    if (len(cr) < 1e-10) return;
    const avg = add(add(na, nb), nc);
    if (dot(cr, avg) >= 0) this._push({ a, b, c, na, nb, nc }, mat);
    else this._push({ a, b: c, c: b, na, nb: nc, nc: nb }, mat);
  }
  quad(a, b, c, d, mat) {
    this.flatTri(a, b, c, mat);
    this.flatTri(a, c, d, mat);
  }
  loft(grid, matFn, opts = {}) {
    const closedU = opts.closedU !== false;
    const nv = grid.length, nu = grid[0].length;
    const uMax = nu - 1;
    let flip = !!opts.flip;
    if (opts.autoOrient) {
      let c = [0, 0, 0], cnt = 0;
      for (const row of grid) for (const p of row) { c[0] += p[0]; c[1] += p[1]; c[2] += p[2]; cnt++; }
      c = mul(c, 1 / cnt);
      let score = 0;
      for (let v = 0; v < nv - 1; v++) {
        for (let u = 0; u < uMax; u++) {
          const u1 = (u + 1) % nu;
          const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1];
          const n = cross(sub(p01, p00), sub(p11, p00));
          const fc = mul(add(add(p00, p01), p11), 1 / 3);
          score += dot(n, sub(fc, c));
        }
      }
      if (score < 0) flip = !flip;
    }
    if (opts.inward) flip = !flip;
    const nrm = Array.from({ length: nv }, () => Array.from({ length: nu }, () => [0, 0, 0]));
    const faces = [];
    for (let v = 0; v < nv - 1; v++) {
      for (let u = 0; u < uMax; u++) {
        const u1 = (u + 1) % nu;
        const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1], p10 = grid[v + 1][u];
        let n1 = cross(sub(p01, p00), sub(p11, p00));
        let n2 = cross(sub(p11, p00), sub(p10, p00));
        if (flip) { n1 = mul(n1, -1); n2 = mul(n2, -1); }
        const acc = (i, j, n) => { nrm[i][j] = add(nrm[i][j], n); };
        acc(v, u, n1); acc(v, u1, n1); acc(v + 1, u1, n1);
        acc(v, u, n2); acc(v + 1, u1, n2); acc(v + 1, u, n2);
        const center = mul(add(add(add(p00, p01), p11), p10), 0.25);
        const mat = typeof matFn === 'function' ? matFn(center, u, v) : matFn;
        faces.push({ v, u, u1, mat });
      }
    }
    for (const row of nrm) for (let u = 0; u < nu; u++) row[u] = norm(row[u]);
    const emit = (vi, ui, vj, uj, vk, uk, mat) => {
      this._push({ a: grid[vi][ui], b: grid[vj][uj], c: grid[vk][uk], na: nrm[vi][ui], nb: nrm[vj][uj], nc: nrm[vk][uk] }, mat);
    };
    for (const f of faces) {
      emit(f.v, f.u, f.v, f.u1, f.v + 1, f.u1, f.mat);
      emit(f.v, f.u, f.v + 1, f.u1, f.v + 1, f.u, f.mat);
    }
  }
  box(center, half, mat) {
    const [cx, cy, cz] = center, [hx, hy, hz] = half;
    const p = (x, y, z) => [cx + x * hx, cy + y * hy, cz + z * hz];
    const p000 = p(-1, -1, -1), p100 = p(1, -1, -1), p110 = p(1, 1, -1), p010 = p(-1, 1, -1);
    const p001 = p(-1, -1, 1), p101 = p(1, -1, 1), p111 = p(1, 1, 1), p011 = p(-1, 1, 1);
    this.quad(p010, p110, p111, p011, mat);
    this.quad(p000, p001, p101, p100, mat);
    this.quad(p000, p100, p110, p010, mat);
    this.quad(p101, p001, p011, p111, mat);
    this.quad(p001, p000, p010, p011, mat);
    this.quad(p100, p101, p111, p110, mat);
  }
  beam(a, b, halfW, halfH, mat, upHint) {
    const dir = sub(b, a);
    const L = len(dir);
    if (L < 1e-5) return;
    const yAxis = mul(dir, 1 / L);
    const ref = upHint || (Math.abs(yAxis[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0]);
    const zAxis = norm(cross(ref, yAxis));
    const xAxis = norm(cross(yAxis, zAxis));
    const pt = (sx, sy, sz) => add(add(add(a, mul(yAxis, (sy + 1) * 0.5 * L)), mul(xAxis, sx * halfW)), mul(zAxis, sz * halfH));
    const p000 = pt(-1, -1, -1), p100 = pt(1, -1, -1), p110 = pt(1, 1, -1), p010 = pt(-1, 1, -1);
    const p001 = pt(-1, -1, 1), p101 = pt(1, -1, 1), p111 = pt(1, 1, 1), p011 = pt(-1, 1, 1);
    this.quad(p010, p110, p111, p011, mat);
    this.quad(p000, p001, p101, p100, mat);
    this.quad(p000, p100, p110, p010, mat);
    this.quad(p101, p001, p011, p111, mat);
    this.quad(p001, p000, p010, p011, mat);
    this.quad(p100, p101, p111, p110, mat);
  }
  discZ(center, rx, ry, mat, segs = 24, facing = -1) {
    const [cx, cy, cz] = center;
    for (let s = 0; s < segs; s++) {
      const a0 = (Math.PI * 2 * s) / segs, a1 = (Math.PI * 2 * (s + 1)) / segs;
      const p0 = [cx + Math.cos(a0) * rx, cy + Math.sin(a0) * ry, cz];
      const p1 = [cx + Math.cos(a1) * rx, cy + Math.sin(a1) * ry, cz];
      if (facing < 0) this.flatTri(center, p1, p0, mat); else this.flatTri(center, p0, p1, mat);
    }
  }
  fan(center, pts, mat, outward) {
    for (let s = 0; s < pts.length - 1; s++) this.triOut(center, pts[s], pts[s + 1], mat, outward);
  }
  ringStrip(outer, inner, mat, outward) {
    const n = outer.length;
    for (let s = 0; s < n; s++) {
      const s1 = (s + 1) % n;
      this.triOut(outer[s], outer[s1], inner[s1], mat, outward);
      this.triOut(outer[s], inner[s1], inner[s], mat, outward);
    }
  }
  strip(a, b, mat, outward) {
    const n = a.length;
    for (let s = 0; s < n - 1; s++) {
      this.triOut(a[s], a[s + 1], b[s + 1], mat, outward);
      this.triOut(a[s], b[s + 1], b[s], mat, outward);
    }
  }
  // Surface of revolution around Z through (cx, cy). profile entries: [z, r, mat?]
  lathe(cx, cy, profile, segs, opts = {}) {
    const grid = profile.map(([z, r]) => {
      const row = [];
      for (let s = 0; s < segs; s++) {
        const a = (Math.PI * 2 * s) / segs;
        row.push([cx + Math.cos(a) * r, cy + Math.sin(a) * r, z]);
      }
      return row;
    });
    const nrm = Array.from({ length: grid.length }, () => Array.from({ length: segs }, () => [0, 0, 0]));
    const flipBase = !!opts.inward;
    const faces = [];
    for (let v = 0; v < grid.length - 1; v++) {
      for (let u = 0; u < segs; u++) {
        const u1 = (u + 1) % segs;
        const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1], p10 = grid[v + 1][u];
        let n1 = cross(sub(p01, p00), sub(p11, p00));
        let n2 = cross(sub(p11, p00), sub(p10, p00));
        if (flipBase) { n1 = mul(n1, -1); n2 = mul(n2, -1); }
        const acc = (i, j, n) => { nrm[i][j] = add(nrm[i][j], n); };
        acc(v, u, n1); acc(v, u1, n1); acc(v + 1, u1, n1);
        acc(v, u, n2); acc(v + 1, u1, n2); acc(v + 1, u, n2);
        faces.push({ v, u, u1, mat: profile[v + 1][2] || profile[v][2] || opts.mat || 'DarkMetal' });
      }
    }
    for (const row of nrm) for (let u = 0; u < segs; u++) row[u] = norm(row[u]);
    const emit = (vi, ui, vj, uj, vk, uk, mat) => {
      this._push({ a: grid[vi][ui], b: grid[vj][uj], c: grid[vk][uk], na: nrm[vi][ui], nb: nrm[vj][uj], nc: nrm[vk][uk] }, mat);
    };
    for (const f of faces) {
      emit(f.v, f.u, f.v, f.u1, f.v + 1, f.u1, f.mat);
      emit(f.v, f.u, f.v + 1, f.u1, f.v + 1, f.u, f.mat);
    }
  }
}

// Catmull-Rom interpolation for numeric key arrays
function catmull(keys, sub) {
  const out = [];
  const n = keys.length;
  for (let i = 0; i < n - 1; i++) {
    const p0 = keys[Math.max(0, i - 1)], p1 = keys[i], p2 = keys[i + 1], p3 = keys[Math.min(n - 1, i + 2)];
    const steps = (i === n - 2) ? sub + 1 : sub;
    for (let s = 0; s < steps; s++) {
      const t = s / sub, t2 = t * t, t3 = t2 * t;
      const row = [];
      for (let k = 0; k < p1.length; k++) {
        row.push(0.5 * ((2 * p1[k]) + (-p0[k] + p2[k]) * t + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * t2 + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * t3));
      }
      out.push(row);
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// Fuselage
// ---------------------------------------------------------------------------
// Key stations: [z, halfWidth, yBottom, yTop]
const FUSE_KEYS = [
  [-18.80, 0.035, -0.50, -0.42],
  [-18.72, 0.16, -0.66, -0.24],
  [-18.56, 0.36, -0.82, -0.04],
  [-18.32, 0.62, -0.98, 0.20],
  [-18.02, 0.90, -1.10, 0.54],
  [-17.68, 1.20, -1.20, 0.90],
  [-17.30, 1.46, -1.28, 1.24],
  [-16.85, 1.68, -1.38, 1.53],
  [-16.25, 1.84, -1.55, 1.78],
  [-15.60, 1.93, -1.74, 1.92],
  [-14.80, 1.97, -1.90, 2.00],
  [-13.60, 1.98, -1.98, 2.04],
  [-10.00, 1.98, -2.00, 2.06],
  [0.00, 1.98, -2.00, 2.06],
  [8.00, 1.98, -2.00, 2.06],
  [11.00, 1.97, -1.96, 2.06],
  [13.00, 1.93, -1.80, 2.05],
  [14.60, 1.82, -1.50, 2.04],
  [15.90, 1.62, -1.06, 2.02],
  [17.00, 1.32, -0.52, 1.99],
  [17.90, 0.98, 0.02, 1.96],
  [18.40, 0.70, 0.48, 1.92],
  [18.78, 0.38, 1.00, 1.86],
  [18.98, 0.14, 1.44, 1.76],
];
const FUSE_SAMPLES = catmull(FUSE_KEYS, 3);
const FUSE_P = 0.90; // nearly circular Airbus section, softly squared

function fusectionAt(z) {
  const S = FUSE_SAMPLES;
  if (z <= S[0][0]) return { w: S[0][1], yb: S[0][2], yt: S[0][3] };
  if (z >= S[S.length - 1][0]) return { w: S[S.length - 1][1], yb: S[S.length - 1][2], yt: S[S.length - 1][3] };
  for (let i = 0; i < S.length - 1; i++) {
    if (z >= S[i][0] && z <= S[i + 1][0]) {
      const t = (z - S[i][0]) / Math.max(1e-6, S[i + 1][0] - S[i][0]);
      return { w: lerp(S[i][1], S[i + 1][1], t), yb: lerp(S[i][2], S[i + 1][2], t), yt: lerp(S[i][3], S[i + 1][3], t) };
    }
  }
  const L = S[S.length - 1];
  return { w: L[1], yb: L[2], yt: L[3] };
}

// Point on fuselage at station z, angle a (0 = +X right side, pi/2 = top)
function fusePoint(z, a) {
  const { w, yb, yt } = fusectionAt(z);
  const yc = (yt + yb) * 0.5, hh = (yt - yb) * 0.5;
  const ca = Math.cos(a), sa = Math.sin(a);
  const x = w * Math.sign(ca) * Math.pow(Math.abs(ca), FUSE_P);
  const y = yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), FUSE_P);
  return [x, y, z];
}
function fuseNormal(z, a) {
  const { w, yb, yt } = fusectionAt(z);
  const yc = (yt + yb) * 0.5, hh = (yt - yb) * 0.5;
  const dz = 0.02, da = 0.02;
  const pa = sub(fusePoint(z, a + da), fusePoint(z, a - da));
  const pz = sub(fusePoint(z + dz, a), fusePoint(z - dz, a));
  let n = norm(cross(pa, pz));
  const radial = [Math.cos(a), Math.sin(a) * (hh / Math.max(0.2, w)), 0];
  if (dot(n, radial) < 0) n = mul(n, -1);
  return n;
}
function fuseOffset(z, a, off) {
  const p = fusePoint(z, a), n = fuseNormal(z, a);
  return add(p, mul(n, off));
}
function fuseAngleForY(z, y, side) {
  const { yb, yt } = fusectionAt(z);
  const yc = (yt + yb) * 0.5, hh = (yt - yb) * 0.5;
  const r = clamp((y - yc) / hh, -0.999, 0.999);
  const s = Math.sign(r) * Math.pow(Math.abs(r), 1 / FUSE_P);
  const a = Math.asin(s);
  return side > 0 ? a : Math.PI - a;
}
function fuseAtZY(z, y, side, off) {
  return fuseOffset(z, fuseAngleForY(z, y, side), off);
}
function fuseAtZA(z, aDeg, side, off) {
  const a = side > 0 ? rad(aDeg) : Math.PI - rad(aDeg);
  return fuseOffset(z, a, off);
}

// Livery base: white fuselage with a light grey belly. All graphics (navy swept
// tail, titles, wordmarks) are separate surface-following overlays built below so
// their edges stay crisp regardless of the hull tessellation.
function liveryMat(c) {
  const [x, y, z] = c; void x;
  const s = fusectionAt(z);
  const h = (y - s.yb) / Math.max(0.1, s.yt - s.yb);
  if (z < -18.59) return 'SkinWhite';          // white composite radome
  if (z < -18.55) return 'SkinSeam';           // radome joint ring
  const belly = 0.070 + 0.075 * smoothstep(10.5, 15.5, z);
  if (h < belly) return 'SkinBelly';
  return 'SkinWhite';
}

// Forward edge of the navy tail sweep as a function of height (metres). The curve
// starts low on the belly behind the wing and rises aft across the rear door up to
// the fin leading-edge root, like the Airbus "neo" house livery.
const TAIL_SWEEP = [
  [-2.10, 8.25],
  [-1.20, 9.35],
  [-0.86, 9.80],
  [-0.17, 10.90],
  [0.70, 11.35],
  [1.46, 11.60],
  [2.16, 11.86],
];
function tailSweepZ(y) {
  const K = TAIL_SWEEP;
  if (y <= K[0][0]) return K[0][1];
  for (let i = 0; i < K.length - 1; i++) {
    if (y <= K[i + 1][0]) {
      const t = (y - K[i][0]) / (K[i + 1][0] - K[i][0]);
      return lerp(K[i][1], K[i + 1][1], t);
    }
  }
  return K[K.length - 1][1];
}

// Surface-following navy paint overlay covering the rear fuselage and tail cone.
// Row 0 is the smooth sweep curve; the last row wraps up to the APU end.
function buildTailSweep(mesh) {
  const NU = 72, tailZ = 18.985;
  // Rows cluster near the tail cone where the hull curves up, keeping the overlay
  // safely outside the hull mesh everywhere
  const rows = [0.0, 0.06, 0.13, 0.21, 0.30, 0.40, 0.50, 0.60, 0.69, 0.77, 0.84, 0.90, 0.94, 0.97, 1.0];
  const grid = rows.map((t) => {
    const row = [];
    for (let u = 0; u < NU; u++) {
      const a = (Math.PI * 2 * u) / NU;
      const sa = Math.sin(a);
      const yRef = 0.03 + 2.03 * Math.sign(sa) * Math.pow(Math.abs(sa), FUSE_P);
      const zb = Math.min(tailSweepZ(yRef), 16.0);
      const z = zb + (tailZ - zb) * t;
      row.push(fuseOffset(z, a, 0.020));
    }
    return row;
  });
  mesh.loft(grid, 'SkinNavy', { closedU: true, autoOrient: true });
}

function buildFuselage(mesh) {
  // A slightly denser circumference keeps the nose and shoulder highlights clean
  // in the close aircraft preview without changing the aircraft silhouette.
  const NU = 64;
  const grid = [];
  for (const st of FUSE_SAMPLES) {
    const z = st[0];
    const row = [];
    for (let u = 0; u < NU; u++) row.push(fusePoint(z, (Math.PI * 2 * u) / NU));
    grid.push(row);
  }
  mesh.loft(grid, liveryMat, { closedU: true, autoOrient: true });

  // Nose radome tip cap and tail cone closure
  mesh.discZ([0, -0.46, -18.805], 0.045, 0.045, 'SkinGrey', 18, -1);
  mesh.discZ([0, 1.60, 18.985], 0.13, 0.15, 'SkinGrey', 20, +1);

  // Fine radome joint follows the rounded hull instead of reading as a flat ring.
  const radomeRing = [];
  for (let i = 0; i <= 64; i++) {
    const a = (Math.PI * 2 * i) / 64;
    radomeRing.push(fuseOffset(-18.60, a, 0.012));
  }
  for (let i = 0; i < radomeRing.length - 1; i++) {
    mesh.beam(radomeRing[i], radomeRing[i + 1], 0.006, 0.006, 'PanelLine');
  }

  // APU exhaust: protruding titanium tail pipe with a dark hollow core
  mesh.lathe(0, 1.60, [[18.72, 0.175], [18.92, 0.160], [19.06, 0.140]], 24, { mat: 'SkinTitanium' });
  mesh.discZ([0, 1.60, 19.062], 0.122, 0.122, 'Radome', 20, +1);
  mesh.lathe(0, 1.60, [[19.06, 0.140], [19.085, 0.126], [19.075, 0.122]], 24, { inward: true, mat: 'Radome' });

  // Tail skid shoe and APU drain mast under the tail cone
  mesh.beam([0, 1.24, 18.60], [0, 1.10, 18.94], 0.032, 0.045, 'DarkMetal');
  mesh.box([0, 1.24, 18.05], [0.018, 0.085, 0.05], 'DarkMetal');
  // Aft equipment-bay vent scoop under the tail cone
  mesh.box([0, 1.02, 17.35], [0.06, 0.055, 0.16], 'SkinNavy');

  // Navy paint sweep over the rear fuselage and tail cone
  buildTailSweep(mesh);
}

// ---------------------------------------------------------------------------
// Surface patch helpers on the fuselage
// ---------------------------------------------------------------------------
function roundedRectPts(zc, yc, hw, hh, r, sub = 3) {
  const pts = [];
  const corners = [[1, 1, 0], [-1, 1, 90], [-1, -1, 180], [1, -1, 270]];
  for (const [sx, sy, a0] of corners) {
    for (let i = 0; i <= sub; i++) {
      const a = rad(a0 + 90 * (i / sub));
      pts.push([zc + sx * (hw - r) + Math.cos(a) * r, yc + sy * (hh - r) + Math.sin(a) * r]);
    }
  }
  return pts;
}
function sidePoly(mesh, side, pts2, mat, off) {
  const zc = pts2.reduce((s, p) => s + p[0], 0) / pts2.length;
  const yc = pts2.reduce((s, p) => s + p[1], 0) / pts2.length;
  const pts = pts2.map(([z, y]) => fuseAtZY(z, y, side, off));
  const c = fuseAtZY(zc, yc, side, off);
  const nrm = fuseNormal(zc, fuseAngleForY(zc, yc, side));
  mesh.fan(c, pts.concat([pts[0]]), mat, nrm);
}

// A320 passenger window: pale outer rim, dark gasket and inset tinted glass pane
function sideWindow(mesh, zc, yc, hw, hh, r) {
  for (const side of [-1, 1]) {
    const outer2 = roundedRectPts(zc, yc, hw + 0.050, hh + 0.050, r + 0.044, 3);
    const gasket2 = roundedRectPts(zc, yc, hw + 0.020, hh + 0.020, r + 0.018, 3);
    const inner2 = roundedRectPts(zc, yc, hw, hh, r, 3);
    const outer = outer2.map(([z, y]) => fuseAtZY(z, y, side, 0.016));
    const gasket = gasket2.map(([z, y]) => fuseAtZY(z, y, side, 0.026));
    const inner = inner2.map(([z, y]) => fuseAtZY(z, y, side, 0.021));
    const mid = fuseAtZY(zc, yc, side, 0.021);
    const nrm = fuseNormal(zc, fuseAngleForY(zc, yc, side));
    mesh.ringStrip(outer, gasket, 'SkinSeam', nrm);
    mesh.ringStrip(gasket, inner, 'DarkMetal', nrm);
    mesh.fan(mid, inner.concat([inner[0]]), 'WindowGlass', nrm);
  }
}
function roundSeam(mesh, side, z0, z1, y0, y1, r, mat = 'SkinGrey', off = 0.013, hw = 0.010, hh = 0.005) {
  const pts = roundedRectPts((z0 + z1) * 0.5, (y0 + y1) * 0.5, (z1 - z0) * 0.5, (y1 - y0) * 0.5, r, 4);
  // Short steps keep every seam on the curved skin; long straight beams sink
  // into the hull between corners and vanish.
  const path = [];
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i], b = pts[(i + 1) % pts.length];
    const n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 0.10));
    for (let k = 0; k < n; k++) path.push([a[0] + (b[0] - a[0]) * (k / n), a[1] + (b[1] - a[1]) * (k / n)]);
  }
  let prev = null;
  for (let i = 0; i <= path.length; i++) {
    const [z, y] = path[i % path.length];
    const p = fuseAtZY(z, y, side, off);
    if (prev) mesh.beam(prev, p, hw, hh, mat);
    prev = p;
  }
}

// Rounded rectangle in (z, angleDeg) space for cockpit panes
function roundedRectZA(zc, ac, hz, ha, rz, ra, sub = 3) {
  const pts = [];
  const corners = [[1, 1, 0], [-1, 1, 90], [-1, -1, 180], [1, -1, 270]];
  for (const [sz, sa, a0] of corners) {
    for (let i = 0; i <= sub; i++) {
      const t = rad(a0 + 90 * (i / sub));
      pts.push([zc + sz * (hz - rz) + Math.cos(t) * rz, ac + sa * (ha - ra) + Math.sin(t) * ra]);
    }
  }
  return pts;
}
// True when (dz, da) lies inside a rounded rectangle centred on the pane, in (z, deg) space
function roundedRectInside(dz, da, hz, ha, rz, ra) {
  const ax = Math.abs(dz), ay = Math.abs(da);
  if (ax > hz || ay > ha) return false;
  const rx = Math.max(0.001, hz - rz), ry = Math.max(0.001, ha - ra);
  if (ax <= rx || ay <= ry) return true;
  const ex = (ax - rx) / rz, ey = (ay - ry) / ra;
  return ex * ex + ey * ey <= 1.0;
}

// Exact rounded-rectangle outline in (z, angleDeg) space, walked counter-clockwise.
// Straight edges and corner arcs are subdivided so every mapped chord hugs the hull.
function paneBoundary(zc, ac, hz, ha, rz, ra, dz, da, arcSub = 4) {
  const pts = [];
  const line = (z0, a0, z1, a1, step, skipFirst) => {
    const n = Math.max(1, Math.round(Math.hypot(z1 - z0, a1 - a0) / step));
    for (let i = skipFirst ? 1 : 0; i <= n; i++) pts.push([z0 + ((z1 - z0) * i) / n, a0 + ((a1 - a0) * i) / n]);
  };
  const arc = (cz, ca, a0, a1) => {
    for (let i = 1; i <= arcSub; i++) {
      const t = rad(a0 + ((a1 - a0) * i) / arcSub);
      pts.push([cz + Math.cos(t) * rz, ca + Math.sin(t) * ra]);
    }
  };
  const iz = hz - rz, ia = ha - ra;
  line(zc - iz, ac + ha, zc + iz, ac + ha, dz, false);            // top edge (left -> right)
  arc(zc + iz, ac + ia, 90, 0);                                    // top-right corner
  line(zc + hz, ac + ia, zc + hz, ac - ia, da, true);              // right edge
  arc(zc + iz, ac - ia, 0, -90);                                   // bottom-right corner
  line(zc + iz, ac - ha, zc - iz, ac - ha, dz, true);              // bottom edge
  arc(zc - iz, ac - ia, -90, -180);                                // bottom-left corner
  line(zc - hz, ac - ia, zc - hz, ac + ia, da, true);              // left edge
  arc(zc - iz, ac + ia, 180, 90);                                  // top-left corner
  return pts;
}

// Surface-following rounded-rectangle patch in (z, angleDeg) space. The patch is built from
// concentric rings between the pane centre and the exact rounded outline, so straight edges
// and corner radii are reproduced exactly (no stair-step corners) while every vertex sits on
// the fuselage hull at the given normal offset.
function panePatch(mesh, side, zc, ac, hz, ha, rz, ra, mat, off, dz = 0.085, da = 2.6, arcSub = 4) {
  const B = paneBoundary(zc, ac, hz, ha, rz, ra, dz, da, arcSub);
  const P = (z, a) => fuseOffset(z, side > 0 ? rad(a) : Math.PI - rad(a), off);
  const N = (z, a) => fuseNormal(z, side > 0 ? rad(a) : Math.PI - rad(a));
  // Ring count: radial spacing about 0.2 m keeps the chord sagitta far below the hull offset.
  const R = Math.max(2, Math.ceil(hz / 0.20));
  const ringPt = (k, j) => {
    const t = k / R;
    return [zc + (B[j][0] - zc) * t, ac + (B[j][1] - ac) * t];
  };
  const tri = (z0, a0, z1, a1, z2, a2) => {
    mesh.triSmooth(P(z0, a0), P(z1, a1), P(z2, a2), mat, N(z0, a0), N(z1, a1), N(z2, a2));
  };
  const nb = B.length;
  // Centre fan to the first ring
  for (let j = 0; j < nb; j++) {
    const q0 = ringPt(1, j), q1 = ringPt(1, (j + 1) % nb);
    tri(zc, ac, q0[0], q0[1], q1[0], q1[1]);
  }
  // Quad strips between successive rings
  for (let k = 1; k < R; k++) {
    for (let j = 0; j < nb; j++) {
      const j1 = (j + 1) % nb;
      const i0 = ringPt(k, j), i1 = ringPt(k, j1), o0 = ringPt(k + 1, j), o1 = ringPt(k + 1, j1);
      tri(i0[0], i0[1], o0[0], o0[1], o1[0], o1[1]);
      tri(i0[0], i0[1], o1[0], o1[1], i1[0], i1[1]);
    }
  }
}

function buildCockpitGlazing(mesh) {
  // Airbus A320 flight deck: six separate dark panes set in white pillars, each with
  // its own black rubber gasket: two forward windshields, two large sliding side
  // windows and two aft side windows.
  const panes = [
    { zc: -16.55, hz: 0.36, ac: 56.0, ha: 20.0, rz: 0.10, ra: 5.0 }, // forward windshield
    { zc: -15.66, hz: 0.38, ac: 35.0, ha: 14.0, rz: 0.09, ra: 4.5 }, // sliding side window
    { zc: -14.98, hz: 0.20, ac: 31.0, ha: 10.0, rz: 0.06, ra: 3.5 }, // aft side window
  ];
  const GLASS_OFF = 0.026, FRAME_OFF = 0.036;
  for (const side of [-1, 1]) {
    for (const p of panes) {
      // Tinted glass pane lying on the fuselage hull
      panePatch(mesh, side, p.zc, p.ac, p.hz, p.ha, p.rz, p.ra, 'CanopyGlass', GLASS_OFF, 0.05, 1.5);
      // Black rubber gasket ring around the pane, built from short beams so it
      // follows the hull curve on every edge
      const B = paneBoundary(p.zc, p.ac, p.hz + 0.022, p.ha + 1.1, p.rz + 0.012, p.ra + 0.6, 0.07, 1.6, 4);
      let prev = null;
      for (let i = 0; i <= B.length; i++) {
        const [z, a] = B[i % B.length];
        const q = fuseOffset(z, side > 0 ? rad(a) : Math.PI - rad(a), FRAME_OFF);
        if (prev) mesh.beam(prev, q, 0.026, 0.013, 'CockpitFrame');
        prev = q;
      }
    }
    // Windshield wiper parked along the base of the forward pane
    const wp0 = fuseAtZA(-16.86, 38.0, side, 0.050);
    const wp1 = fuseAtZA(-16.30, 37.6, side, 0.050);
    mesh.beam(wp0, wp1, 0.011, 0.009, 'CockpitFrame');
    mesh.box(fuseAtZA(-16.87, 38.0, side, 0.050), [0.022, 0.022, 0.020], 'CockpitFrame');
    // Small black drain-mast fairing under the side window sill
    mesh.beam(fuseAtZA(-15.30, 19.5, side, 0.030), fuseAtZA(-14.76, 19.5, side, 0.030), 0.014, 0.010, 'CockpitFrame');
  }
  // Nose radome joint
  mesh.beam(fuseAtZA(-18.58, 20.0, -1, 0.020), fuseAtZA(-18.58, 20.0, 1, 0.020), 0.010, 0.010, 'SkinSeam');
}

function buildCabinWindowsAndDoors(mesh) {
  // A320neo passenger windows: closely spaced tall rounded rectangles along the cabin
  const winY = 0.36;
  const winPitch = 0.533;
  for (let z = -12.70; z <= 10.30; z += winPitch) {
    // overwing exit pair spans roughly z -1.35 .. -0.15
    if (z > -1.32 && z < -0.10) continue;
    sideWindow(mesh, z, winY, 0.128, 0.182, 0.062);
  }

  const tab = (z, y, side, hz, hy, mat = 'SkinMarking') =>
    mesh.box(fuseAtZY(z, y, side, 0.024), [0.010, hy, hz], mat);

  for (const side of [-1, 1]) {
    // Forward passenger doors (L1/R1) and rear passenger doors (L2/R2)
    for (const [z0, z1] of [[-14.55, -13.65], [10.90, 11.80]]) {
      roundSeam(mesh, side, z0, z1, -0.62, 1.24, 0.14, 'SkinGrey', 0.016, 0.020, 0.009);
      roundSeam(mesh, side, z0 + 0.05, z1 - 0.05, -0.56, 1.18, 0.11, 'SkinSeam', 0.013, 0.009, 0.004);
      const zc = (z0 + z1) * 0.5;
      sideWindow(mesh, zc, 0.74, 0.10, 0.125, 0.05);
      mesh.box(fuseAtZY(z1 - 0.15, -0.06, side, 0.026), [0.018, 0.095, 0.022], 'SkinSilver'); // handle lever
      mesh.box(fuseAtZY(z1 - 0.15, -0.19, side, 0.020), [0.014, 0.030, 0.060], 'DarkMetal'); // handle recess
      tab(z0 + 0.24, 1.10, side, 0.045, 0.012);                                           // red door marking
    }
    // Overwing emergency exits: two adjacent plug doors per side (A320neo cabin)
    for (const ez of [-0.94, -0.46]) {
      roundSeam(mesh, side, ez - 0.21, ez + 0.21, -0.06, 0.98, 0.07, 'SkinGrey', 0.016, 0.017, 0.008);
      roundSeam(mesh, side, ez - 0.16, ez + 0.16, -0.01, 0.93, 0.05, 'SkinSeam', 0.013, 0.008, 0.004);
      mesh.box(fuseAtZY(ez + 0.11, 0.10, side, 0.024), [0.018, 0.050, 0.018], 'SkinSilver'); // exit handle
      tab(ez - 0.09, 0.04, side, 0.075, 0.022);                                              // red EXIT lens
    }
    // Static discharge wicks at the tail cone / stabiliser tips
    mesh.beam([side * 0.52, 1.50, 18.62], [side * 0.54, 1.46, 18.86], 0.007, 0.007, 'DarkMetal');
  }

  // Cargo compartment doors on the right side (+X): forward and aft lower lobe
  for (const [z0, z1] of [[-11.00, -9.40], [5.45, 7.10]]) {
    roundSeam(mesh, 1, z0, z1, -1.62, -0.80, 0.10, 'SkinGrey', 0.016, 0.020, 0.009);
    roundSeam(mesh, 1, z0 + 0.07, z1 - 0.07, -1.56, -0.86, 0.08, 'SkinSeam', 0.013, 0.009, 0.004);
    mesh.box(fuseAtZY(z0 + 0.18, -1.10, 1, 0.026), [0.085, 0.020, 0.020], 'SkinSilver'); // latch handle
    mesh.box(fuseAtZY(z1 - 0.24, -0.94, 1, 0.026), [0.055, 0.016, 0.016], 'SkinMarking'); // warning tab
  }
  // Right side service doors
  roundSeam(mesh, 1, -14.20, -13.68, -1.48, -0.90, 0.06, 'SkinGrey', 0.015, 0.016, 0.008);
  roundSeam(mesh, 1, 11.24, 11.76, -1.48, -0.90, 0.06, 'SkinGrey', 0.015, 0.016, 0.008);
  mesh.box(fuseAtZY(-13.94, -1.19, 1, 0.022), [0.06, 0.015, 0.015], 'SkinSilver');
  mesh.box(fuseAtZY(11.50, -1.19, 1, 0.022), [0.06, 0.015, 0.015], 'SkinSilver');

  // Small access panels and inspection plates around the fuselage (subtle light grey outlines)
  const panel = (side, zc, yc, hz, hy) => roundSeam(mesh, side, zc - hz, zc + hz, yc - hy, yc + hy, Math.min(hz, hy) * 0.3, 'SkinSeam', 0.010, 0.007, 0.003);
  for (const side of [-1, 1]) {
    panel(side, -17.2, -0.55, 0.20, 0.13);
    panel(side, -12.0, -1.30, 0.24, 0.13);
    panel(side, 4.9, -1.32, 0.24, 0.13);
    panel(side, 9.8, -1.25, 0.22, 0.13);
    panel(side, -8.6, 1.62, 0.24, 0.14);
    panel(side, 3.6, 1.64, 0.24, 0.14);
    panel(side, -11.9, 1.58, 0.16, 0.12);
  }

  // Pitot probes, static ports and AOA vanes around the nose
  for (const side of [-1, 1]) {
    for (const y of [-0.10, 0.14, 0.36]) {
      const p0 = fuseAtZY(-17.98 + (y < 0.2 && y > 0 ? -0.10 : 0.0), y, side, 0.0);
      const p1 = add(p0, [0, 0, -0.22]);
      mesh.beam(p0, p1, 0.013, 0.013, 'DarkMetal');
      mesh.box(p0, [0.024, 0.024, 0.010], 'SkinGrey');
    }
    mesh.beam(fuseAtZY(-17.72, -0.34, side, 0.01), fuseAtZY(-17.72, -0.34, side, 0.10), 0.045, 0.018, 'DarkMetal');
    const sp = fuseAtZY(-17.35, -0.42, side, 0.012);
    mesh.box(sp, [0.008, 0.030, 0.078], 'DarkMetal');
  }

  // VHF / GPS / TCAS blade antennas: tapered blades
  const blade = (x, y, z, dirY, sweepZ, halfLen, height, halfThick, mat) => {
    const baseR = [x + halfThick, y, z + halfLen], baseL = [x - halfThick, y, z + halfLen];
    const baseRb = [x + halfThick, y, z - halfLen], baseLb = [x - halfThick, y, z - halfLen];
    const top = y + dirY * height;
    const topR = [x + halfThick * 0.35, top, z + sweepZ + halfLen * 0.42], topL = [x - halfThick * 0.35, top, z + sweepZ + halfLen * 0.42];
    const topRb = [x + halfThick * 0.35, top, z + sweepZ - halfLen * 0.42], topLb = [x - halfThick * 0.35, top, z + sweepZ - halfLen * 0.42];
    const c = [x, y + dirY * height * 0.5, z + sweepZ * 0.5];
    const out = (p, q, r) => sub(mul(add(add(p, q), r), 1 / 3), c);
    mesh.triOut(baseR, baseRb, topRb, mat, out(baseR, baseRb, topRb));
    mesh.triOut(baseR, topRb, topR, mat, out(baseR, topRb, topR));
    mesh.triOut(baseL, baseLb, topLb, mat, out(baseL, baseLb, topLb));
    mesh.triOut(baseL, topLb, topL, mat, out(baseL, topLb, topL));
    mesh.triOut(topR, topRb, topLb, mat, out(topR, topRb, topLb));
    mesh.triOut(topR, topLb, topL, mat, out(topR, topLb, topL));
    mesh.triOut(baseR, baseL, baseLb, mat, out(baseR, baseL, baseLb));
    mesh.triOut(baseR, baseLb, baseRb, mat, out(baseR, baseLb, baseRb));
  };
  blade(0.0, 2.05, -7.6, +1, 0.10, 0.11, 0.20, 0.014, 'SkinGrey');   // VHF 1 on crown
  blade(0.0, 2.05, 3.3, +1, 0.08, 0.095, 0.17, 0.013, 'SkinGrey');    // VHF 2 on crown
  blade(0.0, -1.86, -6.4, -1, -0.09, 0.09, 0.17, 0.013, 'SkinGrey');  // VHF 3 on belly
  blade(0.0, -1.87, 1.6, -1, -0.07, 0.08, 0.14, 0.012, 'SkinGrey');   // belly ATC blade
  blade(0.0, 2.05, -2.6, +1, 0.0, 0.075, 0.085, 0.045, 'SkinWhite');  // GPS blade
  mesh.box([0, 2.105, -8.4], [0.085, 0.018, 0.085], 'SkinWhite');     // TCAS puck base

  // SATCOM / Wi-Fi radome hump on the crown, lofted smooth
  const humpKeys = [
    [7.55, 0.03, 2.03, 2.06],
    [7.75, 0.17, 2.03, 2.17],
    [8.10, 0.21, 2.03, 2.25],
    [8.50, 0.17, 2.03, 2.17],
    [8.70, 0.03, 2.03, 2.06],
  ];
  const HS = catmull(humpKeys, 2);
  const hg = HS.map(([z, w, yb, yt]) => {
    const row = [];
    const P = 14, yc = (yb + yt) * 0.5, hh = (yt - yb) * 0.5;
    for (let u = 0; u < P; u++) {
      const a = (Math.PI * 2 * u) / P, ca = Math.cos(a), sa = Math.sin(a);
      row.push([w * Math.sign(ca) * Math.pow(Math.abs(ca), 0.75), yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), 0.75), z]);
    }
    return row;
  });
  mesh.loft(hg, 'SkinWhite', { closedU: true, autoOrient: true });

  // Tail navigation light housing and top beacon mounting plates
  mesh.box([0.0, 9.02, 18.78], [0.036, 0.048, 0.055], 'SkinDark');
  mesh.box([0.0, 2.075, -5.5], [0.085, 0.012, 0.085], 'SkinGrey');
  mesh.box([0.0, -2.005, -5.0], [0.085, 0.012, 0.085], 'SkinGrey');
}

// ---------------------------------------------------------------------------
// Wings, sharklets, wing-body fairing
// ---------------------------------------------------------------------------
// Wing section: [x, zLE, zTEHinge, yc, halfThick]
// A320neo: bare wing 34.10 m (tip x = 17.05 m), 35.80 m over the sharklets.
const WING_ROOT_X = 1.90, WING_TIP_X = 17.05;
const WING_ROOT_Y = -0.98, WING_TIP_Y = 0.545;       // 5.75 deg dihedral
const WING_ROOT_LE = -3.35, WING_TIP_LE = 3.714;     // 25 deg leading-edge sweep
const WING_ROOT_HINGE = 1.95, WING_TIP_HINGE = 4.884; // 11 deg trailing-edge sweep

function wingAt(x) {
  const t = clamp((Math.abs(x) - WING_ROOT_X) / (WING_TIP_X - WING_ROOT_X), 0, 1);
  return {
    zLE: lerp(WING_ROOT_LE, WING_TIP_LE, t),
    zHinge: lerp(WING_ROOT_HINGE, WING_TIP_HINGE, t),
    yc: lerp(WING_ROOT_Y, WING_TIP_Y, t),
    ht: lerp(0.31, 0.070, Math.pow(t, 0.85)),
  };
}
function airfoilY(u, ht) {
  return 5 * ht * (0.2969 * Math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u);
}
function wingTEThick(u) { return 0.075 * Math.pow(smoothstep(0.86, 1.0, u), 1.4); }
function wingCamber(u, chord) { return 0.022 * chord * Math.sin(Math.PI * Math.pow(u, 0.8)); }
function wingUpperY(x, z) {
  const w = wingAt(x);
  const chord = w.zHinge - w.zLE;
  const u = clamp((z - w.zLE) / chord, 0, 0.998);
  return w.yc + wingCamber(u, chord) + airfoilY(u, w.ht) + wingTEThick(u);
}
function wingLowerY(x, z) {
  const w = wingAt(x);
  const chord = w.zHinge - w.zLE;
  const u = clamp((z - w.zLE) / chord, 0, 0.998);
  return w.yc + wingCamber(u, chord) - airfoilY(u, w.ht) - wingTEThick(u);
}
function makeWingSection(x, side) {
  const xs = Math.abs(x);
  const w = wingAt(xs);
  const zLE = w.zLE, zHinge = w.zHinge;
  const chord = zHinge - zLE;
  const N = 26;
  const ring = [];
  for (let i = 0; i < N / 2; i++) {
    const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
    ring.push([side * xs, w.yc + wingCamber(u, chord) + airfoilY(u, w.ht) + wingTEThick(u), zLE + chord * u]);
  }
  for (let i = N / 2 - 2; i >= 1; i--) {
    const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
    ring.push([side * xs, w.yc + wingCamber(u, chord) - airfoilY(u, w.ht) - wingTEThick(u), zLE + chord * u]);
  }
  return ring;
}
function wingMat(center) {
  const [x, y, z] = center;
  const w = wingAt(x);
  const chord = w.zHinge - w.zLE;
  const u = (z - w.zLE) / Math.max(0.5, chord);
  if (u >= 0 && u < 0.065) return 'SkinSilver'; // polished leading edge
  if (y >= w.yc) return 'SkinWhite';
  return 'SkinBelly';
}

// Low-profile flap-track canoe (static fairing) hanging under the wing hinge line
function buildFlapTrackCanoes(mesh) {
  const st = [
    [-0.95, 0.014, 0.018],
    [-0.80, 0.048, 0.060],
    [-0.55, 0.072, 0.090],
    [-0.10, 0.082, 0.106],
    [0.40, 0.082, 0.108],
    [0.85, 0.068, 0.090],
    [1.15, 0.044, 0.060],
    [1.30, 0.012, 0.018],
  ];
  const NU = 10;
  for (const side of [-1, 1]) {
    for (const xs of [3.20, 6.20, 9.20, 11.50]) {
      const w = wingAt(xs);
      const grid = st.map(([dz, hw, hh]) => {
        const z = w.zHinge + dz;
        const yc = w.yc - 0.03 - hh;
        const row = [];
        for (let u = 0; u < NU; u++) {
          const a = (Math.PI * 2 * u) / NU, ca = Math.cos(a), sa = Math.sin(a);
          row.push([side * xs + hw * Math.sign(ca) * Math.pow(Math.abs(ca), 0.8), yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), 0.8), z]);
        }
        return row;
      });
      mesh.loft(grid, 'SkinSeam', { closedU: true, autoOrient: true });
    }
  }
}

function buildWings(mesh) {
  for (const side of [-1, 1]) {
    const stations = [1.2, 1.5, 1.9, 2.3, 2.8, 3.4, 4.0, 4.6, 5.2, 5.8, 6.4, 7.2, 8.0, 8.8, 9.6, 10.4, 11.2, 12.0, 12.8, 13.6, 14.4, 15.2, 15.8, 16.3, 16.75, 17.05];
    const grid = stations.map((x) => makeWingSection(x, side));
    mesh.loft(grid, wingMat, { closedU: true, autoOrient: true });
    // Wingtip cap blends the wing into the sharklet root
    mesh.box([side * 17.055, WING_TIP_Y + 0.005, 4.30], [0.010, 0.076, 0.60], 'SkinNavy');

    // Wing-root landing light fairing pod (houses the attached landing light lens)
    const podSt = [
      [-2.90, 0.025, 0.035],
      [-2.82, 0.115, 0.095],
      [-2.68, 0.160, 0.128],
      [-2.35, 0.170, 0.136],
      [-2.05, 0.145, 0.112],
      [-1.80, 0.060, 0.050],
      [-1.68, 0.012, 0.012],
    ];
    const podGrid = podSt.map(([z, hw, hh]) => {
      const row = [];
      for (let u = 0; u < 12; u++) {
        const a = (Math.PI * 2 * u) / 12;
        row.push([side * 3.55 + hw * Math.cos(a), -0.875 + hh * Math.sin(a), z]);
      }
      return row;
    });
    mesh.loft(podGrid, 'SkinWhite', { closedU: true, autoOrient: true });

    // Airbus sharklet: 2.5 m tall, fairly upright curved wingtip blade (tip x = 17.90 m,
    // so the span over the sharklets is 35.80 m) blending out of the wingtip.
    const wlKeys = [
      // [dy, xc, zLE, chord, halfThick]
      [0.00, 17.00, 3.71, 1.18, 0.070],
      [0.26, 17.14, 3.96, 1.08, 0.064],
      [0.72, 17.34, 4.32, 0.93, 0.056],
      [1.26, 17.53, 4.68, 0.77, 0.048],
      [1.80, 17.69, 4.98, 0.62, 0.040],
      [2.20, 17.80, 5.15, 0.49, 0.032],
      [2.42, 17.87, 5.23, 0.38, 0.024],
      [2.50, 17.90, 5.27, 0.24, 0.012],
    ];
    const SN = 22;
    const wlTh = (u, ht) => 5 * ht * (0.2969 * Math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u) + 0.014 * Math.pow(smoothstep(0.86, 1.0, u), 1.4);
    const wlGrid = wlKeys.map(([dy, xc, zLE, chord, ht]) => {
      const ring = [];
      for (let i = 0; i < SN / 2; i++) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (SN / 2 - 1)));
        ring.push([side * (xc + wlTh(u, ht)), WING_TIP_Y + dy, zLE + chord * u]);
      }
      for (let i = SN / 2 - 2; i >= 1; i--) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (SN / 2 - 1)));
        ring.push([side * (xc - wlTh(u, ht)), WING_TIP_Y + dy, zLE + chord * u]);
      }
      return ring;
    });
    mesh.loft(wlGrid, (c) => {
      const dy = c[1] - WING_TIP_Y;
      let k = wlKeys[wlKeys.length - 1];
      for (let i = 0; i < wlKeys.length - 1; i++) {
        if (dy >= wlKeys[i][0] && dy <= wlKeys[i + 1][0]) {
          const t = (dy - wlKeys[i][0]) / (wlKeys[i + 1][0] - wlKeys[i][0]);
          k = [dy, lerp(wlKeys[i][1], wlKeys[i + 1][1], t), lerp(wlKeys[i][2], wlKeys[i + 1][2], t), lerp(wlKeys[i][3], wlKeys[i + 1][3], t)];
          break;
        }
      }
      const u = (c[2] - k[2]) / Math.max(0.2, k[3]);
      if (u < 0.085) return 'SkinSilver';
      if (u > 0.68 && dy < 2.02) return 'SkinWhite'; // white trailing panel
      if (dy > 1.70) return 'SkinNavy';              // deep blue sharklet tip
      return 'SkinBlue';                             // azure lower sharklet
    }, { closedU: true, autoOrient: true });

    // Static nav/strobe light optical recess on the wingtip trailing edge
    mesh.box([side * 17.09, WING_TIP_Y + 0.020, 4.80], [0.022, 0.03, 0.06], side < 0 ? 'NavLightRed' : 'NavLightGreen');

    // Fuel tank access panels on the wing underside (light outline + recessed cover)
    const lowerPanel = (xc, zc, r) => {
      const center = [side * xc, wingLowerY(xc, zc) - 0.006, zc];
      const ring = (rr, off) => {
        const p = [];
        for (let s = 0; s < 16; s++) {
          const a = (Math.PI * 2 * s) / 16;
          const px = xc + Math.cos(a) * rr, pz = zc + Math.sin(a) * rr;
          p.push([side * px, wingLowerY(px, pz) - off, pz]);
        }
        return p;
      };
      mesh.fan(center, ring(r, 0.004).concat([ring(r, 0.004)[0]]), 'SkinSeam', [0, -1, 0]);
      mesh.fan([center[0], center[1] - 0.002, center[2]], ring(r - 0.028, 0.008).concat([ring(r - 0.028, 0.008)[0]]), 'SkinGrey', [0, -1, 0]);
      mesh.box([center[0], center[1] - 0.002, center[2]], [0.045, 0.004, 0.045], 'SkinSeam');
    };
    lowerPanel(3.6, -1.4, 0.20);
    lowerPanel(5.0, -0.2, 0.22);
    lowerPanel(6.8, -0.9, 0.20);
    lowerPanel(9.4, 0.9, 0.18);

    // Subtle walkway / inspection outline on the upper wing root
    const line = (xa, za, xb, zb, w = 0.035) => {
      const n = 6;
      for (let i = 0; i < n; i++) {
        const t0 = i / n, t1 = (i + 1) / n;
        const xa1 = lerp(xa, xb, t0), za1 = lerp(za, zb, t0), xb1 = lerp(xa, xb, t1), zb1 = lerp(za, zb, t1);
        const p0 = [side * xa1, wingUpperY(xa1, za1) + 0.005, za1], p1 = [side * xb1, wingUpperY(xb1, zb1) + 0.005, zb1];
        mesh.beam(p0, p1, w, 0.004, 'SkinSeam');
      }
    };
    line(2.85, -2.70, 4.45, -2.05);
    line(4.45, -2.05, 4.45, 1.05);
    line(4.45, 1.05, 2.85, 1.05);

    // Upper wing-surface slat / spoiler panel break lines (light seams)
    for (const xs of [3.4, 7.4]) {
      const w = wingAt(xs);
      const chord = w.zHinge - w.zLE;
      const pts = [];
      for (let i = 0; i <= 6; i++) {
        const u = lerp(0.12, 0.86, i / 6);
        pts.push([side * xs, wingUpperY(xs, w.zLE + chord * u) + 0.006, w.zLE + chord * u]);
      }
      for (let i = 0; i < 6; i++) mesh.beam(pts[i], pts[i + 1], 0.012, 0.003, 'SkinSeam');
    }

    // Continuous, shallow slat-track joints on the exposed fixed wing skin.
    // Their breaks follow the real inboard and outboard slat segments.
    const spanJoint = (x0, x1, u, width = 0.007) => {
      const n = Math.max(8, Math.ceil((x1 - x0) * 1.6));
      let prev = null;
      for (let i = 0; i <= n; i++) {
        const x = lerp(x0, x1, i / n), w = wingAt(x);
        const z = w.zLE + (w.zHinge - w.zLE) * u;
        const p = [side * x, wingUpperY(x, z) + 0.010, z];
        if (prev) mesh.beam(prev, p, width, 0.0035, 'PanelLine');
        prev = p;
      }
    };
    spanJoint(2.15, 3.30, 0.115);
    spanJoint(3.50, 7.30, 0.118);
    spanJoint(8.20, 15.40, 0.130);

    // Short maintenance-panel breaks just outboard of the engine pylon and flap
    // tracks, placed on the upper skin so they remain visible from top and 3/4 views.
    for (const [x, u0, u1] of [[4.85, 0.32, 0.56], [10.00, 0.29, 0.53], [14.20, 0.34, 0.58]]) {
      const w = wingAt(x), chord = w.zHinge - w.zLE;
      const za = w.zLE + chord * u0, zb = w.zLE + chord * u1;
      const a = [side * x, wingUpperY(x, za) + 0.010, za];
      const b = [side * x, wingUpperY(x, zb) + 0.010, zb];
      mesh.beam(a, b, 0.006, 0.003, 'PanelLine');
    }
  }

  // Wing-body fairing (belly canoe) blending the wing roots into the lower fuselage
  const fairingKeys = [
    [-7.20, 1.84, -1.86, -1.20],
    [-6.00, 2.02, -1.98, -0.85],
    [-4.40, 2.10, -2.06, -0.62],
    [-2.00, 2.12, -2.08, -0.55],
    [1.50, 2.12, -2.08, -0.55],
    [3.80, 2.06, -2.04, -0.66],
    [5.40, 1.96, -1.96, -0.90],
    [6.80, 1.84, -1.88, -1.24],
  ];
  const FS = catmull(fairingKeys, 2);
  const NU = 24;
  const fg = [];
  for (const [z, w, yb, yt] of FS) {
    const row = [];
    const yc = (yb + yt) * 0.5, hh = (yt - yb) * 0.5;
    for (let u = 0; u < NU; u++) {
      const a = (Math.PI * 2 * u) / NU;
      const ca = Math.cos(a), sa = Math.sin(a);
      row.push([w * Math.sign(ca) * Math.pow(Math.abs(ca), 0.72), yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), 0.80), z]);
    }
    fg.push(row);
  }
  mesh.loft(fg, 'SkinBelly', { closedU: true, autoOrient: true });

  // Aft equipment-bay cooling scoop fairing under the fairing
  mesh.box([0.0, -1.84, 6.1], [0.22, 0.07, 0.36], 'SkinBelly');
}

// ---------------------------------------------------------------------------
// Tail: vertical fin, dorsal fillet, horizontal stabiliser
// ---------------------------------------------------------------------------
// Fin height: fin top at y = 9.15 m, which with the 2.60 m gear gives the real A320neo
// overall height of 11.76 m. Leading edge 11.40 -> 17.45, trailing edge 16.55 -> 18.88.
const FIN_KEYS = [
  // [y, zLE, zTE(design), halfThick]  (fixed fin ends at the rudder hinge line)
  [2.00, 11.40, 16.55, 0.36],
  [2.73, 12.02, 16.79, 0.33],
  [4.20, 13.26, 17.27, 0.27],
  [5.85, 14.66, 17.81, 0.20],
  [7.50, 16.05, 18.34, 0.13],
  [8.69, 17.06, 18.73, 0.075],
  [9.15, 17.45, 18.88, 0.040],
];
// Rudder hinge line: z = 15.45 + tan(20.70 deg) * (y - 2.0), matches catalog rudder
const RUD_HINGE_Z0 = 15.45;
const RUD_HINGE_TAN = Math.tan(rad(20.70));
const finHingeZ = (y) => RUD_HINGE_Z0 + RUD_HINGE_TAN * (y - 2.0);
function finAt(y) {
  const K = FIN_KEYS;
  if (y <= K[0][0]) return { zLE: K[0][1], zTE: K[0][2], ht: K[0][3] };
  for (let i = 0; i < K.length - 1; i++) {
    if (y >= K[i][0] && y <= K[i + 1][0]) {
      const t = (y - K[i][0]) / (K[i + 1][0] - K[i][0]);
      return { zLE: lerp(K[i][1], K[i + 1][1], t), zTE: lerp(K[i][2], K[i + 1][2], t), ht: lerp(K[i][3], K[i + 1][3], t) };
    }
  }
  const L = K[K.length - 1];
  return { zLE: L[1], zTE: L[2], ht: L[3] };
}
const finTE = (u) => 0.065 * Math.pow(smoothstep(0.86, 1.0, u), 1.4);
function finHalfThickAt(y, z) {
  const k = finAt(y);
  const u = clamp((z - k.zLE) / Math.max(0.3, k.zTE - k.zLE), 0, 1);
  return airfoilY(u, k.ht) + finTE(u);
}
function finPoint(y, z, side, off) {
  return [side * (finHalfThickAt(y, z) + off), y, z];
}
function buildTail(mesh) {
  const N = 24;
  // Tail livery: deep blue fin with polished leading edge and the pale "neo" wordmark
  // added as paint ribbons below.
  const finGrid = FIN_KEYS.map(([y, zLE, zTE, ht]) => {
    const chord = Math.min(zTE, finHingeZ(y)) - zLE;
    const ring = [];
    for (let i = 0; i < N / 2; i++) {
      const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
      ring.push([airfoilY(u, ht) + finTE(u), y, zLE + chord * u]);
    }
    for (let i = N / 2 - 2; i >= 1; i--) {
      const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
      ring.push([-airfoilY(u, ht) - finTE(u), y, zLE + chord * u]);
    }
    return ring;
  });
  mesh.loft(finGrid, (c) => {
    const [x, y, z] = c; void x;
    const k = finAt(y);
    const u = clamp((z - k.zLE) / Math.max(0.3, Math.min(k.zTE, finHingeZ(y)) - k.zLE), 0, 1);
    if (u < 0.085) return 'SkinSilver';
    return 'SkinNavy';
  }, { closedU: true, autoOrient: true });

  // Large pale "neo" wordmark on both fin faces
  {
    const phi = 69.3; // text runs down along the rudder hinge sweep
    const H = 1.18;
    const track = 0.85;
    let len = 0;
    for (const ch of 'neo') len += ((LOW_FONT[ch] || LOW_FONT[' ']).w + track) * H / 4;
    const topY = 7.40;
    const topZ = finHingeZ(topY) - 0.34;
    for (const side of [-1, 1]) {
      const start = side > 0 ? [topZ, topY] : [topZ - len * Math.cos(rad(phi)), topY - len * Math.sin(rad(phi))];
      drawFinWord(mesh, 'neo', side, start, phi, H, 'SkinPaleFin', { tracking: track, hw: 0.16 });
    }
  }

  // The rudder hinge is a narrow shadow line on both fin faces. It tracks the
  // slanted Airbus hinge rather than cutting straight across the tapered fin.
  for (const side of [-1, 1]) {
    let prev = null;
    for (let i = 0; i <= 20; i++) {
      const y = lerp(2.18, 8.86, i / 20);
      const p = finPoint(y, finHingeZ(y) - 0.025, side, 0.014);
      if (prev) mesh.beam(prev, p, 0.007, 0.004, 'PanelLine');
      prev = p;
    }
  }

  // Fin top cap fairing (rounded, blends into the top light housing)
  mesh.box([0, 9.162, 18.50], [0.036, 0.012, 0.31], 'SkinNavy');
  mesh.box([0, 9.166, 17.62], [0.030, 0.010, 0.16], 'SkinLeap');

  // Dorsal fin fillet blending the fin leading edge into the fuselage crown
  const dorsalKeys = [
    [9.10, 0.36, 1.86, 2.06],
    [10.20, 0.32, 1.86, 2.42],
    [11.40, 0.27, 1.80, 2.85],
    [12.50, 0.20, 1.65, 3.20],
    [13.30, 0.12, 1.55, 3.35],
  ];
  const D = catmull(dorsalKeys, 2);
  const dg = [];
  for (const [z, w, yb, yt] of D) {
    const row = [];
    const P = 16;
    const yc = (yb + yt) * 0.5, hh = (yt - yb) * 0.5;
    for (let u = 0; u < P; u++) {
      const a = (Math.PI * 2 * u) / P;
      const ca = Math.cos(a), sa = Math.sin(a);
      row.push([w * Math.sign(ca) * Math.pow(Math.abs(ca), 0.8), yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), 0.8), z]);
    }
    dg.push(row);
  }
  mesh.loft(dg, 'SkinNavy', { closedU: true, autoOrient: true });

  // Horizontal stabiliser: sections along |x|, dihedral 7.84 deg, span 12.45 m
  const H_ROOT_Y = 0.95, H_ROOT_X = 0.50, H_TIP_X = 6.225;
  const hAt = (x) => {
    const t = clamp((Math.abs(x) - H_ROOT_X) / (H_TIP_X - H_ROOT_X), 0, 1);
    return {
      zLE: lerp(14.60, 17.35, t),
      zHinge: lerp(17.35, 18.50, t),
      yc: H_ROOT_Y + (Math.abs(x) - H_ROOT_X) * Math.tan(rad(7.84)),
      ht: lerp(0.13, 0.036, t),
    };
  };
  for (const side of [-1, 1]) {
    const stations = [0.20, 0.55, 1.1, 1.7, 2.4, 3.1, 3.8, 4.5, 5.2, 5.8, 6.225];
    const grid = [];
    for (const x of stations) {
      const h = hAt(x);
      const chord = h.zHinge - h.zLE;
      const ring = [];
      for (let i = 0; i < N / 2; i++) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
        ring.push([side * x, h.yc + airfoilY(u, h.ht) + 0.040 * Math.pow(smoothstep(0.86, 1.0, u), 1.4), h.zLE + chord * u]);
      }
      for (let i = N / 2 - 2; i >= 1; i--) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
        ring.push([side * x, h.yc - airfoilY(u, h.ht) - 0.040 * Math.pow(smoothstep(0.86, 1.0, u), 1.4), h.zLE + chord * u]);
      }
      grid.push(ring);
    }
    mesh.loft(grid, (c) => {
      const h = hAt(c[0]);
      const u = (c[2] - h.zLE) / Math.max(0.4, h.zHinge - h.zLE);
      if (u < 0.09) return 'SkinSilver';
      return c[1] >= h.yc ? 'SkinWhite' : 'SkinBelly';
    }, { closedU: true, autoOrient: true });

    // Fine elevator hinge shadow follows the swept stabiliser on each upper face.
    let hingePrev = null;
    for (let i = 0; i <= 12; i++) {
      const x = lerp(H_ROOT_X + 0.10, H_TIP_X - 0.12, i / 12), h = hAt(x);
      const z = h.zHinge - 0.025;
      const u = clamp((z - h.zLE) / (h.zHinge - h.zLE), 0, 1);
      const p = [side * x, h.yc + airfoilY(u, h.ht) + 0.012, z];
      if (hingePrev) mesh.beam(hingePrev, p, 0.006, 0.003, 'PanelLine');
      hingePrev = p;
    }
    // Stabiliser tip cap and static wick
    mesh.box([side * 6.232, hAt(6.225).yc, 18.05], [0.018, 0.030, 0.52], 'SkinNavy');
    mesh.beam([side * (H_TIP_X + 0.02), hAt(H_TIP_X).yc, 18.52], [side * (H_TIP_X + 0.04), hAt(H_TIP_X).yc - 0.01, 18.74], 0.006, 0.006, 'DarkMetal');
  }
  // Blended HF antenna fairing on the fin leading edge
  const hf = finAt(4.2);
  mesh.box([0, 4.2, hf.zLE + 0.03], [0.035, 0.24, 0.15], 'SkinNavy');
  // Fin tip navigation light housing plate at the rudder trailing-edge corner
  mesh.box([0, 9.09, 18.80], [0.030, 0.040, 0.060], 'SkinNavy');
}

// ---------------------------------------------------------------------------
// CFM LEAP-1A engines: round nacelles, sawtooth (chevron) fan nozzle, pylons
// ---------------------------------------------------------------------------
const ENGINE_X = 5.75;
const ENGINE_Y = -1.14;
const LEAP_TEETH = 18;
const LEAP_CHEVRON = 0.070;
const cowlR = (z) => {
  // outer fan cowl + thrust reverser radius profile [z, r]
  const keys = [
    [-2.74, 1.200], [-2.40, 1.226], [-1.80, 1.236], [-1.20, 1.226], [-0.75, 1.206],
    [-0.66, 1.200], [-0.10, 1.160], [0.55, 1.090], [0.95, 1.040],
  ];
  if (z <= keys[0][0]) return keys[0][1];
  for (let i = 0; i < keys.length - 1; i++) {
    if (z >= keys[i][0] && z <= keys[i + 1][0]) {
      const t = (z - keys[i][0]) / (keys[i + 1][0] - keys[i][0]);
      return lerp(keys[i][1], keys[i + 1][1], t);
    }
  }
  return keys[keys.length - 1][1];
};
function nacelleRing(cx, cy, z, r, segs = 36) {
  const ring = [];
  for (let s = 0; s < segs; s++) {
    const a = (Math.PI * 2 * s) / segs;
    const ca = Math.cos(a), sa = Math.sin(a);
    // gentle lower flattening: vertical radius slightly smaller below the centreline
    const ry = r * (sa >= 0 ? 0.985 : 0.915);
    ring.push([cx + r * Math.sign(ca) * Math.pow(Math.abs(ca), 0.96), cy + ry * Math.sign(sa) * Math.pow(Math.abs(sa), 0.94), z]);
  }
  return ring;
}
function cowlPoint(cx, cy, z, a, off = 0) {
  const r = cowlR(z) + off;
  const ca = Math.cos(a), sa = Math.sin(a);
  const ry = r * (sa >= 0 ? 0.985 : 0.915);
  return [cx + r * Math.sign(ca) * Math.pow(Math.abs(ca), 0.96), cy + ry * Math.sign(sa) * Math.pow(Math.abs(sa), 0.94), z];
}
function chevronWave(a, teeth, amp) {
  const s = ((a * teeth) / (Math.PI * 2)) % 1;
  const tw = 1 - Math.abs(s * 2 - 1); // 0 at tooth root, 1 at tooth tip
  return amp * tw;
}

function buildEngines(mesh) {
  for (const side of [-1, 1]) {
    const cx = side * ENGINE_X, cy = ENGINE_Y;

    // Inlet lip: polished metal rounded lip turning into the fan cowl
    mesh.lathe(cx, cy, [
      [-3.02, 0.975, 'SkinMetal'], [-2.995, 1.055, 'SkinMetal'], [-2.95, 1.115, 'SkinMetal'],
      [-2.88, 1.158, 'SkinMetal'], [-2.80, 1.186, 'SkinMetal'], [-2.74, 1.200, 'SkinWhite'],
    ], 36, {});

    // Fan cowl + thrust reverser outer loft (cowl joint at z = -0.66)
    const cowlZ = [-2.74, -2.55, -2.25, -1.95, -1.60, -1.25, -0.95, -0.66, -0.40, -0.10, 0.25, 0.55, 0.80, 0.95];
    const grid = cowlZ.map((z) => nacelleRing(cx, cy, z, cowlR(z), 36));
    mesh.loft(grid, (c, u, v) => {
      const z = cowlZ[Math.min(cowlZ.length - 1, v + 1)];
      if (z <= -0.66) return 'SkinWhite';
      return (z > 0.80 && z < 0.83) ? 'SkinTitanium' : 'SkinBelly';
    }, { closedU: true, autoOrient: true });

    // Cowl joint bands (thin dark seams) at fan cowl / reverser joint
    for (const zSeam of [-0.66, 0.80]) {
      const r = cowlR(zSeam);
      const g = [nacelleRing(cx, cy, zSeam - 0.026, r + 0.002, 36),
                 nacelleRing(cx, cy, zSeam, r + 0.008, 36),
                 nacelleRing(cx, cy, zSeam + 0.026, r + 0.002, 36)];
      mesh.loft(g, 'DarkMetal', { closedU: true, autoOrient: true });
    }
    // Red LEAP logo plate on the outboard fan-cowl flank with white lettering
    {
      const aLogo = side > 0 ? 0 : Math.PI;
      const zcL = -1.50, halfZ = 0.60, halfArc = 0.165, NZ = 8, NA = 4;
      const ptsGrid = [];
      for (let iz = 0; iz <= NZ; iz++) {
        const z = zcL - halfZ + (2 * halfZ * iz) / NZ;
        const row = [];
        for (let ia = 0; ia <= NA; ia++) row.push(cowlPoint(cx, cy, z, aLogo - halfArc + (2 * halfArc * ia) / NA, 0.010));
        ptsGrid.push(row);
      }
      for (let iz = 0; iz < NZ; iz++) {
        for (let ia = 0; ia < NA; ia++) {
          const p00 = ptsGrid[iz][ia], p01 = ptsGrid[iz][ia + 1], p11 = ptsGrid[iz + 1][ia + 1], p10 = ptsGrid[iz + 1][ia];
          const mid = mul(add(add(p00, p01), add(p10, p11)), 0.25);
          const outN = norm([mid[0] - cx, mid[1] - cy, 0]);
          mesh.triOut(p00, p01, p11, 'SkinLeap', outN);
          mesh.triOut(p00, p11, p10, 'SkinLeap', outN);
        }
      }
      drawCowlWord(mesh, cx, cy, side, aLogo, zcL, 0.02, 0.315, 'LEAP', 'SkinWhite', { tracking: 0.95, widen: 1.05 });
    }

    // Long fan-cowl hinge seam strips along the top and bottom centreline
    for (const aC of [Math.PI * 0.5, Math.PI * 1.5]) {
      const nS = 10, da = 0.040;
      const A = [], B = [], C = [], D2 = [];
      for (let i = 0; i <= nS; i++) {
        const z = lerp(-2.72, -0.70, i / nS);
        const s = aC - da, e = aC + da;
        A.push(cowlPoint(cx, cy, z, s - 0.012, 0.006));
        B.push(cowlPoint(cx, cy, z, s + 0.012, 0.006));
        C.push(cowlPoint(cx, cy, z, e - 0.012, 0.006));
        D2.push(cowlPoint(cx, cy, z, e + 0.012, 0.006));
      }
      const outT = [0, 1, 0];
      mesh.strip(A, B, 'SkinSeam', aC < Math.PI ? outT : [0, -1, 0]);
      mesh.strip(C, D2, 'SkinSeam', aC < Math.PI ? outT : [0, -1, 0]);
    }

    // Inlet inner duct: acoustic lining continuing aft from the lip to the fan face
    const ductZ = [-2.99, -2.88, -2.74, -2.55, -2.38, -2.26];
    const ductThick = 0.060;
    for (let v = 0; v < ductZ.length - 1; v++) {
      for (let u = 0; u < 36; u++) {
        const a0 = (Math.PI * 2 * u) / 36, a1 = (Math.PI * 2 * (u + 1)) / 36;
        const p00 = cowlPoint(cx, cy, ductZ[v], a0, -ductThick);
        const p01 = cowlPoint(cx, cy, ductZ[v], a1, -ductThick);
        const p10 = cowlPoint(cx, cy, ductZ[v + 1], a0, -ductThick);
        const p11 = cowlPoint(cx, cy, ductZ[v + 1], a1, -ductThick);
        const mid = mul(add(add(p00, p01), add(p10, p11)), 0.25);
        const inward = norm([cx - mid[0], cy - mid[1], -0.25]);
        mesh.triOut(p00, p01, p11, 'Radome', inward);
        mesh.triOut(p00, p11, p10, 'Radome', inward);
      }
    }
    // Fan face dark backing disc behind the rotating fan blades
    mesh.discZ([cx, cy, -2.25], 0.95, 0.93, 'Radome', 34, -1);
    // Inlet lip inner torus (polished metal) closing the gap between lip and duct
    mesh.lathe(cx, cy, [[-3.02, 0.915], [-3.05, 0.955], [-3.015, 1.00]], 36, { mat: 'SkinMetal' });

    // Outlet guide vanes right behind the fan (radial struts)
    for (let b = 0; b < 16; b++) {
      const a = (Math.PI * 2 * b) / 16 + 0.10;
      const ca = Math.cos(a), sa = Math.sin(a);
      const r0 = 0.24, r1 = 0.94;
      const p0 = [cx + ca * r0, cy + sa * r0 * 0.95, -1.86];
      const p1 = [cx + ca * r1, cy + sa * r1 * 0.95, -1.86];
      mesh.beam(p0, p1, 0.016, 0.055, 'DarkMetal');
    }

    // Fan nozzle with LEAP-1A sawtooth (chevron) trailing edge
    {
      const rows = [
        // [z, r, chevronFactor]
        [0.92, 1.046, 0.0],
        [1.20, 1.010, 0.0],
        [1.55, 0.968, 0.25],
        [1.86, 0.925, 0.60],
        [2.10, 0.892, 1.0],
      ];
      const SE = 144; // 8 segments per chevron tooth
      const outer = rows.map(([z, r, cf]) => {
        const row = [];
        for (let u = 0; u < SE; u++) {
          const a = (Math.PI * 2 * u) / SE;
          const ca = Math.cos(a), sa = Math.sin(a);
          const zz = z + chevronWave(a, LEAP_TEETH, LEAP_CHEVRON) * cf;
          const ry = r * (sa >= 0 ? 0.985 : 0.915);
          row.push([cx + r * Math.sign(ca) * Math.pow(Math.abs(ca), 0.96), cy + ry * Math.sign(sa) * Math.pow(Math.abs(sa), 0.94), zz]);
        }
        return row;
      });
      mesh.loft(outer, (c) => c[2] < 1.55 ? 'SkinBelly' : 'SkinTitanium', { closedU: true, autoOrient: true });
      // Narrow dark separations at the roots of the 18 chevron petals add depth
      // to the metallic exhaust without increasing the main mesh resolution.
      for (let tooth = 0; tooth < LEAP_TEETH; tooth++) {
        const a = (Math.PI * 2 * tooth) / LEAP_TEETH;
        const ca = Math.cos(a), sa = Math.sin(a);
        let previous = null;
        for (const [z, r] of rows) {
          const ry = r * (sa >= 0 ? 0.985 : 0.915);
          const point = [cx + r * Math.sign(ca) * Math.pow(Math.abs(ca), 0.96),
            cy + ry * Math.sign(sa) * Math.pow(Math.abs(sa), 0.94), z];
          if (previous) mesh.beam(previous, point, 0.006, 0.006, 'PanelLine');
          previous = point;
        }
      }
      // Dark inner skin just inside the chevron ring so the nozzle has visible thickness
      const inner = [];
      for (let i = rows.length - 2; i < rows.length; i++) {
        const [z, r, cf] = rows[i];
        const row = [];
        for (let u = 0; u < SE; u++) {
          const a = (Math.PI * 2 * u) / SE;
          const ca = Math.cos(a), sa = Math.sin(a);
          const zz = z + chevronWave(a, LEAP_TEETH, LEAP_CHEVRON) * cf - 0.022;
          const rr = r - 0.045;
          const ry = rr * (sa >= 0 ? 0.985 : 0.915);
          row.push([cx + rr * Math.sign(ca) * Math.pow(Math.abs(ca), 0.96), cy + ry * Math.sign(sa) * Math.pow(Math.abs(sa), 0.94), zz]);
        }
        inner.push(row);
      }
      mesh.loft(inner, 'DarkMetal', { closedU: true, autoOrient: true, inward: true });
    }
    // Bypass-duct floor: dark flattened conical liner joining the core cowl to the fan
    // nozzle so the duct exit reads as a solid annular opening from behind and below.
    {
      const fz = [1.50, 1.80, 2.04], fr = [0.700, 0.765, 0.812];
      const fg = fz.map((z, i) => {
        const row = [];
        for (let u = 0; u < 36; u++) {
          const a = (Math.PI * 2 * u) / 36, ca = Math.cos(a), sa = Math.sin(a);
          const r = fr[i], ry = r * (sa >= 0 ? 0.985 : 0.915);
          row.push([cx + r * Math.sign(ca) * Math.pow(Math.abs(ca), 0.96), cy + ry * Math.sign(sa) * Math.pow(Math.abs(sa), 0.94), z]);
        }
        return row;
      });
      mesh.loft(fg, 'Radome', { closedU: true, autoOrient: true, inward: true });
    }

    // Core cowl, exhaust nozzle, plug and glowing turbine face
    mesh.lathe(cx, cy, [[1.20, 0.680, 'SkinTitanium'], [1.70, 0.640, 'SkinTitanium'], [2.20, 0.585, 'SkinTitanium'], [2.56, 0.530, 'SkinTitanium'], [2.72, 0.500, 'SkinTitanium']], 30, {});
    mesh.discZ([cx, cy, 2.52], 0.485, 0.485, 'ExhaustGlow', 28, +1);
    mesh.lathe(cx, cy, [[2.40, 0.225, 'DarkMetal'], [2.72, 0.180, 'DarkMetal'], [3.02, 0.110, 'DarkMetal'], [3.20, 0.045, 'DarkMetal'], [3.26, 0.008, 'DarkMetal']], 24, {});
    // Turbine rear frame ring just inside the nozzle
    mesh.lathe(cx, cy, [[2.70, 0.505], [2.62, 0.486], [2.58, 0.462]], 30, { inward: true, mat: 'Radome' });

    // Pylon / engine mount fairing from the fan cowl up into the wing and aft over the flap
    const pylonSections = [
      // [z, halfW, y0, y1]
      [-2.95, 0.085, -0.05, 0.21],
      [-2.55, 0.155, -0.28, 0.12],
      [-1.95, 0.195, -0.40, 0.02],
      [-1.30, 0.215, -0.46, -0.20],
      [-0.40, 0.215, -0.46, -0.26],
      [0.50, 0.195, -0.44, -0.30],
      [1.40, 0.155, -0.40, -0.36],
      [2.20, 0.115, -0.36, -0.44],
      [2.85, 0.075, -0.34, -0.48],
      [3.20, 0.030, -0.40, -0.52],
    ];
    const P = 14;
    const pg = [];
    for (const [z, hw, y0, y1] of pylonSections) {
      const row = [];
      const yc = (y0 + y1) * 0.5, hh = (y1 - y0) * 0.5;
      for (let u = 0; u < P; u++) {
        const a = (Math.PI * 2 * u) / P;
        const ca = Math.cos(a), sa = Math.sin(a);
        row.push([cx + hw * Math.sign(ca) * Math.pow(Math.abs(ca), 0.7), yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), 0.7), z]);
      }
      pg.push(row);
    }
    mesh.loft(pg, 'SkinWhite', { closedU: true, autoOrient: true });

    // Accessory gearbox / drain mast fairings under the fan cowl
    mesh.box([cx, cy - 1.135, 0.25], [0.055, 0.055, 0.34], 'SkinGrey');
    mesh.box([cx, cy - 1.17, 0.05], [0.022, 0.055, 0.035], 'DarkMetal');
  }
}

// ---------------------------------------------------------------------------
// Livery artwork: bold paint ribbons projected onto the fuselage and fin skin
// ---------------------------------------------------------------------------
// Uppercase glyphs in a 6-unit cap-height box, stroke polylines (x right, y up).
const CAP_FONT = {
  A: { w: 4.0, strokes: [[[0, 0], [2, 6], [4, 0]], [[0.9, 2.2], [3.1, 2.2]]] },
  I: { w: 1.2, strokes: [[[0.6, 0], [0.6, 6]]] },
  R: { w: 4.0, strokes: [[[0.5, 0], [0.5, 6], [2.9, 6], [3.9, 5.2], [3.9, 3.8], [2.9, 3.0], [0.5, 3.0]], [[2.2, 3.0], [3.9, 0]]] },
  B: { w: 4.0, strokes: [[[0.5, 0], [0.5, 6], [2.9, 6], [3.8, 5.2], [3.8, 4.0], [2.9, 3.3], [0.5, 3.3]], [[0.5, 3.3], [3.1, 3.3], [3.9, 2.5], [3.9, 1.0], [3.0, 0], [0.5, 0]]] },
  U: { w: 4.0, strokes: [[[0.5, 6], [0.5, 1.6], [1.4, 0.3], [2.6, 0.3], [3.5, 1.6], [3.5, 6]]] },
  S: { w: 4.0, strokes: [[[3.7, 5.0], [2.8, 6.0], [1.2, 6.0], [0.4, 5.1], [0.4, 4.2], [1.2, 3.4], [2.9, 2.8], [3.7, 2.0], [3.7, 1.0], [2.8, 0.0], [1.2, 0.0], [0.3, 1.0]]] },
  E: { w: 3.8, strokes: [[[3.5, 6], [0.5, 6], [0.5, 0], [3.5, 0]], [[0.5, 3.1], [2.9, 3.1]]] },
  L: { w: 3.4, strokes: [[[0.5, 6], [0.5, 0], [3.2, 0]]] },
  P: { w: 4.0, strokes: [[[0.5, 0], [0.5, 6], [2.9, 6], [3.9, 5.1], [3.9, 3.6], [2.9, 2.7], [0.5, 2.7]]] },
  D: { w: 4.0, strokes: [[[0.5, 0], [0.5, 6], [2.5, 6], [3.8, 4.8], [3.8, 1.2], [2.5, 0], [0.5, 0]]] },
  V: { w: 4.2, strokes: [[[0.2, 6], [2.1, 0], [4.0, 6]]] },
  X: { w: 4.0, strokes: [[[0.3, 0], [3.7, 6]], [[0.3, 6], [3.7, 0]]] },
  T: { w: 4.0, strokes: [[[0, 6], [4, 6]], [[2, 6], [2, 0]]] },
  '3': { w: 4.0, strokes: [[[0.3, 5.2], [1.1, 6.0], [2.9, 6.0], [3.7, 5.2], [3.7, 4.1], [2.9, 3.2], [1.6, 3.2]], [[2.9, 3.2], [3.8, 2.3], [3.8, 1.0], [2.9, 0.0], [1.1, 0.0], [0.3, 0.9]]] },
  '2': { w: 4.0, strokes: [[[0.3, 5.0], [1.0, 6.0], [2.9, 6.0], [3.7, 5.1], [3.7, 4.2], [0.3, 0.0], [3.8, 0.0]]] },
  '0': { w: 4.0, strokes: [[[1.2, 0.0], [0.4, 1.0], [0.4, 5.0], [1.2, 6.0], [2.8, 6.0], [3.6, 5.0], [3.6, 1.0], [2.8, 0.0], [1.2, 0.0]]] },
  '6': { w: 4.0, strokes: [[[3.3, 5.6], [2.6, 6.0], [1.4, 6.0], [0.5, 4.9], [0.5, 1.0], [1.3, 0.0], [2.8, 0.0], [3.6, 0.9], [3.6, 2.2], [2.8, 3.1], [1.3, 3.1], [0.5, 2.2]]] },
  '4': { w: 4.0, strokes: [[[3.0, 0], [3.0, 6], [0.2, 1.9], [3.9, 1.9]]] },
  '-': { w: 2.4, strokes: [[[0.4, 3.0], [2.0, 3.0]]] },
  ' ': { w: 2.0, strokes: [] },
};
const ellStroke = (cx, cy, rx, ry) => {
  const pts = [];
  for (let i = 0; i <= 10; i++) {
    const a = (Math.PI * 2 * i) / 10;
    pts.push([cx + Math.cos(a) * rx, cy + Math.sin(a) * ry]);
  }
  return pts;
};
// Lowercase glyphs in a 4-unit x-height box (some have ascenders/descenders).
const LOW_FONT = {
  n: { w: 4.0, strokes: [[[0.55, 0], [0.55, 4]], [[0.55, 3.0], [1.0, 3.75], [1.8, 4.1], [2.7, 3.9], [3.3, 3.4], [3.45, 2.6], [3.45, 0]]] },
  e: { w: 3.9, strokes: [[[0.45, 2.05], [3.45, 2.05], [3.35, 3.0], [2.85, 3.85], [2.0, 4.15], [1.15, 4.0], [0.5, 3.3], [0.3, 2.1], [0.5, 1.0], [1.15, 0.25], [2.05, 0.0], [2.9, 0.2], [3.35, 0.8]]] },
  o: { w: 4.0, strokes: [ellStroke(2.0, 2.05, 1.5, 2.0)] },
  u: { w: 4.0, strokes: [[[0.55, 4], [0.55, 1.3], [0.95, 0.4], [1.8, 0.0], [2.8, 0.15], [3.45, 0.9]], [[3.45, 4], [3.45, 0]]] },
  b: { w: 4.0, strokes: [[[0.55, 6], [0.55, 0]], [[0.55, 3.1], [1.1, 3.85], [2.0, 4.1], [2.9, 3.85], [3.5, 3.1], [3.55, 1.9], [3.0, 0.8], [2.0, 0.0], [1.1, 0.15], [0.55, 0.9]]] },
  a: { w: 4.0, strokes: [[[0.65, 3.5], [1.3, 4.05], [2.5, 4.1], [3.2, 3.6], [3.45, 2.7], [3.45, 0]], [[3.45, 2.15], [1.6, 2.15], [0.75, 1.65], [0.55, 0.85], [1.1, 0.15], [2.1, 0.0], [3.0, 0.35], [3.45, 1.0]]] },
  t: { w: 3.0, strokes: [[[1.35, 6], [1.35, 0.9], [1.75, 0.2], [2.6, 0.0], [3.0, 0.25]], [[0.25, 4], [2.75, 4]]] },
  l: { w: 1.5, strokes: [[[0.55, 6], [0.55, 0.8], [0.95, 0.15], [1.5, 0.05]]] },
  f: { w: 3.0, strokes: [[[3.0, 5.6], [2.4, 6.0], [1.7, 5.7], [1.35, 4.8], [1.35, 0]], [[0.35, 4], [2.7, 4]]] },
  i: { w: 1.2, strokes: [[[0.6, 0], [0.6, 4]], [[0.6, 5.1], [0.6, 5.6]]] },
  c: { w: 3.6, strokes: [[[3.3, 3.2], [2.8, 3.9], [1.9, 4.1], [1.0, 3.8], [0.4, 3.0], [0.3, 2.0], [0.6, 1.0], [1.3, 0.25], [2.2, 0.0], [3.0, 0.35], [3.35, 0.85]]] },
  y: { w: 3.9, strokes: [[[0.35, 4], [0.5, 3.2], [1.0, 2.2], [1.9, 0.2]], [[3.5, 4], [2.4, 1.0], [1.4, -1.2], [0.8, -1.9], [0.2, -2.0]]] },
  ' ': { w: 2.0, strokes: [] },
};

// Paints a word on the fuselage side as thick ribbons wrapped onto the hull skin.
// Text reads left to right for a viewer on either side; zCenter is the word centre,
// baselineY the bottom of the glyph box and height the em height (6 units for
// capitals, 4 units for lowercase).
function drawFuselageWord(mesh, font, em, text, side, zCenter, baselineY, height, mat, opts = {}) {
  const tracking = opts.tracking === undefined ? 1.25 : opts.tracking;
  const widen = opts.widen || 1.0;
  const hwK = opts.hw === undefined ? 0.10 : opts.hw;
  const off = opts.off === undefined ? 0.055 : opts.off;
  const glyphs = [];
  let units = 0;
  for (const ch of text) {
    const g = font[ch] || font[' '] || { w: 2.0, strokes: [] };
    glyphs.push(g);
    units += g.w * widen + tracking;
  }
  units -= tracking;
  const s = height / em;
  const dir = side > 0 ? -1 : 1;
  let cursor = zCenter - dir * units * s * 0.5;
  const hw = Math.max(0.012, hwK * height);
  const ribbon = (za, ya, zb, yb) => {
    const dz = zb - za, dy = yb - ya;
    const l = Math.hypot(dz, dy);
    if (l < 1e-6) return;
    const nz = (-dy / l) * hw, ny = (dz / l) * hw;
    const segments = Math.max(1, Math.ceil(l / 0.07));
    for (let j = 0; j < segments; j++) {
      const t0 = j / segments, t1 = (j + 1) / segments;
      const z0 = za + dz * t0, z1 = za + dz * t1;
      const y0 = ya + dy * t0, y1 = ya + dy * t1;
      const c = [
        fuseAtZY(z0 + nz, y0 + ny, side, off), fuseAtZY(z1 + nz, y1 + ny, side, off),
        fuseAtZY(z1 - nz, y1 - ny, side, off), fuseAtZY(z0 - nz, y0 - ny, side, off),
      ];
      const zm = (z0 + z1) * 0.5, ym = (y0 + y1) * 0.5;
      const nrm = fuseNormal(zm, fuseAngleForY(zm, ym, side));
      mesh.triOut(c[0], c[1], c[2], mat, nrm);
      mesh.triOut(c[0], c[2], c[3], mat, nrm);
    }
  };
  const joint = (z, y) => {
    const pts = [];
    for (let i = 0; i < 10; i++) {
      const a = (Math.PI * 2 * i) / 10;
      pts.push(fuseAtZY(z + Math.cos(a) * hw, y + Math.sin(a) * hw, side, off));
    }
    const nrm = fuseNormal(z, fuseAngleForY(z, y, side));
    mesh.fan(fuseAtZY(z, y, side, off), pts.concat([pts[0]]), mat, nrm);
  };
  for (const g of glyphs) {
    for (const line of g.strokes) {
      for (let i = 0; i + 1 < line.length; i++) {
        const p0 = line[i], p1 = line[i + 1];
        const za = cursor + dir * p0[0] * widen * s, ya = baselineY + p0[1] * s;
        const zb = cursor + dir * p1[0] * widen * s, yb = baselineY + p1[1] * s;
        ribbon(za, ya, zb, yb);
        joint(za, ya);
        joint(zb, yb);
      }
    }
    cursor += dir * (g.w * widen + tracking) * s;
  }
}

// Paints lowercase "neo" style lettering diagonally on the vertical fin faces. The
// word reads downhill on the right side and uphill on the left side so it is legible
// from both sides; strokes that would leave the fixed fin area are dropped.
function drawFinWord(mesh, text, side, startZY, phiDeg, xHeight, mat, opts = {}) {
  const tracking = opts.tracking === undefined ? 0.85 : opts.tracking;
  const hwK = opts.hw === undefined ? 0.105 : opts.hw;
  const off = opts.off === undefined ? 0.016 : opts.off;
  const phi = rad(phiDeg);
  const sgn = side > 0 ? -1 : 1;
  const ux = Math.cos(phi), uy = sgn * Math.sin(phi);   // screen advance (right, up)
  const vx = -sgn * Math.sin(phi), vy = Math.cos(phi);  // screen glyph-up
  const s = xHeight / 4;
  const hw = hwK * xHeight;
  const toWorld = (dx, dy) => [startZY[0] - side * dx, startZY[1] + dy];
  const upZ = -Math.sin(phi), upY = Math.cos(phi);
  const inFin = (z, y) => {
    if (y < 2.30 || y > 9.02) return false;
    const k = finAt(y);
    return z > k.zLE + 0.10 && z < finHingeZ(y) - 0.08;
  };
  const ribbon = (za, ya, zb, yb) => {
    const dz = zb - za, dy = yb - ya;
    const l = Math.hypot(dz, dy);
    if (l < 1e-6) return;
    const segments = Math.max(1, Math.ceil(l / 0.07));
    for (let j = 0; j < segments; j++) {
      const t0 = j / segments, t1 = (j + 1) / segments;
      const z0 = za + dz * t0, y0 = ya + dy * t0, z1 = za + dz * t1, y1 = ya + dy * t1;
      const corners = [
        [z0 + upZ * hw, y0 + upY * hw], [z1 + upZ * hw, y1 + upY * hw],
        [z1 - upZ * hw, y1 - upY * hw], [z0 - upZ * hw, y0 - upY * hw],
      ];
      if (!corners.every(([z, y]) => inFin(z, y))) continue;
      const q = corners.map(([z, y]) => finPoint(y, z, side, off));
      mesh.triOut(q[0], q[1], q[2], mat, [side, 0, 0]);
      mesh.triOut(q[0], q[2], q[3], mat, [side, 0, 0]);
    }
  };
  const joint = (z, y) => {
    if (!inFin(z, y)) return;
    const pts = [];
    for (let i = 0; i < 10; i++) {
      const a = (Math.PI * 2 * i) / 10;
      pts.push(finPoint(y + Math.sin(a) * hw, z + Math.cos(a) * hw, side, off));
    }
    const c = finPoint(y, z, side, off);
    for (let i = 0; i < pts.length; i++) mesh.triOut(c, pts[i], pts[(i + 1) % pts.length], mat, [side, 0, 0]);
  };
  let cursor = 0;
  for (const ch of text) {
    const g = LOW_FONT[ch] || LOW_FONT[' '];
    for (const line of g.strokes) {
      for (let i = 0; i + 1 < line.length; i++) {
        const p0 = line[i], p1 = line[i + 1];
        const dx0 = (cursor + p0[0] * s) * ux + p0[1] * s * vx;
        const dy0 = (cursor + p0[0] * s) * uy + p0[1] * s * vy;
        const dx1 = (cursor + p1[0] * s) * ux + p1[1] * s * vx;
        const dy1 = (cursor + p1[0] * s) * uy + p1[1] * s * vy;
        const A = toWorld(dx0, dy0), B = toWorld(dx1, dy1);
        ribbon(A[0], A[1], B[0], B[1]);
        joint(A[0], A[1]);
        joint(B[0], B[1]);
      }
    }
    cursor += (g.w + tracking) * s;
  }
}

// Small airbus-style roundel: blue disc with a white inner swoosh, on the nose flank.
function drawNoseEmblem(mesh, side, zc, yc, r) {
  const pts = [];
  for (let i = 0; i < 14; i++) {
    const a = (Math.PI * 2 * i) / 14;
    pts.push(fuseAtZY(zc + Math.cos(a) * r, yc + Math.sin(a) * r, side, 0.050));
  }
  const nrm = fuseNormal(zc, fuseAngleForY(zc, yc, side));
  mesh.fan(fuseAtZY(zc, yc, side, 0.050), pts.concat([pts[0]]), 'SkinBlue', nrm);
  // White crescent inside the disc
  const arc = [];
  for (let i = 0; i <= 6; i++) {
    const a = rad(-150 + 120 * (i / 6));
    arc.push([zc + Math.cos(a) * r * 0.56, yc + Math.sin(a) * r * 0.56]);
  }
  for (let i = 0; i + 1 < arc.length; i++) {
    mesh.beam(fuseAtZY(arc[i][0], arc[i][1], side, 0.058), fuseAtZY(arc[i + 1][0], arc[i + 1][1], side, 0.058), r * 0.16, r * 0.06, 'SkinWhite');
  }
}

// Small word painted on the cylindrical engine cowl flank (LEAP logo).
function drawCowlWord(mesh, cx, cy, side, a0, zCenter, yCenter, capHeight, text, mat, opts = {}) {
  const tracking = opts.tracking === undefined ? 1.0 : opts.tracking;
  const widen = opts.widen || 1.0;
  const rRef = 1.24, sAng = side > 0 ? 1 : -1;
  const glyphs = [];
  let units = 0;
  for (const ch of text) { const g = CAP_FONT[ch] || CAP_FONT[' ']; glyphs.push(g); units += g.w * widen + tracking; }
  units -= tracking;
  const s = capHeight / 6;
  const dir = side > 0 ? -1 : 1;
  const cursor0 = zCenter - dir * units * s * 0.5;
  const hw = 0.105 * capHeight;
  const mapPt = (z, y, off) => cowlPoint(cx, cy, z, a0 + sAng * (y / rRef), off);
  let cursor = cursor0;
  for (const g of glyphs) {
    for (const line of g.strokes) {
      for (let i = 0; i + 1 < line.length; i++) {
        const p0 = line[i], p1 = line[i + 1];
        const za = cursor + dir * p0[0] * widen * s, ya = yCenter + (p0[1] - 3) * s;
        const zb = cursor + dir * p1[0] * widen * s, yb = yCenter + (p1[1] - 3) * s;
        const dz = zb - za, dy = yb - ya;
        const l = Math.hypot(dz, dy);
        if (l < 1e-6) continue;
        const nz = (-dy / l) * hw, ny = (dz / l) * hw;
        const segs = Math.max(1, Math.ceil(l / 0.06));
        for (let j = 0; j < segs; j++) {
          const t0 = j / segs, t1 = (j + 1) / segs;
          const z0 = za + dz * t0, y0 = ya + dy * t0, z1 = za + dz * t1, y1 = ya + dy * t1;
          const c = [
            mapPt(z0 + nz, y0 + ny, 0.018), mapPt(z1 + nz, y1 + ny, 0.018),
            mapPt(z1 - nz, y1 - ny, 0.018), mapPt(z0 - nz, y0 - ny, 0.018),
          ];
          const nrm = norm([(c[0][0] + c[1][0] + c[2][0] + c[3][0]) * 0.25 - cx, (c[0][1] + c[1][1] + c[2][1] + c[3][1]) * 0.25 - cy, 0]);
          mesh.triOut(c[0], c[1], c[2], mat, nrm);
          mesh.triOut(c[0], c[2], c[3], mat, nrm);
        }
      }
    }
    cursor += dir * (g.w * widen + tracking) * s;
  }
}

function buildLiveryArt(mesh) {
  const phi = 69.3;       // diagonal for the fin wordmark, along the rudder hinge sweep
  const finH = 1.10;      // fin wordmark x-height
  const finLen = 3 * 1.14 * finH; // n + e + o advance length
  for (const side of [-1, 1]) {
    // Big pale "neo" watermark above the window line (behind the windows)
    drawFuselageWord(mesh, LOW_FONT, 4, 'neo', side, -8.55, 0.13, 1.52, 'SkinPale', { tracking: 0.95, widen: 1.10, hw: 0.135, off: 0.011 });
    // "A320" (navy) and "AIRBUS" (azure) titles below the window line
    drawFuselageWord(mesh, CAP_FONT, 6, 'A320', side, -7.95, -0.36, 0.50, 'SkinNavy', { tracking: 1.75, widen: 1.35, hw: 0.10 });
    drawFuselageWord(mesh, CAP_FONT, 6, 'AIRBUS', side, -11.27, -0.36, 0.50, 'SkinBlue', { tracking: 1.50, widen: 1.70, hw: 0.10 });
    // Pale slogan above the window line, aft of the watermark
    drawFuselageWord(mesh, LOW_FONT, 4, 'unbeatable fuel efficiency', side, -0.35, 0.66, 0.30, 'SkinPale', { tracking: 1.45, hw: 0.105 });
    // Registration and line number ahead of the tail sweep
    drawFuselageWord(mesh, CAP_FONT, 6, 'D-AVVB', side, 8.35, 0.84, 0.19, 'SkinInk', { tracking: 1.1, widen: 1.12, hw: 0.085 });
    drawFuselageWord(mesh, CAP_FONT, 6, '6642', side, 8.35, 0.66, 0.16, 'SkinInk', { tracking: 1.6, widen: 1.35, hw: 0.085 });
    // Small Airbus nose logo below the cockpit windows
    drawNoseEmblem(mesh, side, -17.30, 0.115, 0.070);
    drawFuselageWord(mesh, CAP_FONT, 6, 'AIRBUS', side, -17.00, 0.062, 0.105, 'SkinBlue', { tracking: 1.1, widen: 1.15, hw: 0.105 });
    // Small red EXIT stencils on the overwing exits
    for (const ez of [-0.94, -0.46]) {
      drawFuselageWord(mesh, CAP_FONT, 6, 'EXIT', side, ez, 0.66, 0.085, 'SkinMarking', { tracking: 0.9, widen: 1.0, hw: 0.115 });
    }
  }
  // "neo" on the fin (the call inside buildTail paints it before the tail light box;
  // here the word is drawn on both faces with the same diagonal and size).
  void phi; void finH; void finLen;
}

// ---------------------------------------------------------------------------
// Materials and OBJ writer
// ---------------------------------------------------------------------------
const MATERIALS = {
  SkinWhite:   { kd: [0.925, 0.938, 0.950], ks: [0.64, 0.68, 0.72], ns: 104 },
  SkinBelly:   { kd: [0.640, 0.670, 0.710], ks: [0.55, 0.58, 0.63], ns: 84 },
  SkinGrey:    { kd: [0.400, 0.430, 0.480], ks: [0.30, 0.32, 0.36], ns: 60 },
  SkinTeal:    { kd: [0.035, 0.360, 0.410], ks: [0.48, 0.56, 0.58], ns: 100 },
  SkinNavy:    { kd: [0.035, 0.075, 0.270], ks: [0.36, 0.42, 0.56], ns: 96 },
  SkinBlue:    { kd: [0.130, 0.330, 0.670], ks: [0.40, 0.46, 0.56], ns: 96 },
  SkinPale:    { kd: [0.580, 0.650, 0.740], ks: [0.30, 0.33, 0.38], ns: 64 },
  SkinPaleFin: { kd: [0.620, 0.700, 0.820], ks: [0.32, 0.36, 0.44], ns: 72 },
  SkinLeap:    { kd: [0.760, 0.055, 0.065], ks: [0.42, 0.30, 0.30], ns: 64 },
  SkinInk:     { kd: [0.020, 0.024, 0.032], ks: [0.24, 0.26, 0.30], ns: 64 },
  SkinMask:    { kd: [0.028, 0.032, 0.040], ks: [0.62, 0.65, 0.70], ns: 128 },
  CockpitFrame:{ kd: [0.030, 0.034, 0.042], ks: [0.42, 0.45, 0.50], ns: 96 },
  SkinDark:    { kd: [0.115, 0.130, 0.160], ks: [0.55, 0.58, 0.62], ns: 80 },
  SkinSeam:    { kd: [0.630, 0.660, 0.700], ks: [0.42, 0.45, 0.50], ns: 64 },
  PanelLine:   { kd: [0.335, 0.365, 0.410], ks: [0.36, 0.39, 0.44], ns: 58 },
  SkinMarking: { kd: [0.780, 0.130, 0.100], ks: [0.50, 0.42, 0.40], ns: 64 },
  SkinSilver:  { kd: [0.760, 0.780, 0.820], ks: [0.94, 0.95, 0.98], ns: 140 },
  SkinMetal:   { kd: [0.830, 0.845, 0.870], ks: [0.98, 0.985, 1.00], ns: 180 },
  SkinTitanium:{ kd: [0.400, 0.365, 0.330], ks: [0.88, 0.84, 0.78], ns: 128 },
  DarkMetal:   { kd: [0.240, 0.270, 0.320], ks: [0.90, 0.92, 0.96], ns: 138 },
  Radome:      { kd: [0.135, 0.145, 0.165], ks: [0.30, 0.32, 0.36], ns: 40 },
  CanopyGlass: { kd: [0.012, 0.020, 0.036], ks: [0.075, 0.095, 0.125], ke: [0.014, 0.028, 0.054], ns: 72 },
  WindowGlass: { kd: [0.045, 0.075, 0.120], ks: [0.96, 0.97, 1.00], ke: [0.005, 0.010, 0.020], ns: 210 },
  ExhaustGlow: { kd: [0.085, 0.080, 0.075], ks: [0.22, 0.20, 0.18], ke: [0.060, 0.030, 0.015], ns: 40 },
  NavLightRed: { kd: [0.92, 0.12, 0.10], ks: [0.60, 0.22, 0.20], ke: [0.62, 0.05, 0.04], ns: 72 },
  NavLightGreen:{ kd: [0.12, 0.92, 0.26], ks: [0.22, 0.60, 0.22], ke: [0.05, 0.62, 0.14], ns: 72 },
};

function writeObj(name, mesh, materials) {
  const lines = [];
  lines.push(`# Original procedural model: ${name} (project-owned, CC0)`);
  lines.push('# Generated by tools/generate_a320_model.js  (Airbus A320neo)');
  lines.push(`mtllib ${name}.mtl`);
  let vCount = 0, nCount = 0, triCount = 0;
  const vIdx = new Map(), nIdx = new Map();
  const vLines = [], nLines = [], body = [];
  const keyOf = (p) => `${p[0].toFixed(4)},${p[1].toFixed(4)},${p[2].toFixed(4)}`;
  const getV = (p) => {
    const k = keyOf(p);
    if (vIdx.has(k)) return vIdx.get(k);
    vLines.push(`v ${p[0].toFixed(4)} ${p[1].toFixed(4)} ${p[2].toFixed(4)}`);
    vIdx.set(k, ++vCount);
    return vCount;
  };
  const getN = (n) => {
    const k = keyOf(n);
    if (nIdx.has(k)) return nIdx.get(k);
    nLines.push(`vn ${n[0].toFixed(4)} ${n[1].toFixed(4)} ${n[2].toFixed(4)}`);
    nIdx.set(k, ++nCount);
    return nCount;
  };
  const used = new Set();
  for (const mat of mesh.order) {
    const tris = mesh.groups.get(mat);
    if (!tris || tris.length === 0) continue;
    if (!materials[mat]) throw new Error(`Undefined material used: ${mat}`);
    used.add(mat);
    body.push(`g ${mat}`);
    body.push(`usemtl ${mat}`);
    for (const t of tris) {
      const ia = getV(t.a), ib = getV(t.b), ic = getV(t.c);
      const na = getN(t.na), nb = getN(t.nb), nc = getN(t.nc);
      body.push(`f ${ia}//${na} ${ib}//${nb} ${ic}//${nc}`);
      triCount++;
    }
  }
  // Push in chunks so the larger mesh cannot overflow the call stack
  for (const chunk of [vLines, nLines, body]) {
    for (const l of chunk) lines.push(l);
  }
  fs.writeFileSync(path.join(OUT, name + '.obj'), lines.join('\n') + '\n');

  const mtl = ['# Original procedural materials for the Airbus A320neo (project-owned, CC0)', ''];
  for (const [m, d] of Object.entries(materials)) {
    if (!used.has(m)) continue;
    mtl.push(`newmtl ${m}`);
    mtl.push(`Ka ${(d.kd[0] * 0.2).toFixed(3)} ${(d.kd[1] * 0.2).toFixed(3)} ${(d.kd[2] * 0.2).toFixed(3)}`);
    mtl.push(`Kd ${d.kd.map((x) => x.toFixed(3)).join(' ')}`);
    mtl.push(`Ks ${(d.ks || [0.6, 0.62, 0.68]).map((x) => x.toFixed(3)).join(' ')}`);
    mtl.push(`Ke ${(d.ke || [0, 0, 0]).map((x) => x.toFixed(3)).join(' ')}`);
    mtl.push(`Ns ${(d.ns || 96).toFixed(1)}`);
    mtl.push('d 1.0');
    mtl.push('');
  }
  fs.writeFileSync(path.join(OUT, name + '.mtl'), mtl.join('\n'));
  console.log(`${name}: ${vCount} vertices, ${triCount} triangles, ${used.size} materials`);
}

// ---------------------------------------------------------------------------
// Build
// ---------------------------------------------------------------------------
const mesh = new Mesh();
buildFuselage(mesh);
buildCockpitGlazing(mesh);
buildCabinWindowsAndDoors(mesh);
buildWings(mesh);
buildFlapTrackCanoes(mesh);
buildTail(mesh);
buildEngines(mesh);
buildLiveryArt(mesh);
writeObj('a320', mesh, MATERIALS);
