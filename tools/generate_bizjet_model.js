// Original procedural business-jet model generator for FlightSimulator.
// License: CC0 / project-owned original geometry. No external assets are used.
// Generates models/aircraft.obj and models/aircraft.mtl for the Twinjet Business Aircraft.
// Local frame: +X right, +Y up, -Z forward (nose), metres.
//
// The airframe envelope and every animated part anchor (flap/aileron/elevator/rudder
// hinges, gear anchors, lights, cockpit eye/cutout) are kept compatible with
// AircraftCatalog::makeBusinessJet() / defaultBusinessJetLayout().
//
// "Perfect" pass: sleek cockpit roof with five framed window panes and wipers, rounded
// cabin windows with rubber seals, entry/exit/baggage doors with rounded seams, a
// polished white-over-navy "TWINJET" livery with the N350TJ registration, fin speed
// bands, sea-point winglets, faired rear-fuselage turbofans on swept pylons, T-tail
// with bullet fairing, antennas, probes, wicks and light lenses.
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
// Mesh container with smooth-normal lofting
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
    const n = norm(cross(sub(b, a), sub(c, a)));
    if (len(cross(sub(b, a), sub(c, a))) < 1e-10) return;
    this._push({ a, b, c, na: n, nb: n, nc: n }, mat);
  }
  flatQuad(a, b, c, d, mat) {
    this.flatTri(a, b, c, mat);
    this.flatTri(a, c, d, mat);
  }
  tri(a, b, c, mat, na, nb, nc) {
    this._push({ a, b, c, na: na || norm(cross(sub(b, a), sub(c, a))), nb: nb || na || norm(cross(sub(b, a), sub(c, a))), nc: nc || na || norm(cross(sub(b, a), sub(c, a))) }, mat);
  }
  quad(a, b, c, d, mat, na, nb, nc, nd) {
    this.tri(a, b, c, mat, na, nb, nc);
    this.tri(a, c, d, mat, na, nc, nd || nc);
  }
  // Triangle with explicit per-vertex normals, re-wound so it faces the given normal.
  triN(a, b, c, mat, na, nb, nc) {
    const cr = cross(sub(b, a), sub(c, a));
    const avg = add(add(na, nb), nc);
    if (dot(cr, avg) < 0) this.tri(a, c, b, mat, na, nc, nb);
    else this.tri(a, b, c, mat, na, nb, nc);
  }
  quadN(p0, p1, p2, p3, n0, n1, n2, n3, mat) {
    this.triN(p0, p1, p2, mat, n0, n1, n2);
    this.triN(p0, p2, p3, mat, n0, n2, n3);
  }
  // Smooth-shaded surface grid[v][u] = [x,y,z]. closedU wraps around u.
  loft(grid, matFn, opts = {}) {
    const closedU = opts.closedU !== false;
    const nv = grid.length, nu = grid[0].length;
    const uMax = closedU ? nu : nu - 1;

    // Optional automatic winding so faces point away from the grid centroid.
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
    if (opts.flipForced !== undefined) flip = !!opts.flipForced;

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
  // Axis-aligned box
  box(center, half, mat) {
    const [cx, cy, cz] = center, [hx, hy, hz] = half;
    const p = (x, y, z) => [cx + x * hx, cy + y * hy, cz + z * hz];
    const p000 = p(-1, -1, -1), p100 = p(1, -1, -1), p110 = p(1, 1, -1), p010 = p(-1, 1, -1);
    const p001 = p(-1, -1, 1), p101 = p(1, -1, 1), p111 = p(1, 1, 1), p011 = p(-1, 1, 1);
    this.flatQuad(p010, p110, p111, p011, mat);
    this.flatQuad(p000, p001, p101, p100, mat);
    this.flatQuad(p000, p100, p110, p010, mat);
    this.flatQuad(p101, p001, p011, p111, mat);
    this.flatQuad(p001, p000, p010, p011, mat);
    this.flatQuad(p100, p101, p111, p110, mat);
  }
  // Oriented box beam between two points with rectangular cross-section (halfW, halfH)
  beam(a, b, halfW, halfH, mat, upHint) {
    const dir = sub(b, a);
    const L = len(dir);
    if (L < 1e-5) return;
    const yAxis = mul(dir, 1 / L);
    let ref = upHint || (Math.abs(yAxis[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0]);
    let zAxis = norm(cross(ref, yAxis));
    let xAxis = norm(cross(yAxis, zAxis));
    const pt = (sx, sy, sz) => add(add(add(a, mul(yAxis, (sy + 1) * 0.5 * L)), mul(xAxis, sx * halfW)), mul(zAxis, sz * halfH));
    const p000 = pt(-1, -1, -1), p100 = pt(1, -1, -1), p110 = pt(1, 1, -1), p010 = pt(-1, 1, -1);
    const p001 = pt(-1, -1, 1), p101 = pt(1, -1, 1), p111 = pt(1, 1, 1), p011 = pt(-1, 1, 1);
    this.flatQuad(p010, p110, p111, p011, mat);
    this.flatQuad(p000, p001, p101, p100, mat);
    this.flatQuad(p000, p100, p110, p010, mat);
    this.flatQuad(p101, p001, p011, p111, mat);
    this.flatQuad(p001, p000, p010, p011, mat);
    this.flatQuad(p100, p101, p111, p110, mat);
  }
  // Flat disc facing -Z (facing=-1) or +Z (facing=+1), centre [x,y,z]
  discZ(center, rx, ry, mat, segs = 24, facing = -1) {
    const [cx, cy, cz] = center;
    for (let s = 0; s < segs; s++) {
      const a0 = (Math.PI * 2 * s) / segs, a1 = (Math.PI * 2 * (s + 1)) / segs;
      const p0 = [cx + Math.cos(a0) * rx, cy + Math.sin(a0) * ry, cz];
      const p1 = [cx + Math.cos(a1) * rx, cy + Math.sin(a1) * ry, cz];
      if (facing < 0) this.flatTri(center, p1, p0, mat); else this.flatTri(center, p0, p1, mat);
    }
  }
  // Surface of revolution around an axis parallel to Z through (cx, cy).
  // profile: array of [z, r, mat]; rows joined with smooth normals.
  lathe(cx, cy, profile, segs, opts = {}) {
    const autoOrient = opts.autoOrient !== false;
    const grid = profile.map(([z, r]) => {
      const row = [];
      for (let s = 0; s < segs; s++) {
        const a = (Math.PI * 2 * s) / segs;
        row.push([cx + Math.cos(a) * r, cy + Math.sin(a) * r, z]);
      }
      return row;
    });
    const nv = profile.length;
    const matForRow = (v) => profile[v + 1][2] || profile[v][2];
    if (autoOrient) {
      const ringN = profilesRingCentroid(grid);
      let flip = false;
      let score = 0;
      for (let v = 0; v < nv - 1; v++) {
        for (let u = 0; u < segs; u++) {
          const u1 = (u + 1) % segs;
          const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1];
          const n = cross(sub(p01, p00), sub(p11, p00));
          const fc = mul(add(add(p00, p01), p11), 1 / 3);
          score += dot(n, sub(fc, ringN));
        }
      }
      if (score < 0) flip = true;
      if (opts.inward) flip = !flip;
      this._latheEmit(grid, segs, matForRow, flip);
    } else {
      this._latheEmit(grid, segs, matForRow, !!opts.flip);
    }
  }
  _latheEmit(grid, segs, matForRow, flip) {
    const nv = grid.length;
    const nrm = Array.from({ length: nv }, () => Array.from({ length: segs }, () => [0, 0, 0]));
    const faces = [];
    for (let v = 0; v < nv - 1; v++) {
      for (let u = 0; u < segs; u++) {
        const u1 = (u + 1) % segs;
        const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1], p10 = grid[v + 1][u];
        let n1 = cross(sub(p01, p00), sub(p11, p00));
        let n2 = cross(sub(p11, p00), sub(p10, p00));
        if (flip) { n1 = mul(n1, -1); n2 = mul(n2, -1); }
        const acc = (i, j, n) => { nrm[i][j] = add(nrm[i][j], n); };
        acc(v, u, n1); acc(v, u1, n1); acc(v + 1, u1, n1);
        acc(v, u, n2); acc(v + 1, u1, n2); acc(v + 1, u, n2);
        faces.push({ v, u, u1, mat: matForRow(v) });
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

function profilesRingCentroid(grid) {
  let c = [0, 0, 0], n = 0;
  for (const row of grid) { for (const p of row) { c[0] += p[0]; c[1] += p[1]; c[2] += p[2]; n++; } }
  return mul(c, 1 / n);
}

// ---------------------------------------------------------------------------
// Curve helpers
// ---------------------------------------------------------------------------
// Uniform Catmull-Rom through an array of numeric vectors, sampling `sub` steps per segment.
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
        const v = 0.5 * ((2 * p1[k]) + (-p0[k] + p2[k]) * t + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * t2 + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * t3);
        row.push(v);
      }
      out.push(row);
    }
  }
  return out;
}

// ---------------------------------------------------------------------------
// Fuselage definition
// ---------------------------------------------------------------------------
// Key stations: [z, halfWidth, yBottom, yTop]
const FUSELAGE_KEYS = [
  [-6.80, 0.012, -0.020, 0.022],
  [-6.62, 0.085, -0.090, 0.115],
  [-6.35, 0.165, -0.160, 0.200],
  [-6.00, 0.270, -0.235, 0.295],
  [-5.60, 0.385, -0.310, 0.395],
  [-5.15, 0.500, -0.385, 0.480],
  [-4.70, 0.605, -0.455, 0.545],
  [-4.30, 0.680, -0.505, 0.590],
  [-3.80, 0.730, -0.555, 0.605],
  [-3.10, 0.765, -0.600, 0.605],
  [-2.20, 0.790, -0.640, 0.605],
  [-1.20, 0.810, -0.665, 0.625],
  [-0.20, 0.815, -0.675, 0.680],
  [0.80, 0.800, -0.670, 0.730],
  [1.70, 0.775, -0.640, 0.770],
  [2.50, 0.715, -0.580, 0.800],
  [3.20, 0.620, -0.490, 0.820],
  [3.90, 0.495, -0.370, 0.840],
  [4.50, 0.370, -0.240, 0.860],
  [5.05, 0.255, -0.090, 0.880],
  [5.55, 0.160, 0.060, 0.880],
  [5.95, 0.095, 0.190, 0.850],
  [6.20, 0.060, 0.280, 0.800],
  [6.34, 0.030, 0.380, 0.720],
];

const FUSE_SAMPLES = catmull(FUSELAGE_KEYS, 4);
const FUSE_P = 0.88;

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

// Point on the fuselage surface at station z, radial angle a (0 = +X starboard, pi/2 = top)
function fuseSurfacePoint(z, a) {
  const { w, yb, yt } = fusectionAt(z);
  const yc = (yt + yb) * 0.5, hh = (yt - yb) * 0.5;
  const p = FUSE_P;
  const ca = Math.cos(a), sa = Math.sin(a);
  const x = w * Math.sign(ca) * Math.pow(Math.abs(ca), p);
  const y = yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), p);
  return [x, y, z];
}
function fuseSection(z) {
  const { w, yb, yt } = fusectionAt(z);
  return { w, yb, yt, yc: (yt + yb) * 0.5, hh: (yt - yb) * 0.5 };
}
// Half width of the fuselage flank at height y (superellipse section)
function fuseSideX(z, y) {
  const s = fuseSection(z);
  const r = clamp((y - s.yc) / s.hh, -0.9995, 0.9995);
  return s.w * Math.pow(Math.max(0, 1 - Math.pow(Math.abs(r), 2 / FUSE_P)), FUSE_P * 0.5);
}
// Height of the fuselage skin at half width x (inverse of fuseSideX)
function skinYAt(z, x) {
  const s = fuseSection(z);
  const t = clamp(Math.abs(x) / s.w, 0, 0.9995);
  return s.yc + s.hh * Math.pow(1 - Math.pow(t, 2 / FUSE_P), FUSE_P * 0.5);
}
// Unit normal of the fuselage flank at (z, y), +X side
function fuseSideNormal(z, y) {
  const e = 0.003;
  const y1 = clamp(y + e, -fusectionAt(z).yt + 1e-4, fusectionAt(z).yt - 1e-4);
  const y0 = clamp(y - e, -fusectionAt(z).yt + 1e-4, fusectionAt(z).yt - 1e-4);
  const dfdy = (fuseSideX(z, y1) - fuseSideX(z, y0)) / Math.max(1e-6, y1 - y0);
  const dfdz = (fuseSideX(z + e, y) - fuseSideX(z - e, y)) / (2 * e);
  return norm([1, -dfdy, -dfdz]);
}
// Point offset from the flank at (z, y); returns [x, y, z] and writes the normal to nOut
function fuseSidePt(z, y, side, off, nOut) {
  const n = fuseSideNormal(z, y);
  if (nOut) { nOut[0] = n[0] * side; nOut[1] = n[1]; nOut[2] = n[2]; }
  return [side * (fuseSideX(z, y) + off * n[0]), y + off * n[1], z + off * n[2]];
}
// Unit normal of the full section surface at (z, a)
function fuseSurfNormal(z, a) {
  const e = 0.004;
  const pa = norm(sub(fuseSurfacePoint(z, a + e), fuseSurfacePoint(z, a - e)));
  const pz = norm(sub(fuseSurfacePoint(z + e, a), fuseSurfacePoint(z - e, a)));
  let n = norm(cross(pa, pz));
  const p = fuseSurfacePoint(z, a);
  if (n[0] * Math.cos(a) + n[1] * Math.sin(a) < 0) n = mul(n, -1);
  return n;
}

// Polished navy-over-white livery. Sweep boundary keys: [z, yLine] (belly navy below the line,
// a thin polished silver band above it, white fuselage above that).
const SWEEP_KEYS = [
  [-6.00, -0.160], [-5.00, -0.220], [-3.50, -0.290], [-1.50, -0.320], [0.50, -0.320],
  [2.00, -0.300], [2.80, -0.200], [3.40, 0.000], [3.90, 0.220], [4.40, 0.460],
  [4.90, 0.660], [5.40, 0.860], [5.90, 1.050], [6.40, 1.300],
];
function yLineAt(z) {
  const K = SWEEP_KEYS;
  if (z <= K[0][0]) return K[0][1];
  if (z >= K[K.length - 1][0]) return K[K.length - 1][1];
  for (let i = 0; i < K.length - 1; i++) {
    if (z >= K[i][0] && z <= K[i + 1][0]) {
      const t = (z - K[i][0]) / (K[i + 1][0] - K[i][0]);
      const s = t * t * (3 - 2 * t) * 0.35 + t * 0.65;
      return lerp(K[i][1], K[i + 1][1], s);
    }
  }
  return K[K.length - 1][1];
}
const STRIPE_W = 0.050;

function liveryMat(center) {
  const [, y, z] = center;
  if (z < -5.98) return 'Radome';
  if (z > 6.26) return 'SkinBlue';
  const yL = yLineAt(z);
  if (y < yL) return 'SkinBlue';
  if (y < yL + STRIPE_W) return 'SkinSilver';
  return 'SkinWhite';
}

function buildFuselage(mesh) {
  const NU = 56;
  const grid = [];
  for (const st of FUSE_SAMPLES) {
    const z = st[0];
    const row = [];
    for (let u = 0; u < NU; u++) row.push(fuseSurfacePoint(z, (Math.PI * 2 * u) / NU));
    grid.push(row);
  }
  mesh.loft(grid, liveryMat, { closedU: true, autoOrient: true });
  // Nose tip cap (dark radome point) and APU exhaust tail cone cap
  mesh.discZ([0, 0.001, -6.80], 0.014, 0.024, 'Radome', 16, -1);
  mesh.discZ([0, 0.55, 6.34], 0.032, 0.17, 'DarkMetal', 20, +1);
}

// Thin painted panel seam that follows the whole fuselage section at station z0.
function fuseRingSeam(mesh, z0, halfZ, mat = 'SeamGrey', off = 0.005, nu = 72) {
  const rows = [];
  for (const dz of [-halfZ, halfZ]) {
    const row = [];
    for (let u = 0; u < nu; u++) {
      const a = (Math.PI * 2 * u) / nu;
      const p = fuseSurfacePoint(z0 + dz, a);
      const n = fuseSurfNormal(z0, a);
      row.push([p[0] + n[0] * off, p[1] + n[1] * off, p[2] + n[2] * off]);
    }
    rows.push(row);
  }
  mesh.loft(rows, mat, { closedU: true, autoOrient: true });
}

// ---------------------------------------------------------------------------
// Cockpit roof hump with framed glazing panes
// ---------------------------------------------------------------------------
// [z, base half width B, height H]; the base rides on the fuselage skin and the crown
// smoothly tapers into the nose and the cabin roof.
const HUMP_KEYS = [
  [-5.40, 0.040, 0.006],
  [-4.85, 0.270, 0.072],
  [-4.45, 0.430, 0.138],
  [-4.18, 0.525, 0.198],
  [-4.05, 0.565, 0.240],
  [-3.92, 0.588, 0.307],
  [-3.80, 0.598, 0.370],
  [-3.66, 0.606, 0.442],
  [-3.50, 0.612, 0.484],
  [-3.25, 0.618, 0.494],
  [-2.40, 0.626, 0.488],
  [-1.90, 0.624, 0.467],
  [-1.45, 0.606, 0.410],
  [-1.00, 0.552, 0.286],
  [-0.70, 0.460, 0.150],
  [-0.45, 0.300, 0.070],
  [-0.28, 0.080, 0.029],
];
const HUMP_SAMPLES = catmull(HUMP_KEYS, 3);
const HUMP_Q = 0.78;

function humpAt(z) {
  const S = HUMP_SAMPLES;
  if (z <= S[0][0]) return S[0];
  if (z >= S[S.length - 1][0]) return S[S.length - 1];
  for (let i = 0; i < S.length - 1; i++) {
    if (z >= S[i][0] && z <= S[i + 1][0]) {
      const t = (z - S[i][0]) / (S[i + 1][0] - S[i][0]);
      return [z, lerp(S[i][1], S[i + 1][1], t), lerp(S[i][2], S[i + 1][2], t)];
    }
  }
  return S[S.length - 1];
}
function humpBaseY(z, B) {
  return skinYAt(z, B) - 0.022;
}
// Point on the hump at station z, t = 0..1 across the arc (0 = starboard base, 1 = port base)
function humpPoint(z, t, off = 0) {
  const h = humpAt(z);
  const B = Math.max(0.001, h[1]), H = Math.max(0.001, h[2]);
  const yb = humpBaseY(z, B);
  const th = Math.PI * clamp(t, 0, 1);
  const c = Math.cos(th), s = Math.sin(th);
  let x = B * Math.sign(c) * Math.pow(Math.abs(c), HUMP_Q);
  let y = yb + H * Math.pow(Math.max(0, s), HUMP_Q);
  if (off !== 0) { const n = humpNormal(z, t); x += off * n[0]; y += off * n[1]; }
  return [x, y, z];
}
function humpNormal(z, t) {
  const e = 0.004, ez = 0.006;
  const p = humpPoint(z, t);
  const pa = sub(humpPoint(z, Math.min(1, t + e)), humpPoint(z, Math.max(0, t - e)));
  const pz = sub(humpPoint(z + ez, t), humpPoint(z - ez, t));
  let n = norm(cross(pa, pz));
  const yb = humpBaseY(z, Math.max(0.001, humpAt(z)[1]));
  if (n[0] * p[0] + n[1] * (p[1] - yb) < 0) n = mul(n, -1);
  return n;
}

// Rounded rectangle loop in (a, b) parameter space with separate corner radii ra, rb.
// The straight edges are sampled too so the loop follows curved surfaces closely.
function rrect(a0, a1, b0, b1, ra, rb, n = 5, edgeSteps = 6) {
  const corners = [
    [a1 - ra, b1 - rb, 0], [a0 + ra, b1 - rb, 90],
    [a0 + ra, b0 + rb, 180], [a1 - ra, b0 + rb, 270],
  ];
  const arcs = corners.map(([ca, cb, aDeg]) => {
    const pts = [];
    for (let i = 0; i <= n; i++) {
      const a = rad(aDeg + 90 * i / n);
      pts.push([ca + ra * Math.cos(a), cb + rb * Math.sin(a)]);
    }
    return pts;
  });
  const pts = [];
  for (let k = 0; k < 4; k++) {
    const arc = arcs[k], next = arcs[(k + 1) % 4][0];
    for (const q of arc) pts.push(q);
    const e = arc[arc.length - 1];
    for (let s = 1; s < edgeSteps; s++) {
      const t = s / edgeSteps;
      pts.push([lerp(e[0], next[0], t), lerp(e[1], next[1], t)]);
    }
  }
  return pts;
}

// Curved convex glass filling the inner boundary loop (param-space polar grid so the
// glass follows the curved skin without the hull poking through).
function paneGlass(mesh, ca, cb, boundary, P, N, mat, offEdge, offC, rings = 3) {
  const n = boundary.length;
  const ringPts = [];
  for (let k = 1; k <= rings; k++) {
    const f = k / rings;
    const off = lerp(offC, offEdge, f);
    const row = [];
    for (let i = 0; i < n; i++) {
      const a = ca + (boundary[i][0] - ca) * f, b = cb + (boundary[i][1] - cb) * f;
      row.push({ p: P(a, b, off), n: N(a, b) });
    }
    ringPts.push(row);
  }
  const cN = N(ca, cb), cP = P(ca, cb, offC);
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    mesh.triN(cP, ringPts[0][i].p, ringPts[0][j].p, mat, cN, ringPts[0][i].n, ringPts[0][j].n);
  }
  for (let k = 0; k < rings - 1; k++) {
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const A = ringPts[k][i], B = ringPts[k][j], C = ringPts[k + 1][j], D = ringPts[k + 1][i];
      mesh.quadN(A.p, B.p, C.p, D.p, A.n, B.n, C.n, D.n, mat);
    }
  }
}

// Glazing pane on the hump: dark glossy glass, rubber gasket ring and raised black frame.
// Coordinates are (z, t) extents; rz/rt are the rounded corner radii in those units.
function humpPane(mesh, z0, z1, t0, t1, rz, rt) {
  const gap = 0.028;
  const gt = gap / 2.2;
  const inner = rrect(z0, z1, t0, t1, rz, rt, 5);
  const outer = rrect(z0 - gap, z1 + gap, t0 - gt, t1 + gt, rz + gap, rt + gt, 5);
  const n = inner.length;
  const Pin = [], Nin = [], Pout = [], Nout = [];
  for (let i = 0; i < n; i++) {
    const ni = humpNormal(inner[i][0], inner[i][1]); Nin.push(ni); Pin.push(humpPoint(inner[i][0], inner[i][1], 0.010));
    const no = humpNormal(outer[i][0], outer[i][1]); Nout.push(no); Pout.push(humpPoint(outer[i][0], outer[i][1], 0.003));
  }
  // black rubber gasket ring between the glass edge and the surrounding skin
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    mesh.quadN(Pin[i], Pout[i], Pout[j], Pin[j], Nin[i], Nout[i], Nout[j], Nin[j], 'CockpitFrame');
  }
  // convex glass pane following the hump surface
  paneGlass(mesh, (z0 + z1) / 2, (t0 + t1) / 2, inner, (z, t, off) => humpPoint(z, t, off), (z, t) => humpNormal(z, t), 'CanopyGlass', 0.010, 0.022, 3);
  // slim raised outer rubber bead (also hides the glazing in the cockpit view)
  const PF = outer.map(([z, t]) => humpPoint(z, t, 0.012));
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const nm = humpNormal((outer[i][0] + outer[j][0]) * 0.5, (outer[i][1] + outer[j][1]) * 0.5);
    mesh.beam(PF[i], PF[j], 0.009, 0.006, 'CockpitFrame', nm);
  }
}

function buildCockpitGlazing(mesh) {
  // Roof hump skin (white structure between the panes)
  const NU = 41;
  const grid = [];
  for (const st of HUMP_SAMPLES) {
    const z = st[0];
    const row = [];
    for (let u = 0; u < NU; u++) row.push(humpPoint(z, u / (NU - 1)));
    grid.push(row);
  }
  mesh.loft(grid, 'SkinWhite', { closedU: false, autoOrient: true });

  // Two windshield panes with a slim centre post, and two side windows per side
  humpPane(mesh, -3.99, -3.43, 0.272, 0.491, 0.045, 0.030);  // windshield starboard
  humpPane(mesh, -3.99, -3.43, 0.509, 0.728, 0.045, 0.030);  // windshield port
  humpPane(mesh, -3.88, -3.18, 0.040, 0.240, 0.050, 0.016);  // starboard forward side window
  humpPane(mesh, -3.06, -2.30, 0.040, 0.240, 0.050, 0.016);  // starboard sliding window
  humpPane(mesh, -3.88, -3.18, 0.760, 0.960, 0.050, 0.016);  // port forward side window
  humpPane(mesh, -3.06, -2.30, 0.760, 0.960, 0.050, 0.016);  // port sliding window

  // Wipers parked at the base of the windshield, with pivot bosses
  for (const t of [0.378, 0.622]) {
    const a = humpPoint(-3.94, t, 0.028);
    const b = humpPoint(-3.64, t + 0.030, 0.026);
    mesh.beam(a, b, 0.006, 0.005, 'CockpitFrame', humpNormal(-3.75, t));
    mesh.box([a[0], a[1], a[2]], [0.014, 0.010, 0.014], 'CockpitFrame');
  }
}

// ---------------------------------------------------------------------------
// Cabin windows, doors, seams, antennas, probes and small external details
// ---------------------------------------------------------------------------
// Rounded side pane on the fuselage flank: rubber seal ring and dark convex glass.
function sidePane(mesh, side, z0, z1, y0, y1, r) {
  const gap = 0.020;
  const inner = rrect(z0, z1, y0, y1, r, r, 5);
  const outer = rrect(z0 - gap, z1 + gap, y0 - gap, y1 + gap, r + gap * 0.8, r + gap * 0.8, 5);
  const n = inner.length;
  const Pin = [], Nin = [], Pout = [], Nout = [];
  for (let i = 0; i < n; i++) {
    const ni = [0, 0, 0]; Pin.push(fuseSidePt(inner[i][0], inner[i][1], side, 0.009, ni)); Nin.push(ni);
    const no = [0, 0, 0]; Pout.push(fuseSidePt(outer[i][0], outer[i][1], side, 0.004, no)); Nout.push(no);
  }
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    mesh.quadN(Pin[i], Pout[i], Pout[j], Pin[j], Nin[i], Nout[i], Nout[j], Nin[j], 'WindowSeal');
  }
  // convex glass pane following the fuselage flank
  const zc = (z0 + z1) / 2, yc = (y0 + y1) / 2;
  paneGlass(mesh, zc, yc, inner, (z, y, off) => fuseSidePt(z, y, side, off), (z, y) => {
    const n = fuseSideNormal(z, y);
    return [n[0] * side, n[1], n[2]];
  }, 'WindowGlass', 0.010, 0.022, 3);
}

// Raised rounded seam on the flank (door / hatch outline)
function sideSeam(mesh, side, z0, z1, y0, y1, r, mat = 'SeamGrey', hw = 0.011, hh = 0.0045) {
  const loop = rrect(z0, z1, y0, y1, r, r, 5);
  const pts = [];
  for (let i = 0; i < loop.length; i++) {
    const a = loop[i], b = loop[(i + 1) % loop.length];
    const L = Math.hypot(b[0] - a[0], b[1] - a[1]);
    const steps = Math.max(1, Math.ceil(L / 0.07));
    for (let s = 0; s < steps; s++) {
      const t = s / steps;
      pts.push([lerp(a[0], b[0], t), lerp(a[1], b[1], t)]);
    }
  }
  let prev = null, prevN = null;
  for (const [z, y] of pts.concat([pts[0]])) {
    const n = [0, 0, 0];
    const p = fuseSidePt(z, y, side, 0.008, n);
    if (prev) mesh.beam(prev, p, hw, hh, mat, norm(add(prevN, n)));
    prev = p; prevN = n;
  }
}

function buildWindowsAndDoors(mesh) {
  // Five rounded cabin windows per side; the forward one sits in the entry door
  const winZ = [0.10, 0.86, 1.32, 1.78, 2.24];
  for (const side of [-1, 1]) {
    for (const zc of winZ) sidePane(mesh, side, zc - 0.150, zc + 0.150, 0.212, 0.462, 0.050);
  }

  // Entry door (port) and emergency exit hatch (starboard) opposite each other
  sideSeam(mesh, -1, -0.34, 0.50, -0.30, 0.60, 0.10);
  sideSeam(mesh, 1, -0.34, 0.50, -0.30, 0.60, 0.10);
  // Door handle recess and hinge barrels (port)
  {
    const n = [0, 0, 0];
    const p = fuseSidePt(0.44, 0.00, -1, 0.014, n);
    mesh.beam(fuseSidePt(0.38, 0.00, -1, 0.014), p, 0.014, 0.007, 'WindowSeal', n);
    mesh.box(fuseSidePt(0.47, 0.36, -1, 0.012), [0.010, 0.035, 0.014], 'WindowSeal');
    mesh.box(fuseSidePt(0.47, 0.46, -1, 0.012), [0.010, 0.012, 0.014], 'WindowSeal');
    // Silver hinge strip along the forward door edge
    mesh.beam(fuseSidePt(-0.325, -0.24, -1, 0.012), fuseSidePt(-0.325, 0.54, -1, 0.012), 0.008, 0.005, 'SkinSilver', [sideN(0, 0.1, -1)]);
  }
  // Emergency exit handle plate (starboard)
  mesh.box(fuseSidePt(0.40, 0.02, 1, 0.012), [0.010, 0.026, 0.018], 'WindowSeal');

  // Baggage door (port aft, below the window line) with handle recess
  sideSeam(mesh, -1, 1.72, 2.55, -0.48, 0.02, 0.06);
  {
    const n = [0, 0, 0];
    const p = fuseSidePt(2.44, -0.23, -1, 0.014, n);
    mesh.beam(fuseSidePt(2.34, -0.23, -1, 0.014), p, 0.014, 0.007, 'WindowSeal', n);
  }
  // Aft service panel (starboard aft)
  sideSeam(mesh, 1, 1.78, 2.42, -0.46, -0.16, 0.05, 'SeamGrey', 0.009, 0.004);

  // Panel seams: radome joint and tail-cone joint
  fuseRingSeam(mesh, -5.985, 0.006);
  fuseRingSeam(mesh, 5.18, 0.006);

  // Blade antennas on the crown and belly (swept, thin)
  const topAt = (z) => fusectionAt(z).yt;
  const botAt = (z) => fusectionAt(z).yb;
  mesh.beam([0, topAt(0.32) - 0.012, 0.32], [0, topAt(0.32) + 0.095, 0.375], 0.011, 0.055, 'SkinGrey', [0, 0, 1]);
  mesh.beam([0, topAt(1.22) - 0.012, 1.22], [0, topAt(1.22) + 0.080, 1.27], 0.010, 0.048, 'SkinGrey', [0, 0, 1]);
  mesh.beam([0, botAt(1.55) + 0.012, 1.55], [0, botAt(1.55) - 0.085, 1.60], 0.010, 0.048, 'SkinGrey', [0, 0, 1]);
  mesh.beam([0, botAt(3.10) + 0.012, 3.10], [0, botAt(3.10) - 0.070, 3.15], 0.009, 0.040, 'SkinGrey', [0, 0, 1]);

  // Pitot probes on both sides of the nose
  for (const side of [-1, 1]) {
    for (const [y, dz] of [[0.06, 0.0], [0.23, 0.05]]) {
      const x = fuseSideX(-5.55 + dz, y);
      const a = fuseSidePt(-5.55 + dz, y, side, 0.004);
      const b = [side * (x + 0.030), y - 0.012, -5.55 + dz - 0.19];
      mesh.beam(a, b, 0.008, 0.008, 'SkinSilver', [0, 1, 0]);
      mesh.box(a, [0.012, 0.016, 0.040], 'DarkMetal');
    }
  }
  // Static ports (two small dark discs) near the nose
  for (const side of [-1, 1]) {
    for (const y of [0.10, 0.17]) {
      const p = fuseSidePt(-5.30, y, side, 0.006);
      const n = [side, 0, 0];
      const ring = [];
      for (let i = 0; i < 10; i++) {
        const a = Math.PI * 2 * i / 10;
        ring.push(fuseSidePt(-5.30 + Math.cos(a) * 0.016, y + Math.sin(a) * 0.016, side, 0.006));
      }
      for (let i = 0; i < 10; i++) mesh.triN(p, ring[i], ring[(i + 1) % 10], 'DarkMetal', n, n, n);
    }
  }

  // Red anti-collision beacon lenses on the crown and belly
  mesh.box([0, topAt(0.10) + 0.004, 0.10], [0.026, 0.007, 0.044], 'SeamGrey');
  mesh.box([0, topAt(0.10) + 0.020, 0.10], [0.020, 0.014, 0.034], 'NavLightRed');
  mesh.box([0, botAt(0.30) - 0.004, 0.30], [0.024, 0.007, 0.040], 'SeamGrey');
  mesh.box([0, botAt(0.30) - 0.018, 0.30], [0.018, 0.012, 0.030], 'NavLightRed');

  // Taxi light lens under the nose (procedural beam attaches at 0,-0.66,-4.24)
  mesh.box([0.0, -0.545, -4.30], [0.060, 0.016, 0.070], 'DarkMetal');
  mesh.box([0.0, -0.560, -4.30], [0.045, 0.012, 0.055], 'LensWhite');

  // Landing light lenses under the wing roots (procedural beams attach at +-1.90,-0.06,-1.14)
  for (const side of [-1, 1]) {
    mesh.box([side * 1.90, -0.158, -1.14], [0.105, 0.020, 0.075], 'DarkMetal');
    mesh.box([side * 1.90, -0.176, -1.14], [0.080, 0.012, 0.055], 'LensWhite');
  }
}
// Outward flank normal helper for beam hints
function sideN(z, y, side) { void z; void y; return [side, 0, 0]; }

// ---------------------------------------------------------------------------
// Livery art: bold rounded stroke font for titles and registration
// ---------------------------------------------------------------------------
// Glyphs on a 4-unit tall box: [x, y] with y=0 baseline, y=4 cap height; w = advance width.
const FONT = {
  ' ': { w: 1.8, strokes: [] },
  'T': { w: 3.6, strokes: [[[0.1, 4], [3.5, 4]], [[1.8, 4], [1.8, 0]]] },
  'W': { w: 5.0, strokes: [[[0.2, 4], [1.35, 0]], [[1.35, 0], [2.5, 2.9]], [[2.5, 2.9], [3.65, 0]], [[3.65, 0], [4.8, 4]]] },
  'I': { w: 0.9, strokes: [[[0.45, 0], [0.45, 4]]] },
  'N': { w: 3.8, strokes: [[[0.4, 0], [0.4, 4]], [[0.4, 4], [3.4, 0]], [[3.4, 0], [3.4, 4]]] },
  'J': { w: 3.2, strokes: [[[2.9, 4], [2.9, 1.25], [2.65, 0.55], [2.1, 0.1], [1.45, 0], [0.8, 0.18], [0.38, 0.65], [0.28, 1.25]]] },
  'E': { w: 3.4, strokes: [[[3.2, 4], [0.45, 4], [0.45, 0], [3.2, 0]], [[0.45, 2.05], [2.75, 2.05]]] },
  '3': { w: 3.4, strokes: [[[0.35, 3.45], [0.85, 4], [2.1, 4], [2.85, 3.45], [2.85, 2.62], [2.1, 2.1], [1.3, 2.1]], [[2.1, 2.1], [2.95, 1.6], [2.95, 0.75], [2.2, 0], [0.85, 0], [0.3, 0.55]]] },
  '5': { w: 3.4, strokes: [[[3.0, 4], [0.8, 4], [0.62, 2.32], [1.75, 2.55], [2.6, 2.3], [3.0, 1.6], [2.95, 0.8], [2.3, 0.12], [1.05, 0], [0.35, 0.5]]] },
  '0': { w: 3.6, strokes: [[[1.8, 4], [0.78, 3.6], [0.3, 2.6], [0.3, 1.4], [0.78, 0.4], [1.8, 0], [2.82, 0.4], [3.3, 1.4], [3.3, 2.6], [2.82, 3.6], [1.8, 4]]] },
};

function wordAdvance(text, s, tracking) {
  let adv = 0;
  for (const ch of text) adv += ((FONT[ch] || FONT[' ']).w + tracking) * s;
  return adv - tracking * s;
}

// Paints text on the fuselage flank. Points are laid out in (z, y); the ribbon follows the
// curved skin through mapPt(z, y, off, nOut).
function drawWord(mesh, text, side, zCenter, baseY, H, mat, mapPt, opts = {}) {
  const tracking = opts.tracking === undefined ? 0.85 : opts.tracking;
  const hwK = opts.hw === undefined ? 0.10 : opts.hw;
  const off = opts.off === undefined ? 0.012 : opts.off;
  const s = H / 4, hw = hwK * H;
  const total = wordAdvance(text, s, tracking);
  const zDir = side > 0 ? -1 : 1; // reading direction along z on this side
  const z0 = zCenter - zDir * total / 2;

  const ribbon = (za, ya, zb, yb) => {
    const dz = zb - za, dy = yb - ya;
    const L = Math.hypot(dz, dy);
    if (L < 1e-6) return;
    const pz = -dy / L * hw, py = dz / L * hw;
    const steps = Math.max(1, Math.ceil(L / 0.055));
    for (let j = 0; j < steps; j++) {
      const t0 = j / steps, t1 = (j + 1) / steps;
      const a0z = za + dz * t0, a0y = ya + dy * t0, a1z = za + dz * t1, a1y = ya + dy * t1;
      const n0 = [0, 0, 0], n1 = [0, 0, 0], n2 = [0, 0, 0], n3 = [0, 0, 0];
      const p0 = mapPt(a0z + pz, a0y + py, off, n0);
      const p1 = mapPt(a1z + pz, a1y + py, off, n1);
      const p2 = mapPt(a1z - pz, a1y - py, off, n2);
      const p3 = mapPt(a0z - pz, a0y - py, off, n3);
      mesh.quadN(p0, p1, p2, p3, n0, n1, n2, n3, mat);
    }
  };
  const joint = (z, y) => {
    const n = [0, 0, 0];
    const C = mapPt(z, y, off, n);
    const ring = [];
    for (let i = 0; i < 10; i++) {
      const a = Math.PI * 2 * i / 10;
      ring.push(mapPt(z + Math.cos(a) * hw, y + Math.sin(a) * hw, off));
    }
    for (let i = 0; i < 10; i++) mesh.triN(C, ring[i], ring[(i + 1) % 10], mat, n, n, n);
  };
  let cursor = 0;
  for (const ch of text) {
    const g = FONT[ch] || FONT[' '];
    for (const line of g.strokes) {
      for (let i = 0; i + 1 < line.length; i++) {
        const p0 = line[i], p1 = line[i + 1];
        const za = z0 + zDir * (cursor + p0[0] * s), ya = baseY + p0[1] * s;
        const zb = z0 + zDir * (cursor + p1[0] * s), yb = baseY + p1[1] * s;
        ribbon(za, ya, zb, yb);
        joint(za, ya);
        joint(zb, yb);
      }
    }
    cursor += (g.w + tracking) * s;
  }
}

const fuseMap = (z, y, off, nOut) => fuseSidePt(z, y, 1, off, nOut);

function buildLiveryArt(mesh) {
  for (const side of [-1, 1]) {
    // Main titles under the cockpit glazing on the white flank
    drawWord(mesh, 'TWINJET', side, -2.72, 0.030, 0.235, 'SkinBlue', (z, y, off, nOut) => fuseSidePt(z, y, side, off, nOut), { tracking: 1.05, hw: 0.112, off: 0.014 });
  }
}

// ---------------------------------------------------------------------------
// Wing and blended winglets
// ---------------------------------------------------------------------------
// Sections: [x, zLE, zTE, yc, halfThick]
const WING_SECTIONS = [
  [0.55, -1.58, 2.02, -0.149, 0.235],
  [1.15, -1.43, 2.01, -0.112, 0.205],
  [1.75, -1.27, 1.885, -0.076, 0.185],
  [2.30, -1.05, 1.875, -0.042, 0.168],
  [2.825, -0.87, 1.870, -0.010, 0.155],
  [3.40, -0.63, 1.870, 0.025, 0.142],
  [3.90, -0.43, 1.875, 0.056, 0.130],
  [4.15, -0.34, 2.030, 0.071, 0.124],
  [4.60, -0.16, 2.035, 0.097, 0.115],
  [5.075, 0.03, 2.045, 0.128, 0.105],
  [5.60, 0.23, 2.060, 0.158, 0.094],
  [6.10, 0.44, 2.090, 0.190, 0.082],
  [6.34, 0.54, 2.130, 0.204, 0.074],
  [6.52, 0.64, 2.230, 0.215, 0.066],
];

function airfoilT(u, ht) {
  u = clamp(u, 0, 1);
  return 5 * ht * (0.2969 * Math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u);
}

// Wing section ring in the X-Z... (Y-Z plane at station x): upper LE->TE then lower TE->LE
function wingRing(x, zLE, zTE, yc, ht, NU) {
  const chord = zTE - zLE;
  const ring = [];
  for (let i = 0; i < NU / 2; i++) {
    const u = 0.5 * (1 - Math.cos(Math.PI * i / (NU / 2 - 1)));
    const camber = chord * 0.018 * Math.sin(Math.PI * Math.pow(u, 0.85));
    ring.push([x, yc + camber + airfoilT(u, ht), zLE + chord * u]);
  }
  for (let i = NU / 2 - 2; i >= 1; i--) {
    const u = 0.5 * (1 - Math.cos(Math.PI * i / (NU / 2 - 1)));
    const camber = chord * 0.018 * Math.sin(Math.PI * Math.pow(u, 0.85));
    ring.push([x, yc + camber - airfoilT(u, ht), zLE + chord * u]);
  }
  return ring;
}

function buildWing(mesh) {
  const NU = 32;
  const WING_ROWS = catmull(WING_SECTIONS, 2);
  for (const side of [-1, 1]) {
    const grid = WING_ROWS.map(([x, zLE, zTE, yc, ht]) =>
      wingRing(x, zLE, zTE, yc, ht, NU).map((p) => [p[0] * side, p[1], p[2]]));
    mesh.loft(grid, (center, u) => (u < NU / 2 - 1 ? 'SkinWhite' : 'SkinGrey'), { closedU: true, autoOrient: true });
  }

  // Blended winglets: smooth swept fin rising from the wing tip with a polished leading edge
  // and a white tip band.
  const wlKeys = [
    // [y, xc, zLE, chord, halfThick]
    [0.190, 6.500, 0.650, 1.570, 0.062],
    [0.320, 6.600, 0.870, 1.350, 0.056],
    [0.470, 6.700, 1.090, 1.130, 0.050],
    [0.630, 6.780, 1.290, 0.930, 0.044],
    [0.790, 6.840, 1.460, 0.750, 0.038],
    [0.930, 6.880, 1.590, 0.590, 0.032],
    [1.040, 6.900, 1.680, 0.470, 0.026],
    [1.100, 6.910, 1.745, 0.380, 0.020],
  ];
  const WN = 18;
  for (const side of [-1, 1]) {
    const grid = wlKeys.map(([y, xc, zLE, chord, ht]) => {
      const ring = [];
      for (let i = 0; i < WN / 2; i++) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (WN / 2 - 1)));
        ring.push([side * (xc + airfoilT(u, ht)), y, zLE + chord * u]);
      }
      for (let i = WN / 2 - 2; i >= 1; i--) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (WN / 2 - 1)));
        ring.push([side * (xc - airfoilT(u, ht)), y, zLE + chord * u]);
      }
      return ring;
    });
    mesh.loft(grid, (center, u, v) => {
      if (v >= wlKeys.length - 2) return 'SkinWhite';
      if (u <= 1 || u >= WN - 2) return 'SkinSilver';
      return 'SkinBlue';
    }, { closedU: true, autoOrient: true });
    // Winglet tip cap (slightly rounded)
    const top = wlKeys[wlKeys.length - 1];
    const capC = [side * top[1], top[0] + 0.004, top[2] + top[3] * 0.5];
    const cap = [];
    for (let i = 0; i < 16; i++) {
      const a = Math.PI * 2 * i / 16;
      cap.push([side * (top[1] + Math.cos(a) * 0.026), top[0] + 0.004, top[2] + top[3] * 0.5 + Math.sin(a) * top[3] * 0.54]);
    }
    for (let i = 0; i < 16; i++) mesh.flatTri(capC, cap[i], cap[(i + 1) % 16], 'SkinWhite');

    // Navigation / strobe lens fixtures built into the winglet tip
    mesh.box([side * 6.900, 1.062, 1.870], [0.012, 0.020, 0.045], side < 0 ? 'NavLightRed' : 'NavLightGreen');
    mesh.box([side * 6.900, 1.056, 2.035], [0.012, 0.016, 0.030], 'LensWhite');

    // Static discharge wicks on the outboard wing trailing edge
    for (const x of [4.35, 5.10, 5.80]) {
      mesh.beam([side * x, 0.185, 2.075], [side * x, 0.175, 2.185], 0.004, 0.006, 'DarkMetal', [0, 1, 0]);
    }
  }
}

// ---------------------------------------------------------------------------
// Vertical fin with speed bands and registration, bullet fairing, T-tail stabiliser
// ---------------------------------------------------------------------------
const RUD_HINGE_Z0 = 5.75;
const RUD_HINGE_TAN = Math.tan(rad(16.0));
const finHingeZ = (y) => RUD_HINGE_Z0 + RUD_HINGE_TAN * (y - 1.12);

// [y, zLE, zTE, halfThick]; trailing edge follows the rudder hinge line above y = 1.12
const FIN_KEYS = [
  [0.70, 2.30, 5.36, 0.152],
  [0.95, 2.70, 5.66, 0.146],
  [1.12, 2.95, 5.750, 0.140],
  [1.45, 3.40, 5.845, 0.125],
  [1.80, 3.88, 5.945, 0.108],
  [2.15, 4.36, 6.045, 0.090],
  [2.42, 4.82, 6.123, 0.074],
  [2.62, 5.16, 6.180, 0.060],
  [2.72, 5.33, 6.209, 0.050],
];
function finAt(y) {
  const K = FIN_KEYS;
  if (y <= K[0][0]) return { zLE: K[0][1], zTE: K[0][2], ht: K[0][3] };
  if (y >= K[K.length - 1][0]) { const L = K[K.length - 1]; return { zLE: L[1], zTE: L[2], ht: L[3] }; }
  for (let i = 0; i < K.length - 1; i++) {
    if (y >= K[i][0] && y <= K[i + 1][0]) {
      const t = (y - K[i][0]) / (K[i + 1][0] - K[i][0]);
      const s = t * t * (3 - 2 * t) * 0.4 + t * 0.6;
      return { zLE: lerp(K[i][1], K[i + 1][1], s), zTE: lerp(K[i][2], K[i + 1][2], s), ht: lerp(K[i][3], K[i + 1][3], t) };
    }
  }
  const L = K[K.length - 1];
  return { zLE: L[1], zTE: L[2], ht: L[3] };
}
function finHalfThick(y, z) {
  const k = finAt(y);
  const u = clamp((z - k.zLE) / Math.max(0.3, k.zTE - k.zLE), 0, 1);
  return airfoilT(u, k.ht) + 0.010 * smoothstep(0.88, 1.0, u);
}
function finPoint(y, z, side, off, nOut) {
  if (nOut) {
    const e = 0.004;
    const dfdy = (finHalfThick(y + e, z) - finHalfThick(y - e, z)) / (2 * e);
    const dfdz = (finHalfThick(y, z + e) - finHalfThick(y, z - e)) / (2 * e);
    const n = norm([side, -dfdy, -dfdz]);
    nOut[0] = n[0]; nOut[1] = n[1]; nOut[2] = n[2];
  }
  return [side * (finHalfThick(y, z) + off), y, z];
}
function finIn (z, y) {
  if (y < 1.02 || y > 2.70) return false;
  const k = finAt(y);
  return z > k.zLE + 0.07 && z < finHingeZ(y) - 0.035;
}

// Painted ribbon along the fin flank (used for the speed bands)
function finBand(mesh, side, offHinge, halfW, y0, y1, mat, off = 0.009) {
  const dy = norm([RUD_HINGE_TAN, 1]);       // along the hinge line in (z, y)
  const pzp = -dy[1], pyp = dy[0];            // perpendicular
  const steps = Math.ceil((y1 - y0) / 0.07);
  let prev = null;
  for (let s = 0; s <= steps; s++) {
    const y = lerp(y0, y1, s / steps);
    const zc = finHingeZ(y) - offHinge;
    const a = [zc + pzp * halfW, y + pyp * halfW];
    const b = [zc - pzp * halfW, y - pyp * halfW];
    const ok = finIn(a[0], a[1]) && finIn(b[0], b[1]);
    const cur = ok ? { a, b } : null;
    if (prev && cur) {
      const n0 = [0, 0, 0], n1 = [0, 0, 0], n2 = [0, 0, 0], n3 = [0, 0, 0];
      const p0 = finPoint(prev.a[1], prev.a[0], side, off, n0);
      const p1 = finPoint(cur.a[1], cur.a[0], side, off, n1);
      const p2 = finPoint(cur.b[1], cur.b[0], side, off, n2);
      const p3 = finPoint(prev.b[1], prev.b[0], side, off, n3);
      mesh.quadN(p0, p1, p2, p3, n0, n1, n2, n3, mat);
    }
    prev = cur;
  }
}

function buildTail(mesh) {
  const N = 26;
  const finRows = catmull(FIN_KEYS, 2).filter((k) => k[0] >= 0.695);
  const finGrid = finRows.map(([y, zLE, zTE, ht]) => {
    const chord = zTE - zLE;
    const ring = [];
    for (let i = 0; i < N / 2; i++) {
      const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
      const z = zLE + chord * u;
      ring.push([finHalfThick(y, z), y, z]);
    }
    for (let i = N / 2 - 2; i >= 1; i--) {
      const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
      const z = zLE + chord * u;
      ring.push([-finHalfThick(y, z), y, z]);
    }
    return ring;
  });
  mesh.loft(finGrid, (center) => {
    const k = finAt(center[1]);
    const u = (center[2] - k.zLE) / Math.max(0.3, k.zTE - k.zLE);
    return u < 0.055 ? 'SkinSilver' : 'SkinBlue';
  }, { closedU: true, autoOrient: true });

  // Fin top cap
  mesh.box([0, 2.722, 5.765], [0.050, 0.010, 0.420], 'SkinBlue');
  // Tail navigation / strobe light mounting base at the fin trailing edge
  mesh.box([0, 2.712, 6.36], [0.024, 0.014, 0.060], 'DarkMetal');

  // Livery art on both fin faces: two white speed bands parallel to the rudder hinge,
  // plus the registration N350TJ on the mid fin
  for (const side of [-1, 1]) {
    finBand(mesh, side, 0.360, 0.072, 1.06, 2.64, 'SkinWhite');
    finBand(mesh, side, 0.520, 0.026, 1.06, 2.64, 'SkinWhite');
    drawWord(mesh, 'N350TJ', side, 4.86, 1.845, 0.112, 'SkinWhite', (z, y, off, nOut) => finPoint(y, z, side, off, nOut), { tracking: 0.95, hw: 0.105, off: 0.010 });
  }

  // T-tail bullet fairing at the fin / stabiliser junction
  const bullet = [
    // [z, halfW, yc, halfH]
    [5.86, 0.070, 2.705, 0.050],
    [6.12, 0.088, 2.712, 0.060],
    [6.34, 0.070, 2.716, 0.048],
    [6.52, 0.036, 2.716, 0.026],
    [6.60, 0.008, 2.716, 0.008],
  ];
  const bulletRows = catmull(bullet, 3);
  const bulletGrid = bulletRows.map(([z, hw, yc, hh]) => {
    const row = [];
    const M = 16;
    for (let u = 0; u < M; u++) {
      const a = Math.PI * 2 * u / M;
      const ca = Math.cos(a), sa = Math.sin(a);
      row.push([hw * Math.sign(ca) * Math.pow(Math.abs(ca), 0.8), yc + hh * Math.sign(sa) * Math.pow(Math.abs(sa), 0.8), z]);
    }
    return row;
  });
  mesh.loft(bulletGrid, 'SkinBlue', { closedU: true, autoOrient: true });
  mesh.discZ([0, 2.716, 6.60], 0.008, 0.008, 'SkinBlue', 10, +1);
  // White tail position light lens on the bullet fairing end
  mesh.box([0, 2.716, 6.625], [0.018, 0.020, 0.014], 'LensWhite');

  // Horizontal stabiliser (T-tail): sections mirrored in X, in Y-Z plane.
  // zTE follows the elevator hinge line closely so the elevators sit flush.
  const stabKeys = [
    // [|x|, zLE, zTE, halfThick]
    [0.00, 5.34, 6.42, 0.082],
    [0.35, 5.39, 6.44, 0.072],
    [0.75, 5.50, 6.45, 0.062],
    [1.29, 5.71, 6.45, 0.052],
    [1.80, 5.91, 6.45, 0.043],
    [2.24, 6.07, 6.445, 0.034],
    [2.48, 6.16, 6.42, 0.026],
  ];
  const SN = 24;
  const ordered = [];
  for (let i = stabKeys.length - 1; i >= 1; i--) ordered.push([-stabKeys[i][0], ...stabKeys[i].slice(1)]);
  for (let i = 0; i < stabKeys.length; i++) ordered.push([stabKeys[i][0], ...stabKeys[i].slice(1)]);
  const rows = catmull(ordered, 2);
  rows[0][0] = -2.48; rows[rows.length - 1][0] = 2.48;
  const stabGrid = rows.map(([x, zLE, zTE, ht]) => {
    const yc = 2.636 + Math.abs(x) * 0.024;
    const chord = zTE - zLE;
    const ring = [];
    for (let i = 0; i < SN / 2; i++) {
      const u = 0.5 * (1 - Math.cos(Math.PI * i / (SN / 2 - 1)));
      ring.push([x, yc + airfoilT(u, ht), zLE + chord * u]);
    }
    for (let i = SN / 2 - 2; i >= 1; i--) {
      const u = 0.5 * (1 - Math.cos(Math.PI * i / (SN / 2 - 1)));
      ring.push([x, yc - airfoilT(u, ht), zLE + chord * u]);
    }
    return ring;
  });
  mesh.loft(stabGrid, 'SkinWhite', { closedU: true, autoOrient: true });
  // Stabiliser tip caps (navy) and static wicks
  for (const side of [-1, 1]) {
    mesh.box([side * 2.487, 2.696, 6.285], [0.008, 0.030, 0.115], 'SkinBlue');
    for (const x of [1.15, 1.95]) {
      mesh.beam([side * x, 2.664 + x * 0.024, 6.445], [side * x, 2.640 + x * 0.024, 6.560], 0.004, 0.006, 'DarkMetal', [0, 1, 0]);
    }
  }
}

// ---------------------------------------------------------------------------
// Rear-fuselage turbofan nacelles, faired pylons, inlets, exhausts, fan backing
// ---------------------------------------------------------------------------
const ENGINE_X = 1.30;
const ENGINE_Y = 0.36;

function buildEngines(mesh) {
  for (const side of [-1, 1]) {
    const cx = side * ENGINE_X, cy = ENGINE_Y;
    // Outer cowl: polished inlet lip, navy inlet band, white fan cowl, silver thrust
    // reverser sleeve and dark hot exhaust.
    const outerProfile = [
      [1.865, 0.318, 'SkinSilver'],   // inlet lip front
      [1.815, 0.346, 'SkinSilver'],
      [1.850, 0.374, 'SkinSilver'],
      [1.905, 0.392, 'SkinBlue'],     // navy inlet band
      [1.912, 0.394, 'SkinBlue'],
      [1.918, 0.396, 'SkinWhite'],    // white fan cowl
      [2.25, 0.416, 'SkinWhite'],
      [2.70, 0.428, 'SkinWhite'],
      [3.10, 0.428, 'SkinWhite'],
      [3.106, 0.427, 'SkinSilver'],   // silver reverser sleeve
      [3.20, 0.425, 'SkinSilver'],
      [3.50, 0.416, 'SkinSilver'],
      [3.82, 0.398, 'SkinSilver'],
      [3.826, 0.396, 'DarkMetal'],    // exhaust barrel
      [3.90, 0.390, 'DarkMetal'],
      [4.15, 0.352, 'DarkMetal'],
      [4.42, 0.300, 'DarkMetal'],
      [4.66, 0.252, 'DarkMetal'],
      [4.82, 0.228, 'DarkMetal'],
    ];
    mesh.lathe(cx, cy, outerProfile, 32, { autoOrient: true });

    // Inlet inner duct (visible dark throat behind the inlet lip)
    const ductProfile = [
      [2.38, 0.276, 'Radome'],
      [2.12, 0.300, 'Radome'],
      [1.90, 0.322, 'Radome'],
      [1.82, 0.342, 'DarkMetal'],
    ];
    mesh.lathe(cx, cy, ductProfile, 32, { autoOrient: true, inward: true });

    // Fan face dark backing disc (behind the procedural rotating fan at z = 2.22)
    mesh.discZ([cx, cy, 2.335], 0.283, 0.283, 'Radome', 30, -1);

    // Exhaust glow disc + centre plug cone
    mesh.discZ([cx, cy, 4.70], 0.196, 0.196, 'ExhaustGlow', 26, +1);
    const plugProfile = [
      [4.66, 0.150, 'DarkMetal'],
      [4.84, 0.118, 'DarkMetal'],
      [5.02, 0.074, 'DarkMetal'],
      [5.16, 0.030, 'DarkMetal'],
      [5.22, 0.008, 'DarkMetal'],
    ];
    mesh.lathe(cx, cy, plugProfile, 22, { autoOrient: true });

    // Swept pylon fairing bridging the nacelle top to the fuselage shoulder. Each station is
    // a rounded quadrilateral whose inboard edge is buried in the fuselage flank / crown.
    const stations = [
      // [z, xOut, yIn, yOut]
      [2.28, 1.020, 0.600, 0.760],
      [2.70, 1.120, 0.580, 0.790],
      [3.20, 1.160, 0.560, 0.800],
      [3.80, 1.190, 0.540, 0.780],
      [4.25, 1.230, 0.500, 0.700],
      [4.60, 1.270, 0.470, 0.610],
    ];
    const P = 20;
    const pylonGrid = stations.map(([z, xOut, yIn, yOut]) => {
      const s = fuseSection(z);
      const xInA = Math.max(0.04, fuseSideX(z, clamp(yIn, s.yb + 0.02, s.yt - 0.03)) - 0.07);
      const xInB = Math.max(0.03, fuseSideX(z, clamp(yOut, s.yb + 0.02, s.yt - 0.02)) - 0.05);
      const P1 = [xInA, yIn], P2 = [xOut, yIn], P3 = [xOut - 0.035, yOut], P4 = [xInB, yOut];
      const row = [];
      for (let u = 0; u < P; u++) {
        const a = Math.PI * 2 * u / P;
        const ca = Math.cos(a), sa = Math.sin(a);
        const uu = Math.sign(ca) * Math.pow(Math.abs(ca), 0.62);
        const vv = Math.sign(sa) * Math.pow(Math.abs(sa), 0.62);
        const w1 = (1 - uu) * (1 - vv) * 0.25, w2 = (1 + uu) * (1 - vv) * 0.25;
        const w3 = (1 + uu) * (1 + vv) * 0.25, w4 = (1 - uu) * (1 + vv) * 0.25;
        const x = P1[0] * w1 + P2[0] * w2 + P3[0] * w3 + P4[0] * w4;
        const y = P1[1] * w1 + P2[1] * w2 + P3[1] * w3 + P4[1] * w4;
        row.push([side * x, y, z]);
      }
      return row;
    });
    mesh.loft(pylonGrid, 'SkinWhite', { closedU: true, autoOrient: true });
  }
}

// ---------------------------------------------------------------------------
// Materials
// ---------------------------------------------------------------------------
const MATERIALS = {
  SkinWhite:  { kd: [0.930, 0.940, 0.955], ks: [0.72, 0.74, 0.78], ns: 112 },
  SkinBlue:   { kd: [0.050, 0.130, 0.360], ks: [0.78, 0.82, 0.90], ns: 120 },
  SkinSilver: { kd: [0.800, 0.820, 0.860], ks: [0.92, 0.93, 0.96], ns: 140 },
  SkinGrey:   { kd: [0.780, 0.795, 0.825], ks: [0.42, 0.44, 0.48], ns: 84 },
  SeamGrey:   { kd: [0.470, 0.500, 0.545], ks: [0.30, 0.32, 0.35], ns: 56 },
  DarkMetal:  { kd: [0.200, 0.225, 0.260], ks: [0.80, 0.82, 0.86], ns: 122 },
  Radome:     { kd: [0.250, 0.265, 0.295], ks: [0.38, 0.40, 0.44], ns: 52 },
  CanopyGlass:{ kd: [0.012, 0.020, 0.036], ks: [0.075, 0.095, 0.125], ke: [0.014, 0.028, 0.054], ns: 72 },
  WindowGlass:{ kd: [0.010, 0.016, 0.030], ks: [0.060, 0.075, 0.100], ke: [0.010, 0.020, 0.040], ns: 72 },
  WindowSeal: { kd: [0.018, 0.020, 0.024], ks: [0.25, 0.26, 0.28], ns: 42 },
  CockpitFrame:{ kd: [0.018, 0.019, 0.023], ks: [0.055, 0.060, 0.070], ns: 18 },
  LensWhite:  { kd: [0.850, 0.870, 0.900], ks: [0.80, 0.80, 0.84], ke: [0.20, 0.20, 0.21], ns: 120 },
  ExhaustGlow:{ kd: [0.920, 0.460, 0.160], ks: [0.55, 0.42, 0.28], ke: [0.98, 0.48, 0.12], ns: 48 },
  NavLightRed:{ kd: [0.920, 0.120, 0.100], ks: [0.60, 0.22, 0.20], ke: [0.62, 0.05, 0.04], ns: 72 },
  NavLightGreen:{ kd: [0.120, 0.920, 0.260], ks: [0.22, 0.60, 0.22], ke: [0.05, 0.62, 0.14], ns: 72 },
};

function writeObj(name, mesh, materials) {
  const lines = [];
  lines.push(`# Original procedural model: ${name} (project-owned, CC0)`);
  lines.push(`# Generated by tools/generate_bizjet_model.js`);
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
  for (const mat of mesh.order) {
    const tris = mesh.groups.get(mat);
    if (!tris || tris.length === 0) continue;
    body.push(`g ${mat}`);
    body.push(`usemtl ${mat}`);
    for (const t of tris) {
      const ia = getV(t.a), ib = getV(t.b), ic = getV(t.c);
      const na = getN(t.na), nb = getN(t.nb), nc = getN(t.nc);
      body.push(`f ${ia}//${na} ${ib}//${nb} ${ic}//${nc}`);
      triCount++;
    }
  }
  lines.push(...vLines, ...nLines, ...body);
  fs.writeFileSync(path.join(OUT, name + '.obj'), lines.join('\n') + '\n');

  const mtl = ['# Original procedural materials for the Twinjet Business Aircraft (project-owned, CC0)', ''];
  for (const [m, d] of Object.entries(materials)) {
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
  console.log(`${name}: ${vCount} vertices, ${triCount} triangles, ${mesh.order.length} materials`);
}

// ---------------------------------------------------------------------------
// Build
// ---------------------------------------------------------------------------
const mesh = new Mesh();
buildFuselage(mesh);
buildCockpitGlazing(mesh);
buildWing(mesh);
buildTail(mesh);
buildEngines(mesh);
buildWindowsAndDoors(mesh);
buildLiveryArt(mesh);

// Keep only materials that are defined
for (const m of mesh.order) {
  if (!MATERIALS[m]) throw new Error(`Undefined material used: ${m}`);
}

// Report bounds for catalog / collision tuning
{
  let mn = [1e9, 1e9, 1e9], mx = [-1e9, -1e9, -1e9];
  for (const mat of mesh.order) for (const t of mesh.groups.get(mat)) {
    for (const p of [t.a, t.b, t.c]) {
      for (let k = 0; k < 3; k++) { mn[k] = Math.min(mn[k], p[k]); mx[k] = Math.max(mx[k], p[k]); }
    }
  }
  console.log(`bounds x ${mn[0].toFixed(2)}..${mx[0].toFixed(2)} y ${mn[1].toFixed(2)}..${mx[1].toFixed(2)} z ${mn[2].toFixed(2)}..${mx[2].toFixed(2)}`);
}
writeObj('aircraft', mesh, MATERIALS);
