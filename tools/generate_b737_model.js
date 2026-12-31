// Original procedural Boeing 737-800 NG exterior model generator for FlightSimulator.
// License: CC0 / project-owned original geometry. No external assets are used.
// Generates models/b737.obj and models/b737.mtl only.
// Local frame: +X right, +Y up, -Z forward (nose), metres.
//
// Envelope: length 39.5 m, wingspan 35.8 m with blended winglets, height ~12.2 m.
// Animated parts (flaps, outboard flaps, slats, spoilers, ailerons, elevators,
// rudder, gear, lights, fans) are procedural attached meshes anchored by
// AircraftCatalog::makeBoeing737(); this file provides the fixed airframe.
//
// Livery selection: set the environment variable B737_LIVERY to a preset key
// (default "ethiopian"; "ocean" and "crimson" remain available). Colours are plain
// material values in the generated MTL, so a new airline livery only needs a new
// preset entry in LIVERY_PRESETS below. The Ethiopian-inspired artwork (colours,
// roundel and lettering) is original procedural geometry made for this project.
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
// Livery presets (configurable). Material names stay constant so the renderer
// material mapping does not change when a livery is added.
// ---------------------------------------------------------------------------
const LIVERY_PRESETS = {
  // Default: Ethiopian Airlines-inspired scheme. White fuselage and cowls, green field
  // and tail with yellow and red bands, a rising green/yellow/red tail sweep, original
  // white roundel with three slanted bands, and green titles with registration text.
  ethiopian: {
    label: 'Ethiopian-inspired (Green / Yellow / Red)',
    style: 'ethiopian',
    white:  { kd: [0.952, 0.954, 0.950], ks: [0.78, 0.80, 0.82], ns: 118 },
    blue:   { kd: [0.040, 0.400, 0.190], ks: [0.42, 0.48, 0.44], ns: 96 },
    navy:   { kd: [0.700, 0.085, 0.070], ks: [0.44, 0.40, 0.38], ns: 96 },
    green:  { kd: [0.060, 0.520, 0.170], ks: [0.26, 0.32, 0.26], ns: 80 },
    red:    { kd: [0.830, 0.060, 0.260], ks: [0.48, 0.40, 0.44], ns: 96 },
    yellow: { kd: [0.985, 0.840, 0.070], ks: [0.56, 0.52, 0.36], ns: 96 },
    ink:    { kd: [0.800, 0.045, 0.235], ks: [0.46, 0.30, 0.38], ns: 100 },
    accent: 'SkinGreen', cap: 'SkinRed', stripe: 'SkinYellow', nacelle: 'SkinWhite',
  },
  // Alternate: clean white fuselage, deep navy belly, azure cheatline and tail with a navy cap.
  ocean: {
    label: 'Ocean Blue',
    style: 'classic',
    white:  { kd: [0.945, 0.952, 0.960], ks: [0.78, 0.80, 0.84], ns: 118 },
    blue:   { kd: [0.050, 0.210, 0.500], ks: [0.42, 0.46, 0.55], ns: 96 },
    navy:   { kd: [0.028, 0.065, 0.180], ks: [0.36, 0.40, 0.50], ns: 96 },
    green:  { kd: [0.050, 0.210, 0.500], ks: [0.42, 0.46, 0.55], ns: 96 },
    red:    { kd: [0.028, 0.065, 0.180], ks: [0.36, 0.40, 0.50], ns: 96 },
    yellow: { kd: [0.945, 0.952, 0.960], ks: [0.78, 0.80, 0.84], ns: 118 },
    ink:    { kd: [0.028, 0.065, 0.180], ks: [0.36, 0.40, 0.50], ns: 96 },
    accent: 'SkinBlue', cap: 'SkinNavy', stripe: 'SkinWhite', nacelle: 'SkinWhite',
  },
  // Alternate: white fuselage, crimson belly and tail with a graphite cap.
  crimson: {
    label: 'Crimson',
    style: 'classic',
    white:  { kd: [0.945, 0.952, 0.960], ks: [0.78, 0.80, 0.84], ns: 118 },
    blue:   { kd: [0.640, 0.075, 0.090], ks: [0.44, 0.40, 0.40], ns: 96 },
    navy:   { kd: [0.055, 0.060, 0.075], ks: [0.36, 0.38, 0.44], ns: 96 },
    green:  { kd: [0.640, 0.075, 0.090], ks: [0.44, 0.40, 0.40], ns: 96 },
    red:    { kd: [0.055, 0.060, 0.075], ks: [0.36, 0.38, 0.44], ns: 96 },
    yellow: { kd: [0.945, 0.952, 0.960], ks: [0.78, 0.80, 0.84], ns: 118 },
    ink:    { kd: [0.055, 0.060, 0.075], ks: [0.36, 0.38, 0.44], ns: 96 },
    accent: 'SkinBlue', cap: 'SkinNavy', stripe: 'SkinWhite', nacelle: 'SkinWhite',
  },
};
const LIVERY_KEY = (process.env.B737_LIVERY && LIVERY_PRESETS[process.env.B737_LIVERY]) ? process.env.B737_LIVERY : 'ethiopian';
const LIV = LIVERY_PRESETS[LIVERY_KEY];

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
    const cr = cross(sub(b, a), sub(c, a));
    if (len(cr) < 1e-10) return;
    const n = norm(cr);
    this._push({ a, b, c, na: n, nb: n, nc: n }, mat);
  }
  // Triangle whose winding is chosen so the face normal points along `outward`.
  triOut(a, b, c, mat, outward) {
    const cr = cross(sub(b, a), sub(c, a));
    if (len(cr) < 1e-10) return;
    const n = norm(cr);
    // Reverse the vertex order when needed so the triangle is also front-facing
    // (counter-clockwise from outside) for back-face culling.
    if (dot(n, outward) >= 0) this._push({ a, b, c, na: n, nb: n, nc: n }, mat);
    else { const nn = mul(n, -1); this._push({ a, b: c, c: b, na: nn, nb: nn, nc: nn }, mat); }
  }
  quad(a, b, c, d, mat) {
    this.flatTri(a, b, c, mat);
    this.flatTri(a, c, d, mat);
  }
  // Smooth-shaded grid[v][u] = [x,y,z]. autoOrient uses a reference centre.
  loft(grid, matFn, opts = {}) {
    const closedU = opts.closedU !== false;
    const nv = grid.length, nu = grid[0].length;
    const uMax = closedU ? nu - 1 : nu - 1;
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
  // Axis-aligned box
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
  // Oriented box beam between two points with rectangular cross-section (halfW, halfH)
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
  // Polygon fan patch with orientation forced outward from `outward` vector.
  fan(center, pts, mat, outward) {
    for (let s = 0; s < pts.length - 1; s++) this.triOut(center, pts[s], pts[s + 1], mat, outward);
  }
  // Ring strip between outer polygon and inner polygon (same point count, closed loop).
  ringStrip(outer, inner, mat, outward) {
    const n = outer.length;
    for (let s = 0; s < n; s++) {
      const s1 = (s + 1) % n;
      this.triOut(outer[s], outer[s1], inner[s1], mat, outward);
      this.triOut(outer[s], inner[s1], inner[s], mat, outward);
    }
  }
  // Thin raised strip between two 3D polylines (same point count).
  strip(a, b, mat, outward) {
    const n = a.length;
    for (let s = 0; s < n - 1; s++) {
      this.triOut(a[s], a[s + 1], b[s + 1], mat, outward);
      this.triOut(a[s], b[s + 1], b[s], mat, outward);
    }
  }
  // Surface of revolution around Z through (cx, cy) using circular rings.
  lathe(cx, cy, profile, segs, opts = {}) {
    const grid = profile.map(([z, r]) => {
      const row = [];
      for (let s = 0; s < segs; s++) {
        const a = (Math.PI * 2 * s) / segs;
        row.push([cx + Math.cos(a) * r, cy + Math.sin(a) * r, z]);
      }
      return row;
    });
    // material per profile segment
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
  [-19.75, 0.035, -0.44, -0.36],
  [-19.66, 0.17, -0.56, -0.22],
  [-19.48, 0.38, -0.70, -0.02],
  [-19.20, 0.66, -0.84, 0.24],
  [-18.85, 0.96, -0.97, 0.62],
  [-18.45, 1.24, -1.07, 0.98],
  [-18.00, 1.50, -1.14, 1.30],
  [-17.45, 1.70, -1.22, 1.60],
  [-16.80, 1.83, -1.32, 1.80],
  [-15.90, 1.88, -1.52, 1.92],
  [-14.80, 1.88, -1.76, 1.98],
  [-13.50, 1.88, -1.85, 2.02],
  [-11.00, 1.88, -1.85, 2.04],
  [-7.00, 1.88, -1.85, 2.05],
  [0.00, 1.88, -1.85, 2.05],
  [6.00, 1.88, -1.85, 2.05],
  [10.50, 1.88, -1.80, 2.05],
  [13.00, 1.86, -1.60, 2.04],
  [14.80, 1.72, -1.20, 2.03],
  [16.20, 1.44, -0.62, 2.00],
  [17.40, 1.05, 0.02, 1.95],
  [18.40, 0.68, 0.55, 1.88],
  [19.20, 0.36, 0.98, 1.78],
  [19.75, 0.12, 1.25, 1.66],
];
const FUSE_SAMPLES = catmull(FUSE_KEYS, 3);
const FUSE_P = 0.84; // superellipse fullness (slightly squared narrowbody section)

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
// Angle for a height y on a side (+1 right / -1 left)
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
// Point on the fuselage given a side-relative angle in degrees (0 = side, 90 = crown)
function fuseAtZA(z, aDeg, side, off) {
  const a = side > 0 ? rad(aDeg) : Math.PI - rad(aDeg);
  return fuseOffset(z, a, off);
}

function bellyLine(z) {
  const keys = [[-19.75, -0.72], [-18.8, -0.98], [-17.0, -1.10], [-10.0, -1.20], [6.0, -1.20],
                [11.0, -1.12], [14.0, -0.72], [16.5, -0.10], [19.75, 0.95]];
  for (let i = 0; i < keys.length - 1; i++) {
    if (z <= keys[i + 1][0]) {
      const t = clamp((z - keys[i][0]) / (keys[i + 1][0] - keys[i][0]), 0, 1);
      return lerp(keys[i][1], keys[i + 1][1], t);
    }
  }
  return keys[keys.length - 1][1];
}

function liveryMat(c) {
  const [x, y, z] = c; void x; void y;
  if (LIV.style === 'ethiopian') {
    // Ethiopian 737-800: clean white fuselage and nose; all colour is on the
    // tail ribbons, winglet ribbons and titles.
    if (z < -19.70) return 'SkinGrey';          // small composite radome tip
    return LIV.nacelle;
  }
  if (z < -19.315) return 'SkinGrey';           // composite radome cap
  if (z < -19.255) return LIV.accent;           // azure belly trim ring
  const yLine = bellyLine(z);
  if (y < yLine) return LIV.accent;             // azure belly
  if (y < yLine + 0.11) return LIV.cap;         // thin navy pinstripe above the belly
  return LIV.nacelle;                           // white upper fuselage
}

function buildFuselage(mesh) {
  const NU = 48;
  const grid = [];
  for (const st of FUSE_SAMPLES) {
    const z = st[0];
    const row = [];
    for (let u = 0; u < NU; u++) row.push(fusePoint(z, (Math.PI * 2 * u) / NU));
    grid.push(row);
  }
  mesh.loft(grid, liveryMat, { closedU: true, autoOrient: true });

  // Nose radome tip cap (slightly darker composite) and tail cone closure
  mesh.discZ([0, -0.40, -19.755], 0.045, 0.045, 'SkinGrey', 18, -1);
  mesh.discZ([0, 1.455, 19.752], 0.112, 0.195, 'SkinGrey', 20, +1);

  // APU exhaust: protruding titanium tail pipe with a dark hollow core
  mesh.lathe(0, 1.47, [[19.40, 0.176], [19.66, 0.162], [19.86, 0.142]], 24, { mat: 'SkinTitanium' });
  mesh.discZ([0, 1.47, 19.862], 0.122, 0.122, 'Radome', 20, +1);
  // APU exhaust lip ring
  mesh.lathe(0, 1.47, [[19.86, 0.142], [19.885, 0.128], [19.875, 0.122]], 24, { inward: true, mat: 'Radome' });

  // Tail skid shoe and APU drain mast under the tail cone
  mesh.beam([0, 1.28, 19.05], [0, 1.16, 19.38], 0.032, 0.045, 'DarkMetal');
  mesh.box([0, 1.30, 18.55], [0.018, 0.085, 0.05], 'DarkMetal');

  // Fuselage chine/strake: thin belly strake under the tail cone (keeps the APU end calm)
  mesh.box([0, 1.955, 15.9], [0.012, 0.016, 0.55], 'SkinSeam');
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

// Filled rounded rectangle on the fuselage side in (z, y) space
function sidePoly(mesh, side, pts2, mat, off) {
  const { pts, c, nrm } = sidePolyData(side, pts2, off);
  mesh.fan(c, pts.concat([pts[0]]), mat, nrm);
}
function sidePolyData(side, pts2, off) {
  const zc = pts2.reduce((s, p) => s + p[0], 0) / pts2.length;
  const yc = pts2.reduce((s, p) => s + p[1], 0) / pts2.length;
  const pts = pts2.map(([z, y]) => fuseAtZY(z, y, side, off));
  const c = fuseAtZY(zc, yc, side, off);
  const nrm = fuseNormal(zc, fuseAngleForY(zc, yc, side));
  return { pts, c, nrm };
}

// Passenger window: pale outer rim, dark gasket and inset tinted glass pane
function sideWindow(mesh, zc, yc, hw, hh, r) {
  for (const side of [-1, 1]) {
    const outer2 = roundedRectPts(zc, yc, hw + 0.052, hh + 0.052, r + 0.046, 3);
    const gasket2 = roundedRectPts(zc, yc, hw + 0.020, hh + 0.020, r + 0.018, 3);
    const inner2 = roundedRectPts(zc, yc, hw, hh, r, 3);
    const outer = outer2.map(([z, y]) => fuseAtZY(z, y, side, 0.008));
    const gasket = gasket2.map(([z, y]) => fuseAtZY(z, y, side, 0.016));
    const inner = inner2.map(([z, y]) => fuseAtZY(z, y, side, 0.012));
    const mid = fuseAtZY(zc, yc, side, 0.012);
    const nrm = fuseNormal(zc, fuseAngleForY(zc, yc, side));
    mesh.ringStrip(outer, gasket, 'SkinSeam', nrm);
    mesh.ringStrip(gasket, inner, 'DarkMetal', nrm);
    mesh.fan(mid, inner.concat([inner[0]]), 'WindowGlass', nrm);
  }
}

// Rounded raised seam / door outline following the fuselage side
function roundSeam(mesh, side, z0, z1, y0, y1, r, mat = 'SkinGrey', off = 0.013, hw = 0.010, hh = 0.005) {
  const pts = roundedRectPts((z0 + z1) * 0.5, (y0 + y1) * 0.5, (z1 - z0) * 0.5, (y1 - y0) * 0.5, r, 4);
  // Walk the outline in short steps so every seam follows the curved fuselage
  // skin; long straight beams would sink into the hull between corners.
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
function panePatch(mesh, side, zc, ac, hz, ha, rz, ra, mat, off) {
  // Radial rings that follow the fuselage curvature, so the pane never sinks into
  // the hull between its rim and its centre. More rings and segments give a smoother,
  // more glass-like pane with no flat facets on the rounded corners.
  const pts2 = roundedRectZA(zc, ac, hz, ha, rz, ra, 5);
  const n = fuseNormal(zc, side > 0 ? rad(ac) : Math.PI - rad(ac));
  const ring = (t) => pts2.map(([z, a]) => fuseAtZA(zc + (z - zc) * t, ac + (a - ac) * t, side, off));
  const c = fuseAtZA(zc, ac, side, off);
  const r1 = ring(0.28), r2 = ring(0.56), r3 = ring(0.82), r4 = ring(1.0);
  mesh.fan(c, r1.concat([r1[0]]), mat, n);
  mesh.ringStrip(r2, r1, mat, n);
  mesh.ringStrip(r3, r2, mat, n);
  mesh.ringStrip(r4, r3, mat, n);
}

// Slanted rounded-rectangle pane on the fuselage: the pane leans back at the top
// (slant = metres of aft shift per degree of arc above the pane centre).
function slantedPanePatch(mesh, side, zc, ac, hz, ha, rz, ra, slant, mat, off) {
  const pts2 = roundedRectZA(zc, ac, hz, ha, rz, ra, 6).map(([z, a]) => [z + slant * (a - ac), a]);
  const n = fuseNormal(zc, side > 0 ? rad(ac) : Math.PI - rad(ac));
  const ring = (t) => pts2.map(([z, a]) => fuseAtZA(zc + (z - zc) * t, ac + (a - ac) * t, side, off));
  const c = fuseAtZA(zc, ac, side, off);
  // Dense rings keep the pane smooth so reflections do not break into facets.
  const rings = [0.11, 0.24, 0.38, 0.52, 0.66, 0.80, 0.91, 1.0].map((t) => ring(t));
  mesh.fan(c, rings[0].concat([rings[0][0]]), mat, n);
  for (let i = 1; i < rings.length; i++) mesh.ringStrip(rings[i], rings[i - 1], mat, n);
}

function buildCockpitGlazing(mesh) {
  // Six-pane 737 NG flight deck: L1/R1 forward windshield, L2/R2 sliding window and
  // L3/R3 aft side window on each side.  The forward windshields wrap down the
  // sloping nose from the crown; the side windows lean back at their forward edge,
  // and each pane is set in a pale frame with a dark rubber gasket.
  // Angles are degrees up from the fuselage side (0 = side, 90 = crown).
  const panes = [
    // zc, ac, hz, ha, rz, ra, slant (m/deg); frame growth fz, fa (m, deg)
    { zc: -17.35, ac: 65.0, hz: 0.58, ha: 22.0, rz: 0.15, ra: 4.6, slant: 0.010, fz: 0.050, fa: 2.4 }, // L1/R1 forward windshield
    { zc: -16.35, ac: 35.0, hz: 0.42, ha: 13.5, rz: 0.10, ra: 3.8, slant: 0.016, fz: 0.045, fa: 2.0 }, // L2/R2 sliding window
    { zc: -15.32, ac: 36.0, hz: 0.27, ha: 10.5, rz: 0.08, ra: 3.4, slant: 0.012, fz: 0.040, fa: 1.8 }, // L3/R3 aft side window
  ];
  for (const side of [-1, 1]) {
    for (const p of panes) {
      slantedPanePatch(mesh, side, p.zc, p.ac, p.hz + p.fz, p.ha + p.fa, p.rz + 0.04, p.ra + 1.8, p.slant, 'CockpitFrame', 0.024);
      slantedPanePatch(mesh, side, p.zc, p.ac, p.hz + p.fz * 0.45, p.ha + p.fa * 0.45, p.rz + 0.02, p.ra + 0.8, p.slant, 'DarkMetal', 0.032);
      slantedPanePatch(mesh, side, p.zc, p.ac, p.hz, p.ha, p.rz, p.ra, p.slant, 'CanopyGlass', 0.042);
    }
    const bar = (zA, aA, zB, aB, off, hw, mat = 'CockpitFrame') =>
      mesh.beam(fuseAtZA(zA, aA, side, off), fuseAtZA(zB, aB, side, off), hw, hw * 0.85, mat);

    // A-pillar: leaning post from the nose corner up toward the crown, between the
    // forward windshield and the sliding window.
    bar(-17.00, 21.5, -16.86, 36.0, 0.052, 0.030);
    bar(-16.86, 36.0, -16.70, 50.0, 0.052, 0.030);
    bar(-16.70, 50.0, -16.55, 62.0, 0.052, 0.028);
    bar(-16.55, 62.0, -16.48, 70.0, 0.052, 0.026);
    // Post between the sliding window and the aft side window.
    bar(-15.92, 22.0, -15.80, 34.0, 0.048, 0.022);
    bar(-15.80, 34.0, -15.70, 48.0, 0.048, 0.022);
    // Window sill rail below the side windows.
    bar(-17.02, 21.0, -16.20, 20.0, 0.050, 0.028);
    bar(-16.20, 20.0, -15.72, 23.0, 0.050, 0.028);
    bar(-15.72, 23.0, -15.02, 25.0, 0.050, 0.028);
    // Dark drip rail under each side pane.
    bar(-16.95, 19.5, -16.22, 18.5, 0.040, 0.014, 'DarkMetal');
    bar(-16.22, 18.5, -15.72, 21.5, 0.040, 0.014, 'DarkMetal');
    bar(-15.72, 21.5, -15.05, 23.5, 0.040, 0.014, 'DarkMetal');
  }
  // Centre windshield post running to the crown between the two forward panes.
  mesh.beam(fuseAtZA(-17.95, 89.4, 1, 0.056), fuseAtZA(-16.50, 89.4, 1, 0.056), 0.028, 0.024, 'CockpitFrame');
  // Lower windshield corner rail on each side (nose cheek up to the A-pillar).
  for (const side of [-1, 1]) {
    mesh.beam(fuseAtZA(-18.10, 44.5, side, 0.050), fuseAtZA(-17.05, 45.0, side, 0.050), 0.026, 0.022, 'CockpitFrame');
  }
}

function buildCabinWindowsAndDoors(mesh) {
  // 737 NG passenger windows: 10.5 x 14.4 in panes on a 20 in (0.508 m) pitch.
  const winY = 0.52;
  const winPitch = 0.508;
  for (let z = -13.45; z <= 12.56; z += winPitch) {
    // The two overwing emergency exits each carry their own window (drawn below).
    if (Math.abs(z + 0.92) < 0.30 || Math.abs(z + 0.42) < 0.30) continue;
    sideWindow(mesh, z, winY, 0.125, 0.185, 0.065);
  }

  const tab = (z, y, side, hz, hy, mat = 'SkinMarking') =>
    mesh.box(fuseAtZY(z, y, side, 0.024), [0.010, hy, hz], mat);

  for (const side of [-1, 1]) {
    // Forward passenger doors (L1/R1) and rear passenger doors (L2/R2)
    for (const [z0, z1] of [[-14.86, -13.98], [12.86, 13.74]]) {
      roundSeam(mesh, side, z0, z1, -0.66, 1.26, 0.14, 'SkinGrey', 0.016, 0.020, 0.009);
      roundSeam(mesh, side, z0 + 0.05, z1 - 0.05, -0.60, 1.20, 0.11, 'SkinSeam', 0.013, 0.009, 0.004);
      const zc = (z0 + z1) * 0.5;
      sideWindow(mesh, zc, 0.76, 0.10, 0.13, 0.05);
      mesh.box(fuseAtZY(z1 - 0.16, 0.02, side, 0.026), [0.018, 0.095, 0.022], 'SkinSilver'); // handle lever
      mesh.box(fuseAtZY(z1 - 0.16, -0.11, side, 0.020), [0.014, 0.030, 0.060], 'DarkMetal'); // handle recess
      tab(z0 + 0.25, 1.06, side, 0.075, 0.020);                                           // red door marking
    }
    // Overwing emergency exits: two adjacent plug doors per side
    for (const ez of [-0.92, -0.42]) {
      roundSeam(mesh, side, ez - 0.22, ez + 0.22, 0.02, 1.02, 0.07, 'SkinGrey', 0.016, 0.017, 0.008);
      roundSeam(mesh, side, ez - 0.17, ez + 0.17, 0.07, 0.97, 0.05, 'SkinSeam', 0.013, 0.008, 0.004);
      sideWindow(mesh, ez, winY, 0.125, 0.185, 0.065);
      mesh.box(fuseAtZY(ez + 0.12, 0.16, side, 0.024), [0.018, 0.050, 0.018], 'SkinSilver'); // exit handle
      tab(ez - 0.10, 0.10, side, 0.075, 0.022);                                              // red EXIT lens
    }
    // Static discharge wicks at the trailing edges of the tail cone and stabiliser tips
    mesh.beam([side * 0.58, 1.54, 19.35], [side * 0.60, 1.50, 19.58], 0.007, 0.007, 'DarkMetal');
  }

  // Cargo compartment doors on the right side (+X): forward and aft lower lobe
  for (const [z0, z1] of [[-12.70, -10.95], [6.20, 8.00]]) {
    roundSeam(mesh, 1, z0, z1, -1.56, -0.70, 0.10, 'SkinGrey', 0.016, 0.020, 0.009);
    roundSeam(mesh, 1, z0 + 0.07, z1 - 0.07, -1.50, -0.76, 0.08, 'SkinSeam', 0.013, 0.009, 0.004);
    const zc = (z0 + z1) * 0.5;
    mesh.box(fuseAtZY(z0 + 0.18, -1.02, 1, 0.026), [0.085, 0.020, 0.020], 'SkinSilver'); // latch handle
    mesh.box(fuseAtZY(z1 - 0.25, -0.86, 1, 0.026), [0.055, 0.016, 0.016], 'SkinMarking'); // warning tab
  }
  // Right side service doors
  roundSeam(mesh, 1, -14.50, -13.95, -1.36, -0.76, 0.06, 'SkinGrey', 0.015, 0.016, 0.008);
  roundSeam(mesh, 1, 13.05, 13.60, -1.36, -0.76, 0.06, 'SkinGrey', 0.015, 0.016, 0.008);
  mesh.box(fuseAtZY(-14.20, -1.06, 1, 0.022), [0.06, 0.015, 0.015], 'SkinSilver');
  mesh.box(fuseAtZY(13.30, -1.06, 1, 0.022), [0.06, 0.015, 0.015], 'SkinSilver');

  // Small access panels and inspection plates around the fuselage (subtle light grey outlines)
  const panel = (side, zc, yc, hz, hy) => roundSeam(mesh, side, zc - hz, zc + hz, yc - hy, yc + hy, Math.min(hz, hy) * 0.3, 'SkinSeam', 0.010, 0.007, 0.003);
  for (const side of [-1, 1]) {
    panel(side, -16.9, -0.95, 0.22, 0.16);
    panel(side, -10.2, -1.30, 0.26, 0.14);
    panel(side, 5.2, -1.32, 0.24, 0.13);
    panel(side, 11.0, -1.05, 0.22, 0.14);
    panel(side, -9.5, 1.55, 0.22, 0.14);
    panel(side, 4.0, 1.58, 0.22, 0.14);
  }

  // Fine flush fasteners along the upper crown and lower cargo-bay belt. Each
  // tiny rosette follows the lofted skin, so it reads as a subtle highlight in
  // close exterior views and disappears naturally at preview distance.
  for (const side of [-1, 1]) {
    for (const y of [1.48, -1.43]) {
      for (let z = -12.2; z <= 11.8; z += 0.48) {
        const r = 0.017;
        const pts = [];
        for (let i = 0; i < 8; i++) {
          const a = (Math.PI * 2 * i) / 8;
          pts.push(fuseAtZY(z + Math.cos(a) * r, y + Math.sin(a) * r, side, 0.012));
        }
        const c = fuseAtZY(z, y, side, 0.013);
        const n = fuseNormal(z, fuseAngleForY(z, y, side));
        mesh.fan(c, pts.concat([pts[0]]), 'SkinSilver', n);
      }
    }
  }

  // Pitot probes, static ports and AOA vanes around the nose
  for (const side of [-1, 1]) {
    for (const y of [-0.06, 0.16, 0.36]) {
      const p0 = fuseAtZY(-19.20 + (y < 0 ? -0.06 : 0.0), y, side, 0.0);
      const p1 = add(p0, [0, 0, -0.24]);
      mesh.beam(p0, p1, 0.013, 0.013, 'DarkMetal');
      mesh.box(p0, [0.024, 0.024, 0.010], 'SkinGrey'); // probe base plate
    }
    // angle-of-attack vane fairing
    mesh.beam(fuseAtZY(-18.95, -0.26, side, 0.01), fuseAtZY(-18.95, -0.26, side, 0.10), 0.045, 0.018, 'DarkMetal');
    // static port plates
    const sp = fuseAtZY(-18.50, -0.30, side, 0.012);
    mesh.box(sp, [0.008, 0.030, 0.078], 'DarkMetal');
  }

  // VHF / GPS / TCAS blade antennas: tapered blades instead of boxes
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
  blade(0.0, 2.04, -7.5, +1, 0.10, 0.11, 0.20, 0.014, 'SkinGrey');   // VHF 1 on crown
  blade(0.0, 2.04, 3.4, +1, 0.08, 0.095, 0.17, 0.013, 'SkinGrey');    // VHF 2 on crown
  blade(0.0, -1.84, -6.2, -1, -0.09, 0.09, 0.17, 0.013, 'SkinGrey');  // VHF 3 on belly
  blade(0.0, -1.85, 1.2, -1, -0.07, 0.08, 0.14, 0.012, 'SkinGrey');   // belly ATC blade
  blade(0.0, 2.04, -2.2, +1, 0.0, 0.075, 0.085, 0.045, 'SkinWhite');  // GPS / satcom blade
  mesh.box([0, 2.095, -8.3], [0.085, 0.018, 0.085], 'SkinWhite');     // TCAS / GPS puck base

  // SATCOM / Wi-Fi radome hump on the crown, lofted smooth
  const humpKeys = [
    // [z, halfW, yBase, yTop]
    [7.85, 0.03, 2.02, 2.05],
    [8.05, 0.16, 2.02, 2.16],
    [8.40, 0.20, 2.02, 2.24],
    [8.80, 0.16, 2.02, 2.16],
    [9.00, 0.03, 2.02, 2.05],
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
  mesh.box([0.0, 9.70, 19.60], [0.036, 0.048, 0.055], 'SkinDark');
  mesh.box([0.0, 2.062, -5.0], [0.085, 0.012, 0.085], 'SkinGrey');
  mesh.box([0.0, -1.952, -4.6], [0.085, 0.012, 0.085], 'SkinGrey');
}

// ---------------------------------------------------------------------------
// Wings, winglets, wing-body fairing
// ---------------------------------------------------------------------------
// Wing section: [x, zLE, zTEHinge, yc, halfThick]
// Boeing 737-800 bare wing: 34.32 m span, 25.02 deg quarter-chord sweep, 6 deg dihedral.
const WING_ROOT_X = 1.80, WING_TIP_X = 17.16;
const WING_ROOT_Y = -0.75, WING_TIP_Y = -0.75 + (WING_TIP_X - WING_ROOT_X) * Math.tan(rad(6.0)); // 0.864 m
const WING_ROOT_LE = -4.25, WING_TIP_LE = -4.25 + (WING_TIP_X - WING_ROOT_X) * Math.tan(rad(25.0)); // 2.913 m
const WING_ROOT_HINGE = 1.75, WING_TIP_HINGE = 1.75 + (WING_TIP_X - WING_ROOT_X) * Math.tan(rad(8.66)); // 4.089 m

function wingAt(x) {
  const t = clamp((Math.abs(x) - WING_ROOT_X) / (WING_TIP_X - WING_ROOT_X), 0, 1);
  return {
    zLE: lerp(WING_ROOT_LE, WING_TIP_LE, t),
    zHinge: lerp(WING_ROOT_HINGE, WING_TIP_HINGE, t),
    yc: lerp(WING_ROOT_Y, WING_TIP_Y, t),
    ht: lerp(0.29, 0.085, Math.pow(t, 0.85)),
  };
}
function airfoilY(u, ht) {
  // NACA-like half thickness distribution
  return 5 * ht * (0.2969 * Math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u);
}
// Finite trailing-edge thickness so the fixed wing meets the flap/aileron hinge cleanly
function wingTEThick(u) { return 0.080 * Math.pow(smoothstep(0.86, 1.0, u), 1.4); }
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
  // returns ring of points around the airfoil at span station |x| (signed by side)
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
  return 'SkinGrey';
}

// Low-profile flap-track canoe (static fairing) hanging under the wing hinge line
function buildFlapTrackCanoes(mesh) {
  const st = [
    // [dz from hinge (m), halfWidth, halfHeight]
    [-0.95, 0.014, 0.018],
    [-0.80, 0.048, 0.060],
    [-0.55, 0.070, 0.088],
    [-0.10, 0.080, 0.104],
    [ 0.40, 0.080, 0.106],
    [ 0.85, 0.066, 0.088],
    [ 1.15, 0.044, 0.060],
    [ 1.30, 0.012, 0.018],
  ];
  const NU = 10;
  for (const side of [-1, 1]) {
    for (const xs of [3.35, 5.80, 7.65, 10.20]) {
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
    const stations = [1.2, 1.8, 2.3, 2.8, 3.4, 4.0, 4.6, 5.2, 5.8, 6.4, 7.0, 7.8, 8.6, 9.4, 10.2, 11.0, 11.8, 12.6, 13.4, 14.2, 14.9, 15.5, 16.1, 16.65, 17.16];
    const grid = stations.map((x) => makeWingSection(x, side));
    mesh.loft(grid, wingMat, { closedU: true, autoOrient: true });
    // Thin tip cap closes the wing section into the winglet root
    mesh.box([side * (WING_TIP_X + 0.005), WING_TIP_Y + 0.01, 0.5 * (WING_TIP_LE + WING_TIP_HINGE)],
             [0.010, 0.080, 0.5 * (WING_TIP_HINGE - WING_TIP_LE) + 0.012],
             (LIV.style === 'ethiopian') ? 'SkinWhite' : LIV.accent);

    // Wing-root landing light fairing pod (houses the attached landing light lens)
    const podSt = [
      // [z, halfWidth, halfHeight]
      [-4.02, 0.025, 0.035],
      [-3.95, 0.120, 0.095],
      [-3.82, 0.165, 0.130],
      [-3.50, 0.175, 0.138],
      [-3.20, 0.150, 0.115],
      [-2.95, 0.060, 0.050],
      [-2.82, 0.012, 0.012],
    ];
    const podGrid = podSt.map(([z, hw, hh]) => {
      const row = [];
      for (let u = 0; u < 12; u++) {
        const a = (Math.PI * 2 * u) / 12;
        row.push([side * 2.62 + hw * Math.cos(a), -0.84 + hh * Math.sin(a), z]);
      }
      return row;
    });
    mesh.loft(podGrid, 'SkinWhite', { closedU: true, autoOrient: true });

    // Blended 737 NG winglet: 2.5 m tall, canted 15 degrees outboard, with a smooth
    // blended root that carries the wing tip chord into the winglet (span 35.8 m).
    const wlKeys = [
      // [dy, xc, zLE, chord, halfThick]
      [0.00, 17.135, 2.913, 1.180, 0.080],
      [0.22, 17.195, 3.075, 1.105, 0.075],
      [0.55, 17.290, 3.295, 1.010, 0.068],
      [0.95, 17.405, 3.545, 0.910, 0.060],
      [1.40, 17.530, 3.790, 0.805, 0.052],
      [1.85, 17.660, 4.000, 0.700, 0.043],
      [2.20, 17.755, 4.145, 0.610, 0.034],
      [2.42, 17.820, 4.240, 0.525, 0.025],
      [2.50, 17.845, 4.275, 0.430, 0.013],
    ];
    const SN = 22;
    const wlTh = (u, ht) => 5 * ht * (0.2969 * Math.sqrt(u) - 0.1260 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u) + 0.016 * Math.pow(smoothstep(0.86, 1.0, u), 1.4);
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
      // find winglet section at dy for leading edge paint
      let k = wlKeys[wlKeys.length - 1];
      for (let i = 0; i < wlKeys.length - 1; i++) {
        if (dy >= wlKeys[i][0] && dy <= wlKeys[i + 1][0]) {
          const t = (dy - wlKeys[i][0]) / (wlKeys[i + 1][0] - wlKeys[i][0]);
          k = [dy, lerp(wlKeys[i][1], wlKeys[i + 1][1], t), lerp(wlKeys[i][2], wlKeys[i + 1][2], t), lerp(wlKeys[i][3], wlKeys[i + 1][3], t)];
          break;
        }
      }
      const u = (c[2] - k[2]) / Math.max(0.2, k[3]);
      if (LIV.style === 'ethiopian') {
        // White winglet with three diagonal ribbons sweeping down toward the
        // trailing edge: green over yellow over red, like the fin.
        if (u < 0.12 || u > 0.94 || dy > 2.38) return LIV.nacelle;
        const b = dy + 1.25 * (u - 0.50);
        if (b > 1.62) return 'SkinGreen';
        if (b > 1.18) return 'SkinYellow';
        if (b > 0.74) return 'SkinRed';
        return LIV.nacelle;
      }
      if (u < 0.085) return 'SkinSilver';
      if (dy > 2.02) return LIV.cap;
      if (dy > 1.90) return LIV.stripe;
      return LIV.accent;
    }, { closedU: true, autoOrient: true });

    // Static nav light optical recess on the wingtip trailing edge
    mesh.box([side * (WING_TIP_X + 0.025), WING_TIP_Y + 0.015, WING_TIP_HINGE - 0.10], [0.022, 0.03, 0.06], side < 0 ? 'NavLightRed' : 'NavLightGreen');
    // Winglet trailing-edge static wick
    mesh.beam([side * 17.805, WING_TIP_Y + 2.02, 4.725], [side * 17.835, WING_TIP_Y + 2.01, 4.935], 0.006, 0.006, 'DarkMetal');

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
    lowerPanel(3.7, -1.0, 0.20);
    lowerPanel(5.0, 0.1, 0.22);
    lowerPanel(6.6, -0.8, 0.20);
    lowerPanel(9.0, 1.0, 0.18);
    lowerPanel(13.2, 2.05, 0.16);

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
    line(2.85, -2.75, 4.45, -2.10);
    line(4.45, -2.10, 4.45, 1.10);
    line(4.45, 1.10, 2.85, 1.10);
  }

  // Wing-body fairing (belly canoe) blending the wing roots into the lower fuselage
  const fairingKeys = [
    // [z, halfW, yBottom, yTop]
    [-6.60, 1.86, -1.80, -1.30],
    [-5.60, 1.98, -1.86, -0.95],
    [-4.20, 2.06, -1.92, -0.72],
    [-2.00, 2.10, -1.95, -0.62],
    [ 1.00, 2.10, -1.95, -0.62],
    [ 3.40, 2.04, -1.92, -0.72],
    [ 4.90, 1.94, -1.86, -0.95],
    [ 5.80, 1.84, -1.80, -1.30],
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
  mesh.loft(fg, (c) => (LIV.style === 'ethiopian') ? 'SkinWhite' : LIV.accent, { closedU: true, autoOrient: true });

  // Aft equipment-bay cooling scoop fairing under the fairing (small taxi-light style pod)
  mesh.box([0.0, -1.72, 5.2], [0.22, 0.07, 0.36], (LIV.style === 'ethiopian') ? 'SkinGrey' : LIV.accent);
}

// ---------------------------------------------------------------------------
// Tail: vertical fin, dorsal fillet, horizontal stabiliser
// ---------------------------------------------------------------------------
const FIN_KEYS = [
  // [y, zLE, zTE, halfThick]
  [1.80, 10.90, 16.93, 0.36],
  [2.60, 11.95, 17.20, 0.33],
  [4.20, 13.55, 17.74, 0.27],
  [6.00, 15.35, 18.34, 0.20],
  [7.80, 17.05, 18.94, 0.13],
  [9.05, 18.25, 19.36, 0.08],
  [9.62, 18.95, 19.55, 0.045],
];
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
function buildTail(mesh) {
  const N = 48;
  const finTE = (u) => 0.070 * Math.pow(smoothstep(0.86, 1.0, u), 1.4);
  const finGrid = FIN_KEYS.map(([y, zLE, zTE, ht]) => {
    const chord = zTE - zLE;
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
    const u = (z - k.zLE) / Math.max(0.3, k.zTE - k.zLE);
    if (LIV.style === 'ethiopian') return 'SkinWhite';          // white fin; raised swooshes are added in livery art
    if (u < 0.085) return 'SkinSilver';                          // polished fin leading edge
    const yCap = lerp(7.35, 8.30, clamp(u, 0, 1));               // swept cap boundary
    if (y > yCap + 0.09) return LIV.cap;                         // navy tail cap
    if (y > yCap - 0.09) return LIV.stripe;                      // thin white pinstripe
    return LIV.accent;                                           // azure tail
  }, { closedU: true, autoOrient: true });

  // Fin top cap fairing (rounded, blends into the top light housing)
  mesh.box([0, 9.632, 19.20], [0.040, 0.012, 0.33], (LIV.style === 'ethiopian') ? 'SkinWhite' : LIV.cap);

  // Dorsal fin fillet blending the fin leading edge into the fuselage crown
  const dorsalKeys = [
    // [z, halfW, yBase, yTop]
    [8.80, 0.34, 1.80, 2.02],
    [9.80, 0.30, 1.78, 2.35],
    [10.90, 0.26, 1.70, 2.72],
    [12.00, 0.20, 1.55, 3.05],
    [12.95, 0.13, 1.45, 3.20],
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
  mesh.loft(dg, (LIV.style === 'ethiopian') ? 'SkinWhite' : LIV.accent, { closedU: true, autoOrient: true });

  // Horizontal stabiliser: sections along |x|, dihedral 6.5 deg, hinge line at fixed TE
  const H_ROOT_Y = 2.08, H_TIP_X = 7.45;
  const hAt = (x) => {
    const t = clamp((Math.abs(x) - 0.20) / (H_TIP_X - 0.20), 0, 1);
    return {
      zLE: lerp(14.85, 17.92, t),
      zHinge: lerp(17.72, 18.82, t),
      yc: H_ROOT_Y + Math.abs(x) * Math.tan(rad(6.5)),
      ht: lerp(0.16, 0.045, t),
    };
  };
  for (const side of [-1, 1]) {
    const stations = [0.20, 0.8, 1.6, 2.6, 3.6, 4.6, 5.6, 6.6, 7.45];
    const grid = [];
    for (const x of stations) {
      const h = hAt(x);
      const chord = h.zHinge - h.zLE;
      const ring = [];
      for (let i = 0; i < N / 2; i++) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
        ring.push([side * x, h.yc + airfoilY(u, h.ht) + 0.045 * Math.pow(smoothstep(0.86, 1.0, u), 1.4), h.zLE + chord * u]);
      }
      for (let i = N / 2 - 2; i >= 1; i--) {
        const u = 0.5 * (1 - Math.cos(Math.PI * i / (N / 2 - 1)));
        ring.push([side * x, h.yc - airfoilY(u, h.ht) - 0.045 * Math.pow(smoothstep(0.86, 1.0, u), 1.4), h.zLE + chord * u]);
      }
      grid.push(ring);
    }
    mesh.loft(grid, (c) => {
      const h = hAt(c[0]);
      const u = (c[2] - h.zLE) / Math.max(0.4, h.zHinge - h.zLE);
      if (LIV.style === 'ethiopian') return c[1] >= h.yc ? 'SkinWhite' : 'SkinGrey';
      if (u < 0.09) return 'SkinSilver';
      if (Math.abs(c[0]) > H_TIP_X - 0.55) return LIV.accent;
      return c[1] >= h.yc ? 'SkinWhite' : 'SkinGrey';
    }, { closedU: true, autoOrient: true });
    // Stabiliser tip cap
    mesh.box([side * 7.455, hAt(7.45).yc, 18.34], [0.018, 0.035, 0.48], (LIV.style === 'ethiopian') ? 'SkinWhite' : LIV.cap);
    // Stabiliser tip static wick
    mesh.beam([side * 7.47, hAt(7.45).yc, 18.80], [side * 7.49, hAt(7.45).yc - 0.01, 19.02], 0.006, 0.006, 'DarkMetal');
  }
  // Small blended HF antenna fairing on the fin leading edge
  const hf = finAt(4.0);
  mesh.box([0, 4.0, hf.zLE + 0.03], [0.035, 0.24, 0.15], (LIV.style === 'ethiopian') ? 'SkinWhite' : LIV.accent);
}

// ---------------------------------------------------------------------------
// CFM56-7B engines: flattened-bottom nacelles, inlets, exhausts, pylons
// ---------------------------------------------------------------------------
const ENGINE_X = 5.70;
const ENGINE_Y = -1.34;

// Nacelle cross-section rings with flattened lower half (superellipse)
function nacelleRing(cx, cy, z, rx, ryTop, ryBot, segs = 32) {
  const ring = [];
  for (let s = 0; s < segs; s++) {
    const a = (Math.PI * 2 * s) / segs;
    const ca = Math.cos(a), sa = Math.sin(a);
    const ry = sa >= 0 ? ryTop : ryBot;
    const pe = sa >= 0 ? 0.86 : 0.74; // flatter bottom = 737 NG nacelle shape
    ring.push([cx + rx * Math.sign(ca) * Math.pow(Math.abs(ca), 0.86), cy + ry * Math.sign(sa) * Math.pow(Math.abs(sa), pe), z]);
  }
  return ring;
}

// Cowl profile: [z, rx, ryTop, ryBot, material]
// CFM56-7B nacelle: 2.05 m maximum width, about 1.78 m tall with the flattened
// lower lobe; 0.41 m ground clearance with the gear extended at the park pose.
const COWL = [
  [-3.54, 0.780, 0.715, 0.570, 'SkinMetal'],
  [-3.50, 0.855, 0.790, 0.635, 'SkinMetal'],
  [-3.44, 0.925, 0.870, 0.705, 'SkinMetal'],
  [-3.36, 0.970, 0.925, 0.755, 'SkinMetal'],
  [-3.28, 0.995, 0.950, 0.780, LIV.nacelle],
  [-3.10, 1.010, 0.968, 0.798, LIV.nacelle],
  [-2.90, 1.020, 0.975, 0.803, LIV.nacelle],
  [-2.50, 1.025, 0.978, 0.803, LIV.nacelle],
  [-1.90, 1.017, 0.973, 0.803, LIV.nacelle],
  [-1.10, 1.000, 0.958, 0.788, LIV.nacelle],
  [-0.35, 0.970, 0.932, 0.762, LIV.nacelle],
  [-0.28, 0.965, 0.927, 0.757, 'SkinGrey'],
  [ 0.30, 0.940, 0.905, 0.732, 'SkinGrey'],
  [ 0.85, 0.900, 0.868, 0.695, 'SkinTitanium'],
  [ 1.35, 0.825, 0.805, 0.640, 'SkinTitanium'],
  [ 1.72, 0.755, 0.733, 0.582, 'SkinTitanium'],
  [ 1.82, 0.720, 0.698, 0.552, 'SkinTitanium'],
];
function cowlAt(z) {
  if (z <= COWL[0][0]) return COWL[0];
  for (let i = 0; i < COWL.length - 1; i++) {
    if (z >= COWL[i][0] && z <= COWL[i + 1][0]) {
      const t = (z - COWL[i][0]) / (COWL[i + 1][0] - COWL[i][0]);
      return [z, lerp(COWL[i][1], COWL[i + 1][1], t), lerp(COWL[i][2], COWL[i + 1][2], t), lerp(COWL[i][3], COWL[i + 1][3], t)];
    }
  }
  return COWL[COWL.length - 1];
}
function cowlPointAt(cx, cy, z, a, off = 0) {
  const [, rx, rt, rb] = cowlAt(z);
  const ca = Math.cos(a), sa = Math.sin(a);
  const ry = sa >= 0 ? rt : rb;
  const pe = sa >= 0 ? 0.86 : 0.74;
  return [cx + (rx + off) * Math.sign(ca) * Math.pow(Math.abs(ca), 0.86), cy + (ry + off) * Math.sign(sa) * Math.pow(Math.abs(sa), pe), z];
}

function buildEngines(mesh) {
  for (const side of [-1, 1]) {
    const cx = side * ENGINE_X, cy = ENGINE_Y;

    // Fan cowl / thrust reverser / core cowl outer loft
    const grid = COWL.map(([z, rx, rt, rb]) => nacelleRing(cx, cy, z, rx, rt, rb, 32));
    mesh.loft(grid, (c, u, v) => COWL[Math.min(COWL.length - 1, v + 1)][4], { closedU: true, autoOrient: true });

    // Cowl joint bands (thin dark seams) at fan cowl / reverser / nozzle joints
    for (const zSeam of [-0.28, 0.85]) {
      const k = cowlAt(zSeam);
      const g = [nacelleRing(cx, cy, zSeam - 0.028, k[1] + 0.003, k[2] + 0.003, k[3] + 0.003, 32),
                 nacelleRing(cx, cy, zSeam, k[1] + 0.009, k[2] + 0.009, k[3] + 0.009, 32),
                 nacelleRing(cx, cy, zSeam + 0.028, k[1] + 0.003, k[2] + 0.003, k[3] + 0.003, 32)];
      mesh.loft(g, 'DarkMetal', { closedU: true, autoOrient: true });
    }
    // Long fan-cowl hinge seam strips along the top and bottom centreline
    for (const aC of [Math.PI * 0.5, Math.PI * 1.5]) {
      const nS = 10, da = 0.045;
      const A = [], B = [], C = [], D2 = [];
      for (let i = 0; i <= nS; i++) {
        const z = lerp(-3.16, -0.34, i / nS);
        const s = aC - da, e = aC + da;
        A.push(cowlPointAt(cx, cy, z, s - 0.012, 0.006));
        B.push(cowlPointAt(cx, cy, z, s + 0.012, 0.006));
        C.push(cowlPointAt(cx, cy, z, e - 0.012, 0.006));
        D2.push(cowlPointAt(cx, cy, z, e + 0.012, 0.006));
      }
      const outT = [0, 1, 0];
      mesh.strip(A, B, 'SkinSeam', aC < Math.PI ? outT : [0, -1, 0]);
      mesh.strip(C, D2, 'SkinSeam', aC < Math.PI ? outT : [0, -1, 0]);
    }

    // Inlet inner duct: same flattened superellipse as the lip, dark acoustic lining
    const ductZ = [-3.50, -3.36, -3.10, -2.80, -2.55, -2.28];
    const ductThick = 0.062;
    for (let v = 0; v < ductZ.length - 1; v++) {
      for (let u = 0; u < 32; u++) {
        const a0 = (Math.PI * 2 * u) / 32, a1 = (Math.PI * 2 * (u + 1)) / 32;
        const p00 = cowlPointAt(cx, cy, ductZ[v], a0, -ductThick);
        const p01 = cowlPointAt(cx, cy, ductZ[v], a1, -ductThick);
        const p10 = cowlPointAt(cx, cy, ductZ[v + 1], a0, -ductThick);
        const p11 = cowlPointAt(cx, cy, ductZ[v + 1], a1, -ductThick);
        const mid = mul(add(add(p00, p01), add(p10, p11)), 0.25);
        const inward = norm([cx - mid[0], cy - mid[1], -0.20]);
        mesh.triOut(p00, p01, p11, 'Radome', inward);
        mesh.triOut(p00, p11, p10, 'Radome', inward);
      }
    }
    // Fan face dark backing disc behind the rotating fan blades
    mesh.discZ([cx, cy - 0.02, -2.29], 0.70, 0.68, 'Radome', 30, -1);
    // Curved, swept first-stage CFM56 fan blades. Keeping them as small planar
    // vanes preserves the open intake silhouette without adding a texture dependency.
    for (let b = 0; b < 24; b++) {
      const a = (Math.PI * 2 * b) / 24;
      const point = (r, angle, z) => [cx + r * Math.cos(angle), cy - 0.02 + r * Math.sin(angle), z];
      const blade = [
        point(0.135, a - 0.055, -2.43), point(0.34, a - 0.070, -2.405),
        point(0.66, a - 0.105, -2.34), point(0.63, a - 0.035, -2.34),
        point(0.32, a + 0.010, -2.40), point(0.135, a + 0.035, -2.43),
      ];
      const centre = blade.reduce((s, p) => add(s, p), [0, 0, 0]).map(v => v / blade.length);
      mesh.fan(centre, blade.concat([blade[0]]), b % 3 === 0 ? 'FanBladeBright' : 'FanBlade', [0, 0, -1]);
    }
    // Spinner nose and polished hub ring in front of the blade roots.
    mesh.lathe(cx, cy - 0.02, [[-2.48, 0.035], [-2.45, 0.13], [-2.39, 0.18]], 24, { mat: 'SkinMetal' });
    mesh.lathe(cx, cy - 0.02, [[-2.405, 0.18], [-2.39, 0.195], [-2.375, 0.18]], 24, { mat: 'DarkMetal' });
    // Inlet lip inner torus (polished metal) closing the gap between lip and duct
    mesh.lathe(cx, cy, [[-3.50, 0.70], [-3.545, 0.745], [-3.50, 0.79]], 32, { mat: 'SkinMetal' });

    // Core exhaust nozzle, plug and glowing turbine face
    mesh.lathe(cx, cy, [[1.55, 0.640], [1.95, 0.590], [2.35, 0.510], [2.56, 0.462]], 28, { mat: 'SkinTitanium' });
    mesh.discZ([cx, cy, 2.36], 0.445, 0.445, 'ExhaustGlow', 26, +1);
    mesh.lathe(cx, cy, [[2.25, 0.215], [2.55, 0.170], [2.85, 0.100], [3.02, 0.038], [3.08, 0.008]], 22, { mat: 'DarkMetal' });
    // Turbine rear frame ring just inside the nozzle
    mesh.lathe(cx, cy, [[2.52, 0.470], [2.44, 0.452], [2.40, 0.430]], 28, { inward: true, mat: 'Radome' });

    // Pylon / engine mount fairing from the fan cowl up into the wing, with an aft fairing over the flap
    const pylonSections = [
      // [z, halfW, y0, y1]
      [-2.90, 0.11, -1.06, -0.34],
      [-2.20, 0.18, -1.02, -0.20],
      [-1.00, 0.21, -0.95, -0.16],
      [ 0.40, 0.21, -0.90, -0.16],
      [ 1.40, 0.17, -0.78, -0.22],
      [ 2.10, 0.13, -0.62, -0.17],
      [ 2.70, 0.085, -0.33, -0.10],
      [ 3.20, 0.040, -0.30, -0.14],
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
    mesh.box([cx, cy - 0.765, 0.30], [0.055, 0.06, 0.36], 'SkinGrey');
    mesh.box([cx, cy - 0.80, 0.10], [0.022, 0.055, 0.035], 'DarkMetal');
  }
}

// ---------------------------------------------------------------------------
// Livery artwork: original stroke lettering and the Ethiopian-inspired roundel
// ---------------------------------------------------------------------------
// Simple stroke font on a 4 x 6 grid (x 0..4, y 0..6, y up). Only the glyphs
// needed by the titles, registration and exit stencils are defined.
const STROKE_FONT = {
  E: [[[0, 0], [4, 0]], [[0, 3], [3, 3]], [[0, 6], [4, 6]], [[0, 0], [0, 6]]],
  T: [[[0, 6], [4, 6]], [[2, 6], [2, 0]]],
  H: [[[0, 0], [0, 6]], [[4, 0], [4, 6]], [[0, 3], [4, 3]]],
  I: [[[2, 0], [2, 6]]],
  O: [[[0, 1.4], [0, 4.6], [1.4, 6], [2.6, 6], [4, 4.6], [4, 1.4], [2.6, 0], [1.4, 0], [0, 1.4]]],
  P: [[[0, 0], [0, 6], [3, 6], [4, 5], [4, 3.6], [3, 2.6], [0, 2.6]]],
  A: [[[0, 0], [2, 6], [4, 0]], [[0.9, 2.2], [3.1, 2.2]]],
  N: [[[0, 0], [0, 6], [4, 0], [4, 6]]],
  R: [[[0, 0], [0, 6], [3, 6], [4, 5], [4, 3.6], [3, 2.7], [0, 2.7]], [[2.1, 2.7], [4, 0]]],
  F: [[[0, 0], [0, 6]], [[0, 6], [4, 6]], [[0, 3], [3, 3]]],
  K: [[[0, 0], [0, 6]], [[4, 6], [0, 3.1], [4, 0]]],
  X: [[[0, 0], [4, 6]], [[0, 6], [4, 0]]],
  '-': [[[0.8, 3], [3.2, 3]]],
};

// Mixed-case title font for the Ethiopian wordmark and SkyTeam stencil. The
// Ethiopian logo is a bold serif wordmark: thick stems with small slab/bracketed
// serifs on E, h, i, n, T and the arms of E. Units: capital height 6, x-height
// 4.2, descender -1.9, baseline 0. Every stroke is drawn as a thick ribbon.
const TITLE_GLYPHS = (() => {
  const ell = (cx, cy, rx, ry, n = 28) => Array.from({ length: n + 1 }, (_, i) => {
    const a = (Math.PI * 2 * i) / n;
    return [cx + Math.cos(a) * rx, cy + Math.sin(a) * ry];
  });
  const L = (...pts) => pts;
  return {
    ' ': { w: 1.9, strokes: [] },
    E: { w: 4.15, strokes: [
      L([0.75, 0], [0.75, 6]),
      L([0.32, 6], [1.25, 6]), L([0.32, 0], [1.25, 0]),
      L([0.75, 6], [3.85, 6]), L([3.85, 6], [3.85, 5.10]),
      L([0.75, 0], [3.85, 0]), L([3.85, 0], [3.85, 0.90]),
      L([0.75, 3.10], [3.15, 3.10]), L([3.15, 3.10], [3.15, 2.45]),
    ] },
    t: { w: 2.95, strokes: [
      L([1.20, 0.80], [1.20, 5.00], [1.40, 5.70], [2.35, 5.92]),
      L([0.15, 4.10], [2.60, 4.10]),
      L([0.35, 0.05], [1.95, 0.05], [2.10, 0.60]),
    ] },
    h: { w: 4.00, strokes: [
      L([0.60, 0], [0.60, 6]), L([0.18, 6], [1.02, 6]), L([0.05, 0], [1.08, 0]),
      L([0.60, 3.25], [1.05, 3.98], [1.85, 4.30], [2.65, 4.05], [3.22, 3.55], [3.40, 2.75], [3.42, 0]),
      L([2.78, 0], [3.78, 0]),
    ] },
    i: { w: 1.15, strokes: [
      L([0.60, 0], [0.60, 4.20]), L([0.18, 4.20], [1.02, 4.20]), L([0.08, 0], [1.12, 0]),
      L([0.60, 5.20], [0.60, 5.88]),
    ] },
    o: { w: 4.20, strokes: [ell(2.10, 2.10, 1.58, 2.12)] },
    p: { w: 4.20, strokes: [
      L([0.60, 4.20], [0.60, -1.90]), L([0.18, 4.20], [1.02, 4.20]), L([0.05, -1.90], [1.10, -1.90]),
      ell(2.16, 2.10, 1.55, 2.08),
    ] },
    a: { w: 4.15, strokes: [
      L([0.62, 3.78], [0.98, 4.18], [1.72, 4.32], [2.62, 4.20], [3.32, 3.80], [3.50, 3.10], [3.50, 0]),
      L([2.85, 0], [3.88, 0]),
      ell(1.95, 1.58, 1.52, 1.58),
    ] },
    n: { w: 4.00, strokes: [
      L([0.60, 0], [0.60, 4.20]), L([0.18, 4.20], [1.02, 4.20]), L([0.05, 0], [1.08, 0]),
      L([0.60, 3.25], [1.05, 3.98], [1.85, 4.30], [2.65, 4.05], [3.22, 3.55], [3.40, 2.75], [3.42, 0]),
      L([2.78, 0], [3.78, 0]),
    ] },
    S: { w: 3.9, strokes: [[[3.45, 5.10], [2.90, 5.78], [1.95, 6.02], [1.05, 5.80], [0.55, 5.10], [0.65, 4.30], [1.45, 3.55], [2.60, 2.80], [3.25, 2.00], [3.35, 1.20], [2.85, 0.40], [1.95, 0.05], [1.05, 0.15], [0.40, 0.75]]] },
    k: { w: 3.55, strokes: [[[0.55, 0], [0.55, 6]], [[0.15, 6], [1.00, 6]], [[0.05, 0], [1.05, 0]], [[3.30, 4.20], [0.90, 2.25]], [[1.40, 2.72], [3.40, -0.05]]] },
    y: { w: 3.55, strokes: [[[0.15, 4.20], [1.80, 0.25]], [[3.40, 4.20], [0.65, -1.90]]] },
    T: { w: 4.05, strokes: [[[0.10, 6], [3.95, 6]], [[0.10, 6], [0.10, 5.10]], [[3.95, 6], [3.95, 5.10]], [[2.02, 6], [2.02, 0]], [[1.55, 0], [2.50, 0]]] },
    e: { w: 3.85, strokes: [[[0.40, 2.15], [3.45, 2.15], [3.35, 3.10], [2.85, 3.95], [2.00, 4.30], [1.15, 4.15], [0.55, 3.45], [0.35, 2.25], [0.55, 1.15], [1.20, 0.40], [2.10, 0.10], [2.90, 0.30], [3.35, 0.90]]] },
    m: { w: 5.35, strokes: [[[0.60, 0], [0.60, 4.20]], [[0.18, 4.20], [1.02, 4.20]], [[0.05, 0], [1.08, 0]], [[0.60, 3.25], [1.05, 3.95], [1.62, 4.30], [2.20, 4.08], [2.60, 3.50], [2.68, 2.80], [2.68, 0]], [[2.68, 3.25], [3.13, 3.95], [3.70, 4.30], [4.28, 4.08], [4.68, 3.50], [4.76, 2.80], [4.76, 0]], [[4.18, 0], [5.18, 0]]] },
  };
})();

// Draws text on the fuselage side above the window line. On the left side the text
// reads nose to tail; on the right side it is mirrored in z so it reads correctly.
function drawSideText(mesh, text, side, zStart, yCenter, height, mat) {
  const s = height / 6;
  const pitch = (4 + 2.3) * s;
  const hw = Math.max(0.012, 0.105 * height);
  const dir = side > 0 ? -1 : 1;
  // Project short ribbon sections onto the fuselage. Long flat quads bridge the
  // curved skin and get hidden by the hull, which breaks large letters into dots.
  const off = 0.065;
  let cursor = zStart;
  for (const ch of text) {
    const strokes = STROKE_FONT[ch] || [];
    for (const line of strokes) {
      for (let i = 0; i + 1 < line.length; i++) {
        const za = cursor + dir * line[i][0] * s, zb = cursor + dir * line[i + 1][0] * s;
        const ya = yCenter - 3 * s + line[i][1] * s, yb = yCenter - 3 * s + line[i + 1][1] * s;
        const dz = zb - za, dy = yb - ya;
        const l = Math.hypot(dz, dy);
        if (l < 1e-6) continue;
        const nz = (-dy / l) * hw, ny = (dz / l) * hw;
        const segments = Math.max(1, Math.ceil(l / 0.10));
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
      }
    }
    cursor += dir * pitch;
  }
}

// Draws a mixed-case title centred on zCenter. The font uses a 6-unit cap height,
// a 4.2-unit x-height and red-paint ribbon strokes that follow the fuselage skin.
function drawLettering(mesh, text, side, zCenter, baselineY, capHeight, mat, tracking = 1.25) {
  const glyphs = [];
  let units = 0;
  for (const ch of text) {
    const g = TITLE_GLYPHS[ch] || TITLE_GLYPHS[' '];
    glyphs.push(g);
    units += g.w + tracking;
  }
  units -= tracking;
  const s = capHeight / 6;
  const dir = side > 0 ? -1 : 1;
  let cursor = zCenter - dir * units * s * 0.5;
  const hw = Math.max(0.015, 0.078 * capHeight); // bold wordmark stroke half-width
  const off = 0.065;
  // Thick paint ribbon along one stroke segment, wrapped onto the fuselage skin.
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
  // Paint disc that closes the corner where two ribbons meet.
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
        const za = cursor + dir * line[i][0] * s, zb = cursor + dir * line[i + 1][0] * s;
        const ya = baselineY + line[i][1] * s, yb = baselineY + line[i + 1][1] * s;
        ribbon(za, ya, zb, yb);
        if (i + 2 < line.length) joint(zb, yb);
      }
    }
    cursor += dir * (g.w + tracking) * s;
  }
}

// Small two-tone gold/green emblem on the forward nose below the flight deck.
function drawFuselageBadge(mesh, side, zc, yc, r, matOuter, matInner) {
  const n = 20;
  const ring = (radius, off) => {
    const pts = [];
    for (let i = 0; i < n; i++) {
      const a = (Math.PI * 2 * i) / n;
      pts.push(fuseAtZY(zc + Math.cos(a) * radius, yc + Math.sin(a) * radius, side, off));
    }
    return pts;
  };
  const nrm = fuseNormal(zc, fuseAngleForY(zc, yc, side));
  const outer = ring(r, 0.030);
  mesh.fan(fuseAtZY(zc, yc, side, 0.032), outer.concat([outer[0]]), matOuter, nrm);
  const inner = ring(r * 0.62, 0.038);
  mesh.fan(fuseAtZY(zc, yc, side, 0.040), inner.concat([inner[0]]), matInner, nrm);
}

// Point on the fin surface at height y and station z, with an offset along the normal.
function finPoint(y, z, side, off) {
  const k = finAt(y);
  const chord = k.zTE - k.zLE;
  const u = clamp((z - k.zLE) / Math.max(0.3, chord), 0, 1);
  const te = 0.070 * Math.pow(smoothstep(0.86, 1.0, u), 1.4);
  return [side * (airfoilY(u, k.ht) + te + off), y, z];
}

// One tapered tail ribbon laid over the fin side as a smooth raised strip.
// The centre path is a cubic Bezier in (z, y) fin coordinates.
function drawFinSwoosh(mesh, side, p0, p1, p2, p3, maxWidth, mat) {
  const N = 36;
  const off = 0.028;
  const out = [side, 0, 0];
  const p0z = p0[0], p0y = p0[1];
  const center = (t) => {
    const u = 1 - t;
    const b0 = u * u * u, b1 = 3 * u * u * t, b2 = 3 * u * t * t, b3 = t * t * t;
    return [b0 * p0z + b1 * p1[0] + b2 * p2[0] + b3 * p3[0],
            b0 * p0y + b1 * p1[1] + b2 * p2[1] + b3 * p3[1]];
  };
  const left = [], right = [];
  for (let i = 0; i <= N; i++) {
    const t = i / N;
    const p = center(t), pa = center(Math.max(0, t - 0.01)), pb = center(Math.min(1, t + 0.01));
    let dz = pb[0] - pa[0], dy = pb[1] - pa[1];
    const l = Math.hypot(dz, dy) || 1;
    dz /= l; dy /= l;
    const nz = -dy, ny = dz;
    // Leaf-shaped profile: pointed at the root, full in the middle, rounded at the tip.
    let wf = smoothstep(0.0, 0.30, t);
    if (t > 0.88) { const q = (t - 0.88) / 0.12; wf *= Math.sqrt(Math.max(0, 1 - q * q)); }
    const w = 0.5 * maxWidth * wf;
    left.push(finPoint(p[1] + ny * w, p[0] + nz * w, side, off));
    right.push(finPoint(p[1] - ny * w, p[0] - nz * w, side, off));
  }
  for (let i = 0; i < N; i++) {
    mesh.triOut(left[i], left[i + 1], right[i + 1], mat, out);
    mesh.triOut(left[i], right[i + 1], right[i], mat, out);
  }
}

// Ethiopian fin artwork: three fanning swooshes (green over yellow over red) on
// the white fin. Roots sit together at the fin base; tips spread to the trailing edge.
function drawFinSwooshes(mesh, side) {
  if (LIV.style !== 'ethiopian') return;
  drawFinSwoosh(mesh, side, [12.10, 2.15], [14.30, 3.95], [16.90, 6.00], [18.68, 8.42], 1.02, 'SkinGreen');
  drawFinSwoosh(mesh, side, [12.85, 2.10], [14.80, 3.15], [16.70, 4.85], [17.88, 5.82], 0.92, 'SkinYellow');
  drawFinSwoosh(mesh, side, [13.50, 2.05], [14.85, 2.35], [16.20, 3.05], [17.05, 3.48], 0.80, 'SkinRed');
}

// Original roundel: white disc with three slanted green / yellow / red bands.
function drawFinRoundel(mesh, side, cy, cz, r) {
  const n = 30;
  const out = [side, 0, 0];
  const pts = [];
  for (let i = 0; i < n; i++) {
    const a = (Math.PI * 2 * i) / n;
    pts.push(finPoint(cy + Math.sin(a) * r, cz + Math.cos(a) * r, side, 0.060));
  }
  mesh.fan(finPoint(cy, cz, side, 0.060), pts.concat([pts[0]]), 'SkinWhite', out);
  const band = (d, mat) => {
    const hw = 0.072, ang = rad(34);
    const dz = Math.cos(ang), dy = Math.sin(ang);
    const nz = -dy, ny = dz;
    const inner = r - 0.105;
    const half = Math.sqrt(Math.max(0.001, inner * inner - d * d)) - 0.015;
    const corners = [[-half, d - hw], [half, d - hw], [half, d + hw], [-half, d + hw]].map(([t, q]) =>
      finPoint(cy + t * dy + q * ny, cz + t * dz + q * nz, side, 0.076));
    mesh.triOut(corners[0], corners[1], corners[2], mat, out);
    mesh.triOut(corners[0], corners[2], corners[3], mat, out);
  };
  band(-0.205, 'SkinGreen');
  band(0.0, 'SkinYellow');
  band(0.205, 'SkinRed');
}

function buildLiveryArt(mesh) {
  if (LIV.style !== 'ethiopian') return;
  for (const side of [-1, 1]) {
    // Main airline title: bold crimson "Ethiopian" across the forward cabin from
    // just behind the forward door to the wing root leading edge, with the window
    // row passing behind the letters as on the real aircraft.
    drawLettering(mesh, 'Ethiopian', side, -9.15, -0.10, 1.40, 'SkinInk', 1.22);
    // Small alliance title above the aft window line, ahead of the rear door.
    drawLettering(mesh, 'SkyTeam', side, 8.40, 0.84, 0.22, 'SkinSkyTeam', 1.25);
    // Registration ET-APK on the aft fuselage just behind the rear passenger door.
    const reg = 'ET-APK';
    const rh = 0.30, rs = rh / 6, rLen = reg.length * (4 + 2.3) * rs;
    const rz0 = (side < 0) ? (14.80 - rLen * 0.5) : (14.80 + rLen * 0.5);
    drawSideText(mesh, reg, side, rz0, -0.06, rh, 'SkinReg');
    // Gold emblem low on the nose, below the flight-deck windows.
    drawFuselageBadge(mesh, side, -18.10, -0.58, 0.21, 'SkinYellow', 'SkinGreen');
    // Small emergency-exit stencils on the overwing exit doors
    for (const ez of [-0.92, -0.42]) {
      const eh = 0.105, es = eh / 6, eLen = 4 * (4 + 1.7) * es;
      const ez0 = (side < 0) ? (ez - eLen * 0.5) : (ez + eLen * 0.5);
      drawSideText(mesh, 'EXIT', side, ez0, 0.845, eh, 'SkinMarking');
    }
    // White fin with the three Ethiopian swooshes on both sides.
    drawFinSwooshes(mesh, side);
  }
}

// ---------------------------------------------------------------------------
// Materials and OBJ writer
// ---------------------------------------------------------------------------
const MATERIALS = {
  SkinWhite:  { kd: LIV.white.kd, ks: LIV.white.ks, ns: LIV.white.ns },
  SkinBlue:   { kd: LIV.blue.kd, ks: LIV.blue.ks, ns: LIV.blue.ns },
  SkinNavy:   { kd: LIV.navy.kd, ks: LIV.navy.ks, ns: LIV.navy.ns },
  SkinGreen:  { kd: LIV.green.kd, ks: LIV.green.ks, ns: LIV.green.ns },
  SkinRed:    { kd: LIV.red.kd, ks: LIV.red.ks, ns: LIV.red.ns },
  SkinYellow: { kd: LIV.yellow.kd, ks: LIV.yellow.ks, ns: LIV.yellow.ns },
  SkinInk:    { kd: LIV.ink.kd, ks: LIV.ink.ks, ns: LIV.ink.ns },
  SkinSkyTeam:{ kd: [0.110, 0.195, 0.400], ks: [0.30, 0.34, 0.44], ns: 64 },
  SkinReg:    { kd: [0.075, 0.088, 0.125], ks: [0.30, 0.32, 0.38], ns: 72 },
  CockpitFrame: { kd: [0.880, 0.892, 0.902], ks: [0.56, 0.58, 0.62], ns: 96 },
  SkinGrey:   { kd: [0.360, 0.390, 0.440], ks: [0.30, 0.32, 0.36], ns: 60 },
  SkinDark:   { kd: [0.115, 0.130, 0.160], ks: [0.55, 0.58, 0.62], ns: 80 },
  SkinSeam:   { kd: [0.665, 0.690, 0.725], ks: [0.42, 0.44, 0.48], ns: 70 },
  SkinMarking:{ kd: [0.780, 0.130, 0.100], ks: [0.50, 0.42, 0.40], ns: 64 },
  SkinSilver: { kd: [0.760, 0.780, 0.820], ks: [0.94, 0.95, 0.98], ns: 140 },
  SkinMetal:  { kd: [0.830, 0.845, 0.870], ks: [0.98, 0.985, 1.00], ns: 180 },
  SkinTitanium:{ kd: [0.400, 0.365, 0.330], ks: [0.88, 0.84, 0.78], ns: 128 },
  FanBlade:   { kd: [0.430, 0.475, 0.535], ks: [0.96, 0.97, 0.99], ns: 190 },
  FanBladeBright:{ kd: [0.650, 0.690, 0.750], ks: [0.98, 0.99, 1.00], ns: 220 },
  DarkMetal:  { kd: [0.240, 0.270, 0.320], ks: [0.90, 0.92, 0.96], ns: 138 },
  Radome:     { kd: [0.135, 0.145, 0.165], ks: [0.30, 0.32, 0.36], ns: 40 },
  CanopyGlass:{ kd: [0.014, 0.024, 0.042], ks: [0.10, 0.115, 0.145], ke: [0.032, 0.058, 0.100], ns: 64 },
  WindowGlass:{ kd: [0.045, 0.075, 0.120], ks: [0.96, 0.97, 1.00], ke: [0.005, 0.010, 0.020], ns: 210 },
  ExhaustGlow:{ kd: [0.085, 0.080, 0.075], ks: [0.22, 0.20, 0.18], ke: [0.060, 0.030, 0.015], ns: 40 },
  NavLightRed:{ kd: [0.92, 0.12, 0.10], ks: [0.60, 0.22, 0.20], ke: [0.62, 0.05, 0.04], ns: 72 },
  NavLightGreen:{ kd: [0.12, 0.92, 0.26], ks: [0.22, 0.60, 0.22], ke: [0.05, 0.62, 0.14], ns: 72 },
};

function writeObj(name, mesh, materials) {
  const lines = [];
  lines.push(`# Original procedural model: ${name} (project-owned, CC0)`);
  lines.push(`# Generated by tools/generate_b737_model.js  (livery: ${LIVERY_KEY})`);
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
  // Push in chunks: spreading tens of thousands of lines in one call can
  // overflow the call stack now that the mesh is denser.
  for (const chunk of [vLines, nLines, body]) {
    for (const l of chunk) lines.push(l);
  }
  fs.writeFileSync(path.join(OUT, name + '.obj'), lines.join('\n') + '\n');

  const mtl = ['# Original procedural materials for the Boeing 737-800 (project-owned, CC0)', ''];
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
  console.log(`${name} [livery: ${LIVERY_KEY}]: ${vCount} vertices, ${triCount} triangles, ${used.size} materials`);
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
writeObj('b737', mesh, MATERIALS);
