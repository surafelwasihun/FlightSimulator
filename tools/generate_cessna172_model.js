// Original procedural Cessna 172 Skyhawk exterior generator for FlightSimulator.
// License: CC0 / project-owned original geometry. No external assets are used.
// Generates models/cessna172.obj and models/cessna172.mtl.
// Local frame: +X right, +Y up, -Z forward (nose). Ground plane y = -1.32.
// Movable parts (propeller, flaps, ailerons, elevators, rudder, wheels, lamps) are
// attached and animated at run time (see AircraftSpec / AircraftPartLayout).
'use strict';

const fs = require('fs');
const path = require('path');
const OUT = path.resolve(__dirname, '..', 'models');

const rad = (d) => (d * Math.PI) / 180;
const lerp = (a, b, t) => a + (b - a) * t;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const len = (a) => Math.sqrt(dot(a, a));
const norm = (a) => { const l = len(a); return l > 1e-9 ? mul(a, 1 / l) : [0, 1, 0]; };
const sgnPow = (v, p) => Math.sign(v) * Math.pow(Math.abs(v), p);

// ---------------------------------------------------------------------------
// Mesh container: smooth lofts with explicit outward hints, flat panels, beams
// ---------------------------------------------------------------------------
class Mesh {
  constructor() { this.groups = new Map(); this.order = []; }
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
  triSmooth(a, b, c, mat, na, nb, nc) {
    const cr = cross(sub(b, a), sub(c, a));
    if (len(cr) < 1e-10) return;
    if (dot(cr, add(add(na, nb), nc)) >= 0) this._push({ a, b, c, na, nb, nc }, mat);
    else this._push({ a, b: c, c: b, na, nb: nc, nc: nb }, mat);
  }
  quad(a, b, c, d, mat) { this.flatTri(a, b, c, mat); this.flatTri(a, c, d, mat); }
  quadSmooth(a, b, c, d, na, nb, nc, nd, mat) {
    this.triSmooth(a, b, c, mat, na, nb, nc);
    this.triSmooth(a, c, d, mat, na, nc, nd);
  }
  // Smooth lofted grid [v][u]. opts.hint = expected outward normal of the first
  // face (metres); opts.autoOrient for convex bodies; opts.closedU (default true).
  loft(grid, matFn, opts = {}) {
    const closedU = opts.closedU !== false;
    const nv = grid.length, nu = grid[0].length;
    const uMax = closedU ? nu : nu - 1;
    let flip = !!opts.flip;
    if (opts.hint) {
      let n1 = null;
      outer: for (let v = 0; v < nv - 1; v++) for (let u = 0; u < uMax; u++) {
        const u1 = (u + 1) % nu;
        const c1 = cross(sub(grid[v][u1], grid[v][u]), sub(grid[v + 1][u1], grid[v][u]));
        if (len(c1) > 1e-10) { n1 = c1; break outer; }
      }
      if (n1 && dot(n1, opts.hint) < 0) flip = !flip;
    } else if (opts.autoOrient) {
      let c = [0, 0, 0], cnt = 0;
      for (const row of grid) for (const p of row) { c = add(c, p); cnt++; }
      c = mul(c, 1 / cnt);
      let score = 0;
      for (let v = 0; v < nv - 1; v++) for (let u = 0; u < uMax; u++) {
        const u1 = (u + 1) % nu;
        const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1];
        const n = cross(sub(p01, p00), sub(p11, p00));
        score += dot(n, sub(mul(add(add(p00, p01), p11), 1 / 3), c));
      }
      if (score < 0) flip = !flip;
    }
    if (opts.inward) flip = !flip;
    const nrm = Array.from({ length: nv }, () => Array.from({ length: nu }, () => [0, 0, 0]));
    const faces = [];
    for (let v = 0; v < nv - 1; v++) for (let u = 0; u < uMax; u++) {
      const u1 = (u + 1) % nu;
      const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1], p10 = grid[v + 1][u];
      let n1 = cross(sub(p01, p00), sub(p11, p00));
      let n2 = cross(sub(p11, p00), sub(p10, p00));
      if (flip) { n1 = mul(n1, -1); n2 = mul(n2, -1); }
      nrm[v][u] = add(nrm[v][u], n1); nrm[v][u1] = add(nrm[v][u1], n1); nrm[v + 1][u1] = add(nrm[v + 1][u1], n1);
      nrm[v][u] = add(nrm[v][u], n2); nrm[v + 1][u1] = add(nrm[v + 1][u1], n2); nrm[v + 1][u] = add(nrm[v + 1][u], n2);
      const center = mul(add(add(add(p00, p01), p11), p10), 0.25);
      faces.push({ v, u, u1, mat: typeof matFn === 'function' ? matFn(center, u, v) : matFn });
    }
    for (const row of nrm) for (let u = 0; u < nu; u++) row[u] = norm(row[u]);
    for (const f of faces) {
      const p00 = grid[f.v][f.u], p01 = grid[f.v][f.u1], p11 = grid[f.v + 1][f.u1], p10 = grid[f.v + 1][f.u];
      const n00 = nrm[f.v][f.u], n01 = nrm[f.v][f.u1], n11 = nrm[f.v + 1][f.u1], n10 = nrm[f.v + 1][f.u];
      // Keep the triangle winding consistent with the shading normals: when the
      // loft had to be flipped, reverse the vertex order so back-face culling
      // never hides the outer skin.
      if (flip) {
        this._push({ a: p00, b: p11, c: p01, na: n00, nb: n11, nc: n01 }, f.mat);
        this._push({ a: p00, b: p10, c: p11, na: n00, nb: n10, nc: n11 }, f.mat);
      } else {
        this._push({ a: p00, b: p01, c: p11, na: n00, nb: n01, nc: n11 }, f.mat);
        this._push({ a: p00, b: p11, c: p10, na: n00, nb: n11, nc: n10 }, f.mat);
      }
    }
  }
  box(center, half, mat) {
    const [cx, cy, cz] = center, [hx, hy, hz] = half;
    if (Array.isArray(hx)) {
      // oriented boxes are not used; keep plain axis-aligned boxes
    }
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
    const dir = sub(b, a); const L = len(dir);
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
  // Rounded tube between two points with end caps (smooth normals).
  tube(a, b, r0, r1, mat, segs = 10) {
    const dir = norm(sub(b, a)); const L = len(sub(b, a));
    const ref = Math.abs(dir[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
    const ex = norm(cross(ref, dir)); const ey = norm(cross(dir, ex));
    const rings = [];
    for (let s = 0; s <= 1; s++) {
      const c = add(a, mul(dir, L * s)); const r = lerp(r0, r1, s); const ring = [];
      for (let i = 0; i < segs; i++) { const ang = (Math.PI * 2 * i) / segs; ring.push(add(c, add(mul(ex, Math.cos(ang) * r), mul(ey, Math.sin(ang) * r)))); }
      rings.push(ring);
    }
    this.loft(rings, mat, { autoOrient: true, closedU: true });
    for (const [r, outDir] of [[rings[0], mul(dir, -1)], [rings[1], dir]]) {
      const c = mul(r.reduce((acc, p) => add(acc, p), [0, 0, 0]), 1 / segs);
      for (let i = 0; i < segs; i++) this.triOut(c, r[i], r[(i + 1) % segs], mat, outDir);
    }
  }
}

function writeObj(name, mesh, materials, generator) {
  const lines = [];
  lines.push(`# Original procedural model: ${name} (project-owned, CC0)`);
  lines.push(`# Generated by ${generator}`);
  lines.push(`mtllib ${name}.mtl`);
  let vCount = 0, nCount = 0, triCount = 0;
  const vIdx = new Map(), nIdx = new Map();
  const vLines = [], nLines = [], body = [];
  const keyOf = (p) => `${p[0].toFixed(4)},${p[1].toFixed(4)},${p[2].toFixed(4)}`;
  const getV = (p) => { const k = keyOf(p); if (vIdx.has(k)) return vIdx.get(k); vLines.push(`v ${p[0].toFixed(4)} ${p[1].toFixed(4)} ${p[2].toFixed(4)}`); vIdx.set(k, ++vCount); return vCount; };
  const getN = (n) => { const k = keyOf(n); if (nIdx.has(k)) return nIdx.get(k); nLines.push(`vn ${n[0].toFixed(4)} ${n[1].toFixed(4)} ${n[2].toFixed(4)}`); nIdx.set(k, ++nCount); return nCount; };
  for (const mat of mesh.order) {
    const tris = mesh.groups.get(mat);
    if (!tris || tris.length === 0) continue;
    body.push(`g ${mat}`); body.push(`usemtl ${mat}`);
    for (const t of tris) {
      const ia = getV(t.a), ib = getV(t.b), ic = getV(t.c);
      const na = getN(t.na), nb = getN(t.nb), nc = getN(t.nc);
      body.push(`f ${ia}//${na} ${ib}//${nb} ${ic}//${nc}`);
      triCount++;
    }
  }
  lines.push(...vLines, ...nLines, ...body);
  fs.writeFileSync(path.join(OUT, name + '.obj'), lines.join('\n') + '\n');
  const mtl = ['# Original procedural materials (project-owned)', ''];
  for (const [m, d] of Object.entries(materials)) {
    mtl.push(`newmtl ${m}`);
    mtl.push(`Ka ${(d.kd[0] * 0.2).toFixed(3)} ${(d.kd[1] * 0.2).toFixed(3)} ${(d.kd[2] * 0.2).toFixed(3)}`);
    mtl.push(`Kd ${d.kd.map((x) => x.toFixed(3)).join(' ')}`);
    mtl.push(`Ks ${(d.ks || [0.6, 0.62, 0.68]).map((x) => x.toFixed(3)).join(' ')}`);
    mtl.push(`Ke ${(d.ke || [0, 0, 0]).map((x) => x.toFixed(3)).join(' ')}`);
    mtl.push(`Ns ${(d.ns || 96).toFixed(1)}`);
    mtl.push('d 1.0'); mtl.push('');
  }
  fs.writeFileSync(path.join(OUT, name + '.mtl'), mtl.join('\n'));
  console.log(`${name}: ${vCount} vertices, ${triCount} triangles, ${mesh.order.length} materials`);
  for (const m of mesh.order) console.log(`  ${m}: ${mesh.groups.get(m).length} tris`);
}

// Material names understood by the aircraft shader:
// Skin* -> clearcoat paint (kind 9), DarkMetal -> brushed alloy (kind 1),
// CanopyGlass -> glass (kind 2), NavLightRed/Green -> lamp lens (kind 5),
// GasketRubber -> matte rubber / dark cavity (kind 18), ExhaustMetal -> heat-stained steel (kind 16).
// White, blue and navy paint have different gloss (Ns) for different roughness.
const MAT = {
  SkinWhite:      { kd: [0.935, 0.940, 0.945], ks: [0.70, 0.72, 0.76], ns: 110 },
  SkinNavy:       { kd: [0.022, 0.075, 0.225], ks: [0.58, 0.62, 0.70], ns: 84 },
  SkinAzure:      { kd: [0.075, 0.320, 0.660], ks: [0.58, 0.62, 0.70], ns: 84 },
  SkinSilver:     { kd: [0.790, 0.810, 0.840], ks: [0.75, 0.77, 0.82], ns: 120 },
  SkinGrey:       { kd: [0.420, 0.450, 0.490], ks: [0.45, 0.47, 0.52], ns: 64 },
  SkinDark:       { kd: [0.040, 0.045, 0.052], ks: [0.26, 0.28, 0.32], ns: 40 },
  SkinRed:        { kd: [0.620, 0.070, 0.060], ks: [0.62, 0.55, 0.55], ns: 96 },
  DarkMetal:      { kd: [0.300, 0.320, 0.350], ks: [0.90, 0.92, 0.96], ns: 150 },
  ExhaustMetal:   { kd: [0.095, 0.085, 0.075], ks: [0.42, 0.40, 0.38], ns: 48 },
  GasketRubber:   { kd: [0.055, 0.058, 0.062], ks: [0.10, 0.10, 0.11], ns: 18 },
  CabinGlass:     { kd: [0.050, 0.070, 0.090], ks: [0.95, 0.97, 1.0], ke: [0.004, 0.008, 0.012], ns: 240 },
  NavLightRed:    { kd: [0.800, 0.060, 0.045], ks: [0.95, 0.93, 0.93], ke: [0.030, 0.004, 0.003], ns: 220 },
  NavLightGreen:  { kd: [0.050, 0.700, 0.200], ks: [0.95, 0.93, 0.93], ke: [0.003, 0.035, 0.010], ns: 220 },
  NavLightWhite:  { kd: [0.900, 0.920, 0.950], ks: [0.95, 0.95, 0.97], ke: [0.020, 0.021, 0.024], ns: 230 },
};

// ---------------------------------------------------------------------------
// Fuselage stations: [z, halfWidth, topY, bottomY, superellipse exponent]
// ---------------------------------------------------------------------------
const STATIONS = [
  // Cowl: a wide, flat-sided rounded-rectangle section (not a bullet) with a gently
  // sloping deck so the nose bowl face is broad enough for two cooling inlets.
  [-4.360, 0.345, 0.330, -0.230, 3.2],
  [-4.335, 0.360, 0.350, -0.255, 3.4],
  [-4.285, 0.378, 0.382, -0.292, 3.6],
  [-4.200, 0.395, 0.415, -0.330, 3.8],
  [-4.090, 0.412, 0.450, -0.365, 4.0],
  [-3.950, 0.432, 0.482, -0.395, 4.2],
  [-3.800, 0.448, 0.510, -0.422, 4.35],
  [-3.640, 0.464, 0.535, -0.445, 4.5],
  [-3.480, 0.478, 0.556, -0.464, 4.65],
  [-3.320, 0.492, 0.574, -0.480, 4.8],
  [-3.160, 0.506, 0.588, -0.494, 4.95],
  [-3.060, 0.516, 0.596, -0.504, 5.0],
  [-2.980, 0.528, 0.602, -0.512, 5.0],
  [-2.850, 0.550, 0.612, -0.542, 4.8],
  [-2.770, 0.570, 0.622, -0.558, 5.0],
  [-2.680, 0.596, 0.672, -0.576, 5.0],
  [-2.590, 0.620, 0.748, -0.594, 5.0],
  [-2.500, 0.636, 0.822, -0.610, 5.0],
  [-2.420, 0.646, 0.882, -0.622, 5.0],
  [-2.340, 0.652, 0.928, -0.632, 5.0],
  [-2.240, 0.655, 0.949, -0.640, 5.0],
  [-2.100, 0.655, 0.955, -0.645, 5.0],
  [-1.850, 0.655, 0.955, -0.645, 5.0],
  [-1.300, 0.655, 0.955, -0.645, 5.0],
  [-0.450, 0.655, 0.955, -0.645, 5.0],
  [ 0.300, 0.650, 0.952, -0.640, 5.0],
  [ 0.720, 0.615, 0.938, -0.612, 4.8],
  [ 1.100, 0.555, 0.912, -0.556, 4.4],
  [ 1.550, 0.480, 0.878, -0.468, 4.0],
  [ 2.000, 0.405, 0.842, -0.344, 3.6],
  [ 2.500, 0.320, 0.807, -0.180, 3.2],
  [ 3.000, 0.240, 0.786,  0.010, 2.9],
  [ 3.500, 0.180, 0.771,  0.222, 2.6],
  [ 3.950, 0.122, 0.755,  0.412, 2.4],
  [ 4.200, 0.074, 0.742,  0.512, 2.2],
  [ 4.262, 0.042, 0.733,  0.572, 2.0],
];

// Finer station list (midpoints inserted) for a smooth paint boundary and silhouette.
const STATIONS_FINE = (() => {
  const out = [];
  for (let i = 0; i + 1 < STATIONS.length; i++) {
    const a = STATIONS[i], b = STATIONS[i + 1];
    out.push(a);
    out.push([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2, (a[3] + b[3]) / 2, (a[4] + b[4]) / 2]);
  }
  out.push(STATIONS[STATIONS.length - 1]);
  return out;
})();

function fuseAt(z) {
  let i = 0;
  while (i < STATIONS.length - 2 && z > STATIONS[i + 1][0]) i++;
  const s0 = STATIONS[i], s1 = STATIONS[i + 1];
  const t = clamp((z - s0[0]) / Math.max(1e-6, s1[0] - s0[0]), 0, 1);
  const top = lerp(s0[2], s1[2], t), bot = lerp(s0[3], s1[3], t);
  return { w: lerp(s0[1], s1[1], t), top, bot, n: lerp(s0[4], s1[4], t), yc: (top + bot) * 0.5, h: (top - bot) * 0.5 };
}

// Point on the fuselage skin at angle a (0 = +X right side, pi/2 = up), offset outward.
function fusePoint(z, a, off = 0) {
  const s = fuseAt(z); const p = 2 / s.n;
  const c = Math.cos(a), sn = Math.sin(a);
  const ex = sgnPow(c, p), ey = sgnPow(sn, p);
  const x = s.w * ex, y = s.yc + s.h * ey;
  if (off === 0) return [x, y, z];
  const gx = Math.sign(ex) * Math.pow(Math.abs(ex), s.n - 1) / Math.max(0.05, s.w);
  const gy = Math.sign(ey) * Math.pow(Math.abs(ey), s.n - 1) / Math.max(0.05, s.h);
  const nn = norm([gx, gy, 0]);
  return [x + nn[0] * off, y + nn[1] * off, z];
}

function sideAngle(z, y, side) {
  const s = fuseAt(z);
  const sy = clamp((y - s.yc) / s.h, -0.9995, 0.9995);
  const sinA = Math.sign(sy) * Math.pow(Math.abs(sy), s.n * 0.5);
  const cosA = Math.sqrt(Math.max(0, 1 - sinA * sinA));
  return Math.atan2(sinA, side * cosA);
}
function fuseAtY(z, y, side, off = 0) { return fusePoint(z, sideAngle(z, y, side), off); }
function fuseNormalAtY(z, y, side) {
  const a = sideAngle(z, y, side);
  const s = fuseAt(z); const p = 2 / s.n;
  const ex = sgnPow(Math.cos(a), p), ey = sgnPow(Math.sin(a), p);
  const gx = Math.sign(ex) * Math.pow(Math.abs(ex), s.n - 1) / Math.max(0.05, s.w);
  const gy = Math.sign(ey) * Math.pow(Math.abs(ey), s.n - 1) / Math.max(0.05, s.h);
  return norm([gx, gy, 0]);
}
// Map a (z, y, off) side patch point to the skin with normal: { p, n }.
function sideMap(side) {
  return (z, y, off) => ({ p: fuseAtY(z, y, side, off), n: fuseNormalAtY(z, y, side) });
}
// Map an (x, z, off) top patch point to the upper skin (windshield area).
function topMap() {
  return (x, z, off) => {
    const s = fuseAt(z);
    const ratio = clamp(x / s.w, -0.9995, 0.9995);
    const cosA = Math.sign(ratio) * Math.pow(Math.abs(ratio), s.n * 0.5);
    const a = Math.atan2(Math.sqrt(Math.max(0, 1 - cosA * cosA)), cosA);
    const p = fusePoint(z, a, off);
    const p2 = fusePoint(z, a, off + 0.05);
    return { p, n: norm(sub(p2, p)) };
  };
}

// ---------------------------------------------------------------------------
// Livery: white body, medium-blue belly sweeping up to the tail, navy stripe
// ---------------------------------------------------------------------------
const BELLY = [
  [-4.36, -0.145], [-4.00, -0.190], [-3.60, -0.235], [-3.16, -0.275], [-2.70, -0.300],
  [-1.00, -0.275], [0.50, -0.255], [1.00, -0.150], [1.45, 0.020], [2.20, 0.245],
  [3.00, 0.455], [3.80, 0.612], [4.40, 0.668],
];
function bellyY(z) {
  if (z <= BELLY[0][0]) return BELLY[0][1];
  for (let i = 0; i + 1 < BELLY.length; i++) {
    if (z <= BELLY[i + 1][0]) return lerp(BELLY[i][1], BELLY[i + 1][1], (z - BELLY[i][0]) / (BELLY[i + 1][0] - BELLY[i][0]));
  }
  return BELLY[BELLY.length - 1][1];
}
function liveryMat(c) {
  const yb = bellyY(c[2]);
  if (c[1] < yb) return 'SkinNavy';
  return 'SkinWhite';
}

function mapSide(side) {
  return (z, y, off, nOut) => {
    const p = fuseAtY(z, y, side, off);
    if (nOut) { const n = fuseNormalAtY(z, y, side); nOut[0] = n[0]; nOut[1] = n[1]; nOut[2] = n[2]; }
    return p;
  };
}
function mapTop() {
  const inner = topMap();
  return (x, z, off, nOut) => {
    const r = inner(x, z, off);
    if (nOut) { nOut[0] = r.n[0]; nOut[1] = r.n[1]; nOut[2] = r.n[2]; }
    return r.p;
  };
}

// Accent band that follows the belly paint line up and over the tail cone.
function sweepBand(mesh, o0, o1, mat, off = 0.0045) {
  for (const side of [-1, 1]) {
    const map = mapSide(side);
    let prev = null;
    for (let z = -4.335; z <= 4.252; z += 0.035) {
      const top = fuseAt(z).top, bot = fuseAt(z).bot;
      let y0 = Math.max(bellyY(z) + o0, bot + 0.004);
      const y1 = Math.min(bellyY(z) + o1, top - 0.016);
      if (y0 > top - 0.030 || y1 <= y0 + 0.004) { prev = null; continue; }
      const n0 = [0, 0, 0], n1 = [0, 0, 0];
      const p0 = map(z, y0, off, n0), p1 = map(z, y1, off, n1);
      if (prev) mesh.quadSmooth(prev.p0, p0, p1, prev.p1, prev.n0, n0, n1, prev.n1, mat);
      prev = { p0, p1, n0: [n0[0], n0[1], n0[2]], n1: [n1[0], n1[1], n1[2]] };
    }
  }
}

// Modern Skyhawk accent: navy belly, azure band and navy pinstripe above it.
function buildBands(mesh) {
  sweepBand(mesh, 0.000, 0.055, 'SkinAzure');
  sweepBand(mesh, 0.082, 0.100, 'SkinNavy');
}

// ---------------------------------------------------------------------------
// Stroke font and registration / title markings
// ---------------------------------------------------------------------------
// Glyphs on a 4-unit tall box: [x, y] with y=0 baseline, y=4 cap height; w = advance.
const FONT = {
  ' ': { w: 1.6, strokes: [] },
  'N': { w: 3.6, strokes: [[[0.4, 0], [0.4, 4]], [[0.4, 4], [3.2, 0]], [[3.2, 0], [3.2, 4]]] },
  '1': { w: 2.4, strokes: [[[0.35, 2.9], [1.2, 4], [1.2, 0]], [[0.2, 0], [2.2, 0]]] },
  '7': { w: 3.2, strokes: [[[0.2, 4], [3.0, 4], [1.3, 0]]] },
  '2': { w: 3.4, strokes: [[[0.3, 3.35], [0.75, 3.95], [1.6, 4], [2.5, 4], [3.0, 3.55], [3.05, 2.75], [2.6, 2.1], [0.25, 0], [3.1, 0]]] },
  'S': { w: 3.3, strokes: [[[3.0, 3.4], [2.55, 3.95], [1.65, 4], [0.8, 3.95], [0.35, 3.45], [0.35, 2.75], [0.85, 2.25], [2.0, 1.95], [2.75, 1.55], [3.05, 0.95], [2.9, 0.4], [2.3, 0.05], [1.4, 0], [0.6, 0.1], [0.25, 0.65]]] },
  'K': { w: 3.3, strokes: [[[0.4, 0], [0.4, 4]], [[3.0, 4], [0.45, 1.95]], [[1.35, 2.65], [3.1, 0]]] },
  'C': { w: 3.3, strokes: [[[3.05, 3.25], [2.6, 3.85], [1.75, 4], [1.0, 3.9], [0.45, 3.3], [0.3, 2.3], [0.3, 1.7], [0.45, 0.7], [1.0, 0.1], [1.75, 0], [2.6, 0.15], [3.05, 0.75]]] },
  'E': { w: 3.0, strokes: [[[2.8, 4], [0.45, 4], [0.45, 0], [2.8, 0]], [[0.45, 2.05], [2.3, 2.05]]] },
  'A': { w: 3.4, strokes: [[[0.2, 0], [1.7, 4], [3.2, 0]], [[0.75, 1.3], [2.65, 1.3]]] },
  'Y': { w: 3.3, strokes: [[[0.25, 4], [1.65, 2.05], [3.05, 4]], [[1.65, 2.05], [1.65, 0]]] },
  'H': { w: 3.4, strokes: [[[0.4, 0], [0.4, 4]], [[3.0, 0], [3.0, 4]], [[0.4, 2.05], [3.0, 2.05]]] },
  'W': { w: 4.5, strokes: [[[0.15, 4], [1.15, 0], [2.25, 2.85], [3.35, 0], [4.35, 4]]] },
};
function wordAdvance(text, s, tracking) {
  let adv = 0;
  for (const ch of text) adv += ((FONT[ch] || FONT[' ']).w + tracking) * s;
  return adv - tracking * s;
}

// Paints text onto a curved surface. mapPt(z, y, off, nOut) returns the 3D point.
// Left side (side = -1) reads nose to tail; right side reads tail to nose.
function drawWord(mesh, text, side, zCenter, baseY, H, mat, mapPt, opts = {}) {
  const tracking = opts.tracking === undefined ? 0.85 : opts.tracking;
  const hwK = opts.hw === undefined ? 0.088 : opts.hw;
  const off = opts.off === undefined ? 0.011 : opts.off;
  const s = H / 4, hw = hwK * H;
  const total = wordAdvance(text, s, tracking);
  const zDir = side > 0 ? -1 : 1;
  const z0 = zCenter - zDir * total / 2;
  const ribbon = (za, ya, zb, yb) => {
    const dz = zb - za, dy = yb - ya;
    const L = Math.hypot(dz, dy);
    if (L < 1e-6) return;
    const pz = (-dy / L) * hw, py = (dz / L) * hw;
    const steps = Math.max(1, Math.ceil(L / 0.055));
    for (let j = 0; j < steps; j++) {
      const t0 = j / steps, t1 = (j + 1) / steps;
      const n0 = [0, 0, 0], n1 = [0, 0, 0], n2 = [0, 0, 0], n3 = [0, 0, 0];
      const p0 = mapPt(za + dz * t0 + pz, ya + dy * t0 + py, off, n0);
      const p1 = mapPt(za + dz * t1 + pz, ya + dy * t1 + py, off, n1);
      const p2 = mapPt(za + dz * t1 - pz, ya + dy * t1 - py, off, n2);
      const p3 = mapPt(za + dz * t0 - pz, ya + dy * t0 - py, off, n3);
      mesh.quadSmooth(p0, p1, p2, p3, n0, n1, n2, n3, mat);
    }
  };
  const joint = (z, y) => {
    const n = [0, 0, 0];
    const c = mapPt(z, y, off, n);
    const ring = [];
    for (let i = 0; i < 8; i++) { const a = Math.PI * 2 * i / 8; ring.push(mapPt(z + Math.cos(a) * hw, y + Math.sin(a) * hw, off)); }
    for (let i = 0; i < 8; i++) mesh.triSmooth(c, ring[i], ring[(i + 1) % 8], mat, n, n, n);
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

// Navy wing registration on the left wing top (reads from above, nose up).
function drawWingWord(mesh, text, xStart, zTop, H, mat, off = 0.007) {
  const s = H / 4, tracking = 0.9, hw = 0.080 * H;
  const pt = (x, z) => [x, wingSurfY(x, z, true) + off, z];
  const joint = (ax, az) => {
    const c = pt(ax, az); const ring = [];
    for (let k = 0; k < 8; k++) { const a = Math.PI * 2 * k / 8; ring.push(pt(ax + Math.cos(a) * hw, az + Math.sin(a) * hw)); }
    for (let k = 0; k < 8; k++) mesh.triOut(c, ring[k], ring[(k + 1) % 8], mat, [0, 1, 0]);
  };
  let cursor = 0;
  for (const ch of text) {
    const g = FONT[ch] || FONT[' '];
    for (const line of g.strokes) {
      for (let i = 0; i + 1 < line.length; i++) {
        const p0 = line[i], p1 = line[i + 1];
        const ax = xStart + cursor + p0[0] * s, az = zTop + (4 - p0[1]) * s;
        const bx = xStart + cursor + p1[0] * s, bz = zTop + (4 - p1[1]) * s;
        const dx = bx - ax, dz = bz - az, L = Math.hypot(dx, dz);
        if (L < 1e-6) continue;
        const nx = (-dz / L) * hw, nz = (dx / L) * hw;
        const steps = Math.max(1, Math.ceil(L / 0.05));
        for (let j = 0; j < steps; j++) {
          const t0 = j / steps, t1 = (j + 1) / steps;
          const q0 = pt(ax + dx * t0 + nx, az + dz * t0 + nz), q1 = pt(ax + dx * t1 + nx, az + dz * t1 + nz);
          const q2 = pt(ax + dx * t1 - nx, az + dz * t1 - nz), q3 = pt(ax + dx * t0 - nx, az + dz * t0 - nz);
          mesh.triOut(q0, q1, q2, mat, [0, 1, 0]);
          mesh.triOut(q0, q2, q3, mat, [0, 1, 0]);
        }
        joint(ax, az);
        joint(bx, bz);
      }
    }
    cursor += (g.w + tracking) * s;
  }
}

// Thin seam line drawn on the fuselage side (door outlines, panel joints).
function sideLine(mesh, side, z0, y0, z1, y1, halfWidth, mat, off = 0.008) {
  const lenZ = z1 - z0, lenY = y1 - y0;
  const l = Math.hypot(lenZ, lenY);
  if (l < 1e-6) return;
  const nz = (-lenY / l) * halfWidth, ny = (lenZ / l) * halfWidth;
  const q = [[z0 + nz, y0 + ny], [z1 + nz, y1 + ny], [z1 - nz, y1 - ny], [z0 - nz, y0 - ny]]
    .map(([z, y]) => fuseAtY(z, y, side, off));
  const nrm = fuseNormalAtY((z0 + z1) * 0.5, (y0 + y1) * 0.5, side);
  mesh.triOut(q[0], q[1], q[2], mat, nrm);
  mesh.triOut(q[0], q[2], q[3], mat, nrm);
}

// Polyline mapped onto the fuselage side (curved seam on the rounded cowl).
function sideCurve(mesh, side, pts, halfWidth, mat, off = 0.008) {
  for (let i = 0; i + 1 < pts.length; i++) {
    sideLine(mesh, side, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], halfWidth, mat, off);
  }
}

// Fine rivet / screw dot (5-sided fan) on a skin point with normal n.
function rivet(mesh, p, n, r, mat) { skinDot(mesh, p, n, r, mat, 5); }
function surfNormal(z, a) { return norm(sub(fusePoint(z, a, 0.02), fusePoint(z, a, 0))); }
// Circumferential panel seam around the fuselage, from the stripe up and around the roof.
function ringSeam(mesh, z, halfWidth, mat, off = 0.0045) {
  const a0 = sideAngle(z, bellyY(z) + 0.132, 1);
  const N = 28;
  for (let i = 0; i < N; i++) {
    const aa = lerp(a0, Math.PI - a0, i / N), ab = lerp(a0, Math.PI - a0, (i + 1) / N);
    const pA0 = fusePoint(z - halfWidth, aa, off), pA1 = fusePoint(z - halfWidth, ab, off);
    const pB0 = fusePoint(z + halfWidth, aa, off), pB1 = fusePoint(z + halfWidth, ab, off);
    mesh.quadSmooth(pA0, pA1, pB1, pB0, surfNormal(z, aa), surfNormal(z, ab), surfNormal(z, ab), surfNormal(z, aa), mat);
  }
}
// Inspection plate that follows the curved wing underside (fan with local surface normals).
function wingDisc(mesh, xc, zc, r, mat, off = 0.003, segs = 14) {
  const surf = (x, z) => wingSurfY(x, z, false) - off;
  const nrmAt = (x, z) => {
    const e = 0.02;
    const dx = wingSurfY(x + e, z, false) - wingSurfY(x - e, z, false);
    const dz = wingSurfY(x, z + e, false) - wingSurfY(x, z - e, false);
    return norm([dx / (2 * e), -1, dz / (2 * e)]);
  };
  const c = [xc, surf(xc, zc), zc]; const cn = nrmAt(xc, zc);
  const ring = [];
  for (let i = 0; i < segs; i++) {
    const a = (Math.PI * 2 * i) / segs; const x = xc + Math.cos(a) * r, z = zc + Math.sin(a) * r;
    ring.push({ p: [x, surf(x, z), z], n: nrmAt(x, z) });
  }
  for (let i = 0; i < segs; i++) {
    const j = (i + 1) % segs;
    mesh.triSmooth(c, ring[i].p, ring[j].p, mat, cn, ring[i].n, ring[j].n);
  }
}
// Round inspection plate on the curved fuselage side (tiny fan that follows the skin).
function sideDisc(mesh, side, zc, yc, r, mat, off = 0.003, segs = 12) {
  const c = fuseAtY(zc, yc, side, off); const n = fuseNormalAtY(zc, yc, side);
  const ring = [];
  for (let i = 0; i < segs; i++) {
    const a = (Math.PI * 2 * i) / segs; const z = zc + Math.cos(a) * r, y = yc + Math.sin(a) * r;
    ring.push({ p: fuseAtY(z, y, side, off + 0.001), n: fuseNormalAtY(z, y, side) });
  }
  for (let i = 0; i < segs; i++) {
    const j = (i + 1) % segs;
    mesh.triSmooth(c, ring[i].p, ring[j].p, mat, n, ring[i].n, ring[j].n);
  }
}

// Rounded corner polygon from a list of corner points (quadratic corner arcs).
function roundedPoly(pts, r, seg = 4) {
  const out = []; const n = pts.length;
  for (let i = 0; i < n; i++) {
    const P = pts[i], A = pts[(i + n - 1) % n], B = pts[(i + 1) % n];
    const da = [A[0] - P[0], A[1] - P[1]], db = [B[0] - P[0], B[1] - P[1]];
    const la = Math.hypot(da[0], da[1]) || 1, lb = Math.hypot(db[0], db[1]) || 1;
    const ra = Math.min(r, la * 0.45), rb = Math.min(r, lb * 0.45);
    const p0 = [P[0] + (da[0] / la) * ra, P[1] + (da[1] / la) * ra];
    const p1 = [P[0] + (db[0] / lb) * rb, P[1] + (db[1] / lb) * rb];
    for (let k = 0; k <= seg; k++) {
      const t = k / seg, u = 1 - t;
      out.push([u * u * p0[0] + 2 * u * t * P[0] + t * t * p1[0], u * u * p0[1] + 2 * u * t * P[1] + t * t * p1[1]]);
    }
  }
  return out;
}
function polyCentroid(pts) {
  let cx = 0, cy = 0; for (const p of pts) { cx += p[0]; cy += p[1]; }
  return [cx / pts.length, cy / pts.length];
}
// Loop helpers for glazing and raised seams (parameter space polygons).
function resampleLoop(pts, maxLen) {
  const out = [];
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i], b = pts[(i + 1) % pts.length];
    const n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / maxLen));
    for (let k = 0; k < n; k++) {
      const q = [a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n];
      const last = out[out.length - 1];
      if (!last || Math.hypot(q[0] - last[0], q[1] - last[1]) > 1e-5) out.push(q);
    }
  }
  return out;
}
function loopOffset(pts, d) {
  const n = pts.length; let area = 0;
  for (let i = 0; i < n; i++) { const a = pts[i], b = pts[(i + 1) % n]; area += a[0] * b[1] - b[0] * a[1]; }
  const sg = area > 0 ? 1 : -1;
  const out = [];
  for (let i = 0; i < n; i++) {
    const p = pts[(i + n - 1) % n], c = pts[i], q = pts[(i + 1) % n];
    let e1 = [c[0] - p[0], c[1] - p[1]], e2 = [q[0] - c[0], q[1] - c[1]];
    const l1 = Math.hypot(e1[0], e1[1]) || 1, l2 = Math.hypot(e2[0], e2[1]) || 1;
    e1 = [e1[0] / l1, e1[1] / l1]; e2 = [e2[0] / l2, e2[1] / l2];
    let nx = e1[1] + e2[1], ny = -(e1[0] + e2[0]);
    const nl = Math.hypot(nx, ny);
    if (nl < 1e-6) { out.push([c[0], c[1]]); continue; }
    nx /= nl; ny /= nl;
    const cosHalf = Math.max(0.5, nx * e1[1] - ny * e1[0]);
    out.push([c[0] + sg * nx * d / cosHalf, c[1] + sg * ny * d / cosHalf]);
  }
  return out;
}
function scaleLoop(pts, k, c) { return pts.map(([a, b]) => [c[0] + (a - c[0]) * k, c[1] + (b - c[1]) * k]); }

// Window pane: rubber gasket ring plus curved glass built from concentric rings.
function addPane(mesh, loop, map, baseOff, gasketW, glassMat = 'CabinGlass') {
  const c = polyCentroid(loop);
  const mapRing = (pts, off) => pts.map(([a, b]) => { const n = [0, 0, 0]; const p = map(a, b, off, n); return { p, n }; });
  const O = mapRing(loopOffset(loop, gasketW), baseOff + 0.0035);
  const I = mapRing(loop, baseOff + 0.0065);
  const N = loop.length;
  for (let k = 0; k < N; k++) {
    const j = (k + 1) % N;
    mesh.quadSmooth(O[k].p, O[j].p, I[j].p, I[k].p, O[k].n, O[j].n, I[j].n, I[k].n, 'GasketRubber');
  }
  const rings = [[1.00, baseOff + 0.0085], [0.80, baseOff + 0.0105], [0.52, baseOff + 0.0120], [0.24, baseOff + 0.0130]]
    .map(([k, o]) => mapRing(scaleLoop(loop, k, c), o));
  for (let r = 0; r + 1 < rings.length; r++) {
    for (let k = 0; k < N; k++) {
      const j = (k + 1) % N;
      mesh.quadSmooth(rings[r][k].p, rings[r][j].p, rings[r + 1][j].p, rings[r + 1][k].p,
                      rings[r][k].n, rings[r][j].n, rings[r + 1][j].n, rings[r + 1][k].n, glassMat);
    }
  }
  const nc = [0, 0, 0]; const pc = map(c[0], c[1], baseOff + 0.0135, nc);
  const last = rings[rings.length - 1];
  for (let k = 0; k < N; k++) {
    const j = (k + 1) % N;
    mesh.triSmooth(pc, last[k].p, last[j].p, glassMat, nc, last[k].n, last[j].n);
  }
}

// Raised seam ribbon that follows a closed (z, y) loop on a mapped skin.
function seamLoop(mesh, map, loop, hw, mat, off = 0.0042) {
  const n = loop.length;
  for (let i = 0; i < n; i++) {
    const a = loop[i], b = loop[(i + 1) % n];
    const dz = b[0] - a[0], dy = b[1] - a[1];
    const L = Math.hypot(dz, dy);
    if (L < 1e-6) continue;
    const nz = (-dy / L) * hw, ny = (dz / L) * hw;
    const n0 = [0, 0, 0], n1 = [0, 0, 0], n2 = [0, 0, 0], n3 = [0, 0, 0];
    const p0 = map(a[0] + nz, a[1] + ny, off, n0);
    const p1 = map(b[0] + nz, b[1] + ny, off, n1);
    const p2 = map(b[0] - nz, b[1] - ny, off, n2);
    const p3 = map(a[0] - nz, a[1] - ny, off, n3);
    mesh.quadSmooth(p0, p1, p2, p3, n0, n1, n2, n3, mat);
  }
}

// Vertical stabilizer profile (shared by the fin loft, the fin art and the light).
const FIN = {
  y0: 0.55, y1: 2.12,
  hinge: (y) => 3.82 + (y - 0.55) * 0.1673,
  leAt: (y) => {
    const P = [[0.55, 2.70], [0.78, 2.86], [1.05, 3.02], [1.35, 3.20], [1.65, 3.39], [1.90, 3.55], [2.04, 3.64], [2.10, 3.675], [2.12, 3.69]];
    for (let i = 0; i + 1 < P.length; i++) if (y <= P[i + 1][0]) return lerp(P[i][1], P[i + 1][1], clamp((y - P[i][0]) / (P[i + 1][0] - P[i][0]), 0, 1));
    return P[P.length - 1][1];
  },
  thAt: (y) => lerp(0.082, 0.032, Math.pow(clamp((y - 0.55) / (2.12 - 0.55), 0, 1), 0.85)),
  teHalfAt: (y) => lerp(0.0495, 0.0307, clamp((y - 0.55) / (2.12 - 0.55), 0, 1)),
  roundK: (y) => {
    if (y <= 2.02) return 1;
    if (y <= 2.08) return lerp(1, 0.74, (y - 2.02) / 0.06);
    return lerp(0.74, 0.26, (y - 2.08) / (2.12 - 2.08));
  },
  chordAt: (y) => {
    const k = FIN.roundK(y); const le = FIN.leAt(y), te = FIN.hinge(y), ch = te - le;
    const le2 = le + (1 - k) * ch * 0.34, te2 = te - (1 - k) * ch * 0.48;
    return { le: le2, te: te2, ch: te2 - le2, k };
  },
};
function finMap(side) {
  return (z, y, off, nOut) => {
    const c = FIN.chordAt(y);
    const s = clamp((z - c.le) / c.ch, 0.02, 0.98);
    const th = FIN.thAt(y) * (0.35 + 0.65 * c.k), teH = FIN.teHalfAt(y) * c.k;
    if (nOut) { nOut[0] = side; nOut[1] = 0; nOut[2] = 0; }
    return [side * (halfThick(s, th, teH) + off), y, z];
  };
}

// Livery art: door titles, fin registration, fin wordmark and wing registration.
function buildArt(mesh) {
  for (const side of [-1, 1]) {
    drawWord(mesh, 'SKYHAWK', side, 0.20, 0.300, 0.100, 'SkinNavy', mapSide(side), { tracking: 0.95, hw: 0.082, off: 0.011 });
    drawWord(mesh, 'N172SK', side, 3.470, 1.020, 0.125, 'SkinWhite', finMap(side), { tracking: 0.80, hw: 0.092, off: 0.010 });
    drawWord(mesh, 'CESSNA', side, 3.741, 1.700, 0.082, 'SkinWhite', finMap(side), { tracking: 0.80, hw: 0.085, off: 0.010 });
  }
  drawWingWord(mesh, 'N172SK', -3.04, -1.300, 0.210, 'SkinNavy');
}

// ---------------------------------------------------------------------------
// Airfoil sections and lifting surfaces
// ---------------------------------------------------------------------------
function airfoilShape(s) {
  return Math.pow(Math.max(0, Math.sin(Math.PI * Math.pow(clamp(s, 0, 1), 0.78))), 0.85);
}
// Half thickness: rounded leading edge (0 at s = 0) and blunt trailing edge (teHalf at s = 1).
function halfThick(s, thMax, teHalf) {
  s = clamp(s, 0, 1);
  return (thMax - teHalf) * airfoilShape(s) + teHalf * Math.pow(s, 0.55);
}

// High wing. Trailing-edge line is the hinge line of the animated flaps and
// ailerons (x = 2.20 -> z = -0.556, x = 4.42 -> z = -0.4915); see makeCessna172().
const WING = {
  half: 5.50,
  teHalf: 0.047,
  yAt: (x) => 0.852 + 0.0231 * Math.abs(x),
  leAt: (x) => -1.86 + 0.0855 * Math.abs(x),
  teAt: (x) => -0.620 + 0.02909 * Math.abs(x),
  thAt: (x) => lerp(0.098, 0.050, clamp(Math.abs(x) / 5.5, 0, 1)),
  camAt: (x) => lerp(0.030, 0.018, clamp(Math.abs(x) / 5.5, 0, 1)),
};
function wingChordAt(x, z) {
  const ax = Math.abs(x); const le = WING.leAt(ax), te = WING.teAt(ax), ch = te - le;
  let k = 1;
  if (ax > 5.22) k = ax <= 5.38 ? lerp(1, 0.86, (ax - 5.22) / 0.16) : (ax <= 5.47 ? lerp(0.86, 0.58, (ax - 5.38) / 0.09) : lerp(0.58, 0.30, (ax - 5.47) / 0.03));
  const le2 = le + (1 - k) * ch * 0.42, te2 = te - (1 - k) * ch * 0.58;
  return { le: le2, te: te2, ch: te2 - le2, k, s: clamp((z - le2) / (te2 - le2), 0, 1) };
}
function wingSurfY(x, z, upper) {
  const c = wingChordAt(x, z);
  const cam = WING.camAt(x) * 4 * c.s * (1 - c.s) * (0.35 + 0.65 * c.k);
  const th = halfThick(c.s, WING.thAt(x) * (0.45 + 0.55 * c.k), Math.min(WING.teHalf, 0.045) * c.k);
  return WING.yAt(x) + cam + (upper ? th : -th);
}
function wingRing(x, m = 11) {
  const ax = Math.abs(x);
  const c = wingChordAt(x, -1.0 + 0); // only for tip factors
  void c;
  const le = WING.leAt(ax), te = WING.teAt(ax), ch = te - le;
  let k = 1;
  if (ax > 5.22) k = ax <= 5.38 ? lerp(1, 0.86, (ax - 5.22) / 0.16) : (ax <= 5.47 ? lerp(0.86, 0.58, (ax - 5.38) / 0.09) : lerp(0.58, 0.30, (ax - 5.47) / 0.03));
  const le2 = le + (1 - k) * ch * 0.42, te2 = te - (1 - k) * ch * 0.58, ch2 = te2 - le2;
  const th = WING.thAt(x) * (0.45 + 0.55 * k), teHalf = Math.min(WING.teHalf, 0.045) * k;
  const cam = WING.camAt(x), yC = WING.yAt(x);
  const ring = [];
  for (let i = m; i >= 0; i--) { const s = i / m; ring.push([x, yC + cam * 4 * s * (1 - s) + halfThick(s, th, teHalf), le2 + s * ch2]); }
  for (let i = 1; i <= m; i++) { const s = i / m; ring.push([x, yC + cam * 4 * s * (1 - s) - halfThick(s, th, teHalf), le2 + s * ch2]); }
  return ring;
}

function buildWing(mesh) {
  const abs = [0, 0.70, 1.40, 2.05, 2.65, 3.25, 3.55, 3.95, 4.42, 4.90, 5.22, 5.38, 5.47, 5.50];
  const xs = [...abs.slice(1).reverse().map((v) => -v), ...abs];
  const grid = xs.map((x) => wingRing(x));
  const wingMat = (c) => {
    const ax = Math.abs(c[0]);
    if (ax >= 5.27) return 'SkinNavy';
    if (ax >= 5.205) return 'SkinAzure';
    return 'SkinWhite';
  };
  mesh.loft(grid, wingMat, { closedU: true, hint: [0, 1, 0] });
  // Close both wingtips with smooth fans.
  for (const end of [0, grid.length - 1]) {
    const ring = grid[end];
    const cc = wingChordAt(ring[0][0], (ring[0][2] + ring[11][2]) * 0.5);
    const ctr = [ring[0][0], WING.yAt(ring[0][0]), (cc.le + cc.te) * 0.5];
    const out = [Math.sign(ring[0][0]), 0, 0];
    for (let i = 0; i < ring.length; i++) mesh.triOut(ctr, ring[i], ring[(i + 1) % ring.length], 'SkinNavy', out);
  }

  // Fuel caps on both wings (red cap, dark base ring, filler tab).
  for (const sx of [-1, 1]) {
    const x = 1.62 * sx, z = -0.90;
    const y = wingSurfY(x, z, true);
    const r0 = 0.056, r1 = 0.050;
    const ring0 = [], ring1 = [], ring2 = [];
    for (let i = 0; i < 16; i++) {
      const a = (Math.PI * 2 * i) / 16, ca = Math.cos(a), sa = Math.sin(a);
      ring0.push([x + ca * r0, y + 0.001, z + sa * r0]);
      ring1.push([x + ca * r1, y + 0.016, z + sa * r1]);
      ring2.push([x + ca * 0.044, y + 0.018, z + sa * 0.044]);
    }
    mesh.loft([ring0, ring1], 'DarkMetal', { autoOrient: true });
    mesh.loft([ring1, ring2], 'SkinRed', { autoOrient: true });
    mesh.triOut([x, y + 0.018, z], ring1[0], ring1[1], 'SkinRed', [0, 0, 1]);
    for (let i = 0; i < 16; i++) mesh.triOut([x, y + 0.018, z], ring2[i], ring2[(i + 1) % 16], 'SkinRed', [0, 1, 0]);
    mesh.box([x + 0.01 * sx, y + 0.024, z], [0.006, 0.004, 0.022], 'SkinGrey');
    // Navy painted ring marking around each fuel cap.
    const rA = 0.062, rB = 0.082;
    for (let i = 0; i < 20; i++) {
      const aa = (Math.PI * 2 * i) / 20, ab = (Math.PI * 2 * (i + 1)) / 20;
      const pt = (rr, ang) => { const px = x + Math.cos(ang) * rr, pz = z + Math.sin(ang) * rr; return [px, wingSurfY(px, pz, true) + 0.0035, pz]; };
      const a0 = pt(rA, aa), a1 = pt(rA, ab), b0 = pt(rB, aa), b1 = pt(rB, ab);
      mesh.triOut(a0, a1, b1, 'SkinNavy', [0, 1, 0]);
      mesh.triOut(a0, b1, b0, 'SkinNavy', [0, 1, 0]);
    }
  }

  // Underside inspection panels.
  for (const sx of [-1, 1]) {
    for (const [px, pz] of [[2.30, -0.92], [3.45, -0.86], [4.10, -1.05]]) {
      const x = sx * px;
      // Panel line ring: grey outline with the wing skin colour inside, following the skin.
      wingDisc(mesh, x, pz, 0.060, 'SkinGrey', 0.003, 14);
      wingDisc(mesh, x, pz, 0.053, 'SkinWhite', 0.0038, 14);
      for (let k = 0; k < 6; k++) {
        const a = k * Math.PI / 3; const qx = x + Math.cos(a) * 0.044, qz = pz + Math.sin(a) * 0.044;
        skinDot(mesh, [qx, wingSurfY(qx, qz, false) - 0.0046, qz], [0, -1, 0], 0.0052, 'DarkMetal', 5);
      }
    }
  }

  // Flap and aileron hinge rods with hinge brackets in the hinge gap.
  for (const sx of [-1, 1]) {
    for (const [x0, x1] of [[0.92, 3.48], [3.62, 5.22]]) {
      mesh.tube([sx * x0, WING.yAt(x0), WING.teAt(x0) + 0.0015], [sx * x1, WING.yAt(x1), WING.teAt(x1) + 0.0015], 0.0105, 0.0105, 'DarkMetal', 8);
    }
    for (const bx of [1.06, 2.05, 3.05, 3.42, 3.80, 4.45, 5.05]) {
      mesh.box([sx * bx, WING.yAt(bx) - 0.032, WING.teAt(bx) - 0.012], [0.011, 0.036, 0.023], 'GasketRubber');
    }
  }

  // Tie-down rings under the wings.
  for (const sx of [-1, 1]) {
    const x = sx * 4.25, z = -0.82; const y = wingSurfY(x, z, false);
    mesh.box([x, y - 0.018, z], [0.010, 0.016, 0.010], 'DarkMetal');
  }
}

// Streamlined wing strut with end cuffs from a (fuselage) to b (wing underside).
function buildStrut(mesh, a, b, chord, thick, mat) {
  const dir = norm(sub(b, a)); const L = len(sub(b, a));
  const eSide = norm(cross(dir, [0, 0, -1]));
  const eChord = norm(cross(dir, eSide)); // points aft (+Z-ish)
  const secs = [[0.0, 1.26], [0.05, 1.02], [0.5, 0.94], [0.95, 1.02], [1.0, 1.24]];
  const rings = [];
  for (const [t, k] of secs) {
    const c = add(a, mul(dir, L * t)); const ring = [];
    for (let i = 0; i < 12; i++) {
      const ang = (Math.PI * 2 * i) / 12; const cx = Math.cos(ang);
      const taper = cx > 0 ? 1 - 0.35 * cx * cx : 1;
      ring.push(add(c, add(mul(eChord, cx * chord * 0.5 * k), mul(eSide, Math.sin(ang) * thick * 0.5 * k * taper))));
    }
    rings.push(ring);
  }
  mesh.loft(rings, mat, { closedU: true, hint: eChord });
  for (const [r, outDir] of [[rings[0], mul(dir, -1)], [rings[rings.length - 1], dir]]) {
    const c = mul(r.reduce((acc, p) => add(acc, p), [0, 0, 0]), 1 / 12);
    for (let i = 0; i < 12; i++) mesh.triOut(c, r[i], r[(i + 1) % 12], mat, outDir);
  }
}

function buildTail(mesh) {
  // Horizontal stabilizer: one lofted surface across the full span, ending at the
  // elevator hinge line z = 4.00 (elevators are animated by the program).
  {
    const half = 1.70, yC = 0.640, te = 4.00, thRoot = 0.062, thTip = 0.034, teHalf = 0.032, m = 10;
    const abs = [0, 0.30, 0.62, 0.90, 1.15, 1.40, 1.58, 1.66, 1.70];
    const xs = [...abs.slice(1).reverse().map((v) => -v), ...abs];
    const grid = xs.map((x) => {
      const ax = Math.abs(x); const t = clamp(ax / half, 0, 1);
      let k = 1; if (ax > 1.58) k = ax <= 1.66 ? lerp(1, 0.86, (ax - 1.58) / 0.08) : lerp(0.86, 0.50, (ax - 1.66) / 0.04);
      const le = 3.30 + 0.153 * ax; const ch = te - le;
      const le2 = le + (1 - k) * ch * 0.45, te2 = te - (1 - k) * ch * 0.55, ch2 = te2 - le2;
      const th = lerp(thRoot, thTip, t) * (0.5 + 0.5 * k); const teH = teHalf * k;
      const ring = [];
      for (let i = m; i >= 0; i--) { const s = i / m; ring.push([x, yC + halfThick(s, th, teH), le2 + s * ch2]); }
      for (let i = 1; i <= m; i++) { const s = i / m; ring.push([x, yC - halfThick(s, th, teH), le2 + s * ch2]); }
      return ring;
    });
    mesh.loft(grid, 'SkinWhite', { closedU: true, hint: [0, 1, 0] });
    for (const end of [0, grid.length - 1]) {
      const r = grid[end]; const c = [r[0][0], yC, (r[0][2] + r[m][2]) * 0.5];
      for (let i = 0; i < r.length; i++) mesh.triOut(c, r[i], r[(i + 1) % r.length], 'SkinWhite', [Math.sign(r[0][0]), 0, 0]);
    }
  }
  // Vertical stabilizer: swept leading edge, trailing edge on the rudder hinge line,
  // rounded tip. Navy finish with a silver leading-edge strip; the white registration
  // and CESSNA wordmark are painted by buildArt().
  {
    const m = 14;
    const ys = [0.55, 0.72, 0.90, 1.06, 1.24, 1.45, 1.72, 1.95, 2.02, 2.08, 2.12];
    const finMat = (c) => {
      const ch = FIN.chordAt(c[1]);
      const s = (c[2] - ch.le) / ch.ch;
      if (s < 0.055 && c[1] < 2.04) return 'SkinSilver';
      return 'SkinNavy';
    };
    const grid = ys.map((y) => {
      const cc = FIN.chordAt(y);
      const th = FIN.thAt(y) * (0.35 + 0.65 * cc.k), teH = FIN.teHalfAt(y) * cc.k;
      const ring = [];
      for (let i = m; i >= 0; i--) { const s = i / m; ring.push([+halfThick(s, th, teH), y, cc.le + s * cc.ch]); }
      for (let i = 1; i <= m; i++) { const s = i / m; ring.push([-halfThick(s, th, teH), y, cc.le + s * cc.ch]); }
      return ring;
    });
    mesh.loft(grid, finMat, { closedU: true, hint: [1, 0, 0] });
    const top = grid[grid.length - 1];
    const ct = [0, FIN.y1, (top[0][2] + top[m][2] + top[2 * m][2]) / 3];
    for (let i = 0; i < top.length; i++) mesh.triOut(ct, top[i], top[(i + 1) % top.length], 'SkinNavy', [0, 1, 0]);
  }
  // Dorsal fin fairing blending the fin leading edge into the tail cone: a long, low,
  // smoothly rounded ramp (20-sided sections so the silhouette stays curved up close).
  {
    const secs = [
      [2.08, 0.020, 0.000], [2.28, 0.036, 0.014], [2.48, 0.042, 0.036], [2.66, 0.043, 0.060],
      [2.82, 0.040, 0.082], [2.96, 0.034, 0.100], [3.06, 0.026, 0.112],
    ];
    const NR = 20;
    const rings = secs.map(([z, w, up]) => {
      const f = fuseAt(z);
      const base = f.top - 0.03; const topY = f.top + up; const yc = (base + topY) * 0.5, ry = (topY - base) * 0.5;
      const ring = [];
      for (let i = 0; i < NR; i++) { const a = (Math.PI * 2 * i) / NR; ring.push([w * Math.cos(a), yc + ry * Math.sin(a), z]); }
      return ring;
    });
    mesh.loft(rings, 'SkinWhite', { closedU: true, hint: [1, 0, 0] });
    for (const [r, outDir] of [[rings[0], [0, 0, -1]], [rings[rings.length - 1], [0, 0, 1]]]) {
      const c = mul(r.reduce((acc, p) => add(acc, p), [0, 0, 0]), 1 / NR);
      for (let i = 0; i < NR; i++) mesh.triOut(c, r[i], r[(i + 1) % NR], 'SkinWhite', outDir);
    }
  }
  // Elevator hinge rods and brackets along the stabilizer trailing edge (z = 4.00).
  for (const sx of [-1, 1]) {
    mesh.tube([sx * 0.06, 0.640, 4.002], [sx * 1.66, 0.640, 4.002], 0.0095, 0.0095, 'DarkMetal', 8);
    for (const bx of [0.46, 1.28]) mesh.box([sx * bx, 0.640, 3.975], [0.011, 0.026, 0.026], 'GasketRubber');
  }
  // Rudder hinge rod in the fin trailing-edge gap, with three hinge brackets.
  {
    const hinge = (y) => 3.82 + (y - 0.55) * 0.1673;
    mesh.tube([0, 0.62, hinge(0.62)], [0, 2.06, hinge(2.06)], 0.010, 0.010, 'DarkMetal', 8);
    for (const by of [0.82, 1.32, 1.82]) mesh.box([0.0, by, hinge(by) + 0.012], [0.013, 0.030, 0.014], 'GasketRubber');
  }
}

function buildFuselage(mesh) {
  const segs = 96;
  const grid = STATIONS_FINE.map(([z, w, top, bot, n]) => {
    const yc = (top + bot) * 0.5, h = (top - bot) * 0.5; const ring = [];
    for (let s = 0; s < segs; s++) {
      const a = (Math.PI * 2 * s) / segs;
      ring.push([w * sgnPow(Math.cos(a), 2 / n), yc + h * sgnPow(Math.sin(a), 2 / n), z]);
    }
    return ring;
  });
  mesh.loft(grid, liveryMat, { closedU: true, hint: [1, 0, 0] });
  // Recessed dark nose bowl face around the spinner, inside the rounded cowl lip.
  {
    const r0 = grid[0]; const s0 = fuseAt(-4.36); const zf = r0[0][2] + 0.012;
    const c0 = [0, s0.yc, zf];
    const ringIn = r0.map((p) => [p[0] * 0.965, s0.yc + (p[1] - s0.yc) * 0.965, zf]);
    for (let i = 0; i < segs; i++) mesh.triOut(c0, ringIn[i], ringIn[(i + 1) % segs], 'SkinWhite', [0, 0, -1]);
  }
  // Rounded tail cone tip cap.
  {
    const rL = grid[grid.length - 1]; const sL = fuseAt(4.262); const zt = rL[0][2] + 0.014;
    const cL = [0, sL.yc, zt];
    const ringL = rL.map((p) => [p[0] * 0.97, sL.yc + (p[1] - sL.yc) * 0.97, zt]);
    for (let i = 0; i < segs; i++) mesh.triOut(cL, ringL[i], ringL[(i + 1) % segs], 'SkinWhite', [0, 0, 1]);
  }
}

// Small flat circular detail on the skin, facing the given normal.
function skinDot(mesh, p, n, r, mat, segs = 8) {
  const ref = Math.abs(n[1]) < 0.9 ? [0, 1, 0] : [1, 0, 0];
  const t1 = norm(cross(n, ref)); const t2 = norm(cross(n, t1));
  const ring = [];
  for (let i = 0; i < segs; i++) { const a = (Math.PI * 2 * i) / segs; ring.push(add(p, add(mul(t1, Math.cos(a) * r), mul(t2, Math.sin(a) * r)))); }
  for (let i = 0; i < segs; i++) mesh.triOut(p, ring[i], ring[(i + 1) % segs], mat, n);
}

function buildNose(mesh) {
  // Flat recessed nose bowl face at z = -4.348 (the fuselage front cap). Cooling
  // inlets and the oil-cooler intake are rounded panels flush with the bowl.
  const zf = -4.360 + 0.012;
  const panel = (cx, cy, hw, hh, r, z, mat) => {
    const c = [cx, cy, z];
    const poly = roundedPoly([[cx - hw, cy - hh], [cx + hw, cy - hh], [cx + hw, cy + hh], [cx - hw, cy + hh]], r, 3);
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i], b = poly[(i + 1) % poly.length];
      mesh.triOut(c, [a[0], a[1], z], [b[0], b[1], z], mat, [0, 0, -1]);
    }
  };
  // Two large rounded cooling-air inlets flank the spinner (classic Skyhawk face),
  // with a lighter grey cowl lip around each dark opening.
  for (const sx of [-1, 1]) {
    panel(0.205 * sx, 0.045, 0.082, 0.085, 0.030, zf - 0.004, 'SkinGrey');
    panel(0.205 * sx, 0.045, 0.070, 0.073, 0.022, zf - 0.009, 'GasketRubber');
  }
  // Oil-cooler exit below the spinner.
  panel(0.130, -0.150, 0.062, 0.034, 0.012, zf - 0.004, 'SkinGrey');
  panel(0.130, -0.150, 0.052, 0.026, 0.010, zf - 0.009, 'GasketRubber');
}

function buildCowl(mesh) {
  // Rounded cowl lip bead around the nose bowl opening. It uses the same 64-segment
  // section as the fuselage loft and stays clearly proud of the skin, so the rim is a
  // clean smooth roll instead of a jagged seam.
  {
    const ringAt = (z, grow) => {
      const s = fuseAt(z); const ring = [];
      for (let i = 0; i < 64; i++) {
        const a = (Math.PI * 2 * i) / 64; const c = Math.cos(a), sn = Math.sin(a);
        ring.push([(s.w + grow) * sgnPow(c, 2 / s.n), s.yc + (s.h + grow) * sgnPow(sn, 2 / s.n), z]);
      }
      return ring;
    };
    mesh.loft([ringAt(-4.374, 0.004), ringAt(-4.360, 0.014), ringAt(-4.328, 0.013), ringAt(-4.292, 0.003)], 'SkinWhite', { closedU: true, hint: [1, 0, 0] });
  }
  for (const side of [-1, 1]) {
    // Firewall seam around the cowl rear edge.
    sideCurve(mesh, side, [[-3.16, -0.455], [-3.16, -0.10], [-3.16, 0.24], [-3.16, 0.52], [-3.16, 0.585]], 0.006, 'SkinGrey', 0.006);
    // Horizontal cowl split line.
    sideCurve(mesh, side, [[-4.06, 0.075], [-3.60, 0.085], [-3.16, 0.090]], 0.005, 'SkinGrey', 0.006);
    // Dzus fasteners along the firewall seam.
    for (const y of [-0.36, -0.12, 0.30, 0.47]) {
      const p = fuseAtY(-3.16, y, side, 0.007); const n = fuseNormalAtY(-3.16, y, side);
      skinDot(mesh, p, n, 0.011, 'DarkMetal', 6);
    }
  }
  // Exhaust stacks below the cowl: main muffler outlet on the right, heater stub on the left.
  mesh.tube([0.175, -0.470, -3.12], [0.212, -0.562, -2.74], 0.043, 0.038, 'ExhaustMetal', 10);
  mesh.tube([-0.125, -0.495, -3.06], [-0.138, -0.552, -2.825], 0.026, 0.024, 'ExhaustMetal', 8);
}

function buildWindshield(mesh) {
  const zB = -2.660, zT = -2.310;
  const map = mapTop();
  // Two windshield panes with a white centre post between them.
  for (const sx of [-1, 1]) {
    const xi = 0.021, xb = 0.452, xt = 0.408;
    const loop = resampleLoop(roundedPoly([[sx * xi, zB], [sx * xb, zB], [sx * xt, zT], [sx * xi, zT]], 0.060, 6), 0.040);
    addPane(mesh, loop, map, 0.0, 0.022, 'CabinGlass');
  }
  const zs = []; for (let k = 0; k <= 12; k++) zs.push(lerp(zB - 0.004, zT + 0.002, k / 12));
  for (const [hw, off, mat] of [[0.036, 0.0055, 'GasketRubber'], [0.024, 0.0105, 'SkinWhite']]) {
    for (let k = 0; k + 1 < zs.length; k++) {
      const n0 = [0, 0, 0], n1 = [0, 0, 0], n2 = [0, 0, 0], n3 = [0, 0, 0];
      const p0 = map(-hw, zs[k], off, n0), p1 = map(hw, zs[k], off, n1);
      const p2 = map(hw, zs[k + 1], off, n2), p3 = map(-hw, zs[k + 1], off, n3);
      mesh.quadSmooth(p0, p1, p2, p3, n0, n1, n2, n3, mat);
    }
  }
}

function buildWindowsAndDoors(mesh) {
  for (const side of [-1, 1]) {
    const map = mapSide(side);
    // Pilot / passenger door window: slanted front edge that follows the A-post.
    const dw = roundedPoly([[-1.80, 0.492], [-0.92, 0.492], [-0.92, 0.862], [-1.56, 0.862]], 0.075, 6);
    addPane(mesh, resampleLoop(dw, 0.045), map, 0.0, 0.021, 'CabinGlass');
    // Rear cabin window over the back bench.
    const rw = roundedPoly([[-0.64, 0.500], [0.18, 0.512], [0.18, 0.835], [-0.64, 0.845]], 0.060, 6);
    addPane(mesh, resampleLoop(rw, 0.045), map, 0.0, 0.019, 'CabinGlass');
    // Door outline seam: rounded corners and the slanted front edge.
    const door = roundedPoly([[-2.04, -0.140], [-0.80, -0.140], [-0.80, 0.905], [-1.50, 0.905]], 0.075, 8);
    seamLoop(mesh, map, resampleLoop(door, 0.040), 0.0055, 'SkinGrey', 0.0042);
    // Door handle recess and lever, just aft of the door's rear edge.
    const hp = fuseAtY(-0.665, 0.155, side, 0.005);
    skinDot(mesh, hp, fuseNormalAtY(-0.665, 0.155, side), 0.032, 'SkinDark', 10);
    mesh.beam(fuseAtY(-0.715, 0.155, side, 0.012), fuseAtY(-0.645, 0.155, side, 0.012), 0.010, 0.007, 'DarkMetal', [0, 1, 0]);
    // Two door hinges along the slanted front edge.
    for (const hy of [0.06, 0.70]) {
      const zf = -2.04 + (hy + 0.140) * 0.5167;
      mesh.beam(fuseAtY(zf - 0.010, hy, side, 0.008), fuseAtY(zf - 0.010, hy + 0.10, side, 0.008), 0.007, 0.018, 'DarkMetal', [0, 1, 0]);
    }
    // Static pressure port on the aft fuselage side.
    const sp = fuseAtY(1.30, 0.44, side, 0.004);
    skinDot(mesh, sp, fuseNormalAtY(1.30, 0.44, side), 0.011, 'SkinGrey', 8);
    // Left-side baggage door: rounded seam, hinges and recessed latch.
    if (side < 0) {
      const bag = roundedPoly([[1.44, 0.30], [2.06, 0.30], [2.06, 0.66], [1.44, 0.66]], 0.050, 8);
      seamLoop(mesh, map, resampleLoop(bag, 0.040), 0.005, 'SkinGrey', 0.0042);
      for (const hy of [0.38, 0.58]) {
        mesh.beam(fuseAtY(1.43, hy, side, 0.008), fuseAtY(1.43, hy + 0.08, side, 0.008), 0.007, 0.016, 'DarkMetal', [0, 1, 0]);
      }
      const lp = fuseAtY(1.97, 0.48, side, 0.005);
      skinDot(mesh, lp, fuseNormalAtY(1.97, 0.48, side), 0.026, 'SkinDark', 10);
      mesh.beam(fuseAtY(1.94, 0.48, side, 0.010), fuseAtY(2.00, 0.48, side, 0.010), 0.009, 0.007, 'DarkMetal', [0, 1, 0]);
    }
  }
}

function buildDetails(mesh) {
  const roofY = (z) => fuseAt(z).top;
  // VHF whip antenna on the cabin roof, swept back.
  {
    const y = roofY(0.50);
    mesh.box([0.0, y + 0.008, 0.50], [0.030, 0.014, 0.058], 'SkinGrey');
    mesh.tube([0.0, y + 0.014, 0.52], [0.0, roofY(0.90) + 0.30, 0.92], 0.009, 0.0035, 'DarkMetal', 8);
  }
  // Second shorter whip antenna forward on the roof.
  {
    const y = roofY(-0.55);
    mesh.box([0.0, y + 0.008, -0.55], [0.026, 0.012, 0.048], 'SkinGrey');
    mesh.tube([0.0, y + 0.012, -0.53], [0.0, roofY(-0.25) + 0.19, -0.26], 0.008, 0.003, 'DarkMetal', 8);
  }
  // Transponder blade antenna under the belly.
  mesh.beam([0.0, -0.640, 0.18], [0.0, -0.705, 0.30], 0.008, 0.045, 'SkinGrey', [0, 0, 1]);
  // Pitot tube under the left wing leading edge: mast plus forward probe.
  {
    const x = -3.12, z = -1.40; const y = wingSurfY(x, z, false);
    mesh.tube([x, y + 0.004, z], [x, y - 0.045, z], 0.007, 0.007, 'DarkMetal', 8);
    mesh.tube([x, y - 0.055, -1.30], [x, y - 0.055, -1.63], 0.0085, 0.007, 'DarkMetal', 8);
  }
  // Belly inspection covers along the centre line, each with six access screws.
  for (const z of [-1.90, -0.30, 1.15]) {
    const p = fusePoint(z, -Math.PI / 2, 0.003);
    skinDot(mesh, p, [0, -1, 0], 0.056, 'SkinGrey', 14);
    skinDot(mesh, add(p, [0, -0.001, 0]), [0, -1, 0], 0.014, 'DarkMetal', 8);
    for (let k = 0; k < 6; k++) {
      const a = Math.PI / 6 + k * Math.PI / 3;
      skinDot(mesh, [p[0] + Math.cos(a) * 0.042, p[1] - 0.0015, p[2] + Math.sin(a) * 0.042], [0, -1, 0], 0.0055, 'DarkMetal', 5);
    }
  }
  // Side inspection plates with screws: fuel sump access on the blue belly and aft cabin panel.
  for (const side of [-1, 1]) {
    for (const [pz, py, pr, inner] of [[0.95, -0.30, 0.052, 'SkinNavy'], [2.55, 0.585, 0.046, 'SkinWhite']]) {
      // Panel line ring: grey outline with the surrounding skin paint inside.
      sideDisc(mesh, side, pz, py, pr, 'SkinGrey', 0.003, 14);
      sideDisc(mesh, side, pz, py, pr * 0.86, inner, 0.0038, 14);
      for (let k = 0; k < 6; k++) {
        const a = k * Math.PI / 3; const z = pz + Math.cos(a) * pr * 0.74, y = py + Math.sin(a) * pr * 0.74;
        skinDot(mesh, fuseAtY(z, y, side, 0.0048), fuseNormalAtY(z, y, side), 0.0050, 'DarkMetal', 5);
      }
    }
  }
  // Circumferential seam where the tail cone joins the cabin, and a windshield-base roof seam.
  ringSeam(mesh, 2.36, 0.005, 'SkinGrey');
  ringSeam(mesh, -2.675, 0.005, 'SkinGrey');
  // Cowl top centre seam from the nose bowl to the windshield base.
  {
    const map = topMap(); const pts = [];
    for (let z = -4.310; z <= -2.690; z += 0.045) pts.push(map(0, z, 0.005));
    for (let i = 0; i + 1 < pts.length; i++) {
      const a = pts[i], b = pts[i + 1]; const w = 0.0055;
      mesh.quadSmooth([a.p[0] - w, a.p[1], a.p[2]], [b.p[0] - w, b.p[1], b.p[2]], [b.p[0] + w, b.p[1], b.p[2]], [a.p[0] + w, a.p[1], a.p[2]], a.n, b.n, b.n, a.n, 'SkinGrey');
    }
  }
  // Roof beacon base fairing.
  {
    const yb = roofY(0.86);
    const rings = [[yb - 0.006, 0.052], [yb + 0.030, 0.040], [yb + 0.050, 0.030]].map(([y, r]) => {
      const ring = []; for (let i = 0; i < 12; i++) { const a = (Math.PI * 2 * i) / 12; ring.push([r * Math.cos(a), y, 0.86 + r * Math.sin(a)]); } return ring;
    });
    mesh.loft(rings, 'SkinWhite', { closedU: true, hint: [-1, 0, 0] });
    for (const [r, outDir] of [[rings[2], [0, 1, 0]]]) {
      const c = [0, r[0][1], 0.86];
      for (let i = 0; i < 12; i++) mesh.triOut(c, r[i], r[(i + 1) % 12], 'SkinGrey', outDir);
    }
  }
  // Belly beacon base bump.
  {
    const yb = fuseAt(0.30).bot;
    const rings = [[yb + 0.010, 0.050], [yb - 0.004, 0.044], [yb - 0.014, 0.030]].map(([y, r]) => {
      const ring = []; for (let i = 0; i < 12; i++) { const a = (Math.PI * 2 * i) / 12; ring.push([r * Math.cos(a), y, 0.30 + r * Math.sin(a)]); } return ring;
    });
    mesh.loft(rings, 'SkinWhite', { closedU: true, hint: [-1, 0, 0] });
    const r = rings[2]; const c = [0, r[0][1], 0.30];
    for (let i = 0; i < 12; i++) mesh.triOut(c, r[i], r[(i + 1) % 12], 'SkinGrey', [0, -1, 0]);
  }
  // Tail navigation light collar and white lens at the tail cone tip.
  mesh.box([0.0, 0.700, 4.226], [0.028, 0.024, 0.024], 'SkinGrey');
  mesh.box([0.0, 0.700, 4.260], [0.018, 0.018, 0.012], 'NavLightWhite');
}

function buildLights(mesh) {
  // Cessna-style wingtip fairings (navy like the wingtip) with red (left) and
  // green (right) navigation lenses at the nose and a white strobe at the tail.
  for (const sx of [-1, 1]) {
    const xc = 5.452 * sx, yc = 0.985;
    const secs = [[-1.505, 0.28], [-1.470, 0.76], [-1.400, 0.96], [-1.300, 1.0], [-1.190, 0.86], [-1.120, 0.55], [-1.090, 0.22]];
    const rings = secs.map(([z, k]) => {
      const ring = [];
      for (let i = 0; i < 14; i++) {
        const a = (Math.PI * 2 * i) / 14;
        ring.push([xc + 0.072 * k * sgnPow(Math.cos(a), 2 / 2.5), yc + 0.046 * k * sgnPow(Math.sin(a), 2 / 2.5), z]);
      }
      return ring;
    });
    mesh.loft(rings, 'SkinNavy', { closedU: true, hint: [1, 0, 0] });
    for (const [r, outDir] of [[rings[0], [0, 0, -1]], [rings[rings.length - 1], [0, 0, 1]]]) {
      const c = mul(r.reduce((acc, p) => add(acc, p), [0, 0, 0]), 1 / 14);
      for (let i = 0; i < 14; i++) mesh.triOut(c, r[i], r[(i + 1) % 14], 'SkinNavy', outDir);
    }
    // Forward-facing coloured navigation lens set into the nose of the fairing.
    const lensMat = sx < 0 ? 'NavLightRed' : 'NavLightGreen';
    const c = [xc, yc, -1.507]; const ring = [];
    for (let i = 0; i < 12; i++) { const a = (Math.PI * 2 * i) / 12; ring.push([xc + Math.cos(a) * 0.024, yc + Math.sin(a) * 0.024, -1.506]); }
    for (let i = 0; i < 12; i++) mesh.triOut(c, ring[i], ring[(i + 1) % 12], lensMat, [0, 0, -1]);
    // Rear-facing white strobe lens at the tail of the fairing.
    const cs = [xc, yc, -1.088]; const ringS = [];
    for (let i = 0; i < 12; i++) { const a = (Math.PI * 2 * i) / 12; ringS.push([xc + Math.cos(a) * 0.016, yc + Math.sin(a) * 0.016, -1.089]); }
    for (let i = 0; i < 12; i++) mesh.triOut(cs, ringS[i], ringS[(i + 1) % 12], 'NavLightWhite', [0, 0, 1]);
  }
}

function buildCessna172() {
  const m = new Mesh();
  buildFuselage(m);
  buildBands(m);
  buildNose(m);
  buildCowl(m);
  buildWindshield(m);
  buildWindowsAndDoors(m);
  buildWing(m);
  for (const sx of [-1, 1]) {
    const a = [0.59 * sx, -0.43, -0.42];
    const b = [3.00 * sx, wingSurfY(3.00 * sx, -0.88, false) + 0.035, -0.88];
    buildStrut(m, a, b, 0.230, 0.070, 'SkinWhite');
  }
  buildTail(m);
  buildDetails(m);
  buildLights(m);
  buildArt(m);
  writeObj('cessna172', m, MAT, 'tools/generate_cessna172_model.js');
}

buildCessna172();
console.log('Cessna 172 model generation complete.');
