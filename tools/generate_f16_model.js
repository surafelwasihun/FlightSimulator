// Original procedural F-16C Fighting Falcon exterior model generator for FlightSimulator.
// License: CC0 / project-owned original geometry. No external assets are used.
// Generates models/f16.obj and models/f16.mtl only.
// Local frame: +X right, +Y up, -Z forward (nose), metres.
//
// Envelope: length 15.06 m (nose tip -7.46 to nozzle 7.62 + pitot boom), wingspan
// 9.96 m across the wingtip missiles, height 4.9 m (fin tip 3.30, tyres -1.60).
// Two-tone USAF gray scheme: gunship gray upper surfaces, neutral gray undersides,
// low-visibility tail code and insignia. Fixed airframe only: flaperons, stabilators,
// rudder, landing gear and lights are procedural attached meshes anchored by
// AircraftCatalog::makeF16().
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
// Materials. Names matter to the renderer:
//   Skin*          -> clean painted / composite skin (matKind 9)
//   SkinTitanium   -> bare metal (matKind 1)
//   CanopyGlass    -> tinted canopy glass (matKind 2)
//   GasketRubber   -> matte dark intake throat / seals (matKind 18)
//   DarkMetal      -> brushed alloy (matKind 1)
//   ExhaustGlow    -> turbine glow disc, emissive scaled by engine power (matKind 11)
// ---------------------------------------------------------------------------
const MATERIALS = {
  SkinGrayDark:     { kd: [0.228, 0.242, 0.264], ks: [0.36, 0.38, 0.42], ns: 48 },
  SkinGrayLight:    { kd: [0.440, 0.455, 0.478], ks: [0.36, 0.38, 0.42], ns: 44 },
  SkinRadome:       { kd: [0.235, 0.249, 0.271], ks: [0.50, 0.52, 0.56], ns: 64 },
  SkinFrame:        { kd: [0.130, 0.139, 0.155], ks: [0.42, 0.44, 0.48], ns: 58 },
  SkinPanelLine:    { kd: [0.092, 0.100, 0.114], ks: [0.20, 0.21, 0.24], ns: 24 },
  SkinTitanium:     { kd: [0.500, 0.512, 0.535], ks: [0.85, 0.87, 0.90], ns: 150 },
  SkinNozzle:       { kd: [0.150, 0.145, 0.140], ks: [0.62, 0.60, 0.56], ns: 100 },
  SkinNozzleDark:   { kd: [0.070, 0.068, 0.065], ks: [0.52, 0.50, 0.47], ns: 84 },
  SkinPetalHot:     { kd: [0.190, 0.155, 0.120], ks: [0.64, 0.60, 0.54], ns: 100 },
  SkinMissileWhite: { kd: [0.780, 0.790, 0.800], ks: [0.52, 0.54, 0.58], ns: 88 },
  SkinMissileGray:  { kd: [0.420, 0.440, 0.470], ks: [0.46, 0.48, 0.52], ns: 64 },
  SkinMarkLight:    { kd: [0.500, 0.520, 0.550], ks: [0.30, 0.31, 0.34], ns: 32 },
  SkinMarkDark:     { kd: [0.180, 0.192, 0.212], ks: [0.30, 0.31, 0.34], ns: 32 },
  DarkMetal:        { kd: [0.140, 0.150, 0.170], ks: [0.86, 0.88, 0.93], ns: 132 },
  GasketRubber:     { kd: [0.032, 0.035, 0.040], ks: [0.20, 0.20, 0.22], ns: 16 },
  CanopyGlass:      { kd: [0.255, 0.160, 0.058], ks: [1.00, 0.90, 0.70], ke: [0.045, 0.025, 0.007], ns: 240 },
  ExhaustGlow:      { kd: [0.160, 0.105, 0.070], ks: [0.42, 0.32, 0.22], ke: [0.190, 0.082, 0.024], ns: 44 },
};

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
  // Triangle oriented so its normal points along `outward` (front-facing from that side).
  triOut(a, b, c, mat, outward) {
    const cr = cross(sub(b, a), sub(c, a));
    if (len(cr) < 1e-10) return;
    const n = norm(cr);
    if (dot(n, outward) >= 0) this._push({ a, b, c, na: n, nb: n, nc: n }, mat);
    else { const nn = mul(n, -1); this._push({ a, b: c, c: b, na: nn, nb: nn, nc: nn }, mat); }
  }
  quadOut(a, b, c, d, mat, outward) {
    this.triOut(a, b, c, mat, outward);
    this.triOut(a, c, d, mat, outward);
  }
  box(center, half, mat) {
    const [cx, cy, cz] = center, [hx, hy, hz] = half;
    const p = (x, y, z) => [cx + x * hx, cy + y * hy, cz + z * hz];
    const p000 = p(-1, -1, -1), p100 = p(1, -1, -1), p110 = p(1, 1, -1), p010 = p(-1, 1, -1);
    const p001 = p(-1, -1, 1), p101 = p(1, -1, 1), p111 = p(1, 1, 1), p011 = p(-1, 1, 1);
    this.quadOut(p010, p110, p111, p011, mat, [0, 1, 0]);
    this.quadOut(p000, p001, p101, p100, mat, [0, -1, 0]);
    this.quadOut(p000, p100, p110, p010, mat, [0, 0, -1]);
    this.quadOut(p101, p001, p011, p111, mat, [0, 0, 1]);
    this.quadOut(p001, p000, p010, p011, mat, [-1, 0, 0]);
    this.quadOut(p100, p101, p111, p110, mat, [1, 0, 0]);
  }
  // Smooth grid[v][u]. Winding: autoOrient picks the outward side from the centroid,
  // otherwise the natural (du x dv) orientation is used unless flip/inward is set.
  loft(grid, matFn, opts = {}) {
    const closedU = opts.closedU !== false;
    const nv = grid.length, nu = grid[0].length;
    const uMax = closedU ? nu : nu - 1;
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
  // Flat disc facing -Z (facing=-1) or +Z (facing=+1)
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
  // Smooth-shaded surface of revolution around the Z axis through (cx, cy).
  // profile: [z, radius, material]; outer surface normals follow the natural
  // winding when z increases (outward). Lower z rows at the top of the profile
  // (aft -> forward) naturally face inward, which suits inner liners.
  lathe(cx, cy, profile, segs, opts = {}) {
    const grid = profile.map(([z, r]) => {
      const row = [];
      for (let s = 0; s < segs; s++) {
        const a = (Math.PI * 2 * s) / segs;
        row.push([cx + Math.cos(a) * r, cy + Math.sin(a) * r, z]);
      }
      return row;
    });
    const nv = profile.length, nu = segs;
    const flip = !!opts.flip;
    const nrm = Array.from({ length: nv }, () => Array.from({ length: nu }, () => [0, 0, 0]));
    const faces = [];
    for (let v = 0; v < nv - 1; v++) {
      for (let u = 0; u < nu; u++) {
        const u1 = (u + 1) % nu;
        const p00 = grid[v][u], p01 = grid[v][u1], p11 = grid[v + 1][u1], p10 = grid[v + 1][u];
        let n1 = cross(sub(p01, p00), sub(p11, p00));
        let n2 = cross(sub(p11, p00), sub(p10, p00));
        if (flip) { n1 = mul(n1, -1); n2 = mul(n2, -1); }
        const acc = (i, j, n) => { nrm[i][j] = add(nrm[i][j], n); };
        acc(v, u, n1); acc(v, u1, n1); acc(v + 1, u1, n1);
        acc(v, u, n2); acc(v + 1, u1, n2); acc(v + 1, u, n2);
        const mat = profile[v + 1][2] || profile[v][2] || opts.mat || 'DarkMetal';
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
}

function writeObj(name, mesh, materials) {
  const lines = [];
  lines.push(`# Original procedural model: ${name} (project-owned, CC0)`);
  lines.push(`# Generated by tools/generate_f16_model.js`);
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
  lines.push(...vLines, ...nLines, ...body);
  fs.writeFileSync(path.join(OUT, name + '.obj'), lines.join('\n') + '\n');

  const mtl = ['# Original procedural materials for the F-16C Fighting Falcon (project-owned, CC0)', ''];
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
// Fuselage: blended midsection superellipse sections
// keys: [z, halfWidth, yBottom, yTop, n]
// ---------------------------------------------------------------------------
const FUSE_KEYS = [
  [-7.46, 0.030, -0.030, 0.030, 2.00],
  [-7.36, 0.110, -0.105, 0.115, 2.00],
  [-7.15, 0.205, -0.195, 0.215, 2.00],
  [-6.82, 0.300, -0.275, 0.315, 2.00],
  [-6.42, 0.375, -0.345, 0.400, 2.00],
  [-5.98, 0.425, -0.395, 0.460, 2.05],
  [-5.62, 0.450, -0.430, 0.495, 2.10],
  [-5.30, 0.470, -0.465, 0.525, 2.15],
  [-5.00, 0.490, -0.490, 0.545, 2.20],
  [-4.45, 0.535, -0.545, 0.585, 2.30],
  [-3.75, 0.585, -0.600, 0.600, 2.40],
  [-3.00, 0.635, -0.640, 0.610, 2.50],
  [-2.25, 0.670, -0.660, 0.620, 2.55],
  [-1.35, 0.685, -0.675, 0.625, 2.60],
  [-0.35, 0.685, -0.675, 0.625, 2.60],
  [0.75, 0.665, -0.660, 0.610, 2.55],
  [1.80, 0.625, -0.630, 0.590, 2.50],
  [2.80, 0.575, -0.590, 0.565, 2.40],
  [3.80, 0.520, -0.545, 0.540, 2.30],
  [4.80, 0.470, -0.500, 0.510, 2.20],
  [5.70, 0.430, -0.460, 0.480, 2.10],
  [6.50, 0.400, -0.420, 0.455, 2.00],
  [7.05, 0.375, -0.390, 0.425, 2.00],
];
const FUSE_SAMPLES = catmull(FUSE_KEYS, 2);
const RADOME_JOINT_Z = -5.62;

function fuseAt(z) {
  const S = FUSE_SAMPLES;
  if (z <= S[0][0]) { const s = S[0]; return { w: s[1], yc: (s[2] + s[3]) * 0.5, h: (s[3] - s[2]) * 0.5, n: s[4] }; }
  if (z >= S[S.length - 1][0]) { const s = S[S.length - 1]; return { w: s[1], yc: (s[2] + s[3]) * 0.5, h: (s[3] - s[2]) * 0.5, n: s[4] }; }
  for (let i = 0; i < S.length - 1; i++) {
    if (z >= S[i][0] && z <= S[i + 1][0]) {
      const t = (z - S[i][0]) / Math.max(1e-6, S[i + 1][0] - S[i][0]);
      const w = lerp(S[i][1], S[i + 1][1], t);
      const yb = lerp(S[i][2], S[i + 1][2], t), yt = lerp(S[i][3], S[i + 1][3], t);
      return { w, yc: (yb + yt) * 0.5, h: (yt - yb) * 0.5, n: lerp(S[i][4], S[i + 1][4], t) };
    }
  }
  const L = S[S.length - 1];
  return { w: L[1], yc: (L[2] + L[3]) * 0.5, h: (L[3] - L[2]) * 0.5, n: L[4] };
}
function fusePoint(z, a) {
  const { w, yc, h, n } = fuseAt(z);
  const ca = Math.cos(a), sa = Math.sin(a);
  const e = 2 / n;
  return [w * Math.sign(ca) * Math.pow(Math.abs(ca), e), yc + h * Math.sign(sa) * Math.pow(Math.abs(sa), e), z];
}
function fuseHalfWidthAt(z, y) {
  const { w, yc, h, n } = fuseAt(z);
  const t = Math.abs((y - yc) / Math.max(0.02, h));
  if (t >= 1) return 0;
  return w * Math.pow(1 - Math.pow(t, n), 1 / n);
}
function fuseNormal(z, a) {
  const dz = 0.02, da = 0.02;
  const pa = sub(fusePoint(z, a + da), fusePoint(z, a - da));
  const pz = sub(fusePoint(z + dz, a), fusePoint(z - dz, a));
  let n = norm(cross(pa, pz));
  const radial = [Math.cos(a), Math.sin(a), 0];
  if (dot(n, radial) < 0) n = mul(n, -1);
  return n;
}
const fuseWaterline = (z) => fuseAt(z).yc - 0.06;

// Rounded-rectangle ring (superellipse) around (0, yc) at station z.
function roundedRing(z, w, h, yc, n, segs = 32) {
  const ring = [];
  for (let s = 0; s < segs; s++) {
    const a = (Math.PI * 2 * s) / segs;
    const ca = Math.cos(a), sa = Math.sin(a);
    const e = 2 / n;
    ring.push([w * Math.sign(ca) * Math.pow(Math.abs(ca), e), yc + h * Math.sign(sa) * Math.pow(Math.abs(sa), e), z]);
  }
  return ring;
}

// Angle on the lower-right side where the fuselage surface crosses the paint
// waterline (0.06 m below the section centre line). Used to split the upper
// gunship-gray and lower neutral-gray skins along an exact shared curve.
function fuseBoundaryAngle(z) {
  const { h, n } = fuseAt(z);
  return -Math.asin(Math.min(1, Math.pow(0.06 / Math.max(0.02, h), n / 2)));
}
function fuseRingArc(z, a0, a1, count) {
  const row = [];
  for (let i = 0; i < count; i++) row.push(fusePoint(z, lerp(a0, a1, i / (count - 1))));
  return row;
}

function buildFuselage(mesh) {
  // Radome: smooth ogive from the nose tip back to the radome joint.
  const zRad = [];
  for (let i = 0; i <= 22; i++) zRad.push(lerp(-7.46, RADOME_JOINT_Z, Math.pow(i / 22, 1.15)));
  const radGrid = zRad.map((z) => Array.from({ length: 44 }, (_, s) => fusePoint(z, (Math.PI * 2 * s) / 44)));
  mesh.loft(radGrid, 'SkinRadome', { autoOrient: true, closedU: true });

  // Main body split into an upper (dark) and lower (light) skin that share the
  // exact paint boundary curve along the waterline on both sides.
  const zBody = [];
  for (let z = RADOME_JOINT_Z; z < 7.019; z += 0.115) zBody.push(z);
  zBody.push(7.02);
  const upper = [], lower = [];
  for (const z of zBody) {
    const aw = fuseBoundaryAngle(z);
    upper.push(fuseRingArc(z, aw, Math.PI - aw, 22));
    lower.push(fuseRingArc(z, Math.PI - aw, Math.PI * 2 + aw, 16));
  }
  // Natural winding (a increasing, z increasing) faces outward.
  mesh.loft(upper, 'SkinGrayDark', { autoOrient: false, flip: false, closedU: false });
  mesh.loft(lower, 'SkinGrayLight', { autoOrient: false, flip: false, closedU: false });

  // Panel-line ring seams (thin raised strips) at the radome joint and main joints.
  for (const [zc, wdt] of [[RADOME_JOINT_Z, 0.020], [-3.42, 0.014], [-0.96, 0.014], [2.02, 0.014], [4.18, 0.014], [5.72, 0.014]]) {
    const segs = 48;
    const A = [], B = [];
    for (let s = 0; s <= segs; s++) {
      const a = (Math.PI * 2 * (s % segs)) / segs;
      const n0 = fuseNormal(zc, a);
      const p0 = add(fusePoint(zc - wdt * 0.5, a), mul(n0, 0.004));
      const p1 = add(fusePoint(zc + wdt * 0.5, a), mul(n0, 0.004));
      A.push(p0); B.push(p1);
    }
    for (let s = 0; s < segs; s++) {
      const a = (Math.PI * 2 * (s + 0.5)) / segs;
      const out = fuseNormal(zc, a);
      mesh.triOut(A[s], A[s + 1], B[s + 1], 'SkinPanelLine', out);
      mesh.triOut(A[s], B[s + 1], B[s], 'SkinPanelLine', out);
    }
  }
}

// Dorsal spine / avionics hump from the canopy rear into the fin root.
function buildSpine(mesh) {
  const keys = [
    [-2.62, 0.05, 0.004], [-2.30, 0.17, 0.055], [-1.75, 0.225, 0.095], [-1.00, 0.240, 0.120],
    [0.00, 0.235, 0.132], [1.20, 0.220, 0.142], [2.40, 0.205, 0.158], [3.40, 0.185, 0.168],
    [4.40, 0.160, 0.150], [5.20, 0.130, 0.100], [5.80, 0.080, 0.035], [6.10, 0.030, 0.004],
  ];
  const cols = 13;
  const grid = keys.map(([z, w, h]) => {
    const f = fuseAt(z);
    const top = f.yc + f.h;
    const row = [];
    for (let k = 0; k < cols; k++) {
      const a = (Math.PI * k) / (cols - 1);
      row.push([w * Math.cos(a), top - 0.03 + h * Math.sin(a), z]);
    }
    return row;
  });
  mesh.loft(grid, 'SkinGrayDark', { autoOrient: false, flip: false, closedU: false });
}

// ---------------------------------------------------------------------------
// Bubble canopy, windscreen arch, rear bow and canopy sill frames
// ---------------------------------------------------------------------------
const CANOPY_BASE_Y = 0.40;
const CANOPY_STATIONS = [
  [-5.56, 0.035, 0.030], [-5.42, 0.140, 0.220], [-5.20, 0.235, 0.420], [-4.90, 0.315, 0.600],
  [-4.55, 0.375, 0.730], [-4.15, 0.405, 0.810], [-3.75, 0.405, 0.810], [-3.35, 0.380, 0.750],
  [-2.95, 0.330, 0.635], [-2.62, 0.265, 0.480], [-2.42, 0.185, 0.300], [-2.30, 0.095, 0.120],
];
function canopyAt(z) {
  const S = CANOPY_STATIONS;
  if (z <= S[0][0]) return { w: S[0][1], h: S[0][2] };
  if (z >= S[S.length - 1][0]) { const s = S[S.length - 1]; return { w: s[1], h: s[2] }; }
  for (let i = 0; i < S.length - 1; i++) {
    if (z >= S[i][0] && z <= S[i + 1][0]) {
      const t = (z - S[i][0]) / (S[i + 1][0] - S[i][0]);
      return { w: lerp(S[i][1], S[i + 1][1], t), h: lerp(S[i][2], S[i + 1][2], t) };
    }
  }
  const L = S[S.length - 1];
  return { w: L[1], h: L[2] };
}
function canopyPoint(z, a) {
  const { w, h } = canopyAt(z);
  return [w * Math.cos(a), CANOPY_BASE_Y + h * (0.5 + 0.5 * Math.sin(a)), z];
}
function canopyRadial(z, a) {
  const { w, h } = canopyAt(z);
  return norm([Math.cos(a) / Math.max(0.03, w), Math.sin(a) / Math.max(0.03, h * 0.5), 0]);
}

function canopyArch(mesh, z, width, mat) {
  const N = 26;
  const zA = z - width * 0.5, zB = z + width * 0.5;
  const lo = [], hi = [];
  for (let k = 0; k <= N; k++) {
    const a = (Math.PI * 0.5) * (1 - Math.cos((Math.PI * k) / N)); // 0 .. pi, denser at ends
    const n = canopyRadial(z, a);
    lo.push(add(canopyPoint(zA, a), mul(n, 0.011)));
    hi.push(add(canopyPoint(zB, a), mul(n, 0.011)));
  }
  for (let k = 0; k < N; k++) {
    const am = (Math.PI * k) / N;
    const out = canopyRadial(z, clamp(am, 0.05, Math.PI - 0.05));
    mesh.triOut(lo[k], lo[k + 1], hi[k + 1], mat, out);
    mesh.triOut(lo[k], hi[k + 1], hi[k], mat, out);
  }
}

function buildCanopy(mesh) {
  const grid = [];
  const zSteps = 30;
  for (let i = 0; i <= zSteps; i++) {
    const z = lerp(-5.56, -2.30, i / zSteps);
    const row = [];
    for (let s = 0; s < 28; s++) row.push(canopyPoint(z, (Math.PI * 2 * s) / 28));
    grid.push(row);
  }
  mesh.loft(grid, 'CanopyGlass', { autoOrient: true, closedU: true });

  // Windscreen arch and rear canopy bow.
  canopyArch(mesh, -5.34, 0.075, 'SkinFrame');
  canopyArch(mesh, -2.45, 0.085, 'SkinFrame');

  // Canopy sill frame along both sides where the bubble meets the fuselage.
  for (const side of [-1, 1]) {
    const zStepsS = 24;
    // Angle (on this side of the bubble) where the dome crosses the fuselage top.
    const sillAngle = (z) => {
      const { w, h } = canopyAt(z);
      const yc = CANOPY_BASE_Y + h * 0.5, ry = h * 0.5;
      let lo = -Math.PI * 0.5, hi = 0.0;
      for (let it = 0; it < 26; it++) {
        const mid = (lo + hi) * 0.5;
        const dy = yc + ry * Math.sin(mid);
        if (w * Math.cos(mid) - fuseHalfWidthAt(z, dy) < 0) lo = mid; else hi = mid;
      }
      return (lo + hi) * 0.5;
    };
    const sillPt = (z, da) => {
      const a = sillAngle(z) + da;
      const ang = side > 0 ? a : Math.PI - a;
      const nrm = canopyRadial(z, ang);
      return add(canopyPoint(z, ang), mul([nrm[0], nrm[1], 0], 0.011));
    };
    const lower = [], upper = [];
    for (let i = 0; i <= zStepsS; i++) {
      const z = lerp(-5.40, -2.44, i / zStepsS);
      lower.push(sillPt(z, -0.045));
      upper.push(sillPt(z, 0.075));
    }
    for (let i = 0; i < zStepsS; i++) {
      const out = norm([side * 0.74, 0.67, 0]);
      mesh.triOut(lower[i], lower[i + 1], upper[i + 1], 'SkinFrame', out);
      mesh.triOut(lower[i], upper[i + 1], upper[i], 'SkinFrame', out);
    }
  }
}

// ---------------------------------------------------------------------------
// Forebody details: pitot boom, angle-of-attack vanes, gun port, blade antennas
// ---------------------------------------------------------------------------
function buildForebodyDetails(mesh) {
  // Pitot boom ahead of the radome tip.
  mesh.lathe(0, 0, [
    [-8.05, 0.002, 'DarkMetal'], [-8.02, 0.012, 'DarkMetal'], [-7.64, 0.018, 'DarkMetal'],
    [-7.46, 0.028, 'DarkMetal'], [-7.41, 0.052, 'SkinFrame'], [-7.35, 0.036, 'SkinFrame'],
  ], 14);

  // Angle-of-attack vanes on both sides of the nose.
  for (const sx of [-1, 1]) {
    const z0 = -6.74, z1 = -6.56;
    const xr = sx * 0.298, xt = sx * 0.392;
    const y = 0.10;
    const top = 0.011;
    const rA = [xr, y, z0], rB = [xr, y, z1], tA = [xt, y, z0 + 0.045], tB = [xt, y, z1];
    mesh.quadOut(rA, rB, tB, tA, 'SkinFrame', [0, 1, 0]);
    mesh.quadOut(rA, rB, tB, tA, 'SkinFrame', [0, -1, 0]);
    void top;
  }

  // M61 gun port on the left side above the wing root.
  {
    const zc = -1.05, yc = 0.30;
    const xAt = fuseHalfWidthAt(zc, yc) + 0.004;
    const out = norm([-1, 0.16, 0]);
    const segs = 16;
    const disc = (ry, rz, mat, off) => {
      const pts = [];
      for (let i = 0; i <= segs; i++) {
        const a = (Math.PI * 2 * i) / segs;
        pts.push([-xAt - off, yc + Math.sin(a) * ry, zc + Math.cos(a) * rz]);
      }
      mesh.fan([-xAt - off * 0.7, yc, zc], pts, mat, out);
    };
    disc(0.105, 0.155, 'SkinGrayDark', 0.006);
    disc(0.068, 0.112, 'GasketRubber', 0.014);
  }

  // Blade antennas on the dorsal spine.
  for (const [z0, len, hgt] of [[-1.15, 0.26, 0.19], [1.55, 0.20, 0.15], [3.15, 0.17, 0.13]]) {
    const yBase = fuseAt(z0).yc + fuseAt(z0).h + 0.09;
    const a = [0, yBase, z0], b = [0, yBase, z0 + len];
    const c = [0, yBase + hgt, z0 + len * 0.72], d = [0, yBase + hgt, z0 + len * 0.94];
    mesh.quadOut(a, b, d, c, 'SkinFrame', [1, 0, 0]);
    mesh.quadOut(a, b, d, c, 'SkinFrame', [-1, 0, 0]);
  }

  // Small blade antenna under the nose.
  {
    const z0 = -5.25, len = 0.20, drop = 0.15;
    const yb = fuseAt(z0).yc - fuseAt(z0).h + 0.02;
    const a = [0, yb, z0], b = [0, yb, z0 + len], c = [0, yb - drop, z0 + len * 0.72], d = [0, yb - drop, z0 + len * 0.94];
    mesh.quadOut(a, b, d, c, 'SkinFrame', [1, 0, 0]);
    mesh.quadOut(a, b, d, c, 'SkinFrame', [-1, 0, 0]);
  }
}

// ---------------------------------------------------------------------------
// Chin intake
// ---------------------------------------------------------------------------
const INTAKE_KEYS = [
  // [z, halfW, halfH, yc]
  [-4.62, 0.435, 0.325, -0.700],
  [-4.56, 0.455, 0.345, -0.700],
  [-4.20, 0.470, 0.350, -0.665],
  [-3.55, 0.490, 0.350, -0.600],
  [-2.85, 0.510, 0.335, -0.520],
  [-2.10, 0.530, 0.300, -0.430],
  [-1.35, 0.560, 0.250, -0.340],
  [-0.65, 0.590, 0.190, -0.240],
  [-0.05, 0.600, 0.120, -0.140],
];
function intakeAt(z) {
  const S = INTAKE_KEYS;
  if (z <= S[0][0]) return { w: S[0][1], h: S[0][2], yc: S[0][3] };
  if (z >= S[S.length - 1][0]) { const s = S[S.length - 1]; return { w: s[1], h: s[2], yc: s[3] }; }
  for (let i = 0; i < S.length - 1; i++) {
    if (z >= S[i][0] && z <= S[i + 1][0]) {
      const t = (z - S[i][0]) / (S[i + 1][0] - S[i][0]);
      return { w: lerp(S[i][1], S[i + 1][1], t), h: lerp(S[i][2], S[i + 1][2], t), yc: lerp(S[i][3], S[i + 1][3], t) };
    }
  }
  const L = S[S.length - 1];
  return { w: L[1], h: L[2], yc: L[3] };
}

function intakeArc(z, a0, a1, count) {
  const { w, h, yc } = intakeAt(z);
  const row = [];
  for (let i = 0; i < count; i++) {
    const a = lerp(a0, a1, i / (count - 1));
    const ca = Math.cos(a), sa = Math.sin(a);
    const e = 2 / 2.8;
    row.push([w * Math.sign(ca) * Math.pow(Math.abs(ca), e), yc + h * Math.sign(sa) * Math.pow(Math.abs(sa), e), z]);
  }
  return row;
}

function buildIntake(mesh) {
  // Glossy intake lip band around the mouth.
  const lipGrid = [-4.62, -4.585, -4.55, -4.52].map((z) => {
    const { w, h, yc } = intakeAt(z);
    return roundedRing(z, w, h, yc, 2.8, 36);
  });
  mesh.loft(lipGrid, 'SkinGrayLight', { autoOrient: true, closedU: true });

  // Rear duct body split along the upper/lower paint line.
  const stations = [];
  for (let z = -4.52; z <= -0.0501; z += 0.11) stations.push(z);
  stations.push(-0.05);
  const upper = [], lower = [];
  for (const z of stations) {
    const { h } = intakeAt(z);
    const aw = Math.asin(Math.min(0.9, Math.pow(0.02 / Math.max(0.03, h), 2.8 / 2)));
    upper.push(intakeArc(z, aw, Math.PI - aw, 18));
    lower.push(intakeArc(z, Math.PI - aw, Math.PI * 2 + aw, 14));
  }
  mesh.loft(upper, 'SkinGrayDark', { autoOrient: false, flip: false, closedU: false });
  mesh.loft(lower, 'SkinGrayLight', { autoOrient: false, flip: false, closedU: false });

  // Recessed dark throat so the mouth reads as a deep duct.
  const mouthZ = -4.62;
  const { w: mw, h: mh, yc: myc } = intakeAt(mouthZ);
  const ringA = roundedRing(mouthZ - 0.004, mw * 0.985, mh * 0.985, myc, 2.8, 32);
  const ringB = roundedRing(mouthZ + 0.34, mw * 0.80, mh * 0.80, myc + 0.01, 2.8, 32);
  const n = ringA.length;
  for (let s = 0; s < n; s++) {
    const s1 = (s + 1) % n;
    const pA0 = ringA[s], pA1 = ringA[s1], pB0 = ringB[s], pB1 = ringB[s1];
    const cq = mul(add(add(pA0, pA1), add(pB0, pB1)), 0.25);
    const out = norm([-cq[0] * 1.2, -(cq[1] - myc) * 1.2, -1.0]);
    mesh.triOut(pA0, pA1, pB1, 'GasketRubber', out);
    mesh.triOut(pA0, pB1, pB0, 'GasketRubber', out);
  }
  const platePts = roundedRing(mouthZ + 0.34, mw * 0.80, mh * 0.80, myc + 0.01, 2.8, 32);
  mesh.fan([0, myc + 0.01, mouthZ + 0.34], platePts.concat([platePts[0]]), 'GasketRubber', [0, 0, -1]);

  // Splitter slot shadow where the intake upper lip meets the forebody sides.
  for (const sx of [-1, 1]) {
    const pts = [];
    for (let i = 0; i <= 6; i++) {
      const z = lerp(-4.58, -3.70, i / 6);
      const hw = fuseHalfWidthAt(z, -0.42);
      pts.push([sx * (hw + 0.004), -0.42 - 0.02 * (i / 6), z]);
    }
    const top = pts.map((p) => [p[0], p[1] + 0.045, p[2]]);
    for (let i = 0; i < 6; i++) {
      const out = norm([sx, 0.25, 0]);
      mesh.triOut(pts[i], pts[i + 1], top[i + 1], 'GasketRubber', out);
      mesh.triOut(pts[i], top[i + 1], top[i], 'GasketRubber', out);
    }
  }
}

// ---------------------------------------------------------------------------
// Wings, LERX, hardpoints, wingtip rails and AIM-9 missiles
// ---------------------------------------------------------------------------
const WING = {
  rootX: 0.55, tipX: 4.66, totalTE: 2.30, hingeZ: 1.80,
  yc: (x) => 0.03 - 0.06 * clamp((x - 0.55) / 4.11, 0, 1),
  le: (x) => -2.60 + 0.8391 * Math.abs(x),
  halfThick: (x) => 0.5 * (0.23 + (0.07 - 0.23) * clamp((Math.abs(x) - 0.55) / 4.11, 0, 1)),
};
function nacaProfile(s) {
  if (s <= 0) return 0;
  if (s >= 1) return 0.03;
  const t = 0.2969 * Math.sqrt(s) - 0.1260 * s - 0.3516 * s * s + 0.2843 * s * s * s - 0.1036 * s * s * s * s;
  return Math.max(0, t / 0.1002);
}
function wingUpperY(x, z) {
  const ax = Math.abs(x);
  const le = WING.le(ax);
  const s = clamp((z - le) / (WING.totalTE - le), 0, 1);
  return WING.yc(ax) + WING.halfThick(ax) * nacaProfile(s);
}
function wingLowerY(x, z) {
  const ax = Math.abs(x);
  const le = WING.le(ax);
  const s = clamp((z - le) / (WING.totalTE - le), 0, 1);
  return WING.yc(ax) - WING.halfThick(ax) * nacaProfile(s);
}

// Closed airfoil ring from LE back to the fixed trailing edge (hinge line).
function surfaceRing(x, le, teFixed, halfThick, yc, totalTE, n = 9) {
  const ring = [];
  const chordTot = totalTE - le;
  const sEnd = clamp((teFixed - le) / chordTot, 0.05, 0.94);
  const sAt = (i) => sEnd * Math.pow(i / n, 1.15);
  for (let i = 0; i <= n; i++) {
    const s = sAt(i);
    ring.push([x, yc + halfThick * nacaProfile(s), le + s * chordTot]);
  }
  for (let i = n - 1; i >= 1; i--) {
    const s = sAt(i);
    ring.push([x, yc - halfThick * nacaProfile(s), le + s * chordTot]);
  }
  return ring;
}

function buildWingSide(mesh, sx) {
  // Main cropped-delta wing (40 deg leading-edge sweep, straight trailing edge).
  const xs = [0.55, 0.90, 1.28, 1.70, 2.15, 2.62, 3.08, 3.52, 3.95, 4.33, 4.66];
  const grid = xs.map((x) => surfaceRing(sx * x, WING.le(x), WING.hingeZ, WING.halfThick(x), WING.yc(x), WING.totalTE, 9));
  mesh.loft(grid, (c) => (c[1] > WING.yc(Math.abs(c[0])) ? 'SkinGrayDark' : 'SkinGrayLight'), { autoOrient: true });

  // Blended LERX strake from the forebody side into the wing root.
  const lerxKeys = [[0.30, -3.72], [0.55, -3.48], [0.80, -3.08], [1.05, -2.58], [1.30, -2.02], [1.55, -1.30]];
  const lerxLE = (x) => {
    for (let i = 0; i < lerxKeys.length - 1; i++) {
      if (x >= lerxKeys[i][0] && x <= lerxKeys[i + 1][0]) {
        const t = (x - lerxKeys[i][0]) / (lerxKeys[i + 1][0] - lerxKeys[i][0]);
        const st = t * t * (3 - 2 * t);
        return lerp(lerxKeys[i][1], lerxKeys[i + 1][1], st);
      }
    }
    return x <= lerxKeys[0][0] ? lerxKeys[0][1] : lerxKeys[lerxKeys.length - 1][1];
  };
  const lerxXs = [0.30, 0.52, 0.72, 0.92, 1.12, 1.32, 1.55];
  const lerxTE = -0.55;
  const lerxGrid = lerxXs.map((x) => surfaceRing(sx * x, lerxLE(x), lerxTE, WING.halfThick(x) * 0.96, WING.yc(x) + 0.006, lerxTE, 8));
  mesh.loft(lerxGrid, (c) => (c[1] > WING.yc(Math.abs(c[0])) + 0.006 ? 'SkinGrayDark' : 'SkinGrayLight'), { autoOrient: true });

  // Leading-edge flap seam on the upper wing.
  {
    const A = [], B = [];
    const zSeam = (x) => {
      const le = WING.le(x);
      return le + 0.145 * (WING.totalTE - le);
    };
    for (let i = 0; i <= 14; i++) {
      const x = lerp(1.20, 4.52, i / 14);
      const z = zSeam(x);
      A.push([sx * x, wingUpperY(x, z - 0.010) + 0.003, z - 0.010]);
      B.push([sx * x, wingUpperY(x, z + 0.010) + 0.003, z + 0.010]);
    }
    for (let i = 0; i < 14; i++) {
      const x = lerp(1.20, 4.52, (i + 0.5) / 14);
      const out = norm([0, 1, -0.35]);
      mesh.triOut(A[i], A[i + 1], B[i + 1], 'SkinPanelLine', out);
      mesh.triOut(A[i], B[i + 1], B[i], 'SkinPanelLine', out);
    }
  }

  // Three slim underwing pylons (empty stations 3, 4 and 7).
  for (const px of [2.05, 2.95, 3.80]) {
    const le = WING.le(px);
    const pz = le + 1.55;
    const ycP = WING.yc(px) - 0.165;
    const prof = [[pz - 0.78, 0.030, 0.060], [pz - 0.56, 0.050, 0.110], [pz + 0.42, 0.050, 0.110], [pz + 0.70, 0.024, 0.050]];
    const pg = prof.map(([z, w, h]) => roundedRing(z, w, h, ycP, 2.4, 14).map((p) => [sx * px + p[0], p[1], p[2]]));
    mesh.loft(pg, 'SkinGrayDark', { autoOrient: true });
  }

  // Wingtip missile launch rail.
  const railX = sx * 4.705;
  {
    const prof = [[0.80, 0.020, 0.020], [0.96, 0.052, 0.070], [1.60, 0.052, 0.070], [2.36, 0.046, 0.060], [2.53, 0.018, 0.022]];
    const rg = prof.map(([z, w, h]) => roundedRing(z, w, h, -0.050, 2.3, 14).map((p) => [railX + p[0], p[1], p[2]]));
    mesh.loft(rg, 'SkinGrayDark', { autoOrient: true });
  }

  // AIM-9-class wingtip missile (white body, dark seeker, cruciform fins).
  const mx = sx * 4.77, my = -0.045;
  mesh.lathe(mx, my, [
    [0.32, 0.002, 'DarkMetal'], [0.36, 0.032, 'DarkMetal'], [0.50, 0.062, 'DarkMetal'],
    [0.62, 0.066, 'DarkMetal'], [0.64, 0.066, 'SkinMissileGray'], [0.82, 0.066, 'SkinMissileWhite'],
    [2.96, 0.066, 'SkinMissileWhite'], [3.04, 0.062, 'SkinMissileGray'], [3.18, 0.052, 'SkinNozzle'],
    [3.24, 0.040, 'GasketRubber'],
  ], 18);
  mesh.discZ([mx, my, 3.24], 0.040, 0.040, 'GasketRubber', 14, 1);
  // Four canard fins and four tail fins.
  for (let k = 0; k < 4; k++) {
    const th = (Math.PI * 0.5) * k;
    const d = [Math.cos(th), Math.sin(th)];
    const tan = [-Math.sin(th), Math.cos(th), 0];
    const fin = (zr0, zr1, zt0, zt1, r0, r1, mat) => {
      const P = (r, z) => [mx + d[0] * r, my + d[1] * r, z];
      const a = P(r0, zr0), b = P(r0, zr1), c = P(r1, zt1), e = P(r1, zt0);
      mesh.quadOut(a, b, c, e, mat, tan);
      mesh.quadOut(a, b, c, e, mat, mul(tan, -1));
    };
    fin(0.86, 1.04, 0.94, 1.04, 0.060, 0.135, 'SkinMissileGray');
    fin(2.78, 3.16, 2.98, 3.16, 0.060, 0.215, 'SkinMissileGray');
  }
}

function buildWings(mesh) {
  buildWingSide(mesh, 1);
  buildWingSide(mesh, -1);
}

// ---------------------------------------------------------------------------
// Tail: all-moving stabilators, swept fin with dorsal root, ventral fins, ECM pod
// ---------------------------------------------------------------------------
const STAB = {
  rootX: 0.30, tipX: 2.82, hingeZ: 6.88, totalTE: 7.38, y: 0.05,
  le: (x) => 4.55 + Math.max(0, x - 0.30) * 0.781,
  halfThick: (x) => 0.5 * (0.18 + (0.07 - 0.18) * clamp((x - 0.30) / 2.52, 0, 1)),
};
function buildStabilatorSide(mesh, sx) {
  const xs = [0.30, 0.62, 0.96, 1.30, 1.64, 1.98, 2.32, 2.60, 2.82];
  const grid = xs.map((x) => surfaceRing(sx * x, STAB.le(x), STAB.hingeZ, STAB.halfThick(x), STAB.y, STAB.totalTE, 8));
  mesh.loft(grid, (c) => (c[1] > STAB.y ? 'SkinGrayDark' : 'SkinGrayLight'), { autoOrient: true });
}

const FIN_SECTIONS = [
  // [y, zLE, zTE (rudder hinge line), halfThick]
  [0.30, 3.05, 6.55, 0.260],
  [0.90, 3.75, 6.75, 0.225],
  [1.60, 4.50, 6.99, 0.190],
  [2.30, 5.25, 7.23, 0.150],
  [2.85, 5.82, 7.41, 0.115],
  [3.28, 6.32, 7.56, 0.070],
];
function finAt(y) {
  const S = FIN_SECTIONS;
  if (y <= S[0][0]) return { zLE: S[0][1], zTE: S[0][2], th: S[0][3] };
  if (y >= S[S.length - 1][0]) { const s = S[S.length - 1]; return { zLE: s[1], zTE: s[2], th: s[3] }; }
  for (let i = 0; i < S.length - 1; i++) {
    if (y >= S[i][0] && y <= S[i + 1][0]) {
      const t = (y - S[i][0]) / (S[i + 1][0] - S[i][0]);
      return { zLE: lerp(S[i][1], S[i + 1][1], t), zTE: lerp(S[i][2], S[i + 1][2], t), th: lerp(S[i][3], S[i + 1][3], t) };
    }
  }
  const L = S[S.length - 1];
  return { zLE: L[1], zTE: L[2], th: L[3] };
}
function finRing(y, k, n = 9) {
  const ring = [];
  const chord = k.zTE - k.zLE;
  for (let i = 0; i <= n; i++) {
    const u = Math.pow(i / n, 1.1);
    ring.push([k.th * nacaProfile(u), y, k.zLE + u * chord]);
  }
  for (let i = n - 1; i >= 1; i--) {
    const u = Math.pow(i / n, 1.1);
    ring.push([-k.th * nacaProfile(u), y, k.zLE + u * chord]);
  }
  return ring;
}
function finPoint(y, z, side, off) {
  const k = finAt(y);
  const u = clamp((z - k.zLE) / Math.max(0.25, k.zTE - k.zLE), 0, 1);
  return [side * (k.th * Math.max(0, nacaProfile(u)) + off), y, z];
}

// Low-visibility star-and-bar insignia mapped onto a surface via map(a, b).
function drawStarAndBar(mesh, map, outward, mat, r, gap) {
  const off = gap;
  const P = (a, b) => map(a, b, off);
  // Circle outline ring around the star.
  const segs = 28;
  const ringA = [], ringB = [];
  for (let i = 0; i <= segs; i++) {
    const a = (Math.PI * 2 * i) / segs;
    ringA.push(P(Math.cos(a) * r * 1.16, Math.sin(a) * r * 1.16));
    ringB.push(P(Math.cos(a) * r * 1.31, Math.sin(a) * r * 1.31));
  }
  for (let i = 0; i < segs; i++) {
    mesh.triOut(ringA[i], ringA[i + 1], ringB[i + 1], mat, outward);
    mesh.triOut(ringA[i], ringB[i + 1], ringB[i], mat, outward);
  }
  // Five-point star.
  const star = [];
  for (let i = 0; i < 10; i++) {
    const a = -Math.PI * 0.5 + (Math.PI * i) / 5;
    const rr = (i % 2 === 0) ? r * 0.98 : r * 0.42;
    star.push(P(Math.cos(a) * rr, -Math.sin(a) * rr));
  }
  const center = P(0, 0);
  for (let i = 0; i < 10; i++) mesh.triOut(center, star[i], star[(i + 1) % 10], mat, outward);
  // Horizontal bars with rounded outer ends.
  for (const s of [-1, 1]) {
    const x0 = 1.42 * r, x1 = 2.50 * r, hh = 0.30 * r;
    const a = P(s * x0, -hh), b = P(s * x1, -hh), c = P(s * x1, hh), d = P(s * x0, hh);
    mesh.triOut(a, b, c, mat, outward);
    mesh.triOut(a, c, d, mat, outward);
    // outer rounded cap
    const capC = P(s * (x1 + 0.001), 0);
    const capPts = [];
    for (let i = 0; i <= 6; i++) {
      const ang = -Math.PI * 0.5 + (Math.PI * i) / 6;
      capPts.push(P(s * (x1 + Math.cos(ang) * hh), Math.sin(ang) * hh));
    }
    for (let i = 0; i < 6; i++) mesh.triOut(capC, capPts[i], capPts[i + 1], mat, outward);
  }
}

// 5x7 block font for low-visibility tail codes and serials.
const FONT = {
  '0': ['01110','10001','10011','10101','11001','10001','01110'],
  '1': ['00100','01100','00100','00100','00100','00100','01110'],
  '2': ['01110','10001','00001','00010','00100','01000','11111'],
  '3': ['11110','00001','00001','01110','00001','00001','11110'],
  '4': ['00010','00110','01010','10010','11111','00010','00010'],
  '5': ['11111','10000','11110','00001','00001','10001','01110'],
  '6': ['00110','01000','10000','11110','10001','10001','01110'],
  '7': ['11111','00001','00010','00100','01000','01000','01000'],
  '8': ['01110','10001','10001','01110','10001','10001','01110'],
  '9': ['01110','10001','10001','01111','00001','00010','01100'],
  'S': ['01111','10000','10000','01110','00001','00001','11110'],
  'W': ['10001','10001','10001','10101','10101','10101','01010'],
  'H': ['10001','10001','10001','11111','10001','10001','10001'],
  'L': ['10000','10000','10000','10000','10000','10000','11111'],
  'U': ['10001','10001','10001','10001','10001','10001','01110'],
  'A': ['01110','10001','10001','11111','10001','10001','10001'],
  'F': ['11111','10000','10000','11110','10000','10000','10000'],
  'R': ['11110','10001','10001','11110','10100','10010','10001'],
  'C': ['01110','10001','10000','10000','10000','10001','01110'],
  'E': ['11111','10000','10000','11110','10000','10000','11111'],
  'I': ['01110','00100','00100','00100','00100','00100','01110'],
  '-': ['00000','00000','00000','11111','00000','00000','00000'],
};
function drawFinText(mesh, text, side, zCenter, yBottom, height, mat) {
  const cell = height / 7;
  const adv = 6.0 * cell;
  const totalW = text.length * adv - cell;
  const dir = side < 0 ? 1 : -1;
  const out = [side, 0, 0];
  let cursor = side < 0 ? (zCenter - totalW * 0.5) : (zCenter + totalW * 0.5);
  for (const ch of text) {
    const glyph = FONT[ch];
    if (!glyph) { cursor += dir * adv; continue; }
    for (let row = 0; row < 7; row++) {
      for (let col = 0; col < 5; col++) {
        if (glyph[row][col] !== '1') continue;
        const zA = cursor + dir * col * cell;
        const zB = zA + dir * cell;
        const yT = yBottom + (7 - row) * cell;
        const yB = yBottom + (6 - row) * cell;
        const p0 = finPoint(yB, zA, side, 0.012), p1 = finPoint(yB, zB, side, 0.012);
        const p2 = finPoint(yT, zB, side, 0.012), p3 = finPoint(yT, zA, side, 0.012);
        mesh.triOut(p0, p1, p2, mat, out);
        mesh.triOut(p0, p2, p3, mat, out);
      }
    }
    cursor += dir * adv;
  }
}

function buildTail(mesh) {
  buildStabilatorSide(mesh, 1);
  buildStabilatorSide(mesh, -1);

  // Vertical fin up to the rudder hinge line.
  const ys = [0.30, 0.55, 0.90, 1.25, 1.60, 1.95, 2.30, 2.60, 2.85, 3.08, 3.28];
  const finGrid = ys.map((y) => finRing(y, finAt(y), 9));
  mesh.loft(finGrid, 'SkinGrayDark', { autoOrient: true });

  // Fin-tip ECM bullet fairing at the trailing edge.
  mesh.lathe(0, 3.17, [
    [7.26, 0.020, 'SkinGrayDark'], [7.40, 0.068, 'SkinGrayDark'], [7.62, 0.075, 'SkinGrayDark'],
    [7.82, 0.060, 'SkinGrayDark'], [7.96, 0.030, 'SkinGrayDark'], [8.00, 0.006, 'SkinGrayDark'],
  ], 16);

  // Ventral fins under the aft fuselage, canted outward.
  for (const sx of [-1, 1]) {
    const keys = [
      // [y, zLE, zTE, halfThick, xOut]
      [-0.38, 4.65, 5.70, 0.055, 0.42],
      [-0.70, 4.95, 5.86, 0.045, 0.52],
      [-1.00, 5.30, 6.02, 0.030, 0.61],
    ];
    const vg = keys.map(([y, zl, zt, th, xo]) => {
      const k = { zLE: zl, zTE: zt, th };
      return finRing(y, k, 6).map((p) => [sx * xo + p[0], p[1], p[2]]);
    });
    mesh.loft(vg, 'SkinGrayDark', { autoOrient: true });
  }

  // Low-visibility markings on both fin sides: star-and-bar, tail code, serial.
  for (const side of [-1, 1]) {
    drawStarAndBar(mesh,
      (du, dv, off) => finPoint(1.42 + dv, 5.22 + du, side, off),
      [side, 0, 0], 'SkinMarkLight', 0.255, 0.012);
    drawFinText(mesh, 'SW', side, 5.80, 1.94, 0.36, 'SkinMarkLight');
    drawFinText(mesh, '93-0546', side, 5.92, 1.68, 0.125, 'SkinMarkLight');
  }
}

// ---------------------------------------------------------------------------
// F110-class turkeys-feather exhaust nozzle
// ---------------------------------------------------------------------------
function buildNozzle(mesh) {
  const cx = 0, cy = 0.05;
  // Outer convergent shroud.
  mesh.lathe(cx, cy, [
    [6.42, 0.490, 'SkinNozzleDark'], [6.58, 0.515, 'SkinNozzle'], [6.92, 0.515, 'SkinNozzle'],
    [7.24, 0.485, 'SkinNozzle'], [7.50, 0.440, 'SkinNozzleDark'], [7.62, 0.412, 'SkinNozzleDark'],
  ], 36);

  // Individually segmented petals over the aft shroud ("turkey feathers").
  const petals = 20;
  const petalMats = ['SkinNozzle', 'SkinNozzleDark', 'SkinNozzle', 'SkinPetalHot', 'SkinNozzle'];
  for (let i = 0; i < petals; i++) {
    const a0 = (Math.PI * 2 * i) / petals + 0.020;
    const a1 = (Math.PI * 2 * (i + 1)) / petals - 0.020;
    const mat = petalMats[i % petalMats.length];
    const P = (r, a, z) => [cx + r * Math.cos(a), cy + r * Math.sin(a), z];
    const rA0 = 0.532, rA1 = 0.425;
    const p00 = P(rA0, a0, 6.86), p01 = P(rA0, a1, 6.86), p10 = P(rA1, a0, 7.635), p11 = P(rA1, a1, 7.635);
    const am = (a0 + a1) * 0.5;
    const out = norm([Math.cos(am), Math.sin(am), 0.22]);
    mesh.quadOut(p00, p01, p11, p10, mat, out);
    // Raised dark edge rib beside each petal.
    const e0 = P(rA0 + 0.008, a0 - 0.006, 6.88), e1 = P(rA0 + 0.008, a0 + 0.012, 6.88);
    const e2 = P(rA1 + 0.008, a0 + 0.012, 7.64), e3 = P(rA1 + 0.008, a0 - 0.006, 7.64);
    mesh.quadOut(e0, e1, e2, e3, 'SkinNozzleDark', norm([Math.cos(a0), Math.sin(a0), 0.1]));
  }

  // Inner liner facing the throat (aft -> forward rows face inward naturally).
  mesh.lathe(cx, cy, [
    [7.62, 0.395, 'GasketRubber'], [7.52, 0.375, 'GasketRubber'], [7.36, 0.345, 'SkinNozzleDark'], [7.22, 0.320, 'GasketRubber'],
  ], 30);
  // Deep throat plate and a recessed turbine face with a subtle warm core.
  mesh.discZ([cx, cy, 7.24], 0.320, 0.320, 'GasketRubber', 28, 1);
  mesh.discZ([cx, cy, 7.27], 0.175, 0.175, 'ExhaustGlow', 24, 1);
  mesh.discZ([cx, cy, 7.282], 0.060, 0.060, 'GasketRubber', 16, 1);
}

// ---------------------------------------------------------------------------
// Low-visibility wing insignia
// ---------------------------------------------------------------------------
function buildMarkings(mesh) {
  // Upper left wing (star top point toward the nose).
  drawStarAndBar(mesh,
    (du, dv, off) => [-2.68 + du, wingUpperY(2.68 + Math.abs(du), 0.74 - dv) + off, 0.74 - dv],
    [0, 1, 0], 'SkinMarkLight', 0.215, 0.010);
  // Lower right wing.
  drawStarAndBar(mesh,
    (du, dv, off) => [2.68 + du, wingLowerY(2.68 + Math.abs(du), 0.74 - dv) - off, 0.74 - dv],
    [0, -1, 0], 'SkinMarkDark', 0.215, 0.010);
}

// ---------------------------------------------------------------------------
// Build
// ---------------------------------------------------------------------------
const mesh = new Mesh();
buildFuselage(mesh);
buildSpine(mesh);
buildCanopy(mesh);
buildForebodyDetails(mesh);
buildIntake(mesh);
buildWings(mesh);
buildTail(mesh);
buildNozzle(mesh);
buildMarkings(mesh);
writeObj('f16', mesh, MATERIALS);
