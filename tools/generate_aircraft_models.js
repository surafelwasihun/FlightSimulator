// Original procedural aircraft model generator for FlightSimulator.
// License: CC0 / project-owned original geometry. No external assets are used.
// Generates models/b737.obj|mtl, models/a320.obj|mtl, models/f16.obj|mtl and
// models/cessna172.obj|mtl. Local frame: +X right, +Y up, -Z forward (nose).
'use strict';

const fs = require('fs');
const path = require('path');
const OUT = path.resolve(__dirname, '..', 'models');

const rad = (d) => (d * Math.PI) / 180;
const lerp = (a, b, t) => a + (b - a) * t;
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const len = (a) => Math.sqrt(dot(a, a));
const norm = (a) => { const l = len(a); return l > 1e-9 ? mul(a, 1 / l) : [0, 1, 0]; };

class Mesh {
  constructor() {
    this.groups = new Map(); // material -> array of triangle records
    this.order = [];
  }
  _push(tri, mat) {
    if (!this.groups.has(mat)) { this.groups.set(mat, []); this.order.push(mat); }
    this.groups.get(mat).push(tri);
  }
  tri(a, b, c, mat) {
    let n = cross(sub(b, a), sub(c, a));
    if (len(n) < 1e-9) return;
    n = norm(n);
    this._push({ a, b, c, na: n, nb: n, nc: n }, mat);
  }
  quad(a, b, c, d, mat) { this.tri(a, b, c, mat); this.tri(a, c, d, mat); }
  box(center, half, mat) {
    const [cx, cy, cz] = center, [hx, hy, hz] = half;
    const p = (x, y, z) => [cx + x * hx, cy + y * hy, cz + z * hz];
    const p000 = p(-1, -1, -1), p100 = p(1, -1, -1), p110 = p(1, 1, -1), p010 = p(-1, 1, -1);
    const p001 = p(-1, -1, 1), p101 = p(1, -1, 1), p111 = p(1, 1, 1), p011 = p(-1, 1, 1);
    this.quad(p010, p110, p111, p011, mat); // +Y
    this.quad(p000, p001, p101, p100, mat); // -Y
    this.quad(p000, p100, p110, p010, mat); // -Z
    this.quad(p101, p001, p011, p111, mat); // +Z
    this.quad(p001, p000, p010, p011, mat); // -X
    this.quad(p100, p101, p111, p110, mat); // +X
  }
  // grid[v][u] smooth surface. closedU wraps u. Auto-orients closed lofts outward.
  loft(grid, matFn, opts = {}) {
    const closedU = opts.closedU !== false;
    const autoOrient = opts.autoOrient !== false;
    const nv = grid.length, nu = grid[0].length;
    let flip = !!opts.flip;
    if (autoOrient) {
      // centroid heuristic decides winding
      let cx = 0, cy = 0, cz = 0, cnt = 0;
      for (const ring of grid) for (const p of ring) { cx += p[0]; cy += p[1]; cz += p[2]; cnt++; }
      const c = [cx / cnt, cy / cnt, cz / cnt];
      let score = 0;
      const uMax = closedU ? nu : nu - 1;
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
    const nrm = Array.from({ length: nv }, () => Array.from({ length: nu }, () => [0, 0, 0]));
    const emit = (ia, ib, ic, mat, n) => {
      this._push({ a: grid[ia[0]][ia[1]], b: grid[ib[0]][ib[1]], c: grid[ic[0]][ic[1]],
                   na: nrm[ia[0]][ia[1]], nb: nrm[ib[0]][ib[1]], nc: nrm[ic[0]][ic[1]] }, mat);
    };
    const uMax = closedU ? nu : nu - 1;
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
        const mat = typeof matFn === 'function' ? matFn(center) : matFn;
        faces.push({ a: [v, u], b: [v, u1], c: [v + 1, u1], d: [v + 1, u], mat });
      }
    }
    for (const row of nrm) for (let u = 0; u < nu; u++) row[u] = norm(row[u]);
    for (const f of faces) {
      emit(f.a, f.b, f.c, f.mat);
      emit(f.a, f.c, f.d, f.mat);
    }
  }
  // Adds a closed circle/ellipse patch facing -Z or +Z (disc)
  disc(center, rx, ry, mat, segs = 20, facing = -1) {
    const [cx, cy, cz] = center;
    for (let s = 0; s < segs; s++) {
      const a0 = (Math.PI * 2 * s) / segs, a1 = (Math.PI * 2 * (s + 1)) / segs;
      const p0 = [cx + Math.cos(a0) * rx, cy + Math.sin(a0) * ry, cz];
      const p1 = [cx + Math.cos(a1) * rx, cy + Math.sin(a1) * ry, cz];
      if (facing < 0) this.tri(center, p1, p0, mat); else this.tri(center, p0, p1, mat);
    }
  }
  // Surface patch offset outward from a fuselage surface function surf(z, theta) -> {p, n}
  patch(surf, z0, z1, a0, a1, mat, offset = 0.02, nu = 3, nv = 3) {
    const grid = [];
    for (let v = 0; v < nv; v++) {
      const z = lerp(z0, z1, v / (nv - 1));
      const ring = [];
      for (let u = 0; u < nu; u++) {
        const a = lerp(a0, a1, u / (nu - 1));
        const s = surf(z, a);
        ring.push(add(s.p, mul(s.n, offset)));
      }
      grid.push(ring);
    }
    this.loft(grid, mat, { closedU: false, autoOrient: false, flip: false });
    // Ensure the patch faces outward: if normals point inward, redo with flip.
    let outwardDot = 0;
    const mid = grid[Math.floor(nv / 2)][Math.floor(nu / 2)];
    const sMid = surf((z0 + z1) * 0.5, (a0 + a1) * 0.5);
    let cnt = 0;
    for (const g of this.order) {
      for (const t of this.groups.get(g)) {
        if (t.a === grid[0][0]) outwardDot += dot(t.na, sMid.n);
      }
    }
    if (outwardDot < 0) {
      // remove the just-added faces and re-add flipped
      const last = this.order[this.order.length - 1];
      const arr = this.groups.get(last);
      arr.splice(Math.max(0, arr.length - 2 * (nu - 1) * (nv - 1)));
      this.loft(grid, mat, { closedU: false, autoOrient: false, flip: true });
    }
    void mid; void cnt;
  }
}

function writeObj(name, mesh, materials) {
  const lines = [];
  lines.push(`# Original procedural model: ${name} (project-owned, CC0)`);
  lines.push(`# Generated by tools/generate_aircraft_models.js`);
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
  const mtl = ['# Original procedural materials (project-owned)', ''];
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
  console.log(`${name}: ${vCount} vertices, ${triCount} triangles`);
}

// ---------------------------------------------------------------------------
// Generic shape builders
// ---------------------------------------------------------------------------
function fuselage(stations, segs = 28) {
  // station: [z, halfW, halfH, yCenter]
  const grid = [];
  for (const [z, w, h, yc] of stations) {
    const ring = [];
    for (let s = 0; s < segs; s++) {
      const a = (Math.PI * 2 * s) / segs;
      ring.push([w * Math.cos(a), yc + h * Math.sin(a), z]);
    }
    grid.push(ring);
  }
  grid.reverse(); // nose (-Z) first; orientation handled by autoOrient
  return grid;
}

function makeFuseSurf(stations) {
  return (z, a) => {
    let i = 0;
    while (i < stations.length - 2 && z > stations[i + 1][0]) i++;
    const s0 = stations[i], s1 = stations[i + 1];
    const t = Math.min(1, Math.max(0, (z - s0[0]) / Math.max(1e-6, s1[0] - s0[0])));
    const w = lerp(s0[1], s1[1], t), h = lerp(s0[2], s1[2], t), yc = lerp(s0[3], s1[3], t);
    const p = [w * Math.cos(a), yc + h * Math.sin(a), z];
    const n = norm([Math.cos(a) / Math.max(0.05, w), Math.sin(a) / Math.max(0.05, h), 0]);
    return { p, n };
  };
}

function airfoilRing(y, zLE, zTE, halfThick, xOffset, m = 7) {
  // returns ring of points around airfoil in (z, y) at span position xOffset (x fixed)
  // order: upper from TE -> LE, then lower LE -> TE
  const c = zTE - zLE;
  const ring = [];
  const shape = (s) => Math.pow(Math.sin(Math.PI * Math.pow(s, 0.78)), 0.85);
  for (let i = m; i >= 0; i--) {
    const s = i / m;
    ring.push([xOffset, y + halfThick * shape(s), zLE + s * c]);
  }
  for (let i = 1; i <= m; i++) {
    const s = i / m;
    ring.push([xOffset, y - halfThick * shape(s), zLE + s * c]);
  }
  return ring;
}

// wing/stabilizer: sections along +X. spec: {rootX, tipX, rootY, tipY, rootLE, tipLE, rootHinge, tipHinge, rootThick, tipThick, stations}
function liftingSurface(spec) {
  const n = spec.stations || 7;
  const grid = [];
  for (let i = 0; i < n; i++) {
    const t = Math.pow(i / (n - 1), 0.9);
    const x = lerp(spec.rootX, spec.tipX, t);
    const y = lerp(spec.rootY, spec.tipY, t);
    const le = lerp(spec.rootLE, spec.tipLE, t);
    const te = lerp(spec.rootHinge, spec.tipHinge, t);
    const th = lerp(spec.rootThick, spec.tipThick, t);
    grid.push(airfoilRing(y, le, te, th * 0.5, x, 6));
  }
  return grid;
}

// nacelle (engine pod) along Z around center (cx, cy): sections [z, radius]
function nacelleRings(cx, cy, sections, segs = 22) {
  const grid = [];
  for (const [z, r] of sections) {
    const ring = [];
    for (let s = 0; s < segs; s++) {
      const a = (Math.PI * 2 * s) / segs;
      ring.push([cx + r * Math.cos(a), cy + r * Math.sin(a), z]);
    }
    grid.push(ring);
  }
  return grid;
}

function verticalFin(spec) {
  // sections along +Y: stations [y, zLE, zTE, halfThick]
  const grid = [];
  for (const [y, zLE, zTE, th] of spec) {
    const ring = [];
    const c = zTE - zLE;
    const m = 6;
    const shape = (s) => Math.pow(Math.sin(Math.PI * Math.pow(s, 0.75)), 0.8);
    // ring in X-Y? loop around airfoil in X(thickness)-Z(chord) plane at height y
    for (let i = m; i >= 0; i--) {
      const s = i / m;
      ring.push([th * shape(s), y, zLE + s * c]);
    }
    for (let i = 1; i <= m; i++) {
      const s = i / m;
      ring.push([-th * shape(s), y, zLE + s * c]);
    }
    grid.push(ring);
  }
  return grid;
}

function horizontalFin(rootX, tipX, rootY, tipY, rootLE, tipLE, rootHinge, tipHinge, rootThick, tipThick, stations = 5) {
  return liftingSurface({ rootX, tipX, rootY, tipY, rootLE, tipLE, rootHinge, tipHinge, rootThick, tipThick, stations });
}

function halfEllipsoid(stations, baseY, segs = 14) {
  // station: [z, halfW, height]; half dome above baseY
  const grid = [];
  for (const [z, w, h] of stations) {
    const ring = [];
    for (let s = 0; s < segs; s++) {
      const a = (Math.PI * 2 * s) / segs;
      ring.push([w * Math.cos(a), baseY + h * (0.5 + 0.5 * Math.sin(a)), z]);
    }
    grid.push(ring);
  }
  return grid;
}

// Material palettes
const MAT = {
  SkinWhite: { kd: [0.90, 0.92, 0.95], ks: [0.68, 0.70, 0.75], ns: 100 },
  SkinGrey: { kd: [0.60, 0.63, 0.67], ks: [0.62, 0.64, 0.69], ns: 90 },
  SkinDark: { kd: [0.15, 0.17, 0.20], ks: [0.55, 0.58, 0.62], ns: 80 },
  SkinBlue: { kd: [0.07, 0.25, 0.60], ks: [0.64, 0.70, 0.82], ns: 104 },
  SkinNavy: { kd: [0.05, 0.10, 0.24], ks: [0.64, 0.70, 0.82], ns: 104 },
  SkinTeal: { kd: [0.03, 0.42, 0.46], ks: [0.62, 0.72, 0.76], ns: 100 },
  SkinRed: { kd: [0.70, 0.08, 0.08], ks: [0.62, 0.55, 0.55], ns: 92 },
  DarkMetal: { kd: [0.24, 0.27, 0.32], ks: [0.88, 0.90, 0.96], ns: 136 },
  WindowGlass: { kd: [0.03, 0.06, 0.11], ks: [0.95, 0.97, 1.0], ns: 200 },
  CanopyGlass: { kd: [0.05, 0.16, 0.28], ks: [1.0, 1.0, 1.0], ke: [0.02, 0.04, 0.08], ns: 220 },
  F16Canopy: { kd: [0.035, 0.090, 0.145], ks: [0.96, 0.98, 1.0], ke: [0.006, 0.014, 0.025], ns: 240 },
  F16Panel: { kd: [0.43, 0.46, 0.50], ks: [0.48, 0.50, 0.54], ns: 62 },
  F16Heat: { kd: [0.36, 0.29, 0.22], ks: [0.88, 0.78, 0.68], ke: [0.025, 0.010, 0.004], ns: 118 },
  F16Petal: { kd: [0.48, 0.51, 0.55], ks: [0.98, 0.98, 1.0], ns: 190 },
  ExhaustGlow: { kd: [0.90, 0.46, 0.16], ks: [0.55, 0.42, 0.28], ke: [0.95, 0.45, 0.12], ns: 48 },
};

function cabinWindows(mesh, surf, zStart, zEnd, step, mat, thetaRightDeg = 12, heightFrac = 0.055) {
  const zLen = 0.26;
  const aR = (thetaRightDeg - heightFrac * 60) * Math.PI / 180;
  const aR1 = (thetaRightDeg + heightFrac * 60) * Math.PI / 180;
  for (let z = zStart; z <= zEnd; z += step) {
    mesh.patch(surf, z, z + zLen, aR, aR1, mat, 0.022, 2, 2);
    mesh.patch(surf, z, z + zLen, Math.PI - aR1, Math.PI - aR, mat, 0.022, 2, 2);
  }
}

// ---------------------------------------------------------------------------
// Boeing 737-800
// ---------------------------------------------------------------------------
function buildB737() {
  const m = new Mesh();
  const stations = [
    [-19.75, 0.04, 0.04, -0.02], [-19.62, 0.28, 0.25, -0.01], [-19.35, 0.62, 0.56, 0.0],
    [-18.90, 1.02, 0.94, 0.01], [-18.35, 1.36, 1.26, 0.02], [-17.75, 1.63, 1.53, 0.02],
    [-17.05, 1.81, 1.74, 0.0], [-16.20, 1.87, 1.86, 0.0], [-14.50, 1.88, 1.88, 0.0],
    [0.0, 1.88, 1.88, 0.0], [10.0, 1.88, 1.88, 0.0], [12.5, 1.84, 1.86, 0.06],
    [14.3, 1.64, 1.72, 0.28], [15.8, 1.30, 1.45, 0.60], [17.2, 0.90, 1.08, 0.98],
    [18.35, 0.52, 0.72, 1.35], [19.2, 0.26, 0.40, 1.60], [19.75, 0.12, 0.18, 1.70],
  ];
  const surf = makeFuseSurf(stations);
  const fuseGrid = fuselage(stations, 30);
  m.loft(fuseGrid, (c) => {
    if (c[2] < -19.35) return 'SkinDark';
    if (c[1] < -1.15) return 'SkinGrey';
    if (c[2] > -17.2 && c[2] < 14.2 && c[1] > -0.46 && c[1] < -0.12) return 'SkinBlue';
    if (c[2] > 14.5) return 'SkinWhite';
    return 'SkinWhite';
  });
  // APU exhaust at tail cone
  m.box([0, 1.70, 19.80], [0.10, 0.10, 0.06], 'DarkMetal');

  // cockpit windows (exterior) - 737 4-pane wrap
  for (const side of [0, 1]) {
    const f = side === 0 ? (a) => a : (a) => Math.PI - a;
    m.patch(surf, -18.42, -17.60, rad(f(48)), rad(f(80)), 'CanopyGlass', 0.028, 3, 2);
    m.patch(surf, -17.55, -16.75, rad(f(16)), rad(f(44)), 'CanopyGlass', 0.028, 3, 2);
  }
  // passenger windows
  cabinWindows(m, surf, -15.4, 13.2, 0.62, 'WindowGlass', 12, 0.06);
  // doors outlines (dark thin patches)
  for (const z of [-15.9, 11.8]) {
    for (const side of [0, 1]) {
      const f = side === 0 ? (a) => a : (a) => Math.PI - a;
      m.patch(surf, z, z + 0.9, rad(f(-22)), rad(f(30)), 'SkinGrey', 0.016, 2, 2);
    }
  }

  // Wings (fixed part up to flap/aileron hinge line)
  const wingSpec = { rootX: 1.80, tipX: 15.4, rootY: -1.02, tipY: 0.72, rootLE: -3.30, tipLE: 4.40, rootHinge: 2.30, tipHinge: 5.55, rootThick: 0.54, tipThick: 0.16 };
  for (const sx of [1, -1]) {
    const g = liftingSurface({ ...wingSpec, rootX: wingSpec.rootX * sx, tipX: wingSpec.tipX * sx }).map((ring) => sx > 0 ? ring : ring);
    m.loft(g, (c) => (c[1] > -1.24 && c[1] < -0.98 ? 'SkinGrey' : 'SkinWhite'));
    // blended winglet
    const wx = 15.4 * sx;
    const wy = 0.72;
    const wl = [];
    const steps = [[0.0, 4.85, 5.55, 0.30], [0.55, 5.05, 5.72, 0.26], [1.25, 5.35, 5.88, 0.18], [1.95, 5.75, 6.02, 0.10], [2.35, 6.05, 6.12, 0.05]];
    for (const [dy, zl, zt, th] of steps) {
      wl.push(airfoilRing(wy + dy, zl, zt, th * 0.5, wx + sx * dy * 0.06, 5));
    }
    m.loft(wl, 'SkinBlue');
  }

  // Horizontal stabilizers (fixed part)
  const hSpec = { rootX: 0.45, tipX: 7.4, rootY: 0.72, tipY: 1.35, rootLE: 15.0, tipLE: 18.05, rootHinge: 17.30, tipHinge: 18.65, rootThick: 0.30, tipThick: 0.09 };
  for (const sx of [1, -1]) {
    m.loft(liftingSurface({ ...hSpec, rootX: hSpec.rootX * sx, tipX: hSpec.tipX * sx }), (c) => (c[1] > 0.6 ? 'SkinWhite' : 'SkinGrey'));
  }

  // Vertical fin (fixed part to rudder hinge line)
  const fin = verticalFin([
    [1.15, 11.4, 15.40, 0.42], [2.2, 12.1, 17.05, 0.40], [4.0, 13.35, 18.00, 0.30],
    [6.2, 15.00, 18.85, 0.20], [8.3, 16.80, 19.32, 0.12], [9.35, 17.65, 19.50, 0.05],
  ]);
  m.loft(fin, (c) => (c[1] > 8.9 ? 'SkinBlue' : 'SkinBlue'));
  // dorsal fin fillet
  const dorsal = verticalFin([
    [1.55, 10.2, 12.2, 0.34], [3.0, 10.9, 13.4, 0.26], [4.6, 12.0, 14.2, 0.16],
  ]);
  m.loft(dorsal, 'SkinWhite');

  // Engines CFM56 underwing
  for (const sx of [-1, 1]) {
    const ex = 5.55 * sx, ey = -1.35;
    const ng = nacelleRings(ex, ey, [
      [-2.92, 0.82], [-2.84, 0.96], [-2.55, 1.05], [-1.9, 1.07], [-0.8, 1.01],
      [0.3, 0.92], [1.3, 0.80], [2.2, 0.68], [2.55, 0.58],
    ], 24);
    m.loft(ng, (c) => (c[2] < -1.2 ? 'SkinWhite' : 'SkinGrey'));
    m.disc([ex, ey, -2.87], 0.90, 0.90, 'DarkMetal', 24, -1);
    // fan spinner cone
    m.loft(nacelleRings(ex, ey, [[-2.86, 0.30], [-2.58, 0.16], [-2.42, 0.02]], 14), 'SkinWhite');
    // nozzle + exhaust glow
    m.loft(nacelleRings(ex, ey, [[2.50, 0.60], [2.75, 0.54], [2.95, 0.50]], 20), 'DarkMetal');
    m.disc([ex, ey, 2.78], 0.46, 0.46, 'ExhaustGlow', 20, 1);
    // pylon
    m.box([ex, -0.82, -0.15], [0.12, 0.30, 1.55], 'SkinWhite');
    // engine side strake
    m.box([ex, -0.52, -0.2], [0.05, 0.10, 1.2], 'SkinGrey');
  }

  // Nose landing light lens housings are attached parts; add subtle static lamp windows
  writeObj('b737', m, MAT);
}

// ---------------------------------------------------------------------------
// Airbus A320neo
// ---------------------------------------------------------------------------
function buildA320() {
  const m = new Mesh();
  const stations = [
    [-18.80, 0.04, 0.04, 0.0], [-18.66, 0.30, 0.28, 0.0], [-18.36, 0.66, 0.60, 0.0],
    [-17.90, 1.08, 0.99, 0.0], [-17.35, 1.44, 1.34, 0.0], [-16.75, 1.72, 1.62, 0.0],
    [-16.05, 1.89, 1.82, 0.0], [-15.20, 1.97, 1.95, 0.0], [-13.5, 1.98, 1.98, 0.0],
    [0.0, 1.98, 1.98, 0.0], [9.5, 1.98, 1.98, 0.0], [12.0, 1.93, 1.95, 0.08],
    [13.8, 1.70, 1.80, 0.32], [15.4, 1.32, 1.52, 0.68], [16.8, 0.88, 1.10, 1.08],
    [17.7, 0.52, 0.74, 1.40], [18.4, 0.26, 0.40, 1.62], [18.8, 0.12, 0.18, 1.72],
  ];
  const surf = makeFuseSurf(stations);
  m.loft(fuselage(stations, 30), (c) => {
    if (c[2] < -18.30) return 'SkinDark';
    if (c[1] < -1.25) return 'SkinGrey';
    if (c[2] > -16.3 && c[2] < 13.2 && c[1] > -0.36 && c[1] < -0.06) return 'SkinTeal';
    return 'SkinWhite';
  });
  m.box([0, 1.72, 18.84], [0.10, 0.10, 0.06], 'DarkMetal');

  // Airbus cockpit black mask + wraparound windows
  for (const side of [0, 1]) {
    const f = side === 0 ? (a) => a : (a) => Math.PI - a;
    m.patch(surf, -18.02, -16.25, rad(f(6)), rad(f(92)), 'SkinDark', 0.020, 5, 4);
  }
  for (const side of [0, 1]) {
    const f = side === 0 ? (a) => a : (a) => Math.PI - a;
    m.patch(surf, -17.72, -17.02, rad(f(46)), rad(f(82)), 'CanopyGlass', 0.030, 3, 2);
    m.patch(surf, -17.05, -16.42, rad(f(10)), rad(f(42)), 'CanopyGlass', 0.030, 3, 2);
  }
  cabinWindows(m, surf, -14.6, 12.8, 0.56, 'WindowGlass', 11, 0.055);
  for (const z of [-15.1, 11.4]) {
    for (const side of [0, 1]) {
      const f = side === 0 ? (a) => a : (a) => Math.PI - a;
      m.patch(surf, z, z + 0.92, rad(f(-22)), rad(f(28)), 'SkinGrey', 0.016, 2, 2);
    }
  }

  // Wings
  const wingSpec = { rootX: 2.0, tipX: 16.2, rootY: -0.95, tipY: 0.48, rootLE: -2.60, tipLE: 4.80, rootHinge: 2.20, tipHinge: 5.55, rootThick: 0.52, tipThick: 0.15 };
  for (const sx of [1, -1]) {
    m.loft(liftingSurface({ ...wingSpec, rootX: wingSpec.rootX * sx, tipX: wingSpec.tipX * sx }), (c) => (c[1] < -1.2 ? 'SkinGrey' : 'SkinWhite'));
    // Sharklet (tall curved wingtip)
    const wx = 16.2 * sx, wy = 0.48;
    const sh = [
      [0.0, 5.05, 5.55, 0.26], [0.5, 5.12, 5.68, 0.24], [1.1, 5.30, 5.86, 0.20],
      [1.7, 5.58, 6.04, 0.14], [2.25, 5.95, 6.22, 0.08], [2.55, 6.20, 6.32, 0.04],
    ];
    const grid = sh.map(([dy, zl, zt, th]) => airfoilRing(wy + dy, zl, zt, th * 0.5, wx + sx * dy * 0.10, 5));
    m.loft(grid, 'SkinTeal');
  }

  // Horizontal stabilizers
  const hSpec = { rootX: 0.5, tipX: 7.6, rootY: 0.75, tipY: 1.5, rootLE: 14.4, tipLE: 17.5, rootHinge: 16.9, tipHinge: 18.1, rootThick: 0.28, tipThick: 0.08 };
  for (const sx of [1, -1]) {
    m.loft(liftingSurface({ ...hSpec, rootX: hSpec.rootX * sx, tipX: hSpec.tipX * sx }), 'SkinWhite');
  }

  // Vertical fin
  const fin = verticalFin([
    [1.2, 10.6, 14.70, 0.44], [2.3, 11.4, 16.40, 0.42], [4.2, 12.7, 17.45, 0.32],
    [6.5, 14.5, 18.35, 0.22], [8.7, 16.4, 18.90, 0.12], [9.75, 17.35, 19.10, 0.05],
  ]);
  m.loft(fin, (c) => (c[1] > 9.3 ? 'SkinTeal' : 'SkinNavy'));
  const dorsal = verticalFin([[1.55, 9.4, 11.4, 0.34], [3.0, 10.1, 12.6, 0.26], [4.8, 11.3, 13.5, 0.16]]);
  m.loft(dorsal, 'SkinNavy');

  // LEAP-1A engines
  for (const sx of [-1, 1]) {
    const ex = 5.85 * sx, ey = -1.24;
    const ng = nacelleRings(ex, ey, [
      [-3.00, 0.94], [-2.92, 1.10], [-2.60, 1.20], [-1.9, 1.22], [-0.8, 1.14],
      [0.3, 1.02], [1.35, 0.88], [2.25, 0.74], [2.62, 0.63],
    ], 26);
    m.loft(ng, (c) => (c[2] < -1.0 ? 'SkinWhite' : 'SkinGrey'));
    m.disc([ex, ey, -2.95], 1.02, 1.02, 'DarkMetal', 26, -1);
    m.loft(nacelleRings(ex, ey, [[-2.94, 0.34], [-2.62, 0.18], [-2.44, 0.02]], 14), 'SkinWhite');
    m.loft(nacelleRings(ex, ey, [[2.55, 0.68], [2.82, 0.62], [3.02, 0.58]], 20), 'DarkMetal');
    m.disc([ex, ey, 2.86], 0.54, 0.54, 'ExhaustGlow', 20, 1);
    m.box([ex, -0.76, -0.15], [0.13, 0.30, 1.65], 'SkinWhite');
  }

  writeObj('a320', m, MAT);
}

// ---------------------------------------------------------------------------
// F-16C Fighting Falcon
// ---------------------------------------------------------------------------
function buildF16() {
  const m = new Mesh();
  const stations = [
    [-7.50, 0.02, 0.02, 0.0], [-7.10, 0.16, 0.16, 0.0], [-6.40, 0.36, 0.36, 0.0],
    [-5.60, 0.52, 0.54, 0.0], [-4.80, 0.60, 0.66, 0.02], [-4.10, 0.64, 0.76, 0.06],
    [-3.30, 0.68, 0.84, 0.10], [-2.40, 0.74, 0.86, 0.08], [-1.40, 0.82, 0.80, 0.02],
    [-0.40, 0.88, 0.72, 0.0], [0.60, 0.86, 0.68, 0.0], [2.00, 0.78, 0.66, 0.0],
    [3.60, 0.68, 0.62, 0.0], [5.00, 0.60, 0.58, 0.02], [6.20, 0.52, 0.52, 0.04],
    [7.00, 0.46, 0.46, 0.05], [7.30, 0.42, 0.42, 0.05],
  ];
  const surf = makeFuseSurf(stations);
  m.loft(fuselage(stations, 26), (c) => {
    if (c[2] < -6.55) return 'SkinDark';
    if (c[2] > 5.2) return 'SkinGrey';
    if (c[1] < -0.15 && c[2] > -1.0 && c[2] < 4.2 && Math.abs(c[0]) > 0.5) return 'SkinDark';
    return 'SkinGrey';
  });

  // Bubble canopy
  const canopyStations = [
    [-5.72, 0.04, 0.04], [-5.35, 0.20, 0.30], [-4.85, 0.33, 0.52],
    [-4.25, 0.38, 0.62], [-3.60, 0.36, 0.58], [-3.05, 0.28, 0.44], [-2.62, 0.12, 0.20],
  ];
  const canopyGrid = halfEllipsoid(canopyStations, 0.40, 24);
  // Thin dark canopy sill strips; avoid an opaque duplicate shell over the glass.
  for (let i = 0; i < canopyStations.length - 1; i++) {
    const [z0, w0] = canopyStations[i], [z1, w1] = canopyStations[i + 1];
    for (const side of [-1, 1]) {
      m.quad([side * w0 * 0.96, 0.405, z0], [side * w0 * 1.035, 0.405, z0],
             [side * w1 * 1.035, 0.405, z1], [side * w1 * 0.96, 0.405, z1], 'DarkMetal');
    }
  }
  m.loft(canopyGrid, 'F16Canopy', { autoOrient: false, flip: false });
  // canopy frame bows (dark metal strips over dome)
  for (const z of [-5.55, -4.55, -3.55, -2.75]) {
    let found = null;
    for (let i = 0; i < canopyStations.length - 1; i++) {
      if (z >= canopyStations[i][0] && z <= canopyStations[i + 1][0]) {
        const t = (z - canopyStations[i][0]) / (canopyStations[i + 1][0] - canopyStations[i][0]);
        found = [lerp(canopyStations[i][1], canopyStations[i + 1][1], t), lerp(canopyStations[i][2], canopyStations[i + 1][2], t)];
        break;
      }
    }
    if (!found) continue;
    const [w, h] = found;
    const pts = [];
    for (let k = 0; k <= 12; k++) {
      const a = (Math.PI * k) / 12;
      pts.push([w * Math.cos(a) * 1.01, 0.40 + h * (0.5 + 0.5 * Math.sin(a)) * 1.01 + 0.01, z]);
    }
    for (let k = 0; k < 12; k++) {
      const a = pts[k], b = pts[k + 1];
      m.quad([a[0], a[1] - 0.025, a[2] - 0.03], [a[0], a[1] + 0.025, a[2] - 0.03],
             [b[0], b[1] + 0.025, b[2] - 0.03], [b[0], b[1] - 0.025, b[2] - 0.03], 'DarkMetal');
    }
  }

  // Chin / side air intake scoop
  const intakeStations = [
    [-4.95, 0.36, 0.32, 0.28], [-4.6, 0.40, 0.34, 0.26], [-3.8, 0.46, 0.36, 0.18], [-2.6, 0.44, 0.32, 0.10], [-1.8, 0.30, 0.22, 0.06],
  ];
  // Rounded rectangular chin intake, centred under the forebody. The dark
  // recessed throat sits behind a satin-metal lip and narrows into the engine.
  const igrid = [];
  for (const [z, w, h, cy] of intakeStations) {
    const ring = [];
    for (let s = 0; s < 24; s++) {
      const a = (Math.PI * 2 * s) / 24;
      ring.push([w * Math.sign(Math.cos(a)) * Math.pow(Math.abs(Math.cos(a)), 0.38),
                 -0.74 + cy + h * Math.sign(Math.sin(a)) * Math.pow(Math.abs(Math.sin(a)), 0.38), z]);
    }
    igrid.push(ring);
  }
  m.loft(igrid, (c) => c[2] < -4.3 ? 'SkinGrey' : 'F16Heat');
  const iz = -4.975;
  m.quad([-0.30, -1.02, iz], [-0.30, -0.48, iz], [0.30, -0.48, iz], [0.30, -1.02, iz], 'DarkMetal');
  // Machined intake lip highlights follow all four sides of the mouth.
  m.quad([-0.47, -1.14, -4.94], [-0.46, -1.08, -4.97], [0.46, -1.08, -4.97], [0.47, -1.14, -4.94], 'SkinGrey');
  m.quad([-0.47, -0.36, -4.94], [0.47, -0.36, -4.94], [0.46, -0.42, -4.97], [-0.46, -0.42, -4.97], 'SkinGrey');
  m.quad([-0.47, -1.14, -4.94], [-0.47, -0.36, -4.94], [-0.46, -0.42, -4.97], [-0.46, -1.08, -4.97], 'SkinGrey');
  m.quad([0.47, -1.14, -4.94], [0.46, -1.08, -4.97], [0.46, -0.42, -4.97], [0.47, -0.36, -4.94], 'SkinGrey');

  // Wings (cropped delta)
  const wingSpec = { rootX: 0.78, tipX: 4.62, rootY: 0.02, tipY: -0.06, rootLE: -2.60, tipLE: 1.35, rootHinge: 1.95, tipHinge: 2.35, rootThick: 0.24, tipThick: 0.06, stations: 7 };
  for (const sx of [1, -1]) {
    m.loft(liftingSurface({ ...wingSpec, rootX: wingSpec.rootX * sx, tipX: wingSpec.tipX * sx }), (c) => (c[0] > 3.4 || c[1] < -0.03 ? 'SkinDark' : 'SkinGrey'));
    // Wingtip missile rail
    const tx = 4.68 * sx;
    m.loft(nacelleRings(0, 0, [[1.0, 0.03], [1.12, 0.075], [1.9, 0.078], [2.7, 0.06], [2.88, 0.02]], 10).map((r) => r.map((p) => [tx + p[0], -0.07 + p[1], p[2]])), 'DarkMetal');
    // Three understated underwing pylons and flush upper access plates per side.
    for (const px of [1.75, 2.75, 3.70]) {
      const t = (px - wingSpec.rootX) / (wingSpec.tipX - wingSpec.rootX);
      const le = lerp(wingSpec.rootLE, wingSpec.tipLE, t), te = lerp(wingSpec.rootHinge, wingSpec.tipHinge, t);
      const pz = lerp(le, te, 0.58);
      m.loft(nacelleRings(sx * px, -0.26, [[pz - 0.58, 0.075], [pz - 0.42, 0.105], [pz + 0.38, 0.085], [pz + 0.54, 0.045]], 10), 'SkinDark');
      const y = 0.105 - 0.06 * t;
      m.quad([sx * (px - 0.18), y, pz - 0.12], [sx * (px - 0.18), y, pz + 0.12],
             [sx * (px + 0.18), y, pz + 0.12], [sx * (px + 0.18), y, pz - 0.12], 'F16Panel');
    }
    // Chordwise flaperon hinge and a pair of service-panel outlines.
    const ySurf = 0.135 - 0.055 * ((3.2 - wingSpec.rootX) / (wingSpec.tipX - wingSpec.rootX));
    m.quad([sx * 2.55, ySurf, 1.94], [sx * 2.55, ySurf, 2.00], [sx * 4.25, ySurf - 0.018, 2.34], [sx * 4.25, ySurf - 0.018, 2.28], 'SkinDark');
    for (const [x0, z0] of [[1.30, -0.75], [2.20, -0.45], [3.25, 0.55]]) {
      m.quad([sx * x0, 0.145, z0], [sx * (x0 + 0.30), 0.145, z0 + 0.08],
             [sx * (x0 + 0.30), 0.145, z0 + 0.42], [sx * x0, 0.145, z0 + 0.34], 'F16Panel');
    }
  }

  // Stabilators (fixed base) - small blended root fairing
  const hSpec = { rootX: 0.10, tipX: 3.3, rootY: 0.03, tipY: 0.03, rootLE: 4.9, tipLE: 6.45, rootHinge: 6.75, tipHinge: 7.22, rootThick: 0.22, tipThick: 0.06, stations: 5 };
  for (const sx of [1, -1]) {
    m.loft(liftingSurface({ ...hSpec, rootX: hSpec.rootX * sx, tipX: hSpec.tipX * sx }), 'SkinGrey');
  }

  // Vertical fin (fixed part to rudder hinge)
  const fin = verticalFin([
    [0.25, 4.15, 6.25, 0.26], [1.0, 4.75, 6.75, 0.22], [2.0, 5.65, 7.30, 0.16], [2.85, 6.45, 7.72, 0.10], [3.25, 6.95, 7.90, 0.04],
  ]);
  m.loft(fin, (c) => (c[1] > 2.9 ? 'SkinDark' : 'SkinGrey'));

  // Ventral fins under the tail
  for (const sx of [-1, 1]) {
    const vf = [];
    for (const [y, zl, zt, th] of [[-0.30, 4.3, 5.2, 0.05], [-0.75, 4.85, 5.6, 0.04], [-1.05, 5.45, 5.95, 0.02]]) {
      const ring = [];
      const c = zt - zl;
      for (let i = 4; i >= 0; i--) { const s = i / 4; ring.push([sx * 0.42 + th * Math.sin(Math.PI * s), y, zl + s * c]); }
      for (let i = 1; i <= 4; i++) { const s = i / 4; ring.push([sx * 0.42 - th * Math.sin(Math.PI * s), y, zl + s * c]); }
      vf.push(ring);
    }
    m.loft(vf, 'SkinGrey');
  }

  // F110-class exhaust: hot inner liner, dark throat and individually segmented
  // metallic petals with alternating heat tint and polished edge highlights.
  m.loft(nacelleRings(0, 0.05, [[6.78, 0.48], [6.98, 0.55], [7.22, 0.52], [7.50, 0.47], [7.68, 0.43]], 32), 'F16Heat');
  m.disc([0, 0.05, 7.39], 0.37, 0.37, 'DarkMetal', 28, 1);
  for (let i = 0; i < 18; i++) {
    const a0 = (Math.PI * 2 * i) / 18, a1 = (Math.PI * 2 * (i + 1)) / 18;
    const r0 = 0.52, r1 = 0.43;
    const pt = (r, a, z) => [r * Math.cos(a), 0.05 + r * Math.sin(a), z];
    m.quad(pt(r0, a0, 7.08), pt(r0, a1, 7.08), pt(r1, a1, 7.63), pt(r1, a0, 7.63), i % 3 === 0 ? 'F16Petal' : 'DarkMetal');
    m.quad(pt(r0 + 0.008, a0, 7.10), pt(r0 + 0.008, a0 + 0.018, 7.10), pt(r1 + 0.008, a0 + 0.018, 7.60), pt(r1 + 0.008, a0, 7.60), 'SkinGrey');
  }
  m.disc([0, 0.05, 7.42], 0.31, 0.31, 'ExhaustGlow', 28, 1);

  // Nose pitot boom
  m.box([0, -0.04, -7.72], [0.025, 0.025, 0.30], 'DarkMetal');

  writeObj('f16', m, MAT);
}

// ---------------------------------------------------------------------------
// Cessna 172 Skyhawk (high-wing, fixed gear, single piston prop)
// ---------------------------------------------------------------------------
function buildCessna172() {
  const m = new Mesh();
  const stations = [
    [-4.05, 0.30, 0.30, 0.05], [-3.80, 0.42, 0.40, 0.07], [-3.45, 0.52, 0.50, 0.10],
    [-2.95, 0.62, 0.62, 0.12], [-2.30, 0.68, 0.74, 0.15], [-1.0, 0.70, 0.82, 0.17],
    [0.3, 0.68, 0.82, 0.17], [1.3, 0.57, 0.70, 0.23], [2.3, 0.43, 0.52, 0.35],
    [3.3, 0.29, 0.35, 0.47], [4.1, 0.14, 0.18, 0.58], [4.25, 0.06, 0.08, 0.60],
  ];
  const surf = makeFuseSurf(stations);
  m.loft(fuselage(stations, 24), (c) => {
    if (c[2] > -3.6 && c[2] < 0.6 && c[1] > -0.10 && c[1] < 0.05) return 'SkinBlue';
    if (c[1] < -0.42) return 'SkinGrey';
    return 'SkinWhite';
  });
  // Engine cowl + spinner + propeller
  m.loft(nacelleRings(0, 0.05, [[-4.55, 0.30], [-4.42, 0.40], [-4.05, 0.44], [-3.95, 0.36]], 20).map((r) => r.map((p) => [p[0], p[1], p[2]])), 'SkinWhite');
  m.disc([0, 0.05, -4.56], 0.27, 0.27, 'DarkMetal', 20, -1);
  m.loft(nacelleRings(0, 0.05, [[-4.85, 0.14], [-4.70, 0.10], [-4.56, 0.03]], 14), 'SkinRed');
  // two propeller blades
  m.box([0.06, 0.62, -4.60], [0.07, 0.62, 0.025], 'DarkMetal');
  m.box([-0.06, -0.52, -4.60], [0.07, 0.62, 0.025], 'DarkMetal');

  // Windshield + cabin windows
  for (const side of [0, 1]) {
    const f = side === 0 ? (a) => a : (a) => Math.PI - a;
    m.patch(surf, -3.15, -2.42, rad(f(38)), rad(f(82)), 'CanopyGlass', 0.026, 3, 2);
    m.patch(surf, -2.15, -0.70, rad(f(6)), rad(f(36)), 'WindowGlass', 0.024, 3, 2);
    m.patch(surf, -0.45, 0.65, rad(f(6)), rad(f(36)), 'WindowGlass', 0.024, 3, 2);
  }

  // High wing with struts
  const wingSpec = { rootX: 0.35, tipX: 5.50, rootY: 0.86, tipY: 0.98, rootLE: -1.85, tipLE: -1.55, rootHinge: -0.42, tipHinge: -0.28, rootThick: 0.22, tipThick: 0.10, stations: 6 };
  for (const sx of [1, -1]) {
    m.loft(liftingSurface({ ...wingSpec, rootX: wingSpec.rootX * sx, tipX: wingSpec.tipX * sx }), (c) => (c[1] > 0.82 ? 'SkinWhite' : 'SkinGrey'));
    // wing strut
    const a = [0.58 * sx, -0.05, -1.25], b = [3.0 * sx, 0.84, -1.10];
    const dir = norm(sub(b, a));
    const mid = mul(add(a, b), 0.5);
    m.box(mid, [0.045, Math.abs(dir[1]) * 0 + 0.05, 0.10], 'SkinWhite'); // simplified flat strut
  }

  // Horizontal stabilizer + fin
  const hSpec = { rootX: 0.10, tipX: 2.0, rootY: 0.60, tipY: 0.66, rootLE: 3.0, tipLE: 3.42, rootHinge: 3.85, tipHinge: 4.02, rootThick: 0.10, tipThick: 0.045, stations: 4 };
  for (const sx of [1, -1]) {
    m.loft(liftingSurface({ ...hSpec, rootX: hSpec.rootX * sx, tipX: hSpec.tipX * sx }), 'SkinWhite');
  }
  const fin = verticalFin([
    [0.55, 2.95, 3.85, 0.10], [1.1, 3.08, 3.95, 0.09], [1.75, 3.28, 4.05, 0.06], [2.10, 3.48, 4.10, 0.03],
  ]);
  m.loft(fin, (c) => (c[1] > 1.85 ? 'SkinRed' : 'SkinWhite'));

  writeObj('cessna172', m, MAT);
}

// NOTE: the F-16C now comes from tools/generate_f16_model.js. Do not build it here,
// so running this legacy script cannot overwrite models/f16.obj / f16.mtl.
buildB737();
buildA320();
buildCessna172();
console.log('Legacy model generation complete (f16: run tools/generate_f16_model.js).');
