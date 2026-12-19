// Exact 1:1 JavaScript port of python/examples/pathtracer_chess.py
// (warp-optix procedural Staunton chess set, Apache-2.0) and its pathtracer_demo.py setup.

const MAT_LAMBERTIAN = 0;
const MAT_METAL = 1;
const MAT_DIELECTRIC = 2;
const TAU = Math.PI * 2;

function makeRng(seed) {
  let s = seed >>> 0;
  const next = () => {
    s = (s + 0x6d2b79f5) | 0;
    let t = Math.imul(s ^ (s >>> 15), 1 | s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  return {
    random: next,
    uniform(lo = 0, hi = 1) { return lo + (hi - lo) * next(); },
  };
}

function linearToSrgb(c) {
  return c.map((x) => {
    const v = Math.max(0, Math.min(1, x));
    return v <= 0.0031308 ? 12.92 * v : 1.055 * Math.pow(v, 1 / 2.4) - 0.055;
  });
}

function clampByte(v) {
  return v <= 0 ? 0 : (v >= 255 ? 255 : (v + 0.5) | 0);
}

// -- Procedural wood texture (exact port of wood_texture) --------------------

function woodTexture(light, dark, size = 512) {
  const rng = makeRng(41);
  function makeGrid(rows, cols) {
    const g = new Float32Array(rows * cols);
    for (let i = 0; i < g.length; i++) g[i] = rng.random();
    return { rows, cols, g };
  }
  function sample(grid, u, v) {
    const { rows, cols, g } = grid;
    const x = u * cols, y = v * rows;
    const ix = Math.floor(x), iy = Math.floor(y);
    let fx = x - ix, fy = y - iy;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    const x0 = ((ix % cols) + cols) % cols, x1 = (x0 + 1) % cols;
    const y0 = ((iy % rows) + rows) % rows, y1 = (y0 + 1) % rows;
    const a = g[y0 * cols + x0] * (1 - fx) + g[y0 * cols + x1] * fx;
    const b = g[y1 * cols + x0] * (1 - fx) + g[y1 * cols + x1] * fx;
    return a * (1 - fy) + b * fy;
  }

  const gW1 = makeGrid(3, 7), gW2 = makeGrid(9, 19);
  const gaps = [];
  let gsum = 0;
  for (let i = 0; i < 24; i++) { const g = rng.uniform(0.55, 1.6); gaps.push(g); gsum += g; }
  const centers = [];
  const widths = [];
  const strengths = [];
  let acc = 0;
  for (let i = 0; i < 24; i++) {
    acc += gaps[i];
    centers.push(acc / gsum);
    widths.push(rng.uniform(0.003, 0.006));
    strengths.push(rng.uniform(0.8, 1.0));
  }
  const gFib = makeGrid(5, 140), gCloud = makeGrid(3, 11), gStr = makeGrid(9, 29);

  const rgba = new Uint8Array(size * size * 4);
  for (let r = 0; r < size; r++) {
    const v = r / size;
    const dstRow = size - 1 - r; // flip_y=True
    for (let c = 0; c < size; c++) {
      const u = c / size;
      const warped = u + 0.032 * (sample(gW1, u, v) - 0.5) + 0.009 * (sample(gW2, u, v) - 0.5);
      let lines = 0, shoulders = 0;
      for (let i = 0; i < 24; i++) {
        const mod = (((warped - centers[i] + 0.5) % 1) + 1) % 1;
        const d = Math.abs(mod - 0.5);
        const w = widths[i];
        const l = Math.exp(-((d / w) ** 2)) * strengths[i];
        const sh = Math.exp(-((d / (w * 3)) ** 2));
        if (l > lines) lines = l;
        if (sh > shoulders) shoulders = sh;
      }
      const fibers = sample(gFib, u, v);
      const cloud = sample(gCloud, u, v);
      const str = 0.75 + 0.25 * sample(gStr, u, v);
      const blend = Math.max(0, Math.min(1, 0.08 + 0.17 * cloud + 0.08 * fibers + 0.20 * shoulders + 0.48 * lines * str));
      const o = (dstRow * size + c) * 4;
      rgba[o + 0] = clampByte((light[0] * (1 - blend) + dark[0] * blend) * 255);
      rgba[o + 1] = clampByte((light[1] * (1 - blend) + dark[1] * blend) * 255);
      rgba[o + 2] = clampByte((light[2] * (1 - blend) + dark[2] * blend) * 255);
      rgba[o + 3] = 255;
    }
  }
  return { width: size, height: size, rgba, filter: 1 };
}

function woodUvs(positions, grainAxis = 1, origin = [0, 0, 0]) {
  const n = positions.length / 3;
  const uvs = new Float32Array(n * 2);
  const t0 = grainAxis === 0 ? 1 : 0;
  const t1 = grainAxis === 2 ? 1 : 2;
  for (let i = 0; i < n; i++) {
    const px = positions[i * 3 + 0] + origin[0];
    const py = positions[i * 3 + 1] + origin[1];
    const pz = positions[i * 3 + 2] + origin[2];
    const pt = [px, py, pz];
    uvs[i * 2 + 0] = Math.hypot(pt[t0] + 1.7, pt[t1] + 0.8) * 0.5;
    uvs[i * 2 + 1] = pt[grainAxis] * 0.5;
  }
  return uvs;
}

// -- Geometry builders matching pathtracer_chess.py --------------------------

function lathe(profileIn, segments = 32, roundProfile = true) {
  let profile = profileIn.map((p) => [p[0], p[1]]);
  for (let it = 0; it < (roundProfile ? 2 : 0); it++) {
    const rounded = [profile[0]];
    for (let i = 0; i < profile.length - 1; i++) {
      const a = profile[i], b = profile[i + 1];
      rounded.push([0.8 * a[0] + 0.2 * b[0], 0.8 * a[1] + 0.2 * b[1]]);
      rounded.push([0.2 * a[0] + 0.8 * b[0], 0.2 * a[1] + 0.8 * b[1]]);
    }
    rounded.push(profile[profile.length - 1]);
    profile = rounded;
  }
  const m = profile.length;
  const tangent = new Array(m);
  for (let i = 0; i < m; i++) {
    const a = profile[Math.max(0, i - 1)], b = profile[Math.min(m - 1, i + 1)];
    const dr = b[0] - a[0], dy = b[1] - a[1];
    const l = Math.hypot(dr, dy) || 1;
    tangent[i] = [dr / l, dy / l];
  }
  tangent[0] = [Math.sign(tangent[0][0]) || 1, 0];
  tangent[m - 1] = [Math.sign(tangent[m - 1][0]) || -1, 0];

  let low = 1e30, high = -1e30;
  for (const [, y] of profile) { if (y < low) low = y; if (y > high) high = y; }
  const height = Math.max(high - low, 1e-6);

  const p = [], n = [], uv = [], t = [];
  for (let k = 0; k < m - 1; k++) {
    const p0 = profile[k], p1 = profile[k + 1];
    const t0 = tangent[k], t1 = tangent[k + 1];
    for (let j = 0; j < segments; j++) {
      const a0 = (TAU * j) / segments, a1 = (TAU * (j + 1)) / segments;
      const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
      const start = p.length / 3;
      const pts = [
        [p0[0] * c0, p0[1], p0[0] * s0, t0[1] * c0, -t0[0], t0[1] * s0, j / segments, (p0[1] - low) / height],
        [p1[0] * c0, p1[1], p1[0] * s0, t1[1] * c0, -t1[0], t1[1] * s0, j / segments, (p1[1] - low) / height],
        [p1[0] * c1, p1[1], p1[0] * s1, t1[1] * c1, -t1[0], t1[1] * s1, (j + 1) / segments, (p1[1] - low) / height],
        [p0[0] * c1, p0[1], p0[0] * s1, t0[1] * c1, -t0[0], t0[1] * s1, (j + 1) / segments, (p0[1] - low) / height],
      ];
      for (const v of pts) {
        p.push(v[0], v[1], v[2]);
        n.push(v[3], v[4], v[5]);
        uv.push(v[6], v[7]);
      }
      if (p1[0] > 0) t.push(start, start + 1, start + 2);
      if (p0[0] > 0) t.push(start, start + 2, start + 3);
    }
  }
  return { p: new Float32Array(p), t: new Int32Array(t), n: new Float32Array(n), uv: new Float32Array(uv) };
}

function extrude(outline, depth) {
  const pts = outline.map((v) => [v[0], v[1]]);
  const cross2 = (a, b, c) => (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
  const rem = pts.map((_, i) => i);
  const faces = [];
  while (rem.length > 3) {
    let clipped = false;
    for (let k = 0; k < rem.length; k++) {
      const a = rem[(k - 1 + rem.length) % rem.length];
      const b = rem[k];
      const c = rem[(k + 1) % rem.length];
      if (cross2(pts[a], pts[b], pts[c]) <= 1e-10) continue;
      let contains = false;
      for (const q of rem) {
        if (q === a || q === b || q === c) continue;
        if (cross2(pts[a], pts[b], pts[q]) >= -1e-10 &&
            cross2(pts[b], pts[c], pts[q]) >= -1e-10 &&
            cross2(pts[c], pts[a], pts[q]) >= -1e-10) {
          contains = true; break;
        }
      }
      if (contains) continue;
      faces.push([a, b, c]);
      rem.splice(k, 1);
      clipped = true;
      break;
    }
    if (!clipped) break;
  }
  if (rem.length === 3) faces.push([rem[0], rem[1], rem[2]]);

  let minX = 1e30, minY = 1e30, maxX = -1e30, maxY = -1e30;
  for (const [x, y] of pts) {
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  const spanX = Math.max(maxX - minX, 1e-6), spanY = Math.max(maxY - minY, 1e-6);

  const p = [], n = [], uv = [], t = [];
  for (const sign of [-1, 1]) {
    const off = p.length / 3;
    for (const [x, y] of pts) {
      p.push(x, y, sign * depth * 0.5);
      n.push(0, 0, sign);
      uv.push((x - minX) / spanX, (y - minY) / spanY);
    }
    for (const [a, b, c] of faces) {
      if (sign < 0) t.push(off + c, off + b, off + a);
      else t.push(off + a, off + b, off + c);
    }
  }
  let perim = 0;
  for (let i = 0; i < pts.length; i++) {
    const a = pts[i], b = pts[(i + 1) % pts.length];
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const len = Math.hypot(dx, dy) || 1;
    const nx = dy / len, ny = -dx / len;
    const start = p.length / 3;
    const quad = [
      [a[0], a[1], -depth * 0.5, perim, 0],
      [b[0], b[1], -depth * 0.5, perim + len, 0],
      [b[0], b[1], depth * 0.5, perim + len, depth],
      [a[0], a[1], depth * 0.5, perim, depth],
    ];
    for (const q of quad) { p.push(q[0], q[1], q[2]); n.push(nx, ny, 0); uv.push(q[3], q[4]); }
    t.push(start, start + 1, start + 2, start, start + 2, start + 3);
    perim += len;
  }
  return { p: new Float32Array(p), t: new Int32Array(t), n: new Float32Array(n), uv: new Float32Array(uv) };
}

function beveledExtrude(outline, depth) {
  const count = outline.length;
  let cx = 0, cy = 0;
  for (const [x, y] of outline) { cx += x; cy += y; }
  cx /= count; cy /= count;
  const inner = outline.map(([x, y]) => [cx + 0.88 * (x - cx), cy + 0.88 * (y - cy)]);
  const base = extrude(inner, depth);

  let minX = 1e30, minY = 1e30, maxX = -1e30, maxY = -1e30;
  for (const [x, y] of outline) {
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  const spanX = Math.max(maxX - minX, 1e-6), spanY = Math.max(maxY - minY, 1e-6);

  const p = Array.from(base.p.subarray(0, 2 * count * 3));
  const uv = Array.from(base.uv.subarray(0, 2 * count * 2));
  const capTriCount = 2 * (count - 2);
  const t = Array.from(base.t.subarray(0, capTriCount * 3));

  for (const z of [-depth * 0.28, depth * 0.28]) {
    for (const [x, y] of outline) {
      p.push(x, y, z);
      uv.push((x - minX) / spanX, (y - minY) / spanY);
    }
  }
  const wallStart = t.length;
  for (const [first, second] of [[0, 2 * count], [2 * count, 3 * count], [3 * count, count]]) {
    for (let i = 0; i < count; i++) {
      const j = (i + 1) % count;
      t.push(first + i, first + j, second + j, first + i, second + j, second + i);
    }
  }

  const edgeN = outline.map((a, i) => {
    const b = outline[(i + 1) % count];
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const l = Math.hypot(dx, dy) || 1;
    return [dy / l, -dx / l];
  });
  const outward = edgeN.map((e, i) => {
    const prev = edgeN[(i - 1 + count) % count];
    const ox = e[0] + prev[0], oy = e[1] + prev[1];
    const l = Math.hypot(ox, oy) || 1;
    return [ox / l, oy / l];
  });

  const n = new Array(4 * count * 3).fill(0);
  for (let i = 0; i < count; i++) {
    n[i * 3 + 2] = -1;
    n[(count + i) * 3 + 2] = 1;
    n[(2 * count + i) * 3 + 0] = outward[i][0];
    n[(2 * count + i) * 3 + 1] = outward[i][1];
    n[(3 * count + i) * 3 + 0] = outward[i][0];
    n[(3 * count + i) * 3 + 1] = outward[i][1];
  }

  // Duplicate cap boundaries for bevel normals
  const invS2 = 1 / Math.sqrt(2);
  for (let i = 0; i < 2 * count * 3; i++) p.push(p[i]);
  for (let i = 0; i < 2 * count * 2; i++) uv.push(uv[i]);
  for (let i = 0; i < count; i++) n.push(outward[i][0] * invS2, outward[i][1] * invS2, -invS2);
  for (let i = 0; i < count; i++) n.push(outward[i][0] * invS2, outward[i][1] * invS2, invS2);
  for (let i = wallStart; i < t.length; i++) {
    if (t[i] < 2 * count) t[i] += 4 * count;
  }

  return { p: new Float32Array(p), t: new Int32Array(t), n: new Float32Array(n), uv: new Float32Array(uv) };
}

function smoothNormals(p, t) {
  const nVerts = p.length / 3;
  const keyMap = new Map();
  const welded = new Int32Array(nVerts);
  let unique = 0;
  for (let i = 0; i < nVerts; i++) {
    const k = `${Math.round(p[i * 3] * 1e5)},${Math.round(p[i * 3 + 1] * 1e5)},${Math.round(p[i * 3 + 2] * 1e5)}`;
    let id = keyMap.get(k);
    if (id === undefined) { id = unique++; keyMap.set(k, id); }
    welded[i] = id;
  }
  const acc = new Float64Array(unique * 3);
  for (let i = 0; i < t.length; i += 3) {
    const a = t[i], b = t[i + 1], c = t[i + 2];
    const ax = p[a * 3], ay = p[a * 3 + 1], az = p[a * 3 + 2];
    const e1x = p[b * 3] - ax, e1y = p[b * 3 + 1] - ay, e1z = p[b * 3 + 2] - az;
    const e2x = p[c * 3] - ax, e2y = p[c * 3 + 1] - ay, e2z = p[c * 3 + 2] - az;
    const fx = e1y * e2z - e1z * e2y, fy = e1z * e2x - e1x * e2z, fz = e1x * e2y - e1y * e2x;
    for (const idx of [a, b, c]) {
      const w = welded[idx] * 3;
      acc[w] += fx; acc[w + 1] += fy; acc[w + 2] += fz;
    }
  }
  for (let i = 0; i < unique; i++) {
    const l = Math.hypot(acc[i * 3], acc[i * 3 + 1], acc[i * 3 + 2]) || 1;
    acc[i * 3] /= l; acc[i * 3 + 1] /= l; acc[i * 3 + 2] /= l;
  }
  const out = new Float32Array(nVerts * 3);
  for (let i = 0; i < nVerts; i++) {
    const w = welded[i] * 3;
    out[i * 3] = acc[w]; out[i * 3 + 1] = acc[w + 1]; out[i * 3 + 2] = acc[w + 2];
  }
  return out;
}

function horseHead() {
  let sections = [
    [0.46, -0.055, 0, 0], [0.48, -0.055, 0.18, 0.14], [0.65, -0.075, 0.24, 0.19],
    [0.85, -0.12, 0.22, 0.18], [1.05, -0.16, 0.17, 0.13], [1.20, -0.18, 0.14, 0.11],
    [1.25, 0.08, 0.34, 0.13], [1.32, 0.08, 0.35, 0.15], [1.40, 0.04, 0.34, 0.15],
    [1.47, -0.02, 0.27, 0.15], [1.55, -0.10, 0.17, 0.13], [1.60, -0.13, 0.10, 0.09],
    [1.63, -0.13, 0, 0],
  ];
  for (let it = 0; it < 3; it++) {
    const ref = [sections[0]];
    for (let i = 0; i < sections.length - 1; i++) {
      const a = sections[i], b = sections[i + 1];
      ref.push(a.map((v, k) => 0.75 * v + 0.25 * b[k]));
      ref.push(a.map((v, k) => 0.25 * v + 0.75 * b[k]));
    }
    ref.push(sections[sections.length - 1]);
    sections = ref;
  }
  const segs = 32;
  const p = [], uv = [], t = [];
  for (let k = 0; k < sections.length; k++) {
    const [y, cx, rx, rz] = sections[k];
    for (let j = 0; j <= segs; j++) {
      const ang = (TAU * j) / segs;
      let px = cx + rx * Math.cos(ang);
      let py = y;
      const pz = rz * Math.sin(ang);
      py -= 0.30 * Math.max(px, 0) * Math.max(0, Math.min(1, (py - 1.0) / 0.2));
      p.push(px, py, pz);
      uv.push(j / segs, k / (sections.length - 1));
    }
  }
  for (let k = 0; k < sections.length - 1; k++) {
    for (let j = 0; j < segs; j++) {
      const a = k * (segs + 1) + j, b = a + segs + 1;
      if (k < sections.length - 2) t.push(a, b, b + 1);
      if (k > 0) t.push(a, b + 1, a + 1);
    }
  }
  const pf = new Float32Array(p), ti = new Int32Array(t);
  return { p: pf, t: ti, n: smoothNormals(pf, ti), uv: new Float32Array(uv) };
}

function crown() {
  const profile = [
    [0, 1.60], [0.16, 1.60], [0.18, 1.76], [0.22, 1.88], [0.28, 2.00],
    [0.29, 2.035], [0.26, 2.045], [0.23, 1.97], [0.17, 1.82], [0.13, 1.75], [0, 1.75],
  ];
  const m = lathe(profile, 64, true);
  for (let i = 0; i < m.p.length; i += 3) {
    const x = m.p[i], y = m.p[i + 1], z = m.p[i + 2];
    const ang = Math.atan2(z, x);
    const w = Math.max(0, Math.min(1, (y - 1.78) / 0.25)) ** 2;
    const wave = Math.cos(8 * ang);
    m.p[i + 1] = y + 0.065 * wave * w;
    const s = 1 + 0.045 * wave * w;
    m.p[i] = x * s;
    m.p[i + 2] = z * s;
  }
  m.n = smoothNormals(m.p, m.t);
  return m;
}

function clipClosedMesh(data, normalIn, offset) {
  const nl = Math.hypot(normalIn[0], normalIn[1], normalIn[2]) || 1;
  const normal = [normalIn[0] / nl, normalIn[1] / nl, normalIn[2] / nl];
  const { p, t, n, uv } = data;
  const pos = [], norm = [], tc = [], tris = [];
  const boundary = new Map();

  for (let ti = 0; ti < t.length; ti += 3) {
    const poly = [0, 1, 2].map((k) => {
      const idx = t[ti + k];
      return {
        p: [p[idx * 3], p[idx * 3 + 1], p[idx * 3 + 2]],
        n: [n[idx * 3], n[idx * 3 + 1], n[idx * 3 + 2]],
        uv: [uv[idx * 2], uv[idx * 2 + 1]],
      };
    });
    const clipped = [];
    for (let k = 0; k < 3; k++) {
      const a = poly[k], b = poly[(k + 1) % 3];
      const da = a.p[0] * normal[0] + a.p[1] * normal[1] + a.p[2] * normal[2] - offset;
      const db = b.p[0] * normal[0] + b.p[1] * normal[1] + b.p[2] * normal[2] - offset;
      if (da >= 0) clipped.push(a);
      if ((da >= 0) !== (db >= 0)) {
        const f = da / (da - db);
        const mp = [a.p[0] + f * (b.p[0] - a.p[0]), a.p[1] + f * (b.p[1] - a.p[1]), a.p[2] + f * (b.p[2] - a.p[2])];
        const mn = [a.n[0] + f * (b.n[0] - a.n[0]), a.n[1] + f * (b.n[1] - a.n[1]), a.n[2] + f * (b.n[2] - a.n[2])];
        const muv = [a.uv[0] + f * (b.uv[0] - a.uv[0]), a.uv[1] + f * (b.uv[1] - a.uv[1])];
        const key = `${Math.round(mp[0] * 1e5)},${Math.round(mp[1] * 1e5)},${Math.round(mp[2] * 1e5)}`;
        let canon = boundary.get(key);
        if (!canon) { canon = mp; boundary.set(key, canon); }
        clipped.push({ p: canon, n: mn, uv: muv });
      }
    }
    if (clipped.length < 3) continue;
    const start = pos.length / 3;
    for (const v of clipped) {
      const vl = Math.hypot(v.n[0], v.n[1], v.n[2]) || 1;
      pos.push(v.p[0], v.p[1], v.p[2]);
      norm.push(v.n[0] / vl, v.n[1] / vl, v.n[2] / vl);
      tc.push(v.uv[0], v.uv[1]);
    }
    for (let j = 1; j < clipped.length - 1; j++) tris.push(start, start + j, start + j + 1);
  }

  if (boundary.size >= 3) {
    const bpts = Array.from(boundary.values());
    const c = [0, 0, 0];
    for (const q of bpts) { c[0] += q[0]; c[1] += q[1]; c[2] += q[2]; }
    c[0] /= bpts.length; c[1] /= bpts.length; c[2] /= bpts.length;
    const ax = Math.abs(normal[0]) <= Math.abs(normal[1]) && Math.abs(normal[0]) <= Math.abs(normal[2])
      ? [1, 0, 0] : (Math.abs(normal[1]) <= Math.abs(normal[2]) ? [0, 1, 0] : [0, 0, 1]);
    let u = [normal[1] * ax[2] - normal[2] * ax[1], normal[2] * ax[0] - normal[0] * ax[2], normal[0] * ax[1] - normal[1] * ax[0]];
    const ul = Math.hypot(u[0], u[1], u[2]) || 1;
    u = [u[0] / ul, u[1] / ul, u[2] / ul];
    const v = [normal[1] * u[2] - normal[2] * u[1], normal[2] * u[0] - normal[0] * u[2], normal[0] * u[1] - normal[1] * u[0]];
    bpts.sort((p1, p2) => {
      const a1 = Math.atan2((p1[0] - c[0]) * v[0] + (p1[1] - c[1]) * v[1] + (p1[2] - c[2]) * v[2],
                            (p1[0] - c[0]) * u[0] + (p1[1] - c[1]) * u[1] + (p1[2] - c[2]) * u[2]);
      const a2 = Math.atan2((p2[0] - c[0]) * v[0] + (p2[1] - c[1]) * v[1] + (p2[2] - c[2]) * v[2],
                            (p2[0] - c[0]) * u[0] + (p2[1] - c[1]) * u[1] + (p2[2] - c[2]) * u[2]);
      return a1 - a2;
    });
    const start = pos.length / 3;
    pos.push(c[0], c[1], c[2]);
    norm.push(-normal[0], -normal[1], -normal[2]);
    tc.push(0, 0);
    for (const q of bpts) {
      pos.push(q[0], q[1], q[2]);
      norm.push(-normal[0], -normal[1], -normal[2]);
      tc.push((q[0] - c[0]) * u[0] + (q[1] - c[1]) * u[1] + (q[2] - c[2]) * u[2],
              (q[0] - c[0]) * v[0] + (q[1] - c[1]) * v[1] + (q[2] - c[2]) * v[2]);
    }
    for (let j = 0; j < bpts.length; j++) {
      tris.push(start, start + 1 + ((j + 1) % bpts.length), start + 1 + j);
    }
  }
  return { p: new Float32Array(pos), t: new Int32Array(tris), n: new Float32Array(norm), uv: new Float32Array(tc) };
}

function timberBox(size) {
  const half = size.map((s) => s * 0.5);
  const steps = size.map((s) => Math.max(1, Math.ceil(s / 0.25)));
  const p = [], n = [], t = [];
  for (let axis = 0; axis < 3; axis++) {
    const u = (axis + 1) % 3, v = (axis + 2) % 3;
    for (const sign of [-1, 1]) {
      const start = p.length / 3;
      const normal = [0, 0, 0];
      normal[axis] = sign;
      for (let i = 0; i <= steps[u]; i++) {
        const xv = -half[u] + (2 * half[u] * i) / steps[u];
        for (let j = 0; j <= steps[v]; j++) {
          const yv = -half[v] + (2 * half[v] * j) / steps[v];
          const pt = [0, 0, 0];
          pt[axis] = sign * half[axis];
          pt[u] = xv;
          pt[v] = yv;
          p.push(pt[0], pt[1], pt[2]);
          n.push(normal[0], normal[1], normal[2]);
        }
      }
      const stride = steps[v] + 1;
      for (let i = 0; i < steps[u]; i++) {
        for (let j = 0; j < steps[v]; j++) {
          const a = start + i * stride + j;
          if (sign > 0) {
            t.push(a, a + stride, a + stride + 1, a, a + stride + 1, a + 1);
          } else {
            t.push(a + stride + 1, a + stride, a, a + 1, a + stride + 1, a);
          }
        }
      }
    }
  }
  return { p: new Float32Array(p), t: new Int32Array(t), n: new Float32Array(n), uv: new Float32Array((p.length / 3) * 2) };
}

function sphereAsSun(center, radius, radiance, toward) {
  const d = [center[0] - toward[0], center[1] - toward[1], center[2] - toward[2]];
  const dist = Math.hypot(d[0], d[1], d[2]);
  const r2 = (radius / dist) ** 2;
  const sunRad = radiance.map((r) => r * r2);
  const angle = Math.asin(radius / dist);
  return {
    sunOn: true,
    sunDir: d,
    sunRadiance: sunRad,
    sunDisk: sunRad.map((r) => r / r2), // disk_scale = (dist / radius)^2
    sunCos: Math.cos(angle),
  };
}

export function buildChessScene() {
  const textures = [
    woodTexture([0.89, 0.75, 0.52], [0.64, 0.43, 0.22], 256),
    woodTexture([0.43, 0.26, 0.14], [0.18, 0.075, 0.025], 256),
    woodTexture([0.91, 0.78, 0.56], [0.67, 0.46, 0.25], 256),
    woodTexture([0.46, 0.28, 0.15], [0.20, 0.09, 0.035], 256),
  ];

  const coatGrazing = 0.25;
  const matList = [];
  const addMat = (color, roughness, metallic, tex = -1, offset = [0, 0]) => {
    const fuzz = 2 * roughness * roughness;
    let kind = MAT_LAMBERTIAN, param = 0, coat = 0;
    if (metallic >= 0.5) { kind = MAT_METAL; param = fuzz; }
    else if (roughness < 0.5) { coat = ((1.5 - 1) / (1.5 + 1)) ** 2; } // 0.04
    const id = matList.length;
    matList.push({ kind, param, color, tex, offset, coat, coatFuzz: fuzz });
    return id;
  };

  const woodMat = (i, offset = [0, 0]) => addMat([1, 1, 1], i < 2 ? 0.34 : 0.30, 0.0, i, offset);
  const mats = [0, 1, 2, 3].map((i) => woodMat(i));
  const isWood = new Set(mats);
  const brass = addMat([0.83, 0.49, 0.10], 0.19, 1.0);
  const floorMat = addMat([0.16, 0.17, 0.18], 0.65, 0.0);

  const meshes = [];
  const rawInstances = [];

  const createMesh = (data, matId, opts = {}) => {
    let uv = data.uv;
    if (isWood.has(matId)) {
      const { grainAxis = 1, grainOrigin = [0, 0, 0], grainAngle = 0, grainSlope = 0 } = opts;
      const timber = new Float32Array(data.p.length);
      const c = Math.cos(grainAngle), s = Math.sin(grainAngle);
      for (let i = 0; i < data.p.length; i += 3) {
        const px = data.p[i], py = data.p[i + 1], pz = data.p[i + 2];
        const tx = c * px - s * pz;
        const tz = s * px + c * pz;
        const ty = grainAxis !== 1 ? py + grainSlope * (grainAxis === 0 ? tx : tz) : py;
        timber[i] = tx; timber[i + 1] = ty; timber[i + 2] = tz;
      }
      uv = woodUvs(timber, grainAxis, grainOrigin);
    }
    const id = meshes.length;
    meshes.push({ p: data.p, t: data.t, n: data.n, uv, matId });
    return id;
  };

  const place = (mid, pos, orn = [0, 0, 0, 1], overrideMat = null) => {
    rawInstances.push({ mid, pos, orn, matId: overrideMat });
  };

  const box = (x, y, z, matId, position, opts = {}) => {
    const data = isWood.has(matId)
      ? timberBox([x, y, z])
      : extrude([[-x / 2, -y / 2], [x / 2, -y / 2], [x / 2, y / 2], [-x / 2, y / 2]], z);
    const mid = createMesh(data, matId, { grainAxis: 2, grainOrigin: position, ...opts });
    place(mid, position);
  };

  // Floor, board body, rails, brass inlay, 64 individual timber squares
  box(2000, 0.15, 2000, floorMat, [0, -0.3, 0]);
  box(8, 0.22, 8, mats[1], [0, -0.01, 0]);
  for (const sign of [-1, 1]) {
    box(0.7, 0.22, 9.4, mats[1], [sign * 4.35, -0.01, 0], { grainAxis: 2 });
    box(8, 0.22, 0.7, mats[1], [0, -0.01, sign * 4.35], { grainAxis: 0 });
  }
  box(8.3, 0.035, 8.3, brass, [0, 0.115, 0]);

  const cuts = makeRng(73);
  for (let row = 0; row < 8; row++) {
    for (let col = 0; col < 8; col++) {
      const axis = (Math.floor(row / 2) + col) % 3 === 0 ? 0 : 2;
      const shift = cuts.uniform(-0.4, 0.4);
      const depth = cuts.uniform(0.25, 0.65);
      const along = cuts.uniform(-2, 2);
      const origin = axis === 0 ? [along, -1.7 + depth, -0.8 + shift] : [-1.7 + shift, -0.8 + depth, along];
      box(0.997, 0.09, 0.997, mats[(row + col) % 2], [col - 3.5, 0.17, row - 3.5], {
        grainAxis: axis,
        grainOrigin: origin,
        grainSlope: cuts.uniform(0.035, 0.075),
        grainAngle: (cuts.uniform(-8, 8) * Math.PI) / 180,
      });
    }
  }

  const base = [
    [0, 0], [0.29, 0], [0.345, 0.025], [0.36, 0.065], [0.355, 0.105], [0.31, 0.14],
    [0.28, 0.16], [0.325, 0.205], [0.31, 0.245], [0.245, 0.29], [0.21, 0.34],
  ];
  const stems = {
    pawn: [[0.15, 0.28], [0.115, 0.36], [0.085, 0.49], [0.085, 0.59], [0.12, 0.65], [0.18, 0.68], [0.18, 0.705], [0.13, 0.73], [0, 0.73]],
    rook: [[0.25, 0.38], [0.23, 0.46], [0.22, 0.65], [0.215, 0.96], [0.23, 1.12], [0.29, 1.15], [0.30, 1.20], [0.30, 1.27], [0.24, 1.29], [0, 1.29]],
    knight: [[0.24, 0.37], [0.28, 0.405], [0.28, 0.44], [0.22, 0.475], [0, 0.475]],
    bishop: [[0.19, 0.39], [0.14, 0.50], [0.10, 0.73], [0.095, 1.0], [0.13, 1.12], [0.23, 1.17], [0.23, 1.205], [0.16, 1.25], [0.095, 1.29], [0.15, 1.35], [0.215, 1.45], [0.20, 1.55], [0.13, 1.65], [0.05, 1.76], [0, 1.80]],
    queen: [[0.19, 0.43], [0.14, 0.63], [0.12, 0.94], [0.115, 1.29], [0.14, 1.45], [0.23, 1.50], [0.27, 1.53], [0.27, 1.57], [0.18, 1.62], [0.17, 1.69], [0.22, 1.84], [0.28, 1.99], [0.28, 2.035], [0.22, 2.02], [0.15, 1.80], [0, 1.80]],
    king: [[0.19, 0.43], [0.15, 0.66], [0.125, 1.03], [0.12, 1.38], [0.14, 1.55], [0.24, 1.61], [0.28, 1.64], [0.28, 1.68], [0.19, 1.73], [0.17, 1.79], [0.25, 2.015], [0.25, 2.055], [0, 2.055]],
  };
  const ball = (radius, center) => {
    const out = [];
    for (let i = 0; i <= 24; i++) {
      const a = -Math.PI / 2 + (Math.PI * i) / 24;
      out.push([i === 0 || i === 24 ? 0 : radius * Math.cos(a), center + radius * Math.sin(a)]);
    }
    return out;
  };
  const proportions = { pawn: 0.76, rook: 1.0, knight: 1.0, bishop: 0.94, queen: 1.0, king: 1.05 };
  const arrangement = ['rook', 'knight', 'bishop', 'queen', 'king', 'bishop', 'knight', 'rook'];

  const pieceCuts = makeRng(119);
  const grainDirs = makeRng(271);

  for (let side = 0; side < 2; side++) {
    const material = mats[2 + side];
    for (const [kind, profile] of Object.entries(stems)) {
      const width = proportions[kind];
      const foot = base.map(([r, y]) => [r * width, y * (kind === 'pawn' ? 0.70 : 1)]);
      const ring = createMesh(lathe([[0, 0.042], [0.356 * width, 0.042], [0.356 * width, 0.07], [0, 0.07]], 32, true), brass);

      let bodyProf = profile;
      if (kind === 'king') {
        bodyProf = profile.map(([r, y]) => [r * (y >= 1.73 ? 1.20 : 1), y + 0.08 * Math.max(0, Math.min(1, (y - 1.73) / 0.325))]);
      } else if (kind === 'bishop') {
        bodyProf = [...profile.filter(([, y]) => y <= 1.29), [0, 1.29]];
      } else if (kind === 'queen') {
        bodyProf = [...profile.filter(([, y]) => y <= 1.62), [0, 1.62]];
      }

      const components = [[createMesh(lathe([...foot, ...bodyProf], 32, true), material), [0, 0, 0]]];

      if (kind === 'queen') {
        components.push([createMesh(crown(), material), [0, 0, 0]]);
      }
      if (kind === 'bishop' || kind === 'queen' || kind === 'king') {
        const y = { bishop: 1.19, queen: 1.55, king: 1.66 }[kind];
        const r = { bishop: 0.232, queen: 0.272, king: 0.282 }[kind];
        components.push([createMesh(lathe([[0, y - 0.012], [r, y - 0.012], [r, y + 0.012], [0, y + 0.012]], 32, true), brass), [0, 0, 0]]);
      }
      if (kind === 'pawn') {
        components.push([createMesh(lathe(ball(0.18, 0.89), 32, false), material), [0, 0, 0]]);
      }
      if (kind === 'knight') {
        components.push([createMesh(horseHead(), material), [0, 0, 0]]);
        const ear = [[-0.20, 1.55], [-0.08, 1.56], [-0.18, 1.77]];
        const mane = [
          [-0.34, 0.75], [-0.29, 0.80], [-0.28, 1.10], [-0.27, 1.30], [-0.20, 1.50],
          [-0.14, 1.60], [-0.23, 1.64], [-0.33, 1.45], [-0.39, 1.20], [-0.40, 0.95],
        ];
        components.push([createMesh(beveledExtrude(mane, 0.10), material), [0, 0, 0]]);
        const earMesh = createMesh(beveledExtrude(ear, 0.07), material);
        components.push([earMesh, [0, 0, -0.105]], [earMesh, [0, 0, 0.105]]);
      }
      if (kind === 'king') {
        const rawCross = [
          [-0.07, 2.025], [0.07, 2.025], [0.045, 2.19], [0.16, 2.17], [0.16, 2.31], [0.045, 2.29],
          [0.075, 2.43], [-0.075, 2.43], [-0.045, 2.29], [-0.16, 2.31], [-0.16, 2.17], [-0.045, 2.19],
        ].map(([x, y]) => [x * 1.18, 2.105 + (y - 2.025) * 1.08]);
        components.push([createMesh(beveledExtrude(rawCross, 0.18), brass), [0, 0, 0]]);
      }
      if (kind === 'bishop') {
        const head = lathe([
          [0, 1.25], [0.095, 1.29], [0.15, 1.35], [0.215, 1.45], [0.20, 1.55], [0.13, 1.65], [0.05, 1.76], [0, 1.80],
        ], 32, true);
        const bottom = clipClosedMesh(head, [0, -1, 0], -1.48);
        const upper = clipClosedMesh(head, [0, 1, 0], 1.48);
        const nl = Math.hypot(0.75, -0.66);
        const nrm = [0.75 / nl, -0.66 / nl, 0];
        const off = nrm[1] * 1.59;
        const left = clipClosedMesh(upper, nrm, off + 0.013);
        const right = clipClosedMesh(upper, [-nrm[0], -nrm[1], 0], -off + 0.013);
        for (const part of [bottom, left, right]) components.push([createMesh(part, material), [0, 0, 0]]);
        components.push([createMesh(lathe(ball(0.065, 1.80), 32, false), material), [0, 0, 0]]);
      }
      if (kind === 'queen') {
        components.push([createMesh(lathe(ball(0.105, 2.04), 32, false), brass), [0, 0, 0]]);
        const bead = createMesh(lathe(ball(0.033, 2.105), 24, false), brass);
        for (let i = 0; i < 8; i++) {
          const a = (i * Math.PI) / 4;
          components.push([bead, [0.28 * Math.cos(a), 0, 0.28 * Math.sin(a)]]);
        }
      }
      if (kind === 'rook') {
        for (let b = 0; b < 6; b++) {
          const ang0 = (b * Math.PI) / 3;
          const angs = [];
          for (let i = 0; i < 9; i++) angs.push(ang0 + 0.10 + ((Math.PI / 3 - 0.20) * i) / 8);
          const outline = [
            ...angs.map((a) => [0.30 * Math.cos(a), 0.30 * Math.sin(a)]),
            ...angs.slice().reverse().map((a) => [0.205 * Math.cos(a), 0.205 * Math.sin(a)]),
          ];
          const m = beveledExtrude(outline, 0.22);
          // Turn annular sector into vertical battlement: swap Y and Z, add 1.36 to Y, flip tri winding
          for (let i = 0; i < m.p.length; i += 3) {
            const y = m.p[i + 1], z = m.p[i + 2];
            m.p[i + 1] = z + 1.36; m.p[i + 2] = y;
            const ny = m.n[i + 1], nz = m.n[i + 2];
            m.n[i + 1] = nz; m.n[i + 2] = ny;
          }
          for (let i = 0; i < m.t.length; i += 3) {
            const tmp = m.t[i + 1]; m.t[i + 1] = m.t[i + 2]; m.t[i + 2] = tmp;
          }
          components.push([createMesh(m, material), [0, 0, 0]]);
        }
      }

      const squares = kind === 'pawn'
        ? Array.from({ length: 8 }, (_, i) => [i, side === 0 ? 1 : 6])
        : arrangement.map((k, i) => (k === kind ? [i, side === 0 ? 0 : 7] : null)).filter(Boolean);

      for (const [col, row] of squares) {
        const pieceMat = woodMat(2 + side, [pieceCuts.random(), pieceCuts.random()]);
        const gAng = grainDirs.uniform(-Math.PI, Math.PI);
        const cg = Math.cos(gAng), sg = Math.sin(gAng);
        const origin = [col - 3.5, 0.215, row - 3.5];
        place(ring, origin);
        for (const [mid0, offset0] of components) {
          let mid = mid0;
          if (meshes[mid].matId === material) {
            const md = meshes[mid];
            const rot = new Float32Array(md.p.length);
            for (let i = 0; i < md.p.length; i += 3) {
              const x = md.p[i] + offset0[0], y = md.p[i + 1] + offset0[1], z = md.p[i + 2] + offset0[2];
              rot[i] = cg * x - sg * z; rot[i + 1] = y; rot[i + 2] = sg * x + cg * z;
            }
            mid = meshes.length;
            meshes.push({ p: md.p, t: md.t, n: md.n, uv: woodUvs(rot, 1, [0, 0, 0]), matId: material });
          }
          let pos = [origin[0] + offset0[0], origin[1] + offset0[1], origin[2] + offset0[2]];
          let orn = [0, 0, 0, 1];
          if (kind === 'knight') {
            const ang = side === 0 ? -Math.PI / 2 : Math.PI / 2;
            const ca = Math.cos(ang), sa = Math.sin(ang);
            pos = [
              origin[0] + ca * offset0[0] + sa * offset0[2],
              origin[1] + offset0[1],
              origin[2] - sa * offset0[0] + ca * offset0[2],
            ];
            orn = [0, Math.sin(ang * 0.5), 0, Math.cos(ang * 0.5)];
          }
          place(mid, pos, orn, meshes[mid].matId === material ? pieceMat : null);
        }
      }
    }
  }

  // Convert (mesh, material) pairs into WebGPUPathTracer shapes + instances
  const shapeKeyMap = new Map();
  const shapes = [];
  const instances = [];

  for (const ins of rawInstances) {
    const md = meshes[ins.mid];
    const matId = ins.matId !== null ? ins.matId : md.matId;
    const m = matList[matId];
    const key = `${ins.mid}:${matId}`;
    let shapeId = shapeKeyMap.get(key);
    if (shapeId === undefined) {
      const nVerts = md.p.length / 3;
      const vertices = new Float32Array(nVerts * 9);
      const uOff = m.tex >= 0 ? m.offset[0] : 0;
      const vOff = m.tex >= 0 ? m.offset[1] : 0;
      for (let i = 0; i < nVerts; i++) {
        vertices[i * 9 + 0] = md.p[i * 3 + 0];
        vertices[i * 9 + 1] = md.p[i * 3 + 1];
        vertices[i * 9 + 2] = md.p[i * 3 + 2];
        vertices[i * 9 + 3] = 1.0;
        vertices[i * 9 + 4] = md.n[i * 3 + 0];
        vertices[i * 9 + 5] = md.n[i * 3 + 1];
        vertices[i * 9 + 6] = md.n[i * 3 + 2];
        vertices[i * 9 + 7] = md.uv[i * 2 + 0] + uOff;
        vertices[i * 9 + 8] = md.uv[i * 2 + 1] + vOff;
      }
      shapeId = shapes.length;
      shapes.push({
        kind: 'mesh',
        vertices,
        indices: md.t,
        texture: m.tex,
        material: m.kind,
        param: m.param,
        coat: m.coat,
        coatFuzz: m.coatFuzz,
        coatGrazing: m.coat > 0 ? coatGrazing : 0,
      });
      shapeKeyMap.set(key, shapeId);
    }
    const col = m.tex >= 0 ? [1, 1, 1] : linearToSrgb(m.color);
    instances.push({ shape: shapeId, pos: ins.pos, orn: ins.orn, color: [...col, 1] });
  }

  const sun = sphereAsSun([4.0, 5.0, -3.0], 1.2, [10.5, 12.75, 15.0], [0.0, 0.2, 0.0]);
  return {
    name: 'chess',
    label: 'Chess Set (TDS / warp-optix)',
    textures,
    shapes,
    instances,
    lights: {
      up: [0, 1, 0],
      skyZenith: [0.288, 0.407, 0.688],
      skyHorizon: [0.897, 0.996, 1.035],
      skyGround: [0.776, 0.796, 0.825],
      ...sun,
      lampOn: true,
      lampSphere: true,
      lampQ: [-3.0, 7.0, 2.0],
      lampRadius: 1.8,
      lampEmit: [35.0, 30.45, 24.5],
      lampSeen: true,
    },
    // Exact pathtracer_demo.py camera entry for chess
    orbitCamera: { target: [-0.5346, -2.4204, -1.7962], distance: 17.113, yaw: -138.84, pitch: -36.45, fov: 40.0 },
    settings: {
      tonemap: 2, // Reinhard
      exposure: 0.68,
      contrast: 1.08,
      saturation: 1.1,
      specBounces: 6,
      atrousPasses: 4,
      clampIndirect: 10.0,
      taaBlend: 0.12,
    },
  };
}
