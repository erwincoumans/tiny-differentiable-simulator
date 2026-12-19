// Exact 1:1 JavaScript port of atrium_textures(), AtriumMesh, furnish_hotel(),
// build_atrium(), and HOTEL_SPHERE from python/examples/pathtracer_demo.py.

const MAT_LAMBERTIAN = 0;
const MAT_METAL = 1;
const MAT_DIELECTRIC = 2;
const MAT_EMISSIVE = 3;
const TAU = Math.PI * 2;

// Deterministic PRNG (Mulberry32) + Box-Muller Gaussian for procedural textures
function makeRng(seed) {
  let s = seed >>> 0;
  const next = () => {
    s = (s + 0x6d2b79f5) | 0;
    let t = Math.imul(s ^ (s >>> 15), 1 | s);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  let spare = null;
  return {
    uniform(lo = 0, hi = 1) { return lo + (hi - lo) * next(); },
    normal(mean = 0, std = 1) {
      if (spare !== null) {
        const v = spare;
        spare = null;
        return mean + std * v;
      }
      const u1 = Math.max(1e-12, next());
      const u2 = next();
      const r = Math.sqrt(-2 * Math.log(u1));
      const a = TAU * u2;
      spare = r * Math.sin(a);
      return mean + std * r * Math.cos(a);
    },
  };
}

function clampByte(v) {
  return v <= 0 ? 0 : (v >= 255 ? 255 : (v + 0.5) | 0);
}

/**
 * Exact port of atrium_textures(hotel) from python/examples/pathtracer_demo.py.
 * Generates 512x512 seamless sRGB textures (flipped vertically to match flip_y=True).
 */
function atriumTextures(hotel) {
  const N = 512;
  const rng = makeRng(76);

  function makeNoiseGrid(nx, ny) {
    const g = new Float32Array(ny * nx);
    for (let i = 0; i < g.length; i++) g[i] = rng.uniform(-1, 1);
    return { nx, ny, g };
  }

  function sampleGrid(grid, u, v) {
    const { nx, ny, g } = grid;
    const x = u * nx, y = v * ny;
    const ix = Math.floor(x), iy = Math.floor(y);
    let fx = x - ix, fy = y - iy;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    const x0 = ((ix % nx) + nx) % nx;
    const x1 = (x0 + 1) % nx;
    const y0 = ((iy % ny) + ny) % ny;
    const y1 = (y0 + 1) % ny;
    const a = g[y0 * nx + x0] * (1 - fx) + g[y0 * nx + x1] * fx;
    const b = g[y1 * nx + x0] * (1 - fx) + g[y1 * nx + x1] * fx;
    return a * (1 - fy) + b * fy;
  }

  // Allocate noise grids matching pathtracer_demo.py
  const gP1 = makeNoiseGrid(6, 6), gP2 = makeNoiseGrid(35, 32), gP3 = makeNoiseGrid(95, 4);
  const gX1 = makeNoiseGrid(4, 5), gX2 = makeNoiseGrid(17, 15), gX3 = makeNoiseGrid(68, 64);
  const gY1 = makeNoiseGrid(6, 4), gY2 = makeNoiseGrid(24, 21), gY3 = makeNoiseGrid(64, 69);
  const gL1 = makeNoiseGrid(9, 5), gL2 = makeNoiseGrid(29, 19), gL3 = makeNoiseGrid(75, 68);
  const gGu1 = makeNoiseGrid(4, 3), gGu2 = makeNoiseGrid(15, 3);
  const gGr1 = makeNoiseGrid(24, 2), gGr2 = makeNoiseGrid(110, 4), gGr3 = makeNoiseGrid(225, 6);

  // Hotel bookmatched Calacatta floor noise grids
  const gW1 = hotel ? makeNoiseGrid(4, 4) : null;
  const gW2 = hotel ? makeNoiseGrid(13, 11) : null;
  const gW3 = hotel ? makeNoiseGrid(43, 32) : null;
  const gW4 = hotel ? makeNoiseGrid(112, 93) : null;
  const gIv = hotel ? makeNoiseGrid(6, 5) : null;
  const gGo = hotel ? makeNoiseGrid(9, 8) : null;

  const stone = new Uint8Array(N * N * 4);
  const calcite = new Uint8Array(N * N * 4);
  const wall = new Uint8Array(N * N * 4);
  const floor = new Uint8Array(N * N * 4);
  const oak = new Uint8Array(N * N * 4);
  const walnut = new Uint8Array(N * N * 4);

  const put = (arr, o, r, g, b) => {
    arr[o] = clampByte(r);
    arr[o + 1] = clampByte(g);
    arr[o + 2] = clampByte(b);
    arr[o + 3] = 255;
  };

  for (let row = 0; row < N; row++) {
    const v = row / N;
    // flip_y=True in renderer.register_texture -> row 0 stored at bottom (N - 1 - row)
    const dstRow = N - 1 - row;
    for (let col = 0; col < N; col++) {
      const u = col / N;
      const o = (dstRow * N + col) * 4;
      const fine = rng.normal(0, 0.022);

      const plaster = 0.98 + 0.018 * sampleGrid(gP1, u, v) + 0.025 * sampleGrid(gP2, u, v) +
                      0.024 * sampleGrid(gP3, u, v) + fine;
      put(stone, o, 217 * plaster, 218 * plaster, 219 * plaster);
      put(calcite, o, 249 * plaster, 247 * plaster, 242 * plaster);
      put(wall, o, 142 * plaster, 143 * plaster, 145 * plaster);

      const grainU = u + 0.017 * sampleGrid(gGu1, u, v) + 0.003 * sampleGrid(gGu2, u, v);
      const grain = 0.97 + 0.06 * sampleGrid(gGr1, grainU, v) + 0.047 * sampleGrid(gGr2, grainU, v) +
                    0.034 * sampleGrid(gGr3, grainU, v) + fine;
      put(oak, o, 174 * grain, 148 * grain, 99 * grain);
      put(walnut, o, 104 * grain, 72 * grain, 47 * grain);

      if (hotel) {
        const folded = Math.abs(2 * u - 1);
        const warp = 0.14 * sampleGrid(gW1, folded, v) + 0.042 * sampleGrid(gW2, folded, v) +
                     0.012 * sampleGrid(gW3, folded, v) + 0.004 * sampleGrid(gW4, folded, v);
        const strata = 1.25 * folded - 1.85 * v + warp;
        const mod = (((strata + 0.5) % 1) + 1) % 1;
        const distance = Math.abs(mod - 0.5);
        const vein = Math.exp(-distance * 32) + 0.40 * Math.exp(-Math.abs(distance - 0.044) * 85);
        const ivVal = 0.985 + 0.042 * sampleGrid(gIv, folded, v);
        const gold = Math.exp(-Math.abs(distance - 0.070) * 110) * (0.5 + 0.45 * sampleGrid(gGo, folded, v));
        const cutting = (Math.min(u % 0.5, v % 0.5) < 1 / 512) ? 17 : 0;
        const fr = 222 * ivVal - vein * 98 - gold * 28 - cutting;
        const fg = 215 * ivVal - vein * 94 - gold * 44 - cutting;
        const fb = 202 * ivVal - vein * 82 - gold * 61 - cutting;
        put(floor, o, fr, fg, fb);
      } else {
        const tile = Math.floor(4 * u) + 4 * Math.floor(4 * v);
        const x = u + tile * 0.273 + 0.13 * sampleGrid(gX1, u, v) + 0.033 * sampleGrid(gX2, u, v) + 0.008 * sampleGrid(gX3, u, v);
        const y = v + tile * 0.173 + 0.07 * sampleGrid(gY1, u, v) + 0.027 * sampleGrid(gY2, u, v) + 0.006 * sampleGrid(gY3, u, v);
        const layer = sampleGrid(gL1, x, y) + 0.18 * sampleGrid(gL2, x, y) + 0.045 * sampleGrid(gL3, u, v);
        const veins = Math.exp(-8 * Math.abs(layer)) + 0.45 * Math.exp(-20 * Math.abs(layer - 0.19));
        const grout = (Math.min(u % 0.25, v % 0.25) < 1 / 512) ? 1 : 0;
        const marble = 0.99 - 0.105 * veins + 0.037 * layer + fine - 0.03 * grout;
        put(floor, o, 228 * marble, 221 * marble, 212 * marble);
      }
    }
  }

  return {
    stone: { width: N, height: N, rgba: stone, filter: 1 },
    calcite: { width: N, height: N, rgba: calcite, filter: 1 },
    wall: { width: N, height: N, rgba: wall, filter: 1 },
    floor: { width: N, height: N, rgba: floor, filter: 1 },
    oak: { width: N, height: N, rgba: oak, filter: 1 },
    walnut: { width: N, height: N, rgba: walnut, filter: 1 },
  };
}

class AtriumMesh {
  constructor() {
    this.parts = new Map();
  }

  face(material, points, scale = 3.0, along = null) {
    const a = points[0], b = points[1], c = points[2];
    const ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    const ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    const cr = [
      ab[1] * ac[2] - ab[2] * ac[1],
      ab[2] * ac[0] - ab[0] * ac[2],
      ab[0] * ac[1] - ab[1] * ac[0],
    ];
    const len = Math.hypot(cr[0], cr[1], cr[2]) || 1;
    const n = [cr[0] / len, cr[1] / len, cr[2] / len];
    let axis = 0;
    if (Math.abs(n[1]) > Math.abs(n[axis])) axis = 1;
    if (Math.abs(n[2]) > Math.abs(n[axis])) axis = 2;
    let uv = axis === 0 ? [2, 1] : (axis === 1 ? [0, 2] : [0, 1]);
    if (uv[0] === along) uv = [uv[1], uv[0]];

    let part = this.parts.get(material);
    if (!part) {
      part = { verts: [], indices: [] };
      this.parts.set(material, part);
    }
    const start = part.verts.length / 9;
    for (const pt of points) {
      part.verts.push(pt[0], pt[1], pt[2], 1.0, n[0], n[1], n[2], pt[uv[0]] / scale, pt[uv[1]] / scale);
    }
    for (let k = 1; k < points.length - 1; k++) {
      part.indices.push(start, start + k, start + k + 1);
    }
  }

  box(mat, x0, x1, y0, y1, z0, z1, along = null, bottom = null) {
    this.face(mat, [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], 3.0, along);
    this.face(mat, [[x1, y0, z0], [x0, y0, z0], [x0, y1, z0], [x1, y1, z0]], 3.0, along);
    this.face(mat, [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]], 3.0, along);
    this.face(mat, [[x1, y0, z1], [x1, y0, z0], [x1, y1, z0], [x1, y1, z1]], 3.0, along);
    this.face(mat, [[x0, y1, z1], [x1, y1, z1], [x1, y1, z0], [x0, y1, z0]], 3.0, along);
    this.face(bottom || mat, [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], 3.0, along);
  }

  column(mat, x, z, radius, bottom, top, sides) {
    const ring = [];
    for (let k = 0; k < sides; k++) {
      const a = (TAU * k) / sides;
      ring.push([x + radius * Math.cos(a), z + radius * Math.sin(a)]);
    }
    for (let k = 0; k < sides; k++) {
      const [ax, az] = ring[k];
      const [bx, bz] = ring[(k - 1 + sides) % sides];
      this.face(mat, [[ax, bottom, az], [bx, bottom, bz], [bx, top, bz], [ax, top, az]]);
    }
    const cap = [];
    for (let k = sides - 1; k >= 0; k--) cap.push([ring[k][0], top, ring[k][1]]);
    this.face(mat, cap);
  }

  sculpture() {
    const x = 7.84, y = 3.50, z = -11.56, r = 1.95;
    const pt = (lat, lon) => [
      x + r * Math.cos(lat) * Math.cos(lon),
      y + r * Math.sin(lat),
      z + r * Math.cos(lat) * Math.sin(lon),
    ];
    const rings = [];
    for (let deg = -70; deg < 90; deg += 10) rings.push((deg * Math.PI) / 180);
    for (let k = 0; k < 32; k++) {
      const a = (TAU * k) / 32, b = (TAU * (k + 1)) / 32;
      for (let i = 0; i < rings.length - 1; i++) {
        const low = rings[i], high = rings[i + 1];
        this.face('orb', [pt(low, b), pt(low, a), pt(high, a), pt(high, b)]);
      }
      this.face('orb', [pt(rings[rings.length - 1], b), pt(rings[rings.length - 1], a), [x, y + r, z]]);
    }
    const bot = [];
    for (let k = 0; k < 32; k++) bot.push(pt(rings[0], (TAU * k) / 32));
    this.face('orb', bot);
  }
}

function furnishHotel(m) {
  const box = (...args) => m.box(...args);
  // Thin index-1 glass finish over the patterned stone
  m.face('polish', [[-3, 0.009, 8], [19.5, 0.009, 8], [19.5, 0.009, -27], [-3, 0.009, -27]]);
  for (const x of [1.90, 2.02, 13.60, 13.72]) {
    box('brass', x, x + 0.026, 0.010, 0.014, -26.95, 8);
  }
  for (const z of [-7.86, -11.6, -15.35, -19.1, -22.85, -26.5]) {
    m.column('brass', 1.015, z, 0.413, 0.018, 0.14, 36);
    m.column('brass', 1.015, z, 0.413, 4.13, 4.29, 36);
  }
  for (let x = 2; x < 15; x++) box('brass', x, x + 0.035, 5.43, 6.15, -17.97, -17.93);
  box('brass', 1.63, 14.3, 6.14, 6.19, -17.99, -17.91);
  for (let z = -17; z < -11; z++) box('brass', 14.17, 14.21, 5.43, 6.15, z, z + 0.035);
  box('brass', 14.15, 14.23, 6.14, 6.19, -17.99, -12);

  // Framed walnut panels with pairs of opal sconces
  for (const z of [-10.8, -8.4, -6, -3.6, -1.2, 1.2, 3.6, 6]) {
    box('walnut', 19.39, 19.49, 0.14, 10.3, z - 1.18, z + 1.18);
    box('brass', 19.374, 19.39, 0.14, 10.3, z - 1.16, z - 1.13);
    box('brass', 19.36, 19.39, 5.0, 6.38, z - 0.15, z + 0.15);
    for (const offset of [-0.085, 0.085]) {
      m.column('opal', 19.31, z + offset, 0.045, 5.08, 6.30, 12);
    }
  }
  for (const z of [-24, -13.2, -8.9, -4.6, -0.3]) {
    box('brass', -2.99, -2.9, 1.48, 2.4, z - 0.17, z + 0.17);
    m.column('opal', -2.85, z, 0.09, 1.56, 2.32, 16);
  }

  // Floating two-ring brass/opal chandelier framing the crystal sphere
  const cx = 7.84, cz = -11.56;
  for (const [radius, y] of [[2.1, 7.50], [1.26, 6.94]]) {
    for (let k = 0; k < 80; k++) {
      const a = (TAU * k) / 80, b = (TAU * (k + 1)) / 80;
      const arc = (r, h, ang) => [cx + r * Math.cos(ang), h, cz + r * Math.sin(ang)];
      const inside = radius - 0.10;
      m.face('brass', [arc(radius, y, b), arc(radius, y, a), arc(radius, y + 0.11, a), arc(radius, y + 0.11, b)]);
      m.face('brass', [arc(inside, y, a), arc(inside, y, b), arc(inside, y + 0.11, b), arc(inside, y + 0.11, a)]);
      m.face('brass', [arc(inside, y + 0.11, a), arc(inside, y + 0.11, b), arc(radius, y + 0.11, b), arc(radius, y + 0.11, a)]);
      m.face('opal', [arc(inside, y, b), arc(inside, y, a), arc(radius, y, a), arc(radius, y, b)]);
    }
    for (let k = 0; k < 3; k++) {
      const angle = (TAU * k) / 3 + 0.45;
      m.column('cable', cx + radius * Math.cos(angle), cz + radius * Math.sin(angle), 0.030, y + 0.11, 11.05, 16);
    }
  }

  // Honed stone reception counter, reeded timber front, illuminated toe kick, desk lamps
  box('calcite', 1.64, 6.56, 0.012, 0.25, -25.51, -24.70);
  box('walnut', 1.6, 6.6, 0.25, 1.18, -25.55, -24.45);
  box('walnut', 1.6, 6.6, 0.14, 0.25, -24.53, -24.45);
  m.face('kick_light', [[1.68, 0.025, -24.695], [6.52, 0.025, -24.695],
                        [6.52, 0.165, -24.695], [1.68, 0.165, -24.695]]);
  for (let k = 0; k < 46; k++) {
    const x = 1.62 + k * 0.108;
    box('oak', x, x + 0.065, 0.14, 1.11, -24.46, -24.40);
  }
  box('calcite', 1.48, 6.72, 1.14, 1.26, -25.62, -24.34);
  for (const x of [2.15, 5.85]) {
    m.column('brass', x, -24.96, 0.11, 1.26, 1.31, 24);
    m.column('brass', x, -24.96, 0.028, 1.31, 1.60, 16);
    m.column('opal', x, -24.96, 0.18, 1.60, 1.74, 32);
  }

  // Moss velvet banquettes with leather frames and recessed brass bases
  for (const [x, z] of [[2.72, -5.1], [10.15, -5.45], [11.15, -22.6]]) {
    box('brass', x + 0.16, x + 2.12, 0.018, 0.14, z - 0.79, z - 0.12);
    box('leather', x, x + 2.28, 0.14, 0.31, z - 0.91, z);
    for (let k = 0; k < 3; k++) {
      const left = x + k * 0.76 + 0.015;
      box('velvet', left, left + 0.732, 0.31, 0.48, z - 0.72, z - 0.018);
      box('velvet', left, left + 0.732, 0.34, 0.84, z - 0.91, z - 0.725);
    }
    box('leather', x - 0.065, x + 0.045, 0.27, 0.66, z - 0.91, z - 0.035);
    box('leather', x + 2.24, x + 2.35, 0.27, 0.66, z - 0.91, z - 0.035);
  }

  // Brass planters with splayed palm fronds
  for (const [px, pz] of [[1.83, -16.6], [12.85, -8.15], [7.5, -24.5]]) {
    m.column('brass', px, pz, 0.30, 0.015, 0.52, 36);
    m.column('soil', px, pz, 0.286, 0.52, 0.525, 32);
    for (let leaf = 0; leaf < 12; leaf++) {
      const az = leaf * 2.40;
      const reach = 0.57 + 0.18 * Math.sin(leaf * 5.12);
      const rise = 0.83 + 0.34 * Math.cos(leaf * 1.49);
      const frond = (t, width) => {
        const d = reach * t * t;
        return [
          px + d * Math.cos(az) - width * Math.sin(az),
          0.51 + rise * Math.sin(2.05 * t),
          pz + d * Math.sin(az) + width * Math.cos(az),
        ];
      };
      for (let k = 0; k < 7; k++) {
        const t = k / 7, u = (k + 1) / 7;
        const w0 = 0.07 * Math.sin(Math.PI * t), w1 = 0.07 * Math.sin(Math.PI * u);
        const corners = [frond(t, -w0), frond(u, -w1), frond(u, w1), frond(t, w0)];
        if (k === 0) corners.pop();
        if (k === 6) corners.splice(2, 1);
        m.face('foliage', corners);
      }
    }
  }
}

export function buildAtriumScene(hotel = false) {
  const m = new AtriumMesh();
  const box = (...args) => m.box(...args);

  m.face('floor', [[-3, 0, 8], [19.5, 0, 8], [19.5, 0, -27], [-3, 0, -27]], 6.5);
  box('wall', -3, 19.5, 0, 11.25, 8, 8.2);
  box('wall', -3, 19.5, 11.1, 11.3, -27, 8);

  // Back wall and deep rose hall
  box('wall', -3, 0.35, 0, 11.1, -27.3, -27);
  box('wall', 10.74, 19.5, 0, 11.1, -27.3, -27);
  box('wall', 0.35, 10.74, 9.04, 11.1, -27.3, -27);
  for (const x of [0.35, 10.24]) box('frame', x, x + 0.5, 0, 9.04, -27.55, -26.98);
  box('frame', 0.85, 10.24, 8.57, 9.04, -27.55, -26.98);
  box('burgundy', 0.33, 0.85, 0, 8.6, -35, -27.55);
  box('burgundy', 10.24, 10.75, 0, 8.6, -35, -27.55);
  box('burgundy', 0.35, 10.74, 8.58, 8.75, -35, -27.5);
  box('burgundy', 0.35, 10.74, -0.2, 0, -35, -27);
  box('burgundy', 0.35, 10.74, 0, 8.6, -35.3, -35);
  box('burgundy', 0.85, 10.24, 8.20, 8.60, -27.55, -27.44);
  m.face('rose_cove', [[0.86, 8.20, -27.56], [10.21, 8.20, -27.56],
                       [10.21, 8.57, -27.56], [0.86, 8.57, -27.56]]);
  for (let k = 0; k < 4; k++) box('burgundy', 1.6, 9.42, 0, (k + 1) * 0.36, -35, -28.55 - k * 0.78);
  for (let col = 0; col < 6; col++) {
    for (let row = 0; row < 6; row++) {
      const x = 1.15 + col * 1.25, y = 1.48 + row * 1.15;
      m.face('rose_edge', [[x, y, -34.96], [x + 1.18, y, -34.96],
                           [x + 1.18, y + 1.08, -34.96], [x, y + 1.08, -34.96]]);
      m.face('rose_light', [[x + 0.06, y + 0.06, -34.955], [x + 1.12, y + 0.06, -34.955],
                            [x + 1.12, y + 1.02, -34.955], [x + 0.06, y + 1.02, -34.955]]);
    }
  }

  // Side walls with recessed amber & green halls
  box('wall', -3.25, -3, 0, 11.1, -27, -20.15);
  box('wall', -3.25, -3, 0, 11.1, -16.7, 8);
  box('wall', -3.25, -3, 3.38, 11.1, -20.15, -16.7);
  box('frame', -3.27, -3.02, 0, 3.38, -20.15, -16.7);
  box('frame', -3.02, -3.01, 0, 3.14, -19.97, -16.88);
  for (const [za, zb] of [[-27, -20.9], [-16.4, -15.05], [-12.35, 8]]) {
    box('wall', 19.5, 19.8, 0, 11.1, za, zb);
  }
  box('wall', 19.5, 19.8, 3.18, 11.1, -20.9, -16.4);
  box('wall', 19.5, 19.8, 0, 5.42, -15.05, -12.35);
  box('wall', 19.5, 19.8, 8.03, 11.1, -15.05, -12.35);
  for (const [za, zb, bottom, top, end, finish, light] of [
    [-20.9, -16.4, 0, 3.18, 21.75, 'amber', 'amber_light'],
    [-15.05, -12.35, 5.42, 8.03, 20.70, 'green', 'green_light'],
  ]) {
    box('frame', 19.48, 20.05, bottom, top, za, za + 0.18);
    box('frame', 19.48, 20.05, bottom, top, zb - 0.18, zb);
    box('frame', 19.48, 20.05, top - 0.18, top, za + 0.18, zb - 0.18);
    box(finish, 19.5, end, bottom - 0.12, bottom, za, zb);
    box(finish, 20.05, end, bottom, top, za, za + 0.18);
    box(finish, 20.05, end, bottom, top, zb - 0.18, zb);
    box(finish, 19.8, end, top, top + 0.1, za, zb);
    box(finish, end, end + 0.1, bottom, top, za, zb);
    m.face(light, [[end - 0.82, top - 0.04, za + 0.2], [end - 0.08, top - 0.04, za + 0.2],
                   [end - 0.08, top - 0.04, zb - 0.2], [end - 0.82, top - 0.04, zb - 0.2]]);
  }

  // Upper gallery slabs & linear gallery light
  box('stone', -3, 1.62, 4.30, 5.43, -27, -7.35);
  box('calcite', 1.62, 19.5, 4.30, 5.43, -20.7, -17.9);
  box('calcite', 14.12, 19.5, 4.30, 5.43, -17.9, -12.0);
  box('stone', 14.61, 19.5, 4.30, 5.43, -12, -11.04);
  m.face('gallery_light', [[1.625, 4.65, -17.85], [1.625, 4.65, -7.50],
                           [1.625, 5.12, -7.50], [1.625, 5.12, -17.85]]);

  for (const z of [-7.86, -11.6, -15.35, -19.1, -22.85, -26.5]) {
    m.column('stone', 1.015, z, 0.395, 0, 4.30, 10);
  }
  for (const z of [-12.35, -16.95, -20.3]) {
    box('stone', 14.12, 14.67, 0, 4.3, z - 0.31, z + 0.31);
  }

  // Inclined access ramp & cove light channel
  for (const [x0, x1, foot] of [[14.61, 14.83, 0.08], [14.83, 19.5, -1.45]]) {
    for (const x of [x0, x1]) {
      const f = [[x, 0, -11.04], [x, 0, foot], [x, 5.43, -11.04]];
      m.face('stone', x === x0 ? f : [f[2], f[1], f[0]]);
    }
    m.face('stone', [[x0, 0, foot], [x1, 0, foot], [x1, 5.43, -11.04], [x0, 5.43, -11.04]]);
  }
  for (const [za, ya, zb, yb] of [[-17.88, 5.43, -11.04, 5.43], [-11.04, 5.43, -1.45, 0]]) {
    for (const [x, material] of [[15.07, 'stone'], [15.15, 'cove_light']]) {
      m.face(material, [[x, ya, za], [x, yb, zb], [x, yb + 0.22, zb], [x, ya + 0.22, za]]);
    }
    m.face('stone', [[15.07, ya + 0.22, za], [15.07, yb + 0.22, zb],
                     [15.15, yb + 0.22, zb], [15.15, ya + 0.22, za]]);
  }

  // Centerpiece dais & walnut drum
  box('stone', 5.49, 10.16, 0, 0.39, -13.82, -9.31);
  box('stone', 6.04, 9.61, 0.39, 0.79, -13.27, -9.86);
  m.column('walnut', 7.84, -11.56, 0.63, 0.79, 1.70, 16);

  if (hotel) {
    furnishHotel(m);
  } else {
    m.sculpture();
    for (const [x, z] of [[2.91, -5.22], [10.12, -5.08], [3.23, -21.64], [10.66, -22.74]]) {
      box('oak', x + 0.27, x + 1.61, 0, 0.065, z - 0.56, z - 0.21);
      box('oak', x, x + 1.88, 0.065, 0.497, z - 0.77, z);
    }
  }

  // 3x8 coffered ceiling skylight with deep timber reveals & mullions
  for (let i = 0; i < 4; i++) {
    const x = 1.68 + 4 * i;
    box('reveal', x, x + 0.8, 10.15, 11.06, -24.42, 8.38, 2, 'oak');
  }
  for (let i = 0; i < 3; i++) {
    const x = 2.48 + 4 * i;
    for (let j = 0; j < 9; j++) {
      const z = -24.42 + 4 * j;
      box('reveal', x, x + 3.2, 10.15, 11.06, z, z + 0.8, 0, 'oak');
      if (j === 8) break;
      const za = z + 0.8, zb = z + 4;
      m.face(j === 1 || j === 2 ? 'diffuser_bright' : 'diffuser',
             [[x, 11.05, za], [x + 3.2, 11.05, za], [x + 3.2, 11.05, zb], [x, 11.05, zb]]);
      box('stone', x + 1.565, x + 1.635, 11.02, 11.045, za, zb);
      box('stone', x, x + 3.2, 11.02, 11.045, za + 1.565, za + 1.635);
    }
  }

  // Textures & material assignments matching AtriumMesh.upload()
  const texMap = atriumTextures(hotel);
  const textures = [];
  const texIdx = {};
  for (const [k, v] of Object.entries(texMap)) {
    texIdx[k] = textures.length;
    textures.push(v);
  }

  const finishes = {
    orb: ['calcite', [1, 1, 1]],
    burgundy: ['stone', [0.69, 0.46, 0.52]],
    amber: ['stone', [0.87, 0.64, 0.38]],
    green: ['stone', [0.23, 0.53, 0.32]],
    reveal: ['oak', [0.33, 0.35, 0.39]],
    frame: ['oak', [0.65, 0.60, 0.53]],
  };
  const emit = {
    diffuser: [3.5, 3.55, 3.60],
    diffuser_bright: [5.7, 5.65, 5.5],
    rose_light: [1.04, 0.115, 0.225],
    rose_edge: [0.75, 0.082, 0.18],
    rose_cove: [2.65, 0.38, 0.58],
    amber_light: [2.7, 1.7, 0.83],
    green_light: [0.42, 1.7, 0.68],
    gallery_light: [3.85, 3.86, 3.88],
    cove_light: [12.5, 12.45, 12.4],
  };

  if (hotel) {
    Object.assign(finishes, {
      brass: [null, [0.91, 0.79, 0.58]],
      cable: [null, [0.31, 0.29, 0.26]],
      leather: ['walnut', [0.67, 0.56, 0.45]],
      velvet: ['stone', [0.29, 0.38, 0.29]],
      foliage: ['stone', [0.22, 0.47, 0.32]],
      soil: ['walnut', [0.28, 0.21, 0.18]],
      burgundy: ['walnut', [0.94, 0.89, 0.81]],
      green: ['stone', [0.53, 0.57, 0.48]],
      frame: ['walnut', [1.0, 0.96, 0.91]],
      wall: ['stone', [0.59, 0.57, 0.54]],
    });
    Object.assign(emit, {
      diffuser: [3.65, 3.15, 2.62],
      diffuser_bright: [5.5, 4.88, 4.03],
      rose_light: [1.8, 0.96, 0.46],
      rose_edge: [1.1, 0.59, 0.27],
      rose_cove: [2.4, 1.7, 1.18],
      green_light: [1.8, 1.6, 1.14],
      opal: [4.6, 2.95, 1.58],
      kick_light: [0.52, 0.44, 0.33],
    });
  }

  const shapes = [];
  const instances = [];
  for (const [mat, part] of m.parts.entries()) {
    const fin = finishes[mat] || [mat, [1, 1, 1]];
    const texName = fin[0];
    let color = [...fin[1]];
    let ptMat = MAT_LAMBERTIAN;
    let param = 0;
    let emission = [0, 0, 0];
    if (mat === 'polish') {
      ptMat = MAT_DIELECTRIC;
      param = 1.0; // thin-pane glass finish
    } else if (mat === 'brass') {
      ptMat = MAT_METAL;
      param = 0.18;
    } else if (emit[mat]) {
      ptMat = MAT_EMISSIVE;
      emission = emit[mat];
      color = emission.map((v) => Math.min(1, v));
    }
    const shapeId = shapes.length;
    shapes.push({
      kind: 'mesh',
      vertices: new Float32Array(part.verts),
      indices: new Int32Array(part.indices),
      texture: texName && texIdx[texName] !== undefined ? texIdx[texName] : -1,
      material: ptMat,
      param,
      emission,
    });
    instances.push({ shape: shapeId, pos: [0, 0, 0], color: [...color, 1] });
  }

  let sphereInst = -1;
  if (hotel) {
    const sphereShape = shapes.length;
    shapes.push({ kind: 'sphere', material: MAT_DIELECTRIC, param: 1.5 });
    sphereInst = instances.length;
    instances.push({
      shape: sphereShape,
      pos: [7.84, 3.60, -11.56],
      scale: [3.88, 3.88, 3.88],
      color: [1, 1, 1, 1],
    });
  }

  return {
    name: hotel ? 'hotel' : 'atrium',
    label: hotel ? 'Hotel Lobby (TDS)' : 'Marble Atrium (TDS)',
    textures,
    shapes,
    instances,
    animate: hotel ? ((insts, t) => { insts[sphereInst].pos[1] = 3.60 + 0.18 * Math.sin(t * 1.3); }) : null,
    lights: {
      up: [0, 1, 0],
      skyZenith: [0, 0, 0],
      skyHorizon: [0, 0, 0],
      skyGround: [0, 0, 0],
      sunOn: false,
      lampOn: false,
    },
    // Exact pathtracer_demo.py orbit cameras (target, distance, yaw, pitch, fov)
    orbitCamera: hotel
      ? { target: [6.983, 3.077, -12.095], distance: 14, yaw: 150, pitch: 4.5, fov: 58.7155 }
      : { target: [6.89365, 4.03107, -11.94016], distance: 14, yaw: 150, pitch: 10, fov: 58.7155 },
    settings: {
      tonemap: hotel ? 1 : 0, // ACES for hotel, Clamp for atrium
      exposure: hotel ? 0.93 : 1.0,
      contrast: 1.0,
      saturation: 1.0,
      specBounces: 6,
      atrousPasses: 4,
      clampIndirect: 10.0,
      taaBlend: 0.12,
    },
  };
}
