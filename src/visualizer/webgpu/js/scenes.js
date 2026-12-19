// Exact MODELS catalog & 100% client-side scene loaders matching
// python/examples/pathtracer_demo.py (loads original assets from their upstream URLs
// and caches them locally in browser IndexedDB for GitHub Pages hosting).

import { fetchCachedAsset, putCachedAsset, listCachedUrls } from './asset_cache.js?v=20261218-3';
import { extractZip, decodeExr, parseObjScene } from './loaders.js?v=20261218-3';
import { buildAtriumScene } from './scene_atrium.js?v=20261218-3';
import { buildChessScene } from './scene_chess.js?v=20261218-3';

export const MAT_LAMBERTIAN = 0;
export const MAT_METAL = 1;
export const MAT_DIELECTRIC = 2;
export const MAT_EMISSIVE = 3;

export const ARCHIVE = 'https://casual-effects.com/g3d/data10';
export const ASSETS_BASE = './assets';
export const CORNELL_VIEWS = ['front', 'wide', 'detail', 'caustics'];

// The holiday scene opens first (shortcut 0). Other scene keys stay stable.
// Holiday geometry is bundled; archive models retain their upstream download URLs.
export const MODELS = [
  {
    id: 'holiday',
    key: '0',
    label: 'Happy Holidays to Ray Tracers',
    type: 'gltf',
    revision: 2,
    urls: [`${ASSETS_BASE}/holiday/holiday.gltf?v=2`],
    credit: 'Holiday reference reconstruction; Stanford bunny from NVIDIA Warp (Apache-2.0)',
  },
  {
    id: 'cornell',
    key: '1',
    label: 'Cornell Box (2 Spheres)',
    type: 'zip_obj',
    urls: [`${ARCHIVE}/common/model/CornellBox/CornellBox.zip`],
    obj: 'CornellBox-Sphere.obj',
    credit: 'Cornell Box, (c) 2009 Morgan McGuire (Cornell University data), CC BY 3.0',
    camera: { target: [0.0, 0.8, 0.0], distance: 3.0, yaw: 180.0, pitch: 0.0, fov: 39.0 },
    lamp_from: 'light',
    sky: null,
    tonemap: 0, // clamp
    exposure: 2.5,
  },
  {
    id: 'hotel',
    key: '2',
    label: 'Hotel Lobby',
    type: 'hotel',
    urls: [],
    credit: 'Hotel lobby variation of the procedural atrium',
  },
  {
    id: 'sponza',
    key: '3',
    label: 'Crytek Sponza (76 MB)',
    type: 'zip_obj',
    urls: [`${ARCHIVE}/common/model/crytek_sponza/sponza.zip`],
    obj: 'sponza.obj',
    credit: 'Crytek Sponza, (c) 2010 Frank Meinl, Crytek, CC BY 3.0',
    camera: { target: [-1200.0, 330.0, 150.0], distance: 2050.0, yaw: -80.0, pitch: 7.0, fov: 62.0 },
    sun: { direction: [0.35, 0.92, 0.18], radiance: [3.2, 3.0, 2.7], angle: 0.8 },
    sky: [[0.75, 1.0, 1.5], [1.2, 1.28, 1.4], [0.5, 0.45, 0.4]],
    tonemap: 1, // aces
    exposure: 2.0,
  },
  {
    id: 'mori_knob',
    key: '4',
    label: 'Mori Knob',
    type: 'zip_obj',
    urls: [`${ARCHIVE}/common/model/mori_knob/mori_knob.zip`],
    obj: 'testObj.obj',
    credit: 'Mori Knob, (c) Yasutoshi Mori, CC BY 3.0',
    camera: { target: [0.0, 0.0, 0.0], distance: 1.75, yaw: 15.0, pitch: -35.0, fov: 38.0 },
    lamp_from: 'Material',
    lamp_scale: 12.0,
    sky: [[0.55, 0.55, 0.55], [0.65, 0.65, 0.65], [0.30, 0.30, 0.30]],
    materials: { OuterMat: ['metal', [0.80, 0.36, 0.12], 0.15] },
    tonemap: 1,
    exposure: 1.2,
  },
  {
    id: 'fireplace_room',
    key: '5',
    label: 'Fireplace Room (9 MB)',
    type: 'zip_obj',
    urls: [`${ARCHIVE}/research/model/fireplace_room/fireplace_room.zip`],
    obj: 'fireplace_room.obj',
    credit: 'Fireplace Room, (c) Wig42 (blendswap.com), CC BY 3.0',
    camera: { target: [0.0, 1.2, -1.0], distance: 5.06, yaw: -71.6, pitch: -1.1, fov: 60.0 },
    sky: null,
    tonemap: 1,
    exposure: 1.0,
  },
  {
    id: 'living_room',
    key: '6',
    label: 'Living Room (14 MB)',
    type: 'zip_obj',
    urls: [`${ARCHIVE}/research/model/living_room/living_room.zip`],
    obj: 'living_room.obj',
    credit: 'Living Room, (c) 2012 Jay-Artist (blendswap.com), CC BY 3.0',
    camera: { target: [0.2, 1.3, 1.0], distance: 6.06, yaw: -172.4, pitch: -1.9, fov: 60.0 },
    sky: null,
    tonemap: 1,
    exposure: 1.0,
  },
  {
    id: 'cornell2026',
    key: '7',
    label: 'Cornell Box 2026 (93 MB)',
    type: 'cornell2026',
    urls: [
      `https://boksajak.github.io/files/cornell_box_2026/Cornell_Box_2026_Slatted_Pendant.gltf`,
      `https://boksajak.github.io/files/cornell_box_2026/Cornell_Striped_Studio_4K.exr`,
    ],
    credit: 'Cornell Box 2026, Jakub Boksansky (Cornell University original), CC0',
  },
  {
    id: 'atrium',
    key: '8',
    label: 'Marble Atrium',
    type: 'atrium',
    urls: [],
    credit: 'Procedural marble atrium, reconstructed from the reference image',
  },
  {
    id: 'chess',
    key: '9',
    label: 'Chess Set',
    type: 'chess',
    urls: [],
    credit: 'Procedural chess set, (c) 2026 NVIDIA, Apache-2.0 (warp-optix)',
  },
];

function linearToSrgb(c) {
  const x = Math.max(0, Math.min(1, c));
  return x <= 0.0031308 ? 12.92 * x : 1.055 * Math.pow(x, 1 / 2.4) - 0.055;
}

/**
 * Exact Belcour & Barla (2017) thin-film reflectance LUT (256 samples)
 * matching film_reflectance() in python/examples/pathtracer_demo.py.
 */
export function filmReflectance(f0, film) {
  const n = film.iridescenceIor ?? 1.3;
  const thickness = film.iridescenceThicknessMaximum ?? 400;
  const factor = film.iridescenceFactor ?? 1.0;
  const N = 256;
  const out = new Float32Array(N * 3);
  const base = [f0[0], f0[1], f0[2]];
  const metalIor = base.map((b) => {
    const sb = Math.sqrt(Math.min(Math.max(b, 0), 0.99999));
    return (1 + sb) / (1 - sb);
  });

  const fresnel = (a, b, c) => {
    const r0 = ((a - b) / (a + b)) ** 2;
    return r0 + (1 - r0) * ((1 - c) ** 5);
  };

  const amp = [5.4856e-13, 4.4201e-13, 5.2481e-13, 0.97470e-13];
  const freq = [1.681e6, 1.7953e6, 2.2084e6, 2.2399e6];
  const vari = [4.3278e9, 9.3046e9, 6.6121e9, 4.5282e9];
  const weights = amp.map((a, i) => (a * Math.sqrt(2 * Math.PI * vari[i])) / 1.0685e-7);
  const toRgb = [
    [3.24045, -0.96927, 0.05564],
    [-1.53714, 1.87601, -0.20403],
    [-0.49853, 0.04156, 1.05723],
  ];

  for (let i = 0; i < N; i++) {
    const cos = i / (N - 1);
    const trans = Math.sqrt(Math.max(0, 1 - (1 - cos * cos) / (n * n)));
    const outer = fresnel(1, n, cos);
    const rgb = [0, 0, 0];
    const inner = [0, 0, 0];
    const prod = [0, 0, 0];
    const ret = [0, 0, 0];
    for (let c = 0; c < 3; c++) {
      inner[c] = fresnel(n, metalIor[c], trans);
      prod[c] = Math.min(0.99999, Math.max(0, outer * inner[c]));
      ret[c] = (inner[c] * (1 - outer) * (1 - outer)) / (1 - prod[c]);
      rgb[c] = outer + ret[c];
    }

    for (const order of [1, 2]) {
      const phase = order * 4 * Math.PI * n * thickness * 1e-9 * trans;
      const w = [0, 0, 0, 0];
      for (let k = 0; k < 4; k++) {
        w[k] = weights[k] * Math.exp(-vari[k] * phase * phase) * Math.cos(freq[k] * phase);
      }
      w[0] += w[3];
      const wrgb = [
        w[0] * toRgb[0][0] + w[1] * toRgb[1][0] + w[2] * toRgb[2][0],
        w[0] * toRgb[0][1] + w[1] * toRgb[1][1] + w[2] * toRgb[2][1],
        w[0] * toRgb[0][2] + w[1] * toRgb[1][2] + w[2] * toRgb[2][2],
      ];
      for (let c = 0; c < 3; c++) {
        const sgn = metalIor[c] >= n ? -1 : 1;
        rgb[c] += 2 * (ret[c] + outer - 1) * ((sgn * Math.sqrt(prod[c])) ** order) * wrgb[c];
      }
    }

    for (let c = 0; c < 3; c++) {
      const uncoated = base[c] + (1 - base[c]) * ((1 - cos) ** 5);
      out[i * 3 + c] = Math.min(1, Math.max(0, uncoated + factor * (rgb[c] - uncoated)));
    }
  }
  return out;
}

// -- Client-side glTF 2.0 / GLB parser ---------------------------------------

function mat4Identity() {
  return new Float64Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]);
}
function mat4Mul(a, b) {
  const o = new Float64Array(16);
  for (let c = 0; c < 4; c++) {
    for (let r = 0; r < 4; r++) {
      o[c * 4 + r] =
        a[0 * 4 + r] * b[c * 4 + 0] + a[1 * 4 + r] * b[c * 4 + 1] +
        a[2 * 4 + r] * b[c * 4 + 2] + a[3 * 4 + r] * b[c * 4 + 3];
    }
  }
  return o;
}
function mat4FromTRS(t, q, s) {
  const [x, y, z, w] = q;
  const x2 = x + x, y2 = y + y, z2 = z + z;
  const xx = x * x2, xy = x * y2, xz = x * z2;
  const yy = y * y2, yz = y * z2, zz = z * z2;
  const wx = w * x2, wy = w * y2, wz = w * z2;
  return new Float64Array([
    (1 - (yy + zz)) * s[0], (xy + wz) * s[0], (xz - wy) * s[0], 0,
    (xy - wz) * s[1], (1 - (xx + zz)) * s[1], (yz + wx) * s[1], 0,
    (xz + wy) * s[2], (yz - wx) * s[2], (1 - (xx + yy)) * s[2], 0,
    t[0], t[1], t[2], 1,
  ]);
}
function decomposeMat4(m) {
  const pos = [m[12], m[13], m[14]];
  let sx = Math.hypot(m[0], m[1], m[2]) || 1;
  let sy = Math.hypot(m[4], m[5], m[6]) || 1;
  let sz = Math.hypot(m[8], m[9], m[10]) || 1;
  const det =
    m[0] * (m[5] * m[10] - m[6] * m[9]) -
    m[4] * (m[1] * m[10] - m[2] * m[9]) +
    m[8] * (m[1] * m[6] - m[2] * m[5]);
  if (det < 0) sx = -sx;
  const r00 = m[0] / sx, r10 = m[1] / sx, r20 = m[2] / sx;
  const r01 = m[4] / sy, r11 = m[5] / sy, r21 = m[6] / sy;
  const r02 = m[8] / sz, r12 = m[9] / sz, r22 = m[10] / sz;
  const tr = r00 + r11 + r22;
  let qx, qy, qz, qw;
  if (tr > 0) {
    const S = Math.sqrt(tr + 1.0) * 2;
    qw = 0.25 * S; qx = (r21 - r12) / S; qy = (r02 - r20) / S; qz = (r10 - r01) / S;
  } else if (r00 > r11 && r00 > r22) {
    const S = Math.sqrt(1.0 + r00 - r11 - r22) * 2;
    qw = (r21 - r12) / S; qx = 0.25 * S; qy = (r01 + r10) / S; qz = (r02 + r20) / S;
  } else if (r11 > r22) {
    const S = Math.sqrt(1.0 + r11 - r00 - r22) * 2;
    qw = (r02 - r20) / S; qx = (r01 + r10) / S; qy = 0.25 * S; qz = (r12 + r21) / S;
  } else {
    const S = Math.sqrt(1.0 + r22 - r00 - r11) * 2;
    qw = (r10 - r01) / S; qx = (r02 + r20) / S; qy = (r12 + r21) / S; qz = 0.25 * S;
  }
  const ql = Math.hypot(qx, qy, qz, qw) || 1;
  return { pos, orn: [qx / ql, qy / ql, qz / ql, qw / ql], scale: [sx, sy, sz] };
}

async function decodeDataUriFast(dataUri) {
  const resp = await fetch(dataUri);
  return new Uint8Array(await resp.arrayBuffer());
}

async function decodeGltfImageBlob(blob, maxDim = 1024) {
  const bmp = await createImageBitmap(blob, { colorSpaceConversion: 'none' });
  let w = bmp.width, h = bmp.height;
  if (Math.max(w, h) > maxDim) {
    const scale = maxDim / Math.max(w, h);
    w = Math.max(1, Math.round(w * scale));
    h = Math.max(1, Math.round(h * scale));
  }
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const ctx = c.getContext('2d', { willReadFrequently: true });
  ctx.drawImage(bmp, 0, 0, w, h);
  bmp.close();
  const imgData = ctx.getImageData(0, 0, w, h);
  return { width: w, height: h, rgba: new Uint8Array(imgData.data.buffer), filter: 1 };
}

const COMP_BYTES = { 5120: 1, 5121: 1, 5122: 2, 5123: 2, 5125: 4, 5126: 4 };
const TYPE_COUNT = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT4: 16 };

function readAccessor(gltf, buffers, accIdx) {
  const acc = gltf.accessors[accIdx];
  const bv = gltf.bufferViews[acc.bufferView];
  const buf = buffers[bv.buffer];
  const numComp = TYPE_COUNT[acc.type];
  const compBytes = COMP_BYTES[acc.componentType];
  const byteOff = (bv.byteOffset || 0) + (acc.byteOffset || 0);
  const stride = bv.byteStride || numComp * compBytes;
  if (stride === numComp * compBytes && acc.componentType === 5126 && ((buf.byteOffset + byteOff) & 3) === 0) {
    return new Float32Array(buf.buffer, buf.byteOffset + byteOff, acc.count * numComp);
  }
  const out = new Float32Array(acc.count * numComp);
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  for (let i = 0; i < acc.count; i++) {
    const base = byteOff + i * stride;
    for (let c = 0; c < numComp; c++) {
      const p = base + c * compBytes;
      let val = 0;
      if (acc.componentType === 5126) val = dv.getFloat32(p, true);
      else if (acc.componentType === 5125) val = dv.getUint32(p, true);
      else if (acc.componentType === 5123) val = dv.getUint16(p, true);
      else if (acc.componentType === 5122) val = dv.getInt16(p, true);
      else if (acc.componentType === 5121) val = dv.getUint8(p);
      else if (acc.componentType === 5120) val = dv.getInt8(p);
      if (acc.normalized) {
        if (acc.componentType === 5121) val /= 255;
        else if (acc.componentType === 5123) val /= 65535;
      }
      out[i * numComp + c] = val;
    }
  }
  return out;
}

function readIndices(gltf, buffers, accIdx) {
  const acc = gltf.accessors[accIdx];
  const bv = gltf.bufferViews[acc.bufferView];
  const buf = buffers[bv.buffer];
  const byteOff = (bv.byteOffset || 0) + (acc.byteOffset || 0);
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const out = new Int32Array(acc.count);
  if (acc.componentType === 5125) {
    for (let i = 0; i < acc.count; i++) out[i] = dv.getUint32(byteOff + i * 4, true);
  } else if (acc.componentType === 5123) {
    for (let i = 0; i < acc.count; i++) out[i] = dv.getUint16(byteOff + i * 2, true);
  } else {
    for (let i = 0; i < acc.count; i++) out[i] = dv.getUint8(byteOff + i);
  }
  return out;
}

function extractCornellCameras(gltf) {
  const cameras = {};
  for (const node of gltf.nodes || []) {
    if (node.camera === undefined || !node.name?.startsWith('camera_')) continue;
    const m = node.matrix;
    if (!m) continue;
    const x = -m[8], y = -m[9], z = -m[10];
    const yfov = gltf.cameras[node.camera].perspective.yfov;
    const distance = node.name === 'camera_front' ? 4.0 : 1.0;
    cameras[node.name.slice(7)] = {
      target: [m[12] - distance * m[8], m[13] - distance * m[9], m[14] - distance * m[10]],
      distance,
      yaw: (Math.atan2(x, z) * 180) / Math.PI,
      pitch: (Math.asin(Math.max(-1, Math.min(1, y))) * 180) / Math.PI,
      fov: (yfov * 180) / Math.PI,
    };
  }
  return cameras;
}

export async function parseGltfScene(gltf, binChunk, name, environment = null, onProgress = null) {
  if (onProgress) onProgress(`Loading ${name}`, 'Decoding embedded glTF buffers...', 0.35);
  const buffers = [];
  for (let idx = 0; idx < (gltf.buffers || []).length; idx++) {
    const b = gltf.buffers[idx];
    if (!b.uri && idx === 0 && binChunk) buffers.push(binChunk);
    else if (b.uri && b.uri.startsWith('data:')) buffers.push(await decodeDataUriFast(b.uri));
    else throw new Error(`External glTF buffer URI "${b.uri}" is not supported.`);
  }

  const decodedImages = [];
  const imgs = gltf.images || [];
  for (let i = 0; i < imgs.length; i++) {
    const img = imgs[i];
    if (onProgress) onProgress(`Loading ${name}`, `Decoding texture ${i + 1} / ${imgs.length}...`, 0.45 + 0.35 * (i / Math.max(imgs.length, 1)));
    let blob = null;
    if (img.bufferView !== undefined) {
      const bv = gltf.bufferViews[img.bufferView];
      const bytes = buffers[bv.buffer].subarray(bv.byteOffset || 0, (bv.byteOffset || 0) + bv.byteLength);
      blob = new Blob([bytes], { type: img.mimeType || 'image/png' });
    } else if (img.uri && img.uri.startsWith('data:')) {
      const bytes = await decodeDataUriFast(img.uri);
      blob = new Blob([bytes], { type: img.mimeType || 'image/png' });
    }
    decodedImages.push(blob ? await decodeGltfImageBlob(blob, 1024) : null);
  }

  const textures = [];
  const gltfTexToIdx = (texInfo) => {
    if (!texInfo || texInfo.index === undefined) return -1;
    const t = gltf.textures?.[texInfo.index];
    if (!t || t.source === undefined) return -1;
    const img = decodedImages[t.source];
    if (!img) return -1;
    if (img._ptIdx !== undefined) return img._ptIdx;
    img._ptIdx = textures.length;
    textures.push(img);
    return img._ptIdx;
  };

  if (onProgress) onProgress(`Loading ${name}`, 'Building meshes & PBR materials...', 0.85);
  const shapes = [];
  const meshPrimShapes = [];
  for (const mesh of gltf.meshes || []) {
    const primList = [];
    for (const prim of mesh.primitives || []) {
      if (prim.mode !== undefined && prim.mode !== 4) continue;
      const attrs = prim.attributes;
      const pos = readAccessor(gltf, buffers, attrs.POSITION);
      const nVerts = pos.length / 3;
      const norm = attrs.NORMAL !== undefined ? readAccessor(gltf, buffers, attrs.NORMAL) : null;
      const uv = attrs.TEXCOORD_0 !== undefined ? readAccessor(gltf, buffers, attrs.TEXCOORD_0) : null;
      const tang = attrs.TANGENT !== undefined ? readAccessor(gltf, buffers, attrs.TANGENT) : null;
      const indices = prim.indices !== undefined
        ? readIndices(gltf, buffers, prim.indices)
        : Int32Array.from({ length: nVerts }, (_, i) => i);

      const vertices = new Float32Array(nVerts * 9);
      for (let i = 0; i < nVerts; i++) {
        vertices[i * 9 + 0] = pos[i * 3 + 0];
        vertices[i * 9 + 1] = pos[i * 3 + 1];
        vertices[i * 9 + 2] = pos[i * 3 + 2];
        vertices[i * 9 + 3] = 1.0;
        if (norm) {
          vertices[i * 9 + 4] = norm[i * 3 + 0];
          vertices[i * 9 + 5] = norm[i * 3 + 1];
          vertices[i * 9 + 6] = norm[i * 3 + 2];
        }
        if (uv) {
          vertices[i * 9 + 7] = uv[i * 2 + 0];
          vertices[i * 9 + 8] = uv[i * 2 + 1];
        }
      }

      const mat = prim.material !== undefined ? (gltf.materials?.[prim.material] || {}) : {};
      const ext = mat.extensions || {};
      const pbr = mat.pbrMetallicRoughness || {};
      const baseFac = pbr.baseColorFactor || [1, 1, 1, 1];
      const color = [linearToSrgb(baseFac[0]), linearToSrgb(baseFac[1]), linearToSrgb(baseFac[2]), baseFac[3] ?? 1];
      const roughness = pbr.roughnessFactor !== undefined ? pbr.roughnessFactor : 1.0;
      const metallic = pbr.metallicFactor !== undefined ? pbr.metallicFactor : 0.0;
      const fuzz = 2 * roughness * roughness;

      const baseTex = gltfTexToIdx(pbr.baseColorTexture);
      const normTex = gltfTexToIdx(mat.normalTexture);
      const roughTex = gltfTexToIdx(pbr.metallicRoughnessTexture);
      const aniso = ext.KHR_materials_anisotropy || {};
      const irid = ext.KHR_materials_iridescence || null;
      const vol = ext.KHR_materials_volume || null;

      let absorption = [0, 0, 0];
      if (vol && vol.attenuationDistance > 0 && vol.attenuationColor) {
        absorption = vol.attenuationColor.map((c) => -Math.log(Math.max(c, 1e-4)) / vol.attenuationDistance);
      }

      let ptMat = MAT_LAMBERTIAN;
      let param = 0;
      let emission = [0, 0, 0];
      let singleSidedEmission = 0;
      let coat = 0, coatFuzz = 0, coatGrazing = 0;

      if (mat.emissiveFactor) {
        ptMat = MAT_EMISSIVE;
        singleSidedEmission = mat.doubleSided ? 0 : 1;
        const strength = ext.KHR_materials_emissive_strength?.emissiveStrength ?? 1.0;
        emission = mat.emissiveFactor.map((c) => c * strength);
      } else if (ext.KHR_materials_transmission) {
        ptMat = MAT_DIELECTRIC;
        param = ext.KHR_materials_ior?.ior ?? 1.5;
      } else if (metallic >= 0.5) {
        ptMat = MAT_METAL;
        param = fuzz;
      } else {
        ptMat = MAT_LAMBERTIAN;
        if (roughness < 0.5 || (mat.name && mat.name.startsWith('Glazed_Ceramic'))) {
          coat = 0.04;
          coatFuzz = fuzz;
          coatGrazing = 1.0;
        }
      }

      const shapeId = shapes.length;
      shapes.push({
        kind: 'mesh',
        vertices,
        indices,
        tangents: (mat.normalTexture || aniso.anisotropyStrength) && tang ? new Float32Array(tang) : null,
        texture: baseTex,
        normalTexture: normTex,
        normalScale: mat.normalTexture?.scale ?? 1.0,
        roughnessTexture: roughTex,
        roughness,
        material: ptMat,
        param,
        emission,
        alphaTest: mat.alphaMode === 'MASK' ? 1 : 0,
        coat,
        coatFuzz,
        coatGrazing,
        anisotropy: aniso.anisotropyStrength ?? 0,
        tangentRotation: aniso.anisotropyRotation ?? 0,
        film: irid ? filmReflectance(baseFac, irid) : null,
        absorption,
        singleSidedEmission,
      });
      primList.push({ shapeId, color });
    }
    meshPrimShapes.push(primList);
  }

  const instances = [];
  let minX = 1e30, minY = 1e30, minZ = 1e30, maxX = -1e30, maxY = -1e30, maxZ = -1e30;
  let hasEmissive = false;

  const visit = (nodeIdx, parentM) => {
    const node = gltf.nodes[nodeIdx];
    const localM = node.matrix
      ? new Float64Array(node.matrix)
      : mat4FromTRS(node.translation || [0, 0, 0], node.rotation || [0, 0, 0, 1], node.scale || [1, 1, 1]);
    const worldM = mat4Mul(parentM, localM);
    if (node.mesh !== undefined) {
      const trs = decomposeMat4(worldM);
      for (const p of meshPrimShapes[node.mesh] || []) {
        instances.push({ shape: p.shapeId, pos: trs.pos, orn: trs.orn, scale: trs.scale, color: p.color });
        const sh = shapes[p.shapeId];
        if (sh.material === MAT_EMISSIVE) hasEmissive = true;
        for (let v = 0; v < sh.vertices.length; v += 9) {
          const lx = sh.vertices[v], ly = sh.vertices[v + 1], lz = sh.vertices[v + 2];
          const wx = worldM[0] * lx + worldM[4] * ly + worldM[8] * lz + worldM[12];
          const wy = worldM[1] * lx + worldM[5] * ly + worldM[9] * lz + worldM[13];
          const wz = worldM[2] * lx + worldM[6] * ly + worldM[10] * lz + worldM[14];
          if (wx < minX) minX = wx; if (wx > maxX) maxX = wx;
          if (wy < minY) minY = wy; if (wy > maxY) maxY = wy;
          if (wz < minZ) minZ = wz; if (wz > maxZ) maxZ = wz;
        }
      }
    }
    for (const ch of node.children || []) visit(ch, worldM);
  };

  const sceneObj = gltf.scenes?.[gltf.scene || 0];
  for (const root of sceneObj?.nodes || []) visit(root, mat4Identity());

  const cornellCams = extractCornellCameras(gltf);
  const isCornell2026 = Boolean(cornellCams.front);
  const cx = 0.5 * (minX + maxX), cy = 0.5 * (minY + maxY), cz = 0.5 * (minZ + maxZ);
  const diag = Math.hypot(maxX - minX, maxY - minY, maxZ - minZ) || 4;

  const scene = {
    name,
    label: isCornell2026 ? 'Cornell Box 2026' : name,
    textures,
    shapes,
    instances,
    environment,
    cornellCameras: isCornell2026 ? cornellCams : null,
    orbitCamera: isCornell2026
      ? cornellCams.front
      : { target: [cx, cy, cz], distance: 1.35 * diag, yaw: 180, pitch: -8, fov: 45 },
    lights: {
      up: [0, 1, 0],
      skyZenith: environment || hasEmissive ? [0, 0, 0] : [0.18, 0.36, 0.72],
      skyHorizon: environment || hasEmissive ? [0, 0, 0] : [0.72, 0.80, 0.90],
      skyGround: environment || hasEmissive ? [0, 0, 0] : [0.14, 0.13, 0.12],
      sunOn: !environment && !hasEmissive,
      sunDir: [0.5, 0.78, 0.42],
      sunRadiance: [4.8, 4.4, 3.8],
      sunDisk: [20, 18, 15],
      sunCos: Math.cos((1.2 * Math.PI) / 180),
      lampOn: false,
    },
    settings: isCornell2026
      ? {
          tonemap: 0,
          exposure: 0.48,
          contrast: 1.18,
          saturation: 0.85,
          specBounces: 14,
          atrousPasses: 2,
          clampIndirect: 20.0,
          taaBlend: 0.14,
        }
      : {
          tonemap: 1,
          exposure: 1.0,
          contrast: 1.0,
          saturation: 1.0,
          specBounces: 6,
          atrousPasses: 4,
          clampIndirect: 10.0,
          taaBlend: 0.12,
        },
  };
  // The prototype exports the same camera and sampled softbox for both renderers.
  const holiday = gltf.extras?.holiday;
  if (holiday) {
    const [corner, u, v, radiance] = holiday.lamp;
    scene.label = 'Happy Holidays to Ray Tracers';
    scene.orbitCamera = holiday.camera;
    scene.lights = {
      ...scene.lights,
      skyZenith: [0, 0, 0], skyHorizon: [0, 0, 0], skyGround: [0, 0, 0], sunOn: false,
      lampOn: true, lampSeen: true, lampQ: corner, lampU: u, lampV: v, lampEmit: radiance,
    };
    Object.assign(scene.settings, {
      exposure: holiday.exposure, specBounces: 14, atrousPasses: 3, clampIndirect: 20,
    });
  }
  return scene;
}

// -- Unified client-side loaders for all MODELS & dropped files --------------

export async function loadModel(model, onProgress = null) {
  if (model.type === 'gltf') {
    const buffer = await fetchCachedAsset(model.urls[0], `Downloading ${model.label}`, onProgress);
    const gltf = JSON.parse(new TextDecoder().decode(buffer));
    return parseGltfScene(gltf, null, model.id, null, onProgress);
  }
  if (model.type === 'hotel') {
    if (onProgress) onProgress('Building Hotel Lobby', 'Generating procedural marble & lobby geometry...', 0.3);
    return buildAtriumScene(true);
  }
  if (model.type === 'atrium') {
    if (onProgress) onProgress('Building Marble Atrium', 'Generating procedural marble & atrium geometry...', 0.3);
    return buildAtriumScene(false);
  }
  if (model.type === 'chess') {
    if (onProgress) onProgress('Building Chess Set', 'Generating Staunton wood chess set...', 0.3);
    return buildChessScene();
  }
  if (model.type === 'cornell2026') {
    const [gltfUrl, exrUrl] = model.urls;
    const exrBuf = await fetchCachedAsset(exrUrl, 'Downloading Cornell 2026 HDR studio (.exr)', onProgress);
    if (onProgress) onProgress('Decoding HDR Environment', 'Decompressing Cornell_Striped_Studio_4K.exr...', 0.2);
    const environment = await decodeExr(exrBuf, 2048);
    const gltfBuf = await fetchCachedAsset(gltfUrl, 'Downloading Cornell Box 2026 (.gltf)', onProgress);
    if (onProgress) onProgress('Parsing Cornell Box 2026', 'Parsing glTF JSON...', 0.3);
    const gltf = JSON.parse(new TextDecoder('utf-8').decode(gltfBuf));
    return parseGltfScene(gltf, null, 'cornell2026', environment, onProgress);
  }
  if (model.type === 'zip_obj') {
    const zipUrl = model.urls[0];
    const zipBuf = await fetchCachedAsset(zipUrl, `Downloading ${model.label}`, onProgress);
    const files = await extractZip(zipBuf, '', onProgress);
    return parseObjScene(files, model, onProgress);
  }
  throw new Error(`Unknown model type: ${model.type}`);
}

export async function loadDroppedFile(file, onProgress = null) {
  const lower = file.name.toLowerCase();
  const buf = await file.arrayBuffer();

  if (lower.endsWith('.zip')) {
    // If the dropped zip matches one of MODELS, cache it in IndexedDB under its original URL!
    const matched = MODELS.find((m) => m.urls.some((u) => u.toLowerCase().endsWith('/' + lower)));
    if (matched) {
      await putCachedAsset(matched.urls[0], buf);
      const files = await extractZip(buf, '', onProgress);
      return { scene: await parseObjScene(files, matched, onProgress), modelId: matched.id };
    }
    const files = await extractZip(buf, '', onProgress);
    const firstObj = Array.from(files.keys()).find((k) => k.endsWith('.obj'));
    if (!firstObj) throw new Error(`No .obj file found inside ${file.name}`);
    const genericSpec = {
      id: file.name, label: file.name, obj: firstObj,
      camera: { target: [0, 0.5, 0], distance: 4, yaw: 180, pitch: -10, fov: 45 },
      sky: [[0.5, 0.7, 1.0], [0.9, 0.95, 1.0], [0.3, 0.3, 0.3]],
      sun: { direction: [0.4, 0.8, 0.4], radiance: [3.2, 3.0, 2.7], angle: 1.0 },
      tonemap: 1, exposure: 1.0,
    };
    return { scene: await parseObjScene(files, genericSpec, onProgress), modelId: null };
  }

  // .glb or .gltf
  const u8 = new Uint8Array(buf);
  let gltf = null;
  let binChunk = null;
  const magic = new DataView(buf).getUint32(0, true);
  if (magic === 0x46546c67) {
    const dv = new DataView(buf);
    let offset = 12;
    while (offset < buf.byteLength) {
      const chunkLen = dv.getUint32(offset, true);
      const chunkType = dv.getUint32(offset + 4, true);
      const data = u8.subarray(offset + 8, offset + 8 + chunkLen);
      if (chunkType === 0x4e4f534a) gltf = JSON.parse(new TextDecoder().decode(data));
      else if (chunkType === 0x004e4942) binChunk = data;
      offset += 8 + chunkLen;
    }
  } else {
    gltf = JSON.parse(new TextDecoder().decode(u8));
  }
  if (!gltf) throw new Error('Invalid glTF/GLB file.');
  return { scene: await parseGltfScene(gltf, binChunk, file.name, null, onProgress), modelId: null };
}

export async function getCachedModelIds() {
  const urls = await listCachedUrls();
  const cached = new Set();
  for (const m of MODELS) {
    if (m.urls.length === 0 || m.urls.every((u) => urls.has(u))) cached.add(m.id);
  }
  return cached;
}
