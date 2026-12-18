// 100% client-side pure-JavaScript asset loaders (zero Python backend required):
//   - ZIP extractor using native browser DecompressionStream('deflate-raw')
//     (with local-header fallback matching pathtracer_demo.py's read_local_entry)
//   - Wavefront OBJ + MTL + PNG/JPG texture parser
//   - OpenEXR scanline HDR image decoder (NO_COMPRESSION, ZIPS, ZIP via DecompressionStream('deflate'))

const MAT_LAMBERTIAN = 0;
const MAT_METAL = 1;
const MAT_DIELECTRIC = 2;
const MAT_EMISSIVE = 3;

function srgbComp(c) {
  const x = Math.max(0, Math.min(1, c));
  return x <= 0.0031308 ? 12.92 * x : 1.055 * Math.pow(x, 1 / 2.4) - 0.055;
}

// ============================================================================
// 1. Pure-JS ZIP Extractor (native DecompressionStream('deflate-raw'))
// ============================================================================

async function inflateRaw(compressedBytes) {
  const ds = new DecompressionStream('deflate-raw');
  const writer = ds.writable.getWriter();
  const writeP = writer.write(compressedBytes).then(() => writer.close());
  const chunks = [];
  let total = 0;
  const reader = ds.readable.getReader();
  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    total += value.byteLength;
  }
  await writeP;
  const out = new Uint8Array(total);
  let off = 0;
  for (const c of chunks) {
    out.set(c, off);
    off += c.byteLength;
  }
  return out;
}

/**
 * Extracts a ZIP archive into Map<lowercaseNormalizedPath, Uint8Array>.
 * Reads each entry from its local file header (handles casual-effects.com zips
 * whose central directory occasionally lags behind edited local entries).
 */
export async function extractZip(arrayBuffer, prefix = '', onProgress = null) {
  const bytes = new Uint8Array(arrayBuffer);
  const dv = new DataView(arrayBuffer);
  const dec = new TextDecoder('utf-8');

  // Find End of Central Directory (signature 0x06054b50)
  let eocd = -1;
  const minPos = Math.max(0, bytes.length - 65557);
  for (let i = bytes.length - 22; i >= minPos; i--) {
    if (dv.getUint32(i, true) === 0x06054b50) {
      eocd = i;
      break;
    }
  }
  if (eocd < 0) throw new Error('Invalid ZIP file (no EOCD signature).');

  const totalEntries = dv.getUint16(eocd + 10, true);
  let cdOff = dv.getUint32(eocd + 16, true);
  const entries = [];

  for (let i = 0; i < totalEntries; i++) {
    if (dv.getUint32(cdOff, true) !== 0x02014b50) break;
    const method = dv.getUint16(cdOff + 10, true);
    const compSize = dv.getUint32(cdOff + 20, true);
    const nameLen = dv.getUint16(cdOff + 28, true);
    const extraLen = dv.getUint16(cdOff + 30, true);
    const commentLen = dv.getUint16(cdOff + 32, true);
    const localOff = dv.getUint32(cdOff + 42, true);
    const name = dec.decode(bytes.subarray(cdOff + 46, cdOff + 46 + nameLen));
    cdOff += 46 + nameLen + extraLen + commentLen;
    if (!name.endsWith('/')) {
      entries.push({ name, method, compSize, localOff });
    }
  }

  const files = new Map();
  const normPrefix = prefix ? `${prefix.replace(/\\/g, '/').replace(/\/+$/, '')}/` : '';
  let lastUi = 0;

  for (let idx = 0; idx < entries.length; idx++) {
    const e = entries[idx];
    const lo = e.localOff;
    if (dv.getUint32(lo, true) !== 0x04034b50) continue;
    const lMethod = dv.getUint16(lo + 8, true);
    const lCompSize = dv.getUint32(lo + 18, true) || e.compSize;
    const lNameLen = dv.getUint16(lo + 26, true);
    const lExtraLen = dv.getUint16(lo + 28, true);
    const dataStart = lo + 30 + lNameLen + lExtraLen;
    const rawSlice = bytes.subarray(dataStart, dataStart + lCompSize);

    let fileData;
    if (lMethod === 0) {
      fileData = rawSlice.slice();
    } else if (lMethod === 8) {
      fileData = await inflateRaw(rawSlice);
    } else {
      continue;
    }

    const clean = (normPrefix + e.name.replace(/\\/g, '/')).replace(/^\/+/, '');
    files.set(clean.toLowerCase(), fileData);

    const now = performance.now();
    if (onProgress && (idx === entries.length - 1 || now - lastUi > 80)) {
      lastUi = now;
      const frac = (idx + 1) / Math.max(entries.length, 1);
      onProgress('Extracting archive', `${idx + 1} / ${entries.length} files (${Math.round(frac * 100)}%)`, frac);
    }
  }
  return files;
}

// ============================================================================
// 2. Pure-JS OpenEXR Decoder (NO_COMPRESSION, ZIPS, ZIP; HALF & FLOAT channels)
// ============================================================================

async function inflateZlib(compressedBytes) {
  const ds = new DecompressionStream('deflate');
  const writer = ds.writable.getWriter();
  const writeP = writer.write(compressedBytes).then(() => writer.close());
  const chunks = [];
  let total = 0;
  const reader = ds.readable.getReader();
  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    total += value.byteLength;
  }
  await writeP;
  const out = new Uint8Array(total);
  let off = 0;
  for (const c of chunks) {
    out.set(c, off);
    off += c.byteLength;
  }
  return out;
}

// Fast IEEE-754 float16 -> float32 table (65536 entries, built once)
let HALF_TO_FLOAT = null;
function getHalfTable() {
  if (HALF_TO_FLOAT) return HALF_TO_FLOAT;
  const tbl = new Float32Array(65536);
  const f32 = new Float32Array(1);
  const u32 = new Uint32Array(f32.buffer);
  for (let h = 0; h < 65536; h++) {
    const s = (h & 0x8000) << 16;
    let e = (h >> 10) & 0x1f;
    let m = h & 0x03ff;
    if (e === 0) {
      if (m === 0) {
        u32[0] = s;
      } else {
        let exp = -14;
        while ((m & 0x0400) === 0) { m <<= 1; exp--; }
        m &= 0x03ff;
        u32[0] = s | ((exp + 127) << 23) | (m << 13);
      }
    } else if (e === 31) {
      u32[0] = s | 0x7f800000 | (m << 13);
    } else {
      u32[0] = s | ((e - 15 + 127) << 23) | (m << 13);
    }
    tbl[h] = f32[0];
  }
  HALF_TO_FLOAT = tbl;
  return tbl;
}

function exrReconstructAndDeinterleave(src) {
  const n = src.length;
  // 1. Predictor reconstruction
  for (let i = 1; i < n; i++) {
    src[i] = (src[i - 1] + src[i] - 128) & 0xff;
  }
  // 2. Deinterleave even/odd bytes
  const out = new Uint8Array(n);
  const half = (n + 1) >> 1;
  let t1 = 0, t2 = half;
  for (let i = 0; i < n; i += 2) {
    out[i] = src[t1++];
    if (i + 1 < n) out[i + 1] = src[t2++];
  }
  return out;
}

/**
 * Decodes a scanline OpenEXR file (NO_COMPRESSION, ZIPS, ZIP) directly in browser JS.
 * Downsamples >2048px wide HDR maps by 2x box filter for fast WebGPU upload & Safari limits.
 */
export async function decodeExr(arrayBuffer, maxWidth = 2048) {
  const bytes = new Uint8Array(arrayBuffer);
  const dv = new DataView(arrayBuffer);
  const dec = new TextDecoder('ascii');

  if (dv.getUint32(0, true) !== 20000630) {
    throw new Error('Not a valid OpenEXR file.');
  }
  let pos = 8; // skip magic (4) + version/flags (4)

  const readCString = () => {
    const start = pos;
    while (pos < bytes.length && bytes[pos] !== 0) pos++;
    const s = dec.decode(bytes.subarray(start, pos));
    pos++;
    return s;
  };

  let compression = 0;
  let dataWindow = [0, 0, 0, 0];
  const channels = [];

  while (pos < bytes.length) {
    const name = readCString();
    if (!name) break;
    const type = readCString();
    const size = dv.getInt32(pos, true);
    pos += 4;
    const valEnd = pos + size;

    if (name === 'compression') {
      compression = bytes[pos];
    } else if (name === 'dataWindow') {
      dataWindow = [
        dv.getInt32(pos + 0, true), dv.getInt32(pos + 4, true),
        dv.getInt32(pos + 8, true), dv.getInt32(pos + 12, true),
      ];
    } else if (name === 'channels') {
      let cp = pos;
      while (cp < valEnd && bytes[cp] !== 0) {
        const cStart = cp;
        while (bytes[cp] !== 0) cp++;
        const cname = dec.decode(bytes.subarray(cStart, cp));
        cp++;
        const pixelType = dv.getInt32(cp, true); // 0=UINT, 1=HALF, 2=FLOAT
        cp += 16; // pixelType(4), pLinear(1), reserved(3), xSampling(4), ySampling(4)
        channels.push({ name: cname, pixelType, bytesPerSample: pixelType === 1 ? 2 : 4 });
      }
    }
    pos = valEnd;
  }

  const width = dataWindow[2] - dataWindow[0] + 1;
  const height = dataWindow[3] - dataWindow[1] + 1;
  if (compression !== 0 && compression !== 2 && compression !== 3) {
    throw new Error(`Unsupported OpenEXR compression mode ${compression} (supported: 0=NONE, 2=ZIPS, 3=ZIP).`);
  }

  const linesPerBlock = compression === 3 ? 16 : 1;
  const numBlocks = Math.ceil(height / linesPerBlock);
  const offsets = [];
  for (let b = 0; b < numBlocks; b++) {
    // 64-bit little-endian offset (files < 4 GB fit cleanly in low + high*2^32)
    const lo = dv.getUint32(pos, true);
    const hi = dv.getUint32(pos + 4, true);
    offsets.push(lo + hi * 4294967296);
    pos += 8;
  }

  // Channels in EXR scanlines are sorted alphabetically (typically B, G, R)
  const chanMap = channels.map((ch) => {
    const n = ch.name.toUpperCase();
    return n === 'R' ? 0 : (n === 'G' ? 1 : (n === 'B' ? 2 : -1));
  });

  const rgb = new Float32Array(width * height * 3);
  const halfTbl = getHalfTable();

  for (let b = 0; b < numBlocks; b++) {
    const off = offsets[b];
    const y0 = dv.getInt32(off, true) - dataWindow[1];
    const dataSize = dv.getInt32(off + 4, true);
    const lines = Math.min(linesPerBlock, height - y0);
    const rawSlice = bytes.subarray(off + 8, off + 8 + dataSize);

    let uncomp;
    if (compression === 0) {
      uncomp = rawSlice;
    } else {
      const inflated = await inflateZlib(rawSlice);
      uncomp = exrReconstructAndDeinterleave(inflated);
    }

    const udv = new DataView(uncomp.buffer, uncomp.byteOffset, uncomp.byteLength);
    let uoff = 0;
    for (let ly = 0; ly < lines; ly++) {
      const rowBase = (y0 + ly) * width * 3;
      for (let ci = 0; ci < channels.length; ci++) {
        const ch = channels[ci];
        const target = chanMap[ci];
        if (target >= 0) {
          if (ch.pixelType === 1) {
            for (let x = 0; x < width; x++) {
              rgb[rowBase + x * 3 + target] = halfTbl[udv.getUint16(uoff + x * 2, true)];
            }
          } else if (ch.pixelType === 2) {
            for (let x = 0; x < width; x++) {
              rgb[rowBase + x * 3 + target] = udv.getFloat32(uoff + x * 4, true);
            }
          }
        }
        uoff += width * ch.bytesPerSample;
      }
    }
  }

  // Box-downsample if wider than maxWidth
  let w = width, h = height, cur = rgb;
  while (w > maxWidth) {
    const w2 = w >> 1, h2 = h >> 1;
    const next = new Float32Array(w2 * h2 * 3);
    for (let y = 0; y < h2; y++) {
      const r0 = (2 * y) * w * 3;
      const r1 = (2 * y + 1) * w * 3;
      const dstR = y * w2 * 3;
      for (let x = 0; x < w2; x++) {
        const c0 = 2 * x * 3, c1 = (2 * x + 1) * 3;
        for (let k = 0; k < 3; k++) {
          next[dstR + x * 3 + k] = 0.25 * (
            cur[r0 + c0 + k] + cur[r0 + c1 + k] + cur[r1 + c0 + k] + cur[r1 + c1 + k]
          );
        }
      }
    }
    w = w2; h = h2; cur = next;
  }

  return { width: w, height: h, rgb: cur, filter: 1 };
}

// ============================================================================
// 3. Pure-JS Wavefront OBJ + MTL + Image Loader
// ============================================================================

function resolvePath(baseDir, rel) {
  const clean = rel.replace(/\\/g, '/').trim();
  const combined = (baseDir ? `${baseDir}/${clean}` : clean).split('/');
  const stack = [];
  for (const seg of combined) {
    if (!seg || seg === '.') continue;
    if (seg === '..') stack.pop();
    else stack.push(seg);
  }
  return stack.join('/').toLowerCase();
}

function findFileInMap(files, baseDir, rel) {
  const exact = resolvePath(baseDir, rel);
  if (files.has(exact)) return { key: exact, bytes: files.get(exact) };
  const suffix = '/' + rel.replace(/\\/g, '/').replace(/^(\.\.\/)+/, '').toLowerCase();
  for (const [k, v] of files.entries()) {
    if (k === suffix.slice(1) || k.endsWith(suffix)) return { key: k, bytes: v };
  }
  const baseName = rel.replace(/\\/g, '/').split('/').pop().toLowerCase();
  for (const [k, v] of files.entries()) {
    if (k.split('/').pop() === baseName) return { key: k, bytes: v };
  }
  return null;
}

function parseMtlText(text, baseDir) {
  const mats = new Map();
  let cur = null;
  const lines = text.split(/\r?\n/);
  for (const raw of lines) {
    const line = raw.trim();
    if (!line || line[0] === '#') continue;
    const parts = line.split(/\s+/);
    const key = parts[0];
    if (key === 'newmtl' && parts.length >= 2) {
      const name = line.slice(6).trim();
      cur = {
        name, baseDir,
        kd: [0.8, 0.8, 0.8], ks: [0, 0, 0], ke: [0, 0, 0],
        ns: 10, ni: 1.0, d: 1.0, illum: 2,
        mapKd: null, mapD: null,
      };
      mats.set(name, cur);
    } else if (!cur) {
      continue;
    } else if (key === 'Kd' && parts.length >= 4) {
      cur.kd = [parseFloat(parts[1]), parseFloat(parts[2]), parseFloat(parts[3])];
    } else if (key === 'Ks' && parts.length >= 4) {
      cur.ks = [parseFloat(parts[1]), parseFloat(parts[2]), parseFloat(parts[3])];
    } else if (key === 'Ke' && parts.length >= 4) {
      cur.ke = [parseFloat(parts[1]), parseFloat(parts[2]), parseFloat(parts[3])];
    } else if (key === 'Ns' && parts.length >= 2) {
      cur.ns = parseFloat(parts[1]);
    } else if (key === 'Ni' && parts.length >= 2) {
      cur.ni = parseFloat(parts[1]);
    } else if (key === 'd' && parts.length >= 2) {
      cur.d = parseFloat(parts[1]);
    } else if (key === 'Tr' && parts.length >= 2) {
      cur.d = 1.0 - parseFloat(parts[1]);
    } else if (key === 'illum' && parts.length >= 2) {
      cur.illum = parseInt(parts[1], 10);
    } else if (key === 'map_Kd' && parts.length >= 2) {
      cur.mapKd = parts[parts.length - 1];
    } else if (key === 'map_d' && parts.length >= 2) {
      cur.mapD = parts[parts.length - 1];
    }
  }
  return mats;
}

async function decodeImageBytes(bytes, alphaBytes = null, flipY = true, maxDim = 1024) {
  const bmp = await createImageBitmap(new Blob([bytes]), { colorSpaceConversion: 'none' });
  let w = bmp.width, h = bmp.height;
  if (Math.max(w, h) > maxDim) {
    const scale = maxDim / Math.max(w, h);
    w = Math.max(1, Math.round(w * scale));
    h = Math.max(1, Math.round(h * scale));
  }
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const ctx = c.getContext('2d', { willReadFrequently: true });
  if (flipY) {
    ctx.translate(0, h);
    ctx.scale(1, -1);
  }
  ctx.drawImage(bmp, 0, 0, w, h);
  bmp.close();
  const img = ctx.getImageData(0, 0, w, h);
  const rgba = new Uint8Array(img.data.buffer);

  if (alphaBytes) {
    const abmp = await createImageBitmap(new Blob([alphaBytes]), { colorSpaceConversion: 'none' });
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    if (flipY) {
      ctx.translate(0, h);
      ctx.scale(1, -1);
    }
    ctx.clearRect(0, 0, w, h);
    ctx.drawImage(abmp, 0, 0, w, h);
    abmp.close();
    const aImg = ctx.getImageData(0, 0, w, h).data;
    for (let i = 0; i < w * h; i++) rgba[i * 4 + 3] = aImg[i * 4];
  }
  return { width: w, height: h, rgba, filter: 1 };
}

/**
 * Parses an OBJ + MTL + textures directly from an extracted ZIP file map in pure JS,
 * applying the exact pathtracer_demo.py MODELS overrides.
 */
export async function parseObjScene(files, modelSpec, onProgress = null) {
  const foundObj = findFileInMap(files, '', modelSpec.obj);
  if (!foundObj) throw new Error(`OBJ file "${modelSpec.obj}" not found in archive.`);
  const objDir = foundObj.key.includes('/') ? foundObj.key.slice(0, foundObj.key.lastIndexOf('/')) : '';

  if (onProgress) onProgress(`Parsing ${modelSpec.label}`, `Reading ${modelSpec.obj}...`, 0.2);
  const objText = new TextDecoder('utf-8').decode(foundObj.bytes);

  const positions = [];
  const normals = [];
  const uvs = [];
  const mtls = new Map();
  const groups = new Map(); // matName -> { verts: [], indices: [], dedup: Map }
  let curMat = '';

  const getGroup = (mname) => {
    let g = groups.get(mname);
    if (!g) {
      g = { verts: [], indices: [], dedup: new Map() };
      groups.set(mname, g);
    }
    return g;
  };

  const lines = objText.split(/\r?\n/);
  for (let li = 0; li < lines.length; li++) {
    const line = lines[li].trim();
    if (!line || line[0] === '#') continue;
    if (line.startsWith('v ')) {
      const p = line.split(/\s+/);
      positions.push(parseFloat(p[1]), parseFloat(p[2]), parseFloat(p[3]));
    } else if (line.startsWith('vn ')) {
      const p = line.split(/\s+/);
      normals.push(parseFloat(p[1]), parseFloat(p[2]), parseFloat(p[3]));
    } else if (line.startsWith('vt ')) {
      const p = line.split(/\s+/);
      uvs.push(parseFloat(p[1]), parseFloat(p[2]));
    } else if (line.startsWith('mtllib ')) {
      const mtlName = line.slice(7).trim();
      const foundMtl = findFileInMap(files, objDir, mtlName);
      if (foundMtl) {
        const mtlDir = foundMtl.key.includes('/') ? foundMtl.key.slice(0, foundMtl.key.lastIndexOf('/')) : '';
        const mtlText = new TextDecoder('utf-8').decode(foundMtl.bytes);
        for (const [k, v] of parseMtlText(mtlText, mtlDir)) mtls.set(k, v);
      }
    } else if (line.startsWith('usemtl ')) {
      curMat = line.slice(7).trim();
    } else if (line.startsWith('f ')) {
      const toks = line.split(/\s+/);
      if (toks.length < 4) continue;
      const g = getGroup(curMat);
      const nPos = positions.length / 3;
      const nUv = uvs.length / 2;
      const nNorm = normals.length / 3;
      const faceIds = [];

      for (let t = 1; t < toks.length; t++) {
        const tok = toks[t];
        let vid = g.dedup.get(tok);
        if (vid === undefined) {
          const sp = tok.split('/');
          let vi = parseInt(sp[0], 10);
          vi = vi > 0 ? vi - 1 : nPos + vi;
          let ti = sp[1] ? parseInt(sp[1], 10) : 0;
          let ni = sp[2] ? parseInt(sp[2], 10) : 0;
          const px = positions[vi * 3], py = positions[vi * 3 + 1], pz = positions[vi * 3 + 2];
          let tu = 0, tv = 0;
          if (ti !== 0) {
            ti = ti > 0 ? ti - 1 : nUv + ti;
            tu = uvs[ti * 2] || 0; tv = uvs[ti * 2 + 1] || 0;
          }
          let nx = 0, ny = 0, nz = 0;
          if (ni !== 0) {
            ni = ni > 0 ? ni - 1 : nNorm + ni;
            nx = normals[ni * 3] || 0; ny = normals[ni * 3 + 1] || 0; nz = normals[ni * 3 + 2] || 0;
          }
          vid = g.verts.length / 9;
          g.verts.push(px, py, pz, 1, nx, ny, nz, tu, tv);
          g.dedup.set(tok, vid);
        }
        faceIds.push(vid);
      }
      const v0 = faceIds[0];
      for (let k = 1; k < faceIds.length - 1; k++) {
        g.indices.push(v0, faceIds[k], faceIds[k + 1]);
      }
    }
  }

  // Decode textures
  const textures = [];
  const texCache = new Map();
  const groupList = Array.from(groups.entries()).filter(([, g]) => g.indices.length > 0);
  const shapes = [];
  const instances = [];
  const lampBoxes = [];
  let lampEmit = null;

  const matOverrides = modelSpec.materials || {};
  const lampFrom = modelSpec.lamp_from || null;
  const lampScale = modelSpec.lamp_scale ?? 1.0;

  for (let gi = 0; gi < groupList.length; gi++) {
    const [mname, g] = groupList[gi];
    if (onProgress && (gi === groupList.length - 1 || gi % 10 === 0)) {
      onProgress(`Preparing ${modelSpec.label}`, `Decoding material ${gi + 1} / ${groupList.length}...`, 0.4 + 0.45 * (gi / Math.max(groupList.length, 1)));
    }
    const m = mtls.get(mname) || {
      baseDir: objDir, kd: [0.8, 0.8, 0.8], ks: [0, 0, 0], ke: [0, 0, 0],
      ns: 10, ni: 1.0, d: 1.0, illum: 2, mapKd: null, mapD: null,
    };

    let texId = -1;
    let alphaTest = 0;
    if (m.mapKd) {
      const fKd = findFileInMap(files, m.baseDir, m.mapKd);
      const fD = m.mapD ? findFileInMap(files, m.baseDir, m.mapD) : null;
      if (fKd) {
        const cacheKey = `${fKd.key}|${fD ? fD.key : ''}`;
        if (texCache.has(cacheKey)) {
          texId = texCache.get(cacheKey);
        } else {
          try {
            const decoded = await decodeImageBytes(fKd.bytes, fD ? fD.bytes : null, true, 1024);
            texId = textures.length;
            textures.push(decoded);
            texCache.set(cacheKey, texId);
          } catch (e) {
            console.warn(`Could not decode texture ${m.mapKd}:`, e);
          }
        }
        if (fD) alphaTest = 1;
      }
    }

    let ptMat = MAT_LAMBERTIAN;
    let param = 0;
    let emission = [0, 0, 0];
    let color = texId < 0 ? m.kd.map(srgbComp) : [1, 1, 1];

    if (m.ke[0] + m.ke[1] + m.ke[2] > 0.01) {
      ptMat = MAT_EMISSIVE;
      emission = [...m.ke];
    } else if (m.d < 0.9 || ((m.illum === 4 || m.illum === 6 || m.illum === 7) && m.ni > 1.01)) {
      ptMat = MAT_DIELECTRIC;
      param = Math.max(1.05, m.ni);
      color = [1, 1, 1];
    } else if (m.illum === 3 || m.illum === 5 || (Math.max(...m.ks) > 0.5 && Math.max(...m.kd) < 0.25)) {
      ptMat = MAT_METAL;
      param = Math.max(0.02, Math.min(0.6, Math.sqrt(2 / (Math.max(m.ns, 1) + 2))));
      color = (Math.max(...m.ks) > 0.1 ? m.ks : m.kd).map(srgbComp);
    }

    if (matOverrides[mname]) {
      const [kindStr, alb, ovP] = matOverrides[mname];
      ptMat = kindStr === 'metal' ? MAT_METAL : (kindStr === 'glass' ? MAT_DIELECTRIC : MAT_LAMBERTIAN);
      param = ovP;
      color = alb.map(srgbComp);
    }

    const vertices = new Float32Array(g.verts);
    const indices = new Int32Array(g.indices);

    if (lampFrom && mname === lampFrom) {
      let lx = 1e30, ly = 1e30, lz = 1e30, hx = -1e30, hy = -1e30, hz = -1e30;
      for (let v = 0; v < vertices.length; v += 9) {
        const x = vertices[v], y = vertices[v + 1], z = vertices[v + 2];
        if (x < lx) lx = x; if (x > hx) hx = x;
        if (y < ly) ly = y; if (y > hy) hy = y;
        if (z < lz) lz = z; if (z > hz) hz = z;
      }
      lampBoxes.push([[lx, ly, lz], [hx, hy, hz]]);
      const baseE = emission[0] + emission[1] + emission[2] > 0 ? emission : [1, 1, 1];
      emission = baseE.map((e) => e * lampScale);
      ptMat = MAT_EMISSIVE;
      lampEmit = emission;
    }

    const sid = shapes.length;
    shapes.push({
      kind: 'mesh',
      vertices,
      indices,
      texture: texId,
      material: ptMat,
      param,
      emission,
      alphaTest,
    });
    instances.push({ shape: sid, pos: [0, 0, 0], color: [color[0], color[1], color[2], 1] });
  }

  const sky = modelSpec.sky || [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  const lights = {
    up: [0, 1, 0],
    skyZenith: sky[0],
    skyHorizon: sky[1],
    skyGround: sky[2],
    sunOn: false,
    lampOn: false,
  };
  if (modelSpec.sun) {
    const sun = modelSpec.sun;
    lights.sunOn = true;
    lights.sunDir = sun.direction;
    lights.sunRadiance = sun.radiance;
    lights.sunDisk = sun.radiance.map((r) => r * 6);
    lights.sunCos = Math.cos(((sun.angle || 1.5) * Math.PI) / 180);
  }
  if (lampBoxes.length > 0 && lampEmit) {
    const lo = [0, 1, 2].map((a) => Math.min(...lampBoxes.map((b) => b[0][a])));
    const hi = [0, 1, 2].map((a) => Math.max(...lampBoxes.map((b) => b[1][a])));
    lights.lampOn = true;
    lights.lampSphere = false;
    lights.lampQ = lo;
    lights.lampU = [hi[0] - lo[0], 0, 0];
    lights.lampV = [0, 0, hi[2] - lo[2]];
    lights.lampEmit = lampEmit;
    lights.lampSeen = false;
  }

  return {
    name: modelSpec.id,
    label: modelSpec.label,
    textures,
    shapes,
    instances,
    lights,
    orbitCamera: modelSpec.camera,
    settings: {
      tonemap: modelSpec.tonemap ?? 1,
      exposure: modelSpec.exposure ?? 1.0,
      contrast: modelSpec.contrast ?? 1.0,
      saturation: modelSpec.saturation ?? 1.0,
      specBounces: 6,
      atrousPasses: 4,
      clampIndirect: 10.0,
      taaBlend: 0.12,
    },
  };
}
