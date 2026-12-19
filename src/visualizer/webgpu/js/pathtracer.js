// TinyPathTracer WebGPU engine: pipeline management, scene packing,
// SHARC / ReSTIR / SVGF / TAA / TAAU / convergence compute dispatch, and canvas presentation.

import { buildBLAS, buildTLAS, buildTriLights, buildMovingBoxes } from './bvh.js?v=20261218-3';

const SHARC_TABLE_SIZE = 524288; // 1 << 19
const PT_SHAPE_WORDS = 32;
const PT_UNIFORM_FLOATS = 45 * 4; // 45 vec4s = 720 bytes
const PT_MAX_MOVING = 64;

export const VIEW_NAMES = [
  'Image', 'Albedo', 'Normal', 'Depth', 'Diffuse', 'Specular',
  'Noisy (1spp)', 'History', 'Variance', 'Material', 'Coat',
];

export const TONEMAP_NAMES = ['Clamp', 'ACES', 'Reinhard'];

function halton(index, base) {
  let f = 1, r = 0, i = index;
  while (i > 0) {
    f /= base;
    r += f * (i % base);
    i = Math.floor(i / base);
  }
  return r;
}

function srgbToLinear(c) {
  const x = Math.max(c, 0);
  return x <= 0.04045 ? x / 12.92 : Math.pow((x + 0.055) / 1.055, 2.4);
}

function normalize3(v) {
  const l = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / l, v[1] / l, v[2] / l];
}

function cross3(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function makeCameraBasis(eye, target, up, fovYDeg, w, h) {
  const fwd = normalize3([target[0] - eye[0], target[1] - eye[1], target[2] - eye[2]]);
  let right = cross3(fwd, up);
  if (Math.hypot(right[0], right[1], right[2]) < 1e-6) {
    right = cross3(fwd, [0, 0, 1]);
  }
  right = normalize3(right);
  const camUp = normalize3(cross3(right, fwd));
  const fovRad = (fovYDeg * Math.PI) / 180;
  const d = (0.5 * h) / Math.tan(0.5 * fovRad);
  const corner = [
    fwd[0] * d - right[0] * (0.5 * w) + camUp[0] * (0.5 * h),
    fwd[1] * d - right[1] * (0.5 * w) + camUp[1] * (0.5 * h),
    fwd[2] * d - right[2] * (0.5 * w) + camUp[2] * (0.5 * h),
  ];
  return { eye: [...eye], u: right, v: camUp, w: fwd, d, corner, fovY: fovYDeg };
}

async function loadText(url) {
  const r = await fetch(url, { cache: 'no-store' });
  if (!r.ok) throw new Error(`Failed to fetch ${url}: ${r.status} ${r.statusText}`);
  return await r.text();
}

async function compileShader(device, label, code) {
  const mod = device.createShaderModule({ label, code });
  const info = await mod.getCompilationInfo();
  const errs = info.messages.filter((m) => m.type === 'error');
  if (errs.length > 0) {
    const lines = code.split('\n');
    const details = errs.map((e) => {
      const src = lines[e.lineNum - 1] || '';
      return `[${label}:${e.lineNum}:${e.linePos}] ${e.message}\n  ${src}`;
    }).join('\n');
    throw new Error(`WGSL compilation failed for ${label}:\n${details}`);
  }
  return mod;
}

export class WebGPUPathTracer {
  constructor(device, adapter, context, canvas, format) {
    this.device = device;
    this.adapter = adapter;
    this.context = context;
    this.canvas = canvas;
    this.format = format;

    this.width = 0;
    this.height = 0;
    this.outWidth = 0;
    this.outHeight = 0;

    this.frameIdx = 0;
    this.stillFrames = 0;
    this.gi = 0;
    this.hi = 0;
    this.ti = 0;
    this.resPing = 0;
    this.prevCam = null;

    // Default renderer settings (matching TDS PathTracer defaults)
    this.settings = {
      renderScale: 0.75,
      exposure: 1.0,
      tonemap: 1, // ACES
      contrast: 1.0,
      saturation: 1.0,
      clampIndirect: 10.0,
      view: 0, // Image
      denoise: true,
      atrousPasses: 4,
      specAtrousPasses: 3,
      taa: true,
      taaBlend: 0.12,
      taaClamp: 1.5,
      taauSharpness: 1.8,
      taauFloor: 0.25,
      historyFrames: 24.0,
      specHistoryFrames: 20.0,
      historyClamp: 2.5,
      movingHistory: 4,
      sharcEnabled: true,
      sharcTile: 8,
      restirEnabled: true,
      specBounces: 6,
      coatSamples: 2,
      converge: true,
      convergeDelay: 8,
      currentAlbedo: false,
      nearClip: 0.05,
      farClip: 500.0,
    };

    this.sceneState = null;
    this.gpuErrorCount = 0;
    this.lastGpuError = null;
    device.addEventListener('uncapturederror', (ev) => {
      this.gpuErrorCount++;
      this.lastGpuError = ev.error?.message || String(ev.error);
      console.error('[WebGPU uncapturederror]', this.lastGpuError);
    });
  }

  // onProgress(title, detail, fraction), if given, follows the shader pipelines' compilation (the first visit
  // compiles them all, which can take a while; the browser caches them for later visits).
  static async create(canvas, shaderBaseUrl = './shaders', onProgress = null) {
    if (!navigator.gpu) {
      throw new Error('WebGPU is not supported in this browser. Try Chrome 113+ or Safari 18+.');
    }
    // Chrome on Linux runs WebGPU on Vulkan, which it turns on by default only for some GPUs (Intel Gen12+, and
    // NVIDIA with a 2024 or newer driver on Wayland: not NVIDIA on X11). Elsewhere it has only its CPU renderer
    // (SwiftShader), which recent Chrome blocklists (crbug.com/40057808), so requestAdapter gives null; older
    // Chrome gave SwiftShader.
    const linuxHowTo =
      'On Linux, Chrome turns WebGPU on by default only for some GPUs (Intel, and NVIDIA on Wayland). Elsewhere ' +
      '(NVIDIA on X11, for one), set these four to Enabled in chrome://flags and restart Chrome:\n\n' +
      '  #enable-unsafe-webgpu  #enable-vulkan\n' +
      '  #vulkan-from-angle     #default-angle-vulkan\n\n' +
      'or start Chrome with WebGPU on Vulkan, and Chrome\'s own drawing on Vulkan too (else the image stays ' +
      'blank):\n\n' +
      '  google-chrome --enable-unsafe-webgpu --use-angle=vulkan \\\n' +
      '      --enable-features=Vulkan,VulkanFromANGLE,DefaultANGLEVulkan\n\n' +
      'chrome://gpu shows whether WebGPU is "Hardware accelerated".';
    const onLinux = /Linux/.test(navigator.userAgent) && !/Android/.test(navigator.userAgent);
    const adapter = await navigator.gpu.requestAdapter({ powerPreference: 'high-performance' });
    if (!adapter) {
      throw new Error(onLinux
        ? `This browser found no GPU for WebGPU.\n\n${linuxHowTo}`
        : 'This browser found no GPU for WebGPU: chrome://gpu (in Chrome) shows why.');
    }
    // A software adapter (Chrome's SwiftShader, on the CPU). The path tracer would take minutes to compile and
    // run at a few frames a second on every CPU core (the computer then hardly responds): say how to get the GPU
    // instead (?cpu=1 runs it anyway).
    const info = adapter.info || {};
    const software = info.isFallbackAdapter || adapter.isFallbackAdapter ||
      /swiftshader|llvmpipe|software/i.test(`${info.vendor} ${info.architecture} ${info.description}`);
    if (software && new URLSearchParams(window.location.search).get('cpu') !== '1') {
      throw new Error(
        'WebGPU runs on the CPU here (a software renderer), not on the GPU: the path tracer would be far too slow ' +
        'and keep the whole computer busy.\n\n' + (onLinux ? `${linuxHowTo}\n\n` : '') +
        'Add ?cpu=1 to the URL to run it on the CPU anyway.');
    }
    // the adapter's own limits: a 4K output traced at full resolution needs buffers of 1.6 GB (see resize)
    const maxBuf = adapter.limits.maxBufferSize;
    const maxStorage = adapter.limits.maxStorageBufferBindingSize;
    const device = await adapter.requestDevice({
      requiredLimits: {
        maxBufferSize: maxBuf,
        maxStorageBufferBindingSize: maxStorage,
      },
    });
    const context = canvas.getContext('webgpu');
    const format = navigator.gpu.getPreferredCanvasFormat();
    context.configure({ device, format, alphaMode: 'opaque' });

    const pt = new WebGPUPathTracer(device, adapter, context, canvas, format);
    await pt._initPipelines(shaderBaseUrl, onProgress);
    return pt;
  }

  async _initPipelines(baseUrl, onProgress = null) {
    const [commonSrc, ptSrc, ppSrc, presentSrc] = await Promise.all([
      loadText(`${baseUrl}/common.wgsl`),
      loadText(`${baseUrl}/pathtracer.wgsl`),
      loadText(`${baseUrl}/postprocess.wgsl`),
      loadText(`${baseUrl}/present.wgsl`),
    ]);

    const [ptMod, ppMod, presentMod] = await Promise.all([
      compileShader(this.device, 'pathtracer.wgsl', `${commonSrc}\n${ptSrc}`),
      compileShader(this.device, 'postprocess.wgsl', `${commonSrc}\n${ppSrc}`),
      compileShader(this.device, 'present.wgsl', presentSrc),
    ]);

    const d = this.device;
    this.sceneBGL = d.createBindGroupLayout({
      label: 'sceneBGL',
      entries: [
        { binding: 0, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'uniform' } },
        { binding: 1, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'read-only-storage' } },
        { binding: 2, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'read-only-storage' } },
      ],
    });

    this.ptBGL = d.createBindGroupLayout({
      label: 'ptBGL',
      entries: [
        { binding: 0, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'storage' } },
        { binding: 1, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'storage' } },
        { binding: 2, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'storage' } },
        { binding: 3, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'storage' } },
      ],
    });

    this.ppBGL = d.createBindGroupLayout({
      label: 'ppBGL',
      entries: [
        { binding: 0, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'read-only-storage' } },
        { binding: 1, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'read-only-storage' } },
        { binding: 2, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'storage' } },
        { binding: 3, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'storage' } },
        { binding: 4, visibility: GPUShaderStage.COMPUTE, buffer: { type: 'uniform', hasDynamicOffset: true } },
      ],
    });

    this.presentBGL = d.createBindGroupLayout({
      label: 'presentBGL',
      entries: [
        { binding: 0, visibility: GPUShaderStage.FRAGMENT, buffer: { type: 'uniform' } },
        { binding: 1, visibility: GPUShaderStage.FRAGMENT, buffer: { type: 'read-only-storage' } },
      ],
    });

    const ptLayout = d.createPipelineLayout({ bindGroupLayouts: [this.sceneBGL, this.ptBGL] });
    const ppLayout = d.createPipelineLayout({ bindGroupLayouts: [this.sceneBGL, this.ppBGL] });
    const presentLayout = d.createPipelineLayout({ bindGroupLayouts: [this.presentBGL] });

    // The pipelines are compiled asynchronously (createComputePipelineAsync): the browser compiles them in
    // parallel, off the page's thread. Created synchronously, each blocks the GPU process until the driver has
    // compiled it, which freezes the whole tab (no frames, no input) for as long as all of them take.
    const computeEntries = {
      gbuffer: [ptLayout, ptMod, 'pt_gbuffer'],
      sharcUpdate: [ptLayout, ptMod, 'pt_sharc_update'],
      sharcInsert: [ptLayout, ptMod, 'pt_sharc_insert'],
      sharcResolve: [ptLayout, ptMod, 'pt_sharc_resolve'],
      restirInitial: [ptLayout, ptMod, 'pt_restir_initial'],
      restirReuse: [ptLayout, ptMod, 'pt_restir_reuse'],
      shade: [ptLayout, ptMod, 'pt_shade'],

      temporal: [ppLayout, ppMod, 'pt_temporal'],
      atrous: [ppLayout, ppMod, 'pt_atrous'],
      atrousSpec: [ppLayout, ppMod, 'pt_atrous_spec'],
      color: [ppLayout, ppMod, 'pt_color'],
      taa: [ppLayout, ppMod, 'pt_taa'],
      taau: [ppLayout, ppMod, 'pt_taau'],
      converge: [ppLayout, ppMod, 'pt_converge'],
      composite: [ppLayout, ppMod, 'pt_composite'],
    };
    const names = Object.keys(computeEntries);
    const total = names.length + 1;
    const t0 = performance.now();
    let done = 0;
    const pending = new Set([...names.map((n) => computeEntries[n][2]), 'present']);
    const report = () => {
      if (!onProgress) return;
      const secs = ((performance.now() - t0) / 1000).toFixed(0);
      const waiting = pending.size <= 3 ? `: ${[...pending].join(', ')}` : '';
      onProgress('Compiling shaders', `${done} / ${total} pipelines, ${secs} s${waiting} (cached by the browser after ` +
        'the first visit)', done / total);
    };
    report();
    const ticker = onProgress ? setInterval(report, 500) : null;
    const finished = (name) => (pipe) => {
      done++;
      pending.delete(name);
      console.log(`[TinyPathTracer] pipeline ${name}: ${((performance.now() - t0) / 1000).toFixed(2)} s`);
      report();
      return pipe;
    };
    try {
      const computePipes = Promise.all(names.map((name) => {
        const [layout, module, entryPoint] = computeEntries[name];
        return d.createComputePipelineAsync({ label: entryPoint, layout, compute: { module, entryPoint } })
          .then(finished(entryPoint));
      }));
      const presentPipe = d.createRenderPipelineAsync({
        label: 'presentPipe',
        layout: presentLayout,
        vertex: { module: presentMod, entryPoint: 'vs_present' },
        fragment: { module: presentMod, entryPoint: 'fs_present', targets: [{ format: this.format }] },
        primitive: { topology: 'triangle-list' },
      }).then(finished('present'));
      const built = await computePipes;
      this.pipes = Object.fromEntries(names.map((name, i) => [name, built[i]]));
      this.presentPipe = await presentPipe;
    } finally {
      if (ticker) clearInterval(ticker);
    }
    console.log(`[TinyPathTracer] compiled ${total} pipelines in ${((performance.now() - t0) / 1000).toFixed(1)} s`);

    this.uniformBuf = d.createBuffer({
      label: 'PtUniforms',
      size: PT_UNIFORM_FLOATS * 4,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST,
    });
    this.uniformData = new ArrayBuffer(PT_UNIFORM_FLOATS * 4);
    this.uniformU32 = new Uint32Array(this.uniformData);
    this.uniformI32 = new Int32Array(this.uniformData);
    this.uniformF32 = new Float32Array(this.uniformData);

    this.presentUniformBuf = d.createBuffer({
      label: 'PresentUniforms',
      size: 16,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST,
    });

    // Dynamic uniform buffer for a-trous passes (16 slots x minUniformBufferOffsetAlignment)
    this.dynStride = Math.max(256, d.limits.minUniformBufferOffsetAlignment || 256);
    this.passParamsBuf = d.createBuffer({
      label: 'PtPassParams',
      size: 16 * this.dynStride,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST,
    });
    this._writePassParamsTable();

    // Persistent SHARC atomic table (5 * 524288 u32 = 10 MB)
    this.sharcAtomicsBuf = d.createBuffer({
      label: 'sharc_atomics',
      size: 5 * SHARC_TABLE_SIZE * 4,
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    });
  }

  _writePassParamsTable() {
    // Slots 0..5: diffuse a-trous passes k=0..5 (step=1,2,4,8,16,32)
    // Slots 8..13: specular a-trous passes k=0..5 (step=1,2,4,8,16,32)
    const buf = new ArrayBuffer(16 * this.dynStride);
    const i32 = new Int32Array(buf);
    const stepInts = this.dynStride / 4;
    for (let k = 0; k < 6; k++) {
      const step = 1 << k;
      const src = k === 0 ? 0 : (k % 2 === 1 ? 1 : 2);
      const dst = k % 2 === 0 ? 1 : 2;
      const varSrc = k % 2 === 0 ? 0 : 1;
      const offD = k * stepInts;
      i32[offD + 0] = step; i32[offD + 1] = src; i32[offD + 2] = dst; i32[offD + 3] = varSrc;
      const offS = (8 + k) * stepInts;
      i32[offS + 0] = step; i32[offS + 1] = src; i32[offS + 2] = dst; i32[offS + 3] = 0;
    }
    this.device.queue.writeBuffer(this.passParamsBuf, 0, buf);
  }

  resetHistory(clearSharc = false) {
    this.frameIdx = 0;
    this.stillFrames = 0;
    this.prevCam = null;
    if (clearSharc && this.sharcAtomicsBuf && this.sharcDataBuf) {
      const enc = this.device.createCommandEncoder();
      enc.clearBuffer(this.sharcAtomicsBuf);
      enc.clearBuffer(this.sharcDataBuf, 0, 5 * SHARC_TABLE_SIZE * 4);
      this.device.queue.submit([enc.finish()]);
    }
  }

  resize(outWidth, outHeight) {
    const ow = Math.max(64, Math.floor(outWidth));
    const oh = Math.max(64, Math.floor(outHeight));
    let scale = Math.max(0.25, Math.min(1.0, this.settings.renderScale));
    // The largest buffers (below) hold 48 floats a traced pixel (the denoiser's) and 4 a traced plus 13 an output
    // pixel (out_buf): where they would pass the device's limits, fewer pixels are traced (a 4K output traced at
    // full resolution needs 1.6 GB; many GPUs, and phones, bind less)
    const limit = Math.min(this.device.limits.maxBufferSize, this.device.limits.maxStorageBufferBindingSize);
    const fitN = Math.floor(Math.min(limit / (48 * 4), (limit / 4 - 13 * ow * oh) / 4));
    if (ow * oh * scale * scale > fitN) {
      const fit = Math.sqrt(Math.max(1, fitN) / (ow * oh)) * 0.99;
      console.warn(`[TinyPathTracer] tracing ${fit.toFixed(2)} of ${ow}x${oh}, not ${scale.toFixed(2)}: ` +
        `the GPU's buffers hold at most ${(limit / 2 ** 20).toFixed(0)} MB`);
      scale = fit;
    }
    const w = Math.max(64, Math.round(ow * scale));
    const h = Math.max(64, Math.round(oh * scale));

    if (w === this.width && h === this.height && ow === this.outWidth && oh === this.outHeight) {
      return;
    }
    this.width = w;
    this.height = h;
    this.outWidth = ow;
    this.outHeight = oh;

    if (this.canvas.width !== ow || this.canvas.height !== oh) {
      this.canvas.width = ow;
      this.canvas.height = oh;
    }

    const d = this.device;
    const N = w * h;
    const M = ow * oh;

    this.gbufBuf?.destroy();
    this.resBuf?.destroy();
    this.sharcDataBuf?.destroy();
    this.denoiseBuf?.destroy();
    this.outBuf?.destroy();

    this.gbufBuf = d.createBuffer({
      label: 'gbuf',
      size: 25 * N * 4,
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    });
    this.resBuf = d.createBuffer({
      label: 'reservoirs',
      size: 32 * N * 4,
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    });
    const maxTiles = Math.ceil(w / 4) * Math.ceil(h / 4);
    this.sharcDataBuf = d.createBuffer({
      label: 'sharc_data',
      size: (5 * SHARC_TABLE_SIZE + 48 * Math.max(maxTiles, 1)) * 4,
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    });
    this.denoiseBuf = d.createBuffer({
      label: 'denoise_buf',
      size: 48 * N * 4,
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    });
    this.outBuf = d.createBuffer({
      label: 'out_buf',
      size: (4 * N + 13 * M) * 4,
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_SRC | GPUBufferUsage.COPY_DST,
    });

    this.ptBG = d.createBindGroup({
      label: 'ptBG',
      layout: this.ptBGL,
      entries: [
        { binding: 0, resource: { buffer: this.gbufBuf } },
        { binding: 1, resource: { buffer: this.resBuf } },
        { binding: 2, resource: { buffer: this.sharcAtomicsBuf } },
        { binding: 3, resource: { buffer: this.sharcDataBuf } },
      ],
    });

    this.ppBG = d.createBindGroup({
      label: 'ppBG',
      layout: this.ppBGL,
      entries: [
        { binding: 0, resource: { buffer: this.gbufBuf } },
        { binding: 1, resource: { buffer: this.resBuf } },
        { binding: 2, resource: { buffer: this.denoiseBuf } },
        { binding: 3, resource: { buffer: this.outBuf } },
        { binding: 4, resource: { buffer: this.passParamsBuf, size: 16 } },
      ],
    });

    this.presentBG = d.createBindGroup({
      label: 'presentBG',
      layout: this.presentBGL,
      entries: [
        { binding: 0, resource: { buffer: this.presentUniformBuf } },
        { binding: 1, resource: { buffer: this.outBuf } },
      ],
    });

    const pu = new Uint32Array([ow, oh, 4 * N + 12 * M, 0]);
    d.queue.writeBuffer(this.presentUniformBuf, 0, pu);
    this.resetHistory(false);
  }

  loadScene(sceneDesc) {
    const t0 = performance.now();
    const rawTextures = sceneDesc.textures || [];
    const rawShapes = sceneDesc.shapes || [];
    const rawInstances = sceneDesc.instances || [];
    const env = sceneDesc.environment || null;

    // 1. Pack texels (packed RGBA8 u32) + texture headers (4 i32s each)
    let totalTexels = 1; // index 0 dummy if empty
    const texHeaders = new Int32Array(Math.max(rawTextures.length, 1) * 4);
    let texOff = 0;
    for (let i = 0; i < rawTextures.length; i++) {
      const t = rawTextures[i];
      texHeaders[i * 4 + 0] = texOff;
      texHeaders[i * 4 + 1] = t.width;
      texHeaders[i * 4 + 2] = t.height;
      texHeaders[i * 4 + 3] = t.filter !== undefined ? t.filter : 1;
      texOff += t.width * t.height;
    }
    totalTexels = Math.max(texOff, 1);
    const texels = new Uint32Array(totalTexels);
    for (let i = 0; i < rawTextures.length; i++) {
      const t = rawTextures[i];
      const base = texHeaders[i * 4 + 0];
      const rgba = t.rgba;
      const npix = t.width * t.height;
      for (let p = 0; p < npix; p++) {
        texels[base + p] =
          (rgba[p * 4 + 0] & 255) |
          ((rgba[p * 4 + 1] & 255) << 8) |
          ((rgba[p * 4 + 2] & 255) << 16) |
          ((rgba[p * 4 + 3] & 255) << 24);
      }
    }

    // 2. Pack vertices, triVertices, surfaceData (tangents + film LUTs), and build BLAS per shape
    let totalVerts = 0;
    let totalTris = 0;
    let totalBlasNodes = 0;
    let totalSurfaceFloats = 0;

    const shapes = rawShapes.map((s) => {
      const isSphere = s.kind === 'sphere' || s.kind === 1;
      const numVerts = isSphere ? 0 : Math.floor((s.vertices?.length || 0) / 9);
      const numTris = isSphere ? 0 : Math.floor((s.indices?.length || 0) / 3);
      const vOff = totalVerts;
      const tOff = totalTris;
      const nOff = totalBlasNodes;
      totalVerts += numVerts;
      totalTris += numTris;
      if (!isSphere && numTris > 0) totalBlasNodes += 2 * numTris - 1;

      let tangentOffset = -1;
      if (!isSphere && s.tangents && s.tangents.length === numVerts * 4) {
        tangentOffset = totalSurfaceFloats;
        totalSurfaceFloats += numVerts * 4;
      }
      let filmOffset = -1;
      let filmSize = 0;
      if (s.film && s.film.length >= 6) {
        filmOffset = totalSurfaceFloats;
        filmSize = Math.floor(s.film.length / 3);
        totalSurfaceFloats += filmSize * 3;
      }

      const rot = s.tangentRotation || 0;
      return {
        raw: s,
        kind: isSphere ? 1 : 0,
        vertexOffset: vOff,
        triOffset: tOff,
        numTris,
        nodeOffset: nOff,
        texture: s.texture ?? -1,
        material: s.material ?? 0,
        param: s.param ?? 0,
        emission: s.emission ? [...s.emission] : [0, 0, 0],
        alphaTest: s.alphaTest ? 1 : 0,
        coat: s.coat ?? 0,
        coatFuzz: s.coatFuzz ?? 0,
        coatGrazing: s.coatGrazing ?? 0,
        normalTexture: s.normalTexture ?? -1,
        roughnessTexture: s.roughnessTexture ?? -1,
        normalScale: s.normalScale ?? 1.0,
        roughness: s.roughness ?? -1.0,
        tangentOffset,
        filmOffset,
        filmSize,
        anisotropy: s.anisotropy ?? 0.0,
        tangentCos: Math.cos(rot),
        tangentSin: Math.sin(rot),
        absorption: s.absorption ? [...s.absorption] : [0, 0, 0],
        singleSidedEmission: s.singleSidedEmission ? 1 : 0,
      };
    });

    const vertices = new Float32Array(Math.max(totalVerts * 9, 9));
    const triVertices = new Int32Array(Math.max(totalTris * 3, 3));
    const surfaceData = new Float32Array(Math.max(totalSurfaceFloats, 4));

    for (const sh of shapes) {
      if (sh.kind === 0 && sh.numTris > 0) {
        vertices.set(sh.raw.vertices, sh.vertexOffset * 9);
        const idx = sh.raw.indices;
        const base = sh.triOffset * 3;
        for (let i = 0; i < idx.length; i++) {
          triVertices[base + i] = sh.vertexOffset + idx[i];
        }
        if (sh.tangentOffset >= 0) {
          surfaceData.set(sh.raw.tangents, sh.tangentOffset);
        }
      }
      if (sh.filmOffset >= 0) {
        surfaceData.set(sh.raw.film, sh.filmOffset);
      }
    }

    const blasNodesCount = Math.max(totalBlasNodes, 1);
    const blasBox = new Float32Array(blasNodesCount * 6);
    const blasNodeBuf = new ArrayBuffer(blasNodesCount * 16 * 4);
    const blasNodeF32 = new Float32Array(blasNodeBuf);
    const blasNodeI32 = new Int32Array(blasNodeBuf);
    const blasNodeU32 = new Uint32Array(blasNodeBuf);

    for (const sh of shapes) {
      if (sh.kind === 0 && sh.numTris > 0) {
        buildBLAS(vertices, triVertices, sh.triOffset, sh.numTris, sh.nodeOffset, blasBox, blasNodeF32, blasNodeI32);
      }
    }

    // 3. Pack shapes array (32 words/shape)
    const shapeBuf = new ArrayBuffer(Math.max(shapes.length, 1) * PT_SHAPE_WORDS * 4);
    const shF = new Float32Array(shapeBuf);
    const shI = new Int32Array(shapeBuf);
    const shU = new Uint32Array(shapeBuf);
    for (let i = 0; i < shapes.length; i++) {
      const sh = shapes[i];
      const o = i * PT_SHAPE_WORDS;
      shI[o + 0] = sh.kind;
      shI[o + 1] = sh.vertexOffset;
      shI[o + 2] = sh.triOffset;
      shI[o + 3] = sh.numTris;
      shI[o + 4] = sh.nodeOffset;
      shI[o + 5] = sh.texture;
      shI[o + 6] = sh.material;
      shF[o + 7] = sh.param;
      shF[o + 8] = sh.emission[0]; shF[o + 9] = sh.emission[1]; shF[o + 10] = sh.emission[2];
      shI[o + 11] = sh.alphaTest;
      shF[o + 12] = sh.coat;
      shF[o + 13] = sh.coatFuzz;
      shF[o + 14] = sh.coatGrazing;
      shI[o + 15] = sh.normalTexture;
      shI[o + 16] = sh.roughnessTexture;
      shF[o + 17] = sh.normalScale;
      shF[o + 18] = sh.roughness;
      shI[o + 19] = sh.tangentOffset;
      shI[o + 20] = sh.filmOffset;
      shI[o + 21] = sh.filmSize;
      shF[o + 22] = sh.anisotropy;
      shF[o + 23] = sh.tangentCos;
      shF[o + 24] = sh.tangentSin;
      shF[o + 25] = sh.absorption[0]; shF[o + 26] = sh.absorption[1]; shF[o + 27] = sh.absorption[2];
      shI[o + 28] = sh.singleSidedEmission;
    }

    // 4. sRGB LUT (256 floats) & HDR environment map
    const srgbLut = new Float32Array(256);
    for (let i = 0; i < 256; i++) srgbLut[i] = srgbToLinear(i / 255);
    const envData = env && env.rgb ? env.rgb : new Float32Array(3);

    // 5. Instances & TLAS & emissive triangle lights
    const instances = rawInstances.map((ins) => ({
      shape: ins.shape,
      pos: ins.pos ? [...ins.pos] : [0, 0, 0],
      orn: ins.orn ? [...ins.orn] : [0, 0, 0, 1],
      scale: ins.scale ? (Array.isArray(ins.scale) ? [...ins.scale] : [ins.scale, ins.scale, ins.scale]) : [1, 1, 1],
      color: ins.color ? [...ins.color] : [1, 1, 1, 1],
    }));
    const prevInstances = instances.map((ins) => ({
      shape: ins.shape,
      pos: [...ins.pos],
      orn: [...ins.orn],
      scale: [...ins.scale],
    }));

    const tlas = buildTLAS(instances, shapes, blasBox);
    const triLightsInfo = buildTriLights(instances, shapes, vertices, triVertices);
    const movingInfo = { count: 0, boxes: new Float32Array(PT_MAX_MOVING * 13) };

    const numInst = Math.max(instances.length, 1);
    const instPos = new Float32Array(numInst * 4);
    const instOrn = new Float32Array(numInst * 4);
    const instColor = new Float32Array(numInst * 4);
    const instScale = new Float32Array(numInst * 4);
    const prevPos = new Float32Array(numInst * 4);
    const prevOrn = new Float32Array(numInst * 4);
    const prevScale = new Float32Array(numInst * 4);
    const instShape = new Int32Array(numInst);
    instShape.fill(-1);
    for (let i = 0; i < instances.length; i++) {
      const ins = instances[i];
      const o = i * 4;
      instPos[o] = ins.pos[0]; instPos[o + 1] = ins.pos[1]; instPos[o + 2] = ins.pos[2];
      instOrn[o] = ins.orn[0]; instOrn[o + 1] = ins.orn[1]; instOrn[o + 2] = ins.orn[2]; instOrn[o + 3] = ins.orn[3];
      instColor[o] = ins.color[0]; instColor[o + 1] = ins.color[1]; instColor[o + 2] = ins.color[2]; instColor[o + 3] = ins.color[3] ?? 1;
      instScale[o] = ins.scale[0]; instScale[o + 1] = ins.scale[1]; instScale[o + 2] = ins.scale[2];
      prevPos[o] = ins.pos[0]; prevPos[o + 1] = ins.pos[1]; prevPos[o + 2] = ins.pos[2];
      prevOrn[o] = ins.orn[0]; prevOrn[o + 1] = ins.orn[1]; prevOrn[o + 2] = ins.orn[2]; prevOrn[o + 3] = ins.orn[3];
      prevScale[o] = ins.scale[0]; prevScale[o + 1] = ins.scale[1]; prevScale[o + 2] = ins.scale[2];
      instShape[i] = ins.shape;
    }

    // 6. Compute exact word offsets into unified scene_data buffer
    const sections = [];
    let cursor = 0;
    const alloc = (arr) => {
      const off = cursor;
      const u32 = new Uint32Array(arr.buffer, arr.byteOffset, arr.byteLength / 4);
      sections.push({ off, u32 });
      cursor += u32.length;
      return off;
    };

    const off = {};
    // Static geometry first
    off.vertices = alloc(vertices);
    off.shapes = alloc(shU);
    off.triVertices = alloc(triVertices);
    off.blasBox = alloc(blasBox);
    off.blasNode = alloc(blasNodeU32);
    off.textures = alloc(texHeaders);
    off.srgbLut = alloc(srgbLut);
    off.environments = alloc(envData);
    off.surfaceData = alloc(surfaceData);

    // Dynamic instance / TLAS / light tail
    const dynamicStart = cursor;
    off.instPos = alloc(instPos);
    off.instOrn = alloc(instOrn);
    off.instColor = alloc(instColor);
    off.instScale = alloc(instScale);
    off.prevPos = alloc(prevPos);
    off.prevOrn = alloc(prevOrn);
    off.prevScale = alloc(prevScale);
    off.instShape = alloc(instShape);
    off.tlasChild = alloc(tlas.tlasChild);
    off.tlasBox = alloc(tlas.tlasBox);
    off.tlasPrim = alloc(tlas.tlasPrim);
    off.triLights = alloc(triLightsInfo.triLights);
    off.triLightCdf = alloc(triLightsInfo.triLightCdf);
    off.movingBoxes = alloc(movingInfo.boxes);
    const movingCountArr = new Int32Array([0]);
    off.movingCount = alloc(movingCountArr);

    const sceneU32 = new Uint32Array(cursor);
    for (const s of sections) sceneU32.set(s.u32, s.off);

    this.sceneBuf?.destroy();
    this.texelsBuf?.destroy();
    this.sceneBuf = this.device.createBuffer({
      label: 'scene_data',
      size: Math.max(sceneU32.byteLength, 16),
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    });
    this.device.queue.writeBuffer(this.sceneBuf, 0, sceneU32);

    this.texelsBuf = this.device.createBuffer({
      label: 'texels',
      size: Math.max(texels.byteLength, 16),
      usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    });
    this.device.queue.writeBuffer(this.texelsBuf, 0, texels);

    this.sceneBG = this.device.createBindGroup({
      label: 'sceneBG',
      layout: this.sceneBGL,
      entries: [
        { binding: 0, resource: { buffer: this.uniformBuf } },
        { binding: 1, resource: { buffer: this.sceneBuf } },
        { binding: 2, resource: { buffer: this.texelsBuf } },
      ],
    });

    const wb = tlas.worldBox;
    const diag = Math.hypot(wb[3] - wb[0], wb[4] - wb[1], wb[5] - wb[2]) || 10;

    this.sceneState = {
      name: sceneDesc.name || 'Scene',
      off,
      dynamicStart,
      sceneU32,
      shapes,
      instances,
      prevInstances,
      vertices,
      triVertices,
      blasBox,
      tlasLeaves: tlas.leaves,
      triLightCount: triLightsInfo.count,
      epsAbs: Math.max(1e-4, diag * 1.5e-5),
      epsRel: 1e-4,
      envTex: env ? [0, env.width, env.height, env.filter ?? 1] : [-1, 0, 0, 1],
      lights: this._normalizeLights(sceneDesc.lights || {}),
      totalTris,
      totalVerts,
      buildMs: performance.now() - t0,
    };

    if (sceneDesc.settings) {
      Object.assign(this.settings, sceneDesc.settings);
    }
    this.resetHistory(true);
    return {
      triangles: totalTris,
      vertices: totalVerts,
      instances: instances.length,
      triLights: triLightsInfo.count,
      buildMs: this.sceneState.buildMs,
    };
  }

  _normalizeLights(L) {
    const lampU = L.lampU || [1, 0, 0];
    const lampV = L.lampV || [0, 0, 1];
    const lampCross = cross3(lampU, lampV);
    const lampArea = Math.hypot(lampCross[0], lampCross[1], lampCross[2]);
    const lampN = lampArea > 1e-8
      ? [lampCross[0] / lampArea, lampCross[1] / lampArea, lampCross[2] / lampArea]
      : [0, -1, 0];
    const sunDir = normalize3(L.sunDir || [0.5, 0.8, 0.4]);
    return {
      up: normalize3(L.up || [0, 1, 0]),
      envRotation: L.envRotation ?? 0,
      skyZenith: L.skyZenith || [0.16, 0.34, 0.72],
      envScale: L.envScale ?? 1.0,
      skyHorizon: L.skyHorizon || [0.65, 0.78, 0.92],
      sunOn: L.sunOn ? 1 : 0,
      skyGround: L.skyGround || [0.18, 0.17, 0.16],
      sunCos: L.sunCos ?? Math.cos((1.2 * Math.PI) / 180),
      sunDir,
      lampOn: L.lampOn ? 1 : 0,
      sunRadiance: L.sunRadiance || [4.0, 3.6, 3.0],
      lampArea,
      sunDisk: L.sunDisk || [25.0, 22.0, 18.0],
      lampSeen: L.lampSeen !== undefined ? (L.lampSeen ? 1 : 0) : (L.lampOn ? 1 : 0),
      lampQ: L.lampQ || [0, 2, 0],
      lampSphere: L.lampSphere ? 1 : 0,
      lampU,
      lampRadius: L.lampRadius ?? 0.25,
      lampV,
      bgOn: L.bgOn ? 1 : 0,
      lampN,
      lampEmit: L.lampEmit || [12, 11, 9],
      bg: L.bg || [[0.06, 0.07, 0.1], [0.06, 0.07, 0.1], [0.03, 0.03, 0.05], [0.03, 0.03, 0.05]],
    };
  }

  /**
   * Updates dynamic instance poses, rebuilds TLAS + emissive tri-lights + moving boxes,
   * and uploads only the dynamic tail of scene_data.
   */
  updateInstances(mutatorFn) {
    const st = this.sceneState;
    if (!st) return;
    // Save previous poses
    for (let i = 0; i < st.instances.length; i++) {
      const c = st.instances[i], p = st.prevInstances[i];
      p.pos[0] = c.pos[0]; p.pos[1] = c.pos[1]; p.pos[2] = c.pos[2];
      p.orn[0] = c.orn[0]; p.orn[1] = c.orn[1]; p.orn[2] = c.orn[2]; p.orn[3] = c.orn[3];
      p.scale[0] = c.scale[0]; p.scale[1] = c.scale[1]; p.scale[2] = c.scale[2];
    }
    mutatorFn(st.instances);

    const tlas = buildTLAS(st.instances, st.shapes, st.blasBox);
    const tl = buildTriLights(st.instances, st.shapes, st.vertices, st.triVertices);
    const mb = buildMovingBoxes(st.instances, st.prevInstances, st.shapes, st.blasBox, PT_MAX_MOVING);

    const u32 = st.sceneU32;
    const f32 = new Float32Array(u32.buffer);
    const i32 = new Int32Array(u32.buffer);
    const off = st.off;

    for (let i = 0; i < st.instances.length; i++) {
      const c = st.instances[i], p = st.prevInstances[i];
      const o = i * 4;
      f32[off.instPos + o] = c.pos[0]; f32[off.instPos + o + 1] = c.pos[1]; f32[off.instPos + o + 2] = c.pos[2];
      f32[off.instOrn + o] = c.orn[0]; f32[off.instOrn + o + 1] = c.orn[1]; f32[off.instOrn + o + 2] = c.orn[2]; f32[off.instOrn + o + 3] = c.orn[3];
      f32[off.instScale + o] = c.scale[0]; f32[off.instScale + o + 1] = c.scale[1]; f32[off.instScale + o + 2] = c.scale[2];
      f32[off.prevPos + o] = p.pos[0]; f32[off.prevPos + o + 1] = p.pos[1]; f32[off.prevPos + o + 2] = p.pos[2];
      f32[off.prevOrn + o] = p.orn[0]; f32[off.prevOrn + o + 1] = p.orn[1]; f32[off.prevOrn + o + 2] = p.orn[2]; f32[off.prevOrn + o + 3] = p.orn[3];
      f32[off.prevScale + o] = p.scale[0]; f32[off.prevScale + o + 1] = p.scale[1]; f32[off.prevScale + o + 2] = p.scale[2];
    }

    i32.set(tlas.tlasChild, off.tlasChild);
    f32.set(tlas.tlasBox, off.tlasBox);
    i32.set(tlas.tlasPrim, off.tlasPrim);
    if (tl.count > 0) {
      f32.set(tl.triLights, off.triLights);
      f32.set(tl.triLightCdf, off.triLightCdf);
    }
    f32.set(mb.boxes, off.movingBoxes);
    i32[off.movingCount] = mb.count;

    st.tlasLeaves = tlas.leaves;
    if (mb.count > 0) this.stillFrames = 0;

    const byteStart = st.dynamicStart * 4;
    this.device.queue.writeBuffer(this.sceneBuf, byteStart, u32.buffer, byteStart, u32.byteLength - byteStart);
  }

  render(cameraDesc, sceneMoved = false) {
    if (!this.sceneState || this.width <= 0 || this.height <= 0) return;

    const s = this.settings;
    const st = this.sceneState;
    const L = st.lights;
    const w = this.width, h = this.height;
    const ow = this.outWidth, oh = this.outHeight;

    const cam = makeCameraBasis(cameraDesc.eye, cameraDesc.target, cameraDesc.up || L.up, cameraDesc.fovY || 45, w, h);
    let camMoved = !this.prevCam;
    if (this.prevCam) {
      const p = this.prevCam;
      const dEye = Math.hypot(cam.eye[0] - p.eye[0], cam.eye[1] - p.eye[1], cam.eye[2] - p.eye[2]);
      const dW = Math.hypot(cam.w[0] - p.w[0], cam.w[1] - p.w[1], cam.w[2] - p.w[2]);
      const dD = Math.abs(cam.d - p.d);
      camMoved = dEye > 1e-5 || dW > 1e-5 || dD > 1e-4;
    }
    const prev = this.prevCam || cam;

    if (camMoved || sceneMoved) {
      this.stillFrames = 0;
    } else {
      this.stillFrames++;
    }

    // Subpixel Halton(2, 3) jitter when TAA/TAAU is active
    let jx = 0.5, jy = 0.5;
    if (s.taa || w !== ow || h !== oh) {
      const idx = (this.frameIdx % 64) + 1;
      jx = halton(idx, 2);
      jy = halton(idx, 3);
    }

    const atrousPasses = s.denoise ? Math.max(0, Math.min(6, s.atrousPasses)) : 0;
    const specPasses = s.denoise ? Math.max(0, Math.min(6, s.specAtrousPasses)) : 0;
    const finalDiffSlot = atrousPasses === 0 ? 0 : (atrousPasses % 2 === 1 ? 1 : 2);
    const finalSpecSlot = specPasses === 0 ? 0 : (specPasses % 2 === 1 ? 1 : 2);
    const useConverge = s.converge && this.stillFrames > s.convergeDelay;

    const runRestir = s.restirEnabled && (L.lampOn !== 0 || st.triLightCount > 0);
    const tile = Math.max(4, s.sharcTile);
    const tw = Math.ceil(w / tile);
    const th = Math.ceil(h / tile);
    const numSharcTiles = tw * th;

    // Projection depth constants matching OpenGL/CUDA/Metal perspective
    const near = s.nearClip, far = s.farClip;
    const projM10 = -(far + near) / (far - near);
    const projM14 = -(2 * far * near) / (far - near);

    // Pack PtUniforms (43 vec4s)
    const u = this.uniformU32;
    const i32 = this.uniformI32;
    const f = this.uniformF32;
    const o = st.off;
    let k = 0;
    const putU4 = (a, b, c, d) => { u[k++] = a; u[k++] = b; u[k++] = c; u[k++] = d; };
    const putI4 = (a, b, c, d) => { i32[k++] = a; i32[k++] = b; i32[k++] = c; i32[k++] = d; };
    const putF4 = (a, b, c, d) => { f[k++] = a; f[k++] = b; f[k++] = c; f[k++] = d; };

    putU4(o.vertices, o.instPos, o.instOrn, o.instColor);
    putU4(o.instScale, o.prevPos, o.prevOrn, o.prevScale);
    putU4(o.instShape, o.shapes, o.triVertices, o.blasBox);
    putU4(o.blasNode, o.tlasChild, o.tlasBox, o.tlasPrim);
    putU4(o.textures, o.srgbLut, o.environments, o.surfaceData);
    putU4(o.triLights, o.triLightCdf, o.movingBoxes, o.movingCount);
    putI4(st.instances.length, st.tlasLeaves, st.triLightCount, s.sharcEnabled ? 1 : 0);
    putF4(st.epsAbs, st.epsRel, 0, 0);

    // Lights
    putF4(L.up[0], L.up[1], L.up[2], L.envRotation);
    putF4(L.skyZenith[0], L.skyZenith[1], L.skyZenith[2], L.envScale);
    putF4(L.skyHorizon[0], L.skyHorizon[1], L.skyHorizon[2], L.sunOn);
    putF4(L.skyGround[0], L.skyGround[1], L.skyGround[2], L.sunCos);
    putI4(st.envTex[0], st.envTex[1], st.envTex[2], st.envTex[3]);
    putF4(L.sunDir[0], L.sunDir[1], L.sunDir[2], L.lampOn);
    putF4(L.sunRadiance[0], L.sunRadiance[1], L.sunRadiance[2], L.lampArea);
    putF4(L.sunDisk[0], L.sunDisk[1], L.sunDisk[2], L.lampSeen);
    putF4(L.lampQ[0], L.lampQ[1], L.lampQ[2], L.lampSphere);
    putF4(L.lampU[0], L.lampU[1], L.lampU[2], L.lampRadius);
    putF4(L.lampV[0], L.lampV[1], L.lampV[2], L.bgOn);
    putF4(L.lampN[0], L.lampN[1], L.lampN[2], 0);
    putF4(L.lampEmit[0], L.lampEmit[1], L.lampEmit[2], 0);
    putF4(L.bg[0][0], L.bg[0][1], L.bg[0][2], 0);
    putF4(L.bg[1][0], L.bg[1][1], L.bg[1][2], 0);
    putF4(L.bg[2][0], L.bg[2][1], L.bg[2][2], 0);
    putF4(L.bg[3][0], L.bg[3][1], L.bg[3][2], 0);

    // Cameras
    putF4(cam.eye[0], cam.eye[1], cam.eye[2], cam.d);
    putF4(cam.u[0], cam.u[1], cam.u[2], 0);
    putF4(cam.v[0], cam.v[1], cam.v[2], 0);
    putF4(cam.w[0], cam.w[1], cam.w[2], 0);
    putF4(cam.corner[0], cam.corner[1], cam.corner[2], 0);
    putF4(prev.eye[0], prev.eye[1], prev.eye[2], prev.d);
    putF4(prev.u[0], prev.u[1], prev.u[2], 0);
    putF4(prev.v[0], prev.v[1], prev.v[2], 0);
    putF4(prev.w[0], prev.w[1], prev.w[2], 0);
    putF4(prev.corner[0], prev.corner[1], prev.corner[2], 0);

    // Frame & settings
    putI4(w, h, ow, oh);
    putI4(this.frameIdx, camMoved ? 1 : 0, s.tonemap, s.view);
    putF4(jx, jy, projM10, projM14);
    putF4(s.exposure, s.contrast, s.saturation, s.clampIndirect);
    putF4(s.taaBlend, s.taaClamp, s.taauSharpness, s.taauFloor);
    putF4(s.denoise ? s.historyFrames : 1.0, s.denoise ? s.specHistoryFrames : 1.0, s.historyClamp, s.movingHistory);
    putI4(tile, s.taa ? 1 : 0, s.specBounces, s.coatSamples);
    putI4(this.gi, this.hi, this.ti, this.resPing);
    putI4(this.stillFrames, s.convergeDelay, s.currentAlbedo ? 1 : 0, numSharcTiles * 4);
    putI4(finalDiffSlot, finalSpecSlot, useConverge ? 1 : 0, 0);

    this.device.queue.writeBuffer(this.uniformBuf, 0, this.uniformData);

    const enc = this.device.createCommandEncoder({ label: 'pt_frame' });
    const wgPix = Math.ceil((w * h) / 128);
    const wgOut = Math.ceil((ow * oh) / 128);

    // 1. Path tracing passes (gbuf, SHARC, ReSTIR, shade)
    const ptPass = enc.beginComputePass({ label: 'pathtrace' });
    ptPass.setBindGroup(0, this.sceneBG);
    ptPass.setBindGroup(1, this.ptBG);

    ptPass.setPipeline(this.pipes.gbuffer);
    ptPass.dispatchWorkgroups(wgPix);

    if (s.sharcEnabled) {
      ptPass.setPipeline(this.pipes.sharcUpdate);
      ptPass.dispatchWorkgroups(Math.ceil(numSharcTiles / 128));
      ptPass.setPipeline(this.pipes.sharcInsert);
      ptPass.dispatchWorkgroups(Math.ceil((numSharcTiles * 4) / 128));
      ptPass.setPipeline(this.pipes.sharcResolve);
      ptPass.dispatchWorkgroups(SHARC_TABLE_SIZE / 128);
    }

    if (runRestir) {
      ptPass.setPipeline(this.pipes.restirInitial);
      ptPass.dispatchWorkgroups(wgPix);
      ptPass.setPipeline(this.pipes.restirReuse);
      ptPass.dispatchWorkgroups(wgPix);
    }

    ptPass.setPipeline(this.pipes.shade);
    ptPass.dispatchWorkgroups(wgPix);
    ptPass.end();

    // 2. Post-processing passes (SVGF temporal, a-trous, color, TAA/TAAU, converge, composite)
    const ppPass = enc.beginComputePass({ label: 'postprocess' });
    ppPass.setBindGroup(0, this.sceneBG);
    ppPass.setBindGroup(1, this.ppBG, [0]);

    ppPass.setPipeline(this.pipes.temporal);
    ppPass.dispatchWorkgroups(wgPix);

    if (atrousPasses > 0) {
      ppPass.setPipeline(this.pipes.atrous);
      for (let step = 0; step < atrousPasses; step++) {
        ppPass.setBindGroup(1, this.ppBG, [step * this.dynStride]);
        ppPass.dispatchWorkgroups(wgPix);
      }
    }

    if (specPasses > 0) {
      ppPass.setPipeline(this.pipes.atrousSpec);
      for (let step = 0; step < specPasses; step++) {
        ppPass.setBindGroup(1, this.ppBG, [(8 + step) * this.dynStride]);
        ppPass.dispatchWorkgroups(wgPix);
      }
    }

    ppPass.setBindGroup(1, this.ppBG, [0]);
    ppPass.setPipeline(this.pipes.color);
    ppPass.dispatchWorkgroups(wgPix);

    if (w === ow && h === oh) {
      ppPass.setPipeline(this.pipes.taa);
      ppPass.dispatchWorkgroups(wgPix);
    } else {
      ppPass.setPipeline(this.pipes.taau);
      ppPass.dispatchWorkgroups(wgOut);
    }

    if (s.converge) {
      ppPass.setPipeline(this.pipes.converge);
      ppPass.dispatchWorkgroups(wgOut);
    }

    ppPass.setPipeline(this.pipes.composite);
    ppPass.dispatchWorkgroups(wgOut);
    ppPass.end();

    // 3. Present to WebGPU canvas
    const view = this.context.getCurrentTexture().createView();
    const rPass = enc.beginRenderPass({
      label: 'present',
      colorAttachments: [{
        view,
        clearValue: { r: 0, g: 0, b: 0, a: 1 },
        loadOp: 'clear',
        storeOp: 'store',
      }],
    });
    rPass.setPipeline(this.presentPipe);
    rPass.setBindGroup(0, this.presentBG);
    rPass.draw(3);
    rPass.end();

    this.device.queue.submit([enc.finish()]);

    // Flip ping-pong state
    this.gi = 1 - this.gi;
    this.hi = 1 - this.hi;
    this.ti = 1 - this.ti;
    if (runRestir) this.resPing = 1 - this.resPing;
    this.prevCam = cam;
    this.frameIdx++;
  }

  /**
   * Reads back the composited RGBA8 image from GPU memory for lossless PNG export.
   */
  async readPixels() {
    const ow = this.outWidth, oh = this.outHeight;
    const N = this.width * this.height;
    const M = ow * oh;
    const byteOffset = (4 * N + 12 * M) * 4;
    const byteLength = M * 4;
    const staging = this.device.createBuffer({
      size: byteLength,
      usage: GPUBufferUsage.COPY_DST | GPUBufferUsage.MAP_READ,
    });
    const enc = this.device.createCommandEncoder();
    enc.copyBufferToBuffer(this.outBuf, byteOffset, staging, 0, byteLength);
    this.device.queue.submit([enc.finish()]);
    await staging.mapAsync(GPUMapMode.READ);
    const copy = new Uint8ClampedArray(staging.getMappedRange()).slice();
    staging.unmap();
    staging.destroy();
    return { width: ow, height: oh, data: copy };
  }
}
