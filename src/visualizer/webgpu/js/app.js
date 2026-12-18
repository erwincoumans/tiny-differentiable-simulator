// Interactive 100% client-side WebGPU TinyPathTracer app matching
// python/examples/pathtracer_demo.py (loads original upstream URLs into IndexedDB cache,
// starts with Cornell Box with 2 spheres, runs statically on GitHub Pages).

import { WebGPUPathTracer, VIEW_NAMES, TONEMAP_NAMES } from './pathtracer.js';
import { clearAssetCache } from './asset_cache.js';
import { MODELS, CORNELL_VIEWS, loadModel, loadDroppedFile, getCachedModelIds } from './scenes.js';

class FlyCamera {
  constructor() {
    this.yaw = 180;
    this.pitch = 0;
    this.look = [180, 0];
    this.scale = 3.0;
    this.fov = 39.0;
    this.eye = [0, 0.8, 3.0];
    this.velocity = [0, 0, 0];
    this.home = null;
    this.keys = new Set();

    this.ACCELERATION = 0.8;
    this.TOP_SPEED = 0.8;
    this.COAST = 0.15;
    this.LOOK = 0.25;
    this.LOOK_LAG = 0.03;
  }

  setOrbit(cam) {
    this.yaw = cam.yaw;
    this.pitch = cam.pitch;
    this.look = [cam.yaw, cam.pitch];
    this.scale = cam.distance;
    this.fov = cam.fov || 45.0;
    const f = this.forward();
    this.eye = [
      cam.target[0] - f[0] * this.scale,
      cam.target[1] - f[1] * this.scale,
      cam.target[2] - f[2] * this.scale,
    ];
    this.velocity = [0, 0, 0];
    this.home = { ...cam, target: [...cam.target] };
  }

  reset() {
    if (this.home) this.setOrbit(this.home);
  }

  forward() {
    const y = (this.yaw * Math.PI) / 180;
    const p = (this.pitch * Math.PI) / 180;
    return [Math.cos(p) * Math.sin(y), Math.sin(p), Math.cos(p) * Math.cos(y)];
  }

  axes() {
    const f = this.forward();
    const rx = -f[2], rz = f[0];
    const n = Math.hypot(rx, rz) || 1.0;
    const right = [rx / n, 0.0, rz / n];
    const up = [
      right[1] * f[2] - right[2] * f[1],
      right[2] * f[0] - right[0] * f[2],
      right[0] * f[1] - right[1] * f[0],
    ];
    return { f, right, up };
  }

  rotate(dx, dy) {
    this.look[0] -= dx * this.LOOK;
    this.look[1] = Math.max(-89.0, Math.min(89.0, this.look[1] - dy * this.LOOK));
  }

  pan(dx, dy) {
    const { right, up } = this.axes();
    const k = 0.002 * this.scale;
    this.eye[0] += (-right[0] * dx + up[0] * dy) * k;
    this.eye[1] += (-right[1] * dx + up[1] * dy) * k;
    this.eye[2] += (-right[2] * dx + up[2] * dy) * k;
  }

  dolly(delta) {
    const f = this.forward();
    const s = delta * 0.05 * this.scale;
    this.eye[0] += f[0] * s;
    this.eye[1] += f[1] * s;
    this.eye[2] += f[2] * s;
  }

  step(dt) {
    const dy = this.look[0] - this.yaw;
    const dp = this.look[1] - this.pitch;
    if (dy !== 0 || dp !== 0) {
      if (Math.abs(dy) < 1e-3 && Math.abs(dp) < 1e-3) {
        this.yaw = this.look[0];
        this.pitch = this.look[1];
      } else {
        const k = 1.0 - Math.exp(-dt / this.LOOK_LAG);
        this.yaw += dy * k;
        this.pitch += dp * k;
      }
    }

    const push = [
      (this.keys.has('KeyD') ? 1 : 0) - (this.keys.has('KeyA') ? 1 : 0),
      (this.keys.has('KeyW') ? 1 : 0) - (this.keys.has('KeyS') ? 1 : 0),
      (this.keys.has('KeyE') ? 1 : 0) - (this.keys.has('KeyQ') ? 1 : 0),
    ];
    const v = this.velocity;
    for (let a = 0; a < 3; a++) {
      if (push[a]) {
        const braking = push[a] * v[a] < 0 ? 2.0 : 1.0;
        v[a] += push[a] * braking * this.ACCELERATION * this.scale * dt;
      } else {
        v[a] *= Math.exp(-dt / this.COAST);
      }
    }
    const fast = this.keys.has('ShiftLeft') || this.keys.has('ShiftRight');
    const top = this.TOP_SPEED * this.scale * (fast ? 2.5 : 1.0);
    const speed = Math.hypot(v[0], v[1], v[2]);
    if (speed > top) {
      const s = top / speed;
      v[0] *= s; v[1] *= s; v[2] *= s;
    }
    if (speed < 1e-4 * this.scale && !push[0] && !push[1] && !push[2]) {
      v[0] = v[1] = v[2] = 0;
      return;
    }
    const { f, right } = this.axes();
    this.eye[0] += (right[0] * v[0] + f[0] * v[1]) * dt;
    this.eye[1] += (right[1] * v[0] + f[1] * v[1] + v[2]) * dt;
    this.eye[2] += (right[2] * v[0] + f[2] * v[1]) * dt;
  }

  toDescriptor() {
    const f = this.forward();
    return {
      eye: [...this.eye],
      target: [
        this.eye[0] + f[0] * this.scale,
        this.eye[1] + f[1] * this.scale,
        this.eye[2] + f[2] * this.scale,
      ],
      up: [0, 1, 0],
      fovY: this.fov,
    };
  }
}

function showError(err) {
  const banner = document.getElementById('error-banner');
  const txt = document.getElementById('error-text');
  txt.textContent = err?.message || String(err);
  banner.classList.add('visible');
  console.error(err);
}

async function main() {
  const canvas = document.getElementById('viewport');
  const hud = document.getElementById('hud');
  const selScene = document.getElementById('sel-scene');
  const rowCornellCam = document.getElementById('row-cornell-cam');
  const selCornellCam = document.getElementById('sel-cornell-cam');
  const selView = document.getElementById('sel-view');
  const selTonemap = document.getElementById('sel-tonemap');
  const rngScale = document.getElementById('rng-scale');
  const rngExp = document.getElementById('rng-exp');
  const rngAtrous = document.getElementById('rng-atrous');
  const valScale = document.getElementById('val-scale');
  const valExp = document.getElementById('val-exp');
  const valAtrous = document.getElementById('val-atrous');
  const chkDenoise = document.getElementById('chk-denoise');
  const chkTaa = document.getElementById('chk-taa');
  const chkSharc = document.getElementById('chk-sharc');
  const chkConverge = document.getElementById('chk-converge');
  const chkRestir = document.getElementById('chk-restir');
  const chkAnimate = document.getElementById('chk-animate');
  const stFps = document.getElementById('st-fps');
  const stMs = document.getElementById('st-ms');
  const stRes = document.getElementById('st-res');
  const stStill = document.getElementById('st-still');
  const stTris = document.getElementById('st-tris');
  const stLights = document.getElementById('st-lights');
  const fileInput = document.getElementById('file-input');
  const dropOverlay = document.getElementById('drop-overlay');
  const loadingOverlay = document.getElementById('loading-overlay');
  const loadingTitle = document.getElementById('loading-title');
  const loadingBar = document.getElementById('loading-bar');
  const loadingDetail = document.getElementById('loading-detail');

  document.getElementById('btn-error-close').addEventListener('click', () => {
    document.getElementById('error-banner').classList.remove('visible');
  });

  const setProgress = (title, detail = '', frac = null) => {
    if (!title) {
      loadingOverlay.classList.remove('visible');
      return;
    }
    loadingOverlay.classList.add('visible');
    loadingTitle.textContent = title;
    loadingDetail.textContent = detail;
    loadingBar.style.width = frac !== null ? `${Math.round(Math.max(4, Math.min(100, frac * 100)))}%` : '50%';
  };

  async function refreshSceneDropdown(selectedId = null) {
    const cachedIds = await getCachedModelIds();
    const prev = selectedId || selScene.value;
    selScene.innerHTML = '';
    for (const m of MODELS) {
      const opt = document.createElement('option');
      opt.value = m.id;
      const badge = m.urls.length === 0 ? '' : (cachedIds.has(m.id) ? ' [cached]' : ' [download]');
      opt.textContent = `${m.key}: ${m.label}${badge}`;
      selScene.appendChild(opt);
    }
    if (prev) selScene.value = prev;
  }

  await refreshSceneDropdown('cornell');
  CORNELL_VIEWS.forEach((v) => {
    const opt = document.createElement('option');
    opt.value = v;
    opt.textContent = v;
    selCornellCam.appendChild(opt);
  });
  VIEW_NAMES.forEach((name, idx) => {
    const opt = document.createElement('option');
    opt.value = String(idx);
    opt.textContent = `${idx}: ${name}`;
    selView.appendChild(opt);
  });
  TONEMAP_NAMES.forEach((name, idx) => {
    const opt = document.createElement('option');
    opt.value = String(idx);
    opt.textContent = name;
    selTonemap.appendChild(opt);
  });

  const pt = await WebGPUPathTracer.create(canvas, './shaders');
  pt.settings.renderScale = 0.5;

  const cam = new FlyCamera();
  let currentScene = null;
  let currentSceneId = null;
  let currentStats = null;
  let cornellCamName = 'front';
  let animating = false;
  let animTime = 0;
  let loadingLock = false;

  const params = new URLSearchParams(window.location.search);
  if (params.has('scale')) {
    pt.settings.renderScale = Math.max(0.4, Math.min(1.0, parseFloat(params.get('scale')) || 0.5));
  }
  if (params.has('view')) {
    pt.settings.view = Math.max(0, Math.min(VIEW_NAMES.length - 1, parseInt(params.get('view'), 10) || 0));
  }
  if (params.has('camera') && CORNELL_VIEWS.includes(params.get('camera'))) {
    cornellCamName = params.get('camera');
  }
  if (params.get('hud') === '0') hud.classList.add('hidden');
  if (params.get('animate') === '1') animating = true;

  function syncUiFromSettings() {
    selView.value = String(pt.settings.view);
    selTonemap.value = String(pt.settings.tonemap);
    rngScale.value = String(pt.settings.renderScale);
    valScale.textContent = `${pt.settings.renderScale.toFixed(2)}x`;
    rngExp.value = String(pt.settings.exposure);
    valExp.textContent = pt.settings.exposure.toFixed(2);
    rngAtrous.value = String(pt.settings.atrousPasses);
    valAtrous.textContent = String(pt.settings.atrousPasses);
    chkDenoise.checked = pt.settings.denoise;
    chkTaa.checked = pt.settings.taa;
    chkSharc.checked = pt.settings.sharcEnabled;
    chkConverge.checked = pt.settings.converge;
    chkRestir.checked = pt.settings.restirEnabled;
    chkAnimate.checked = animating;
    if (currentScene?.cornellCameras) {
      rowCornellCam.classList.remove('hidden');
      selCornellCam.value = cornellCamName;
    } else {
      rowCornellCam.classList.add('hidden');
    }
  }

  function resizeViewport() {
    const dpr = Math.min(window.devicePixelRatio || 1, 1.5);
    const ow = Math.max(64, Math.round(window.innerWidth * dpr));
    const oh = Math.max(64, Math.round(window.innerHeight * dpr));
    pt.resize(ow, oh);
    stRes.textContent = `${pt.width}x${pt.height}`;
  }

  function applyScene(sceneDesc, id = null) {
    currentScene = sceneDesc;
    currentSceneId = id || sceneDesc.name;
    animTime = 0;

    setProgress(`Uploading ${sceneDesc.label || sceneDesc.name}`, 'Building SAH BVH & GPU buffers...', 0.92);
    currentStats = pt.loadScene(sceneDesc);

    const orb = (sceneDesc.cornellCameras && sceneDesc.cornellCameras[cornellCamName]) || sceneDesc.orbitCamera;
    cam.setOrbit(orb);
    pt.settings.nearClip = orb.distance * 0.01;
    pt.settings.farClip = pt.settings.nearClip * 1e4;

    if (id) refreshSceneDropdown(id);
    stTris.textContent = currentStats.triangles.toLocaleString();
    stLights.textContent = String(currentStats.triLights + (sceneDesc.lights?.lampOn ? 1 : 0));
    syncUiFromSettings();
    resizeViewport();
    setProgress(null);
  }

  async function selectScene(id) {
    if (loadingLock) return;
    const model = MODELS.find((m) => m.id === id) || MODELS[0];
    loadingLock = true;
    try {
      setProgress(`Loading ${model.label}`, 'Checking local browser cache...', 0.05);
      const desc = await loadModel(model, setProgress);
      applyScene(desc, model.id);
    } catch (e) {
      setProgress(null);
      showError(e);
    } finally {
      loadingLock = false;
    }
  }

  function setCornellCamera(name) {
    if (!currentScene?.cornellCameras?.[name]) return;
    cornellCamName = name;
    cam.setOrbit(currentScene.cornellCameras[name]);
    pt.settings.nearClip = cam.scale * 0.01;
    pt.settings.farClip = pt.settings.nearClip * 1e4;
    pt.resetHistory(false);
    syncUiFromSettings();
  }

  // Start with Cornell Box (2 spheres) by default!
  resizeViewport();
  const initialSceneId = params.get('scene') || 'cornell';
  await selectScene(initialSceneId);

  // UI listeners
  selScene.addEventListener('change', () => selectScene(selScene.value));
  selCornellCam.addEventListener('change', () => setCornellCamera(selCornellCam.value));
  selView.addEventListener('change', () => { pt.settings.view = parseInt(selView.value, 10); });
  selTonemap.addEventListener('change', () => { pt.settings.tonemap = parseInt(selTonemap.value, 10); });
  rngScale.addEventListener('input', () => {
    pt.settings.renderScale = parseFloat(rngScale.value);
    valScale.textContent = `${pt.settings.renderScale.toFixed(2)}x`;
    resizeViewport();
  });
  rngExp.addEventListener('input', () => {
    pt.settings.exposure = parseFloat(rngExp.value);
    valExp.textContent = pt.settings.exposure.toFixed(2);
  });
  rngAtrous.addEventListener('input', () => {
    pt.settings.atrousPasses = parseInt(rngAtrous.value, 10);
    valAtrous.textContent = String(pt.settings.atrousPasses);
  });
  chkDenoise.addEventListener('change', () => { pt.settings.denoise = chkDenoise.checked; pt.resetHistory(false); });
  chkTaa.addEventListener('change', () => { pt.settings.taa = chkTaa.checked; pt.resetHistory(false); });
  chkSharc.addEventListener('change', () => { pt.settings.sharcEnabled = chkSharc.checked; pt.resetHistory(true); });
  chkConverge.addEventListener('change', () => { pt.settings.converge = chkConverge.checked; pt.stillFrames = 0; });
  chkRestir.addEventListener('change', () => { pt.settings.restirEnabled = chkRestir.checked; pt.resetHistory(false); });
  chkAnimate.addEventListener('change', () => { animating = chkAnimate.checked; });

  document.getElementById('btn-reset').addEventListener('click', () => cam.reset());
  document.getElementById('btn-cache').addEventListener('click', async () => {
    await clearAssetCache();
    await refreshSceneDropdown(currentSceneId);
  });
  document.getElementById('hud-toggle-pill').addEventListener('click', () => hud.classList.toggle('hidden'));

  async function savePng() {
    const { width, height, data } = await pt.readPixels();
    const off = document.createElement('canvas');
    off.width = width;
    off.height = height;
    off.getContext('2d').putImageData(new ImageData(data, width, height), 0, 0);
    off.toBlob((blob) => {
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `tds_webgpu_${(currentSceneId || 'frame').replace(/\W+/g, '_')}.png`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    }, 'image/png');
  }
  document.getElementById('btn-png').addEventListener('click', savePng);

  async function handleFile(file) {
    if (loadingLock) return;
    loadingLock = true;
    try {
      setProgress(`Loading ${file.name}`, 'Reading archive...', 0.1);
      const { scene, modelId } = await loadDroppedFile(file, setProgress);
      applyScene(scene, modelId);
    } catch (e) {
      setProgress(null);
      showError(e);
    } finally {
      loadingLock = false;
    }
  }
  document.getElementById('btn-file').addEventListener('click', () => fileInput.click());
  fileInput.addEventListener('change', () => {
    if (fileInput.files?.[0]) handleFile(fileInput.files[0]);
    fileInput.value = '';
  });

  window.addEventListener('dragover', (e) => { e.preventDefault(); dropOverlay.classList.add('visible'); });
  window.addEventListener('dragleave', (e) => { if (e.relatedTarget === null) dropOverlay.classList.remove('visible'); });
  window.addEventListener('drop', (e) => {
    e.preventDefault();
    dropOverlay.classList.remove('visible');
    const file = e.dataTransfer?.files?.[0];
    if (file) handleFile(file);
  });

  let dragMode = 0;
  let lastX = 0, lastY = 0;
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());
  canvas.addEventListener('pointerdown', (e) => {
    canvas.setPointerCapture(e.pointerId);
    dragMode = (e.button === 2 || e.button === 1) ? 2 : 1;
    lastX = e.clientX;
    lastY = e.clientY;
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!dragMode) return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;
    if (dragMode === 1) cam.rotate(dx, dy);
    else cam.pan(dx, dy);
  });
  canvas.addEventListener('pointerup', () => { dragMode = 0; });
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    cam.dolly(e.deltaY < 0 ? 1 : -1);
  }, { passive: false });

  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
    cam.keys.add(e.code);
    if (e.code === 'KeyH') hud.classList.toggle('hidden');
    else if (e.code === 'KeyR') cam.reset();
    else if (e.code === 'KeyV') { pt.settings.denoise = !pt.settings.denoise; pt.resetHistory(false); syncUiFromSettings(); }
    else if (e.code === 'KeyY') { pt.settings.taa = !pt.settings.taa; pt.resetHistory(false); syncUiFromSettings(); }
    else if (e.code === 'KeyT') {
      const steps = [0.5, 0.75, 1.0];
      const next = steps.find((s) => s > pt.settings.renderScale + 0.01) || steps[0];
      pt.settings.renderScale = next;
      syncUiFromSettings();
      resizeViewport();
    } else if (e.code === 'KeyF' && currentScene?.cornellCameras) {
      const i = (CORNELL_VIEWS.indexOf(cornellCamName) + 1) % CORNELL_VIEWS.length;
      setCornellCamera(CORNELL_VIEWS[i]);
    } else if (e.code === 'Minus') {
      pt.settings.exposure = Math.max(0.1, pt.settings.exposure / 1.15);
      syncUiFromSettings();
    } else if (e.code === 'Equal') {
      pt.settings.exposure = Math.min(3.5, pt.settings.exposure * 1.15);
      syncUiFromSettings();
    } else if (e.code === 'KeyN' || e.code === 'KeyB') {
      const curIdx = Math.max(0, MODELS.findIndex((m) => m.id === currentSceneId));
      const delta = e.code === 'KeyN' ? 1 : -1;
      selectScene(MODELS[(curIdx + delta + MODELS.length) % MODELS.length].id);
    } else if (e.code === 'KeyP') savePng();
    else if (e.code === 'Space') { e.preventDefault(); animating = !animating; syncUiFromSettings(); }
    else if (e.code.startsWith('Digit')) {
      const m = MODELS.find((x) => x.key === e.code.slice(5));
      if (m) selectScene(m.id);
    }
  });
  window.addEventListener('keyup', (e) => cam.keys.delete(e.code));
  window.addEventListener('blur', () => cam.keys.clear());
  window.addEventListener('resize', resizeViewport);

  window.__ptDebug = {
    ready: true,
    pt,
    cam,
    getStats: () => ({
      scene: currentSceneId,
      frameIdx: pt.frameIdx,
      stillFrames: pt.stillFrames,
      width: pt.width,
      height: pt.height,
      outWidth: pt.outWidth,
      outHeight: pt.outHeight,
      gpuErrorCount: pt.gpuErrorCount,
      lastGpuError: pt.lastGpuError,
      ...currentStats,
    }),
    setScene: (id) => selectScene(id),
    setView: (v) => { pt.settings.view = v; syncUiFromSettings(); },
    setCornellCamera,
  };

  let prevTime = performance.now();
  let fpsAccum = 0;
  let fpsFrames = 0;

  function frame(now) {
    const dt = Math.min(0.1, Math.max(0.0001, (now - prevTime) * 0.001));
    prevTime = now;

    cam.step(dt);

    let sceneMoved = false;
    if (animating && currentScene?.animate) {
      animTime += dt;
      pt.updateInstances((insts) => currentScene.animate(insts, animTime));
      sceneMoved = true;
    }

    pt.render(cam.toDescriptor(), sceneMoved);

    fpsAccum += dt;
    fpsFrames++;
    if (fpsAccum >= 0.35) {
      const fps = fpsFrames / fpsAccum;
      const ms = 1000 / Math.max(fps, 1e-3);
      stFps.textContent = fps.toFixed(1);
      stMs.textContent = `${ms.toFixed(1)} ms`;
      stStill.textContent = String(pt.stillFrames);
      fpsAccum = 0;
      fpsFrames = 0;
    }

    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}

main().catch(showError);
