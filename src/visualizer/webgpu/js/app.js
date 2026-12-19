// Interactive 100% client-side WebGPU TinyPathTracer app matching
// python/examples/pathtracer_demo.py (loads original upstream URLs into IndexedDB cache,
// starts with the holiday still life (scene 0), runs statically on GitHub Pages).

import { WebGPUPathTracer, VIEW_NAMES, TONEMAP_NAMES } from './pathtracer.js?v=20261218-3';
import { clearAssetCache } from './asset_cache.js?v=20261218-3';
import { MODELS, CORNELL_VIEWS, loadModel, loadDroppedFile, getCachedModelIds } from './scenes.js?v=20261218-3';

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
  const selRes = document.getElementById('sel-res');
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

  const pt = await WebGPUPathTracer.create(canvas, './shaders', setProgress);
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
  // Phones and small touch screens show the panel as a bottom sheet (index.html), closed at start: the image first
  const sheetQuery = window.matchMedia('(max-width: 640px), (pointer: coarse) and (max-width: 1024px)');
  // The panel starts closed (?hud=1 opens it): the image first, the menu button (index.html) in its corner
  if (params.get('hud') !== '1') hud.classList.add('hidden');
  // the menu button fades out after IDLE_UI_SECONDS without input (index.html: body.idle)
  const IDLE_UI_SECONDS = 3;
  let idleUiTimer = 0;
  const uiActive = () => {
    document.body.classList.remove('idle');
    clearTimeout(idleUiTimer);
    idleUiTimer = setTimeout(() => document.body.classList.add('idle'), IDLE_UI_SECONDS * 1000);
  };
  for (const ev of ['pointermove', 'pointerdown', 'keydown', 'wheel']) {
    window.addEventListener(ev, uiActive, { capture: true, passive: true });
  }
  uiActive();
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

  // Resolution: the output's pixels per CSS pixel (the panel's Resolution, kept between visits; ?dpr= sets it).
  // Auto starts at most 1.5 on desktops and 1 on phones, whose screens have 3 (an iPhone's 1170x2532 would be 9
  // times the pixels of its 390x844 CSS pixels), and lowers it while frames take long (see adaptResolution).
  const touchPhone = window.matchMedia('(pointer: coarse)').matches && sheetQuery.matches;
  const autoMax = touchPhone ? 1.0 : Math.min(window.devicePixelRatio || 1, 1.5);
  const AUTO_MIN = 0.35;
  const RES_CHOICES = [2, 1.5, 1, 0.75, 0.5, 0.35].filter((r) => r <= Math.max(1, window.devicePixelRatio || 1));
  const dprParam = parseFloat(params.get('dpr'));
  let resChoice = Number.isFinite(dprParam) ? String(Math.max(0.25, Math.min(3, dprParam))) : 'auto';
  try { if (!Number.isFinite(dprParam)) resChoice = localStorage.getItem('tds_resolution') || 'auto'; } catch {}
  let autoDpr = autoMax;
  const currentDpr = () => (resChoice === 'auto' ? autoDpr : parseFloat(resChoice));
  function fillResolutionMenu() {
    const cw = window.innerWidth, ch = window.innerHeight;
    const size = (r) => `${Math.round(cw * r)}x${Math.round(ch * r)}`;
    selRes.innerHTML = '';
    const auto = document.createElement('option');
    auto.value = 'auto';
    auto.textContent = `Auto (${size(autoDpr)})`;
    selRes.appendChild(auto);
    for (const r of RES_CHOICES) {
      const opt = document.createElement('option');
      opt.value = String(r);
      opt.textContent = `${Math.round(r * 100)}% (${size(r)})`;
      selRes.appendChild(opt);
    }
    if (![...selRes.options].some((o) => o.value === resChoice)) {
      const opt = document.createElement('option');
      opt.value = resChoice;
      opt.textContent = `${Math.round(parseFloat(resChoice) * 100)}% (${size(parseFloat(resChoice))})`;
      selRes.appendChild(opt);
    }
    selRes.value = resChoice;
  }
  function resizeViewport() {
    const dpr = currentDpr();
    const ow = Math.max(64, Math.round(window.innerWidth * dpr));
    const oh = Math.max(64, Math.round(window.innerHeight * dpr));
    pt.resize(ow, oh);
    stRes.textContent = `${pt.width}x${pt.height}`;
    fillResolutionMenu();
  }
  selRes.addEventListener('change', () => {
    resChoice = selRes.value;
    try { localStorage.setItem('tds_resolution', resChoice); } catch {}
    if (resChoice === 'auto') { autoDpr = autoMax; resizeViewport(); calibrateResolution(); }
    else { calib = null; resizeViewport(); }
  });

  // Auto: the quality is chosen from a measurement at startup, on the opening scene, in rounds of
  // at least MEASURE_SECONDS: after WARMUP frames, each frame waits for the GPU to finish the one before
  // (onSubmittedWorkDone), so its time is the GPU's, not the display's refresh rate. From the median time, the
  // best resolution and trace scale whose predicted time fits the frame budget are chosen (the cost goes with the
  // pixels: the resolution squared times the traced fraction squared, plus the post-processing at the output's
  // resolution), and timed in turn: kept if they fit (10% over at most), else the next cheaper ones are tried, for
  // at most MAX_ROUNDS. The choice is kept for this GPU between visits ("Re-measure performance" times it again);
  // the Resolution menu and the Scale slider override it, as do ?dpr= and ?scale=.
  const WARMUP = 20;
  const MEASURE_FRAMES = 24;
  const MEASURE_SECONDS = 1.5;
  const MAX_ROUNDS = 3;
  // the GPU's time a frame: on desktops well under a 60 Hz display's 16.7 ms (60 FPS, with room for the browser's
  // compositing), on phones about 30-50 FPS (heat, battery)
  const BUDGET_MS = touchPhone ? 20 : 11;
  const autoTop = touchPhone ? 1.0 : Math.min(Math.max(1, window.devicePixelRatio || 1), 2);
  const toast = document.getElementById('toast');
  let toastTimer = 0;
  const showToast = (text, seconds = 0) => {
    toast.textContent = text;
    toast.classList.add('visible');
    clearTimeout(toastTimer);
    if (seconds > 0) toastTimer = setTimeout(() => toast.classList.remove('visible'), seconds * 1000);
  };
  const qualityText = (d, sc) => `resolution ${Math.round(d * 100)}% \u00b7 trace ${sc.toFixed(2)}x`;
  let calib = null;
  // the choice for each scene (their costs differ a lot: the Cornell box, the Bistro), kept for this GPU (and kind
  // of screen) between visits: each scene is timed the first time it shows, not at every visit
  const perfKey = (sceneId = currentSceneId) => {
    const i = pt.adapter?.info || {};
    const revision = MODELS.find(m => m.id === sceneId)?.revision;
    const sceneKey = revision ? `${sceneId}@${revision}` : sceneId;
    return `tds_perf_v2|${sceneKey}|${i.vendor}|${i.architecture}|${i.device}|${i.description}|` +
      (touchPhone ? 'phone' : autoTop);
  };
  function applyQuality(d, sc) {
    autoDpr = d;
    if (!params.has('scale')) pt.settings.renderScale = sc;
    syncUiFromSettings();
    resizeViewport();
  }
  function startMeasure(round) {
    calib = { skip: WARMUP, samples: [], pending: false, dpr: autoDpr, scale: pt.settings.renderScale, round,
      start: 0 };
  }
  function calibrateResolution(force = false) {
    if (calib && !force) {      // a scene loaded while measuring: that round again, on it
      startMeasure(calib.round);
      return;
    }
    if (resChoice !== 'auto') { calib = null; return; }
    if (!force) {
      try {
        const kept = JSON.parse(localStorage.getItem(perfKey()) || 'null');
        if (kept && kept.d > 0 && kept.sc > 0) {
          console.log(`[TinyPathTracer] ${currentSceneId}: quality measured before: ${qualityText(kept.d, kept.sc)}`);
          applyQuality(kept.d, kept.sc);
          return;
        }
      } catch {}
    }
    showToast('Measuring performance...');
    startMeasure(0);
  }
  function measureFrame() {
    // after the frame is submitted: time it on the GPU (frames wait meanwhile, see frame())
    if (!calib) return;
    if (calib.skip > 0) { calib.skip--; return; }
    if (!calib.start) calib.start = performance.now();
    const t0 = performance.now();
    const c = calib;
    c.pending = true;
    pt.device.queue.onSubmittedWorkDone().then(() => {
      if (calib !== c) return;
      c.samples.push(performance.now() - t0);
      c.pending = false;
      if (c.samples.length >= MEASURE_FRAMES && performance.now() - c.start >= MEASURE_SECONDS * 1000) {
        finishMeasure();
      }
    });
  }
  function acceptQuality(d, sc, ms) {
    console.log(`[TinyPathTracer] auto quality: ${qualityText(d, sc)} (${ms.toFixed(2)} ms a frame on the GPU)`);
    try { localStorage.setItem(perfKey(), JSON.stringify({ d, sc, ms })); } catch {}
    const label = MODELS.find((m) => m.id === currentSceneId)?.label || currentSceneId;
    showToast(`${label}: ${Math.round(d * 100)}% \u00b7 trace ${sc.toFixed(2)}x for this GPU (${ms.toFixed(1)} ms). ` +
      'Change it in the \u2630 menu.', 5);
  }
  function finishMeasure() {
    const { samples, dpr: d0, scale: s0, round } = calib;
    calib = null;
    samples.sort((a, b) => a - b);
    const ms = samples[samples.length >> 1];
    const cost = (d, sc) => d * d * (0.3 + sc * sc);
    console.log(`[TinyPathTracer] round ${round}: ${ms.toFixed(2)} ms a frame on the GPU at ${qualityText(d0, s0)}`);
    if (round > 0 && (ms <= BUDGET_MS * 1.1 || round >= MAX_ROUNDS)) {
      acceptQuality(d0, s0, ms);     // checked: it fits (or the last try)
      return;
    }
    const fixedScale = params.has('scale');
    const scales = fixedScale ? [s0] : [0.5, 0.75, 1.0];
    const dprs = [...new Set([AUTO_MIN, 0.5, 0.75, 1, 1.25, 1.5, 2, autoTop])].filter((d) => d <= autoTop + 1e-6);
    let best = null;
    let cheapest = null;
    for (const d of dprs) {
      for (const sc of scales) {
        // after the first round, only cheaper ones than those just timed (which did not fit)
        if (round > 0 && cost(d, sc) >= cost(d0, s0) - 1e-9) continue;
        const predicted = (ms * cost(d, sc)) / cost(d0, s0);
        const quality = (d * sc) ** 2 + d * 1e-3;    // traced pixels first, then the output's
        if (!cheapest || cost(d, sc) < cost(cheapest.d, cheapest.sc)) cheapest = { d, sc };
        if (predicted <= BUDGET_MS && (!best || quality > best.quality)) best = { d, sc, quality };
      }
    }
    best = best || cheapest;
    if (!best || (best.d === d0 && best.sc === s0)) {
      acceptQuality(d0, s0, ms);     // what was timed fits best
      return;
    }
    applyQuality(best.d, best.sc);
    showToast(`Measuring performance: trying ${qualityText(best.d, best.sc)}...`);
    startMeasure(round + 1);
  }

  function applyScene(sceneDesc, id = null) {
    currentScene = sceneDesc;
    currentSceneId = id || sceneDesc.name;
    animTime = 0;

    setProgress(`Uploading ${sceneDesc.label || sceneDesc.name}`, 'Building SAH BVH & GPU buffers...', 0.92);
    currentStats = pt.loadScene(sceneDesc);
    // One glossy sample converges over time on phones. Bound long glass/metal
    // chains for the holiday scene, while keeping other scenes' settings intact.
    pt.settings.coatSamples = sceneDesc.settings?.coatSamples ?? 2;
    if (touchPhone && currentSceneId === 'holiday') {
      pt.settings.coatSamples = 1;
      pt.settings.specBounces = Math.min(pt.settings.specBounces, 8);
    }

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
    calibrateResolution();
  }

  let loadingSceneId = null;   // (the scene being loaded: the edge buttons step on from it)
  async function selectScene(id) {
    if (loadingLock) return;
    const model = MODELS.find((m) => m.id === id || m.key === id) || MODELS[0];
    loadingLock = true;
    loadingSceneId = model.id;
    try {
      setProgress(`Loading ${model.label}`, 'Checking local browser cache...', 0.05);
      const desc = await loadModel(model, setProgress);
      applyScene(desc, model.id);
    } catch (e) {
      setProgress(null);
      showError(e);
    } finally {
      loadingLock = false;
      loadingSceneId = null;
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

  // Open the holiday still life (scene 0) unless a scene was requested in the URL.
  resizeViewport();
  const initialSceneId = params.get('scene') || 'holiday';
  await selectScene(initialSceneId);

  // UI listeners
  selScene.addEventListener('change', () => selectScene(selScene.value));
  selCornellCam.addEventListener('change', () => setCornellCamera(selCornellCam.value));
  selView.addEventListener('change', () => { pt.settings.view = parseInt(selView.value, 10); });
  selTonemap.addEventListener('change', () => { pt.settings.tonemap = parseInt(selTonemap.value, 10); });
  rngScale.addEventListener('input', () => {
    if (calib) { calib = null; toast.classList.remove('visible'); }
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
  document.getElementById('btn-measure').addEventListener('click', () => {
    // from the defaults (Auto), timed again; the choice replaces the kept one
    resChoice = 'auto';
    try { localStorage.setItem('tds_resolution', 'auto'); } catch {}
    autoDpr = autoMax;
    if (!params.has('scale')) pt.settings.renderScale = 0.5;
    syncUiFromSettings();
    resizeViewport();
    calibrateResolution(true);
    if (sheetQuery.matches) setHud(false);    // (the image, unobstructed, while it measures)
  });
  document.getElementById('btn-cache').addEventListener('click', async () => {
    await clearAssetCache();
    await refreshSceneDropdown(currentSceneId);
  });
  const setHud = (open) => {
    hud.style.transform = '';
    hud.classList.toggle('hidden', !open);
  };
  document.getElementById('hud-toggle-pill').addEventListener('click', () => setHud(true));
  document.getElementById('hud-close').addEventListener('click', () => setHud(false));

  // Swipe the sheet down by its grabber or header to close it (as iOS sheets): it follows the finger and closes
  // past a third of its height or on a quick flick, else springs back.
  let sheetDrag = null;
  const sheetHandles = [hud.querySelector('.hud-grabber'), hud.querySelector('.hud-header')];
  for (const el of sheetHandles) {
    el.addEventListener('pointerdown', (e) => {
      if (!sheetQuery.matches || e.target.closest('button')) return;
      sheetDrag = { id: e.pointerId, y0: e.clientY, t0: performance.now(), dy: 0 };
      el.setPointerCapture(e.pointerId);
      hud.classList.add('dragging');
    });
    el.addEventListener('pointermove', (e) => {
      if (!sheetDrag || e.pointerId !== sheetDrag.id) return;
      sheetDrag.dy = Math.max(0, e.clientY - sheetDrag.y0);
      hud.style.transform = `translateY(${sheetDrag.dy}px)`;
    });
    const end = (e) => {
      if (!sheetDrag || e.pointerId !== sheetDrag.id) return;
      const { dy, t0 } = sheetDrag;
      sheetDrag = null;
      hud.classList.remove('dragging');
      const flick = dy / Math.max(1, performance.now() - t0) > 0.5;   // px per ms
      if (dy > hud.offsetHeight / 3 || (flick && dy > 24)) {
        hud.style.transform = `translateY(${hud.offsetHeight}px)`;
        setTimeout(() => setHud(false), 200);
      } else {
        hud.style.transform = '';
      }
    };
    el.addEventListener('pointerup', end);
    el.addEventListener('pointercancel', end);
  }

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

  // Mouse: left-drag looks around, right- or middle-drag pans. Touch: one finger looks around, two fingers pan
  // (their midpoint) and pinch to move forward or back. A tap (no drag) on the image closes the bottom sheet.
  let dragMode = 0;
  let lastX = 0, lastY = 0;
  const touches = new Map();   // pointerId -> {x, y}
  let pinch = null;            // {mx, my, dist} of the two fingers
  let tap = null;
  const twoFingers = () => {
    const [a, b] = [...touches.values()];
    return { mx: (a.x + b.x) / 2, my: (a.y + b.y) / 2, dist: Math.hypot(a.x - b.x, a.y - b.y) };
  };
  canvas.addEventListener('contextmenu', (e) => e.preventDefault());
  canvas.addEventListener('pointerdown', (e) => {
    canvas.setPointerCapture(e.pointerId);
    tap = touches.size === 0 ? { x: e.clientX, y: e.clientY, t: performance.now() } : null;
    if (e.pointerType === 'touch') {
      touches.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (touches.size === 2) pinch = twoFingers();
    }
    dragMode = (e.button === 2 || e.button === 1) ? 2 : 1;
    lastX = e.clientX;
    lastY = e.clientY;
  });
  canvas.addEventListener('pointermove', (e) => {
    if (tap && Math.hypot(e.clientX - tap.x, e.clientY - tap.y) > 8) tap = null;
    if (e.pointerType === 'touch' && touches.has(e.pointerId)) {
      touches.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (touches.size >= 2) {
        if (!pinch) pinch = twoFingers();
        const now = twoFingers();
        cam.pan(now.mx - pinch.mx, now.my - pinch.my);
        cam.dolly((now.dist - pinch.dist) / 40);
        pinch = now;
        return;
      }
    }
    if (!dragMode) return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;
    if (dragMode === 1) cam.rotate(dx, dy);
    else cam.pan(dx, dy);
  });
  const pointerEnd = (e) => {
    const wasTap = tap && e.type === 'pointerup' && performance.now() - tap.t < 350 && touches.size <= 1;
    tap = null;
    touches.delete(e.pointerId);
    pinch = touches.size >= 2 ? twoFingers() : null;
    if (touches.size === 1) {
      // the finger left on the screen looks around from where it is (no jump)
      const [rest] = touches.values();
      lastX = rest.x;
      lastY = rest.y;
      dragMode = 1;
    } else {
      dragMode = 0;
    }
    if (wasTap && sheetQuery.matches && !hud.classList.contains('hidden')) setHud(false);
    if (wasTap && e.pointerType !== 'mouse') {
      // a double tap resets the view (as a double click, below)
      const now = performance.now();
      if (lastTap && now - lastTap.t < 300 && Math.hypot(e.clientX - lastTap.x, e.clientY - lastTap.y) < 30) {
        cam.reset();
        lastTap = null;
      } else {
        lastTap = { t: now, x: e.clientX, y: e.clientY };
      }
    }
  };
  let lastTap = null;
  canvas.addEventListener('dblclick', () => cam.reset());
  canvas.addEventListener('pointerup', pointerEnd);
  canvas.addEventListener('pointercancel', pointerEnd);
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    cam.dolly(e.deltaY < 0 ? 1 : -1);
  }, { passive: false });

  // The next or previous scene (the edge buttons, N / B), named in a note. One that must be downloaded first
  // (not cached) says so and loads at a second press within 5 s, not at once: an accidental press on a phone would
  // otherwise start a large download.
  let pendingDownload = null;
  async function stepScene(delta) {
    if (loadingLock) return;    // (a scene is loading: one step at a time)
    const cur = Math.max(0, MODELS.findIndex((m) => m.id === (loadingSceneId || currentSceneId)));
    const m = MODELS[(cur + delta + MODELS.length) % MODELS.length];
    if (m.urls.length > 0) {
      const cached = await getCachedModelIds();
      const again = pendingDownload && pendingDownload.id === m.id && performance.now() - pendingDownload.t < 5000;
      if (!cached.has(m.id) && !again) {
        pendingDownload = { id: m.id, t: performance.now() };
        showToast(`${m.key}: ${m.label} needs a download: press ${delta > 0 ? '\u203a' : '\u2039'} again to load it`, 5);
        return;
      }
    }
    pendingDownload = null;
    showToast(`${m.key}: ${m.label}`, 2);
    selectScene(m.id);
  }
  document.getElementById('scene-prev').addEventListener('click', () => stepScene(-1));
  document.getElementById('scene-next').addEventListener('click', () => stepScene(1));

  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
    cam.keys.add(e.code);
    if (e.code === 'KeyH') setHud(hud.classList.contains('hidden'));
    else if (e.code === 'Escape') setHud(false);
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
      stepScene(e.code === 'KeyN' ? 1 : -1);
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

  // Idling: once the view has been still for PAUSE_STILL_FRAMES frames (the image has converged), nothing is
  // traced: the canvas keeps its last image and the GPU is left alone (as pathtracer_demo.py's --idle), until the
  // camera moves or there is input (a key, a click, a setting, the window's size). Tracing on would keep the GPU
  // busy for nothing, and on the GPU that drives the display that makes the whole desktop sluggish.
  const PAUSE_STILL_FRAMES = 384;
  let wakeFrames = 8;
  let lastView = '';
  const wake = () => { wakeFrames = 8; };
  for (const ev of ['pointerdown', 'wheel', 'keydown', 'input', 'change', 'resize']) {
    window.addEventListener(ev, wake, { capture: true, passive: true });
  }
  let paused = false;

  function frame(now) {
    const rawDt = Math.max(0.0001, (now - prevTime) * 0.001);
    const dt = Math.min(0.1, rawDt);
    prevTime = now;

    cam.step(dt);

    let sceneMoved = false;
    if (animating && currentScene?.animate) {
      animTime += dt;
      pt.updateInstances((insts) => currentScene.animate(insts, animTime));
      sceneMoved = true;
    }

    const desc = cam.toDescriptor();
    // A scene's field of view is vertical, for landscape windows: in portrait (a phone held upright) it goes to the
    // width instead, so that the scene fits across (else an iPhone's 390x844 shows a narrow slice of it)
    const aspect = canvas.clientWidth / Math.max(1, canvas.clientHeight);
    if (aspect < 1) {
      const half = (desc.fovY * Math.PI) / 360;
      desc.fovY = Math.min(110, (360 / Math.PI) * Math.atan(Math.tan(half) / aspect));
    }
    const view = JSON.stringify(desc);
    const moved = view !== lastView || sceneMoved;
    lastView = view;
    if (moved) wakeFrames = Math.max(wakeFrames, 1);
    paused = !moved && wakeFrames === 0 && pt.stillFrames >= PAUSE_STILL_FRAMES && !calib;
    if (paused) {
      stFps.textContent = 'idle';
      stMs.textContent = '--';
      fpsAccum = 0;
      fpsFrames = 0;
      requestAnimationFrame(frame);
      return;
    }
    if (calib?.pending) {    // measuring: the frame before is still on the GPU
      requestAnimationFrame(frame);
      return;
    }
    if (wakeFrames > 0) wakeFrames--;
    pt.render(desc, sceneMoved);
    measureFrame();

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
