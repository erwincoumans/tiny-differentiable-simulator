// Browser-local IndexedDB cache and streaming URL fetcher for TinyPathTracer WebGPU.
// Downloads original scene archives/assets directly from their upstream URLs
// (casual-effects.com, boksajak.github.io) and caches them locally in IndexedDB
// so GitHub Pages (github.io) hosting works with zero backend.

const DB_NAME = 'tds-pathtracer-cache-v1';
const STORE_NAME = 'assets';

function openCacheDb() {
  return new Promise((resolve, reject) => {
    const req = indexedDB.open(DB_NAME, 1);
    req.onupgradeneeded = () => {
      const db = req.result;
      if (!db.objectStoreNames.contains(STORE_NAME)) {
        db.createObjectStore(STORE_NAME);
      }
    };
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error);
  });
}

export async function getCachedAsset(url) {
  try {
    const db = await openCacheDb();
    return await new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readonly');
      const req = tx.objectStore(STORE_NAME).get(url);
      req.onsuccess = () => resolve(req.result || null);
      req.onerror = () => reject(req.error);
    });
  } catch {
    return null;
  }
}

export async function putCachedAsset(url, arrayBuffer) {
  try {
    const db = await openCacheDb();
    await new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readwrite');
      tx.objectStore(STORE_NAME).put(arrayBuffer, url);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
    });
  } catch (e) {
    console.warn('[cache] Could not store asset in IndexedDB:', e);
  }
}

export async function listCachedUrls() {
  try {
    const db = await openCacheDb();
    return await new Promise((resolve, reject) => {
      const tx = db.transaction(STORE_NAME, 'readonly');
      const req = tx.objectStore(STORE_NAME).getAllKeys();
      req.onsuccess = () => resolve(new Set(req.result || []));
      req.onerror = () => reject(req.error);
    });
  } catch {
    return new Set();
  }
}

export async function clearAssetCache() {
  const db = await openCacheDb();
  await new Promise((resolve, reject) => {
    const tx = db.transaction(STORE_NAME, 'readwrite');
    tx.objectStore(STORE_NAME).clear();
    tx.oncomplete = () => resolve();
    tx.onerror = () => reject(tx.error);
  });
}

async function fetchWithProgress(fetchUrl, label, onProgress) {
  const resp = await fetch(fetchUrl);
  if (!resp.ok) {
    throw new Error(`HTTP ${resp.status} ${resp.statusText} for ${fetchUrl}`);
  }
  const total = parseInt(resp.headers.get('content-length') || '0', 10);
  if (!resp.body || !resp.body.getReader) {
    const buf = await resp.arrayBuffer();
    if (onProgress) onProgress(label, `${(buf.byteLength / 1e6).toFixed(1)} MB`, 1);
    return buf;
  }
  const reader = resp.body.getReader();
  const chunks = [];
  let got = 0;
  let lastUi = 0;
  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    got += value.byteLength;
    const now = performance.now();
    if (onProgress && (now - lastUi > 60 || (total > 0 && got >= total))) {
      lastUi = now;
      if (total > 0) {
        const frac = Math.min(1, got / total);
        onProgress(label, `${(got / 1e6).toFixed(1)} / ${(total / 1e6).toFixed(1)} MB (${Math.round(frac * 100)}%)`, frac);
      } else {
        onProgress(label, `${(got / 1e6).toFixed(1)} MB`, null);
      }
    }
  }
  const out = new Uint8Array(got);
  let off = 0;
  for (const c of chunks) {
    out.set(c, off);
    off += c.byteLength;
  }
  return out.buffer;
}

function getConfiguredCorsProxy() {
  const params = new URLSearchParams(window.location.search);
  const q = params.get('proxy') || params.get('corsProxy');
  if (q !== null) return q;
  try {
    return localStorage.getItem('tds_cors_proxy') || '';
  } catch {
    return '';
  }
}

export function setConfiguredCorsProxy(prefix) {
  try {
    if (prefix) localStorage.setItem('tds_cors_proxy', prefix);
    else localStorage.removeItem('tds_cors_proxy');
  } catch {
    // ignore
  }
}

/**
 * Fetches an asset from its original URL, checking local IndexedDB cache first
 * and caching the downloaded bytes in IndexedDB for future sessions.
 *
 * Strategy:
 *  1. IndexedDB cache hit -> instant return
 *  2. Direct fetch(url) -> works directly on github.io for CORS-enabled hosts (e.g. boksajak.github.io)
 *  3. Optional configured CORS proxy (?proxy=... or localStorage)
 *  4. Localhost dev proxy (/proxy?url=...) when running locally via serve.py
 */
export async function fetchCachedAsset(url, label = 'Downloading', onProgress = null) {
  const cached = await getCachedAsset(url);
  if (cached) {
    if (onProgress) onProgress(label, `Loaded from local browser cache (${(cached.byteLength / 1e6).toFixed(1)} MB)`, 1);
    return cached;
  }

  const isLocal = window.location.hostname === '127.0.0.1' || window.location.hostname === 'localhost';
  const proxyPrefix = getConfiguredCorsProxy();

  const attempts = [];
  // Try direct original URL first (works natively for boksajak.github.io and any CORS-enabled host)
  attempts.push({ fetchUrl: url, desc: 'direct' });
  if (proxyPrefix) {
    const proxied = proxyPrefix.includes('{url}')
      ? proxyPrefix.replace('{url}', encodeURIComponent(url))
      : `${proxyPrefix}${encodeURIComponent(url)}`;
    attempts.push({ fetchUrl: proxied, desc: 'configured proxy' });
  }
  if (isLocal) {
    attempts.push({ fetchUrl: `/proxy?url=${encodeURIComponent(url)}`, desc: 'local dev proxy' });
  }

  let lastErr = null;
  for (const att of attempts) {
    try {
      if (onProgress) onProgress(label, `Fetching ${url.split('/').pop()} (${att.desc})...`, 0.02);
      const buf = await fetchWithProgress(att.fetchUrl, label, onProgress);
      await putCachedAsset(url, buf);
      return buf;
    } catch (e) {
      lastErr = e;
    }
  }

  const corsHint =
    `Browser CORS blocked direct download from:\n  ${url}\n\n` +
    `(casual-effects.com does not send an Access-Control-Allow-Origin header.)\n\n` +
    `Options:\n` +
    `  1. Download the file once in your browser and drag-and-drop it onto this page (it will be cached locally in IndexedDB).\n` +
    `  2. Pass ?proxy=https://your-cors-proxy/?url= in the URL.\n` +
    `  3. When testing locally, run: python3 src/visualizer/webgpu/serve.py`;
  throw new Error(`${corsHint}\n\nUnderlying error: ${lastErr?.message || lastErr}`);
}
