# TDS Path Tracer — WebGPU (Static / GitHub Pages Ready)

A 100% client-side **WebGPU + WGSL compute shader** port of the Tiny Differentiable Simulator (TDS) Path Tracer (`src/visualizer/cuda/`, `src/visualizer/metal/`, `python/examples/pathtracer_demo.py`, and `python/examples/pathtracer_chess.py`) for **Chrome** (113+) and **Safari** (18+).

## How Asset Loading & Caching Works
- **Zero backend / zero build step:** ZIP extraction (`DecompressionStream('deflate-raw')`), Wavefront OBJ/MTL parsing, glTF/GLB parsing, PNG/JPG decoding (`createImageBitmap`), and OpenEXR HDR decoding (`DecompressionStream('deflate')`) all run 100% in browser JavaScript.
- **Original URLs + IndexedDB local cache:** Scenes download directly from the exact URLs in `python/examples/pathtracer_demo.py` and are cached permanently in browser **IndexedDB** (`tds-pathtracer-cache-v1`) so subsequent visits load instantly:
  1. `cornell` (**default**) — `https://casual-effects.com/g3d/data10/common/model/CornellBox/CornellBox.zip` (`CornellBox-Sphere.obj`, 2 spheres)
  2. `hotel` — procedural Hotel Lobby (`build_atrium(hotel=True)`)
  3. `sponza` — `https://casual-effects.com/g3d/data10/common/model/crytek_sponza/sponza.zip`
  4. `mori_knob` — `https://casual-effects.com/g3d/data10/common/model/mori_knob/mori_knob.zip`
  5. `fireplace_room` — `https://casual-effects.com/g3d/data10/research/model/fireplace_room/fireplace_room.zip`
  6. `living_room` — `https://casual-effects.com/g3d/data10/research/model/living_room/living_room.zip`
  7. `cornell2026` — `https://boksajak.github.io/files/cornell_box_2026/` (`Cornell_Box_2026_Slatted_Pendant.gltf` + `Cornell_Striped_Studio_4K.exr`, supports direct CORS on `github.io`)
  8. `atrium` — procedural Marble Atrium (`build_atrium(hotel=False)`)
  9. `chess` — procedural Chess Set (`pathtracer_chess.py`)

## Hosting on GitHub Pages (`github.io`)
Simply publish `src/visualizer/webgpu/` as a static site on GitHub Pages (no build step, no server).

> **CORS note for `casual-effects.com`:**
> - `https://boksajak.github.io/files/cornell_box_2026/...` sends `Access-Control-Allow-Origin: *`, so **Cornell Box 2026** loads directly from its original URL on any `github.io` site.
> - `https://casual-effects.com/g3d/data10/...` currently does **not** send an `Access-Control-Allow-Origin` header, so browsers on `github.io` block direct cross-origin `fetch()` to `casual-effects.com`.
> - Workarounds built in:
>   1. Pass `?proxy=https://your-cors-proxy/?url=` (e.g. a small Cloudflare Worker) to proxy `casual-effects.com` with CORS headers.
>   2. Drag-and-drop any downloaded `.zip` (e.g. `CornellBox.zip`) onto the page — it is cached in IndexedDB under its original URL for future visits.
>   3. For local development, run `python3 src/visualizer/webgpu/serve.py` (stdlib-only CORS proxy).

## Local Development
```bash
python3 src/visualizer/webgpu/serve.py --port 8765
```
Open **http://127.0.0.1:8765/** in Chrome or Safari.

## Controls (matching `pathtracer_demo.py`)
| Input | Action |
|---|---|
| `W / A / S / D / Q / E` | Fly camera (`Shift` fast) |
| Left-drag / Right-drag / Wheel | Look / Pan / Dolly |
| `1` – `9`, `N` / `B` | Switch scene |
| `F` | Cycle Cornell 2026 cameras (`front`, `wide`, `detail`, `caustics`) |
| `V` / `Y` / `T` | Denoiser / TAA / Trace scale (`0.5` / `0.75` / `1.0`) |
| `-` / `=` | Exposure down / up |
| `P` / `R` / `H` | Save PNG / Reset camera / Toggle panel |
