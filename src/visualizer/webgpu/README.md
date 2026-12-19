# TDS Path Tracer — WebGPU (Static / GitHub Pages Ready)

A 100% client-side **WebGPU + WGSL compute shader** port of the Tiny Differentiable Simulator (TDS) Path Tracer (`src/visualizer/cuda/`, `src/visualizer/metal/`, `python/examples/pathtracer_demo.py`, and `python/examples/pathtracer_chess.py`) for **Chrome** (113+) and **Safari** (18+).

## How Asset Loading & Caching Works
- **Zero backend / zero build step:** ZIP extraction (`DecompressionStream('deflate-raw')`), Wavefront OBJ/MTL parsing, glTF/GLB parsing, PNG/JPG decoding (`createImageBitmap`), and OpenEXR HDR decoding (`DecompressionStream('deflate')`) all run 100% in browser JavaScript.
- **Original URLs + IndexedDB local cache:** Scenes download directly from the exact URLs in `python/examples/pathtracer_demo.py` and are cached permanently in browser **IndexedDB** (`tds-pathtracer-cache-v1`) so subsequent visits load instantly:
  0. `holiday` (**default; key 0**) — bundled `assets/holiday/holiday.gltf?v=2`, shared with the native viewer
  1. `cornell` — `https://casual-effects.com/g3d/data10/common/model/CornellBox/CornellBox.zip` (`CornellBox-Sphere.obj`, 2 spheres)
  2. `hotel` — procedural Hotel Lobby (`build_atrium(hotel=True)`)
  3. `sponza` — `https://casual-effects.com/g3d/data10/common/model/crytek_sponza/sponza.zip`
  4. `mori_knob` — `https://casual-effects.com/g3d/data10/common/model/mori_knob/mori_knob.zip`
  5. `fireplace_room` — `https://casual-effects.com/g3d/data10/research/model/fireplace_room/fireplace_room.zip`
  6. `living_room` — `https://casual-effects.com/g3d/data10/research/model/living_room/living_room.zip`
  7. `cornell2026` — `https://boksajak.github.io/files/cornell_box_2026/` (`Cornell_Box_2026_Slatted_Pendant.gltf` + `Cornell_Striped_Studio_4K.exr`, supports direct CORS on `github.io`)
  8. `atrium` — procedural Marble Atrium (`build_atrium(hotel=False)`)
  9. `chess` — procedural Chess Set (`pathtracer_chess.py`)

The holiday scene opens first, followed by Cornell Box. It uses 85,624 triangles and 6,027 emissive
triangles; phones use one glossy coat sample and eight specular bounces. Its asset and the app's entire
JavaScript module graph have versioned URLs to avoid stale scene menus and geometry.

Regenerate it from the repository root with `python python/examples/pathtracer_holiday.py --build`.
The builder updates both `python/examples/assets/holiday/holiday.gltf` (packaged for offline native
rendering) and `src/visualizer/webgpu/assets/holiday/holiday.gltf` (static hosting). Bunny and font
attribution and licenses are included alongside both assets.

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
| `0`, `1` – `9`, `N` / `B` | Switch scene (`0`: holiday, `1`: Cornell) |
| `F` | Cycle Cornell 2026 cameras (`front`, `wide`, `detail`, `caustics`) |
| `V` / `Y` / `T` | Denoiser / TAA / Trace scale (`0.5` / `0.75` / `1.0`) |
| `-` / `=` | Exposure down / up |
| `P` / `R` / `H` (or `Esc`) | Save PNG (the rendered image only, no UI) / Reset camera / Toggle the settings panel |
| Double-click / double-tap | Reset the camera |
| `☰` button (top left) / `‹` `›` buttons (screen edges) | Open the settings / previous or next scene (a scene that must be downloaded first asks for a second press). They fade out after 3 s without input |
| Touch: drag / two-finger drag / pinch | Look / pan / move forward or back (the settings open as a bottom sheet: swipe it down, tap the image or press `✕` to close it) |

## Quality and Performance
The first time a scene shows, the page times the GPU for a few seconds (each frame waits for the previous one, so
the GPU's time is measured, not the display's refresh rate) and picks the best resolution and trace scale that keep
it at about 11 ms a frame, for 60 FPS (20 ms on phones); it then checks that choice, and keeps it for this scene and
GPU between visits.
**Re-measure performance** in the settings times it again; the **Resolution** menu and the **Scale** slider override
it (as do `?dpr=` and `?scale=` in the URL). When the view stays still the image converges and tracing pauses,
leaving the GPU alone until the camera moves.

## Chrome on Linux
Chrome on Linux runs WebGPU on Vulkan, which it turns on by default only for some GPUs: Intel Gen12+, and NVIDIA
with a 2024 or newer driver on **Wayland**. Elsewhere (NVIDIA on X11, for one) WebGPU finds no GPU: recent Chrome
then has no adapter at all (older Chrome gave a software renderer, SwiftShader, on the CPU), and the page says so
instead of starting. Set these four to *Enabled* in `chrome://flags` and restart Chrome:
`#enable-unsafe-webgpu`, `#enable-vulkan`, `#vulkan-from-angle`, `#default-angle-vulkan`.
Or start Chrome with WebGPU and its own drawing on Vulkan (with Vulkan alone, the image stays blank):
```bash
google-chrome --enable-unsafe-webgpu --use-angle=vulkan \
    --enable-features=Vulkan,VulkanFromANGLE,DefaultANGLEVulkan
```
`chrome://gpu` shows whether WebGPU is *Hardware accelerated*. Where Chrome does give the CPU renderer, `?cpu=1` in
the URL runs on it anyway (very slowly).
