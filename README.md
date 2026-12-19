# Tiny Differentiable Simulator

Tiny Differentiable Simulator is a header-only C++ (and CUDA) physics library with zero dependencies.

+ Note that the main repository is transfered from google-research to [Erwin Coumans](https://github.com/erwincoumans/tiny-differentiable-simulator)

It currently implements various rigid-body dynamics algorithms, including forward and inverse dynamics, as well as contact models based on impulse-level LCP and force-based nonlinear spring-dampers. Actuator models for motors, servos, and Series-Elastic Actuator (SEA) dynamics are implemented.

The entire codebase is templatized so you can use forward- and reverse-mode automatic differentiation
scalar types, such as CppAD, Stan Math fvar and ceres::Jet. The library can also be used with
regular float or double precision values. Another option is to use the included
fix-point integer math, that provide cross-platform deterministic computation.

TDS can run thousands of simulations in parallel on a single RTX 2080 CUDA GPU at 50 frames per second:

https://user-images.githubusercontent.com/725468/135697035-7df34b85-c73e-4739-9a76-dc114ce84c4c.mp4

Multiple visualizers are available, see below.

![](https://github.com/erwincoumans/tiny-differentiable-simulator/blob/master/data/trb_meshcat.jpg)

## Bibtex
Please use the following reference to cite this research:

```
@inproceedings{heiden2021neuralsim,
  author =	  {Heiden, Eric and Millard, David and Coumans, Erwin and Sheng, Yizhou and Sukhatme, Gaurav S},
  year =		  {2021},
  title =		  {Neural{S}im: Augmenting Differentiable Simulators with Neural Networks},
  booktitle = {Proceedings of the IEEE International Conference on Robotics and Automation (ICRA)},
  url =		    {https://github.com/google-research/tiny-differentiable-simulator}
}
```

## Related Papers
* "Inferring Articulated Rigid Body Dynamics from RGBD Video" (IROS 2022 submission) Eric Heiden, Ziang Liu, Vibhav Vineet, Erwin Coumans, Gaurav S. Sukhatme [Project Page](https://eric-heiden.com/publication/2022-video2sim-iros)
* "NeuralSim: Augmenting Differentiable Simulators with Neural Networks" (ICRA 2021) Eric Heiden, David Millard, Erwin Coumans, Yizhou Sheng, Gaurav S. Sukhatme. [PDF on Arxiv](https://arxiv.org/abs/2011.04217)
* “Augmenting Differentiable Simulators with Neural Networks to Close the Sim2Real Gap” (RSS 2020 sim-to-real workshop), Eric Heiden, David Millard, Erwin Coumans, Gaurav Sukhatme. [PDF on Arxiv](https://sim2real.github.io/assets/papers/2020/heiden.pdf) and [video](https://www.youtube.com/watch?v=awhkI5xtFa0)
* "Interactive Differentiable Simulation", 2020, Eric Heiden, David Millard, Hejia Zhang, Gaurav S. Sukhatme. [PDF on Arxiv](https://arxiv.org/abs/1905.10706)

## Related Research using TDS by Others
* "Efficient Differentiable Simulation of Articulated Bodies" (ICML 2021) Yi-Ling Qiao, Junbang Liang, Vladlen Koltun, Ming C. Lin [PDF on Arxiv](https://arxiv.org/abs/2109.07719)

## Getting started
The open-source version builds using CMake and requires a compiler with C++17 support.

```
mkdir build
cd build
cmake ..
make -j
```

## Examples

For visualization, two options are supported:

### OpenGL 3+ Visualization

* tiny_opengl3_app, an OpenGL3 visualizer

This visualizer is native part of this library under src/visualizer/opengl

The Python renderer can enable or disable VSYNC at runtime:

```python
import pytinyopengl3 as p

app = p.TinyOpenGL3App("Simulation", 1280, 720)
if not app.set_vsync(False):  # True enables VSYNC again.
    print("Swap-interval control is unavailable for this window/context")
```

`app.window.set_vsync(enabled)` exposes the same control. Call it on the
rendering thread after creating the app, with its OpenGL context current.
The existing platform default remains unchanged until you call this method.
Native X11/GLX (EXT, MESA, or enable-only SGI), EGL, Windows/WGL and macOS/CGL
backends implement the request. Unsupported backends return `False`.
A successful request does not override a forced driver/compositor policy;
EGL may clamp the interval to its surface configuration, and disabling VSYNC
does not remove any frame-rate limit or sleep imposed by the calling example.

#### Native Wayland

On a Wayland desktop, the default X11 window also works through XWayland.
For a native Wayland/EGL window (no X11 server or `DISPLAY` required), use:

```python
app = p.TinyOpenGL3App("Simulation", 1280, 720, windowType=3)
app.set_vsync(False)
```

This backend requires GLFW 3.4+ built with Wayland support. The optional Python
`glfw` package's bundled Wayland library is detected automatically. Alternatively
pass `glfwLibrary="/path/to/libglfw.so"`, or set
`PYTINYOPENGL3_GLFW_LIBRARY`; native C++ callers can use the same environment
variable or a system `libglfw.so.3`. GLFW is loaded only when Wayland is selected.
`OpenGLUrdfVisualizer` also accepts `window_type=3` and `glfw_library`.

To use native Wayland with any Python renderer example:

```sh
PYTINYOPENGL3_WINDOW_BACKEND=wayland python python/examples/render_gl.py --no-vsync
```

All Python OpenGL examples accept mutually exclusive `--vsync` and
`--no-vsync` flags. Omitting both leaves the platform default unchanged, except
in `pathtracer_demo.py` (`tinyopengl3-pathtracer`), which turns VSYNC off unless
given `--vsync`: the NVIDIA driver's default would cap it at the display's rate.
The Wayland backend routes VSYNC requests through GLFW's EGL swap interval.
Disabling it permits unpaced application rendering where supported, but cannot
force the compositor to present asynchronously or enable visible tearing.
Explicit frame limits in an example are independent of VSYNC.

#### Path tracing

TinyPathTracer has one CUDA implementation in
[`src/visualizer/cuda`](src/visualizer/cuda)
and a separate [OpenGL adapter](src/visualizer/opengl/tiny_path_tracer_gl.cpp).
Both use the same camera, OBJ loader, materials, lighting, denoiser and kernels.

##### Headless CUDA

Use `pytinypathtracer` for a compute node. No OpenGL, EGL, display server,
graphics context or graphics development headers are required. Pick a visible
CUDA device with `--cuda-device`. With one GPU assigned to a job, the index
inside the job is normally 0. This example downloads Cornell Box 2026 on first
use. A standard installation includes Pillow and OpenEXR.

```sh
python python/examples/pathtracer_demo.py cornell2026 --headless 32 --cuda-device 0 --save frame.png
```

With the source checkout, build just the Python renderer with a C++17
compiler, Python development headers, setuptools, NumPy and the bundled
dependencies. Pillow is needed for PNG output. A regular build includes both
Python renderers.

```sh
TDS_HEADLESS_ONLY=1 python setup.py build_ext --inplace
export PYTHONPATH="$PWD/python${PYTHONPATH:+:$PYTHONPATH}"
TDS_TEST_CUDA=1 python test/test_headless_path_tracer.py
```

A compatible NVIDIA driver and either a matching precompiled cubin or NVRTC
are needed to render. A source build whose kernels match a release first
downloads that release's cubin for its GPU from the `pytinydiffsim-cubins`
wheels on PyPI (only the cubin, a few MB, through `pytinyopengl3_nvrtc.ensure()`)
into `~/.cache/tinyopengl3/cubins`. Otherwise the first frame compiles the
kernels with NVRTC, about a minute. Set `TINY_PATH_TRACER_CACHE` to a writable
directory to reuse them between jobs. The build does not require nvcc. For a C++-only build, use
`cmake -S src/visualizer/cuda -B build/pt` followed by
`cmake --build build/pt` and link `cuda_tinypathtracer`.

```python
import pytinypathtracer as p

app = p.TinyHeadlessApp(640, 480, cuda_device=0)
r = app.renderer
v = p.TinyVector3f
sphere = r.register_unit_sphere()
r.register_graphics_instance(sphere, v(0, 0, 0), p.TinyQuaternionf(0, 0, 0, 1),
                             v(0.2, 0.6, 1), v(1, 1, 1))
cam = p.TinyCamera()
cam.set_camera_distance(1.3)
r.set_camera(cam)
r.update_camera(2)
for _ in range(16):
    r.render_scene()
rgba = r.path_tracer.read_pixels()  # uint8 [480, 640, 4], top row first
```

For mesh scenes, use `p.load_obj(app, filename)` or `r.register_shape`.
`p.TinyHeadlessRenderer(width, height, cuda_device=0)` also works on its own.
Meshes stay on the GPU between frames. Use `update_shape` for deformation
and `write_instance_transforms_to_cpu` for rigid motion. Readback waits for
the tracer stream. For timing without readback, call `r.path_tracer.synchronize()`.
Set `TDS_TEST_EGL_DEVICE` for the optional pixel comparison to the GL adapter.

##### Interactive OpenGL

The viewer still imports `pytinyopengl3` and keeps its window, controls,
ImGui panel and depth-tested overlays. A request for the separate rasterizer
(`--raster --headless N`) still uses EGL.

`renderer.enable_path_tracer(True)` makes `render_scene()` path-trace the
renderer's own scene with CUDA instead of rasterizing it: the same shapes,
instances, textures and camera, in the same window
(`src/visualizer/cuda/tiny_path_tracer.h`). The kernels (two-level BVH,
radiance cache, ReSTIR for a quad lamp, SVGF denoising) are compiled at run
time with NVRTC and launched through the CUDA driver, so building needs no
CUDA toolkit; running needs an NVIDIA driver and NVRTC (the CUDA toolkit or
`pip install nvidia-cuda-nvrtc-cu12`). The CUDA device must be the window's GPU.

```python
app = p.TinyOpenGL3App("Path traced", 1024, 768)
shapes = p.load_obj(app, "data/cornell/cornell_box.obj")  # OBJ + MTL + PNG, materials from the .mtl
...
app.renderer.enable_path_tracer(True)
app.renderer.set_shape_material(sphere, p.MATERIAL_GLASS, 1.5)
app.renderer.path_tracer.set_lamp(corner, edge_u, edge_v, radiance)
```

To try it on Linux with an NVIDIA GPU, install from PyPI or use a wheel built by `./build_manylinux_wheels.sh`.

```sh
pip install pytinydiffsim
tinyopengl3-pathtracer              # Cornell Box 2026 and a menu of scenes
tinyopengl3-tour tour.mp4           # offline 4K60 recording with FFmpeg
pytinydiffsim-examples              # all of python/examples: python -m pytinydiffsim_examples.<name>
```

`examples/opengl_pathtracer_cornell.cpp` is a C++ example, without Python.
`python/examples/pathtracer_demo.py` is a viewer with free flight
(WASD/QE, mouse) and a menu of eleven scenes. It includes the procedural hotel,
atrium and chess set, an offline holiday still life, Cornell Box 2026 and six models from Morgan McGuire's
Computer Graphics Archive. The archive models download on first use into
`~/.cache/tinyopengl3/casual-effects`. Bistro is 1.4 GB.

The holiday still life is bundled for offline use, including installed example packages. Press **0**
(or select it in the panel), or render it directly:

```sh
python python/examples/pathtracer_demo.py holiday --headless 384 --scale 1 --save holiday.png
```

Its 85,624 triangles include 6,027 emissive triangles; its raised text is white and soft gold.
`python python/examples/pathtracer_holiday.py --build` regenerates the shared native/WebGPU asset
(rebuilding needs NumPy, SciPy, trimesh, matplotlib, Pillow, Shapely and mapbox-earcut).
The chess scene remains available through the panel and N/B.

The viewer starts at the front camera of
[Jakub Boksansky's Cornell Box 2026](https://boksajak.github.io/blog/CornellBox2026)
(CC0). The first run downloads the glTF and studio EXR to
`~/.cache/tinyopengl3/casual-effects/cornell2026`. Set `TINY_CASUAL_EFFECTS_DIR`
to change the parent cache directory. Subsequent runs work offline.
Press **8** to return to Cornell 2026 or **1** for the classic Cornell box.
The studio EXR lights the scene alongside the pendant. The demo reads tangent-space
normal maps, roughness maps, glass absorption and the titanium's anisotropic GGX
reflections with a constant-thickness iridescent coating.

Press **F** for the next glTF camera, **R** to return to it and **Y** to toggle
temporal anti-aliasing. Use **WASD** and **Q/E** to fly and left-drag to look around.
**T** switches between half, three-quarter and full tracing resolution.
The viewer pauses tracing after 60 seconds without a view change. Use
`--idle SECONDS` to set the delay or `--idle 0` to keep tracing continuously.
The `--compare` option caches the selected 1920×1080 reference under
`cornell2026/references` and reports RGB mean absolute error and PSNR on the
displayed bytes. Choose `front`, `wide`, `detail` or `caustics` with `--camera`.

```sh
python python/examples/pathtracer_demo.py cornell2026 --camera detail --scale 1 --headless 192 --compare --save detail.png
python python/examples/pathtracer_demo.py cornell2026 --width 3840 --height 2160 --scale 1 --headless 512 --save front-4k.png
```

Record a 76-second tour with `tinyopengl3-tour tour.mp4` or run
`python python/examples/pathtracer_tour.py tour.mp4` from source. The camera
rests for 10 seconds at each of the four glTF views. The recording needs FFmpeg
on your PATH. It uses H.264 NVENC by default. Use `--encoder libx264` for CPU
encoding or `--devices 0 1` to render different parts on two CUDA devices.

Without a CUDA toolkit, `pip install nvidia-cuda-nvrtc-cu12` (the `cuda`
extra) provides NVRTC, which pytinyopengl3 then finds by itself. When NVRTC
is missing, the path tracer examples say so and ask whether to pip install
it (`pytinyopengl3_nvrtc.ensure()`; `pytinyopengl3.nvrtc_error()` says why
it does not load).

In a window, the viewer traces on the GPU that displays it
(`pytinyopengl3.cuda_gl_devices()`), unless `--cuda-device` says otherwise:
from another GPU every frame goes through the display's, about 30 times slower
(an RTX 3090 Ti next to the 3090 that drives the display: 5 instead of 170 FPS
in the Cornell box).

With two GPUs, `tracer.second_device = 1` (C++: `TinyPathTracer::second_device`)
lets the second trace part of each frame: both build the same BVHs, G-buffer
and radiance cache, the second shades its rows and copies them to the window's
GPU (peer to peer where the GPUs can), which denoises the whole frame, so the
image is the same as with one GPU. The rows are balanced by each GPU's shading
time. Two RTX 5090s at 1600x900: the Bistro 86 -> 57 ms a frame, Sponza
16.4 -> 13.0, the living room 12.0 -> 10.3; small scenes gain little. The demo
viewer uses the second GPU by default in a window (`--second-gpu`, G toggles it).

With the camera and the scene still (instances, vertices and settings
unchanged) for `converge_after` seconds (0.5), the frames are averaged
(`tracer.converge`): the image settles and stops changing, where TAA alone
keeps some noise moving (small bright lights shimmer). Anything that moves
starts it over.

`p.TinyPathTracerPanel(app)` (C++: `TinyPathTracerPanel`,
`tiny_path_tracer_panel.h`) is a Dear ImGui window with the tracer's settings
(the averaging, resolution and GPUs, the denoiser, TAA and upscaling, lights,
bounces) and the buffers it can show instead of the image (albedo, normals,
depth, denoised light, the noisy frame, the denoiser's history and noise
estimate, materials), hidden until H. Make it after setting the window's
callbacks (it goes in front of them: the mouse over the panel is not the
camera's) and call `panel.draw()` after `render_scene()`. An app can add a
help page (`panel.set_help(text)`) and a page of items to click
(`panel.set_choices("scenes", names, current)`, `panel.take_choice()`), as
the demo does for its keys and scenes.

Tiled rendering works as it does for the rasterizer: with the path tracer on,
`renderer.render_scene_tiled(tiles, p.DEFAULT_RENDERMODE)` (and
`OpenGLUrdfVisualizer.render_tiled()`) traces the `TinyViewportTile`s, each a
rectangle of the viewport with its own view and projection matrices and the
instances it shows (`visual_instances`; none listed: all of them). All tiles
share one BVH: a tile's rays skip the instances it does not show, so
environments that overlap in space each see only their own. Tiles that show
everything share the radiance cache; the others keep cells of their own.

### MeshCat Visualization

* [MeshCat](https://github.com/rdeits/meshcat), a web-based visualizer that uses WebGL

A C++ ZMQ interface is provided.

Before running the example, install python, pip and meshcat, run the meshcat-server 
and open the web browser (Chrome is recommended for a good three.js experience.)
```
pip install meshcat
meshcat-server --open
This should open Chrome at http://localhost:7000/static/
Then compile and run tiny_urdf_parser_meshcat_example in optimized/release build.
```

URDF files can be loaded using a provided parser based on TinyXML2.

All dependencies for meshcat visualization are included in third_party.

---

*Disclaimer: This is not an official Google product.*

