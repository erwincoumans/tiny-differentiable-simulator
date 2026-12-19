#ifndef TINY_PATH_TRACER_H
#define TINY_PATH_TRACER_H

// CUDA path tracer shared by TinyHeadlessRenderer and TinyGLInstancingRenderer.
// The headless renderer supplies host geometry and instances directly and
// read_pixels() copies the result from CUDA. The interactive adapter in
// ../opengl maps graphics buffers and draws the result with depth.
//
// Shapes are triangle meshes or analytic spheres. Instance colors multiply
// repeating sRGB textures. Alpha-zero instances are hidden and an RGBA
// texture's alpha below 0.5 is a hole. Materials are Lambertian, metal,
// glass or emissive. Emissive triangles are sampled as lights unless a lamp
// is set explicitly.
//
// Lights: a sky (a gradient about the up axis), a sun (a cone, for soft
// shadows) and a quad lamp. By default, a sun and a sky about the camera's up
// axis.
//
// The kernels are launched through the CUDA driver, loaded when first used.
// They come compiled ahead of time for each GPU architecture (cubins, see
// tiny_path_tracer_kernels.h): the wheels require the pytinydiffsim-cubins
// package, whose folder the Python modules pass to
// tiny_path_tracer_set_cubin_dir, and a build can also have them built in.
// Elsewhere, or for a GPU or a driver those do not serve, they are compiled at
// run time with NVRTC (from the CUDA toolkit or the nvidia-cuda-nvrtc package,
// also loaded when first used: neither is needed to build), once: they are
// cached in $TINY_PATH_TRACER_CACHE, or $XDG_CACHE_HOME/tinyopengl3, or
// ~/.cache/tinyopengl3. In a viewer, choose the CUDA device the OpenGL
// context renders on (its index among the visible devices).

#include <memory>
#include <string>
#include <vector>

#include "math/tiny/tiny_float_utils.h"

class TinyGLInstancingRenderer;
class TinyHeadlessRenderer;
struct TinyPathTracerInterop;
struct TinyViewportTile;

// A folder of cubins of the kernels, compiled ahead of time (such as the
// pytinydiffsim-cubins package's), that the path tracer looks in before it
// compiles them with NVRTC. Set it before creating a path tracer.
void tiny_path_tracer_set_cubin_dir(const std::string& dir);

// The cubin of the kernels, compiled ahead of time, that the path tracer
// loads on a GPU of this compute capability (such as 120 for sm_120): its
// name if it is built into the program, else its path in the cubin folder.
// An empty string if there is none: the path tracer then compiles its kernels
// with NVRTC.
std::string tiny_path_tracer_shipped_cubin(int compute_capability);

// The names of the cubins of the kernels that a GPU of this compute capability
// loads, the best first: its own architecture's, then those of the earlier
// minor versions of its major version.
std::vector<std::string> tiny_path_tracer_cubin_names(int compute_capability);

// A folder in the path tracer's cache (TINY_PATH_TRACER_CACHE, else
// ~/.cache/tinyopengl3) that it also looks in for cubins, after the cubin
// folder: pytinyopengl3_nvrtc puts those it downloads from PyPI there (the
// pytinydiffsim-cubins releases). Empty if there is no cache folder.
std::string tiny_path_tracer_cubin_cache_dir();

// The line the path tracer prints before it compiles its kernels with NVRTC on
// this CUDA device of this compute capability, which it does at its first
// frame: empty if it loads a cubin, compiled ahead of time or by NVRTC before
// (or if NVRTC does not load). An application can show it while it waits.
std::string tiny_path_tracer_compile_message(int cuda_device, int compute_capability);

enum TinyPathTracerMaterial {
  TINY_MATERIAL_LAMBERTIAN = 0,
  TINY_MATERIAL_METAL = 1,
  TINY_MATERIAL_GLASS = 2,
  TINY_MATERIAL_EMISSIVE = 3,
};

enum TinyPathTracerTonemap {
  TINY_TONEMAP_CLAMP = 0,
  TINY_TONEMAP_ACES = 1,
  // c / (1 + max(c)): keeps the colors' hue and saturation (warp-optix's)
  TINY_TONEMAP_REINHARD = 2,
};

// What TinyPathTracer::view shows: the image, or one of the buffers behind it.
enum TinyPathTracerView {
  TINY_PT_VIEW_IMAGE = 0,
  TINY_PT_VIEW_ALBEDO,    // the surfaces' colors (textures times instance colors)
  TINY_PT_VIEW_NORMAL,    // shading normals, as 0.5 + 0.5 n
  TINY_PT_VIEW_DEPTH,     // white near, black far: 0.5 at 100 near-plane distances
  TINY_PT_VIEW_DIFFUSE,   // the denoised light on diffuse surfaces (before their color)
  TINY_PT_VIEW_SPECULAR,  // the denoised reflections (metal, glass, clear coats)
  TINY_PT_VIEW_NOISY,     // this frame's image before the denoiser and TAA
  TINY_PT_VIEW_HISTORY,   // the denoiser's frames of history (heat: few to history_frames)
  TINY_PT_VIEW_VARIANCE,  // the denoiser's noise estimate, relative (heat)
  TINY_PT_VIEW_MATERIAL,  // Lambertian grey, metal gold, glass blue, emissive white
  TINY_PT_VIEW_COAT,      // thin panes' reflectance in front of the surfaces (heat)
  TINY_PT_VIEW_COUNT
};

// Optional glTF shading inputs. Tangents use glTF's xyz and handedness.
// The film is a linear RGB Fresnel curve sampled uniformly in cos(theta).
struct TinyPathTracerSurface {
  int normal_texture{-1}, roughness_texture{-1};
  float normal_scale{1.f}, roughness{1.f};
  float anisotropy{0.f}, rotation{0.f};  // radians in tangent space
  float absorption[3]{};  // Beer-Lambert coefficients per world unit
  bool single_sided_emission{false};
  std::vector<float> tangents, film;
};

// Host data is borrowed during a headless frame. Interactive renderers
// supply their own buffer handles instead.
struct TinyPathTracerShapeDesc {
  int vertex_offset{0};
  int num_vertices{0};
  unsigned int index_buffer{0};
  const int* indices{nullptr};
  int num_indices{0};
  int primitive_type{0};
  int texture{-1};
  int instance_offset{0};
  int num_instances{0};
  bool sphere{false};
  int material{TINY_MATERIAL_LAMBERTIAN};
  float param{0.f};
  float emission[3]{0.f, 0.f, 0.f};
  float coat{0.f};       // Lambertian: a glossy coat's reflectance facing it
  float coat_fuzz{0.f};  // and the fuzz of its reflections
  float coat_grazing{1.f};  // its reflectance at grazing angles
  std::shared_ptr<const TinyPathTracerSurface> surface;
  int surface_version{0};
};

struct TinyPathTracerTextureDesc {
  unsigned int texture_id{0};
  const unsigned char* rgba{nullptr};
  int width{0};
  int height{0};
  bool filtering{true};
  int version{0};
  bool alpha{false};  // RGBA: alpha below 0.5 is a hole
};

struct TinyPathTracerScene {
  unsigned int vbo{0};
  const float* vertices{nullptr};  // xyzw, normal, uv
  const float* instances{nullptr};  // four arrays of float4: position, xyzw quaternion, color, scale
  unsigned long long vertex_version{0}, instance_version{0};
  long long vertex_bytes{0};  // the vertex part of the vbo, the instances after it
  int total_instances{0};
  int up_axis{1};
  float view[16];
  float projection[16];
  std::vector<TinyPathTracerShapeDesc> shapes;
  std::vector<TinyPathTracerTextureDesc> textures;
};

class TinyPathTracer {
 public:
  // Index among the visible CUDA devices.
  explicit TinyPathTracer(int cuda_device = 0);
  ~TinyPathTracer();
  TinyPathTracer(const TinyPathTracer&) = delete;
  TinyPathTracer& operator=(const TinyPathTracer&) = delete;

  // Traces the renderer's scene for its camera over the current OpenGL
  // viewport and draws it there, with depth. False (with the reason in
  // last_error()) if CUDA, NVRTC or the interop are not available.
  bool render(TinyGLInstancingRenderer& renderer);
  // Tiled rendering, as TinyGLInstancingRenderer::render_scene_internal()
  // rasterizes tiles (render_scene_tiled, OpenGLUrdfVisualizer::render_tiled:
  // these call it while path tracing): each tile its rectangle of the viewport
  // (viewport_dims: x, y from the bottom left, width, height; it may reach past
  // the viewport), its view and projection matrices, and the instances it shows
  // (visual_instances; none: all of them). One BVH for all tiles: a tile's rays
  // skip the instances it does not show. Traced at the viewport's resolution
  // (scale 1) on one GPU; outside the tiles the viewport keeps what it has.
  bool render_tiled(TinyGLInstancingRenderer& renderer, const std::vector<TinyViewportTile>& tiles);

  // the fraction of the viewport's resolution traced (0.5: half); below 1, the
  // frame is upscaled to the viewport's over time (temporal upscaling, from
  // the frames' jittered samples)
  float scale{1.f};
  int tonemap{TINY_TONEMAP_ACES};
  float exposure{1.f};
  // after the tonemapping, in sRGB: 0.5 + (c - 0.5) * contrast, then the
  // colors luma + (c - luma) * saturation (luma 0.299 r + 0.587 g + 0.114 b)
  float contrast{1.f};
  float saturation{1.f};
  bool denoise{true};
  // a pixel's bounce light (white-surface radiance) above this is scaled down
  // to it: fewer fireflies, dimmer caustics; 0: no clamp
  float firefly_clamp{6.f};
  // A second CUDA device that traces part of each frame (-1: none). Both
  // GPUs build the same scene, BVHs and G-buffer and feed their radiance
  // caches the same samples; the second traces the cache paths of, and
  // shades, the rows below split() and copies its shading to the first,
  // peer to peer where the devices can, which denoises and shows the whole
  // frame: a pixel comes out the same on either GPU, so there is no seam.
  // The rows are balanced by each GPU's time.
  int second_device{-1};

  // Averaging while nothing moves: once the camera, the instances, the
  // vertices and the settings above and below have not changed for
  // converge_after seconds, the image shown is the mean of the frames since,
  // so that it settles and stops changing (TAA alone keeps a tenth of each new
  // frame: some noise always shows, small bright lights shimmer).
  bool converge{true};
  float converge_after{0.5f};
  // the frames nothing has changed for, and of them the frames averaged
  // (last frame's or the one before: read without waiting for the GPU)
  int still_frames() const;
  int averaged_frames() const;

  // Temporal anti-aliasing: the share of a new frame in the history (more as
  // the image moves), and its clamp (the history is kept within this many
  // standard deviations of the new frame's 3x3 neighbourhood: less ghosting,
  // more noise). Temporal upscaling (scale < 1): how sharply the samples are
  // weighed by their distance to an output pixel's centre (a Gaussian,
  // exp(-sharpness d^2), d in output pixels), and the least share of a frame.
  bool taa{true};
  float taa_blend{0.1f};
  float taa_clamp{1.25f};
  float taau_sharpness{4.5f};
  float taau_floor{0.5f};
  // The denoiser: frames of history for the diffuse light and for the
  // reflections (with a still camera; 6 while it moves), and a-trous passes
  // (each twice as wide as the last: 4 spans 31 pixels).
  float history_frames{25.f};
  float spec_history_frames{33.f};
  // The denoiser's history is kept within this many standard deviations of
  // the new frame's 3x3 neighbourhood, and starts over where that moves it
  // much: light that changed (a shadow that moved away with its object) does
  // not linger (8: a moving plate's shadow leaves at once, noise as before).
  // 0: not clamped (light that changed fades in over the history's frames).
  float history_clamp{8.f};
  // Near an instance that moved this frame (its box now and last frame's,
  // widened by half its size; not its own surface), the denoiser keeps at most
  // this many frames of history: its shadow and its occlusion of the sky and
  // of the bounce light follow it, and do not linger where it was. 0: as
  // anywhere else.
  int moving_history{4};
  int denoise_passes{4};
  // bounces through metal and glass, at most
  int specular_bounces{8};
  // the reflection rays of a pixel's glossy coat (set_shape_coat) each frame,
  // stratified; over the frames their directions follow a low-discrepancy
  // sequence, so that the average settles soon
  int coat_samples{2};
  // scales of the sun's, the sky's and the lamp's light
  float sun_scale{1.f};
  float sky_scale{1.f};
  float environment_rotation{0.f};  // degrees around the up axis
  float lamp_scale{1.f};
  // TinyPathTracerView: the image, or one of the buffers behind it
  int view{TINY_PT_VIEW_IMAGE};

  // Lights. Setting any of them stops the default sun and sky; lights are in
  // linear RGB, a sun's radiance is what a white surface facing it reflects.
  void set_sky(const ::TINY::TinyVector3f& zenith, const ::TINY::TinyVector3f& horizon,
               const ::TINY::TinyVector3f& ground);
  // Equirectangular, scene-linear RGB, top row at the zenith. Like shapes,
  // maps are registered once. set_sky switches back to the gradient.
  int register_environment(const float* rgb, int width, int height);
  void set_environment(int index);
  // The sun's disc, which mirrors, glass and coats show, is disk_scale times
  // its radiance (1 / sin^2 of its angle: the radiance of a sphere light that
  // far away, that lights as it does).
  void set_sun(const ::TINY::TinyVector3f& direction, const ::TINY::TinyVector3f& radiance,
               float angle_degrees = 1.5f, float disk_scale = 8.f);
  void disable_sun();
  // the parallelogram corner + s edge_u + t edge_v (s, t in 0..1), emitting
  // toward cross(edge_u, edge_v). Camera rays do not see it; reflections
  // (metal, glass, coats) do with seen_in_reflections (not when the lamp is an
  // emissive shape's place, which they see instead).
  void set_lamp(const ::TINY::TinyVector3f& corner, const ::TINY::TinyVector3f& edge_u,
                const ::TINY::TinyVector3f& edge_v, const ::TINY::TinyVector3f& radiance,
                bool seen_in_reflections = false);
  // a sphere lamp of uniform radiance instead (as warp-optix's sphere lights)
  void set_lamp_sphere(const ::TINY::TinyVector3f& center, float radius, const ::TINY::TinyVector3f& radiance,
                       bool seen_in_reflections = false);
  void disable_lamp();
  // back to the default: a sun 50 degrees up and a sky, about the camera's up
  // axis, scaled by sun and sky
  void set_default_lights(float sun = 1.f, float sky = 1.f);
  // What camera rays that miss show, instead of the sky (which still lights
  // the scene): a gradient between the frame's corners (linear RGB).
  void set_background(const ::TINY::TinyVector3f& top_left, const ::TINY::TinyVector3f& top_right,
                      const ::TINY::TinyVector3f& bottom_left, const ::TINY::TinyVector3f& bottom_right);
  void disable_background();
  // Tiles with scenes of their own (render_tiled, each tile showing some
  // instances): keeps the lights as they are now (sky, sun, lamp, background),
  // with the exposure and the tonemapping, as light set `index`, which a tile
  // takes as its own (TinyViewportTile::lights). Such a tile samples only the
  // emitters it sees.
  void store_lights(int index);
  int light_set_count() const;

  // drops the accumulated history (temporal accumulation, the radiance cache)
  void reset();

  int frame_index() const;
  // the CUDA device it traces on
  int cuda_device() const;
  // the GPUs tracing (1 or 2), and the fraction of the rows the first traces
  int gpu_count() const;
  float split() const;
  // the frame's size (the viewport's), and the traced one (scale times it)
  int width() const;
  int height() const;
  int trace_width() const;
  int trace_height() const;
  const std::string& last_error() const;
  // the traced frame (after render()) as RGBA8, top row first
  std::vector<unsigned char> read_pixels();
  void synchronize();

 private:
  friend class TinyHeadlessRenderer;
  bool render_frame(const TinyPathTracerScene& scene, const int viewport[4],
                    const std::vector<TinyViewportTile>* tiles = nullptr);
  struct Impl;
  std::unique_ptr<Impl> impl_;
  std::unique_ptr<TinyPathTracerInterop> interop_;
};

#endif  // TINY_PATH_TRACER_H
