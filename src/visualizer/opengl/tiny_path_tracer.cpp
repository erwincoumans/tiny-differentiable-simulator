// TinyPathTracer: see tiny_path_tracer.h. The kernels are in
// tiny_path_tracer_cuda.h; this is the host side: the scene from the
// renderer, the BVH builds, the frame's passes, and OpenGL.

#include "tiny_path_tracer.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#endif

#include "tiny_gl_instancing_renderer.h"
#include "tiny_opengl_include.h"
#include "tiny_path_tracer_kernels.h"
#include "../../utils/kernel_cuda_driver.hpp"
#include "../../utils/kernel_nvrtc.hpp"

namespace {

using tds::CudaDriver;
using tds::Nvrtc;
using CUdeviceptr = CudaDriver::CUdeviceptr;

const int kSharcTableSize = 1 << 20;
// The radiance cache's paths: one from each kSharcTile x kSharcTile tile of
// the output's pixels, whatever the traced resolution (surfaces seen in a
// mirror or through glass are shaded from the cache alone, and fewer paths
// show there as blotches): tiles of kSharcTile times the traced fraction of
// traced pixels. At most kSharcMaxPaths, a 1920x1080 output's: the cache's
// cells are sized by distance, not by pixels, so a larger output (a maximized
// 4K window: 486k paths, 52 ms a frame on an RTX 5090 in the Bistro, more
// than the shading) gives each cell no fewer samples than 1080p does.
const int kSharcTile = 4;
const long long kSharcMaxPaths = 1 << 17;
const size_t kSharcTileBytes = 4 * 48;  // a tile's cache path: 4 vertices of 3 float4
int sharc_tile(int w, int h, int out_w) {
  int tile = std::max(1, int(std::lround(double(kSharcTile) * w / std::max(out_w, 1))));
  while ((long long)((w + tile - 1) / tile) * ((h + tile - 1) / tile) > kSharcMaxPaths) ++tile;
  return tile;
}
// the second GPU shades its rows in bands, each copied to the first while it
// shades the next
const int kShadeBands = 4;
const int kRadixTile = 256 * 16;  // RS_TILE
// CU_GRAPHICS_REGISTER_FLAGS_READ_ONLY, _WRITE_DISCARD
const unsigned kRegisterReadOnly = 1;
const unsigned kRegisterWriteDiscard = 2;

// A device allocation that grows.
struct DeviceBuffer {
  const CudaDriver* driver{nullptr};
  CUdeviceptr ptr{0};
  size_t bytes{0};

  DeviceBuffer() = default;
  DeviceBuffer(const DeviceBuffer&) = delete;
  DeviceBuffer& operator=(const DeviceBuffer&) = delete;
  ~DeviceBuffer() { release(); }

  void reserve(const CudaDriver& d, size_t n) {
    if (ptr && n <= bytes) return;
    release();
    driver = &d;
    d.make_current();
    d.check(d.cuMemAlloc(&ptr, n > 0 ? n : 16), "cuMemAlloc");
    bytes = n;
  }
  void release() {
    if (ptr && driver) {
      driver->make_current();
      driver->cuMemFree(ptr);
    }
    ptr = 0;
    bytes = 0;
  }
  template <typename T>
  T* as() const {
    return reinterpret_cast<T*>(static_cast<uintptr_t>(ptr));
  }
};

void copy3(float* dst, const ::TINY::TinyVector3f& v) {
  dst[0] = float(v[0]);
  dst[1] = float(v[1]);
  dst[2] = float(v[2]);
}

void set3(float* dst, float x, float y, float z) {
  dst[0] = x;
  dst[1] = y;
  dst[2] = z;
}

float halton(int index, int base) {
  float f = 1.f, r = 0.f;
  while (index > 0) {
    f /= float(base);
    r += f * float(index % base);
    index /= base;
  }
  return r;
}

// the file's content, or an empty string
std::string read_file(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) return "";
  std::ostringstream content;
  content << file.rdbuf();
  return content.str();
}

// the existing file's full path (from / on Linux), or the path itself if that fails
std::string absolute_path(const std::string& path) {
#ifdef _WIN32
  char full[_MAX_PATH];
  return _fullpath(full, path.c_str(), _MAX_PATH) ? std::string(full) : path;
#else
  char* full = realpath(path.c_str(), nullptr);
  if (!full) return path;
  const std::string result(full);
  free(full);
  return result;
#endif
}

std::string cache_dir() {
  if (const char* d = std::getenv("TINY_PATH_TRACER_CACHE")) return d;
  if (const char* d = std::getenv("XDG_CACHE_HOME")) return std::string(d) + "/tinyopengl3";
#ifdef _WIN32
  if (const char* d = std::getenv("LOCALAPPDATA")) return std::string(d) + "\\tinyopengl3";
  return "";
#else
  if (const char* d = std::getenv("HOME")) return std::string(d) + "/.cache/tinyopengl3";
  return "";
#endif
}

// creates the directory and its parents; true if it exists afterwards
bool make_dirs(const std::string& path) {
  for (size_t i = 1; i <= path.size(); ++i) {
    if (i == path.size() || path[i] == '/' || path[i] == '\\') {
      const std::string part = path.substr(0, i);
#ifdef _WIN32
      _mkdir(part.c_str());
#else
      mkdir(part.c_str(), 0755);
#endif
    }
  }
  struct stat info;
  return stat(path.c_str(), &info) == 0;
}

GLuint compile_shader(GLenum type, const char* source) {
  GLuint shader = glCreateShader(type);
  glShaderSource(shader, 1, &source, nullptr);
  glCompileShader(shader);
  GLint ok = 0;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[2048] = {0};
    glGetShaderInfoLog(shader, sizeof(log) - 1, nullptr, log);
    glDeleteShader(shader);
    throw std::runtime_error(std::string("OpenGL shader: ") + log);
  }
  return shader;
}

const char* kVertexShader = R"(#version 330 core
out vec2 uv;
void main() {
  vec2 p = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
  uv = p * 0.5 + 0.5;
  gl_Position = vec4(p, 0.0, 1.0);
}
)";

const char* kFragmentShader = R"(#version 330 core
in vec2 uv;
uniform sampler2D u_color;
uniform sampler2D u_depth;
out vec4 frag_color;
void main() {
  frag_color = texture(u_color, uv);
  if (frag_color.a < 0.5) discard;  // (tiled rendering: in no tile, what is there shows)
  gl_FragDepth = texture(u_depth, uv).r;
}
)";

}  // namespace

#ifdef TINY_PT_EMBEDDED_CUBINS
extern const TinyPtEmbeddedCubin tiny_pt_embedded_cubins[];  // setup.py generates them
#endif

static std::string& cubin_dir() {
  static std::string dir;
  return dir;
}

void tiny_path_tracer_set_cubin_dir(const std::string& dir) { cubin_dir() = dir; }

// a cubin of the kernels compiled ahead of time: built in, or a file in the cubin folder
struct ShippedCubin {
  const TinyPtEmbeddedCubin* embedded{nullptr};
  std::string path;
  std::string name() const { return embedded ? embedded->name : path; }
};

// the cubin for a GPU of this compute capability; none if neither
static ShippedCubin shipped_cubin(int compute_capability) {
  // a cubin runs on its architecture's major version, from its minor version up (sm_86 on 8.6 to 8.9)
  for (int arch = compute_capability; arch >= compute_capability / 10 * 10; --arch) {
    const std::string name = tiny_path_tracer_cubin_name(arch);
#ifdef TINY_PT_EMBEDDED_CUBINS
    for (const TinyPtEmbeddedCubin* c = tiny_pt_embedded_cubins; c->name; ++c) {
      if (name == c->name && c->size > 0) return {c, ""};
    }
#endif
    if (!cubin_dir().empty()) {
      const std::string path = cubin_dir() + "/" + name;
      if (std::ifstream(path, std::ios::binary)) return {nullptr, path};
    }
  }
  return {};
}

std::string tiny_path_tracer_shipped_cubin(int compute_capability) {
  return shipped_cubin(compute_capability).name();
}

struct TinyPathTracer::Impl {
  int device{0};
  const CudaDriver* driver{nullptr};
  CudaDriver::CUmodule module{nullptr};
  std::map<std::string, CudaDriver::CUfunction> functions;
  std::string error;
  bool failed{false};

  // lights
  PtLights lights{};
  bool default_lights{true};
  float default_sun{1.f}, default_sky{1.f};
  bool background_on{false};
  float background[12]{};
  int lights_axis{-1};

  // the scene's static part: shapes, triangles, their BVHs, textures
  std::vector<long long> signature;
  std::vector<float> materials;
  std::vector<PtShape> shapes;
  int num_instances{0};
  int total_tris{0};
  int total_nodes{0};
  int num_leaves{0};
  bool blas_built{false};
  std::vector<int> mesh_shapes;  // the shapes with a BVH
  DeviceBuffer shapes_buf, inst_shape, tri_vertices;
  DeviceBuffer blas_child, blas_box, blas_prim, blas_parent, blas_flags, blas_leaves, blas_node;
  DeviceBuffer texels, textures, srgb_lut;
  // the textures in texels (see update_scene), by OpenGL texture: its version
  // and place; the texels in use (those of textures since dropped too)
  struct CachedTexture {
    int version;
    size_t offset;
    int width, height;
  };
  std::map<unsigned, CachedTexture> texture_cache;
  size_t texels_used{0};
  // the emissive triangles: (slot, triangle) pairs, their world-space data, the running power
  DeviceBuffer tri_light_ids, tri_lights, tri_light_cdf;
  int tri_light_count{0};
  // tiles with scenes of their own: the light sets they take theirs from
  // (store_lights), and each such tile's running power of the emitters it sees
  std::vector<PtLook> light_sets;
  DeviceBuffer tile_looks, tile_light_cdf;
  bool have_tile_cdf{false}, tile_lamps{false};
  std::vector<int> slot_shape_host;

  // the instances' BVH, the sort
  DeviceBuffer tlas_child, tlas_box, tlas_prim, tlas_parent, tlas_flags;
  DeviceBuffer prim_boxes, keys[2], vals[2], hist, bounds;
  DeviceBuffer prev_pos, prev_orn, prev_scale;
  bool have_prev_instances{false};

  // OpenGL
  unsigned vbo{0};
  CudaDriver::CUgraphicsResource vbo_resource{nullptr};
  GLuint pbo[2]{0, 0};
  CudaDriver::CUgraphicsResource pbo_resource[2]{nullptr, nullptr};
  GLuint tex[2]{0, 0};
  GLuint program{0}, vao{0};
  int present_w{0}, present_h{0};

  // per pixel: traced at w x h, shown at out_w x out_h (temporal upscaling
  // from the one to the other when they differ)
  int w{0}, h{0};
  int out_w{0}, out_h{0};
  int gi{0};  // the G-buffer this frame writes; 1 - gi is last frame's
  int hi{0};  // the history last frame wrote
  DeviceBuffer g_pos[2], g_norm[2], g_inst[2];
  DeviceBuffer g_albedo, g_depth, g_mat, g_coat;
  DeviceBuffer res_init, res_a, res_b;
  DeviceBuffer curr_diff, curr_spec;
  DeviceBuffer hist_diff[2], hist_spec[2], hist_mom[2], hist_len[2], hist_albedo[2];
  DeviceBuffer var_a, var_b, den_a, den_b, spec_a, spec_b;
  DeviceBuffer color, taa[2];  // the linear frame, and its anti-aliased history
  int ti{0};
  const float* final_diff{nullptr};
  const float* final_spec{nullptr};
  const float* final_color{nullptr};
  // Averaging while nothing moves (pt_still, pt_converge): the scene's
  // hashes and the frames it has been still (8 words, see PtBuffers::still),
  // the mean of TAA's results, and still[4] and still[5] copied to the host
  // each frame (page-locked: the copy does not wait). The settings that
  // change the image, last frame's; the time between frames.
  DeviceBuffer still_buf, mean;
  // Tiled rendering (render_tiled): this frame's tiles, as the kernels take
  // them (PtBuffers::tile_*), and what each tile (by its id) was last frame:
  // its camera, its rectangles (x0, y0, w, h, cx0, cy0, cx1, cy1) and the
  // frames it has been still; the pixels' tiles and what each sees are made
  // again only when the layout changes. Each tile is still or moving on its
  // own: one that turns or moves does not restart the others' averaging.
  struct TileSeen {
    PtCamera cam;
    std::array<int, 8> rect;
    int still;
    int set;
  };
  struct Tiles {
    bool active{false}, was_active{false};
    int count{0}, words{0};
    std::vector<PtCamera> cams, prev;
    std::vector<int> info;
    std::vector<float> proj;
    std::map<int, TileSeen> seen;
    unsigned long long layout{0};
    bool have_layout{false};
    bool subsets{false};  // whether a tile sees only some instances
  } tiles;
  DeviceBuffer tile_of_buf, tile_cam_buf, tile_prev_buf, tile_info_buf, tile_proj_buf, tile_vis_buf;
  // the regions of this frame's moving instances (pt_moving), and how many
  DeviceBuffer moving_buf, moving_count;
  bool track_moving{true};
  unsigned long long* still_host{nullptr};
  std::array<float, 20> last_knobs{};
  bool have_knobs{false};
  double frame_period{1.0 / 60.0};
  std::chrono::steady_clock::time_point last_trace{};
  bool have_last_trace{false};

  // the radiance cache, and this frame's samples of it
  DeviceBuffer sharc_keys, sharc_rad, sharc_hist, sharc_accum, sharc_cnt, sharc_samples;
  int cache_epoch{0};  // counts the times the cache was emptied

  int frame_idx{0};
  bool have_prev_cam{false};
  PtCamera prev_cam{};
  bool rendered{false};

  // A second GPU: a worker Impl on another device, with the same scene,
  // BVHs, G-buffer and radiance cache (each GPU traces all of its paths:
  // there are too few, one a SHARC tile, to fill one GPU, so that splitting
  // them saves no time, and both caches get the same samples), which shades
  // the rows below the split. All copies between the GPUs are on this (the
  // first) GPU's stream; each GPU waits for the other's events.
  std::unique_ptr<Impl> worker;
  bool is_worker{false};
  int worker_device{-1};
  int failed_worker_device{-1};
  bool peer_direct{false};
  float split_frac{0.5f};
  int static_version{0}, worker_static_version{-1}, worker_cache_epoch{-1};
  DeviceBuffer vbo_copy;  // the worker's copy of the renderer's vertex buffer
  unsigned long long vertex_hash{0};
  bool vertex_hash_known{false};
  CudaDriver::CUevent ev_scene{nullptr}, ev_done{nullptr}, ev_end{nullptr};
  CudaDriver::CUevent ev_time[2]{nullptr, nullptr};  // the shading's start and end
  // This GPU's work goes to `stream`, a non-blocking stream of its own (the
  // legacy default stream synchronizes with the others, which blocked the
  // host in launches). The radiance cache's paths run on aux_stream,
  // alongside the G-buffer and the shading (which read last frame's cache).
  CudaDriver::CUstream stream{nullptr};
  CudaDriver::CUstream aux_stream{nullptr};
  CudaDriver::CUevent ev_aux_go{nullptr}, ev_aux_done{nullptr};
  // Alongside or before the shading is measured: in the Bistro, alongside
  // hides most of the paths' 12-16 ms; in small scenes it costs about 2 ms a
  // frame (the GPU idles after the frame, waiting on OpenGL). Every
  // kTrialEvery frames, kTrialFrames go each way; the shorter frame period
  // (between render() calls) of the second half of each wins (the first half
  // lets the frames already queued, which the host can be many ahead, drain).
  static const int kTrialStart = 16, kTrialEvery = 600, kTrialFrames = 48;
  bool alongside_choice{false}, last_alongside{false}, last_counted{false};
  double trial_ms[2]{0.0, 0.0};
  int trial_n[2]{0, 0};
  std::chrono::steady_clock::time_point last_render{};
  bool have_last_render{false};
  // the worker's: a stream for the copies of its shading to the first GPU,
  // the bands' events, the copies' end; its packed shading, and where the
  // first GPU receives it
  CudaDriver::CUstream copy_stream{nullptr};
  CudaDriver::CUevent ev_band[kShadeBands]{};
  CudaDriver::CUevent ev_copied{nullptr};
  DeviceBuffer shade_packed, shade_in, shade_packed_spec, shade_in_spec;
  // whether a shape is a thin pane (glass of index 1): then pixels behind one
  // have specular light too (its reflection), which the worker sends apart
  bool has_coat{false};
  bool timed{false};

  ~Impl() {
    worker.reset();
    release_gl();
    if (driver && driver->cuEventDestroy) {
      driver->make_current();
      for (CudaDriver::CUevent e : {ev_scene, ev_done, ev_end, ev_time[0], ev_time[1], ev_copied}) {
        if (e) driver->cuEventDestroy(e);
      }
      for (CudaDriver::CUevent e : ev_band) {
        if (e) driver->cuEventDestroy(e);
      }
      for (CudaDriver::CUevent e : {ev_aux_go, ev_aux_done}) {
        if (e) driver->cuEventDestroy(e);
      }
      if (copy_stream && driver->cuStreamDestroy) driver->cuStreamDestroy(copy_stream);
      if (aux_stream && driver->cuStreamDestroy) driver->cuStreamDestroy(aux_stream);
      if (stream && driver->cuStreamDestroy) {
        driver->cuStreamSynchronize(stream);
        driver->cuStreamDestroy(stream);
      }
      if (still_host && driver->cuMemFreeHost) driver->cuMemFreeHost(still_host);
    }
  }

  // -- CUDA --------------------------------------------------------------------------------------------------

  void init() {
    if (driver) return;
    driver = &CudaDriver::get(device);
    if ((!is_worker && !driver->cuGraphicsGLRegisterBuffer) || !driver->cuMemsetD32Async ||
        !driver->cuMemsetD8Async) {
      throw std::runtime_error("the CUDA driver has no OpenGL interop or memset");
    }
    driver->make_current();
    if (driver->cuStreamCreate) driver->check(driver->cuStreamCreate(&stream, 1), "cuStreamCreate");  // non-blocking
    load_module();
    const char* names[] = {"pt_gbuffer",         "pt_sharc_update",   "pt_sharc_resolve", "pt_restir_initial",
                           "pt_restir_reuse",    "pt_shade",          "pt_temporal",      "pt_atrous",
                           "pt_composite",       "pt_atrous_spec",    "pt_color",         "pt_taa",    "pt_triangle_boxes", "pt_blas_leaf_boxes",
                           "pt_instance_boxes", "pt_tri_lights",      "pt_tri_light_cdf", "pt_tile_light_cdf",
                           "pt_bounds_init",     "pt_centroid_bounds", "pt_morton",       "pt_rs_histogram",
                           "pt_rs_scan",         "pt_rs_scatter",     "pt_karras",        "pt_leaves",
                           "pt_refit",           "pt_sharc_insert",   "pt_hash_words",    "pt_unpack_shade",
                           "pt_taau",            "pt_still",          "pt_converge",      "pt_moving"};
    for (const char* name : names) functions[name] = driver->function(module, name);
    still_buf.reserve(*driver, 64);
    memset8(still_buf, 0);
    if (driver->cuMemAllocHost) {
      void* host = nullptr;
      if (driver->cuMemAllocHost(&host, 16) == 0 && host) {
        still_host = static_cast<unsigned long long*>(host);
        still_host[0] = still_host[1] = 0ull;
      }
    }
    if (driver->cuEventCreate) {
      driver->make_current();
      const unsigned no_timing = 2;  // CU_EVENT_DISABLE_TIMING
      for (CudaDriver::CUevent* e : {&ev_scene, &ev_done, &ev_end}) {
        driver->check(driver->cuEventCreate(e, no_timing), "cuEventCreate");
      }
      for (auto& e : ev_time) driver->check(driver->cuEventCreate(&e, 0), "cuEventCreate");
      if (driver->cuStreamCreate && driver->cuStreamWaitEvent) {
        driver->check(driver->cuStreamCreate(&aux_stream, 1), "cuStreamCreate");  // CU_STREAM_NON_BLOCKING
        driver->check(driver->cuEventCreate(&ev_aux_go, no_timing), "cuEventCreate");
        driver->check(driver->cuEventCreate(&ev_aux_done, no_timing), "cuEventCreate");
      }
      if (is_worker) {
        if (!driver->cuStreamCreate) throw std::runtime_error("the CUDA driver has no streams");
        const unsigned non_blocking = 1;  // CU_STREAM_NON_BLOCKING
        driver->check(driver->cuStreamCreate(&copy_stream, non_blocking), "cuStreamCreate");
        for (auto& e : ev_band) driver->check(driver->cuEventCreate(&e, no_timing), "cuEventCreate");
        driver->check(driver->cuEventCreate(&ev_copied, no_timing), "cuEventCreate");
      }
    }
    std::vector<float> lut(256);
    for (int i = 0; i < 256; ++i) {
      const float c = i / 255.f;
      lut[i] = c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
    }
    upload(srgb_lut, lut.data(), lut.size() * sizeof(float));
    sharc_keys.reserve(*driver, size_t(kSharcTableSize) * 8);
    sharc_rad.reserve(*driver, size_t(kSharcTableSize) * 16);
    sharc_hist.reserve(*driver, size_t(kSharcTableSize) * 4);
    sharc_accum.reserve(*driver, size_t(kSharcTableSize) * 16);
    sharc_cnt.reserve(*driver, size_t(kSharcTableSize) * 4);
    memset8(sharc_accum, 0);
    memset8(sharc_cnt, 0);
    reset();
  }

  // Loads the kernels, and prints where from: a cubin compiled ahead of time, else NVRTC's cubin or PTX (the
  // driver compiles that) from the cache, else compiled from source with NVRTC now.
  void load_module() {
    const int cc = driver->compute_capability();
    char gpu[48];
    snprintf(gpu, sizeof(gpu), "GPU %d (sm_%d)", device, cc);
    // a cubin compiled ahead of time, unless the driver cannot load it (older than the CUDA that compiled it)
    const ShippedCubin cubin = shipped_cubin(cc);
    if (!cubin.name().empty()) {
      const std::string where = cubin.embedded ? std::string(cubin.embedded->name) + ", built in"
                                               : absolute_path(cubin.path);
      try {
        const std::string file = cubin.embedded ? std::string() : read_file(cubin.path);
        if (!cubin.embedded && file.size() < 2) throw std::runtime_error("it does not read");
        module = driver->load_module(cubin.embedded ? static_cast<const void*>(cubin.embedded->data) : file.data());
        printf("TinyPathTracer: %s loaded the precompiled cubin %s\n", gpu, where.c_str());
        fflush(stdout);
        return;
      } catch (const std::exception& e) {
        printf("TinyPathTracer: %s cannot load the precompiled cubin %s: %s\n", gpu, where.c_str(), e.what());
      }
    }
    // else compiled with NVRTC, and cached
    const std::string source = tiny_path_tracer_kernel_source();
    const std::vector<std::string>& options = tiny_path_tracer_kernel_options();
    const Nvrtc* nvrtc_ = &Nvrtc::get();  // a static instance
    const Nvrtc& nvrtc = *nvrtc_;
    const std::string nvrtc_name =
        "NVRTC " + std::to_string(nvrtc.version() / 1000) + "." + std::to_string(nvrtc.version() % 1000 / 10);
    std::string key = std::to_string(cc) + "-" + std::to_string(nvrtc.version());
    for (const auto& o : options) key += o;
    char name[64];
    snprintf(name, sizeof(name), "pathtracer-%016llx.bin", tiny_pt_fnv1a(key, tiny_pt_fnv1a(source)));
    const std::string dir = cache_dir();
    const std::string path = dir.empty() ? std::string() : dir + "/" + name;
    std::string image = path.empty() ? std::string() : read_file(path);
    if (image.size() >= 2) {
      // a cubin is an ELF file, PTX is text
      if (image.compare(0, 4, "\x7f" "ELF") == 0) {
        printf("TinyPathTracer: %s loaded the cubin %s compiled before, %s\n", gpu, nvrtc_name.c_str(),
               absolute_path(path).c_str());
      } else {
        printf("TinyPathTracer: %s loaded the PTX %s compiled before, %s, which the driver compiles for sm_%d\n",
               gpu, nvrtc_name.c_str(), absolute_path(path).c_str(), cc);
      }
    } else {
      printf("TinyPathTracer: %s %scompiling the kernels from source with %s, once (about a minute)\n", gpu,
             cubin.name().empty() ? "has no precompiled cubin: " : "", nvrtc_name.c_str());
      fflush(stdout);
      const auto start = std::chrono::steady_clock::now();
      const Nvrtc::Result result = nvrtc.compile(source, "tiny_path_tracer.cu", cc, options);
      const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
      image = result.image;
      if (result.is_ptx) image.push_back('\0');
      bool cached = false;
      if (!path.empty() && make_dirs(dir)) {
        std::ofstream file(path + ".tmp", std::ios::binary);
        file.write(image.data(), std::streamsize(image.size()));
        file.close();
        cached = file && std::rename((path + ".tmp").c_str(), path.c_str()) == 0;
      }
      const std::string cached_in = cached ? ", cached in " + absolute_path(path) : std::string();
      if (result.is_ptx) {
        printf("TinyPathTracer: %s compiled the kernels to PTX for %s in %.0f s (%s has no sm_%d)%s; the driver "
               "compiles that for sm_%d\n",
               gpu, result.arch.c_str(), seconds, nvrtc_name.c_str(), cc, cached_in.c_str(), cc);
      } else {
        printf("TinyPathTracer: %s compiled the kernels to a cubin in %.0f s%s\n", gpu, seconds, cached_in.c_str());
      }
    }
    fflush(stdout);
    module = driver->load_module(image.data());
  }

  // (each makes this GPU's context current: with two GPUs, the calls alternate)
  void upload(DeviceBuffer& buf, const void* data, size_t bytes) {
    buf.reserve(*driver, bytes);
    driver->make_current();
    if (bytes) driver->check(driver->cuMemcpyHtoDAsync(buf.ptr, data, bytes, stream), "cuMemcpyHtoD");
  }
  void memset8(DeviceBuffer& buf, unsigned char value, size_t bytes = size_t(-1)) {
    if (bytes == size_t(-1)) bytes = buf.bytes;
    driver->make_current();
    if (bytes) driver->check(driver->cuMemsetD8Async(buf.ptr, value, bytes, stream), "cuMemsetD8");
  }
  void memset32(CUdeviceptr ptr, unsigned value, size_t count) {
    driver->make_current();
    if (count) driver->check(driver->cuMemsetD32Async(ptr, value, count, stream), "cuMemsetD32");
  }
  void copy(CUdeviceptr dst, CUdeviceptr src, size_t bytes) {
    driver->make_current();
    if (bytes) driver->check(driver->cuMemcpyDtoDAsync(dst, src, bytes, stream), "cuMemcpyDtoD");
  }
  // a copy between this GPU and the worker's (either way), on a stream of this
  // GPU (its default one unless given)
  void peer_copy(CUdeviceptr dst, const CudaDriver& dst_driver, CUdeviceptr src, const CudaDriver& src_driver,
                 size_t bytes, CudaDriver::CUstream on = nullptr) {
    driver->make_current();
    if (bytes) {
      driver->check(driver->cuMemcpyPeerAsync(dst, dst_driver.context(), src, src_driver.context(), bytes,
                                              on ? on : stream),
                    "cuMemcpyPeerAsync");
    }
  }
  void record(CudaDriver::CUevent e, CudaDriver::CUstream on = nullptr) {
    driver->make_current();
    driver->check(driver->cuEventRecord(e, on ? on : stream), "cuEventRecord");
  }
  // a stream of this GPU (its main one unless given) waits for the event (of either GPU)
  void wait(CudaDriver::CUevent e, CudaDriver::CUstream on = nullptr) {
    driver->make_current();
    driver->check(driver->cuStreamWaitEvent(on ? on : stream, e, 0), "cuStreamWaitEvent");
  }

  void launch(const char* name, long long threads, std::initializer_list<const void*> args, int block = 128) {
    if (threads <= 0) return;
    std::vector<void*> params;
    for (const void* a : args) params.push_back(const_cast<void*>(a));
    const unsigned grid = unsigned((threads + block - 1) / block);
    driver->check(driver->launch(functions.at(name), grid, unsigned(block), params.data(), stream), name);
  }
  void launch_on(CudaDriver::CUstream stream, const char* name, long long threads,
                 std::initializer_list<const void*> args, int block = 128) {
    if (threads <= 0) return;
    std::vector<void*> params;
    for (const void* a : args) params.push_back(const_cast<void*>(a));
    const unsigned grid = unsigned((threads + block - 1) / block);
    driver->check(driver->launch(functions.at(name), grid, unsigned(block), params.data(), stream), name);
  }
  void launch_blocks(const char* name, unsigned grid, int block, std::initializer_list<const void*> args) {
    std::vector<void*> params;
    for (const void* a : args) params.push_back(const_cast<void*>(a));
    driver->check(driver->launch(functions.at(name), grid, unsigned(block), params.data(), stream), name);
  }

  void reset() {
    frame_idx = 0;
    have_prev_cam = false;
    if (driver) {
      memset8(sharc_keys, 0);
      memset8(sharc_rad, 0);
      memset8(sharc_hist, 0);
      ++cache_epoch;
    }
  }

  // -- BVHs -------------------------------------------------------------------------------------------------

  // sorts the n (key, value) pairs in keys[0], vals[0]
  void sort(int n) {
    const unsigned blocks = unsigned((n + kRadixTile - 1) / kRadixTile);
    hist.reserve(*driver, size_t(256) * blocks * 4);
    int count = int(256 * blocks);
    for (int pass = 0; pass < 4; ++pass) {
      int shift = 8 * pass;
      const int in = pass & 1, out = 1 - in;
      unsigned* k_in = keys[in].as<unsigned>();
      unsigned* v_in = vals[in].as<unsigned>();
      unsigned* k_out = keys[out].as<unsigned>();
      unsigned* v_out = vals[out].as<unsigned>();
      unsigned* hp = hist.as<unsigned>();
      launch_blocks("pt_rs_histogram", blocks, 256, {&k_in, &n, &shift, &hp});
      launch_blocks("pt_rs_scan", 1, 1024, {&hp, &count});
      launch_blocks("pt_rs_scatter", blocks, 256, {&k_in, &v_in, &k_out, &v_out, &n, &shift, &hp});
    }
  }

  void reserve_sort(int n) {
    for (int k = 0; k < 2; ++k) {
      keys[k].reserve(*driver, size_t(n) * 4);
      vals[k].reserve(*driver, size_t(n) * 4);
    }
    prim_boxes.reserve(*driver, size_t(n) * 24);
    bounds.reserve(*driver, 24);
  }

  // A tree over the n boxes in prim_boxes: nodes base .. base + 2n - 2 of
  // child/parent/prim/box (parent starts at -1). Leaf boxes only: refit()
  // computes the internal ones.
  void build_tree(int n, int base, int prim_offset, int* child, int* parent, int* prim, float* box) {
    float* pb = prim_boxes.as<float>();
    unsigned* bp = bounds.as<unsigned>();
    unsigned* k0 = keys[0].as<unsigned>();
    unsigned* v0 = vals[0].as<unsigned>();
    launch_blocks("pt_bounds_init", 1, 32, {&bp});
    launch("pt_centroid_bounds", n, {&pb, &n, &bp});
    launch("pt_morton", n, {&pb, &n, &bp, &k0, &v0});
    if (n > 1) {
      sort(n);
      launch("pt_karras", n - 1, {&k0, &n, &base, &child, &parent});
    }
    launch("pt_leaves", n, {&v0, &pb, &n, &base, &prim_offset, &prim, &box});
  }

  void refit(const int* leaves, int first_leaf, int count, const int* parent, const int* child, float* box,
             DeviceBuffer& flags, float* packed = nullptr) {
    memset8(flags, 0);
    int* fp = flags.as<int>();
    launch("pt_refit", count, {&leaves, &first_leaf, &count, &parent, &child, &box, &fp, &packed});
  }

  void build_blas(const float* vertices) {
    const int* tv = tri_vertices.as<int>();
    memset8(blas_parent, 0xff);
    for (int s : mesh_shapes) {
      const PtShape& sh = shapes[s];
      int n = sh.num_tris, first = sh.tri_offset;
      reserve_sort(n);
      float* pb = prim_boxes.as<float>();
      launch("pt_triangle_boxes", n, {&vertices, &tv, &first, &n, &pb});
      build_tree(n, sh.node_offset, sh.tri_offset, blas_child.as<int>(), blas_parent.as<int>(),
                 blas_prim.as<int>(), blas_box.as<float>());
    }
    blas_built = true;
    refit_blas(vertices);  // the boxes and the packed nodes
  }

  void refit_blas(const float* vertices) {
    if (num_leaves <= 0) return;
    const int* tv = tri_vertices.as<int>();
    const int* leaves = blas_leaves.as<int>();
    const int* prim = blas_prim.as<int>();
    float* box = blas_box.as<float>();
    float* packed = blas_node.as<float>();
    int count = num_leaves;
    launch("pt_blas_leaf_boxes", count, {&vertices, &tv, &leaves, &count, &prim, &box, &packed});
    refit(leaves, 0, count, blas_parent.as<int>(), blas_child.as<int>(), box, blas_flags, packed);
  }

  void build_tlas(const PtScene& scene) {
    int n = num_instances;
    reserve_sort(n);
    const size_t nodes = size_t(2 * n - 1);
    tlas_child.reserve(*driver, nodes * 8);
    tlas_box.reserve(*driver, nodes * 24);
    tlas_prim.reserve(*driver, nodes * 4);
    tlas_parent.reserve(*driver, nodes * 4);
    tlas_flags.reserve(*driver, nodes * 4);
    float* pb = prim_boxes.as<float>();
    launch("pt_instance_boxes", n, {&scene, &pb});
    memset32(tlas_parent.ptr, 0xffffffffu, nodes);
    build_tree(n, 0, 0, tlas_child.as<int>(), tlas_parent.as<int>(), tlas_prim.as<int>(), tlas_box.as<float>());
    refit(nullptr, n - 1, n, tlas_parent.as<int>(), tlas_child.as<int>(), tlas_box.as<float>(), tlas_flags);
  }

  // -- the scene --------------------------------------------------------------------------------------------

  // Rebuilds what does not change from frame to frame when the renderer's
  // shapes, instances or textures do. Returns whether it did.
  bool update_scene(const TinyPathTracerScene& sc) {
    std::vector<long long> sig;
    sig.push_back(sc.total_instances);
    sig.push_back(sc.vbo);
    sig.push_back(sc.vertex_bytes);
    for (const auto& s : sc.shapes) {
      sig.insert(sig.end(), {s.vertex_offset, s.num_vertices, (long long)s.index_buffer, s.num_indices,
                             s.primitive_type, s.texture, s.instance_offset, s.num_instances, s.sphere ? 1 : 0});
      if (s.texture >= 0 && s.texture < int(sc.textures.size())) {
        sig.push_back(sc.textures[s.texture].version);
        sig.push_back(sc.textures[s.texture].gl_texture);
      }
    }
    std::vector<float> mats;
    for (const auto& s : sc.shapes) {
      mats.insert(mats.end(), {float(s.material), s.param, s.emission[0], s.emission[1], s.emission[2], s.coat,
                               s.coat_fuzz, s.coat_grazing});
    }
    if (sig == signature) {
      if (mats != materials) {
        materials = mats;
        for (size_t i = 0; i < std::min(shapes.size(), sc.shapes.size()); ++i) {
          shapes[i].material = sc.shapes[i].material;
          shapes[i].param = sc.shapes[i].param;
          for (int a = 0; a < 3; ++a) shapes[i].emission[a] = sc.shapes[i].emission[a];
          shapes[i].coat = sc.shapes[i].material == TINY_MATERIAL_LAMBERTIAN ? sc.shapes[i].coat : 0.f;
          shapes[i].coat_fuzz = sc.shapes[i].coat_fuzz;
          shapes[i].coat_grazing = sc.shapes[i].coat_grazing;
        }
        upload(shapes_buf, shapes.data(), shapes.size() * sizeof(PtShape));
        rebuild_tri_lights();
        update_has_coat();
        ++static_version;
      }
      return false;
    }
    signature = sig;
    materials = mats;

    // shapes and their triangles (absolute vertex indices)
    shapes.assign(sc.shapes.size(), PtShape{});
    mesh_shapes.clear();
    std::vector<int> tris;
    std::vector<int> leaves;
    std::vector<int> indices;
    GLint previous_copy_read = 0;
    glGetIntegerv(GL_COPY_READ_BUFFER_BINDING, &previous_copy_read);
    int nodes = 0;
    for (size_t i = 0; i < sc.shapes.size(); ++i) {
      const TinyPathTracerShapeDesc& d = sc.shapes[i];
      PtShape& s = shapes[i];
      s.kind = -1;
      s.vertex_offset = d.vertex_offset;
      s.texture = (d.texture >= 0 && d.texture < int(sc.textures.size())) ? d.texture : -1;
      s.alpha_test = (s.texture >= 0 && sc.textures[s.texture].alpha) ? 1 : 0;
      s.material = d.material;
      s.param = d.param;
      for (int a = 0; a < 3; ++a) s.emission[a] = d.emission[a];
      s.coat = d.material == TINY_MATERIAL_LAMBERTIAN ? d.coat : 0.f;
      s.coat_fuzz = d.coat_fuzz;
      s.coat_grazing = d.coat_grazing;
      if (d.num_instances <= 0) continue;  // nothing draws it: no BVH, no texture
      if (d.sphere) {
        s.kind = 1;
        continue;
      }
      if (d.primitive_type != B3_GL_TRIANGLES || d.num_indices < 3 || !d.index_buffer) continue;
      indices.resize(d.num_indices);
      glBindBuffer(GL_COPY_READ_BUFFER, d.index_buffer);
      glGetBufferSubData(GL_COPY_READ_BUFFER, 0, GLsizeiptr(d.num_indices) * 4, indices.data());
      const int first = int(tris.size() / 3);
      for (int k = 0; k + 2 < d.num_indices; k += 3) {
        const int a = indices[k], b = indices[k + 1], c = indices[k + 2];
        if (a < 0 || b < 0 || c < 0 || a >= d.num_vertices || b >= d.num_vertices || c >= d.num_vertices) continue;
        tris.insert(tris.end(), {d.vertex_offset + a, d.vertex_offset + b, d.vertex_offset + c});
      }
      s.tri_offset = first;
      s.num_tris = int(tris.size() / 3) - first;
      if (s.num_tris <= 0) continue;
      s.kind = 0;
      s.node_offset = nodes;
      for (int k = 0; k < s.num_tris; ++k) leaves.push_back(nodes + s.num_tris - 1 + k);
      nodes += 2 * s.num_tris - 1;
      mesh_shapes.push_back(int(i));
    }
    glBindBuffer(GL_COPY_READ_BUFFER, GLuint(previous_copy_read));
    total_tris = int(tris.size() / 3);
    total_nodes = nodes;
    num_leaves = int(leaves.size());
    upload(tri_vertices, tris.data(), tris.size() * 4);
    upload(blas_leaves, leaves.data(), leaves.size() * 4);
    const size_t n_nodes = size_t(std::max(nodes, 1));
    blas_child.reserve(*driver, n_nodes * 8);
    blas_box.reserve(*driver, n_nodes * 24);
    blas_prim.reserve(*driver, n_nodes * 4);
    blas_parent.reserve(*driver, n_nodes * 4);
    blas_flags.reserve(*driver, n_nodes * 4);
    blas_node.reserve(*driver, n_nodes * 64);
    blas_built = false;

    // which shape each instance slot draws
    num_instances = sc.total_instances;
    std::vector<int> slot_shape(std::max(num_instances, 1), -1);
    for (size_t i = 0; i < sc.shapes.size(); ++i) {
      const TinyPathTracerShapeDesc& d = sc.shapes[i];
      for (int k = 0; k < d.num_instances; ++k) {
        const int slot = d.instance_offset + k;
        if (slot >= 0 && slot < num_instances) slot_shape[slot] = shapes[i].kind >= 0 ? int(i) : -1;
      }
    }
    upload(inst_shape, slot_shape.data(), slot_shape.size() * 4);
    slot_shape_host = slot_shape;

    // the textures the shapes use, as RGBA8 (rows from v = 0 up, as OpenGL has
    // them), in `texels`, which keeps them from scene to scene: a texture that
    // is there (the same OpenGL texture and version: the renderer's versions
    // are unique) stays where it is; the others are copied in from OpenGL on the
    // GPU (CUDA-OpenGL interop), or, one CUDA cannot map (not RGBA8: RGB8,
    // say), read back through the host. Never every frame: only when the scene
    // changes (this function returns above when it did not).
    std::vector<PtTexture> tex_table(std::max<size_t>(sc.textures.size(), 1), PtTexture{0, 0, 0, 1});
    std::vector<char> used(sc.textures.size(), 0);
    for (const auto& s : shapes) {
      if (s.kind >= 0 && s.texture >= 0 && s.texture < int(used.size())) used[s.texture] = 1;
    }
    GLint previous_texture = 0;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
    struct Wanted {
      size_t i;
      int width, height;
    };
    std::vector<Wanted> wanted;
    size_t live = 0;
    for (size_t i = 0; i < sc.textures.size(); ++i) {
      const TinyPathTracerTextureDesc& d = sc.textures[i];
      if (!used[i] || !d.gl_texture || !glIsTexture(d.gl_texture)) continue;
      glBindTexture(GL_TEXTURE_2D, d.gl_texture);
      GLint tw = 0, th = 0;
      glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &tw);
      glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &th);
      if (tw <= 0 || th <= 0) continue;
      wanted.push_back(Wanted{i, tw, th});
      live += size_t(tw) * th;
    }
    // (once textures no longer used are most of it, all are copied in anew)
    if (texels_used > 2 * live + (size_t(1) << 20)) {
      texture_cache.clear();
      texels_used = 0;
    }
    const size_t kept = texels_used;
    std::vector<size_t> read;  // the textures to copy in
    for (const Wanted& w : wanted) {
      const TinyPathTracerTextureDesc& d = sc.textures[w.i];
      const int filter = d.filtering ? 1 : 0;
      auto it = texture_cache.find(d.gl_texture);
      if (it != texture_cache.end() && it->second.version == d.version && it->second.width == w.width &&
          it->second.height == w.height) {
        tex_table[w.i] = PtTexture{int(it->second.offset), w.width, w.height, filter};
        continue;
      }
      texture_cache[d.gl_texture] = CachedTexture{d.version, texels_used, w.width, w.height};
      tex_table[w.i] = PtTexture{int(texels_used), w.width, w.height, filter};
      texels_used += size_t(w.width) * w.height;
      read.push_back(w.i);
    }
    // room for them, keeping what is there
    const size_t need = std::max<size_t>(texels_used, 1) * 4;
    if (need > texels.bytes) {
      DeviceBuffer bigger;
      bigger.reserve(*driver, std::max(need, texels.bytes + texels.bytes / 2));
      driver->make_current();
      if (texels.ptr && kept) {
        driver->check(driver->cuMemcpyDtoDAsync(bigger.ptr, texels.ptr, kept * 4, stream), "cuMemcpyDtoD(texels)");
        driver->check(driver->cuStreamSynchronize(stream), "cuStreamSynchronize");  // before the old one goes
      }
      std::swap(texels.ptr, bigger.ptr);
      std::swap(texels.bytes, bigger.bytes);
      std::swap(texels.driver, bigger.driver);
    }
    if (texels_used == 0) {
      const unsigned white = 0xffffffffu;
      upload(texels, &white, 4);
    }
    std::vector<size_t> through_host;
    if (driver->cuGraphicsGLRegisterImage && driver->cuGraphicsSubResourceGetMappedArray && driver->cuMemcpy2DAsync) {
      driver->make_current();
      std::vector<CudaDriver::CUgraphicsResource> resources;
      std::vector<size_t> mapped;  // their textures
      for (size_t i : read) {
        CudaDriver::CUgraphicsResource r = nullptr;
        if (driver->cuGraphicsGLRegisterImage(&r, sc.textures[i].gl_texture, GL_TEXTURE_2D, kRegisterReadOnly) == 0 &&
            r) {
          resources.push_back(r);
          mapped.push_back(i);
        } else {
          through_host.push_back(i);
        }
      }
      if (!resources.empty()) {
        const bool ok = driver->cuGraphicsMapResources(unsigned(resources.size()), resources.data(), stream) == 0;
        for (size_t k = 0; k < mapped.size(); ++k) {
          const PtTexture& t = tex_table[mapped[k]];
          CudaDriver::CUarray array = nullptr;
          bool copied = ok && driver->cuGraphicsSubResourceGetMappedArray(&array, resources[k], 0, 0) == 0;
          if (copied) {
            CudaDriver::CUDA_MEMCPY2D c{};
            c.srcMemoryType = 3;  // array
            c.srcArray = array;
            c.dstMemoryType = 2;  // device
            c.dstDevice = texels.ptr + CUdeviceptr(size_t(t.offset) * 4);
            c.dstPitch = size_t(t.width) * 4;
            c.WidthInBytes = size_t(t.width) * 4;
            c.Height = size_t(t.height);
            copied = driver->cuMemcpy2DAsync(&c, stream) == 0;
          }
          if (!copied) through_host.push_back(mapped[k]);
        }
        if (ok) driver->cuGraphicsUnmapResources(unsigned(resources.size()), resources.data(), stream);
        for (CudaDriver::CUgraphicsResource r : resources) driver->cuGraphicsUnregisterResource(r);
      }
    } else {
      through_host = read;
    }
    if (!through_host.empty()) {
      GLint previous_pack_buffer = 0, previous_pack_alignment = 4;
      glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &previous_pack_buffer);
      glGetIntegerv(GL_PACK_ALIGNMENT, &previous_pack_alignment);
      glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
      glPixelStorei(GL_PACK_ALIGNMENT, 4);
      std::vector<unsigned> pixels;
      for (size_t i : through_host) {
        const PtTexture& t = tex_table[i];
        pixels.resize(size_t(t.width) * t.height);
        glBindTexture(GL_TEXTURE_2D, sc.textures[i].gl_texture);
        glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        driver->make_current();
        driver->check(driver->cuMemcpyHtoDAsync(texels.ptr + CUdeviceptr(size_t(t.offset) * 4), pixels.data(),
                                                pixels.size() * 4, stream),
                      "cuMemcpyHtoD(texture)");
      }
      glBindBuffer(GL_PIXEL_PACK_BUFFER, GLuint(previous_pack_buffer));
      glPixelStorei(GL_PACK_ALIGNMENT, previous_pack_alignment);
    }
    glBindTexture(GL_TEXTURE_2D, GLuint(previous_texture));
    upload(textures, tex_table.data(), tex_table.size() * sizeof(PtTexture));
    if (shapes.empty()) shapes.push_back(PtShape{-1});
    upload(shapes_buf, shapes.data(), shapes.size() * sizeof(PtShape));

    have_prev_instances = false;
    rebuild_tri_lights();
    update_has_coat();
    reset();
    ++static_version;
    return true;
  }

  void update_has_coat() {
    has_coat = false;
    for (const PtShape& sh : shapes) {
      has_coat |= sh.kind >= 0 && sh.material == TINY_MATERIAL_GLASS && sh.param <= 1.0001f;
      has_coat |= sh.kind >= 0 && sh.material == TINY_MATERIAL_LAMBERTIAN && sh.coat > 0.f;
    }
  }

  // the triangles of the instances of emissive meshes, to sample as lights
  void rebuild_tri_lights() {
    std::vector<int> ids;
    for (int slot = 0; slot < num_instances && slot < int(slot_shape_host.size()); ++slot) {
      const int shape = slot_shape_host[slot];
      if (shape < 0 || shape >= int(shapes.size())) continue;
      const PtShape& sh = shapes[shape];
      if (sh.material != TINY_MATERIAL_EMISSIVE || sh.kind != 0) continue;
      for (int k = 0; k < sh.num_tris; ++k) ids.insert(ids.end(), {slot, sh.tri_offset + k});
    }
    tri_light_count = int(ids.size() / 2);
    upload(tri_light_ids, ids.data(), ids.size() * 4);
    tri_lights.reserve(*driver, size_t(std::max(tri_light_count, 1)) * 64);
    tri_light_cdf.reserve(*driver, size_t(std::max(tri_light_count, 1)) * 4);
  }

  // -- lights -----------------------------------------------------------------------------------------------

  void make_default_lights(int up_axis) {
    PtLights L{};
    float up[3] = {0.f, 0.f, 0.f}, first[3] = {0.f, 0.f, 0.f}, second[3] = {0.f, 0.f, 0.f};
    up[up_axis] = 1.f;
    int axes[2], k = 0;
    for (int a = 0; a < 3; ++a)
      if (a != up_axis) axes[k++] = a;
    first[axes[0]] = 1.f;
    second[axes[1]] = 1.f;
    const float el = 50.f * float(M_PI) / 180.f, az = 35.f * float(M_PI) / 180.f;
    for (int a = 0; a < 3; ++a) {
      L.up[a] = up[a];
      L.sun_dir[a] = std::cos(el) * (std::cos(az) * first[a] + std::sin(az) * second[a]) + std::sin(el) * up[a];
    }
    const float sky = default_sky, sun = default_sun;
    set3(L.sky_zenith, 0.28f * sky, 0.38f * sky, 0.58f * sky);
    set3(L.sky_horizon, 0.62f * sky, 0.66f * sky, 0.72f * sky);
    set3(L.sky_ground, 0.22f * sky, 0.21f * sky, 0.20f * sky);
    L.sun_on = 1;
    L.sun_cos = std::cos(1.5f * float(M_PI) / 180.f);
    set3(L.sun_radiance, 0.95f * sun, 0.90f * sun, 0.82f * sun);
    set3(L.sun_disk, 8.f * 0.95f * sun, 8.f * 0.90f * sun, 8.f * 0.82f * sun);
    lights = L;
  }

  void custom_lights() {
    if (!default_lights) return;
    default_lights = false;
    const PtLights old = lights;
    lights = PtLights{};
    for (int a = 0; a < 3; ++a) lights.up[a] = old.up[a];
    if (lights.up[0] == 0.f && lights.up[1] == 0.f && lights.up[2] == 0.f) lights.up[1] = 1.f;
    reset();
  }

  void update_lights(int up_axis) {
    if (up_axis < 0 || up_axis > 2) up_axis = 1;
    if (default_lights) {
      if (up_axis != lights_axis) {
        make_default_lights(up_axis);
        lights_axis = up_axis;
        reset();
      }
    } else if (up_axis != lights_axis) {
      for (int a = 0; a < 3; ++a) lights.up[a] = a == up_axis ? 1.f : 0.f;
      lights_axis = up_axis;
    }
  }

  // -- the frame --------------------------------------------------------------------------------------------

  static PtCamera camera(const float* view, const float* proj, int width, int height) {
    PtCamera c{};
    float right[3], up[3], back[3], t[3] = {view[12], view[13], view[14]};
    for (int i = 0; i < 3; ++i) {
      right[i] = view[i * 4 + 0];
      up[i] = view[i * 4 + 1];
      back[i] = view[i * 4 + 2];
      c.eye[i] = -(view[i * 4 + 0] * t[0] + view[i * 4 + 1] * t[1] + view[i * 4 + 2] * t[2]);
    }
    auto normalize = [](float* v) {
      const float l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
      if (l > 0.f)
        for (int i = 0; i < 3; ++i) v[i] /= l;
    };
    normalize(right);
    normalize(up);
    normalize(back);
    const float tan_half = proj[5] != 0.f ? 1.f / proj[5] : 1.f;
    c.d = 0.5f * float(height) / tan_half;
    for (int i = 0; i < 3; ++i) {
      c.u[i] = right[i];
      c.v[i] = up[i];
      c.w[i] = -back[i];
      c.corner[i] = c.w[i] * c.d - right[i] * (0.5f * width) + up[i] * (0.5f * height);
    }
    return c;
  }

  void resize(int width, int height, int output_width, int output_height) {
    if (width == w && height == h && output_width == out_w && output_height == out_h) return;
    out_w = output_width;
    out_h = output_height;
    w = width;
    h = height;
    const size_t n = size_t(w) * h;
    const CudaDriver& d = *driver;
    for (int k = 0; k < 2; ++k) {
      g_pos[k].reserve(d, n * 16);
      g_norm[k].reserve(d, n * 16);
      g_inst[k].reserve(d, n * 4);
      hist_diff[k].reserve(d, n * 16);
      hist_spec[k].reserve(d, n * 16);
      hist_albedo[k].reserve(d, n * 16);
      hist_mom[k].reserve(d, n * 8);
      hist_len[k].reserve(d, n * 4);
    }
    g_albedo.reserve(d, n * 16);
    g_depth.reserve(d, n * 4);
    g_mat.reserve(d, n * 4);
    g_coat.reserve(d, n * 4);
    res_init.reserve(d, n * sizeof(PtReservoir));
    res_a.reserve(d, n * sizeof(PtReservoir));
    res_b.reserve(d, n * sizeof(PtReservoir));
    memset8(res_a, 0);
    curr_diff.reserve(d, n * 16);
    curr_spec.reserve(d, n * 16);
    var_a.reserve(d, n * 4);
    var_b.reserve(d, n * 4);
    den_a.reserve(d, n * 16);
    den_b.reserve(d, n * 16);
    spec_a.reserve(d, n * 16);
    spec_b.reserve(d, n * 16);
    color.reserve(d, n * 16);
    taa[0].reserve(d, size_t(out_w) * out_h * 16);
    taa[1].reserve(d, size_t(out_w) * out_h * 16);
    if (!is_worker) mean.reserve(d, size_t(out_w) * out_h * 16);
    const int tile = sharc_tile(w, h, out_w);
    const size_t tiles = size_t((w + tile - 1) / tile) * ((h + tile - 1) / tile);
    sharc_samples.reserve(d, tiles * kSharcTileBytes);
    (is_worker ? shade_packed : shade_in).reserve(d, n * 16);
    (is_worker ? shade_packed_spec : shade_in_spec).reserve(d, n * 16);
    frame_idx = 0;
    have_prev_cam = false;
  }

  PtBuffers buffers() {
    PtBuffers b{};
    b.g_pos = g_pos[gi].as<float>();
    b.g_norm = g_norm[gi].as<float>();
    b.g_inst = g_inst[gi].as<int>();
    b.g_albedo = g_albedo.as<float>();
    b.g_depth = g_depth.as<float>();
    b.g_mat = g_mat.as<int>();
    b.prev_g_pos = g_pos[1 - gi].as<float>();
    b.prev_g_norm = g_norm[1 - gi].as<float>();
    b.prev_g_inst = g_inst[1 - gi].as<int>();
    b.res_init = res_init.as<PtReservoir>();
    b.res_prev = res_a.as<PtReservoir>();
    b.res_out = res_b.as<PtReservoir>();
    b.res_final = res_a.as<PtReservoir>();
    b.curr_diff = curr_diff.as<float>();
    b.curr_spec = curr_spec.as<float>();
    b.prev_hist_diff = hist_diff[hi].as<float>();
    b.prev_hist_spec = hist_spec[hi].as<float>();
    b.prev_hist_mom = hist_mom[hi].as<float>();
    b.prev_hist_len = hist_len[hi].as<float>();
    b.hist_diff = hist_diff[1 - hi].as<float>();
    b.hist_spec = hist_spec[1 - hi].as<float>();
    b.hist_mom = hist_mom[1 - hi].as<float>();
    b.hist_len = hist_len[1 - hi].as<float>();
    b.var = var_a.as<float>();
    b.prev_hist_albedo = hist_albedo[hi].as<float>();
    b.hist_albedo = hist_albedo[1 - hi].as<float>();
    b.sharc_keys = sharc_keys.as<unsigned long long>();
    b.sharc_rad = sharc_rad.as<float>();
    b.sharc_hist = sharc_hist.as<float>();
    b.sharc_accum = sharc_accum.as<float>();
    b.sharc_cnt = sharc_cnt.as<int>();
    b.sharc_samples = sharc_samples.as<float>();
    b.shade_packed = nullptr;
    b.shade_packed_spec = nullptr;
    b.g_coat = g_coat.as<float>();
    b.still = still_buf.as<unsigned long long>();
    if (moving_count.ptr) {
      b.moving_boxes = moving_buf.as<float>();
      b.moving_count = moving_count.as<int>();
    }
    if (tiles.active) {
      b.tile_of = tile_of_buf.as<int>();
      b.tile_cam = tile_cam_buf.as<PtCamera>();
      b.tile_prev = tile_prev_buf.as<PtCamera>();
      b.tile_info = tile_info_buf.as<int>();
      b.tile_proj = tile_proj_buf.as<float>();
      b.tile_vis = tile_vis_buf.as<unsigned>();
      b.tile_words = tiles.words;
      b.tile_looks = light_sets.empty() ? nullptr : tile_looks.as<PtLook>();
      b.tile_light_cdf = have_tile_cdf ? tile_light_cdf.as<float>() : nullptr;
    }
    return b;
  }

  // the cache paths of the frame (paths of them): on the aux stream
  // (alongside what comes next) or on this GPU's stream
  void cache_paths(PtScene& scene, const PtLights& L, const PtFrame& f, PtBuffers& b, int paths, bool alongside) {
    if (alongside) {
      record(ev_aux_go);
      wait(ev_aux_go, aux_stream);
      launch_on(aux_stream, "pt_sharc_update", paths, {&scene, &L, &f, &b});
      record(ev_aux_done, aux_stream);
    } else {
      launch("pt_sharc_update", paths, {&scene, &L, &f, &b});
    }
  }
  // the cache paths' samples into the cache, once they are traced
  void cache_insert(PtBuffers& b, int paths, bool alongside) {
    if (alongside) wait(ev_aux_done);
    int samples = paths * 4;
    launch("pt_sharc_insert", samples, {&b, &samples});
    launch("pt_sharc_resolve", kSharcTableSize, {&b}, 256);
  }
  // whether this frame's cache paths go alongside the shading: never on a
  // frame without a cache (the first after a reset); else as measured (see
  // kTrialEvery)
  bool cache_alongside() {
    const auto now = std::chrono::steady_clock::now();
    if (have_last_render && last_counted) {
      const int k = last_alongside ? 1 : 0;
      trial_ms[k] += std::chrono::duration<double, std::milli>(now - last_render).count();
      ++trial_n[k];
    }
    last_render = now;
    have_last_render = true;
    bool mode = alongside_choice;
    bool counted = false;
    if (!aux_stream || frame_idx == 0) {
      mode = false;
    } else if (frame_idx >= kTrialStart) {
      const int c = (frame_idx - kTrialStart) % kTrialEvery;
      if (c == 2 * kTrialFrames && trial_n[0] > 0 && trial_n[1] > 0) {
        // the trial is over: keep the faster way (by 5%)
        const double ms[2] = {trial_ms[0] / trial_n[0], trial_ms[1] / trial_n[1]};
        const int now_k = alongside_choice ? 1 : 0;
        if (ms[1 - now_k] < 0.95 * ms[now_k]) alongside_choice = !alongside_choice;
        trial_ms[0] = trial_ms[1] = 0.0;
        trial_n[0] = trial_n[1] = 0;
        mode = alongside_choice;
      } else if (c < 2 * kTrialFrames) {
        mode = c < kTrialFrames ? alongside_choice : !alongside_choice;
        counted = c % kTrialFrames >= kTrialFrames / 2;
      }
    }
    last_alongside = mode;
    last_counted = counted;
    return mode;
  }

  // G-buffer and ReSTIR, of the whole frame (on each GPU: the same)
  void gbuffer_restir(PtScene& scene, const PtLights& L, const PtFrame& f, PtBuffers& b) {
    const long long pixels = (long long)w * h;
    launch("pt_gbuffer", pixels, {&scene, &L, &f, &b});
    if (L.lamp_on || tile_lamps || scene.tri_light_count > 0) {  // ReSTIR: a lamp, or the emissive triangles
      launch("pt_restir_initial", pixels, {&scene, &L, &f, &b});
      launch("pt_restir_reuse", pixels, {&scene, &L, &f, &b});
      std::swap(res_a.ptr, res_b.ptr);
      std::swap(res_a.bytes, res_b.bytes);
      b = buffers();
    }
  }
  void timer(int k) {
    if (ev_time[k]) record(ev_time[k]);
  }
  // the time from event a to b, last frame (ms), or -1 if not there yet
  float elapsed(int a, int b) {
    if (!ev_time[a] || !ev_time[b] || !driver->cuEventElapsedTime) return -1.f;
    driver->make_current();
    float ms = 0.f;
    return driver->cuEventElapsedTime(&ms, ev_time[a], ev_time[b]) == 0 ? ms : -1.f;
  }
  // moves the split toward equal shading times on the two GPUs, from last
  // frame's (rows cost what is in them: sky is cheap, glass is not)
  void balance() {
    if (!timed || !worker) return;
    const float mine_ms = elapsed(0, 1), theirs_ms = worker->elapsed(0, 1);
    if (mine_ms < 0.f || theirs_ms < 0.f) return;
    const float mine = std::max(mine_ms, 1e-3f) / std::max(split_frac, 1e-3f);  // for all the rows
    const float theirs = std::max(theirs_ms, 1e-3f) / std::max(1.f - split_frac, 1e-3f);
    const float target = theirs / (mine + theirs);
    split_frac = std::min(0.95f, std::max(0.05f, 0.75f * split_frac + 0.25f * target));
  }

  // The frame. With a worker (wscene its scene), each GPU traces its part
  // of the cache paths and of the shading; see `worker`.
  // Tiled rendering: the tiles of an image of width x height (the OpenGL
  // viewport, at vp_x, vp_y): their cameras, rectangles (their viewport_dims,
  // OpenGL's: from the bottom; here from the top, and maybe partly off the
  // image) and the instances each sees (internal_visual_instances, the
  // renderer's slots; none listed: all), to the GPU. A tile (by its id: the
  // caller's, else its index) keeps last frame as its history while its
  // camera sees the same view, also when it moved or changed size on the
  // image (zooming the tiles): the kernels read the history from where it
  // was (PtFrame::pv_*).
  void set_tiles(const std::vector<TinyViewportTile>& vt, int width, int height, int vp_x, int vp_y) {
    Tiles& T = tiles;
    const int n = int(vt.size());
    T.cams.resize(n);
    T.prev.resize(n);
    T.info.assign(size_t(n) * 24, 0);
    T.proj.resize(size_t(n) * 2);
    unsigned long long layout = 1469598103934665603ull;
    auto mix = [&layout](long long v) { layout = (layout ^ (unsigned long long)v) * 1099511628211ull; };
    mix(width);
    mix(height);
    mix(num_instances);
    // (the pose: d and corner follow the tile's size)
    auto same_pose = [](const PtCamera& a, const PtCamera& b) {
      return std::memcmp(a.eye, b.eye, sizeof(a.eye)) == 0 && std::memcmp(a.u, b.u, sizeof(a.u)) == 0 &&
             std::memcmp(a.v, b.v, sizeof(a.v)) == 0 && std::memcmp(a.w, b.w, sizeof(a.w)) == 0;
    };
    // (moved, as trace() has it without tiles: turns under a quarter degree a frame are not)
    auto moved = [](const PtCamera& a, const PtCamera& b) {
      float d2 = 0.f, e2 = 0.f, dir = 0.f;
      for (int i = 0; i < 3; ++i) {
        d2 += (a.eye[i] - b.eye[i]) * (a.eye[i] - b.eye[i]);
        e2 += a.eye[i] * a.eye[i];
        dir += a.w[i] * b.w[i];
      }
      return std::sqrt(d2) > 1e-6f * std::max(1.f, std::sqrt(e2)) || dir < 0.99999f;
    };
    T.subsets = false;
    std::map<int, TileSeen> seen;
    for (int t = 0; t < n; ++t) {
      const TinyViewportTile& tile = vt[t];
      const int id = tile.id >= 0 ? tile.id : t;
      const int tw = std::max(1, tile.viewport_dims[2]), th = std::max(1, tile.viewport_dims[3]);
      const int x0 = tile.viewport_dims[0] - vp_x, y0 = height - (tile.viewport_dims[1] - vp_y + th);
      const int cx0 = std::max(x0, 0), cy0 = std::max(y0, 0);
      const int cx1 = std::min(x0 + tw, width), cy1 = std::min(y0 + th, height);
      const std::array<int, 8> rect = {x0, y0, tw, th, cx0, cy0, std::max(cx0, cx1), std::max(cy0, cy1)};
      const bool all = tile.visual_instances.empty();
      const auto last = T.seen.find(id);
      const bool hist = T.was_active && frame_idx > 0 && last != T.seen.end() && !seen.count(id);
      T.cams[t] = camera(tile.view_matrix.data(), tile.projection_matrix.data(), tw, th);
      T.prev[t] = hist ? last->second.cam : T.cams[t];
      // its light set (scenes of their own; -1: the frame's lights)
      const int set = tile.lights >= 0 && tile.lights < int(light_sets.size()) ? tile.lights : -1;
      // still: its camera, its place and its lights as last frame (any change restarts its averaging)
      const bool still = hist && same_pose(T.cams[t], T.prev[t]) && last->second.rect == rect &&
                         last->second.set == set;
      const int still_frames = still ? std::min(last->second.still + 1, 1 << 30) : 0;
      int* in = &T.info[size_t(t) * 24];
      for (int a = 0; a < 8; ++a) in[a] = rect[a];
      in[8] = all ? 1 : 0;
      in[9] = hist ? 1 : 0;
      in[10] = id;
      in[11] = hist && moved(T.cams[t], T.prev[t]) ? 1 : 0;
      for (int a = 0; a < 8; ++a) in[12 + a] = hist ? last->second.rect[a] : rect[a];
      in[20] = still_frames;
      in[21] = set;
      // frozen (the caller's choice: nothing in it changes): not traced, its last image kept; only where it was
      // traced last frame, with the same camera and lights (else there is no image of it to keep)
      in[22] = tile.frozen && still ? 1 : 0;
      T.subsets |= !all;
      T.proj[2 * t] = tile.projection_matrix[10];
      T.proj[2 * t + 1] = tile.projection_matrix[14];
      seen[id] = TileSeen{T.cams[t], rect, still_frames, set};
      for (int a = 0; a < 4; ++a) mix(rect[a]);
      mix(all ? -1 : (long long)tile.internal_visual_instances.size());
      if (!all) {
        for (int slot : tile.internal_visual_instances) mix(slot);
      }
    }
    T.count = n;
    T.seen.swap(seen);
    if (!T.have_layout || layout != T.layout) {
      // the pixels' tiles (a later tile over an earlier one) and the instances each sees
      std::vector<int> tile_of(size_t(width) * height, -1);
      for (int t = 0; t < n; ++t) {
        const int* in = &T.info[size_t(t) * 24];
        for (int y = in[5]; y < in[7]; ++y) std::fill(&tile_of[size_t(y) * width + in[4]], &tile_of[size_t(y) * width + in[6]], t);
      }
      upload(tile_of_buf, tile_of.data(), tile_of.size() * 4);
      T.words = std::max(1, (num_instances + 31) / 32);
      std::vector<unsigned> vis(size_t(n) * T.words, 0u);
      for (int t = 0; t < n; ++t) {
        for (int slot : vt[t].internal_visual_instances) {
          if (slot >= 0 && slot < num_instances) vis[size_t(t) * T.words + slot / 32] |= 1u << (slot % 32);
        }
      }
      upload(tile_vis_buf, vis.data(), vis.size() * 4);
      T.layout = layout;
      T.have_layout = true;
    }
    upload(tile_cam_buf, T.cams.data(), T.cams.size() * sizeof(PtCamera));
    upload(tile_prev_buf, T.prev.data(), T.prev.size() * sizeof(PtCamera));
    upload(tile_info_buf, T.info.data(), T.info.size() * 4);
    upload(tile_proj_buf, T.proj.data(), T.proj.size() * 4);
  }

  // the settings that change the traced image (not the exposure, the
  // tonemapping or the view, which come after the averaging)
  static std::array<float, 20> knobs(const TinyPathTracer& t) {
    return {t.denoise ? 1.f : 0.f, t.firefly_clamp, t.taa_blend, t.taa_clamp, t.taau_sharpness, t.taau_floor,
            t.history_frames, t.spec_history_frames, float(t.specular_bounces), float(t.denoise_passes),
            t.sun_scale, t.sky_scale, t.lamp_scale, t.converge ? 1.f : 0.f, t.converge_after, t.scale,
            t.history_clamp, float(t.moving_history), float(t.coat_samples)};
  }

  void trace(PtScene& scene, PtScene* wscene, const TinyPathTracerScene& sc, int width, int height, int output_width,
             int output_height, int tonemap,
             float exposure, bool use_denoiser, float clamp_indirect, const TinyPathTracer& settings) {
    Impl* wk = wscene ? worker.get() : nullptr;
    resize(width, height, output_width, output_height);
    if (wk) wk->resize(width, height, output_width, output_height);  // (the cache's tiles follow the output)
    PtFrame f{};
    f.width = w;
    f.height = h;
    f.tonemap = tonemap;
    f.exposure = exposure;
    f.contrast = settings.contrast;
    f.saturation = settings.saturation;
    f.cam = camera(sc.view, sc.projection, w, h);
    f.proj_m10 = sc.projection[10];
    f.proj_m14 = sc.projection[14];
    f.write_depth = 1;
    f.clamp_indirect = clamp_indirect;
    f.taa_blend = std::min(std::max(settings.taa_blend, 0.01f), 1.f);
    f.taa_clamp = std::max(settings.taa_clamp, 0.f);
    f.taau_sharpness = std::max(settings.taau_sharpness, 0.1f);
    f.taau_floor = std::min(std::max(settings.taau_floor, 0.f), 1.f);
    f.history_frames = std::max(settings.history_frames, 1.f);
    f.spec_history_frames = std::max(settings.spec_history_frames, 1.f);
    f.history_clamp = std::max(settings.history_clamp, 0.f);
    f.moving_history = std::max(settings.moving_history, 0);
    f.spec_bounces = std::min(std::max(settings.specular_bounces, 1), 32);
    f.coat_samples = std::min(std::max(settings.coat_samples, 1), 16);
    f.view = settings.view;
    // tiled rendering: the kernels take each pixel's tile's camera and
    // rectangle (tile_view); the frame's are the first tile's, and the image
    f.vp_tiles = tiles.active ? tiles.count : 0;
    f.vp_tile = -1;
    f.vp_cache = -1;
    f.vp_x0 = 0; f.vp_y0 = 0; f.vp_w = w; f.vp_h = h;
    f.vp_cx0 = 0; f.vp_cy0 = 0; f.vp_cx1 = w; f.vp_cy1 = h;
    f.vp_hist = 1;
    f.pv_x0 = 0; f.pv_y0 = 0; f.pv_w = w; f.pv_h = h;
    f.pv_cx0 = 0; f.pv_cy0 = 0; f.pv_cx1 = w; f.pv_cy1 = h;
    if (tiles.active != tiles.was_active) have_prev_cam = false;  // (from or to tiles: no history)
    if (tiles.active && tiles.count > 0) {
      f.cam = tiles.cams[0];
      f.proj_m10 = tiles.proj[0];
      f.proj_m14 = tiles.proj[1];
    }
    if (have_prev_cam) {
      f.prev = prev_cam;
      float moved = 0.f, eye = 0.f, dir = 0.f;
      for (int i = 0; i < 3; ++i) {
        moved += (f.cam.eye[i] - prev_cam.eye[i]) * (f.cam.eye[i] - prev_cam.eye[i]);
        eye += f.cam.eye[i] * f.cam.eye[i];
        dir += f.cam.w[i] * prev_cam.w[i];
      }
      f.cam_moved = (std::sqrt(moved) > 1e-6f * std::max(1.f, std::sqrt(eye)) || dir < 0.99999f) ? 1 : 0;
      if (tiles.active) f.cam_moved = 0;  // (each tile's own: tile_view)
    } else {
      f.prev = f.cam;
      f.cam_moved = 0;
      frame_idx = 0;
    }
    if (frame_idx > 0) gi = 1 - gi;  // last frame's G-buffer is what this one reprojects into
    if (wk) wk->gi = gi;
    f.frame_idx = frame_idx;
    // averaging: it starts when nothing has changed for converge_after
    // seconds, in frames at the recent frame rate
    {
      const auto now = std::chrono::steady_clock::now();
      if (have_last_trace) {
        const double dt = std::chrono::duration<double>(now - last_trace).count();
        if (dt > 0.0 && dt < 1.0) frame_period = 0.9 * frame_period + 0.1 * dt;
      }
      last_trace = now;
      have_last_trace = true;
      const std::array<float, 20> k = knobs(settings);
      const bool knobs_changed = !have_knobs || k != last_knobs;
      last_knobs = k;
      have_knobs = true;
      // (any change of the camera: cam_moved overlooks turns under a quarter
      // degree a frame, which averaging would smear. With tiles, each tile
      // restarts its own averaging when its camera or its place changes:
      // pt_converge, by the tile's still frames)
      const bool cam_changed =
          !have_prev_cam || (!tiles.active && std::memcmp(&f.cam, &prev_cam, sizeof(PtCamera)) != 0);
      f.still_reset = (frame_idx == 0 || cam_changed || knobs_changed) ? 1 : 0;
      f.converge_delay = settings.converge
                             ? int(std::ceil(std::max(settings.converge_after, 0.f) / std::max(frame_period, 1e-4)))
                             : -1;
    }
    f.jitter_x = halton(frame_idx % 16 + 1, 2);
    f.jitter_y = halton(frame_idx % 16 + 1, 3);
    const long long pixels = (long long)w * h;
    const int tile = sharc_tile(w, h, out_w);
    const int tw = (w + tile - 1) / tile, th = (h + tile - 1) / tile;
    f.sharc_tile = tile;
    f.shade_y0 = 0;
    f.shade_y1 = h;
    f.tile_y0 = 0;
    f.tile_y1 = th;
    PtLights L = lights;
    for (int a = 0; a < 3; ++a) {
      L.sun_radiance[a] *= settings.sun_scale;
      L.sun_disk[a] *= settings.sun_scale;
      L.sky_zenith[a] *= settings.sky_scale;
      L.sky_horizon[a] *= settings.sky_scale;
      L.sky_ground[a] *= settings.sky_scale;
      L.lamp_emit[a] *= settings.lamp_scale;
    }
    L.bg_on = background_on ? 1 : 0;
    for (int k = 0; k < 12; ++k) L.bg[k] = background[k];
    // tiles with scenes of their own: their light sets, scaled as the frame's
    tile_lamps = false;
    if (tiles.active && !light_sets.empty()) {
      std::vector<PtLook> looks = light_sets;
      for (PtLook& look : looks) {
        PtLights& l = look.lights;
        for (int a = 0; a < 3; ++a) {
          l.sun_radiance[a] *= settings.sun_scale;
          l.sun_disk[a] *= settings.sun_scale;
          l.sky_zenith[a] *= settings.sky_scale;
          l.sky_horizon[a] *= settings.sky_scale;
          l.sky_ground[a] *= settings.sky_scale;
          l.lamp_emit[a] *= settings.lamp_scale;
        }
        tile_lamps |= l.lamp_on != 0;
      }
      upload(tile_looks, looks.data(), looks.size() * sizeof(PtLook));
    }
    PtBuffers b = buffers();
    PtBuffers wb{};
    if (wk) wb = wk->buffers();

    // this GPU's rows, and the worker's
    PtFrame mine = f, theirs = f;
    if (wk && h >= 2) {
      balance();
      const int rows = std::min(h - 1, std::max(1, int(std::lround(split_frac * h))));
      mine.shade_y1 = theirs.shade_y0 = rows;
    } else {
      wk = nullptr;
    }

    // 1. the radiance cache's paths, all of them on each GPU (the same
    // samples). When they take long, they go on the aux stream, alongside the
    // G-buffer and the shading (they only read the cache, as those do), and
    // their samples go into the cache after the shading, which so reads last
    // frame's cache; else before the shading. (The worker does as this GPU
    // decides: the two caches stay the same.)
    const bool alongside = cache_alongside() && (!wk || wk->aux_stream);
    if (alongside) {
      if (wk) wk->cache_paths(*wscene, L, f, wb, tw * th, true);
      cache_paths(scene, L, f, b, tw * th, true);
    }
    // 2. G-buffer, and ReSTIR DI for the lamp: the whole frame, on each GPU
    if (wk) wk->gbuffer_restir(*wscene, L, f, wb);
    gbuffer_restir(scene, L, f, b);
    if (!alongside) {
      if (wk) {
        wk->cache_paths(*wscene, L, f, wb, tw * th, false);
        wk->cache_insert(wb, tw * th, false);
      }
      cache_paths(scene, L, f, b, tw * th, false);
      cache_insert(b, tw * th, false);
    }
    // 3. shading: each GPU its rows. The worker's, packed (a float4 a pixel),
    // go in bands to this GPU on its copy stream as it shades the next band;
    // this GPU unpacks them into curr_diff and curr_spec.
    if (wk) {
      PtBuffers packed = wb;
      packed.shade_packed = wk->shade_packed.as<float>();
      packed.shade_packed_spec = has_coat ? wk->shade_packed_spec.as<float>() : nullptr;
      const int y0 = theirs.shade_y0, y1 = theirs.shade_y1;
      const int bands = std::max(1, std::min(kShadeBands, y1 - y0));
      wk->timer(0);
      for (int k = 0; k < bands; ++k) {
        PtFrame band = theirs;
        band.shade_y0 = y0 + (y1 - y0) * k / bands;
        band.shade_y1 = y0 + (y1 - y0) * (k + 1) / bands;
        wk->launch("pt_shade", (long long)w * (band.shade_y1 - band.shade_y0), {wscene, &L, &band, &packed});
        wk->record(wk->ev_band[k]);
        wk->wait(wk->ev_band[k], wk->copy_stream);
        const size_t from = size_t(band.shade_y0) * w * 16, bytes = size_t(band.shade_y1 - band.shade_y0) * w * 16;
        wk->peer_copy(shade_in.ptr + from, *driver, wk->shade_packed.ptr + from, *wk->driver, bytes,
                      wk->copy_stream);
        if (has_coat) {
          wk->peer_copy(shade_in_spec.ptr + from, *driver, wk->shade_packed_spec.ptr + from, *wk->driver, bytes,
                        wk->copy_stream);
        }
      }
      wk->timer(1);
      wk->record(wk->ev_copied, wk->copy_stream);
      if (alongside) wk->cache_insert(wb, tw * th, true);
    }
    timer(0);
    launch("pt_shade", (long long)w * (mine.shade_y1 - mine.shade_y0), {&scene, &L, &mine, &b});
    timer(1);
    if (alongside) cache_insert(b, tw * th, true);
    if (wk) {
      wait(wk->ev_copied);
      const float* in = shade_in.as<float>();
      const float* in_spec = has_coat ? shade_in_spec.as<float>() : nullptr;
      launch("pt_unpack_shade", (long long)w * (theirs.shade_y1 - theirs.shade_y0), {&theirs, &b, &in, &in_spec});
      record(ev_done);
      timed = true;
    } else {
      timed = false;
    }
    // 4. temporal accumulation (the rest on this GPU, of the whole frame)
    launch("pt_temporal", pixels, {&scene, &f, &b});
    hi = 1 - hi;
    // 5. a-trous
    const float* src = hist_diff[hi].as<float>();
    const float* var_in = var_a.as<float>();
    if (use_denoiser) {
      float* dsts[2] = {den_a.as<float>(), den_b.as<float>()};
      float* vars[2] = {var_b.as<float>(), var_a.as<float>()};
      const int steps[6] = {1, 2, 4, 8, 16, 32};
      const int passes = std::min(std::max(settings.denoise_passes, 1), 6);
      for (int k = 0; k < passes; ++k) {
        int step = steps[k];
        float* dst = dsts[k % 2];
        float* var_out = vars[k % 2];
        launch("pt_atrous", pixels, {&f, &b, &step, &src, &var_in, &dst, &var_out});
        src = dst;
        var_in = var_out;
      }
    }
    final_diff = src;
    // glossy metal: two a-trous passes over the accumulated reflections; with
    // coats, four (the coats' glossy reflections take the wider two too)
    const float* spec = hist_spec[hi].as<float>();
    if (use_denoiser) {
      float* dsts[2] = {spec_a.as<float>(), spec_b.as<float>()};
      for (int k = 0; k < (has_coat ? 4 : 2); ++k) {
        int step = 1 << k;
        float* dst = dsts[k % 2];
        launch("pt_atrous_spec", pixels, {&scene, &f, &b, &step, &spec, &dst});
        spec = dst;
      }
    }
    final_spec = spec;
    // the frame's color, anti-aliased over time
    {
      float* cp = color.as<float>();
      const float* fd = final_diff;
      const float* fs = final_spec;
      int current_albedo = (out_w != w || out_h != h) ? 1 : 0;
      launch("pt_color", pixels, {&f, &b, &fd, &fs, &cp, &current_albedo});
      const float* cin = cp;
      const float* prev = taa[ti].as<float>();
      float* out = taa[1 - ti].as<float>();
      if (out_w == w && out_h == h) {
        launch("pt_taa", pixels, {&scene, &f, &b, &cin, &prev, &out});
      } else {
        int ow = out_w, oh = out_h;
        launch("pt_taau", (long long)ow * oh, {&scene, &f, &b, &cin, &prev, &out, &ow, &oh});
      }
      ti = 1 - ti;
      final_color = out;
      // averaging while nothing moves
      launch("pt_still", 1, {&f, &b});
      if (f.converge_delay >= 0) {
        float* m = mean.as<float>();
        const float* t = out;
        int count = out_w * out_h;
        launch("pt_converge", count, {&f, &b, &t, &m, &count});
        final_color = m;
      }
      if (still_host) {
        driver->check(driver->cuMemcpyDtoHAsync(still_host, still_buf.ptr + 32, 16, stream), "cuMemcpyDtoH");
      }
    }
    prev_cam = f.cam;
    have_prev_cam = true;
    last_frame = f;
    ++frame_idx;
  }

  PtFrame last_frame{};

  void composite(unsigned* rgba, float* depth) {
    PtBuffers b = buffers();
    PtFrame f = last_frame;
    const float* fc = final_color;
    const float* fd = final_diff;
    const float* fs = final_spec;
    int ow = out_w, oh = out_h;
    launch("pt_composite", (long long)ow * oh, {&f, &b, &fc, &rgba, &depth, &ow, &oh, &fd, &fs});
  }

  // -- OpenGL -----------------------------------------------------------------------------------------------

  void release_gl() {
    if (driver) {
      driver->make_current();
      if (vbo_resource) driver->cuGraphicsUnregisterResource(vbo_resource);
      for (auto& r : pbo_resource)
        if (r) driver->cuGraphicsUnregisterResource(r);
    }
    vbo_resource = nullptr;
    pbo_resource[0] = pbo_resource[1] = nullptr;
    vbo = 0;
    if (pbo[0]) glDeleteBuffers(2, pbo);
    if (tex[0]) glDeleteTextures(2, tex);
    if (program) glDeleteProgram(program);
    if (vao) glDeleteVertexArrays(1, &vao);
    pbo[0] = pbo[1] = tex[0] = tex[1] = program = vao = 0;
    present_w = present_h = 0;
  }

  void map_vbo(unsigned buffer, CUdeviceptr& base, size_t& size) {
    driver->make_current();
    if (buffer != vbo || !vbo_resource) {
      if (vbo_resource) driver->cuGraphicsUnregisterResource(vbo_resource);
      vbo_resource = nullptr;
      driver->check(driver->cuGraphicsGLRegisterBuffer(&vbo_resource, buffer, kRegisterReadOnly),
                    "cuGraphicsGLRegisterBuffer(vertex buffer)");
      vbo = buffer;
    }
    driver->check(driver->cuGraphicsMapResources(1, &vbo_resource, stream), "cuGraphicsMapResources");
    const auto r = driver->cuGraphicsResourceGetMappedPointer(&base, &size, vbo_resource);
    if (r != 0) {
      driver->cuGraphicsUnmapResources(1, &vbo_resource, stream);
      driver->check(r, "cuGraphicsResourceGetMappedPointer");
    }
  }
  void unmap_vbo() {
    driver->make_current();
    if (vbo_resource) driver->cuGraphicsUnmapResources(1, &vbo_resource, stream);
  }

  void ensure_present(int width, int height) {
    if (!program) {
      GLuint vs = compile_shader(GL_VERTEX_SHADER, kVertexShader);
      GLuint fs = compile_shader(GL_FRAGMENT_SHADER, kFragmentShader);
      program = glCreateProgram();
      glAttachShader(program, vs);
      glAttachShader(program, fs);
      glLinkProgram(program);
      glDeleteShader(vs);
      glDeleteShader(fs);
      GLint ok = 0;
      glGetProgramiv(program, GL_LINK_STATUS, &ok);
      if (!ok) throw std::runtime_error("OpenGL: the path tracer's program does not link");
      GLint previous = 0;
      glGetIntegerv(GL_CURRENT_PROGRAM, &previous);
      glUseProgram(program);
      glUniform1i(glGetUniformLocation(program, "u_color"), 0);
      glUniform1i(glGetUniformLocation(program, "u_depth"), 1);
      glUseProgram(GLuint(previous));
      glGenVertexArrays(1, &vao);
    }
    if (width == present_w && height == present_h) return;
    for (auto& r : pbo_resource) {
      if (r) driver->cuGraphicsUnregisterResource(r);
      r = nullptr;
    }
    if (pbo[0]) glDeleteBuffers(2, pbo);
    if (tex[0]) glDeleteTextures(2, tex);
    GLint previous_unpack = 0, previous_texture = 0;
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &previous_unpack);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
    glGenBuffers(2, pbo);
    glGenTextures(2, tex);
    for (int k = 0; k < 2; ++k) {
      glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pbo[k]);
      glBufferData(GL_PIXEL_UNPACK_BUFFER, GLsizeiptr(width) * height * 4, nullptr, GL_STREAM_DRAW);
      glBindTexture(GL_TEXTURE_2D, tex[k]);
      if (k == 0) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
      } else {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, width, height, 0, GL_RED, GL_FLOAT, nullptr);
      }
      const GLint filter = k == 0 ? GL_LINEAR : GL_NEAREST;
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, GLuint(previous_unpack));
    glBindTexture(GL_TEXTURE_2D, GLuint(previous_texture));
    for (int k = 0; k < 2; ++k) {
      driver->check(driver->cuGraphicsGLRegisterBuffer(&pbo_resource[k], pbo[k], kRegisterWriteDiscard),
                    "cuGraphicsGLRegisterBuffer(pixel buffer)");
    }
    present_w = width;
    present_h = height;
  }

  // the frame into the pixel buffers, then over the viewport, depth-tested
  // (LEQUAL) so that lines drawn before render_scene() stay in front of what
  // they are in front of
  void present() {
    driver->make_current();
    ensure_present(out_w, out_h);
    driver->check(driver->cuGraphicsMapResources(2, pbo_resource, stream), "cuGraphicsMapResources(pixels)");
    CUdeviceptr ptr[2] = {0, 0};
    size_t size[2] = {0, 0};
    CudaDriver::CUresult r = 0;
    for (int k = 0; k < 2 && r == 0; ++k) r = driver->cuGraphicsResourceGetMappedPointer(&ptr[k], &size[k], pbo_resource[k]);
    if (r == 0) {
      try {
        composite(reinterpret_cast<unsigned*>(static_cast<uintptr_t>(ptr[0])),
                  reinterpret_cast<float*>(static_cast<uintptr_t>(ptr[1])));
      } catch (...) {
        driver->cuGraphicsUnmapResources(2, pbo_resource, stream);
        throw;
      }
    }
    driver->cuGraphicsUnmapResources(2, pbo_resource, stream);
    driver->check(r, "cuGraphicsResourceGetMappedPointer(pixels)");

    GLint prev_program = 0, prev_vao = 0, prev_active = 0, prev_tex0 = 0, prev_tex1 = 0, prev_unpack = 0;
    GLint prev_depth_func = 0, prev_unpack_alignment = 4;
    GLboolean prev_depth_mask = GL_TRUE;
    glGetIntegerv(GL_CURRENT_PROGRAM, &prev_program);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &prev_vao);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &prev_active);
    glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &prev_unpack);
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &prev_unpack_alignment);
    glGetIntegerv(GL_DEPTH_FUNC, &prev_depth_func);
    glGetBooleanv(GL_DEPTH_WRITEMASK, &prev_depth_mask);
    const GLboolean depth_test = glIsEnabled(GL_DEPTH_TEST);
    const GLboolean blend = glIsEnabled(GL_BLEND);
    const GLboolean cull = glIsEnabled(GL_CULL_FACE);
    glActiveTexture(GL_TEXTURE1);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &prev_tex1);
    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &prev_tex0);

    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    for (int k = 0; k < 2; ++k) {
      glActiveTexture(GL_TEXTURE0 + k);
      glBindTexture(GL_TEXTURE_2D, tex[k]);
      glBindBuffer(GL_PIXEL_UNPACK_BUFFER, pbo[k]);
      if (k == 0) {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, out_w, out_h, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
      } else {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, out_w, out_h, GL_RED, GL_FLOAT, nullptr);
      }
    }
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
    glUseProgram(program);
    glBindVertexArray(vao);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindVertexArray(GLuint(prev_vao));
    glUseProgram(GLuint(prev_program));
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, GLuint(prev_tex1));
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, GLuint(prev_tex0));
    glActiveTexture(GLenum(prev_active));
    glBindBuffer(GL_PIXEL_UNPACK_BUFFER, GLuint(prev_unpack));
    glPixelStorei(GL_UNPACK_ALIGNMENT, prev_unpack_alignment);
    glDepthFunc(GLenum(prev_depth_func));
    glDepthMask(prev_depth_mask);
    if (!depth_test) glDisable(GL_DEPTH_TEST);
    if (blend) glEnable(GL_BLEND);
    if (cull) glEnable(GL_CULL_FACE);
    rendered = true;
  }

  // -- a second GPU ----------------------------------------------------------------------------------------

  // starts (or stops) the worker on the second device
  void setup_worker(int second) {
    if (is_worker) return;
    const bool can = driver->cuMemcpyPeerAsync && driver->cuEventCreate && driver->cuStreamWaitEvent && ev_scene;
    if (second < 0 || second == device || !can || second == failed_worker_device) {
      if (worker) {
        worker.reset();
        worker_device = -1;
        driver->make_current();
      }
      if (second < 0) failed_worker_device = -1;
      return;
    }
    if (worker && worker_device == second) return;
    worker.reset();
    try {
      std::unique_ptr<Impl> wk(new Impl);
      wk->device = second;
      wk->is_worker = true;
      wk->init();
      if (!wk->ev_scene) throw std::runtime_error("the CUDA driver has no events");
      peer_direct = driver->enable_peer_access(*wk->driver);
      peer_direct = wk->driver->enable_peer_access(*driver) && peer_direct;
      worker = std::move(wk);
      worker_device = second;
      worker_static_version = -1;
      worker_cache_epoch = -1;
      vertex_hash_known = false;
      timed = false;
      split_frac = 0.5f;
      reset();  // both caches start empty, and get the same samples from then on
    } catch (const std::exception& e) {
      error = std::string("second GPU ") + std::to_string(second) + ": " + e.what();
      fprintf(stderr, "TinyPathTracer: %s; tracing on one GPU.\n", error.c_str());
      failed_worker_device = second;
      worker.reset();
      worker_device = -1;
    }
    driver->make_current();
  }

  void mirror_buffer(DeviceBuffer& dst, const DeviceBuffer& src) {
    dst.reserve(*worker->driver, src.bytes);
    peer_copy(dst.ptr, *worker->driver, src.ptr, *driver, src.bytes);
  }

  // the scene's static part, to the worker
  void mirror_static() {
    Impl& wk = *worker;
    wk.signature = signature;
    wk.materials = materials;
    wk.shapes = shapes;
    wk.mesh_shapes = mesh_shapes;
    wk.num_instances = num_instances;
    wk.total_tris = total_tris;
    wk.total_nodes = total_nodes;
    wk.num_leaves = num_leaves;
    wk.slot_shape_host = slot_shape_host;
    wk.tri_light_count = tri_light_count;
    mirror_buffer(wk.shapes_buf, shapes_buf);
    mirror_buffer(wk.inst_shape, inst_shape);
    mirror_buffer(wk.tri_vertices, tri_vertices);
    mirror_buffer(wk.blas_leaves, blas_leaves);
    mirror_buffer(wk.texels, texels);
    mirror_buffer(wk.textures, textures);
    if (tri_light_ids.bytes) mirror_buffer(wk.tri_light_ids, tri_light_ids);
    const size_t n_nodes = size_t(std::max(total_nodes, 1));
    const CudaDriver& d = *wk.driver;
    wk.blas_child.reserve(d, n_nodes * 8);
    wk.blas_box.reserve(d, n_nodes * 24);
    wk.blas_prim.reserve(d, n_nodes * 4);
    wk.blas_parent.reserve(d, n_nodes * 4);
    wk.blas_flags.reserve(d, n_nodes * 4);
    wk.blas_node.reserve(d, n_nodes * 64);
    wk.tri_lights.reserve(d, size_t(std::max(tri_light_count, 1)) * 64);
    wk.tri_light_cdf.reserve(d, size_t(std::max(tri_light_count, 1)) * 4);
    wk.blas_built = false;
    wk.have_prev_instances = false;
    worker_static_version = static_version;
  }

  // this frame's hashes of the renderer's vertices in use (used bytes from
  // base) and of its instances (after vertex_bytes), into still[0] and
  // still[1]: what pt_still compares with last frame's
  void hash_scene(CUdeviceptr base, long long used, long long vertex_bytes, size_t inst_bytes) {
    driver->make_current();
    driver->check(driver->cuMemsetD8Async(still_buf.ptr, 0, 16, stream), "cuMemsetD8");
    unsigned long long* out = still_buf.as<unsigned long long>();
    const unsigned* words = reinterpret_cast<const unsigned*>(static_cast<uintptr_t>(base));
    long long n = used / 4;
    launch_blocks("pt_hash_words", 512, 256, {&words, &n, &out});
    const unsigned* inst = reinterpret_cast<const unsigned*>(static_cast<uintptr_t>(base + CUdeviceptr(vertex_bytes)));
    long long ni = (long long)inst_bytes;  // 4 arrays of inst_bytes: in words, inst_bytes
    unsigned long long* out_inst = out + 1;
    const unsigned blocks = unsigned(std::min<long long>(512, std::max<long long>(1, (ni + 255) / 256)));
    launch_blocks("pt_hash_words", blocks, 256, {&inst, &ni, &out_inst});
  }

  // whether the renderer's vertices changed since the last call (their hash, hash_scene's)
  bool vertices_changed() {
    unsigned long long h = 0;
    driver->make_current();
    driver->check(driver->cuMemcpyDtoHAsync(&h, still_buf.ptr, 8, stream), "cuMemcpyDtoH");
    driver->check(driver->cuStreamSynchronize(stream), "cuStreamSynchronize");
    const bool changed = !vertex_hash_known || h != vertex_hash;
    vertex_hash = h;
    vertex_hash_known = true;
    return changed;
  }

  // -- the scene of a frame ---------------------------------------------------------------------------------

  // the scene on this GPU, its vertex buffer (vertices, then the instances'
  // positions, orientations, colors and scalings) at base: BVHs (refit if the
  // vertices changed), the emitters
  PtScene prepare_scene(CUdeviceptr base, long long vertex_bytes, bool refit) {
    driver->make_current();
    PtScene scene{};
    scene.inst_shape = inst_shape.as<int>();
    scene.shapes = shapes_buf.as<PtShape>();
    scene.tri_vertices = tri_vertices.as<int>();
    scene.blas_child = blas_child.as<int>();
    scene.blas_box = blas_box.as<float>();
    scene.blas_prim = blas_prim.as<int>();
    scene.blas_node = blas_node.as<float>();
    scene.texels = texels.as<unsigned>();
    scene.textures = textures.as<PtTexture>();
    scene.srgb_lut = srgb_lut.as<float>();
    scene.num_instances = num_instances;
    scene.eps_abs = 1e-4f;
    scene.eps_rel = 2e-6f;
    const size_t inst_bytes = size_t(num_instances) * 16;
    const CUdeviceptr inst = base + CUdeviceptr(vertex_bytes);
    scene.vertices = reinterpret_cast<const float*>(static_cast<uintptr_t>(base));
    scene.inst_pos = reinterpret_cast<const float*>(static_cast<uintptr_t>(inst));
    scene.inst_orn = reinterpret_cast<const float*>(static_cast<uintptr_t>(inst + inst_bytes));
    scene.inst_color = reinterpret_cast<const float*>(static_cast<uintptr_t>(inst + 2 * inst_bytes));
    scene.inst_scale = reinterpret_cast<const float*>(static_cast<uintptr_t>(inst + 3 * inst_bytes));
    prev_pos.reserve(*driver, std::max<size_t>(inst_bytes, 16));
    prev_orn.reserve(*driver, std::max<size_t>(inst_bytes, 16));
    prev_scale.reserve(*driver, std::max<size_t>(inst_bytes, 16));
    if (!have_prev_instances) {
      copy(prev_pos.ptr, inst, inst_bytes);
      copy(prev_orn.ptr, inst + inst_bytes, inst_bytes);
      copy(prev_scale.ptr, inst + 3 * inst_bytes, inst_bytes);
      have_prev_instances = true;
    }
    scene.prev_pos = prev_pos.as<float>();
    scene.prev_orn = prev_orn.as<float>();
    scene.prev_scale = prev_scale.as<float>();

    if (!mesh_shapes.empty()) {
      if (!blas_built) {
        build_blas(scene.vertices);
      } else if (refit) {
        refit_blas(scene.vertices);
      }
    }
    if (num_instances > 0) build_tlas(scene);
    // the instances that moved since last frame, and their regions (the denoiser's history is short there)
    if (num_instances > 0 && track_moving && !is_worker) {
      moving_buf.reserve(*driver, size_t(1024) * 13 * 4);
      moving_count.reserve(*driver, 16);
      memset8(moving_count, 0, 4);
      const float* pb = prim_boxes.as<float>();
      float* mb = moving_buf.as<float>();
      int* mc = moving_count.as<int>();
      launch("pt_moving", num_instances, {&scene, &pb, &mb, &mc});
    }
    scene.tri_light_count = tri_light_count;
    scene.tri_lights = tri_lights.as<float>();
    scene.tri_light_cdf = tri_light_cdf.as<float>();
    if (tri_light_count > 0) {
      const int* ids = tri_light_ids.as<int>();
      float* lights_out = tri_lights.as<float>();
      float* cdf = tri_light_cdf.as<float>();
      int count = tri_light_count;
      launch("pt_tri_lights", count, {&scene, &ids, &count, &lights_out});
      launch_blocks("pt_tri_light_cdf", 1, 1024, {&lights_out, &count, &cdf});
      // tiles that see only some instances (scenes of their own) sample only the emitters they see
      have_tile_cdf = tiles.active && tiles.subsets && tiles.count > 0;
      if (have_tile_cdf) {
        tile_light_cdf.reserve(*driver, size_t(tiles.count) * count * 4);
        float* tile_cdf = tile_light_cdf.as<float>();
        const unsigned* vis = tile_vis_buf.as<unsigned>();
        int words = tiles.words;
        launch_blocks("pt_tile_light_cdf", unsigned(tiles.count), 1024, {&lights_out, &count, &vis, &words, &tile_cdf});
      }
    } else {
      have_tile_cdf = false;
    }
    scene.tlas_child = tlas_child.as<int>();
    scene.tlas_box = tlas_box.as<float>();
    scene.tlas_prim = tlas_prim.as<int>();
    scene.tlas_leaves = num_instances;
    return scene;
  }

  // this frame's instances become the previous ones
  void finish_instances(CUdeviceptr base, long long vertex_bytes) {
    const size_t inst_bytes = size_t(num_instances) * 16;
    const CUdeviceptr inst = base + CUdeviceptr(vertex_bytes);
    copy(prev_pos.ptr, inst, inst_bytes);
    copy(prev_orn.ptr, inst + inst_bytes, inst_bytes);
    copy(prev_scale.ptr, inst + 3 * inst_bytes, inst_bytes);
  }

  void render(TinyGLInstancingRenderer& renderer, const TinyPathTracer& settings,
              const std::vector<TinyViewportTile>* vt = nullptr) {
    init();
    driver->make_current();
    TinyPathTracerScene sc;
    renderer.get_path_tracer_scene(sc);
    GLint vp[4] = {0, 0, 0, 0};
    glGetIntegerv(GL_VIEWPORT, vp);
    if (vp[2] <= 0 || vp[3] <= 0) return;
    // tiles: traced at the viewport's resolution, on one GPU
    const bool tiled = vt && !vt->empty();
    const float scale = tiled ? 1.f : (settings.scale > 0.f ? settings.scale : 1.f);
    const int width = std::max(1, int(std::lround(vp[2] * scale)));
    const int height = std::max(1, int(std::lround(vp[3] * scale)));
    update_lights(sc.up_axis);
    update_scene(sc);
    setup_worker(settings.second_device);
    track_moving = settings.moving_history > 0;
    tiles.was_active = tiles.active;
    tiles.active = tiled;
    if (tiled) set_tiles(*vt, vp[2], vp[3], vp[0], vp[1]);

    const size_t inst_bytes = size_t(num_instances) * 16;
    CUdeviceptr base = 0;
    size_t size = 0;
    map_vbo(sc.vbo, base, size);
    Impl* wk = tiled ? nullptr : worker.get();
    try {
      if (size_t(sc.vertex_bytes) + 4 * inst_bytes > size) {
        throw std::runtime_error("the renderer's vertex buffer is smaller than its instances need");
      }
      // (the vertices in use: the buffer has room for more)
      long long used = 0;
      for (const auto& d : sc.shapes) used = std::max(used, (long long)(d.vertex_offset + d.num_vertices) * 36);
      used = std::min(used, (long long)sc.vertex_bytes);
      hash_scene(base, used, sc.vertex_bytes, inst_bytes);
      bool refit = true;
      PtScene wscene{};
      if (wk) {
        // the worker is done with last frame's copies; it gets this frame's
        // vertices (when they changed) and instances, and the static scene
        // when that changed
        wait(wk->ev_end);
        if (worker_cache_epoch != cache_epoch) {
          wk->reset();
          worker_cache_epoch = cache_epoch;
        }
        if (worker_static_version != static_version) mirror_static();
        const size_t need = size_t(sc.vertex_bytes) + 4 * inst_bytes;
        const CUdeviceptr before = wk->vbo_copy.ptr;
        wk->vbo_copy.reserve(*wk->driver, need);
        refit = vertices_changed() || wk->vbo_copy.ptr != before || !wk->blas_built;
        if (refit) peer_copy(wk->vbo_copy.ptr, *wk->driver, base, *driver, size_t(used));
        peer_copy(wk->vbo_copy.ptr + CUdeviceptr(sc.vertex_bytes), *wk->driver, base + CUdeviceptr(sc.vertex_bytes),
                  *driver, 4 * inst_bytes);
        record(ev_scene);
        wk->wait(ev_scene);
        wscene = wk->prepare_scene(wk->vbo_copy.ptr, sc.vertex_bytes, refit);
      } else {
        vertex_hash_known = false;
      }
      PtScene scene = prepare_scene(base, sc.vertex_bytes, refit);
      trace(scene, wk ? &wscene : nullptr, sc, width, height, vp[2], vp[3], settings.tonemap, settings.exposure,
            settings.denoise,
            settings.firefly_clamp, settings);
      finish_instances(base, sc.vertex_bytes);
      if (wk) {
        wk->finish_instances(wk->vbo_copy.ptr, sc.vertex_bytes);
        wk->record(wk->ev_end);
      }
    } catch (...) {
      unmap_vbo();
      throw;
    }
    unmap_vbo();
    present();
  }

  std::vector<unsigned char> read_pixels() {
    std::vector<unsigned char> out;
    if (!rendered || !pbo[0]) return out;
    std::vector<unsigned char> bottom_up(size_t(out_w) * out_h * 4);
    GLint previous = 0;
    glGetIntegerv(GL_COPY_READ_BUFFER_BINDING, &previous);
    glBindBuffer(GL_COPY_READ_BUFFER, pbo[0]);
    glGetBufferSubData(GL_COPY_READ_BUFFER, 0, GLsizeiptr(bottom_up.size()), bottom_up.data());
    glBindBuffer(GL_COPY_READ_BUFFER, GLuint(previous));
    out.resize(bottom_up.size());
    const size_t row = size_t(out_w) * 4;
    for (int y = 0; y < out_h; ++y) memcpy(&out[size_t(y) * row], &bottom_up[size_t(out_h - 1 - y) * row], row);
    return out;
  }
};

TinyPathTracer::TinyPathTracer(int cuda_device) : impl_(new Impl) { impl_->device = cuda_device; }

TinyPathTracer::~TinyPathTracer() = default;

bool TinyPathTracer::render_tiled(TinyGLInstancingRenderer& renderer, const std::vector<TinyViewportTile>& tiles) {
  Impl& m = *impl_;
  if (m.failed) return false;
  try {
    m.render(renderer, *this, &tiles);
    return true;
  } catch (const std::exception& e) {
    m.error = e.what();
    m.failed = true;
    fprintf(stderr, "TinyPathTracer: %s\nTinyPathTracer: rasterizing instead.\n", e.what());
    return false;
  }
}

bool TinyPathTracer::render(TinyGLInstancingRenderer& renderer) {
  Impl& m = *impl_;
  if (m.failed) return false;
  try {
    m.render(renderer, *this);
    return true;
  } catch (const std::exception& e) {
    m.error = e.what();
    m.failed = true;
    fprintf(stderr, "TinyPathTracer: %s\nTinyPathTracer: rasterizing instead.\n", e.what());
    return false;
  }
}

void TinyPathTracer::set_sky(const ::TINY::TinyVector3f& zenith, const ::TINY::TinyVector3f& horizon,
                             const ::TINY::TinyVector3f& ground) {
  impl_->custom_lights();
  copy3(impl_->lights.sky_zenith, zenith);
  copy3(impl_->lights.sky_horizon, horizon);
  copy3(impl_->lights.sky_ground, ground);
  impl_->reset();
}

void TinyPathTracer::set_sun(const ::TINY::TinyVector3f& direction, const ::TINY::TinyVector3f& radiance,
                             float angle_degrees, float disk_scale) {
  impl_->custom_lights();
  PtLights& L = impl_->lights;
  ::TINY::TinyVector3f d = direction;
  const float l = std::sqrt(float(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]));
  if (l > 0.f) d = d * (1.f / l);
  L.sun_on = 1;
  copy3(L.sun_dir, d);
  L.sun_cos = std::cos(angle_degrees * float(M_PI) / 180.f);
  copy3(L.sun_radiance, radiance);
  for (int a = 0; a < 3; ++a) L.sun_disk[a] = disk_scale * L.sun_radiance[a];
  impl_->reset();
}

void TinyPathTracer::disable_sun() {
  impl_->custom_lights();
  impl_->lights.sun_on = 0;
  impl_->reset();
}

void TinyPathTracer::set_lamp(const ::TINY::TinyVector3f& corner, const ::TINY::TinyVector3f& edge_u,
                              const ::TINY::TinyVector3f& edge_v, const ::TINY::TinyVector3f& radiance,
                              bool seen_in_reflections) {
  impl_->custom_lights();
  PtLights& L = impl_->lights;
  L.lamp_on = 1;
  L.lamp_seen = seen_in_reflections ? 1 : 0;
  L.lamp_sphere = 0;
  copy3(L.lamp_q, corner);
  copy3(L.lamp_u, edge_u);
  copy3(L.lamp_v, edge_v);
  copy3(L.lamp_emit, radiance);
  const float n[3] = {L.lamp_u[1] * L.lamp_v[2] - L.lamp_u[2] * L.lamp_v[1],
                      L.lamp_u[2] * L.lamp_v[0] - L.lamp_u[0] * L.lamp_v[2],
                      L.lamp_u[0] * L.lamp_v[1] - L.lamp_u[1] * L.lamp_v[0]};
  const float area = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  L.lamp_area = area;
  for (int a = 0; a < 3; ++a) L.lamp_n[a] = area > 0.f ? n[a] / area : (a == 1 ? -1.f : 0.f);
  impl_->reset();
}

void TinyPathTracer::set_lamp_sphere(const ::TINY::TinyVector3f& center, float radius,
                                     const ::TINY::TinyVector3f& radiance, bool seen_in_reflections) {
  impl_->custom_lights();
  PtLights& L = impl_->lights;
  L.lamp_on = 1;
  L.lamp_seen = seen_in_reflections ? 1 : 0;
  L.lamp_sphere = 1;
  L.lamp_radius = radius;
  copy3(L.lamp_q, center);
  copy3(L.lamp_emit, radiance);
  for (int a = 0; a < 3; ++a) L.lamp_u[a] = L.lamp_v[a] = 0.f;
  L.lamp_area = 4.f * float(M_PI) * radius * radius;
  L.lamp_n[0] = L.lamp_n[2] = 0.f;
  L.lamp_n[1] = -1.f;
  impl_->reset();
}

void TinyPathTracer::disable_lamp() {
  impl_->custom_lights();
  impl_->lights.lamp_on = 0;
  impl_->reset();
}

void TinyPathTracer::set_default_lights(float sun, float sky) {
  impl_->default_lights = true;
  impl_->default_sun = sun;
  impl_->default_sky = sky;
  impl_->lights_axis = -1;
  impl_->reset();
}

void TinyPathTracer::set_background(const ::TINY::TinyVector3f& top_left, const ::TINY::TinyVector3f& top_right,
                                    const ::TINY::TinyVector3f& bottom_left,
                                    const ::TINY::TinyVector3f& bottom_right) {
  Impl& m = *impl_;
  m.background_on = true;
  copy3(m.background, top_left);
  copy3(m.background + 3, top_right);
  copy3(m.background + 6, bottom_left);
  copy3(m.background + 9, bottom_right);
  m.reset();
}

void TinyPathTracer::disable_background() {
  impl_->background_on = false;
  impl_->reset();
}

void TinyPathTracer::store_lights(int index) {
  Impl& m = *impl_;
  if (index < 0) return;
  if (m.default_lights) m.update_lights(m.lights_axis >= 0 ? m.lights_axis : 1);  // (the default sun and sky, made)
  PtLook look{};
  look.lights = m.lights;
  look.lights.bg_on = m.background_on ? 1 : 0;
  for (int k = 0; k < 12; ++k) look.lights.bg[k] = m.background[k];
  look.exposure = exposure;
  look.tonemap = tonemap;
  look.contrast = contrast;
  look.saturation = saturation;
  if (int(m.light_sets.size()) <= index) m.light_sets.resize(size_t(index) + 1, look);
  m.light_sets[size_t(index)] = look;
}

int TinyPathTracer::light_set_count() const { return int(impl_->light_sets.size()); }

void TinyPathTracer::reset() { impl_->reset(); }
int TinyPathTracer::frame_index() const { return impl_->frame_idx; }
int TinyPathTracer::cuda_device() const { return impl_->device; }
int TinyPathTracer::gpu_count() const { return impl_->worker ? 2 : 1; }
int TinyPathTracer::still_frames() const {
  const unsigned long long* h = impl_->still_host;
  return h ? int(std::min<unsigned long long>(h[0], 1u << 30)) : 0;
}
int TinyPathTracer::averaged_frames() const {
  const unsigned long long* h = impl_->still_host;
  if (!h || !converge) return 0;
  const long long n = (long long)h[0] - (long long)h[1];
  return n > 0 ? int(std::min<long long>(n + 1, 1 << 22)) : 0;
}
float TinyPathTracer::split() const { return impl_->worker ? impl_->split_frac : 1.f; }
int TinyPathTracer::width() const { return impl_->out_w; }
int TinyPathTracer::height() const { return impl_->out_h; }
int TinyPathTracer::trace_width() const { return impl_->w; }
int TinyPathTracer::trace_height() const { return impl_->h; }
const std::string& TinyPathTracer::last_error() const { return impl_->error; }
std::vector<unsigned char> TinyPathTracer::read_pixels() { return impl_->read_pixels(); }
