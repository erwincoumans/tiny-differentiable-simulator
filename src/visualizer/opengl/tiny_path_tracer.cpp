// TinyPathTracer: see tiny_path_tracer.h. The kernels are in
// tiny_path_tracer_cuda.h; this is the host side: the scene from the
// renderer, the BVH builds, the frame's passes, and OpenGL.

#include "tiny_path_tracer.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <initializer_list>
#include <map>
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
#include "tiny_path_tracer_cuda.h"
#include "tiny_path_tracer_shared.h"
#include "../../utils/kernel_cuda_driver.hpp"
#include "../../utils/kernel_nvrtc.hpp"

namespace {

using tds::CudaDriver;
using tds::Nvrtc;
using CUdeviceptr = CudaDriver::CUdeviceptr;

const int kSharcTableSize = 1 << 20;
const int kSharcTile = 4;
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

unsigned long long fnv1a(const std::string& s, unsigned long long h = 1469598103934665603ull) {
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ull;
  }
  return h;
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
  gl_FragDepth = texture(u_depth, uv).r;
}
)";

}  // namespace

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
  // the emissive triangles: (slot, triangle) pairs, their world-space data, the running power
  DeviceBuffer tri_light_ids, tri_lights, tri_light_cdf;
  int tri_light_count{0};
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

  // per pixel
  int w{0}, h{0};
  int gi{0};  // the G-buffer this frame writes; 1 - gi is last frame's
  int hi{0};  // the history last frame wrote
  DeviceBuffer g_pos[2], g_norm[2], g_inst[2];
  DeviceBuffer g_albedo, g_depth, g_mat;
  DeviceBuffer res_init, res_a, res_b;
  DeviceBuffer curr_diff, curr_spec;
  DeviceBuffer hist_diff[2], hist_spec[2], hist_mom[2], hist_len[2], hist_albedo[2];
  DeviceBuffer var_a, var_b, den_a, den_b, spec_a, spec_b;
  DeviceBuffer color, taa[2];  // the linear frame, and its anti-aliased history
  int ti{0};
  const float* final_diff{nullptr};
  const float* final_spec{nullptr};
  const float* final_color{nullptr};

  // the radiance cache
  DeviceBuffer sharc_keys, sharc_rad, sharc_hist, sharc_accum, sharc_cnt;

  int frame_idx{0};
  bool have_prev_cam{false};
  PtCamera prev_cam{};
  bool rendered{false};

  ~Impl() { release_gl(); }

  // -- CUDA --------------------------------------------------------------------------------------------------

  void init() {
    if (driver) return;
    driver = &CudaDriver::get(device);
    if (!driver->cuGraphicsGLRegisterBuffer || !driver->cuMemsetD32Async || !driver->cuMemsetD8Async) {
      throw std::runtime_error("the CUDA driver has no OpenGL interop or memset");
    }
    load_module();
    const char* names[] = {"pt_gbuffer",         "pt_sharc_update",   "pt_sharc_resolve", "pt_restir_initial",
                           "pt_restir_reuse",    "pt_shade",          "pt_temporal",      "pt_atrous",
                           "pt_composite",       "pt_atrous_spec",    "pt_color",         "pt_taa",    "pt_triangle_boxes", "pt_blas_leaf_boxes",
                           "pt_instance_boxes", "pt_tri_lights",      "pt_tri_light_cdf",
                           "pt_bounds_init",     "pt_centroid_bounds", "pt_morton",       "pt_rs_histogram",
                           "pt_rs_scan",         "pt_rs_scatter",     "pt_karras",        "pt_leaves",
                           "pt_refit"};
    for (const char* name : names) functions[name] = driver->function(module, name);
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

  void load_module() {
    std::string source = tiny_pt_shared_source;
    source += "\n";
    for (const char* piece : tiny_path_tracer_cuda_sources) source += piece;
    const Nvrtc* nvrtc_ = &Nvrtc::get();  // a static instance
    const Nvrtc& nvrtc = *nvrtc_;
    const int cc = driver->compute_capability();
    const std::vector<std::string> options = {"-DTINY_PATH_TRACER=1"};
    std::string key = std::to_string(cc) + "-" + std::to_string(nvrtc.version());
    for (const auto& o : options) key += o;
    char name[64];
    snprintf(name, sizeof(name), "pathtracer-%016llx.bin", fnv1a(key, fnv1a(source)));
    const std::string dir = cache_dir();
    const std::string path = dir.empty() ? std::string() : dir + "/" + name;
    std::string image;
    if (!path.empty()) {
      std::ifstream file(path, std::ios::binary);
      if (file) {
        std::ostringstream content;
        content << file.rdbuf();
        image = content.str();
      }
    }
    if (image.size() < 2) {
      const Nvrtc::Result result = nvrtc.compile(source, "tiny_path_tracer.cu", cc, options);
      image = result.image;
      if (result.is_ptx) image.push_back('\0');
      if (!path.empty() && make_dirs(dir)) {
        std::ofstream file(path + ".tmp", std::ios::binary);
        file.write(image.data(), std::streamsize(image.size()));
        file.close();
        std::rename((path + ".tmp").c_str(), path.c_str());
      }
    }
    module = driver->load_module(image.data());
  }

  void upload(DeviceBuffer& buf, const void* data, size_t bytes) {
    buf.reserve(*driver, bytes);
    if (bytes) driver->check(driver->cuMemcpyHtoDAsync(buf.ptr, data, bytes, nullptr), "cuMemcpyHtoD");
  }
  void memset8(DeviceBuffer& buf, unsigned char value, size_t bytes = size_t(-1)) {
    if (bytes == size_t(-1)) bytes = buf.bytes;
    if (bytes) driver->check(driver->cuMemsetD8Async(buf.ptr, value, bytes, nullptr), "cuMemsetD8");
  }
  void memset32(CUdeviceptr ptr, unsigned value, size_t count) {
    if (count) driver->check(driver->cuMemsetD32Async(ptr, value, count, nullptr), "cuMemsetD32");
  }
  void copy(CUdeviceptr dst, CUdeviceptr src, size_t bytes) {
    if (bytes) driver->check(driver->cuMemcpyDtoDAsync(dst, src, bytes, nullptr), "cuMemcpyDtoD");
  }

  void launch(const char* name, long long threads, std::initializer_list<const void*> args, int block = 128) {
    if (threads <= 0) return;
    std::vector<void*> params;
    for (const void* a : args) params.push_back(const_cast<void*>(a));
    const unsigned grid = unsigned((threads + block - 1) / block);
    driver->check(driver->launch(functions.at(name), grid, unsigned(block), params.data(), nullptr), name);
  }
  void launch_blocks(const char* name, unsigned grid, int block, std::initializer_list<const void*> args) {
    std::vector<void*> params;
    for (const void* a : args) params.push_back(const_cast<void*>(a));
    driver->check(driver->launch(functions.at(name), grid, unsigned(block), params.data(), nullptr), name);
  }

  void reset() {
    frame_idx = 0;
    have_prev_cam = false;
    if (driver) {
      memset8(sharc_keys, 0);
      memset8(sharc_rad, 0);
      memset8(sharc_hist, 0);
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
      mats.insert(mats.end(), {float(s.material), s.param, s.emission[0], s.emission[1], s.emission[2]});
    }
    if (sig == signature) {
      if (mats != materials) {
        materials = mats;
        for (size_t i = 0; i < std::min(shapes.size(), sc.shapes.size()); ++i) {
          shapes[i].material = sc.shapes[i].material;
          shapes[i].param = sc.shapes[i].param;
          for (int a = 0; a < 3; ++a) shapes[i].emission[a] = sc.shapes[i].emission[a];
        }
        upload(shapes_buf, shapes.data(), shapes.size() * sizeof(PtShape));
        rebuild_tri_lights();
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

    // the textures the shapes use, read back from OpenGL as RGBA8, rows from
    // v = 0 up as OpenGL has them
    std::vector<PtTexture> tex_table(std::max<size_t>(sc.textures.size(), 1), PtTexture{0, 0, 0, 1});
    std::vector<unsigned> pixels;
    GLint previous_texture = 0, previous_pack_buffer = 0, previous_pack_alignment = 4;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &previous_texture);
    glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &previous_pack_buffer);
    glGetIntegerv(GL_PACK_ALIGNMENT, &previous_pack_alignment);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    for (size_t i = 0; i < sc.textures.size(); ++i) {
      bool used = false;
      for (const auto& s : shapes) used |= s.kind >= 0 && s.texture == int(i);
      const TinyPathTracerTextureDesc& d = sc.textures[i];
      if (!used || !d.gl_texture || !glIsTexture(d.gl_texture)) continue;
      glBindTexture(GL_TEXTURE_2D, d.gl_texture);
      GLint tw = 0, th = 0;
      glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &tw);
      glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &th);
      if (tw <= 0 || th <= 0) continue;
      const size_t offset = pixels.size();
      pixels.resize(offset + size_t(tw) * th);
      glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data() + offset);
      tex_table[i] = PtTexture{int(offset), tw, th, d.filtering ? 1 : 0};
    }
    glBindTexture(GL_TEXTURE_2D, GLuint(previous_texture));
    glBindBuffer(GL_PIXEL_PACK_BUFFER, GLuint(previous_pack_buffer));
    glPixelStorei(GL_PACK_ALIGNMENT, previous_pack_alignment);
    if (pixels.empty()) pixels.push_back(0xffffffffu);
    upload(texels, pixels.data(), pixels.size() * 4);
    upload(textures, tex_table.data(), tex_table.size() * sizeof(PtTexture));
    if (shapes.empty()) shapes.push_back(PtShape{-1});
    upload(shapes_buf, shapes.data(), shapes.size() * sizeof(PtShape));

    have_prev_instances = false;
    rebuild_tri_lights();
    reset();
    return true;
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

  void resize(int width, int height) {
    if (width == w && height == h) return;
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
    taa[0].reserve(d, n * 16);
    taa[1].reserve(d, n * 16);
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
    return b;
  }

  void trace(PtScene& scene, const TinyPathTracerScene& sc, int width, int height, int tonemap, float exposure,
             bool use_denoiser, float clamp_indirect) {
    resize(width, height);
    PtFrame f{};
    f.width = w;
    f.height = h;
    f.tonemap = tonemap;
    f.exposure = exposure;
    f.cam = camera(sc.view, sc.projection, w, h);
    f.proj_m10 = sc.projection[10];
    f.proj_m14 = sc.projection[14];
    f.write_depth = 1;
    f.clamp_indirect = clamp_indirect;
    if (have_prev_cam) {
      f.prev = prev_cam;
      float moved = 0.f, eye = 0.f, dir = 0.f;
      for (int i = 0; i < 3; ++i) {
        moved += (f.cam.eye[i] - prev_cam.eye[i]) * (f.cam.eye[i] - prev_cam.eye[i]);
        eye += f.cam.eye[i] * f.cam.eye[i];
        dir += f.cam.w[i] * prev_cam.w[i];
      }
      f.cam_moved = (std::sqrt(moved) > 1e-6f * std::max(1.f, std::sqrt(eye)) || dir < 0.99999f) ? 1 : 0;
    } else {
      f.prev = f.cam;
      f.cam_moved = 0;
      frame_idx = 0;
    }
    if (frame_idx > 0) gi = 1 - gi;  // last frame's G-buffer is what this one reprojects into
    f.frame_idx = frame_idx;
    f.jitter_x = halton(frame_idx % 16 + 1, 2);
    f.jitter_y = halton(frame_idx % 16 + 1, 3);
    const long long pixels = (long long)w * h;
    PtLights L = lights;
    L.bg_on = background_on ? 1 : 0;
    for (int k = 0; k < 12; ++k) L.bg[k] = background[k];
    PtBuffers b = buffers();

    // 1. G-buffer
    launch("pt_gbuffer", pixels, {&scene, &L, &f, &b});
    // 2. the radiance cache
    const long long tiles = (long long)((w + kSharcTile - 1) / kSharcTile) * ((h + kSharcTile - 1) / kSharcTile);
    launch("pt_sharc_update", tiles, {&scene, &L, &f, &b});
    launch("pt_sharc_resolve", kSharcTableSize, {&b}, 256);
    // 3. ReSTIR DI, for the lamp
    if (L.lamp_on) {
      launch("pt_restir_initial", pixels, {&scene, &L, &f, &b});
      launch("pt_restir_reuse", pixels, {&scene, &L, &f, &b});
      std::swap(res_a.ptr, res_b.ptr);
      std::swap(res_a.bytes, res_b.bytes);
      b = buffers();
    }
    // 4. shading
    launch("pt_shade", pixels, {&scene, &L, &f, &b});
    // 5. temporal accumulation
    launch("pt_temporal", pixels, {&scene, &f, &b});
    hi = 1 - hi;
    // 6. a-trous
    const float* src = hist_diff[hi].as<float>();
    const float* var_in = var_a.as<float>();
    if (use_denoiser) {
      float* dsts[2] = {den_a.as<float>(), den_b.as<float>()};
      float* vars[2] = {var_b.as<float>(), var_a.as<float>()};
      const int steps[4] = {1, 2, 4, 8};
      for (int k = 0; k < 4; ++k) {
        int step = steps[k];
        float* dst = dsts[k % 2];
        float* var_out = vars[k % 2];
        launch("pt_atrous", pixels, {&f, &b, &step, &src, &var_in, &dst, &var_out});
        src = dst;
        var_in = var_out;
      }
    }
    final_diff = src;
    // glossy metal: two a-trous passes over the accumulated reflections
    const float* spec = hist_spec[hi].as<float>();
    if (use_denoiser) {
      float* dsts[2] = {spec_a.as<float>(), spec_b.as<float>()};
      for (int k = 0; k < 2; ++k) {
        int step = 1 << k;
        float* dst = dsts[k];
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
      launch("pt_color", pixels, {&f, &b, &fd, &fs, &cp});
      const float* cin = cp;
      const float* prev = taa[ti].as<float>();
      float* out = taa[1 - ti].as<float>();
      launch("pt_taa", pixels, {&scene, &f, &b, &cin, &prev, &out});
      ti = 1 - ti;
      final_color = out;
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
    launch("pt_composite", (long long)w * h, {&f, &b, &fc, &rgba, &depth});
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
    if (buffer != vbo || !vbo_resource) {
      if (vbo_resource) driver->cuGraphicsUnregisterResource(vbo_resource);
      vbo_resource = nullptr;
      driver->check(driver->cuGraphicsGLRegisterBuffer(&vbo_resource, buffer, kRegisterReadOnly),
                    "cuGraphicsGLRegisterBuffer(vertex buffer)");
      vbo = buffer;
    }
    driver->check(driver->cuGraphicsMapResources(1, &vbo_resource, nullptr), "cuGraphicsMapResources");
    const auto r = driver->cuGraphicsResourceGetMappedPointer(&base, &size, vbo_resource);
    if (r != 0) {
      driver->cuGraphicsUnmapResources(1, &vbo_resource, nullptr);
      driver->check(r, "cuGraphicsResourceGetMappedPointer");
    }
  }
  void unmap_vbo() {
    if (vbo_resource) driver->cuGraphicsUnmapResources(1, &vbo_resource, nullptr);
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
    ensure_present(w, h);
    driver->check(driver->cuGraphicsMapResources(2, pbo_resource, nullptr), "cuGraphicsMapResources(pixels)");
    CUdeviceptr ptr[2] = {0, 0};
    size_t size[2] = {0, 0};
    CudaDriver::CUresult r = 0;
    for (int k = 0; k < 2 && r == 0; ++k) r = driver->cuGraphicsResourceGetMappedPointer(&ptr[k], &size[k], pbo_resource[k]);
    if (r == 0) {
      try {
        composite(reinterpret_cast<unsigned*>(static_cast<uintptr_t>(ptr[0])),
                  reinterpret_cast<float*>(static_cast<uintptr_t>(ptr[1])));
      } catch (...) {
        driver->cuGraphicsUnmapResources(2, pbo_resource, nullptr);
        throw;
      }
    }
    driver->cuGraphicsUnmapResources(2, pbo_resource, nullptr);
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
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
      } else {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RED, GL_FLOAT, nullptr);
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

  void render(TinyGLInstancingRenderer& renderer, const TinyPathTracer& settings) {
    init();
    driver->make_current();
    TinyPathTracerScene sc;
    renderer.get_path_tracer_scene(sc);
    GLint vp[4] = {0, 0, 0, 0};
    glGetIntegerv(GL_VIEWPORT, vp);
    if (vp[2] <= 0 || vp[3] <= 0) return;
    const float scale = settings.scale > 0.f ? settings.scale : 1.f;
    const int width = std::max(1, int(std::lround(vp[2] * scale)));
    const int height = std::max(1, int(std::lround(vp[3] * scale)));
    update_lights(sc.up_axis);
    update_scene(sc);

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
    CUdeviceptr base = 0;
    size_t size = 0;
    map_vbo(sc.vbo, base, size);
    try {
      if (size_t(sc.vertex_bytes) + 4 * inst_bytes > size) {
        throw std::runtime_error("the renderer's vertex buffer is smaller than its instances need");
      }
      const CUdeviceptr inst = base + CUdeviceptr(sc.vertex_bytes);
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
        } else {
          refit_blas(scene.vertices);
        }
      }
      if (num_instances > 0) build_tlas(scene);
      scene.tri_light_count = tri_light_count;
      scene.tri_lights = tri_lights.as<float>();
      scene.tri_light_cdf = tri_light_cdf.as<float>();
      if (tri_light_count > 0) {
        const int* ids = tri_light_ids.as<int>();
        float* lights = tri_lights.as<float>();
        float* cdf = tri_light_cdf.as<float>();
        int count = tri_light_count;
        launch("pt_tri_lights", count, {&scene, &ids, &count, &lights});
        launch_blocks("pt_tri_light_cdf", 1, 1024, {&lights, &count, &cdf});
      }
      scene.tlas_child = tlas_child.as<int>();
      scene.tlas_box = tlas_box.as<float>();
      scene.tlas_prim = tlas_prim.as<int>();
      scene.tlas_leaves = num_instances;

      trace(scene, sc, width, height, settings.tonemap, settings.exposure, settings.denoise,
            settings.firefly_clamp);

      copy(prev_pos.ptr, inst, inst_bytes);
      copy(prev_orn.ptr, inst + inst_bytes, inst_bytes);
      copy(prev_scale.ptr, inst + 3 * inst_bytes, inst_bytes);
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
    std::vector<unsigned char> bottom_up(size_t(w) * h * 4);
    GLint previous = 0;
    glGetIntegerv(GL_COPY_READ_BUFFER_BINDING, &previous);
    glBindBuffer(GL_COPY_READ_BUFFER, pbo[0]);
    glGetBufferSubData(GL_COPY_READ_BUFFER, 0, GLsizeiptr(bottom_up.size()), bottom_up.data());
    glBindBuffer(GL_COPY_READ_BUFFER, GLuint(previous));
    out.resize(bottom_up.size());
    const size_t row = size_t(w) * 4;
    for (int y = 0; y < h; ++y) memcpy(&out[size_t(y) * row], &bottom_up[size_t(h - 1 - y) * row], row);
    return out;
  }
};

TinyPathTracer::TinyPathTracer(int cuda_device) : impl_(new Impl) { impl_->device = cuda_device; }

TinyPathTracer::~TinyPathTracer() = default;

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
                             float angle_degrees) {
  impl_->custom_lights();
  PtLights& L = impl_->lights;
  ::TINY::TinyVector3f d = direction;
  const float l = std::sqrt(float(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]));
  if (l > 0.f) d = d * (1.f / l);
  L.sun_on = 1;
  copy3(L.sun_dir, d);
  L.sun_cos = std::cos(angle_degrees * float(M_PI) / 180.f);
  copy3(L.sun_radiance, radiance);
  for (int a = 0; a < 3; ++a) L.sun_disk[a] = 8.f * L.sun_radiance[a];
  impl_->reset();
}

void TinyPathTracer::disable_sun() {
  impl_->custom_lights();
  impl_->lights.sun_on = 0;
  impl_->reset();
}

void TinyPathTracer::set_lamp(const ::TINY::TinyVector3f& corner, const ::TINY::TinyVector3f& edge_u,
                              const ::TINY::TinyVector3f& edge_v, const ::TINY::TinyVector3f& radiance) {
  impl_->custom_lights();
  PtLights& L = impl_->lights;
  L.lamp_on = 1;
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

void TinyPathTracer::reset() { impl_->reset(); }
int TinyPathTracer::frame_index() const { return impl_->frame_idx; }
int TinyPathTracer::width() const { return impl_->w; }
int TinyPathTracer::height() const { return impl_->h; }
const std::string& TinyPathTracer::last_error() const { return impl_->error; }
std::vector<unsigned char> TinyPathTracer::read_pixels() { return impl_->read_pixels(); }
