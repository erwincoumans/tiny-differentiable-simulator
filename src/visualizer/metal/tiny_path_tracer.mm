// Metal host implementation of TinyPathTracer for macOS / Apple Silicon.
// Mirrors src/visualizer/cuda/tiny_path_tracer.cpp using Metal 3.2 compute
// pipelines, GPU-addressed device buffers (MTLBuffer.gpuAddress), and Apple
// Silicon unified memory for zero-staging host/OpenGL interop.

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>

#include "../cuda/tiny_path_tracer.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "../tiny_shape_renderer.h"
#include "../tiny_viewport_tile.h"
#include "tiny_path_tracer_interop.h"
#include "tiny_path_tracer_metal.h"
#include "tiny_path_tracer_shared.h"

namespace {

const int kSharcTableSize = 1 << 20;
const int kSharcTile = 4;
const long long kSharcMaxPaths = 1 << 17;
const size_t kSharcTileBytes = 4 * 48;  // 4 vertices * 3 float4
const int kRadixTile = 256 * 16;        // RS_TILE

int sharc_tile(int w, int h, int out_w) {
  int tile = std::max(1, int(std::lround(double(kSharcTile) * w / std::max(out_w, 1))));
  while ((long long)((w + tile - 1) / tile) * ((h + tile - 1) / tile) > kSharcMaxPaths) ++tile;
  return tile;
}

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

struct DeviceBuffer {
  id<MTLBuffer> buf{nil};
  uint64_t addr{0};
  size_t bytes{0};
  bool shared{true};

  DeviceBuffer() = default;
  DeviceBuffer(const DeviceBuffer&) = delete;
  DeviceBuffer& operator=(const DeviceBuffer&) = delete;
  ~DeviceBuffer() { release(); }

  bool reserve(id<MTLDevice> dev, size_t n, bool is_shared = false) {
    if (buf && n <= bytes && shared == is_shared) return false;
    release();
    const size_t alloc = n > 0 ? n : 16;
    const MTLResourceOptions opts =
        is_shared ? MTLResourceStorageModeShared : MTLResourceStorageModePrivate;
    buf = [dev newBufferWithLength:alloc options:opts];
    if (!buf) {
      throw std::runtime_error("Metal: failed to allocate buffer of " + std::to_string(alloc) + " bytes");
    }
    if (@available(macOS 13.0, *)) {
      addr = buf.gpuAddress;
    } else {
      throw std::runtime_error("Metal path tracer requires macOS 13.0 or newer (MTLBuffer.gpuAddress)");
    }
    bytes = alloc;
    shared = is_shared;
    return true;
  }

  void release() {
    buf = nil;
    addr = 0;
    bytes = 0;
  }

  void* contents() const { return (buf && shared) ? buf.contents : nullptr; }
};

}  // namespace

void tiny_path_tracer_set_cubin_dir(const std::string& /*dir*/) {}
std::string tiny_path_tracer_shipped_cubin(int /*compute_capability*/) { return "metal"; }
std::vector<std::string> tiny_path_tracer_cubin_names(int /*compute_capability*/) { return {}; }
std::string tiny_path_tracer_cubin_cache_dir() { return ""; }
// Metal compiles the kernels at every start (init() prints this first)
static const char* const kMetalCompileMessage = "TinyPathTracer: Metal compiling the kernels";
std::string tiny_path_tracer_compile_message(int /*cuda_device*/, int /*compute_capability*/) {
  return kMetalCompileMessage;
}

struct TinyPathTracer::Impl {
  int device{0};
  id<MTLDevice> mtl_device{nil};
  id<MTLCommandQueue> queue{nil};
  id<MTLLibrary> library{nil};
  std::map<std::string, id<MTLComputePipelineState>> pipelines;
  id<MTLCommandBuffer> cmd_buf{nil};
  id<MTLComputeCommandEncoder> comp_enc{nil};
  id<MTLCommandBuffer> last_cmd{nil};
  std::vector<id<MTLResource>> resident_resources;
  bool resources_dirty{true};
  std::string error;
  bool failed{false};

  // lights
  PtLights lights{};
  std::vector<PtTexture> environments;
  std::vector<float> environment_pixels;
  DeviceBuffer env_buf;
  bool default_lights{true};
  float default_sun{1.f}, default_sky{1.f};
  bool background_on{false};
  float background[12]{};
  int lights_axis{-1};

  // static scene
  std::vector<long long> signature;
  std::vector<float> materials;
  std::vector<PtShape> shapes;
  int num_instances{0};
  int total_tris{0};
  int total_nodes{0};
  int num_leaves{0};
  bool blas_built{false};
  std::vector<int> mesh_shapes;
  DeviceBuffer shapes_buf, inst_shape, tri_vertices;
  DeviceBuffer blas_child, blas_box, blas_prim, blas_parent, blas_flags, blas_leaves, blas_node;
  DeviceBuffer texels, textures, srgb_lut, surface_data;
  struct CachedTexture {
    int version;
    size_t offset;
    int width, height;
  };
  std::map<unsigned, CachedTexture> texture_cache;
  size_t texels_used{0};
  DeviceBuffer tri_light_ids, tri_lights, tri_light_cdf;
  int tri_light_count{0};
  std::vector<PtLook> light_sets;
  DeviceBuffer tile_looks, tile_light_cdf;
  bool have_tile_cdf{false}, tile_lamps{false};
  std::vector<int> slot_shape_host;

  // TLAS & sort
  DeviceBuffer tlas_child, tlas_box, tlas_prim, tlas_parent, tlas_flags;
  DeviceBuffer prim_boxes, keys[2], vals[2], hist, bounds;
  DeviceBuffer prev_pos, prev_orn, prev_scale;
  bool have_prev_instances{false};

  DeviceBuffer vbo_copy;
  DeviceBuffer output_rgba, output_depth;
  unsigned long long vertex_version{0}, instance_version{0};
  bool have_versions{false};

  // per-pixel buffers
  int w{0}, h{0};
  int out_w{0}, out_h{0};
  int gi{0};
  int hi{0};
  DeviceBuffer g_pos[2], g_norm[2], g_inst[2];
  DeviceBuffer g_albedo, g_depth, g_mat, g_coat;
  DeviceBuffer res_init, res_a, res_b;
  DeviceBuffer curr_diff, curr_spec;
  DeviceBuffer hist_diff[2], hist_spec[2], hist_mom[2], hist_len[2], hist_albedo[2];
  DeviceBuffer var_a, var_b, den_a, den_b, spec_a, spec_b;
  DeviceBuffer color, taa[2];
  int ti{0};
  uint64_t final_diff{0};
  uint64_t final_spec{0};
  uint64_t final_color{0};

  DeviceBuffer still_buf, mean;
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
    bool subsets{false};
  } tiles;
  DeviceBuffer tile_of_buf, tile_cam_buf, tile_prev_buf, tile_info_buf, tile_proj_buf, tile_vis_buf;
  DeviceBuffer moving_buf, moving_count;
  bool track_moving{true};
  std::array<float, 21> last_knobs{};
  bool have_knobs{false};
  double frame_period{1.0 / 60.0};
  std::chrono::steady_clock::time_point last_trace{};
  bool have_last_trace{false};

  // SHARC radiance cache
  DeviceBuffer sharc_keys, sharc_rad, sharc_hist, sharc_accum, sharc_cnt, sharc_samples;

  int frame_idx{0};
  bool have_prev_cam{false};
  PtCamera prev_cam{};
  bool rendered{false};
  bool has_coat{false};
  PtFrame last_frame{};

  ~Impl() {
    synchronize();
  }

  // -- Resource residency -----------------------------------------------------------------------------------

  void reserve_buf(DeviceBuffer& b, size_t n, bool shared = false) {
    if (b.reserve(mtl_device, n, shared)) resources_dirty = true;
  }

  void collect_resources() {
    if (!resources_dirty) return;
    resident_resources.clear();
    auto add = [&](const DeviceBuffer& b) {
      if (b.buf) resident_resources.push_back(b.buf);
    };
    add(env_buf);
    add(shapes_buf); add(inst_shape); add(tri_vertices);
    add(blas_child); add(blas_box); add(blas_prim); add(blas_parent); add(blas_flags); add(blas_leaves); add(blas_node);
    add(texels); add(textures); add(srgb_lut); add(surface_data);
    add(tri_light_ids); add(tri_lights); add(tri_light_cdf);
    add(tile_looks); add(tile_light_cdf);
    add(tlas_child); add(tlas_box); add(tlas_prim); add(tlas_parent); add(tlas_flags);
    add(prim_boxes); add(keys[0]); add(keys[1]); add(vals[0]); add(vals[1]); add(hist); add(bounds);
    add(prev_pos); add(prev_orn); add(prev_scale);
    add(vbo_copy); add(output_rgba); add(output_depth);
    for (int k = 0; k < 2; ++k) {
      add(g_pos[k]); add(g_norm[k]); add(g_inst[k]);
      add(hist_diff[k]); add(hist_spec[k]); add(hist_mom[k]); add(hist_len[k]); add(hist_albedo[k]);
      add(taa[k]);
    }
    add(g_albedo); add(g_depth); add(g_mat); add(g_coat);
    add(res_init); add(res_a); add(res_b);
    add(curr_diff); add(curr_spec);
    add(var_a); add(var_b); add(den_a); add(den_b); add(spec_a); add(spec_b);
    add(color);
    add(still_buf); add(mean);
    add(tile_of_buf); add(tile_cam_buf); add(tile_prev_buf); add(tile_info_buf); add(tile_proj_buf); add(tile_vis_buf);
    add(moving_buf); add(moving_count);
    add(sharc_keys); add(sharc_rad); add(sharc_hist); add(sharc_accum); add(sharc_cnt); add(sharc_samples);
    resources_dirty = false;
  }

  // -- Command buffer & encoders ---------------------------------------------------------------------------

  void wait_inflight() {
    if (last_cmd) {
      [last_cmd waitUntilCompleted];
      if (last_cmd.status == MTLCommandBufferStatusError && last_cmd.error) {
        fprintf(stderr, "TinyPathTracer Metal error: %s\n",
                last_cmd.error.localizedDescription.UTF8String);
      }
      last_cmd = nil;
    }
  }

  void ensure_cmd() {
    if (!cmd_buf) cmd_buf = [queue commandBuffer];
  }

  void end_compute() {
    if (comp_enc) {
      [comp_enc endEncoding];
      comp_enc = nil;
    }
  }

  void begin_compute() {
    ensure_cmd();
    if (comp_enc && resources_dirty) {
      // Newly allocated buffers must be made resident on the encoder.
      collect_resources();
      if (!resident_resources.empty()) {
        [comp_enc useResources:resident_resources.data()
                         count:resident_resources.size()
                         usage:MTLResourceUsageRead | MTLResourceUsageWrite];
      }
      return;
    }
    if (!comp_enc) {
      comp_enc = [cmd_buf computeCommandEncoder];
      collect_resources();
      if (!resident_resources.empty()) {
        [comp_enc useResources:resident_resources.data()
                         count:resident_resources.size()
                         usage:MTLResourceUsageRead | MTLResourceUsageWrite];
      }
    }
  }

  void commit(bool wait = false) {
    end_compute();
    if (cmd_buf) {
      [cmd_buf commit];
      last_cmd = cmd_buf;
      cmd_buf = nil;
    }
    if (wait) wait_inflight();
  }

  void synchronize() { commit(true); }

  // -- Metal initialization ---------------------------------------------------------------------------------

  void init() {
    if (mtl_device) return;
    @autoreleasepool {
      NSArray<id<MTLDevice>>* devices = MTLCopyAllDevices();
      if (device >= 0 && device < int(devices.count)) {
        mtl_device = devices[device];
      } else {
        mtl_device = MTLCreateSystemDefaultDevice();
      }
      if (!mtl_device) throw std::runtime_error("No Metal GPU device available");
      queue = [mtl_device newCommandQueue];
      if (!queue) throw std::runtime_error("Failed to create Metal command queue");

      std::string source = tiny_path_tracer_metal_preamble;
      source += "\n";
      source += tiny_pt_metal_shared_source;
      source += "\n";
      for (const char* piece : tiny_path_tracer_metal_sources) {
        source += piece;
        source += "\n";
      }

      printf("%s\n", kMetalCompileMessage);
      fflush(stdout);
      const auto t0 = std::chrono::steady_clock::now();
      MTLCompileOptions* opts = [[MTLCompileOptions alloc] init];
      if (@available(macOS 15.0, *)) {
        opts.languageVersion = MTLLanguageVersion3_2;
      } else if (@available(macOS 14.0, *)) {
        opts.languageVersion = MTLLanguageVersion3_1;
      } else if (@available(macOS 13.0, *)) {
        opts.languageVersion = MTLLanguageVersion3_0;
      }
      NSError* ns_err = nil;
      NSString* ns_src = [NSString stringWithUTF8String:source.c_str()];
      library = [mtl_device newLibraryWithSource:ns_src options:opts error:&ns_err];
      if (!library) {
        throw std::runtime_error(std::string("Metal shader compilation failed: ") +
                                 (ns_err ? ns_err.localizedDescription.UTF8String : "unknown error"));
      }

      const char* names[] = {
          "pt_gbuffer",        "pt_sharc_update",    "pt_sharc_insert",  "pt_hash_words",     "pt_sharc_resolve",
          "pt_restir_initial", "pt_restir_reuse",    "pt_shade",         "pt_temporal",       "pt_atrous",
          "pt_atrous_spec",    "pt_color",           "pt_taa",           "pt_taau",           "pt_still",
          "pt_converge",       "pt_composite",       "pt_triangle_boxes","pt_blas_leaf_boxes","pt_instance_boxes",
          "pt_moving",         "pt_tri_lights",      "pt_tri_light_cdf", "pt_tile_light_cdf", "pt_bounds_init",
          "pt_centroid_bounds","pt_morton",          "pt_rs_histogram",  "pt_rs_scan",        "pt_rs_scatter",
          "pt_karras",         "pt_leaves",          "pt_refit"};
      for (const char* name : names) {
        id<MTLFunction> fn = [library newFunctionWithName:[NSString stringWithUTF8String:name]];
        if (!fn) throw std::runtime_error(std::string("Metal kernel not found: ") + name);
        id<MTLComputePipelineState> pso = [mtl_device newComputePipelineStateWithFunction:fn error:&ns_err];
        if (!pso) {
          throw std::runtime_error(std::string("Metal pipeline failed for ") + name + ": " +
                                   (ns_err ? ns_err.localizedDescription.UTF8String : "unknown error"));
        }
        pipelines[name] = pso;
      }
      const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      printf("TinyPathTracer: Metal (%s) compiled 33 kernels in %.2f s\n",
             mtl_device.name.UTF8String, secs);
      fflush(stdout);
    }

    reserve_buf(still_buf, 64, true);
    std::memset(still_buf.contents(), 0, 64);

    std::vector<float> lut(256);
    for (int i = 0; i < 256; ++i) {
      const float c = i / 255.f;
      lut[i] = c <= 0.04045f ? c / 12.92f : std::pow((c + 0.055f) / 1.055f, 2.4f);
    }
    upload(srgb_lut, lut.data(), lut.size() * sizeof(float));

    reserve_buf(sharc_keys, size_t(kSharcTableSize) * 4, false);
    reserve_buf(sharc_rad, size_t(kSharcTableSize) * 16, false);
    reserve_buf(sharc_hist, size_t(kSharcTableSize) * 4, false);
    reserve_buf(sharc_accum, size_t(kSharcTableSize) * 16, false);
    reserve_buf(sharc_cnt, size_t(kSharcTableSize) * 4, false);
    memset8(sharc_accum, 0);
    memset8(sharc_cnt, 0);
    reset();
    commit(true);
  }

  // -- Buffer operations & kernel dispatch -----------------------------------------------------------------

  void upload(DeviceBuffer& buf, const void* data, size_t bytes) {
    reserve_buf(buf, bytes, true);
    if (bytes && data) std::memcpy(buf.contents(), data, bytes);
  }

  void memset8(DeviceBuffer& buf, unsigned char value, size_t bytes = size_t(-1), size_t offset = 0) {
    if (!buf.buf) return;
    if (bytes == size_t(-1)) bytes = buf.bytes - offset;
    if (bytes == 0) return;
    end_compute();
    ensure_cmd();
    id<MTLBlitCommandEncoder> blit = [cmd_buf blitCommandEncoder];
    [blit fillBuffer:buf.buf range:NSMakeRange(offset, bytes) value:value];
    [blit endEncoding];
  }

  void copy_buf(DeviceBuffer& dst, size_t dst_off, DeviceBuffer& src, size_t src_off, size_t bytes) {
    if (bytes == 0 || !dst.buf || !src.buf) return;
    end_compute();
    ensure_cmd();
    id<MTLBlitCommandEncoder> blit = [cmd_buf blitCommandEncoder];
    [blit copyFromBuffer:src.buf sourceOffset:src_off toBuffer:dst.buf destinationOffset:dst_off size:bytes];
    [blit endEncoding];
  }

  struct BindArg {
    const void* data;
    size_t size;
    id<MTLBuffer> buf;
  };
  template <typename T>
  static BindArg bytes_arg(const T& v) {
    return {&v, sizeof(T), nil};
  }
  static BindArg buffer_arg(const DeviceBuffer& b) {
    return {nullptr, 0, b.buf};
  }

  void dispatch_blocks(const char* name, unsigned grid, int block, std::initializer_list<BindArg> args) {
    if (grid == 0 || block <= 0) return;
    begin_compute();
    id<MTLComputePipelineState> pso = pipelines.at(name);
    [comp_enc setComputePipelineState:pso];
    NSUInteger idx = 0;
    for (const BindArg& a : args) {
      if (a.buf) {
        [comp_enc setBuffer:a.buf offset:0 atIndex:idx];
      } else {
        [comp_enc setBytes:a.data length:a.size atIndex:idx];
      }
      ++idx;
    }
    [comp_enc dispatchThreadgroups:MTLSizeMake(grid, 1, 1)
             threadsPerThreadgroup:MTLSizeMake(NSUInteger(block), 1, 1)];
  }

  void dispatch(const char* name, long long threads, std::initializer_list<BindArg> args, int block = 128) {
    if (threads <= 0) return;
    const unsigned grid = unsigned((threads + block - 1) / block);
    dispatch_blocks(name, grid, block, args);
  }

  void reset() {
    frame_idx = 0;
    have_prev_cam = false;
    if (mtl_device) {
      memset8(sharc_keys, 0);
      memset8(sharc_rad, 0);
      memset8(sharc_hist, 0);
    }
  }

  // -- BVHs -------------------------------------------------------------------------------------------------

  void sort(int n) {
    const unsigned blocks = unsigned((n + kRadixTile - 1) / kRadixTile);
    reserve_buf(hist, size_t(256) * blocks * 4, false);
    const int count = int(256 * blocks);
    for (int pass = 0; pass < 4; ++pass) {
      const int shift = 8 * pass;
      const int in = pass & 1, out = 1 - in;
      PtRsHistArgs hargs{keys[in].addr, hist.addr, n, shift};
      dispatch_blocks("pt_rs_histogram", blocks, 256, {bytes_arg(hargs)});
      PtRsScanArgs sargs{hist.addr, count, 0};
      dispatch_blocks("pt_rs_scan", 1, 1024, {bytes_arg(sargs)});
      PtRsScatterArgs cargs{keys[in].addr, vals[in].addr, keys[out].addr, vals[out].addr, hist.addr, n, shift};
      dispatch_blocks("pt_rs_scatter", blocks, 256, {bytes_arg(cargs)});
    }
  }

  void reserve_sort(int n) {
    for (int k = 0; k < 2; ++k) {
      reserve_buf(keys[k], size_t(n) * 4, false);
      reserve_buf(vals[k], size_t(n) * 4, false);
    }
    reserve_buf(prim_boxes, size_t(n) * 24, false);
    reserve_buf(bounds, 24, false);
  }

  void build_tree(int n, int base, int prim_offset, uint64_t child, uint64_t parent, uint64_t prim, uint64_t box) {
    dispatch_blocks("pt_bounds_init", 1, 32, {buffer_arg(bounds)});
    PtCentroidArgs cargs{prim_boxes.addr, bounds.addr, n, 0};
    dispatch("pt_centroid_bounds", n, {bytes_arg(cargs)});
    PtMortonArgs margs{prim_boxes.addr, bounds.addr, keys[0].addr, vals[0].addr, n, 0};
    dispatch("pt_morton", n, {bytes_arg(margs)});
    if (n > 1) {
      sort(n);
      PtKarrasArgs kargs{keys[0].addr, child, parent, n, base};
      dispatch("pt_karras", n - 1, {bytes_arg(kargs)});
    }
    PtLeavesArgs largs{vals[0].addr, prim_boxes.addr, prim, box, n, base, prim_offset, 0};
    dispatch("pt_leaves", n, {bytes_arg(largs)});
  }

  void refit(uint64_t leaves, int first_leaf, int count, uint64_t parent, uint64_t child, uint64_t box,
             DeviceBuffer& flags, uint64_t packed = 0) {
    memset8(flags, 0);
    PtRefitArgs rargs{leaves, parent, child, box, flags.addr, packed, first_leaf, count};
    dispatch("pt_refit", count, {bytes_arg(rargs)});
  }

  void build_blas(uint64_t vertices) {
    memset8(blas_parent, 0xff);
    for (int s : mesh_shapes) {
      const PtShape& sh = shapes[s];
      const int n = sh.num_tris, first = sh.tri_offset;
      reserve_sort(n);
      PtTriBoxesArgs tbargs{vertices, tri_vertices.addr, prim_boxes.addr, first, n};
      dispatch("pt_triangle_boxes", n, {bytes_arg(tbargs)});
      build_tree(n, sh.node_offset, sh.tri_offset, blas_child.addr, blas_parent.addr, blas_prim.addr, blas_box.addr);
    }
    blas_built = true;
    refit_blas(vertices);
  }

  void refit_blas(uint64_t vertices) {
    if (num_leaves <= 0) return;
    PtBlasLeafArgs blargs{vertices, tri_vertices.addr, blas_leaves.addr, blas_prim.addr,
                          blas_box.addr, blas_node.addr, num_leaves, 0};
    dispatch("pt_blas_leaf_boxes", num_leaves, {bytes_arg(blargs)});
    refit(blas_leaves.addr, 0, num_leaves, blas_parent.addr, blas_child.addr, blas_box.addr, blas_flags,
          blas_node.addr);
  }

  void build_tlas(const PtScene& scene) {
    const int n = num_instances;
    reserve_sort(n);
    const size_t nodes = size_t(2 * n - 1);
    reserve_buf(tlas_child, nodes * 8, false);
    reserve_buf(tlas_box, nodes * 24, false);
    reserve_buf(tlas_prim, nodes * 4, false);
    reserve_buf(tlas_parent, nodes * 4, false);
    reserve_buf(tlas_flags, nodes * 4, false);
    dispatch("pt_instance_boxes", n, {bytes_arg(scene), buffer_arg(prim_boxes)});
    memset8(tlas_parent, 0xff, nodes * 4);
    build_tree(n, 0, 0, tlas_child.addr, tlas_parent.addr, tlas_prim.addr, tlas_box.addr);
    refit(0, n - 1, n, tlas_parent.addr, tlas_child.addr, tlas_box.addr, tlas_flags, 0);
  }

  // -- the scene --------------------------------------------------------------------------------------------

  bool update_scene(const TinyPathTracerScene& sc, TinyPathTracerInterop* io) {
    std::vector<long long> sig;
    sig.push_back(sc.total_instances);
    sig.push_back(sc.vbo);
    sig.push_back(sc.vertex_bytes);
    for (const auto& s : sc.shapes) {
      sig.insert(sig.end(), {s.vertex_offset, s.num_vertices, (long long)s.index_buffer, s.num_indices,
                             s.primitive_type, s.texture, s.instance_offset, s.num_instances, s.sphere ? 1 : 0});
      sig.push_back(s.surface_version);
      const auto texture_version = [&](int index) {
        if (index < 0 || index >= int(sc.textures.size())) return;
        sig.push_back(sc.textures[index].version);
        sig.push_back(sc.textures[index].texture_id);
      };
      texture_version(s.texture);
      if (s.surface) {
        texture_version(s.surface->normal_texture);
        texture_version(s.surface->roughness_texture);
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
      }
      return false;
    }
    signature = sig;
    materials = mats;

    shapes.assign(sc.shapes.size(), PtShape{});
    mesh_shapes.clear();
    std::vector<int> tris;
    std::vector<int> leaves;
    std::vector<int> index_buffer;
    std::vector<float> extra;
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
      s.normal_texture = s.roughness_texture = s.tangent_offset = -1;
      s.roughness = -1.f;
      if (d.surface) {
        const auto& m = *d.surface;
        if (m.normal_texture >= int(sc.textures.size()) || m.roughness_texture >= int(sc.textures.size()))
          throw std::out_of_range("Surface texture index");
        s.normal_texture = m.normal_texture;
        s.normal_scale = m.normal_scale;
        s.roughness_texture = m.roughness_texture;
        s.roughness = m.roughness;
        s.anisotropy = m.anisotropy;
        s.tangent_cos = std::cos(m.rotation);
        s.tangent_sin = std::sin(m.rotation);
        s.single_sided_emission = m.single_sided_emission;
        std::copy_n(m.absorption, 3, s.absorption);
        if (!m.tangents.empty()) {
          if (m.tangents.size() != size_t(d.num_vertices) * 4)
            throw std::invalid_argument("Tangent count must match vertex count");
          s.tangent_offset = int(extra.size());
          extra.insert(extra.end(), m.tangents.begin(), m.tangents.end());
        }
        s.film_offset = int(extra.size());
        s.film_size = int(m.film.size() / 3);
        extra.insert(extra.end(), m.film.begin(), m.film.end());
      }
      if (d.num_instances <= 0) continue;
      if (d.sphere) {
        s.kind = 1;
        continue;
      }
      if (d.primitive_type != TINY_TRIANGLES || d.num_indices < 3) continue;
      const int* indices = d.indices;
      if (io && d.index_buffer) {
        index_buffer.resize(d.num_indices);
        io->read_indices(d.index_buffer, index_buffer);
        indices = index_buffer.data();
      }
      if (!indices) continue;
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
    total_tris = int(tris.size() / 3);
    total_nodes = nodes;
    num_leaves = int(leaves.size());
    upload(surface_data, extra.data(), extra.size() * sizeof(float));
    upload(tri_vertices, tris.data(), tris.size() * 4);
    upload(blas_leaves, leaves.data(), leaves.size() * 4);
    const size_t n_nodes = size_t(std::max(nodes, 1));
    reserve_buf(blas_child, n_nodes * 8, false);
    reserve_buf(blas_box, n_nodes * 24, false);
    reserve_buf(blas_prim, n_nodes * 4, false);
    reserve_buf(blas_parent, n_nodes * 4, false);
    reserve_buf(blas_flags, n_nodes * 4, false);
    reserve_buf(blas_node, n_nodes * 64, false);
    blas_built = false;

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

    // Textures
    std::vector<PtTexture> tex_table(std::max<size_t>(sc.textures.size(), 1), PtTexture{0, 0, 0, 1});
    std::vector<char> used(sc.textures.size(), 0);
    for (const auto& s : shapes) {
      if (s.kind >= 0) {
        for (int index : {s.texture, s.normal_texture, s.roughness_texture})
          if (index >= 0) used[index] = 1;
      }
    }
    struct Wanted {
      size_t i;
      int width, height;
    };
    std::vector<Wanted> wanted;
    size_t live = 0;
    for (size_t i = 0; i < sc.textures.size(); ++i) {
      const TinyPathTracerTextureDesc& d = sc.textures[i];
      if (!used[i] || !d.texture_id) continue;
      int tw = d.width, th = d.height;
      if (io) io->texture_size(d.texture_id, tw, th);
      if (tw <= 0 || th <= 0) continue;
      wanted.push_back(Wanted{i, tw, th});
      live += size_t(tw) * th;
    }
    if (texels_used > 2 * live + (size_t(1) << 20)) {
      texture_cache.clear();
      texels_used = 0;
    }
    const size_t kept = texels_used;
    std::vector<size_t> read;
    for (const Wanted& w : wanted) {
      const TinyPathTracerTextureDesc& d = sc.textures[w.i];
      const int filter = d.filtering ? 1 : 0;
      auto it = texture_cache.find(d.texture_id);
      if (it != texture_cache.end() && it->second.version == d.version && it->second.width == w.width &&
          it->second.height == w.height) {
        tex_table[w.i] = PtTexture{int(it->second.offset), w.width, w.height, filter};
        continue;
      }
      texture_cache[d.texture_id] = CachedTexture{d.version, texels_used, w.width, w.height};
      tex_table[w.i] = PtTexture{int(texels_used), w.width, w.height, filter};
      texels_used += size_t(w.width) * w.height;
      read.push_back(w.i);
    }
    const size_t need = std::max<size_t>(texels_used, 1) * 4;
    if (need > texels.bytes) {
      DeviceBuffer bigger;
      bigger.reserve(mtl_device, std::max(need, texels.bytes + texels.bytes / 2), true);
      if (texels.contents() && kept) {
        std::memcpy(bigger.contents(), texels.contents(), kept * 4);
      }
      std::swap(texels.buf, bigger.buf);
      std::swap(texels.addr, bigger.addr);
      std::swap(texels.bytes, bigger.bytes);
      std::swap(texels.shared, bigger.shared);
      resources_dirty = true;
    }
    if (texels_used == 0) {
      const unsigned white = 0xffffffffu;
      upload(texels, &white, 4);
    }
    if (io) {
      io->copy_textures(sc, tex_table, read, texels.contents());
    } else {
      unsigned char* dst = static_cast<unsigned char*>(texels.contents());
      for (size_t i : read) {
        const auto& t = tex_table[i];
        std::memcpy(dst + size_t(t.offset) * 4, sc.textures[i].rgba, size_t(t.width) * t.height * 4);
      }
    }
    upload(textures, tex_table.data(), tex_table.size() * sizeof(PtTexture));
    if (shapes.empty()) {
      PtShape empty{};
      empty.kind = -1;
      shapes.push_back(empty);
    }
    upload(shapes_buf, shapes.data(), shapes.size() * sizeof(PtShape));

    have_prev_instances = false;
    rebuild_tri_lights();
    update_has_coat();
    reset();
    return true;
  }

  void update_has_coat() {
    has_coat = false;
    for (const PtShape& sh : shapes) {
      has_coat |= sh.kind >= 0 && sh.material == TINY_MATERIAL_GLASS && sh.param <= 1.0001f;
      has_coat |= sh.kind >= 0 && sh.material == TINY_MATERIAL_LAMBERTIAN && sh.coat > 0.f;
    }
  }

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
    reserve_buf(tri_lights, size_t(std::max(tri_light_count, 1)) * 64, false);
    reserve_buf(tri_light_cdf, size_t(std::max(tri_light_count, 1)) * 4, false);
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
    for (int k = 0; k < 2; ++k) {
      reserve_buf(g_pos[k], n * 16, false);
      reserve_buf(g_norm[k], n * 16, false);
      reserve_buf(g_inst[k], n * 4, false);
      reserve_buf(hist_diff[k], n * 16, false);
      reserve_buf(hist_spec[k], n * 16, false);
      reserve_buf(hist_albedo[k], n * 16, false);
      reserve_buf(hist_mom[k], n * 8, false);
      reserve_buf(hist_len[k], n * 4, false);
    }
    reserve_buf(g_albedo, n * 16, false);
    reserve_buf(g_depth, n * 4, false);
    reserve_buf(g_mat, n * 4, false);
    reserve_buf(g_coat, n * 4, false);
    reserve_buf(res_init, n * sizeof(PtReservoir), false);
    reserve_buf(res_a, n * sizeof(PtReservoir), false);
    reserve_buf(res_b, n * sizeof(PtReservoir), false);
    memset8(res_a, 0);
    reserve_buf(curr_diff, n * 16, false);
    reserve_buf(curr_spec, n * 16, false);
    reserve_buf(var_a, n * 4, false);
    reserve_buf(var_b, n * 4, false);
    reserve_buf(den_a, n * 16, false);
    reserve_buf(den_b, n * 16, false);
    reserve_buf(spec_a, n * 16, false);
    reserve_buf(spec_b, n * 16, false);
    reserve_buf(color, n * 16, false);
    reserve_buf(taa[0], size_t(out_w) * out_h * 16, false);
    reserve_buf(taa[1], size_t(out_w) * out_h * 16, false);
    reserve_buf(mean, size_t(out_w) * out_h * 16, false);
    const int tile = sharc_tile(w, h, out_w);
    const size_t tile_count = size_t((w + tile - 1) / tile) * ((h + tile - 1) / tile);
    reserve_buf(sharc_samples, tile_count * kSharcTileBytes, false);
    frame_idx = 0;
    have_prev_cam = false;
  }

  PtBuffers buffers() {
    PtBuffers b{};
    b.g_pos = g_pos[gi].addr;
    b.g_norm = g_norm[gi].addr;
    b.g_inst = g_inst[gi].addr;
    b.g_albedo = g_albedo.addr;
    b.g_depth = g_depth.addr;
    b.g_mat = g_mat.addr;
    b.prev_g_pos = g_pos[1 - gi].addr;
    b.prev_g_norm = g_norm[1 - gi].addr;
    b.prev_g_inst = g_inst[1 - gi].addr;
    b.res_init = res_init.addr;
    b.res_prev = res_a.addr;
    b.res_out = res_b.addr;
    b.res_final = res_a.addr;
    b.curr_diff = curr_diff.addr;
    b.curr_spec = curr_spec.addr;
    b.prev_hist_diff = hist_diff[hi].addr;
    b.prev_hist_spec = hist_spec[hi].addr;
    b.prev_hist_mom = hist_mom[hi].addr;
    b.prev_hist_len = hist_len[hi].addr;
    b.hist_diff = hist_diff[1 - hi].addr;
    b.hist_spec = hist_spec[1 - hi].addr;
    b.hist_mom = hist_mom[1 - hi].addr;
    b.hist_len = hist_len[1 - hi].addr;
    b.var = var_a.addr;
    b.prev_hist_albedo = hist_albedo[hi].addr;
    b.hist_albedo = hist_albedo[1 - hi].addr;
    b.sharc_keys = sharc_keys.addr;
    b.sharc_rad = sharc_rad.addr;
    b.sharc_hist = sharc_hist.addr;
    b.sharc_accum = sharc_accum.addr;
    b.sharc_cnt = sharc_cnt.addr;
    b.sharc_samples = sharc_samples.addr;
    b.shade_packed = 0;
    b.shade_packed_spec = 0;
    b.g_coat = g_coat.addr;
    b.still = still_buf.addr;
    if (moving_count.buf) {
      b.moving_boxes = moving_buf.addr;
      b.moving_count = moving_count.addr;
    }
    if (tiles.active) {
      b.tile_of = tile_of_buf.addr;
      b.tile_cam = tile_cam_buf.addr;
      b.tile_prev = tile_prev_buf.addr;
      b.tile_info = tile_info_buf.addr;
      b.tile_proj = tile_proj_buf.addr;
      b.tile_vis = tile_vis_buf.addr;
      b.tile_words = tiles.words;
      b.tile_looks = light_sets.empty() ? 0 : tile_looks.addr;
      b.tile_light_cdf = have_tile_cdf ? tile_light_cdf.addr : 0;
    }
    return b;
  }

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
    auto same_pose = [](const PtCamera& a, const PtCamera& b) {
      return std::memcmp(a.eye, b.eye, sizeof(a.eye)) == 0 && std::memcmp(a.u, b.u, sizeof(a.u)) == 0 &&
             std::memcmp(a.v, b.v, sizeof(a.v)) == 0 && std::memcmp(a.w, b.w, sizeof(a.w)) == 0;
    };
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
      const int set = tile.lights >= 0 && tile.lights < int(light_sets.size()) ? tile.lights : -1;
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
      std::vector<int> tile_of(size_t(width) * height, -1);
      for (int t = 0; t < n; ++t) {
        const int* in = &T.info[size_t(t) * 24];
        for (int y = in[5]; y < in[7]; ++y)
          std::fill(&tile_of[size_t(y) * width + in[4]], &tile_of[size_t(y) * width + in[6]], t);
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

  static std::array<float, 21> knobs(const TinyPathTracer& t) {
    return {t.denoise ? 1.f : 0.f, t.firefly_clamp, t.taa_blend, t.taa_clamp, t.taau_sharpness, t.taau_floor,
            t.history_frames, t.spec_history_frames, float(t.specular_bounces), float(t.denoise_passes),
            t.sun_scale, t.sky_scale, t.lamp_scale, t.converge ? 1.f : 0.f, t.converge_after, t.scale,
            t.history_clamp, float(t.moving_history), float(t.coat_samples), float(t.taa), t.environment_rotation};
  }

  void trace(PtScene& scene, const TinyPathTracerScene& sc, int width, int height, int output_width,
             int output_height, int tonemap, float exposure, bool use_denoiser, float clamp_indirect,
             const TinyPathTracer& settings) {
    resize(width, height, output_width, output_height);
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
    f.vp_tiles = tiles.active ? tiles.count : 0;
    f.vp_tile = -1;
    f.vp_cache = -1;
    f.vp_x0 = 0; f.vp_y0 = 0; f.vp_w = w; f.vp_h = h;
    f.vp_cx0 = 0; f.vp_cy0 = 0; f.vp_cx1 = w; f.vp_cy1 = h;
    f.vp_hist = 1;
    f.pv_x0 = 0; f.pv_y0 = 0; f.pv_w = w; f.pv_h = h;
    f.pv_cx0 = 0; f.pv_cy0 = 0; f.pv_cx1 = w; f.pv_cy1 = h;
    if (tiles.active != tiles.was_active) have_prev_cam = false;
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
      if (tiles.active) f.cam_moved = 0;
    } else {
      f.prev = f.cam;
      f.cam_moved = 0;
      frame_idx = 0;
    }
    if (frame_idx > 0) gi = 1 - gi;
    f.frame_idx = frame_idx;
    {
      const auto now = std::chrono::steady_clock::now();
      if (have_last_trace) {
        const double dt = std::chrono::duration<double>(now - last_trace).count();
        if (dt > 0.0 && dt < 1.0) frame_period = 0.9 * frame_period + 0.1 * dt;
      }
      last_trace = now;
      have_last_trace = true;
      const auto k = knobs(settings);
      const bool knobs_changed = !have_knobs || k != last_knobs;
      last_knobs = k;
      have_knobs = true;
      const bool cam_changed =
          !have_prev_cam || (!tiles.active && std::memcmp(&f.cam, &prev_cam, sizeof(PtCamera)) != 0);
      f.still_reset = (frame_idx == 0 || cam_changed || knobs_changed) ? 1 : 0;
      f.converge_delay = settings.converge
                             ? int(std::ceil(std::max(settings.converge_after, 0.f) / std::max(frame_period, 1e-4)))
                             : -1;
    }
    f.taa = settings.taa;
    f.jitter_x = f.taa ? halton(frame_idx % 16 + 1, 2) : 0.5f;
    f.jitter_y = f.taa ? halton(frame_idx % 16 + 1, 3) : 0.5f;
    const long long pixels = (long long)w * h;
    const int tile = sharc_tile(w, h, out_w);
    const int tw = (w + tile - 1) / tile, th = (h + tile - 1) / tile;
    f.sharc_tile = tile;
    f.shade_y0 = 0;
    f.shade_y1 = h;
    f.tile_y0 = 0;
    f.tile_y1 = th;

    PtLights L = lights;
    L.env_scale = settings.sky_scale;
    L.env_rotation = settings.environment_rotation / 360.f;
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

    tile_lamps = false;
    if (tiles.active && !light_sets.empty()) {
      std::vector<PtLook> looks = light_sets;
      for (PtLook& look : looks) {
        PtLights& l = look.lights;
        l.env_scale = L.env_scale;
        l.env_rotation = L.env_rotation;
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

    // 1. G-buffer & ReSTIR DI
    dispatch("pt_gbuffer", pixels, {bytes_arg(scene), bytes_arg(L), bytes_arg(f), bytes_arg(b)});
    if (L.lamp_on || tile_lamps || scene.tri_light_count > 0) {
      dispatch("pt_restir_initial", pixels, {bytes_arg(scene), bytes_arg(L), bytes_arg(f), bytes_arg(b)});
      dispatch("pt_restir_reuse", pixels, {bytes_arg(scene), bytes_arg(L), bytes_arg(f), bytes_arg(b)});
      std::swap(res_a.buf, res_b.buf);
      std::swap(res_a.addr, res_b.addr);
      std::swap(res_a.bytes, res_b.bytes);
      b = buffers();
    }

    // 2. SHARC radiance cache
    const int paths = tw * th;
    dispatch("pt_sharc_update", paths, {bytes_arg(scene), bytes_arg(L), bytes_arg(f), bytes_arg(b)});
    const int samples = paths * 4;
    dispatch("pt_sharc_insert", samples, {bytes_arg(b), bytes_arg(samples)});
    dispatch("pt_sharc_resolve", kSharcTableSize, {bytes_arg(b)}, 256);

    // 3. Shading
    dispatch("pt_shade", pixels, {bytes_arg(scene), bytes_arg(L), bytes_arg(f), bytes_arg(b)});

    // 4. Temporal accumulation
    dispatch("pt_temporal", pixels, {bytes_arg(scene), bytes_arg(f), bytes_arg(b)});
    hi = 1 - hi;

    // 5. A-trous diffuse denoiser
    uint64_t src = hist_diff[hi].addr;
    uint64_t var_in = var_a.addr;
    if (use_denoiser) {
      uint64_t dsts[2] = {den_a.addr, den_b.addr};
      uint64_t vars[2] = {var_b.addr, var_a.addr};
      const int steps[6] = {1, 2, 4, 8, 16, 32};
      const int passes = std::min(std::max(settings.denoise_passes, 1), 6);
      for (int k = 0; k < passes; ++k) {
        PtAtrousArgs aargs{src, var_in, dsts[k % 2], vars[k % 2], steps[k], 0};
        dispatch("pt_atrous", pixels, {bytes_arg(f), bytes_arg(b), bytes_arg(aargs)});
        src = dsts[k % 2];
        var_in = vars[k % 2];
      }
    }
    final_diff = src;

    // 6. A-trous specular denoiser
    uint64_t spec = hist_spec[hi].addr;
    if (use_denoiser) {
      uint64_t dsts[2] = {spec_a.addr, spec_b.addr};
      for (int k = 0; k < (has_coat ? 4 : 2); ++k) {
        PtAtrousSpecArgs sargs{spec, dsts[k % 2], 1 << k, 0};
        dispatch("pt_atrous_spec", pixels, {bytes_arg(scene), bytes_arg(f), bytes_arg(b), bytes_arg(sargs)});
        spec = dsts[k % 2];
      }
    }
    final_spec = spec;

    // 7. Color, TAA/TAAU, convergence
    {
      const int current_albedo = (out_w != w || out_h != h) ? 1 : 0;
      PtColorArgs cargs{final_diff, final_spec, color.addr, current_albedo, 0};
      dispatch("pt_color", pixels, {bytes_arg(f), bytes_arg(b), bytes_arg(cargs)});

      const uint64_t prev = taa[ti].addr;
      const uint64_t out = taa[1 - ti].addr;
      PtTaaArgs targs{color.addr, prev, out, out_w, out_h};
      if (out_w == w && out_h == h) {
        dispatch("pt_taa", pixels, {bytes_arg(scene), bytes_arg(f), bytes_arg(b), bytes_arg(targs)});
      } else {
        dispatch("pt_taau", (long long)out_w * out_h, {bytes_arg(scene), bytes_arg(f), bytes_arg(b), bytes_arg(targs)});
      }
      ti = 1 - ti;
      final_color = out;

      dispatch_blocks("pt_still", 1, 1, {bytes_arg(f), bytes_arg(b)});
      if (f.converge_delay >= 0) {
        const int count = out_w * out_h;
        PtConvergeArgs cvargs{out, mean.addr, count, 0};
        dispatch("pt_converge", count, {bytes_arg(f), bytes_arg(b), bytes_arg(cvargs)});
        final_color = mean.addr;
      }
    }
    prev_cam = f.cam;
    have_prev_cam = true;
    last_frame = f;
    ++frame_idx;
  }

  void composite(uint64_t rgba_addr, uint64_t depth_addr) {
    PtBuffers b = buffers();
    PtFrame f = last_frame;
    PtCompositeArgs args{final_color, rgba_addr, depth_addr, final_diff, final_spec, out_w, out_h};
    dispatch("pt_composite", (long long)out_w * out_h, {bytes_arg(f), bytes_arg(b), bytes_arg(args)});
  }

  void hash_scene(uint64_t base, long long used, long long inst_offset, size_t inst_bytes,
                  bool vertices_dirty, bool instances_dirty) {
    auto hash = [&](uint64_t ptr, long long n, size_t offset, unsigned blocks) {
      memset8(still_buf, 0, 8, offset);
      if (n <= 0) return;
      PtHashWordsArgs args{ptr, still_buf.addr + offset, uint64_t(n)};
      dispatch_blocks("pt_hash_words", blocks, 256, {bytes_arg(args)});
    };
    if (vertices_dirty) hash(base, used / 4, 0, 512);
    if (instances_dirty) {
      const unsigned blocks = unsigned(std::min<size_t>(512, std::max<size_t>(1, (inst_bytes + 255) / 256)));
      hash(base + uint64_t(inst_offset), static_cast<long long>(inst_bytes), 8, blocks);
    }
  }

  PtScene prepare_scene(uint64_t base, long long inst_offset, bool refit_flag) {
    PtScene scene{};
    scene.inst_shape = inst_shape.addr;
    scene.shapes = shapes_buf.addr;
    scene.tri_vertices = tri_vertices.addr;
    scene.blas_child = blas_child.addr;
    scene.blas_box = blas_box.addr;
    scene.blas_prim = blas_prim.addr;
    scene.blas_node = blas_node.addr;
    scene.texels = texels.addr;
    scene.textures = textures.addr;
    scene.srgb_lut = srgb_lut.addr;
    scene.environments = env_buf.addr;
    scene.surface_data = surface_data.addr;
    scene.num_instances = num_instances;
    scene.eps_abs = 1e-4f;
    scene.eps_rel = 2e-6f;
    const size_t inst_bytes = size_t(num_instances) * 16;
    const uint64_t inst = base + uint64_t(inst_offset);
    scene.vertices = base;
    scene.inst_pos = inst;
    scene.inst_orn = inst + inst_bytes;
    scene.inst_color = inst + 2 * inst_bytes;
    scene.inst_scale = inst + 3 * inst_bytes;
    reserve_buf(prev_pos, std::max<size_t>(inst_bytes, 16), false);
    reserve_buf(prev_orn, std::max<size_t>(inst_bytes, 16), false);
    reserve_buf(prev_scale, std::max<size_t>(inst_bytes, 16), false);
    if (!have_prev_instances) {
      copy_buf(prev_pos, 0, vbo_copy, size_t(inst_offset), inst_bytes);
      copy_buf(prev_orn, 0, vbo_copy, size_t(inst_offset) + inst_bytes, inst_bytes);
      copy_buf(prev_scale, 0, vbo_copy, size_t(inst_offset) + 3 * inst_bytes, inst_bytes);
      have_prev_instances = true;
    }
    scene.prev_pos = prev_pos.addr;
    scene.prev_orn = prev_orn.addr;
    scene.prev_scale = prev_scale.addr;

    if (!mesh_shapes.empty()) {
      if (!blas_built) {
        build_blas(scene.vertices);
      } else if (refit_flag) {
        refit_blas(scene.vertices);
      }
    }
    if (num_instances > 0) build_tlas(scene);
    if (num_instances > 0 && track_moving) {
      reserve_buf(moving_buf, size_t(1024) * 13 * 4, false);
      reserve_buf(moving_count, 16, false);
      memset8(moving_count, 0, 4);
      PtMovingArgs margs{prim_boxes.addr, moving_buf.addr, moving_count.addr};
      dispatch("pt_moving", num_instances, {bytes_arg(scene), bytes_arg(margs)});
    }
    scene.tri_light_count = tri_light_count;
    scene.tri_lights = tri_lights.addr;
    scene.tri_light_cdf = tri_light_cdf.addr;
    if (tri_light_count > 0) {
      PtTriLightsArgs tlargs{tri_light_ids.addr, tri_lights.addr, tri_light_count, 0};
      dispatch("pt_tri_lights", tri_light_count, {bytes_arg(scene), bytes_arg(tlargs)});
      PtCdfArgs cdfargs{tri_lights.addr, 0, tri_light_cdf.addr, tri_light_count, 0};
      dispatch_blocks("pt_tri_light_cdf", 1, 1024, {bytes_arg(cdfargs)});
      have_tile_cdf = tiles.active && tiles.subsets && tiles.count > 0;
      if (have_tile_cdf) {
        reserve_buf(tile_light_cdf, size_t(tiles.count) * tri_light_count * 4, false);
        PtCdfArgs tcdfargs{tri_lights.addr, tile_vis_buf.addr, tile_light_cdf.addr, tri_light_count, tiles.words};
        dispatch_blocks("pt_tile_light_cdf", unsigned(tiles.count), 1024, {bytes_arg(tcdfargs)});
      }
    } else {
      have_tile_cdf = false;
    }
    scene.tlas_child = tlas_child.addr;
    scene.tlas_box = tlas_box.addr;
    scene.tlas_prim = tlas_prim.addr;
    scene.tlas_leaves = num_instances;
    return scene;
  }

  void finish_instances(long long inst_offset) {
    const size_t inst_bytes = size_t(num_instances) * 16;
    copy_buf(prev_pos, 0, vbo_copy, size_t(inst_offset), inst_bytes);
    copy_buf(prev_orn, 0, vbo_copy, size_t(inst_offset) + inst_bytes, inst_bytes);
    copy_buf(prev_scale, 0, vbo_copy, size_t(inst_offset) + 3 * inst_bytes, inst_bytes);
  }

  void render(const TinyPathTracerScene& sc, const int vp[4], const TinyPathTracer& settings,
              const std::vector<TinyViewportTile>* vt, TinyPathTracerInterop* io) {
    @autoreleasepool {
      init();
      wait_inflight();
      if (vp[2] <= 0 || vp[3] <= 0) return;

      const bool tiled = vt && !vt->empty();
      const float scale = tiled ? 1.f : (settings.scale > 0.f ? settings.scale : 1.f);
      const int width = std::max(1, int(std::lround(vp[2] * scale)));
      const int height = std::max(1, int(std::lround(vp[3] * scale)));
      update_lights(sc.up_axis);
      if (environment_pixels.size() * sizeof(float) > env_buf.bytes) {
        upload(env_buf, environment_pixels.data(), environment_pixels.size() * sizeof(float));
      }
      const bool rebuilt = update_scene(sc, io);
      track_moving = settings.moving_history > 0;
      tiles.was_active = tiles.active;
      tiles.active = tiled;
      if (tiled) set_tiles(*vt, vp[2], vp[3], vp[0], vp[1]);

      const size_t inst_bytes = size_t(num_instances) * 16;
      long long used = 0;
      for (const auto& d : sc.shapes) used = std::max(used, (long long)(d.vertex_offset + d.num_vertices) * 36);
      used = std::min(used, (long long)sc.vertex_bytes);
      const long long inst_offset = (used + 15) & ~15LL;
      const size_t buffer_bytes = size_t(inst_offset) + 4 * inst_bytes;

      const bool versions_provided = sc.vertex_version != 0 || sc.instance_version != 0;
      bool vertices_dirty = rebuilt || !have_versions || !versions_provided || sc.vertex_version != vertex_version;
      bool instances_dirty = rebuilt || !have_versions || !versions_provided || sc.instance_version != instance_version;
      if (buffer_bytes > vbo_copy.bytes) vertices_dirty = instances_dirty = true;
      reserve_buf(vbo_copy, buffer_bytes, true);

      unsigned char* dst = static_cast<unsigned char*>(vbo_copy.contents());
      if (io) {
        if (vertices_dirty && used > 0) {
          io->read_vbo_range(sc.vbo, 0, size_t(used), dst);
        }
        if (instances_dirty && inst_bytes > 0) {
          io->read_vbo_range(sc.vbo, size_t(sc.vertex_bytes), 4 * inst_bytes, dst + inst_offset);
        }
      } else {
        if (vertices_dirty && used > 0 && sc.vertices) {
          std::memcpy(dst, sc.vertices, size_t(used));
        }
        if (instances_dirty && inst_bytes > 0 && sc.instances) {
          std::memcpy(dst + inst_offset, sc.instances, 4 * inst_bytes);
        }
      }
      vertex_version = sc.vertex_version;
      instance_version = sc.instance_version;
      have_versions = true;

      hash_scene(vbo_copy.addr, used, inst_offset, inst_bytes, vertices_dirty, instances_dirty);
      PtScene scene = prepare_scene(vbo_copy.addr, inst_offset, vertices_dirty);
      trace(scene, sc, width, height, vp[2], vp[3], settings.tonemap, settings.exposure, settings.denoise,
            settings.firefly_clamp, settings);
      finish_instances(inst_offset);

      const size_t pixel_bytes = size_t(out_w) * out_h * 4;
      reserve_buf(output_rgba, pixel_bytes, true);
      if (io) {
        reserve_buf(output_depth, pixel_bytes, true);
        io->present(out_w, out_h, [this](const unsigned*& rgba_cpu, const float*& depth_cpu) {
          composite(output_rgba.addr, output_depth.addr);
          commit(true);
          rgba_cpu = static_cast<const unsigned*>(output_rgba.contents());
          depth_cpu = static_cast<const float*>(output_depth.contents());
        });
      } else {
        composite(output_rgba.addr, 0);
        commit(false);
      }
      rendered = true;
    }
  }

  std::vector<unsigned char> read_pixels(TinyPathTracerInterop* /*io*/) {
    std::vector<unsigned char> out;
    if (!rendered || failed || !output_rgba.contents()) return out;
    synchronize();
    const size_t total = size_t(out_w) * out_h * 4;
    out.resize(total);
    const unsigned char* bottom_up = static_cast<const unsigned char*>(output_rgba.contents());
    const size_t row = size_t(out_w) * 4;
    for (int y = 0; y < out_h; ++y) {
      std::memcpy(&out[size_t(y) * row], &bottom_up[size_t(out_h - 1 - y) * row], row);
    }
    return out;
  }
};

TinyPathTracer::TinyPathTracer(int cuda_device) : impl_(new Impl) { impl_->device = cuda_device; }

TinyPathTracer::~TinyPathTracer() = default;

bool TinyPathTracer::render_frame(const TinyPathTracerScene& scene, const int viewport[4],
                                   const std::vector<TinyViewportTile>* tiles) {
  Impl& m = *impl_;
  if (m.failed) return false;
  try {
    m.render(scene, viewport, *this, tiles, interop_.get());
    return true;
  } catch (const std::exception& e) {
    m.error = e.what();
    m.failed = true;
    return false;
  }
}

void TinyPathTracer::set_sky(const ::TINY::TinyVector3f& zenith, const ::TINY::TinyVector3f& horizon,
                             const ::TINY::TinyVector3f& ground) {
  impl_->custom_lights();
  copy3(impl_->lights.sky_zenith, zenith);
  copy3(impl_->lights.sky_horizon, horizon);
  copy3(impl_->lights.sky_ground, ground);
  impl_->lights.environment = {};
  impl_->reset();
}

int TinyPathTracer::register_environment(const float* rgb, int width, int height) {
  auto& m = *impl_;
  const size_t count = size_t(width) * height;
  if (!rgb || width < 1 || height < 1 || count + m.environment_pixels.size() / 3 > 0x7fffffff)
    throw std::invalid_argument("Invalid environment dimensions");
  m.environments.push_back({int(m.environment_pixels.size() / 3), width, height, 1});
  m.environment_pixels.insert(m.environment_pixels.end(), rgb, rgb + 3 * count);
  return int(m.environments.size()) - 1;
}

void TinyPathTracer::set_environment(int index) {
  const PtTexture& env = impl_->environments.at(index);
  impl_->custom_lights();
  impl_->lights.environment = env;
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
  if (m.default_lights) m.update_lights(m.lights_axis >= 0 ? m.lights_axis : 1);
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
int TinyPathTracer::gpu_count() const { return 1; }
int TinyPathTracer::still_frames() const {
  const uint64_t* h = static_cast<const uint64_t*>(impl_->still_buf.contents());
  return h ? int(std::min<uint64_t>(h[4], 1u << 30)) : 0;
}
int TinyPathTracer::averaged_frames() const {
  const uint64_t* h = static_cast<const uint64_t*>(impl_->still_buf.contents());
  if (!h || !converge) return 0;
  const long long n = (long long)h[4] - (long long)h[5];
  return n > 0 ? int(std::min<long long>(n + 1, 1 << 22)) : 0;
}
float TinyPathTracer::split() const { return 1.f; }
int TinyPathTracer::width() const { return impl_->out_w; }
int TinyPathTracer::height() const { return impl_->out_h; }
int TinyPathTracer::trace_width() const { return impl_->w; }
int TinyPathTracer::trace_height() const { return impl_->h; }
const std::string& TinyPathTracer::last_error() const { return impl_->error; }
void TinyPathTracer::synchronize() { impl_->synchronize(); }
std::vector<unsigned char> TinyPathTracer::read_pixels() { return impl_->read_pixels(interop_.get()); }
