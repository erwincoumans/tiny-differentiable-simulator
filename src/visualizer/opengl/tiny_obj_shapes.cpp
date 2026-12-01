#include "tiny_obj_shapes.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <atomic>
#include <chrono>
#include <map>
#include <set>
#include <thread>
#include <unordered_map>

#include <sys/stat.h>

#include "stb_image/stb_image.h"
#include "tiny_gl_instancing_renderer.h"
#include "tiny_obj_loader.h"
#include "tiny_path_tracer.h"
#include "utils/file_utils.hpp"
#include "utils/tiny_mesh_utils.h"

namespace {

// without the trailing \r of .mtl files with Windows line ends, or blanks
std::string trimmed(std::string s) {
  while (!s.empty() && (s.back() == '\r' || s.back() == ' ' || s.back() == '\t')) s.pop_back();
  return s;
}

float linear_to_srgb(float c) {
  c = c < 0.f ? 0.f : (c > 1.f ? 1.f : c);
  return c <= 0.0031308f ? 12.92f * c : 1.055f * std::pow(c, 1.f / 2.4f) - 0.055f;
}

void path_tracer_material(const tinyobj::material_t& m, TinyObjShape& out) {
  if (m.emission[0] > 0.f || m.emission[1] > 0.f || m.emission[2] > 0.f) {
    out.material = TINY_MATERIAL_EMISSIVE;
    for (int a = 0; a < 3; ++a) out.emission[a] = m.emission[a];
  } else if (m.dissolve < 1.f || m.illum == 6 || m.illum == 7) {
    // (not illum 4 or 9: exporters write illum 4 for opaque materials too)
    out.material = TINY_MATERIAL_GLASS;
    out.param = m.ior > 1.f ? m.ior : 1.f;  // Ni 1, or none: a thin pane
  } else if (m.metallic > 0.5f || m.illum == 3 || m.illum == 5) {
    out.material = TINY_MATERIAL_METAL;
    out.param = m.roughness < 0.f ? 0.f : (m.roughness > 1.f ? 1.f : m.roughness);
    // a classic mirror (illum 3, 5) has its color in Ks, its Kd near black
    const float ks = std::max(m.specular[0], std::max(m.specular[1], m.specular[2]));
    const float kd = std::max(m.diffuse[0], std::max(m.diffuse[1], m.diffuse[2]));
    if (m.metallic <= 0.5f && ks > kd) {
      for (int a = 0; a < 3; ++a) out.color[a] = linear_to_srgb(m.specular[a]);
    }
  } else {
    out.material = TINY_MATERIAL_LAMBERTIAN;
  }
}

// One vertex for each distinct (position, normal, uv): extract_shape() gives
// each triangle its own three, which takes three times the vertex buffer.
void weld(std::vector<GfxVertexFormat1>& vertices, std::vector<int>& indices) {
  static_assert(sizeof(GfxVertexFormat1) == 9 * sizeof(float), "x y z w, normal, uv");
  struct Key {
    float v[9];
    bool operator==(const Key& o) const { return memcmp(v, o.v, sizeof(v)) == 0; }
  };
  struct Hash {
    size_t operator()(const Key& k) const {
      unsigned long long h = 1469598103934665603ull;
      const unsigned char* b = reinterpret_cast<const unsigned char*>(k.v);
      for (size_t i = 0; i < sizeof(k.v); ++i) h = (h ^ b[i]) * 1099511628211ull;
      return size_t(h);
    }
  };
  std::unordered_map<Key, int, Hash> index_of;
  index_of.reserve(vertices.size());
  std::vector<GfxVertexFormat1> welded;
  welded.reserve(vertices.size() / 2);
  for (int& i : indices) {
    Key k;
    memcpy(k.v, &vertices[i], sizeof(k.v));
    auto it = index_of.emplace(k, int(welded.size()));
    if (it.second) welded.push_back(vertices[i]);
    i = it.first->second;
  }
  vertices.swap(welded);
}

// A map_Kd image as a renderer texture: RGBA when it has an alpha channel or
// a map_d mask (alpha below 0.5 is a hole to the path tracer), else RGB.
// a material's map_Kd image (and map_d mask), decoded: RGBA if the alpha has
// holes (below 128), else RGB
struct DecodedTexture {
  std::string file, mask;
  std::vector<unsigned char> pixels;
  int width{0}, height{0};
  bool holes{false}, ok{false};
};

void decode_texture(DecodedTexture& t, const std::string& obj_filename) {
  int width = 0, height = 0, channels = 0;
  unsigned char* rgba = stbi_load(t.file.c_str(), &width, &height, &channels, 4);
  if (!rgba) {
    fprintf(stderr, "tiny_load_obj_shapes(%s): cannot read %s\n", obj_filename.c_str(), t.file.c_str());
    return;
  }
  const size_t n = size_t(width) * height;
  if (!t.mask.empty()) {
    int mw = 0, mh = 0, mc = 0;
    unsigned char* m = stbi_load(t.mask.c_str(), &mw, &mh, &mc, 1);
    if (m && mw > 0 && mh > 0) {
      for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
          rgba[4 * (size_t(y) * width + x) + 3] = m[size_t(y * mh / height) * mw + size_t(x * mw / width)];
    } else {
      fprintf(stderr, "tiny_load_obj_shapes(%s): cannot use the mask %s\n", obj_filename.c_str(), t.mask.c_str());
    }
    if (m) stbi_image_free(m);
  }
  for (size_t i = 0; i < n && !t.holes; ++i) t.holes = rgba[4 * i + 3] < 128;
  if (t.holes) {
    t.pixels.assign(rgba, rgba + 4 * n);
  } else {
    t.pixels.resize(3 * n);
    for (size_t i = 0; i < n; ++i)
      for (int c = 0; c < 3; ++c) t.pixels[3 * i + c] = rgba[4 * i + c];
  }
  stbi_image_free(rgba);
  t.width = width;
  t.height = height;
  t.ok = true;
}

// the map_Kd and map_d files of a material, with basepath, "/" for "\\"
void texture_files(const tinyobj::material_t& mat, const char* basepath, std::string& file, std::string& mask) {
  std::string name = trimmed(mat.diffuse_texname);
  std::string mask_name = trimmed(mat.alpha_texname);
#ifndef _WIN32
  std::replace(name.begin(), name.end(), '\\', '/');  // .mtl files written on Windows
  std::replace(mask_name.begin(), mask_name.end(), '\\', '/');
#endif
  file = std::string(basepath) + name;
  mask = mask_name.empty() ? std::string() : std::string(basepath) + mask_name;
}

// The textures the shapes' materials use (map_Kd and map_d files), in the
// order the shapes first use them.
std::vector<DecodedTexture> wanted_textures(const std::vector<tinyobj::shape_t>& shapes,
                                            const std::vector<tinyobj::material_t>& materials,
                                            const char* basepath) {
  std::vector<DecodedTexture> wanted;
  std::set<std::string> seen;
  for (const tinyobj::shape_t& shape : shapes) {
    std::set<int> have;
    for (int m : shape.mesh.material_ids) {
      if (!have.insert(m).second || m < 0 || m >= int(materials.size())) continue;
      if (materials[m].diffuse_texname.empty()) continue;
      DecodedTexture t;
      texture_files(materials[m], basepath, t.file, t.mask);
      if (seen.insert(t.file + "|" + t.mask).second) wanted.push_back(std::move(t));
    }
  }
  return wanted;
}

// The textures as renderer textures, in order (-1 where an image cannot be
// read). Decoded on up to 16 threads, a few batches at a time (they are
// large: the Bistro's took 6 s one by one), registered in order.
std::vector<int> register_textures(TinyGLInstancingRenderer& renderer, std::vector<DecodedTexture>& wanted,
                                   const std::string& obj_filename) {
  std::vector<int> index(wanted.size(), -1);
  const size_t threads = std::max<size_t>(1, std::min<size_t>(16, std::thread::hardware_concurrency()));
  for (size_t begin = 0; begin < wanted.size(); begin += 2 * threads) {
    const size_t end = std::min(wanted.size(), begin + 2 * threads);
    std::atomic<size_t> next{begin};
    std::vector<std::thread> pool;
    for (size_t k = 0; k < std::min(threads, end - begin); ++k) {
      pool.emplace_back([&]() {
        for (size_t i; (i = next++) < end;) decode_texture(wanted[i], obj_filename);
      });
    }
    for (std::thread& t : pool) t.join();
    for (size_t i = begin; i < end; ++i) {
      DecodedTexture& t = wanted[i];
      if (t.ok) {
        index[i] = t.holes ? renderer.register_texture_rgba(t.pixels.data(), t.width, t.height)
                           : renderer.register_texture(t.pixels.data(), t.width, t.height);
      }
      std::vector<unsigned char>().swap(t.pixels);
    }
  }
  return index;
}

// -- the cache of parsed OBJ files ----------------------------------------------------------------------------
//
// cache_dir/<file name>-<hash of its path>.tinyobj: what the source files were
// (sizes and times of the OBJ and its mtllib files), the textures' files, and
// the shapes as registered: their materials and welded vertices and indices.
// The images are still read (decoded) from their files.

const char kCacheMagic[8] = {'T', 'I', 'N', 'Y', 'O', 'B', 'J', '1'};

std::string file_stamp(const std::string& file) {
  struct stat st;
  if (stat(file.c_str(), &st) != 0) return file + ":none";
  return file + ":" + std::to_string((long long)st.st_size) + ":" + std::to_string((long long)st.st_mtime);
}

// the OBJ file's size and time, and its mtllib files' (named in its first 64 kB)
std::string source_stamp(const std::string& obj_filename, const char* basepath) {
  std::string stamp = file_stamp(obj_filename);
  FILE* f = fopen(obj_filename.c_str(), "rb");
  if (!f) return stamp;
  std::string head(65536, '\0');
  head.resize(fread(&head[0], 1, head.size(), f));
  fclose(f);
  for (size_t at = head.find("mtllib"); at != std::string::npos; at = head.find("mtllib", at + 6)) {
    if (at > 0 && head[at - 1] != '\n') continue;
    size_t end = head.find('\n', at);
    if (end == std::string::npos) end = head.size();
    const std::string names = trimmed(head.substr(at + 6, end - at - 6));
    size_t k = 0;
    while (k < names.size()) {
      while (k < names.size() && (names[k] == ' ' || names[k] == '\t')) ++k;
      size_t e = k;
      while (e < names.size() && names[e] != ' ' && names[e] != '\t') ++e;
      if (e > k) stamp += ";" + file_stamp(std::string(basepath) + names.substr(k, e - k));
      k = e;
    }
  }
  return stamp;
}

std::string cache_file(const std::string& cache_dir, const std::string& obj_filename) {
  unsigned long long h = 1469598103934665603ull;
  for (unsigned char c : obj_filename) h = (h ^ c) * 1099511628211ull;
  const size_t slash = obj_filename.find_last_of("/\\");
  const std::string base = slash == std::string::npos ? obj_filename : obj_filename.substr(slash + 1);
  char hex[17];
  snprintf(hex, sizeof(hex), "%016llx", h);
  return cache_dir + "/" + base + "-" + hex + ".tinyobj";
}

struct CacheWriter {
  FILE* f{nullptr};
  std::string path, tmp;
  long count_at{0};
  unsigned count{0};
  bool ok{true};
  void bytes(const void* p, size_t n) {
    if (f && n && fwrite(p, 1, n, f) != n) ok = false;
  }
  void u32(unsigned v) { bytes(&v, 4); }
  void str(const std::string& s) {
    u32(unsigned(s.size()));
    bytes(s.data(), s.size());
  }
  void open(const std::string& file, const std::string& stamp, const std::vector<DecodedTexture>& textures) {
    path = file;
    tmp = file + ".tmp" + std::to_string((long long)std::chrono::steady_clock::now().time_since_epoch().count());
    f = fopen(tmp.c_str(), "wb");
    if (!f) return;
    bytes(kCacheMagic, sizeof(kCacheMagic));
    str(stamp);
    u32(unsigned(textures.size()));
    for (const DecodedTexture& t : textures) {
      str(t.file);
      str(t.mask);
    }
    count_at = ftell(f);
    u32(0);
  }
  void part(const TinyObjShape& out, int slot, const std::vector<GfxVertexFormat1>& vertices,
            const std::vector<int>& indices) {
    if (!f) return;
    str(out.name);
    str(out.material_name);
    bytes(out.color, 12);
    bytes(&out.material, 4);
    bytes(&out.param, 4);
    bytes(out.emission, 12);
    bytes(out.bounds_min, 12);
    bytes(out.bounds_max, 12);
    bytes(&slot, 4);
    u32(unsigned(vertices.size()));
    u32(unsigned(indices.size()));
    bytes(vertices.data(), vertices.size() * sizeof(GfxVertexFormat1));
    bytes(indices.data(), indices.size() * 4);
    ++count;
  }
  void finish() {
    if (!f) return;
    ok = ok && fseek(f, count_at, SEEK_SET) == 0;
    u32(count);
    ok = (fclose(f) == 0) && ok;
    f = nullptr;
    if (ok) {
      remove(path.c_str());  // (rename does not replace a file on Windows)
      ok = rename(tmp.c_str(), path.c_str()) == 0;
    }
    if (!ok) remove(tmp.c_str());
  }
};

struct CacheReader {
  const char* p;
  const char* end;
  bool ok{true};
  const char* take(size_t n) {
    if (!ok || size_t(end - p) < n) {
      ok = false;
      return nullptr;
    }
    const char* q = p;
    p += n;
    return q;
  }
  void bytes(void* out, size_t n) {
    const char* q = take(n);
    if (q) memcpy(out, q, n);
  }
  unsigned u32() {
    unsigned v = 0;
    bytes(&v, 4);
    return v;
  }
  std::string str() {
    const unsigned n = u32();
    const char* q = take(n);
    return q ? std::string(q, n) : std::string();
  }
};

// the shapes from the cache, if it is there and of these source files
bool load_cached(TinyGLInstancingRenderer& renderer, const std::string& cache, const std::string& stamp,
                 bool double_sided, const std::string& obj_filename, std::vector<TinyObjShape>& result) {
  FILE* f = fopen(cache.c_str(), "rb");
  if (!f) return false;
  std::vector<char> data;
  if (fseek(f, 0, SEEK_END) == 0) {
    const long size = ftell(f);
    if (size > 0 && fseek(f, 0, SEEK_SET) == 0) {
      data.resize(size_t(size));
      if (fread(data.data(), 1, data.size(), f) != data.size()) data.clear();
    }
  }
  fclose(f);
  if (data.empty()) return false;
  CacheReader r{data.data(), data.data() + data.size()};
  char magic[sizeof(kCacheMagic)] = {};
  r.bytes(magic, sizeof(magic));
  if (!r.ok || memcmp(magic, kCacheMagic, sizeof(magic)) != 0 || r.str() != stamp) return false;
  std::vector<DecodedTexture> textures(r.u32());
  if (!r.ok || textures.size() > data.size()) return false;
  for (DecodedTexture& t : textures) {
    t.file = r.str();
    t.mask = r.str();
  }
  struct Part {
    TinyObjShape out;
    int slot{-1};
    unsigned nv{0}, ni{0};
    const char* vertices{nullptr};
    const char* indices{nullptr};
  };
  std::vector<Part> parts(r.u32());
  if (!r.ok || parts.size() > data.size()) return false;
  for (Part& part : parts) {
    TinyObjShape& out = part.out;
    out.name = r.str();
    out.material_name = r.str();
    r.bytes(out.color, 12);
    r.bytes(&out.material, 4);
    r.bytes(&out.param, 4);
    r.bytes(out.emission, 12);
    r.bytes(out.bounds_min, 12);
    r.bytes(out.bounds_max, 12);
    r.bytes(&part.slot, 4);
    part.nv = r.u32();
    part.ni = r.u32();
    part.vertices = r.take(size_t(part.nv) * sizeof(GfxVertexFormat1));
    part.indices = r.take(size_t(part.ni) * 4);
    if (!r.ok || part.slot >= int(textures.size()) || part.nv == 0 || part.ni == 0) return false;
    for (unsigned k = 0; k < part.ni; ++k) {
      int i;
      memcpy(&i, part.indices + 4 * size_t(k), 4);
      if (i < 0 || unsigned(i) >= part.nv) return false;
    }
  }
  if (r.p != r.end) return false;
  const std::vector<int> index = register_textures(renderer, textures, obj_filename);
  std::vector<float> vertices;
  std::vector<int> indices;
  for (Part& part : parts) {
    TinyObjShape& out = part.out;
    out.texture = part.slot >= 0 ? index[part.slot] : -1;
    vertices.resize(size_t(part.nv) * 9);
    indices.resize(part.ni);
    memcpy(vertices.data(), part.vertices, vertices.size() * 4);
    memcpy(indices.data(), part.indices, indices.size() * 4);
    out.shape = renderer.register_shape(vertices.data(), int(part.nv), indices.data(), int(part.ni), B3_GL_TRIANGLES,
                                        out.texture, double_sided);
    if (out.shape < 0) continue;
    renderer.set_shape_material(out.shape, out.material, out.param,
                                ::TINY::TinyVector3f(out.emission[0], out.emission[1], out.emission[2]));
    result.push_back(out);
  }
  return true;
}

}  // namespace

std::vector<TinyObjShape> tiny_load_obj_shapes(TinyGLInstancingRenderer& renderer,
                                               const std::string& obj_filename, bool double_sided,
                                               const std::string& cache_dir) {
  std::vector<TinyObjShape> result;
  tinyobj::attrib_t attrib;
  std::vector<tinyobj::shape_t> shapes;
  std::vector<tinyobj::material_t> materials;
  std::string warn, err;
  char basepath[1024] = {0};
  ::tds::FileUtils::extract_path(obj_filename.c_str(), basepath, sizeof(basepath));
  std::string stamp, cache;
  if (!cache_dir.empty()) {
    stamp = source_stamp(obj_filename, basepath);
    cache = cache_file(cache_dir, obj_filename);
    if (load_cached(renderer, cache, stamp, double_sided, obj_filename, result)) return result;
    result.clear();
  }
  const bool ok = tinyobj::LoadObj(&attrib, &shapes, &materials, &warn, &err, obj_filename.c_str(), basepath,
                                   /*triangulate=*/true);
  if (!err.empty()) fprintf(stderr, "tiny_load_obj_shapes(%s): %s\n", obj_filename.c_str(), err.c_str());
  if (!ok) return result;

  std::vector<DecodedTexture> wanted = wanted_textures(shapes, materials, basepath);
  std::map<std::string, int> slot_of;  // file + "|" + mask -> its place in wanted
  for (size_t k = 0; k < wanted.size(); ++k) slot_of[wanted[k].file + "|" + wanted[k].mask] = int(k);
  const std::vector<int> texture_index = register_textures(renderer, wanted, obj_filename);
  CacheWriter writer;
  if (!cache.empty()) writer.open(cache, stamp, wanted);
  for (const tinyobj::shape_t& shape : shapes) {
    // the shape's faces by material, in the order the materials first appear
    std::vector<int> order;
    std::map<int, std::vector<tinyobj::index_t>> faces;
    const size_t num_faces = shape.mesh.indices.size() / 3;
    for (size_t f = 0; f < num_faces; ++f) {
      const int m = f < shape.mesh.material_ids.size() ? shape.mesh.material_ids[f] : -1;
      auto it = faces.find(m);
      if (it == faces.end()) {
        order.push_back(m);
        it = faces.emplace(m, std::vector<tinyobj::index_t>()).first;
      }
      for (int k = 0; k < 3; ++k) it->second.push_back(shape.mesh.indices[3 * f + k]);
    }
    for (int m : order) {
      tinyobj::shape_t part;
      part.name = shape.name;
      part.mesh.indices = faces[m];
      std::vector<int> indices;
      std::vector<GfxVertexFormat1> vertices;
      int unused = -1;
      TinyMeshUtils::extract_shape(attrib, part, materials, indices, vertices, unused);
      if (vertices.empty() || indices.empty()) continue;
      weld(vertices, indices);

      TinyObjShape out;
      int slot = -1;
      out.name = shape.name;
      for (int a = 0; a < 3; ++a) {
        out.bounds_min[a] = 1e30f;
        out.bounds_max[a] = -1e30f;
      }
      for (const GfxVertexFormat1& v : vertices) {
        const float p[3] = {v.x, v.y, v.z};
        for (int a = 0; a < 3; ++a) {
          out.bounds_min[a] = std::min(out.bounds_min[a], p[a]);
          out.bounds_max[a] = std::max(out.bounds_max[a], p[a]);
        }
      }
      if (m >= 0 && m < int(materials.size())) {
        const tinyobj::material_t& mat = materials[m];
        out.material_name = mat.name;
        for (int a = 0; a < 3; ++a) out.color[a] = linear_to_srgb(mat.diffuse[a]);
        // a texture with a black Kd: exporters mean the texture alone
        if (!mat.diffuse_texname.empty() && mat.diffuse[0] < 1e-3f && mat.diffuse[1] < 1e-3f &&
            mat.diffuse[2] < 1e-3f) {
          out.color[0] = out.color[1] = out.color[2] = 1.f;
        }
        path_tracer_material(mat, out);  // after the color, which a mirror replaces
        if (!mat.diffuse_texname.empty()) {
          std::string file, mask;
          texture_files(mat, basepath, file, mask);
          auto t = slot_of.find(file + "|" + mask);
          if (t != slot_of.end()) {
            slot = t->second;
            out.texture = texture_index[slot];
          }
        }
      }
      out.shape = renderer.register_shape(&vertices[0].x, int(vertices.size()), &indices[0], int(indices.size()),
                                          B3_GL_TRIANGLES, out.texture, double_sided);
      if (out.shape < 0) continue;
      renderer.set_shape_material(out.shape, out.material, out.param,
                                  ::TINY::TinyVector3f(out.emission[0], out.emission[1], out.emission[2]));
      result.push_back(out);
      writer.part(out, slot, vertices, indices);
    }
  }
  writer.finish();
  return result;
}
