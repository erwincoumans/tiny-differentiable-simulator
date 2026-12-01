#include "tiny_obj_shapes.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <unordered_map>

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
int load_texture(TinyGLInstancingRenderer& renderer, const std::string& file, const std::string& mask,
                 const std::string& obj_filename) {
  int width = 0, height = 0, channels = 0;
  unsigned char* rgba = stbi_load(file.c_str(), &width, &height, &channels, 4);
  if (!rgba) {
    fprintf(stderr, "tiny_load_obj_shapes(%s): cannot read %s\n", obj_filename.c_str(), file.c_str());
    return -1;
  }
  const size_t n = size_t(width) * height;
  if (!mask.empty()) {
    int mw = 0, mh = 0, mc = 0;
    unsigned char* m = stbi_load(mask.c_str(), &mw, &mh, &mc, 1);
    if (m && mw > 0 && mh > 0) {
      // the mask's texel at each texel (nearest), whatever its size
      for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
          rgba[4 * (size_t(y) * width + x) + 3] = m[size_t(y * mh / height) * mw + size_t(x * mw / width)];
    } else {
      fprintf(stderr, "tiny_load_obj_shapes(%s): cannot use the mask %s\n", obj_filename.c_str(), mask.c_str());
    }
    if (m) stbi_image_free(m);
  }
  bool holes = false;
  for (size_t i = 0; i < n && !holes; ++i) holes = rgba[4 * i + 3] < 128;
  int index;
  if (holes) {
    index = renderer.register_texture_rgba(rgba, width, height);
  } else {
    std::vector<unsigned char> rgb(3 * n);
    for (size_t i = 0; i < n; ++i)
      for (int c = 0; c < 3; ++c) rgb[3 * i + c] = rgba[4 * i + c];
    index = renderer.register_texture(rgb.data(), width, height);
  }
  stbi_image_free(rgba);
  return index;
}

}  // namespace

std::vector<TinyObjShape> tiny_load_obj_shapes(TinyGLInstancingRenderer& renderer,
                                               const std::string& obj_filename, bool double_sided) {
  std::vector<TinyObjShape> result;
  tinyobj::attrib_t attrib;
  std::vector<tinyobj::shape_t> shapes;
  std::vector<tinyobj::material_t> materials;
  std::string warn, err;
  char basepath[1024] = {0};
  ::tds::FileUtils::extract_path(obj_filename.c_str(), basepath, sizeof(basepath));
  const bool ok = tinyobj::LoadObj(&attrib, &shapes, &materials, &warn, &err, obj_filename.c_str(), basepath,
                                   /*triangulate=*/true);
  if (!err.empty()) fprintf(stderr, "tiny_load_obj_shapes(%s): %s\n", obj_filename.c_str(), err.c_str());
  if (!ok) return result;

  std::map<std::string, int> textures;  // map_Kd file -> renderer texture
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
          std::string name = trimmed(mat.diffuse_texname);
#ifndef _WIN32
          std::replace(name.begin(), name.end(), '\\', '/');  // .mtl files written on Windows
#endif
          const std::string file = std::string(basepath) + name;
          std::string mask_name = trimmed(mat.alpha_texname);
#ifndef _WIN32
          std::replace(mask_name.begin(), mask_name.end(), '\\', '/');
#endif
          const std::string mask = mask_name.empty() ? std::string() : std::string(basepath) + mask_name;
          auto t = textures.find(file + "|" + mask);
          if (t == textures.end()) {
            t = textures.emplace(file + "|" + mask, load_texture(renderer, file, mask, obj_filename)).first;
          }
          out.texture = t->second;
        }
      }
      out.shape = renderer.register_shape(&vertices[0].x, int(vertices.size()), &indices[0], int(indices.size()),
                                          B3_GL_TRIANGLES, out.texture, double_sided);
      if (out.shape < 0) continue;
      renderer.set_shape_material(out.shape, out.material, out.param,
                                  ::TINY::TinyVector3f(out.emission[0], out.emission[1], out.emission[2]));
      result.push_back(out);
    }
  }
  return result;
}
