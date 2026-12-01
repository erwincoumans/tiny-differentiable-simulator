#include "tiny_obj_shapes.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>

#include "stb_image/stb_image.h"
#include "tiny_gl_instancing_renderer.h"
#include "tiny_obj_loader.h"
#include "tiny_path_tracer.h"
#include "utils/file_utils.hpp"
#include "utils/tiny_mesh_utils.h"

namespace {

float linear_to_srgb(float c) {
  c = c < 0.f ? 0.f : (c > 1.f ? 1.f : c);
  return c <= 0.0031308f ? 12.92f * c : 1.055f * std::pow(c, 1.f / 2.4f) - 0.055f;
}

void path_tracer_material(const tinyobj::material_t& m, TinyObjShape& out) {
  if (m.emission[0] > 0.f || m.emission[1] > 0.f || m.emission[2] > 0.f) {
    out.material = TINY_MATERIAL_EMISSIVE;
    for (int a = 0; a < 3; ++a) out.emission[a] = m.emission[a];
  } else if (m.dissolve < 1.f || m.illum == 4 || m.illum == 6 || m.illum == 7 || m.illum == 9) {
    out.material = TINY_MATERIAL_GLASS;
    out.param = m.ior > 1.f ? m.ior : 1.5f;
  } else if (m.metallic > 0.5f || m.illum == 3) {
    out.material = TINY_MATERIAL_METAL;
    out.param = m.roughness < 0.f ? 0.f : (m.roughness > 1.f ? 1.f : m.roughness);
  } else {
    out.material = TINY_MATERIAL_LAMBERTIAN;
  }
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
        path_tracer_material(mat, out);
        if (!mat.diffuse_texname.empty()) {
          const std::string file = std::string(basepath) + mat.diffuse_texname;
          auto t = textures.find(file);
          if (t == textures.end()) {
            int width = 0, height = 0, channels = 0;
            unsigned char* image = stbi_load(file.c_str(), &width, &height, &channels, 3);
            int index = -1;
            if (image) {
              index = renderer.register_texture(image, width, height);
              stbi_image_free(image);
            } else {
              fprintf(stderr, "tiny_load_obj_shapes(%s): cannot read %s\n", obj_filename.c_str(), file.c_str());
            }
            t = textures.emplace(file, index).first;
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
