#ifndef TINY_OBJ_SHAPES_H
#define TINY_OBJ_SHAPES_H

#include <string>
#include <vector>

class TinyGLInstancingRenderer;

// A renderer shape made from part of an OBJ file: the faces of one object (or
// group) that use one material.
struct TinyObjShape {
  int shape{-1};               // the renderer's shape index
  std::string name;            // the OBJ object or group
  std::string material_name;   // its usemtl, empty without one
  // the material's diffuse reflectance Kd (linear, as .mtl files have it),
  // sRGB-encoded: give it to the instances, whose colors are sRGB
  float color[3]{1.f, 1.f, 1.f};
  int texture{-1};             // the renderer's texture of the material's map_Kd, or -1
  int material{0};             // TinyPathTracerMaterial
  float param{0.f};            // metal: fuzz, glass: index of refraction
  float emission[3]{0.f, 0.f, 0.f};
  float bounds_min[3]{0.f, 0.f, 0.f};  // the shape's box, in the file's units
  float bounds_max[3]{0.f, 0.f, 0.f};
};

// Loads an OBJ file with tinyobjloader, its .mtl and the materials' map_Kd
// images (stb_image) into renderer shapes and textures (RGBA where an image
// has an alpha channel with holes, or a map_d mask, which the path tracer
// cuts out), and sets each shape's
// path tracer material (TinyGLInstancingRenderer::set_shape_material()) from
// its .mtl material:
//   Ke above 0                                -> emissive, radiance Ke
//   d (dissolve) below 1, or illum 6, 7       -> glass, index of refraction Ni;
//                                                Ni 1 (or none): a thin pane,
//                                                which light passes straight
//   Pm (metallic) above 0.5, or illum 3, 5    -> metal, fuzz Pr (roughness); with
//                                                illum 3, 5 and Ks above Kd, of
//                                                color Ks (a mirror)
//   otherwise                                 -> Lambertian
// The shapes have no instances yet. Returns an empty list if the file cannot
// be read.
std::vector<TinyObjShape> tiny_load_obj_shapes(TinyGLInstancingRenderer& renderer,
                                               const std::string& obj_filename,
                                               bool double_sided = true);

#endif  // TINY_OBJ_SHAPES_H
