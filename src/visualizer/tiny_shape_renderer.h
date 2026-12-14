#pragma once

#include "math/tiny/tiny_float_utils.h"

// Geometry and materials produced by the shared OBJ loader.
struct TinyShapeRenderer {
  virtual ~TinyShapeRenderer() = default;
  virtual int register_shape(const float* vertices, int num_vertices,
                             const int* indices, int num_indices, int primitive,
                             int texture, bool double_sided) = 0;
  virtual int register_texture_rgba(const unsigned char* texels, int width,
                                    int height, bool flip_y, bool alpha_holes) = 0;
  virtual void set_shape_material(int shape, int material, float param,
                                  const ::TINY::TinyVector3f& emission) = 0;
};

enum { TINY_TRIANGLES = 1, TINY_POINTS };
