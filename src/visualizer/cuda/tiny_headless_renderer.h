#pragma once

#include <array>
#include <vector>

#include "../tiny_camera.h"
#include "../tiny_shape_renderer.h"
#include "tiny_path_tracer.h"

// A CUDA-only scene. Registration copies caller-owned data. Instances have
// stable public ids even when different shapes are registered out of order.
class TinyHeadlessRenderer final : public TinyShapeRenderer {
 public:
  using Vec = ::TINY::TinyVector3f;
  using Quat = ::TINY::TinyQuaternionf;
  using Matrix = std::array<float, 16>;

  TinyHeadlessRenderer(int width, int height, int cuda_device = 0);
  int register_shape(const float* vertices, int num_vertices, const int* indices, int num_indices,
                     int primitive = TINY_TRIANGLES, int texture = -1, bool double_sided = false) override;
  int register_unit_sphere(int texture = -1);
  void update_shape(int shape, const float* vertices, int num_vertices);
  int register_texture(const unsigned char* pixels, int width, int height, bool flip_y = true);
  int register_texture_rgba(const unsigned char* pixels, int width, int height,
                            bool flip_y = true, bool alpha_holes = true) override;
  void set_shape_material(int shape, int material, float param, const Vec& emission) override;
  void set_shape_coat(int shape, float reflectance, float fuzz, float grazing = 1.f);
  void set_shape_surface(int shape, const TinyPathTracerSurface& surface);
  void set_shape_sphere(int shape, bool sphere) { scene_.shapes.at(shape).sphere = sphere; }

  int register_graphics_instance(int shape, const Vec& position, const Quat& orientation,
                                 const Vec& color, const Vec& scaling, float opacity = 1.f, bool rebuild = true);
  void write_single_instance_transform_to_cpu(const Vec& position, const Quat& orientation, int instance);
  void write_single_instance_color_to_cpu(const Vec& color, float opacity, int instance);
  void write_transforms();

  void set_camera(const TinyCamera& camera) { camera_.copy_data(camera); }
  void update_camera(int up_axis);
  Matrix view_matrix() const;
  Matrix projection_matrix() const;
  void set_view_matrix(const Matrix& m);
  void set_projection_matrix(const Matrix& m);

  TinyPathTracer& get_path_tracer() { return tracer_; }
  void render_scene();

 private:
  struct Instance {
    int shape;
    std::array<float, 4> pos, orn, color, scale;
  };
  int add_texture(const unsigned char* data, int w, int h, bool flip, int channels, bool holes);

  int viewport_[4];
  TinyCamera camera_;
  TinyPathTracerScene scene_;
  std::vector<float> vertices_, packed_;
  std::vector<std::vector<int>> indices_;
  std::vector<std::vector<unsigned char>> texels_;
  std::vector<Instance> instances_;
  bool dirty_{true};
  TinyPathTracer tracer_;
};
