#include "tiny_headless_renderer.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

TinyHeadlessRenderer::TinyHeadlessRenderer(int width, int height, int device)
    : viewport_{0, 0, width, height}, tracer_(device) {
  if (width <= 0 || height <= 0 || device < 0)
    throw std::invalid_argument("Expected a positive frame size and nonnegative CUDA device");
  update_camera(1);
}

int TinyHeadlessRenderer::register_shape(const float* vertices, int nv, const int* indices, int ni,
                                         int primitive, int texture, bool /*double_sided*/) {
  if (primitive != TINY_TRIANGLES || nv <= 0 || ni <= 0 || ni % 3 || !vertices || !indices)
    throw std::invalid_argument("Expected a triangle mesh with nine floats per vertex");
  if (texture < -1 || texture >= int(scene_.textures.size())) throw std::out_of_range("texture index");
  for (int i = 0; i < ni; ++i)
    if (indices[i] < 0 || indices[i] >= nv) throw std::out_of_range("triangle index");
  TinyPathTracerShapeDesc d;
  d.vertex_offset = int(vertices_.size() / 9);
  d.num_vertices = nv;
  d.num_indices = ni;
  d.primitive_type = primitive;
  d.texture = texture;
  vertices_.insert(vertices_.end(), vertices, vertices + size_t(nv) * 9);
  indices_.emplace_back(indices, indices + ni);
  d.indices = indices_.back().data();
  scene_.shapes.push_back(d);
  ++scene_.vertex_version;
  return int(scene_.shapes.size()) - 1;
}

int TinyHeadlessRenderer::register_unit_sphere(int texture) {
  if (texture < -1 || texture >= int(scene_.textures.size())) throw std::out_of_range("texture index");
  TinyPathTracerShapeDesc d;
  d.sphere = true;
  d.texture = texture;
  scene_.shapes.push_back(d);
  return int(scene_.shapes.size()) - 1;
}

void TinyHeadlessRenderer::update_shape(int shape, const float* vertices, int nv) {
  const auto& d = scene_.shapes.at(shape);
  if (!vertices || nv <= 0 || nv != d.num_vertices) throw std::invalid_argument("Vertex count changed");
  std::copy_n(vertices, size_t(nv) * 9, vertices_.data() + size_t(d.vertex_offset) * 9);
  ++scene_.vertex_version;
}

int TinyHeadlessRenderer::add_texture(const unsigned char* data, int w, int h, bool flip, int channels, bool holes) {
  if (!data || w <= 0 || h <= 0) throw std::invalid_argument("Invalid texture size");
  texels_.emplace_back(size_t(w) * h * 4);
  auto& rgba = texels_.back();
  for (int y = 0; y < h; ++y) {
    const auto* src = data + size_t(flip ? h - y - 1 : y) * w * channels;
    auto* dst = rgba.data() + size_t(y) * w * 4;
    if (channels == 4) {
      std::memcpy(dst, src, size_t(w) * 4);
    } else {
      for (int x = 0; x < w; ++x, dst += 4, src += 3) {
        std::copy_n(src, 3, dst);
        dst[3] = 255;
      }
    }
  }
  TinyPathTracerTextureDesc d;
  d.texture_id = unsigned(texels_.size());
  d.rgba = rgba.data();
  d.width = w;
  d.height = h;
  d.alpha = holes;
  scene_.textures.push_back(d);
  return int(scene_.textures.size()) - 1;
}

int TinyHeadlessRenderer::register_texture(const unsigned char* data, int w, int h, bool flip) {
  return add_texture(data, w, h, flip, 3, false);
}
int TinyHeadlessRenderer::register_texture_rgba(const unsigned char* data, int w, int h, bool flip, bool holes) {
  return add_texture(data, w, h, flip, 4, holes);
}

void TinyHeadlessRenderer::set_shape_material(int shape, int material, float param, const Vec& emission) {
  auto& d = scene_.shapes.at(shape);
  d.material = material;
  d.param = param;
  for (int i = 0; i < 3; ++i) d.emission[i] = emission[i];
}
void TinyHeadlessRenderer::set_shape_surface(int shape, const TinyPathTracerSurface& surface) {
  auto& d = scene_.shapes.at(shape);
  if (!surface.tangents.empty() && surface.tangents.size() != size_t(d.num_vertices) * 4)
    throw std::invalid_argument("Expected one tangent per vertex");
  d.surface = std::make_shared<TinyPathTracerSurface>(surface);
  ++d.surface_version;
}

void TinyHeadlessRenderer::set_shape_coat(int shape, float reflectance, float fuzz, float grazing) {
  auto& d = scene_.shapes.at(shape);
  d.coat = reflectance;
  d.coat_fuzz = fuzz;
  d.coat_grazing = grazing;
}

int TinyHeadlessRenderer::register_graphics_instance(int shape, const Vec& pos, const Quat& orn,
                                                     const Vec& color, const Vec& scale, float opacity,
                                                     bool /*rebuild*/) {
  const int id = int(instances_.size());
  auto& d = scene_.shapes.at(shape);
  Instance instance{shape, {}, {}, {}, {scale[0], scale[1], scale[2], 0.f}};
  std::memcpy(&instance.scale[3], &id, sizeof(id));
  instances_.push_back(instance);
  ++d.num_instances;
  write_single_instance_transform_to_cpu(pos, orn, id);
  write_single_instance_color_to_cpu(color, opacity, id);
  return id;
}

void TinyHeadlessRenderer::write_single_instance_transform_to_cpu(const Vec& pos, const Quat& orn, int id) {
  auto& instance = instances_.at(id);
  instance.pos = {pos[0], pos[1], pos[2], 1.f};
  instance.orn = {orn[0], orn[1], orn[2], orn[3]};
  dirty_ = true;
}
void TinyHeadlessRenderer::write_single_instance_color_to_cpu(const Vec& color, float opacity, int id) {
  instances_.at(id).color = {color[0], color[1], color[2], opacity};
  dirty_ = true;
}

void TinyHeadlessRenderer::write_transforms() {
  if (!dirty_) return;
  // The kernels expect adjacent slots for each shape and four arrays of float4.
  std::vector<int> next;
  int count = 0;
  for (auto& shape : scene_.shapes) {
    shape.instance_offset = count;
    next.push_back(count);
    count += shape.num_instances;
  }
  scene_.total_instances = count;
  packed_.resize(size_t(count) * 16);
  for (const auto& i : instances_) {
    const size_t slot = next[i.shape]++;
    size_t field = 0;
    for (const auto* value : {&i.pos, &i.orn, &i.color, &i.scale}) {
      std::copy_n(value->data(), 4, packed_.data() + (slot + field * count) * 4);
      ++field;
    }
  }
  ++scene_.instance_version;
  dirty_ = false;
}

void TinyHeadlessRenderer::update_camera(int up_axis) {
  scene_.up_axis = up_axis;
  camera_.set_camera_up_axis(up_axis);
  camera_.set_aspect_ratio(float(viewport_[2]) / float(viewport_[3]));
  camera_.update();
  camera_.get_camera_view_matrix(scene_.view);
  camera_.get_camera_projection_matrix(scene_.projection);
}

TinyHeadlessRenderer::Matrix TinyHeadlessRenderer::view_matrix() const {
  Matrix m;
  std::copy_n(scene_.view, 16, m.data());
  return m;
}
TinyHeadlessRenderer::Matrix TinyHeadlessRenderer::projection_matrix() const {
  Matrix m;
  std::copy_n(scene_.projection, 16, m.data());
  return m;
}
void TinyHeadlessRenderer::set_view_matrix(const Matrix& m) { std::copy_n(m.data(), 16, scene_.view); }
void TinyHeadlessRenderer::set_projection_matrix(const Matrix& m) { std::copy_n(m.data(), 16, scene_.projection); }

void TinyHeadlessRenderer::render_scene() {
  write_transforms();
  scene_.vertices = vertices_.data();
  scene_.vertex_bytes = vertices_.size() * sizeof(float);
  scene_.instances = packed_.data();
  if (!tracer_.render_frame(scene_, viewport_)) throw std::runtime_error(tracer_.last_error());
}
