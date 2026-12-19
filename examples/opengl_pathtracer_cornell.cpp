// The Cornell box with a glass sphere and three vehicles, path traced with
// TinyPathTracer (src/visualizer/opengl/tiny_path_tracer.h): no Python.
//
// The box, its lamp and the vehicles are OBJ files with .mtl materials and a
// PNG texture (data/cornell), loaded with tinyobjloader and stb_image by
// tiny_load_obj_shapes(), which also sets the path tracer's materials from the
// .mtl files. The glass sphere is pytinyopengl3's unit sphere with a glass
// material.
//
//   opengl_pathtracer_cornell [--data DIR] [--width W] [--height H]
//                             [--scale S] [--cuda-device N]
//                             [--headless FRAMES --egl-device N] [--png FILE]
//                             [--animate]
//
// Mouse: pytinyopengl3's camera. Space: start or stop the animation. H: the
// settings panel (TinyPathTracerPanel, ImGui). P: save
// cornell.png. --headless renders FRAMES frames off screen (EGL) and saves
// --png, without the animation unless --animate.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "stb_image/stb_image_write.h"
#include "visualizer/opengl/tiny_gl_instancing_renderer.h"
#include "visualizer/opengl/tiny_obj_shapes.h"
#include "visualizer/opengl/tiny_opengl3_app.h"
#include "visualizer/opengl/tiny_path_tracer.h"
#include "visualizer/opengl/tiny_path_tracer_panel.h"

using ::TINY::TinyQuaternionf;
using ::TINY::TinyVector3f;

namespace {

const float kScale = 0.01f;  // Cornell units (555 a side) to meters

TinyQuaternionf yaw_quaternion(float yaw) { return TinyQuaternionf(0.f, std::sin(0.5f * yaw), 0.f, std::cos(0.5f * yaw)); }

struct Placed {
  std::vector<int> instances;
  TinyVector3f position;
  float yaw{0.f};
};

// An OBJ's shapes as instances: scaled by scale, turned by yaw_degrees about y,
// the model's centre (model units) at `at` (Cornell units).
Placed place_obj(TinyGLInstancingRenderer& renderer, const std::string& file, float scale, float yaw_degrees,
                 TinyVector3f centre, TinyVector3f at) {
  Placed placed;
  placed.yaw = yaw_degrees * float(M_PI) / 180.f;
  const float s = scale * kScale;
  const float cx = centre[0] * s, cy = centre[1] * s, cz = centre[2] * s;
  const float rx = cx * std::cos(placed.yaw) + cz * std::sin(placed.yaw);
  const float rz = -cx * std::sin(placed.yaw) + cz * std::cos(placed.yaw);
  placed.position = TinyVector3f(at[0] * kScale - rx, at[1] * kScale - cy, at[2] * kScale - rz);
  for (const TinyObjShape& shape : tiny_load_obj_shapes(renderer, file)) {
    placed.instances.push_back(renderer.register_graphics_instance(
        shape.shape, placed.position, yaw_quaternion(placed.yaw),
        TinyVector3f(shape.color[0], shape.color[1], shape.color[2]), TinyVector3f(s, s, s)));
  }
  if (placed.instances.empty()) fprintf(stderr, "cannot load %s\n", file.c_str());
  return placed;
}

void move(TinyGLInstancingRenderer& renderer, const Placed& placed, TinyVector3f position, float yaw) {
  const TinyQuaternionf q = yaw_quaternion(yaw);
  for (int instance : placed.instances) renderer.write_single_instance_transform_to_cpu(position, q, instance);
}

// OpenGL's perspective matrix (column-major)
void perspective(float fov_y_degrees, float aspect, float near_z, float far_z, float m[16]) {
  const float f = 1.f / std::tan(0.5f * fov_y_degrees * float(M_PI) / 180.f);
  for (int i = 0; i < 16; ++i) m[i] = 0.f;
  m[0] = f / aspect;
  m[5] = f;
  m[10] = (far_z + near_z) / (near_z - far_z);
  m[11] = -1.f;
  m[14] = 2.f * far_z * near_z / (near_z - far_z);
}

bool save_png(TinyPathTracer& tracer, const std::string& file) {
  const std::vector<unsigned char> pixels = tracer.read_pixels();
  if (pixels.empty()) return false;
  const bool ok = stbi_write_png(file.c_str(), tracer.width(), tracer.height(), 4, pixels.data(),
                                 tracer.width() * 4) != 0;
  printf("%s %s\n", ok ? "saved" : "cannot write", file.c_str());
  return ok;
}

bool g_animate = true;
bool g_save = false;
TinyKeyboardCallback g_previous_keyboard = nullptr;

void keyboard(int key, int state) {
  if (state == 1 && key == ' ') g_animate = !g_animate;
  if (state == 1 && (key == 'p' || key == 'P')) g_save = true;
  if (g_previous_keyboard) g_previous_keyboard(key, state);
}

}  // namespace

int main(int argc, char* argv[]) {
  std::string data = "data/cornell", png = "cornell.png";
  int width = 1024, height = 1024, headless = 0, egl_device = -1, cuda_device = 0;
  float scale = 1.f;
  for (int i = 1; i < argc; ++i)
    if (std::string(argv[i]) == "--headless") g_animate = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
    if (a == "--data") data = next();
    else if (a == "--width") width = std::atoi(next().c_str());
    else if (a == "--height") height = std::atoi(next().c_str());
    else if (a == "--scale") scale = float(std::atof(next().c_str()));
    else if (a == "--headless") headless = std::atoi(next().c_str());
    else if (a == "--egl-device") egl_device = std::atoi(next().c_str());
    else if (a == "--cuda-device") cuda_device = std::atoi(next().c_str());
    else if (a == "--png") png = next();
    else if (a == "--animate") g_animate = true;
    else {
      fprintf(stderr, "unknown argument %s\n", a.c_str());
      return 1;
    }
  }

  // windowType 2: EGL, off screen
  TinyOpenGL3App app("Cornell box | path tracer", width, height, true, headless ? 2 : 0, egl_device);
  TinyGLInstancingRenderer& renderer = *app.m_renderer;

  // the box and its lamp
  for (const TinyObjShape& shape : tiny_load_obj_shapes(renderer, data + "/cornell_box.obj")) {
    renderer.register_graphics_instance(shape.shape, TinyVector3f(0.f, 0.f, 0.f), TinyQuaternionf(0.f, 0.f, 0.f, 1.f),
                                        TinyVector3f(shape.color[0], shape.color[1], shape.color[2]),
                                        TinyVector3f(1.f, 1.f, 1.f));
  }
  // the glass sphere: radius 0.9 m
  const int sphere = app.register_graphics_unit_sphere_shape(SPHERE_LOD_HIGH);
  renderer.set_shape_material(sphere, TINY_MATERIAL_GLASS, 1.5f, TinyVector3f(0.f, 0.f, 0.f));
  renderer.register_graphics_instance(sphere, TinyVector3f(1.9f, 0.9f, 1.9f), TinyQuaternionf(0.f, 0.f, 0.f, 1.f),
                                      TinyVector3f(1.f, 1.f, 1.f), TinyVector3f(1.8f, 1.8f, 1.8f));
  // the vehicles
  const float car_scale = 220.f / 489.44f;
  place_obj(renderer, data + "/Lamborghini_Aventador.obj", car_scale, 215.f, TinyVector3f(-19.54f, 58.82f, -27.05f),
            TinyVector3f(430.f, 117.55f * car_scale / 2.f, 128.f));
  const Placed drone = place_obj(renderer, data + "/Drone.obj", 177.6f, 205.f, TinyVector3f(0.f, -0.06f, -0.13f),
                                 TinyVector3f(153.f, 278.f, 305.f));
  const Placed ship = place_obj(renderer, data + "/spaceship.obj", 170.f / 73.37f, 20.f,
                                TinyVector3f(0.f, 6.701f, -6.153f), TinyVector3f(440.f, 466.f, 300.f));
  renderer.write_transforms();

  // the lamp is the only light
  renderer.enable_path_tracer(true, cuda_device);
  TinyPathTracer& tracer = renderer.get_path_tracer();
  tracer.scale = scale;
  tracer.tonemap = TINY_TONEMAP_CLAMP;
  tracer.disable_sun();
  tracer.set_sky(TinyVector3f(0.f, 0.f, 0.f), TinyVector3f(0.f, 0.f, 0.f), TinyVector3f(0.f, 0.f, 0.f));
  tracer.set_lamp(TinyVector3f(3.43f, 5.54f, 3.32f), TinyVector3f(-1.30f, 0.f, 0.f), TinyVector3f(0.f, 0.f, -1.05f),
                  TinyVector3f(15.f, 15.f, 15.f));

  // the classic view: from z = -8 m toward the box's centre, 40 degrees
  TinyCamera* camera = renderer.get_active_camera();
  camera->set_camera_up_axis(1);
  camera->set_camera_target_position(2.78f, 2.78f, 2.78f);
  camera->set_camera_distance(10.78f);
  camera->set_camera_yaw(0.f);
  camera->set_camera_pitch(0.f);

  if (!headless) {
    g_previous_keyboard = app.m_window->get_keyboard_callback();
    app.m_window->set_keyboard_callback(keyboard);
  }
  // H: the path tracer's settings (made after the callbacks: it goes in front of them)
  std::unique_ptr<TinyPathTracerPanel> panel;
  if (!headless) {
    panel.reset(new TinyPathTracerPanel(app));
    panel->set_help(
        "## Keys\nSpace\tstart or stop the animation\nP\tsave cornell.png\nH\tthis panel\nEsc\tquit\n\n"
        "## Mouse (with Ctrl or Alt)\nleft-drag\tturn about the target\nmiddle-drag\tpan\nright-drag\tzoom\n"
        "wheel\tzoom (no key needed)\n\n"
        "The lamp is the only light. With the camera and the scene still, the frames are averaged after half a "
        "second: the image settles.");
  }

  float t = 0.f;
  int frame = 0;
  while (headless ? frame < headless : !app.m_window->requested_exit()) {
    if (g_animate) {
      t += 1.f / 60.f;
      move(renderer, drone,
           TinyVector3f(drone.position[0] + 0.35f * std::sin(1.4f * t), drone.position[1] + 0.18f * std::sin(2.8f * t),
                        drone.position[2] + 0.25f * std::cos(1.4f * t)),
           drone.yaw + 0.35f * std::sin(1.1f * t));
      move(renderer, ship,
           TinyVector3f(ship.position[0], ship.position[1] + 0.14f * std::sin(1.7f * t), ship.position[2]),
           ship.yaw + 0.25f * std::sin(0.9f * t));
      renderer.write_transforms();
    }
    renderer.update_camera(1);
    float projection[16];
    perspective(40.f, float(app.m_window->get_width()) / float(std::max(1, app.m_window->get_height())), 0.05f,
                100.f, projection);
    renderer.set_projection_matrix(projection);
    renderer.render_scene();
    if (!renderer.path_tracer_enabled()) {
      fprintf(stderr, "path tracing failed: %s\n", tracer.last_error().c_str());
      return 1;
    }
    if (g_save) {
      save_png(tracer, "cornell.png");
      g_save = false;
    }
    if (panel) panel->draw();
    app.swap_buffer();
    ++frame;
  }
  if (headless && !save_png(tracer, png)) return 1;
  return 0;
}
