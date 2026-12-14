// CUDA-only Python entry point. No viewer, rasterizer or window system.
#include "visualizer/cuda/tiny_headless_renderer.h"
#include "tiny_path_tracer_bindings.h"

namespace {
using Renderer = TinyHeadlessRenderer;
template <typename T>
using Array = py::array_t<T, py::array::c_style | py::array::forcecast>;

struct TinyHeadlessApp {
  Renderer renderer;
  TinyHeadlessApp(int width, int height, int device) : renderer(width, height, device) {}
};

void check_texture(const Array<unsigned char>& pixels, int w, int h, int channels) {
  if (w <= 0 || h <= 0 || size_t(pixels.size()) != size_t(w) * h * channels)
    throw std::invalid_argument("Texture size must match width, height and number of channels");
}
}  // namespace

PYBIND11_MODULE(pytinypathtracer, m) {
  m.doc() = "TinyPathTracer for headless CUDA rendering";
  bind_path_tracer(m, true);
  auto r = py::class_<Renderer>(m, "TinyHeadlessRenderer");
  bind_path_tracer_renderer(r);
  r.def(py::init<int, int, int>(), py::arg("width"), py::arg("height"), py::arg("cuda_device") = 0)
      .def("set_camera", &Renderer::set_camera)
      .def("update_camera", &Renderer::update_camera)
      .def_property("view_matrix", &Renderer::view_matrix, &Renderer::set_view_matrix)
      .def_property("projection_matrix", &Renderer::projection_matrix, &Renderer::set_projection_matrix)
      .def_property_readonly("path_tracer", &Renderer::get_path_tracer, py::return_value_policy::reference_internal)
      .def_property_readonly("path_tracing", [](Renderer& self) { return self.get_path_tracer().last_error().empty(); })
      .def("register_shape", [](Renderer& self, const Array<float>& vertices, const Array<int>& indices,
                                int texture, bool double_sided) {
        if (vertices.size() % 9) throw std::invalid_argument("Vertices must have nine floats per vertex");
        return self.register_shape(vertices.data(), int(vertices.size() / 9), indices.data(), int(indices.size()),
                                   TINY_TRIANGLES, texture, double_sided);
      }, py::arg("vertices"), py::arg("indices"), py::arg("textureIndex") = -1, py::arg("double_sided") = true)
      .def("update_shape", [](Renderer& self, int shape, const Array<float>& vertices) {
        if (vertices.size() % 9) throw std::invalid_argument("Vertices must have nine floats per vertex");
        self.update_shape(shape, vertices.data(), int(vertices.size() / 9));
      })
      .def("register_unit_sphere", &Renderer::register_unit_sphere, py::arg("texture") = -1)
      .def("register_texture", [](Renderer& self, const Array<unsigned char>& pixels, int w, int h, bool flip) {
        check_texture(pixels, w, h, 3);
        return self.register_texture(pixels.data(), w, h, flip);
      }, py::arg("texels"), py::arg("width"), py::arg("height"), py::arg("flipPixelsY") = true)
      .def("register_texture_rgba", [](Renderer& self, const Array<unsigned char>& pixels, int w, int h,
                                       bool flip, bool holes) {
        check_texture(pixels, w, h, 4);
        return self.register_texture_rgba(pixels.data(), w, h, flip, holes);
      }, py::arg("texels"), py::arg("width"), py::arg("height"), py::arg("flipPixelsY") = true,
         py::arg("alphaHoles") = true)
      .def("register_graphics_instance", &Renderer::register_graphics_instance,
           py::arg("shape"), py::arg("position"), py::arg("orientation"), py::arg("color"), py::arg("scaling"),
           py::arg("opacity") = 1.f, py::arg("rebuild") = true)
      .def("write_single_instance_color_to_cpu", &Renderer::write_single_instance_color_to_cpu)
      .def("write_transforms", &Renderer::write_transforms)
      .def("render_scene", &Renderer::render_scene);
  py::class_<TinyHeadlessApp>(m, "TinyHeadlessApp")
      .def(py::init<int, int, int>(), py::arg("width"), py::arg("height"), py::arg("cuda_device") = 0)
      .def_readonly("renderer", &TinyHeadlessApp::renderer)
      .def("set_up_axis", [](TinyHeadlessApp& app, int axis) { app.renderer.update_camera(axis); });
  m.def("load_obj", [](TinyHeadlessApp& app, const std::string& filename, bool double_sided,
                       const std::string& cache_dir) {
    return tiny_load_obj_shapes(app.renderer, filename, double_sided, cache_dir);
  }, py::arg("app"), py::arg("filename"), py::arg("double_sided") = true, py::arg("cache_dir") = "");
}
