//runner.py --play --file rl_games\configs\tds\ppo_tds_ant.yaml --checkpoint runs/Ant_tds/nn/Ant_tds.pth
// 
// Copyright 2020 Google LLC
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <string>
#include <stdio.h>

#include <pybind11/operators.h>
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <pybind11/functional.h>
#include <pybind11/eval.h>



#include "math/tiny/tiny_float_utils.h"
#include "math/tiny/tiny_vector3.h"
#include "math/tiny/tiny_pose.h"
#include "visualizer/opengl/tiny_opengl3_app.h"
#include "visualizer/opengl/tiny_gl_instance_renderer_internal_data.h"
#include "visualizer/opengl/tiny_camera.h"
#include "examples/opengl_urdf_visualizer.h"
#include "urdf/urdf_parser.hpp"
#include "tiny_obj_loader.h"
#include "utils/file_utils.hpp"
#include "visualizer/opengl/utils/tiny_mesh_utils.h"
#include "math/tiny/tiny_algebra.hpp"
#include "stb_image/stb_image.h"

//to expose OpenGL constants
#include "visualizer/opengl/tiny_opengl_include.h"
#include "visualizer/opengl/tiny_path_tracer.h"
#include "visualizer/opengl/tiny_path_tracer_panel.h"
#include "visualizer/opengl/tiny_obj_shapes.h"
#include "utils/kernel_cuda_driver.hpp"
#include "utils/kernel_nvrtc.hpp"

using namespace TINY;
typedef ::TINY::FloatUtils MyTinyConstants;
typedef TinyAlgebra<float, MyTinyConstants> MyAlgebra;


extern std::string DYNAMIC_CUDA_PATH;
extern std::string DYNAMIC_CUDART_PATH;

void set_cuda_path(const std::string& cuda_path)
{
	DYNAMIC_CUDA_PATH = cuda_path;
}
void set_cudart_path(const std::string& cudart_path)
{
	DYNAMIC_CUDART_PATH = cudart_path;
}
	

std::string file_open_dialog(TinyWindowInterface* window)
{
  std::string file_name="";
  char file_name_buffer[1024]={0};
  if (window)
  {
    if (window->file_open_dialog(file_name_buffer, 1024))
      {
        file_name = file_name_buffer;
      }
  }
  return file_name;
}

extern std::string triangleVertexShaderTextInit;
extern std::string triangleFragmentShaderInit;
extern std::string useShadowMapInstancingVertexShaderInit;
extern std::string useShadowMapInstancingFragmentShaderInit;
extern std::string createShadowMapInstancingVertexShaderInit;
extern std::string createShadowMapInstancingFragmentShaderInit;
extern std::string segmentationMaskInstancingVertexShaderInit;
extern std::string segmentationMaskInstancingFragmentShaderInit;
extern std::string instancingVertexShaderInit;
extern std::string instancingFragmentShaderInit;

std::string get_triangle_vertex_shader()
{
    return triangleVertexShaderTextInit;
}

void set_triangle_vertex_shader(const std::string& vertex_shader)
{
    triangleVertexShaderTextInit = vertex_shader;
}

std::string get_triangle_fragment_shader()
{
    return triangleFragmentShaderInit;
}

void set_triangle_fragment_shader(const std::string& fragment_shader)
{
    triangleFragmentShaderInit = fragment_shader;
}

std::string get_use_shadowmap_instancing_vertex_shader()
{
    return useShadowMapInstancingVertexShaderInit;
}

void set_use_shadowmap_instancing_vertex_shader(const std::string& vertex_shader)
{
    useShadowMapInstancingVertexShaderInit = vertex_shader;
}

std::string get_create_shadowmap_instancing_vertex_shader()
{
    return createShadowMapInstancingVertexShaderInit;
}

void set_create_shadowmap_instancing_vertex_shader(const std::string& vertex_shader)
{
    createShadowMapInstancingVertexShaderInit = vertex_shader;
}

std::string get_use_shadowmap_instancing_fragment_shader()
{
    return useShadowMapInstancingFragmentShaderInit;
}

void set_use_shadowmap_instancing_fragment_shader(const std::string& fragment_shader)
{
    useShadowMapInstancingFragmentShaderInit = fragment_shader;
}

std::string get_create_shadowmap_instancing_fragment_shader()
{
    return createShadowMapInstancingFragmentShaderInit;
}

void set_create_shadowmap_instancing_fragment_shader(const std::string& fragment_shader)
{
    createShadowMapInstancingFragmentShaderInit = fragment_shader;
}


std::string get_segmentation_mask_instancing_vertex_shader()
{
    return segmentationMaskInstancingVertexShaderInit;
}

void set_segmentation_mask_instancing_vertex_shader(const std::string& vertex_shader)
{
    segmentationMaskInstancingVertexShaderInit = vertex_shader;
}

std::string get_segmentation_mask_instancing_fragment_shader()
{
    return segmentationMaskInstancingFragmentShaderInit;
}

void set_segmentation_mask_instancing_fragment_shader(const std::string& fragment_shader)
{
    segmentationMaskInstancingFragmentShaderInit = fragment_shader;
}


std::string get_instancing_vertex_shader()
{
    return instancingVertexShaderInit;
}

void set_instancing_vertex_shader(const std::string& vertex_shader)
{
    instancingVertexShaderInit = vertex_shader;
}

std::string get_instancing_fragment_shader()
{
    return instancingFragmentShaderInit;
}

void set_instancing_fragment_shader(const std::string& fragment_shader)
{
    instancingFragmentShaderInit = fragment_shader;
}



std::string my_extract_path(const std::string& file_name) {
  char full_path[TINY_MAX_EXE_PATH_LEN];
  tds::FileUtils::extract_path(file_name.c_str(), full_path,
                               TINY_MAX_EXE_PATH_LEN);
  return full_path;
}

std::array<float, 16> compute_camera_view_matrix(const ::TINY::TinyVector3f& cam_pos,  const ::TINY::TinyVector3f& cam_target,  const ::TINY::TinyVector3f& cam_up)
{
    const auto& eye = cam_pos;
    const auto& center = cam_target;
    const auto& up = cam_up;
    auto f = (center - eye).normalized();
    auto u = up.normalized();
    auto s = (f.cross(u)).normalized();
    u = s.cross(f);

    std::array<float, 16> viewMatrix;

	viewMatrix[0 * 4 + 0] = s.x();
	viewMatrix[1 * 4 + 0] = s.y();
	viewMatrix[2 * 4 + 0] = s.z();

	viewMatrix[0 * 4 + 1] = u.x();
	viewMatrix[1 * 4 + 1] = u.y();
	viewMatrix[2 * 4 + 1] = u.z();

	viewMatrix[0 * 4 + 2] = -f.x();
	viewMatrix[1 * 4 + 2] = -f.y();
	viewMatrix[2 * 4 + 2] = -f.z();

	viewMatrix[0 * 4 + 3] = 0.f;
	viewMatrix[1 * 4 + 3] = 0.f;
	viewMatrix[2 * 4 + 3] = 0.f;

	viewMatrix[3 * 4 + 0] = -s.dot(eye);
	viewMatrix[3 * 4 + 1] = -u.dot(eye);
	viewMatrix[3 * 4 + 2] = f.dot(eye);
	viewMatrix[3 * 4 + 3] = 1.f;
    return viewMatrix;
}


std::array<float, 16> compute_camera_projection_matrix(float left, float right, float bottom, float top, float nearVal, float farVal)
{
    std::array<float, 16> projectionMatrix;

	projectionMatrix[0 * 4 + 0] = (float(2) * nearVal) / (right - left);
	projectionMatrix[0 * 4 + 1] = float(0);
	projectionMatrix[0 * 4 + 2] = float(0);
	projectionMatrix[0 * 4 + 3] = float(0);

	projectionMatrix[1 * 4 + 0] = float(0);
	projectionMatrix[1 * 4 + 1] = (float(2) * nearVal) / (top - bottom);
	projectionMatrix[1 * 4 + 2] = float(0);
	projectionMatrix[1 * 4 + 3] = float(0);

	projectionMatrix[2 * 4 + 0] = (right + left) / (right - left);
	projectionMatrix[2 * 4 + 1] = (top + bottom) / (top - bottom);
	projectionMatrix[2 * 4 + 2] = -(farVal + nearVal) / (farVal - nearVal);
	projectionMatrix[2 * 4 + 3] = float(-1);

	projectionMatrix[3 * 4 + 0] = float(0);
	projectionMatrix[3 * 4 + 1] = float(0);
	projectionMatrix[3 * 4 + 2] = -(float(2) * farVal * nearVal) / (farVal - nearVal);
	projectionMatrix[3 * 4 + 3] = float(0);
    return projectionMatrix;
}


std::vector<int> my_load_obj_shapes(TinyOpenGL3App& opengl_app, const std::string& obj_filename, const ::TINY::TinyVector3f& pos, const ::TINY::TinyQuaternionf& orn, const ::TINY::TinyVector3f& scaling)
{
    // a shape per object and material (tiny_obj_shapes.h); pos, orn and scaling are not used
    std::vector<int> shape_ids;
    for (const TinyObjShape& shape : tiny_load_obj_shapes(*opengl_app.m_renderer, obj_filename))
        shape_ids.push_back(shape.shape);
    opengl_app.m_renderer->write_transforms();
    return shape_ids;
}


struct ReadPixelBuffer
{

  pybind11::capsule buffer_handle;
  pybind11::array_t<unsigned char> rgba;
  pybind11::array_t<float> depth;

  std::vector<unsigned char> rgba_data;
  std::vector<float> depth_data;
  
  ReadPixelBuffer(TinyOpenGL3App& gl_app)
  :buffer_handle(pybind11::capsule ([](){}))
  {
    gl_app.get_screen_pixels(rgba_data,depth_data);

    unsigned char* rgba_ptr = rgba_data.size()? &rgba_data[0] : 0;
    rgba = pybind11::array_t<unsigned char>(rgba_data.size(), rgba_ptr,
                                            buffer_handle);

    float* depth_ptr = depth_data.size() ? &depth_data[0] : 0;
    depth =
        pybind11::array_t<float>(depth_data.size(), depth_ptr, buffer_handle);
  }

  virtual ~ReadPixelBuffer()
  {
  
  }


};

namespace py = pybind11;

// Prefer the Wayland library bundled by the optional Python glfw package.
// A system libglfw.so.3 or PYTINYOPENGL3_GLFW_LIBRARY also works for C++ callers.
static std::string wayland_glfw_library(int windowType, std::string selected) {
#if defined(__linux__)
  const char* backend = std::getenv("PYTINYOPENGL3_WINDOW_BACKEND");
  bool wayland = windowType == 3 || (windowType == 0 && backend && std::string(backend) == "wayland");
  if (wayland && selected.empty() && !std::getenv("PYTINYOPENGL3_GLFW_LIBRARY")) {
    py::object spec = py::module_::import("importlib.util").attr("find_spec")("glfw");
    if (!spec.is_none()) {
      py::object path = py::module_::import("pathlib").attr("Path")(spec.attr("origin"));
      py::object candidate = path.attr("parent").attr("joinpath")("wayland", "libglfw.so");
      if (candidate.attr("is_file")().cast<bool>()) selected = py::str(candidate);
    }
  }
#endif
  return selected;
}

PYBIND11_MODULE(pytinyopengl3, m) {
  // The path tracer compiles its kernels with NVRTC, loaded when first used (src/utils/kernel_nvrtc.hpp): from
  // TDS_NVRTC_LIBRARY, a CUDA toolkit, or else pip's nvidia-cuda-nvrtc package (pip install pytinydiffsim[cuda]),
  // which is found here (on Windows its folder goes on PATH too: NVRTC loads its builtins DLL from there). See
  // pytinyopengl3_nvrtc.py, which also offers to install it.
  try {
    py::exec(R"(
import os as _os, glob as _glob
if not _os.environ.get("TDS_NVRTC_LIBRARY"):
    try:
        import nvidia as _nvidia
        for _root in list(getattr(_nvidia, "__path__", [])):
            _found = sorted(f for f in _glob.glob(_os.path.join(_root, "*", "lib", "libnvrtc.so*")) +
                            _glob.glob(_os.path.join(_root, "*", "bin", "nvrtc64_*.dll")) if "builtins" not in f)
            if _found:
                _os.environ["TDS_NVRTC_LIBRARY"] = _found[-1]
                if _os.name == "nt":
                    _os.environ["PATH"] = _os.path.dirname(_found[-1]) + _os.pathsep + _os.environ.get("PATH", "")
                break
    except Exception:
        pass
)");
  } catch (...) {
  }

  // The path tracer's kernels compiled ahead of time for each GPU architecture (cubins), from the
  // pytinydiffsim-cubins package, which the wheels require: then it need not compile them with NVRTC.
  try {
    tiny_path_tracer_set_cubin_dir(
        py::module_::import("pytinydiffsim_cubins").attr("directory")().cast<std::string>());
  } catch (...) {
  }

  m.def("gl_finish", []() { glFinish(); },
        "waits until OpenGL has done the work given to it so far, in the current context (such as before timing "
        "frames)");

  m.def("nvrtc_error", []() -> std::string {
          try {
            tds::Nvrtc::get();
            return std::string();
          } catch (const std::exception& e) {
            return e.what();
          }
        },
        "an empty string if NVRTC (CUDA's run-time compiler, which the path tracer needs) loads, else why not");
  m.def("nvrtc_library", []() -> std::string {
          try {
            return tds::Nvrtc::get().library_path();
          } catch (const std::exception&) {
            return std::string();
          }
        },
        "the NVRTC library the path tracer uses, or an empty string if none loads");
  m.def("path_tracer_cubin", [](int cuda_device, int compute_capability) -> std::string {
          try {
            if (compute_capability <= 0) {
              compute_capability = tds::CudaDriver::get(cuda_device).compute_capability();
            }
            return tiny_path_tracer_shipped_cubin(compute_capability);
          } catch (const std::exception&) {
            return std::string();
          }
        },
        py::arg("cuda_device") = 0, py::arg("compute_capability") = 0,
        "the cubin of the path tracer's kernels, compiled ahead of time, that it loads on this CUDA device (or on a "
        "GPU of this compute capability, such as 120 for sm_120): its path in the pytinydiffsim-cubins package, "
        "which the wheels require (or its name, if built in). An empty string if there is none: the path tracer "
        "then compiles its kernels with NVRTC");

  m.doc() = R"pbdoc(
        tiny opengl3 graphics engine python binding
        -----------------------

        .. currentmodule:: pytinyopengl3

        .. autosummary::
           :toctree: _generate

    )pbdoc";


  py::class_<DrawGridData>(m, "DrawGridData")
     .def(py::init<>())
    .def_readwrite("upAxis", &DrawGridData::upAxis)
    .def_readwrite("drawAxis", &DrawGridData::drawAxis)
    .def_readwrite("upOffset", &DrawGridData::upOffset)
    .def_readwrite("gridSize", &DrawGridData::gridSize);

  py::class_< TinyCudaVbo>(m,"TinyCudaVbo")
      .def_readwrite("num_instances",&TinyCudaVbo::num_instances)
      .def_readwrite("positions",&TinyCudaVbo::positions_int)
      .def_readwrite("orientations",&TinyCudaVbo::orientations_int)
      .def_readwrite("colors",&TinyCudaVbo::colors_int)
      .def_readwrite("scalings",&TinyCudaVbo::scalings_int)
      .def_readwrite("vertices",&TinyCudaVbo::vertices_int)
      ;

  py::class_< GfxVertexFormat1>(m,"GfxVertexFormat")
      .def_readwrite("x",&GfxVertexFormat1::x)
      .def_readwrite("y",&GfxVertexFormat1::y)
      .def_readwrite("z",&GfxVertexFormat1::z)
      .def_readwrite("w",&GfxVertexFormat1::w)
      .def_readwrite("nx",&GfxVertexFormat1::nx)
      .def_readwrite("ny",&GfxVertexFormat1::ny)
      .def_readwrite("nz",&GfxVertexFormat1::nz)
      .def_readwrite("u",&GfxVertexFormat1::u)
      .def_readwrite("v",&GfxVertexFormat1::v)
      ;

  py::class_<TinyOpenGL3App>(m,"TinyOpenGL3App")
    .def(py::init([](const char* title, int width, int height, bool retina, int windowType,
                       int device, int capacity, int shapeCapacity, std::string library) {
      library = wayland_glfw_library(windowType, library);
      return std::unique_ptr<TinyOpenGL3App>(new TinyOpenGL3App(title, width, height, retina,
          windowType, device, capacity, shapeCapacity, library.c_str()));
    }),
      py::arg("title")="pytinyopengl3",
      py::arg("width")=1024,
      py::arg("height")=768,
      py::arg("allowRetina")=1,
      py::arg("windowType")=0,
      py::arg("renderDevice")=-1,
      py::arg("maxNumObjectCapacity")=256 * 1024,
      py::arg("maxShapeCapacityInBytes")= 256 * 1024 * 1024,
      py::arg("glfwLibrary")="")
      .def("set_vsync", &TinyOpenGL3App::set_vsync, py::arg("enabled"),
           "Request VSYNC on (True) or off (False). Returns whether the backend accepted the request. "
           "Call on the rendering thread with this app's context current; driver/compositor settings may override it.")
      .def("swap_buffer", &TinyOpenGL3App::swap_buffer)
      .def("dump_next_frame_to_png", &TinyOpenGL3App::dump_next_frame_to_png,
           py::arg("filename") = "image.png",
           py::arg("render_to_texture") = 1,
           py::arg("width") = -1,
           py::arg("height") = -1
          )
      .def("enable_render_to_texture",
           &TinyOpenGL3App::enable_render_to_texture)

      .def("cuda_register_texture_image",
           &TinyOpenGL3App::cuda_register_texture_image,
           py::arg("gl_texture_int"),
           py::arg("verbose")=true      
      )

      

      .def("set_up_axis", &TinyOpenGL3App::set_up_axis)
      .def("cuda_copy_texture_image", &TinyOpenGL3App::cuda_copy_texture_image,
            py::arg("cuda_resource_int"),
            py::arg("dest_memory_int"),
            py::arg("num_bytes"), 
            py::arg("gpu_device_destination") = true,
            py::arg("w_offset") = 0,
            py::arg("h_offset") = 0)

      .def("cuda_malloc", &TinyOpenGL3App::cuda_malloc,
                            py::arg("num_bytes"))

      .def("cuda_free", &TinyOpenGL3App::cuda_free,
           py::arg("cuda_ptr"))

      .def("cuda_map_vbo", &TinyOpenGL3App::cuda_map_vbo ,
          py::arg("verbose")=false)
      .def("cuda_unmap_vbo", &TinyOpenGL3App::cuda_unmap_vbo )

      .def("set_background_color", &TinyOpenGL3App::set_background_color)
      .def("dump_frames_to_video", &TinyOpenGL3App::dump_frames_to_video)
      .def("register_cube_shape", &TinyOpenGL3App::register_cube_shape)
      .def("register_graphics_unit_sphere_shape", &TinyOpenGL3App::register_graphics_unit_sphere_shape)
      .def("register_graphics_capsule_shape", &TinyOpenGL3App::register_graphics_capsule_shape)
      .def("draw_grid", (void (TinyOpenGL3App::*)())&TinyOpenGL3App::draw_grid)
      .def("draw_grid", (void (TinyOpenGL3App::*)(DrawGridData)) & TinyOpenGL3App::draw_grid)
      .def("draw_text_3d", (void (TinyOpenGL3App::*)(const char*, float [3], float[4], float[4], float, int)) &TinyOpenGL3App::draw_text_3d)
      .def("draw_text_3d", (void (TinyOpenGL3App::*)(const char*, float, float, float, float)) &TinyOpenGL3App::draw_text_3d)
      .def("draw_text",
           [](TinyOpenGL3App& app, const std::string& text, int x, int y, float size, std::array<float, 4> color) {
               app.draw_text(text.c_str(), x, y, size, color.data());
           },
           py::arg("text"), py::arg("x"), py::arg("y"), py::arg("size") = 0.3f,
           py::arg("color") = std::array<float, 4>{1.f, 1.f, 1.f, 1.f},
           "2D text over the frame: x, y in pixels from the top left, a font of 64 * size pixels")
      .def_readwrite("renderer",&TinyOpenGL3App::m_renderer)
      .def_readwrite("window",&TinyOpenGL3App::m_window)
      ;
      
  
  py::class_<ReadPixelBuffer>(m, "ReadPixelBuffer")
  .def(py::init<TinyOpenGL3App&>())
  .def_readonly("rgba", &ReadPixelBuffer::rgba,          R"pbdoc( rgba pixel data)pbdoc")
  .def_readonly("depth", &ReadPixelBuffer::depth,
                    R"pbdoc( depth pixel data)pbdoc")

  ;


  py::class_<TinyViewportTile>(m, "TinyViewportTile")
          .def(py::init<>())
          .def_readwrite("visual_instances",
                     &TinyViewportTile::visual_instances)
           .def_readwrite("projection_matrix",
                    &TinyViewportTile::projection_matrix)
           .def_readwrite("view_matrix",
                     &TinyViewportTile::view_matrix)
           .def_readwrite("viewport_dims",
                     &TinyViewportTile::viewport_dims)
           .def_readwrite("id", &TinyViewportTile::id,
                          "which tile this is from frame to frame (-1: its index in the list); the path tracer "
                          "keeps a tile's history while it moves or changes size on the window")
           .def_readwrite("frozen", &TinyViewportTile::frozen,
                          "the path tracer keeps showing the tile's last image instead of tracing it (the caller "
                          "decides when, e.g. nothing in it moved for a while); honored while the tile is where it "
                          "was last frame, with the same camera")
           .def_readwrite("lights", &TinyViewportTile::lights,
                          "the path tracer's light set (store_lights) this tile takes its lights, exposure and "
                          "tonemapping from (-1: the tracer's own), for tiles that each show a scene of their own")

           ;

  

  py::class_<UrdfInstancePair>(m, "UrdfInstancePair")
          .def(py::init<>())
          .def_readwrite("link_index", &UrdfInstancePair::m_link_index)
          .def_readwrite("visual_instance", &UrdfInstancePair::m_visual_instance)
          .def_readwrite("visual_index", &UrdfInstancePair::m_visual_index)
          .def_readwrite("viz_origin_xyz", &UrdfInstancePair::viz_origin_xyz)
          .def_readwrite("viz_origin_rpy", &UrdfInstancePair::viz_origin_rpy);
  
  

  py::class_<TinyCamera>(m, "TinyCamera")
    .def(py::init<>())
    .def("update", &TinyCamera::update)
    .def("set_camera_distance", &TinyCamera::set_camera_distance)
    .def("set_camera_pitch", &TinyCamera::set_camera_pitch)
    .def("set_camera_yaw", &TinyCamera::set_camera_yaw)
    .def("set_camera_up_vector",&TinyCamera::set_camera_up_vector)
    .def("set_camera_up_axis", &TinyCamera::set_camera_up_axis)
    .def("set_camera_target_position", &TinyCamera::set_camera_target_position)
    .def("get_camera_projection_matrix", &TinyCamera::get_camera_projection_matrix2)
    .def("get_camera_view_matrix", &TinyCamera::get_camera_view_matrix2)
      ;
      
  py::class_<TinyGLInstancingRenderer>(m, "TinyGLInstancingRenderer")
    .def("init", &TinyGLInstancingRenderer::init)
    .def("update_camera", &TinyGLInstancingRenderer::update_camera)
    .def("get_active_camera", &TinyGLInstancingRenderer::get_active_camera2)

    .def_property("view_matrix",
        [](const TinyGLInstancingRenderer& self) { 
            std::array<float, 16> viewMatrix;
            self.get_view_matrix(viewMatrix.data());
            return viewMatrix;
        },
        [](TinyGLInstancingRenderer& self, const std::array<float, 16>& viewMatrix) {
            self.set_view_matrix(viewMatrix.data());
        })
    .def_property("projection_matrix",
        [](const TinyGLInstancingRenderer& self) { 
            std::array<float, 16> projectionMatrix;
            self.get_projection_matrix(projectionMatrix.data());
            return projectionMatrix;
        },
        [](TinyGLInstancingRenderer& self, const std::array<float, 16>& projectionMatrix) {
            self.set_projection_matrix(projectionMatrix.data());
        })
    
    // the same from numpy arrays (float32 vertices [n, 9] or [n * 9], int32 indices), read in place: no Python
    // object per number (registered first; noconvert: lists go to the overload below)
    .def("register_shape",
         [](TinyGLInstancingRenderer& renderer, py::array_t<float, py::array::c_style> vertices,
            py::array_t<int, py::array::c_style> indices, int textureIndex, bool double_sided) {
           if (vertices.size() % 9) throw std::invalid_argument("register_shape: vertices are rows of 9 floats");
           return renderer.register_shape(vertices.data(), int(vertices.size() / 9), indices.data(),
                                          int(indices.size()), B3_GL_TRIANGLES, textureIndex, double_sided);
         },
         py::arg("vertices").noconvert(), py::arg("indices").noconvert(), py::arg("textureIndex") = -1,
         py::arg("double_sided") = true)
    .def("register_shape", &TinyGLInstancingRenderer::register_shape1,
      py::arg("vertices"), py::arg("indices"), py::arg("textureIndex")=-1, py::arg("double_sided")=true)


    //.def("update_shape", &TinyGLInstancingRenderer::update_shape)
    .def("get_shape_vertex_count", &TinyGLInstancingRenderer::get_shape_vertex_count)
    .def("get_shape_vertex_offsets", &TinyGLInstancingRenderer::get_shape_vertex_offsets)

      

    .def("enable_path_tracer", &TinyGLInstancingRenderer::enable_path_tracer,
         py::arg("enable") = true, py::arg("cuda_device") = 0,
         "render_scene() traces the scene with CUDA (on cuda_device, the OpenGL context's GPU) instead of "
         "rasterizing it; see TinyPathTracer")
    .def_property_readonly("path_tracing", &TinyGLInstancingRenderer::path_tracer_enabled)
    .def_property_readonly("path_tracer", &TinyGLInstancingRenderer::get_path_tracer,
                           py::return_value_policy::reference_internal)
    .def("set_shape_material",
         [](TinyGLInstancingRenderer& r, int shape, int material, float param, std::array<float, 3> emission) {
             r.set_shape_material(shape, material, param, ::TINY::TinyVector3f(emission[0], emission[1], emission[2]));
         },
         py::arg("shape"), py::arg("material"), py::arg("param") = 0.f,
         py::arg("emission") = std::array<float, 3>{0.f, 0.f, 0.f},
         "the path tracer's material of a shape: MATERIAL_LAMBERTIAN, _METAL (param: fuzz), _GLASS (param: index "
         "of refraction) or _EMISSIVE (emission: radiance)")
    .def("set_shape_coat", &TinyGLInstancingRenderer::set_shape_coat, py::arg("shape"), py::arg("reflectance"),
         py::arg("fuzz") = 0.f, py::arg("grazing") = 1.f,
         "a glossy coat on a MATERIAL_LAMBERTIAN shape, for the path tracer (varnish, lacquer, a dielectric's own "
         "reflection): its reflectance facing it (Schlick's F0, such as 0.04; 0: none), rising to `grazing` at "
         "grazing angles (1 for a smooth dielectric; less: subtler), and the fuzz of its reflections (as metal's)")
    .def("set_shape_sphere", &TinyGLInstancingRenderer::set_shape_sphere)
    // the same from a numpy array (uint8 RGB, [height, width, 3] or flat), read in place: no Python object per
    // texel (registered first; noconvert: lists go to the overload below)
    .def("register_texture",
         [](TinyGLInstancingRenderer& renderer, py::array_t<unsigned char, py::array::c_style> texels, int width,
            int height, bool flipPixelsY) {
           if (texels.size() < py::ssize_t(width) * height * 3)
             throw std::invalid_argument("register_texture: texels needs width * height * 3 bytes");
           return renderer.register_texture(texels.data(), width, height, flipPixelsY);
         },
         py::arg("texels").noconvert(), py::arg("width"), py::arg("height"), py::arg("flipPixelsY") = true)
    .def("register_texture", &TinyGLInstancingRenderer::register_texture1)
    .def("register_texture_storage", &TinyGLInstancingRenderer::register_texture_storage,
         "A texture of width x height RGBA8 texels left undefined, for CUDA to write through CUDA-OpenGL interop "
         "(the OpenGL texture: get_texture_gl_handle); call texture_updated after each write.",
         py::arg("width"), py::arg("height"))
    .def("get_texture_gl_handle", &TinyGLInstancingRenderer::get_texture_gl_handle, py::arg("textureIndex"))
    .def("texture_updated", &TinyGLInstancingRenderer::texture_updated,
         "After a texture's texels were written by CUDA: a new version (TinyPathTracer reads it again) and its mipmaps.",
         py::arg("textureIndex"))
    //.def("update_texture", &TinyGLInstancingRenderer::update_texture)
    .def("remove_texture", &TinyGLInstancingRenderer::remove_texture)

    .def("register_graphics_instance", &TinyGLInstancingRenderer::register_graphics_instance)
    .def("register_graphics_instances", &TinyGLInstancingRenderer::register_graphics_instances)
    // the same from arrays (as numpy's, read in place: no Python object per instance):
    // positions[n, 3], orientations[n, 4] (x, y, z, w), colors[n, 3], scalings[n, 3]; an
    // orientation, colour or scaling of a single row is every instance's
    .def("register_graphics_instances",
         [](TinyGLInstancingRenderer& renderer, int shapeIndex,
            py::array_t<float, py::array::c_style | py::array::forcecast> positions,
            py::array_t<float, py::array::c_style | py::array::forcecast> orientations,
            py::array_t<float, py::array::c_style | py::array::forcecast> colors,
            py::array_t<float, py::array::c_style | py::array::forcecast> scalings,
            float opacity, bool rebuild) {
           const py::ssize_t n = positions.size() / 3;
           const auto rows = [n](const py::array& a, py::ssize_t width) {
             if (a.size() == width) return false;   // one row, for all
             if (a.size() != width * n)
               throw std::runtime_error(
                   "register_graphics_instances: expected positions[n, 3], and "
                   "orientations[n, 4], colors[n, 3], scalings[n, 3] (or a single row)");
             return true;
           };
           if (positions.size() != 3 * n)
             throw std::runtime_error("register_graphics_instances: expected positions[n, 3]");
           const bool qn = rows(orientations, 4), cn = rows(colors, 3), sn = rows(scalings, 3);
           const float *P = positions.data(), *Q = orientations.data(), *C = colors.data(), *S = scalings.data();
           std::vector<::TINY::TinyVector3f> pv, cv, sv;
           std::vector<::TINY::TinyQuaternionf> qv;
           pv.reserve(n); qv.reserve(n); cv.reserve(n); sv.reserve(n);
           for (py::ssize_t i = 0; i < n; ++i) {
             const float *q = Q + (qn ? 4 * i : 0), *c = C + (cn ? 3 * i : 0), *s = S + (sn ? 3 * i : 0);
             pv.emplace_back(P[3 * i], P[3 * i + 1], P[3 * i + 2]);
             qv.emplace_back(q[0], q[1], q[2], q[3]);
             cv.emplace_back(c[0], c[1], c[2]);
             sv.emplace_back(s[0], s[1], s[2]);
           }
           return renderer.register_graphics_instances(shapeIndex, pv, qv, cv, sv, opacity, rebuild);
         },
         py::arg("shape_index"), py::arg("positions"), py::arg("orientations"), py::arg("colors"),
         py::arg("scalings"), py::arg("opacity") = 1.f, py::arg("rebuild") = true)

    .def("write_single_instance_transform_to_cpu", &TinyGLInstancingRenderer::write_single_instance_transform_to_cpu)
    // writes the transforms of many instances at once: instances[n],
    // positions[n, 3], orientations[n, 4] (quaternion x, y, z, w)
    .def("write_instance_transforms_to_cpu",
         [](TinyGLInstancingRenderer& renderer,
            py::array_t<int, py::array::c_style | py::array::forcecast> instances,
            py::array_t<float, py::array::c_style | py::array::forcecast> positions,
            py::array_t<float, py::array::c_style | py::array::forcecast> orientations) {
           const py::ssize_t n = instances.size();
           if (positions.size() != 3 * n || orientations.size() != 4 * n) {
             throw std::runtime_error(
                 "write_instance_transforms_to_cpu: expected positions[n, 3] "
                 "and orientations[n, 4] for n instances");
           }
           const int* ids = instances.data();
           const float* pos = positions.data();
           const float* orn = orientations.data();
           for (py::ssize_t i = 0; i < n; ++i) {
             renderer.write_single_instance_transform_to_cpu(
                 ::TINY::TinyVector3f(pos[3 * i], pos[3 * i + 1], pos[3 * i + 2]),
                 ::TINY::TinyQuaternionf(orn[4 * i], orn[4 * i + 1],
                                         orn[4 * i + 2], orn[4 * i + 3]),
                 ids[i]);
           }
         },
         py::arg("instances"), py::arg("positions"), py::arg("orientations"))
    // the vertex buffer and the internal indices of instances, to write the
    // instance transforms on the GPU, such as with CUDA-OpenGL interop. The
    // positions and orientations (x, y, z, w) of instance k are 4 floats at
    // positions_offset + 16 k and orientations_offset + 16 k bytes. They
    // change when instances are added or removed.
    .def("get_internal_instance_indices",
         [](const TinyGLInstancingRenderer& renderer,
            py::array_t<int, py::array::c_style | py::array::forcecast> instances) {
           const int* in = instances.data();
           std::vector<int> out(instances.size());
           for (size_t i = 0; i < out.size(); ++i) {
             out[i] = renderer.get_internal_instance_index(in[i]);
           }
           return py::array_t<int>(out.size(), out.data());
         },
         py::arg("instances"))
    .def_property("shadows",
        [](const TinyGLInstancingRenderer&) {
          return TinyGLInstancingRenderer::get_shadows();
        },
        [](TinyGLInstancingRenderer&, bool enable) {
          TinyGLInstancingRenderer::set_shadows(enable);
        },
        "the shadow map pass, which draws the scene once more")
    .def("set_shadow_map_resolution", &TinyGLInstancingRenderer::set_shadow_map_resolution,
         py::arg("resolution"), "texels per side of the (square) shadow map (default 8192)")
    .def("set_shadow_map_world_size", &TinyGLInstancingRenderer::set_shadow_map_world_size,
         py::arg("half_extent"),
         "half the side of the square the shadow map covers around the camera target, in world units "
         "(default 25): a scene's size gives sharper shadows")
    .def("get_instance_buffer",
         [](TinyGLInstancingRenderer& renderer) {
           auto* data = renderer.get_internal_data();
           const size_t array_bytes =
               size_t(data->m_totalNumInstances) * 4 * sizeof(float);
           py::dict d;
           d["vbo"] = static_cast<unsigned>(data->m_vbo);
           d["num_instances"] = data->m_totalNumInstances;
           d["positions_offset"] = size_t(data->m_maxShapeCapacityInBytes);
           d["orientations_offset"] =
               size_t(data->m_maxShapeCapacityInBytes) + array_bytes;
           return d;
         })
    .def("write_single_instance_color_to_cpu", &TinyGLInstancingRenderer::write_single_instance_color_to_cpu2)
    .def("write_single_instance_flags_to_cpu", &TinyGLInstancingRenderer::write_single_instance_flags_to_cpu)
      
    .def("render_scene", &TinyGLInstancingRenderer::render_scene)
    .def("render_scene2", &TinyGLInstancingRenderer::render_scene2)
 
    .def("render_scene_tiled", &TinyGLInstancingRenderer::render_scene_internal)
      
    .def("write_transforms", &TinyGLInstancingRenderer::write_transforms)
    .def("remove_all_instances", &TinyGLInstancingRenderer::remove_all_instances)
    .def("remove_graphics_instance", &TinyGLInstancingRenderer::remove_graphics_instance)
      
    //.def("get_active_camera", (TinyCamera* (TinyGLInstancingRenderer::*)()) &TinyGLInstancingRenderer::get_active_camera)
    .def("set_camera", &TinyGLInstancingRenderer::set_camera)
      
    .def("draw_line", &TinyGLInstancingRenderer::draw_line)
    .def("draw_lines", &TinyGLInstancingRenderer::draw_lines)
    .def("get_screen_width", &TinyGLInstancingRenderer::get_screen_width)
    .def("get_screen_height", &TinyGLInstancingRenderer::get_screen_height)
    .def("get_total_num_instances", &TinyGLInstancingRenderer::get_total_num_instances)
    .def("set_plane_reflection_shape_index", &TinyGLInstancingRenderer::set_plane_reflection_shape_index)
    ;
    
   py::class_<TinyWindowInterface>(m, "TinyWindowInterface")
  .def("set_vsync", &TinyWindowInterface::set_vsync, py::arg("enabled"),
       "Request swap interval 1 or 0. Returns False if unsupported or the context is not current.")
  .def("set_fullscreen", &TinyWindowInterface::set_fullscreen, py::arg("enabled"),
       "Ask for the window to fill its monitor (True) or to be a normal window again (False). "
       "Returns False if unsupported. The window manager resizes the window afterwards.")
  .def("is_fullscreen", &TinyWindowInterface::is_fullscreen,
       "Whether the window manager shows the window full screen.")
  .def("requested_exit", &TinyWindowInterface::requested_exit)
  .def("pump_messages", &TinyWindowInterface::pump_messages,
       "handle the window's pending events (input callbacks, resizing) without drawing: for a loop that waits "
       "(sleeping between calls) while there is nothing to draw")
  .def("set_request_exit", &TinyWindowInterface::set_request_exit2)

  .def("set_window_title", &TinyWindowInterface::set_window_title)
  .def("set_keyboard_callback", &TinyWindowInterface::set_keyboard_callback2)
  .def("set_mouse_move_callback", &TinyWindowInterface::set_mouse_move_callback2)
  .def("set_mouse_button_callback", &TinyWindowInterface::set_mouse_button_callback2)
  .def("set_wheel_callback", &TinyWindowInterface::set_wheel_callback2)
  .def("set_resize_callback", &TinyWindowInterface::set_resize_callback2)
  // Snapshot Python bridges as well as native callbacks so integrations can
  // chain and restore camera controls without recursively calling themselves.
  .def("get_keyboard_callback", [](TinyWindowInterface& w) {
    auto f = w.get_keyboard_callback();
    return f == TinyWindowInterface::bridge_keyboard_callback ? w.s_keyboard_callback : std::function<void(int,int)>(f);
  })
  .def("get_mouse_move_callback", [](TinyWindowInterface& w) {
    auto f = w.get_mouse_move_callback();
    return f == TinyWindowInterface::bridge_mouse_move_callback ? w.s_mouse_move_callback : std::function<void(float,float)>(f);
  })
  .def("get_mouse_button_callback", [](TinyWindowInterface& w) {
    auto f = w.get_mouse_button_callback();
    return f == TinyWindowInterface::bridge_mouse_button_callback ? w.s_mouse_button_callback : std::function<void(int,int,float,float)>(f);
  })
  .def("get_wheel_callback", [](TinyWindowInterface& w) {
    auto f = w.get_wheel_callback();
    return f == TinyWindowInterface::bridge_wheel_callback ? w.s_wheel_callback : std::function<void(float,float)>(f);
  })
  .def("get_width", &TinyWindowInterface::get_width)
  .def("get_height", &TinyWindowInterface::get_height)
  .def("get_retina_scale", &TinyWindowInterface::get_retina_scale)
  .def("is_modifier_key_pressed", &TinyWindowInterface::is_modifier_key_pressed)
  ;

  // Window key codes are independent of the OS and used by pyimgui's IO map.
#define TINY_BIND_KEY(name) m.attr(#name) = int(name)
  TINY_BIND_KEY(TINY_KEY_ESCAPE);
  TINY_BIND_KEY(TINY_KEY_SPACE);
  TINY_BIND_KEY(TINY_KEY_LEFT_ARROW);
  TINY_BIND_KEY(TINY_KEY_RIGHT_ARROW);
  TINY_BIND_KEY(TINY_KEY_UP_ARROW);
  TINY_BIND_KEY(TINY_KEY_DOWN_ARROW);
  TINY_BIND_KEY(TINY_KEY_PAGE_UP);
  TINY_BIND_KEY(TINY_KEY_PAGE_DOWN);
  TINY_BIND_KEY(TINY_KEY_HOME);
  TINY_BIND_KEY(TINY_KEY_END);
  TINY_BIND_KEY(TINY_KEY_INSERT);
  TINY_BIND_KEY(TINY_KEY_DELETE);
  TINY_BIND_KEY(TINY_KEY_BACKSPACE);
  TINY_BIND_KEY(TINY_KEY_SHIFT);
  TINY_BIND_KEY(TINY_KEY_CONTROL);
  TINY_BIND_KEY(TINY_KEY_ALT);
  TINY_BIND_KEY(TINY_KEY_RETURN);
  TINY_BIND_KEY(TINY_KEY_TAB);
  TINY_BIND_KEY(TINY_KEY_F1);
  TINY_BIND_KEY(TINY_KEY_F2);
  TINY_BIND_KEY(TINY_KEY_F3);
  TINY_BIND_KEY(TINY_KEY_F4);
  TINY_BIND_KEY(TINY_KEY_F5);
  TINY_BIND_KEY(TINY_KEY_F6);
  TINY_BIND_KEY(TINY_KEY_F7);
  TINY_BIND_KEY(TINY_KEY_F8);
  TINY_BIND_KEY(TINY_KEY_F9);
  TINY_BIND_KEY(TINY_KEY_F10);
  TINY_BIND_KEY(TINY_KEY_F11);
  TINY_BIND_KEY(TINY_KEY_F12);
  TINY_BIND_KEY(TINY_KEY_F13);
  TINY_BIND_KEY(TINY_KEY_F14);
  TINY_BIND_KEY(TINY_KEY_F15);
#undef TINY_BIND_KEY
  
  m.def("file_open_dialog", &file_open_dialog);
  m.def("set_cuda_path", &set_cuda_path);
  m.def("set_cudart_path", &set_cudart_path);
  
  m.def("load_obj_shapes", &my_load_obj_shapes);

  py::class_<TinyObjShape>(m, "TinyObjShape")
      .def_readonly("shape", &TinyObjShape::shape)
      .def_readonly("name", &TinyObjShape::name)
      .def_readonly("material_name", &TinyObjShape::material_name)
      .def_property_readonly("color", [](const TinyObjShape& s) { return std::array<float, 3>{s.color[0], s.color[1], s.color[2]}; })
      .def_readonly("texture", &TinyObjShape::texture)
      .def_readonly("material", &TinyObjShape::material)
      .def_readonly("param", &TinyObjShape::param)
      .def_property_readonly("emission", [](const TinyObjShape& s) { return std::array<float, 3>{s.emission[0], s.emission[1], s.emission[2]}; })
      .def_property_readonly("bounds_min", [](const TinyObjShape& s) { return std::array<float, 3>{s.bounds_min[0], s.bounds_min[1], s.bounds_min[2]}; })
      .def_property_readonly("bounds_max", [](const TinyObjShape& s) { return std::array<float, 3>{s.bounds_max[0], s.bounds_max[1], s.bounds_max[2]}; })
      .def("__repr__", [](const TinyObjShape& s) {
          return "TinyObjShape(shape=" + std::to_string(s.shape) + ", name='" + s.name + "', material='" +
                 s.material_name + "', material=" + std::to_string(s.material) + ")";
      });
  m.def("load_obj",
        [](TinyOpenGL3App& app, const std::string& filename, bool double_sided, const std::string& cache_dir) {
            auto shapes = tiny_load_obj_shapes(*app.m_renderer, filename, double_sided, cache_dir);
            app.m_renderer->write_transforms();
            return shapes;
        },
        py::arg("app"), py::arg("filename"), py::arg("double_sided") = true, py::arg("cache_dir") = "",
        "An OBJ file (with its .mtl and map_Kd images) as renderer shapes, one per object and material, with "
        "their path tracer materials set from the .mtl: a list of TinyObjShape (shape, color, ...). The shapes "
        "have no instances yet. cache_dir (an existing directory): the parsed shapes are kept there after the "
        "first load and read from there while the OBJ and .mtl files stay the same (much faster for big files).");

  m.attr("MATERIAL_LAMBERTIAN") = int(TINY_MATERIAL_LAMBERTIAN);
  m.attr("MATERIAL_METAL") = int(TINY_MATERIAL_METAL);
  m.attr("MATERIAL_GLASS") = int(TINY_MATERIAL_GLASS);
  m.attr("MATERIAL_EMISSIVE") = int(TINY_MATERIAL_EMISSIVE);
  m.attr("TONEMAP_CLAMP") = int(TINY_TONEMAP_CLAMP);
  m.attr("TONEMAP_ACES") = int(TINY_TONEMAP_ACES);
  m.attr("TONEMAP_REINHARD") = int(TINY_TONEMAP_REINHARD);
  {
    const char* views[TINY_PT_VIEW_COUNT] = {"IMAGE", "ALBEDO", "NORMAL", "DEPTH", "DIFFUSE", "SPECULAR",
                                             "NOISY", "HISTORY", "VARIANCE", "MATERIAL", "COAT"};
    for (int k = 0; k < TINY_PT_VIEW_COUNT; ++k) m.attr((std::string("VIEW_") + views[k]).c_str()) = k;
  }

  using V3 = std::array<float, 3>;
  auto tv = [](const V3& v) { return ::TINY::TinyVector3f(v[0], v[1], v[2]); };
  py::class_<TinyPathTracer>(m, "TinyPathTracer",
      "A CUDA path tracer for the renderer's scene (renderer.enable_path_tracer(), renderer.path_tracer)")
      .def_readwrite("scale", &TinyPathTracer::scale, "the fraction of the viewport's resolution traced")
      .def_readwrite("tonemap", &TinyPathTracer::tonemap,
                     "TONEMAP_ACES (default), TONEMAP_CLAMP or TONEMAP_REINHARD (c / (1 + max(c)): keeps the colors' "
                     "hue and saturation)")
      .def_readwrite("exposure", &TinyPathTracer::exposure)
      .def_readwrite("contrast", &TinyPathTracer::contrast,
                     "after the tonemapping, in sRGB: 0.5 + (c - 0.5) * contrast (1: none)")
      .def_readwrite("saturation", &TinyPathTracer::saturation,
                     "after the contrast, in sRGB: luma + (c - luma) * saturation (1: none)")
      .def_readwrite("denoise", &TinyPathTracer::denoise)
      .def_readwrite("firefly_clamp", &TinyPathTracer::firefly_clamp,
                     "a pixel's bounce light above this is clamped to it (fewer fireflies); 0: no clamp")
      .def_readwrite("second_device", &TinyPathTracer::second_device,
                     "a second CUDA device that traces part of each frame, peer to peer (-1: none)")
      .def_readwrite("converge", &TinyPathTracer::converge,
                     "average the frames once nothing has changed for converge_after seconds (the image settles)")
      .def_readwrite("converge_after", &TinyPathTracer::converge_after, "seconds still before averaging")
      .def_property_readonly("still_frames", &TinyPathTracer::still_frames, "the frames nothing has changed for")
      .def_property_readonly("averaged_frames", &TinyPathTracer::averaged_frames,
                             "the frames averaged so far (0: not averaging)")
      .def_readwrite("taa_blend", &TinyPathTracer::taa_blend, "the share of a new frame in TAA's history")
      .def_readwrite("taa_clamp", &TinyPathTracer::taa_clamp, "TAA's clamp, in standard deviations")
      .def_readwrite("taau_sharpness", &TinyPathTracer::taau_sharpness, "temporal upscaling's Gaussian")
      .def_readwrite("taau_floor", &TinyPathTracer::taau_floor, "temporal upscaling's least share of a frame")
      .def_readwrite("history_frames", &TinyPathTracer::history_frames, "the denoiser's diffuse history, frames")
      .def_readwrite("spec_history_frames", &TinyPathTracer::spec_history_frames,
                     "the denoiser's history of reflections, frames")
      .def_readwrite("denoise_passes", &TinyPathTracer::denoise_passes, "the denoiser's a-trous passes (1-6)")
      .def_readwrite("moving_history", &TinyPathTracer::moving_history,
                     "frames of the denoiser's history near moving instances, at most (0: as anywhere)")
      .def_readwrite("history_clamp", &TinyPathTracer::history_clamp,
                     "the denoiser's history kept within this many sigmas of the new frame (0: not clamped)")
      .def_readwrite("specular_bounces", &TinyPathTracer::specular_bounces, "bounces through metal and glass")
      .def_readwrite("coat_samples", &TinyPathTracer::coat_samples,
                     "reflection rays of a glossy coat's pixel (set_shape_coat) each frame; their directions follow a "
                     "low-discrepancy sequence over the frames")
      .def_readwrite("sun_scale", &TinyPathTracer::sun_scale)
      .def_readwrite("sky_scale", &TinyPathTracer::sky_scale)
      .def_readwrite("lamp_scale", &TinyPathTracer::lamp_scale)
      .def_readwrite("view", &TinyPathTracer::view, "VIEW_IMAGE, or a buffer: VIEW_ALBEDO, VIEW_NORMAL, ...")
      .def_property_readonly("cuda_device", &TinyPathTracer::cuda_device)
      .def_property_readonly("gpu_count", &TinyPathTracer::gpu_count, "the GPUs tracing: 1 or 2")
      .def_property_readonly("split", &TinyPathTracer::split, "the fraction of the rows the first GPU traces")
      .def("set_sky", [tv](TinyPathTracer& t, V3 zenith, V3 horizon, V3 ground) { t.set_sky(tv(zenith), tv(horizon), tv(ground)); },
           py::arg("zenith"), py::arg("horizon"), py::arg("ground"))
      .def("set_sun", [tv](TinyPathTracer& t, V3 direction, V3 radiance, float angle, float disk_scale) {
             t.set_sun(tv(direction), tv(radiance), angle, disk_scale); },
           py::arg("direction"), py::arg("radiance"), py::arg("angle_degrees") = 1.5f, py::arg("disk_scale") = 8.f,
           "radiance: what a white surface facing the sun reflects; its disc, which mirrors, glass and coats show, is "
           "disk_scale times that (1 / sin(angle)^2: a sphere light's radiance, that far away)")
      .def("disable_sun", &TinyPathTracer::disable_sun)
      .def("set_lamp", [tv](TinyPathTracer& t, V3 corner, V3 u, V3 v, V3 radiance, bool seen) {
             t.set_lamp(tv(corner), tv(u), tv(v), tv(radiance), seen); },
           py::arg("corner"), py::arg("edge_u"), py::arg("edge_v"), py::arg("radiance"),
           py::arg("seen_in_reflections") = false,
           "a parallelogram lamp, emitting toward cross(edge_u, edge_v); camera rays do not see it, reflections "
           "(metal, glass, coats) do with seen_in_reflections (not when an emissive shape is in its place)")
      .def("set_lamp_sphere", [tv](TinyPathTracer& t, V3 center, float radius, V3 radiance, bool seen) {
             t.set_lamp_sphere(tv(center), radius, tv(radiance), seen); },
           py::arg("center"), py::arg("radius"), py::arg("radiance"), py::arg("seen_in_reflections") = false,
           "a sphere lamp of uniform radiance (as warp-optix's sphere lights), instead of set_lamp's parallelogram; "
           "camera rays do not see it, reflections do with seen_in_reflections")
      .def("disable_lamp", &TinyPathTracer::disable_lamp)
      .def("set_default_lights", &TinyPathTracer::set_default_lights, py::arg("sun") = 1.f, py::arg("sky") = 1.f)
      .def("set_background", [tv](TinyPathTracer& t, V3 tl, V3 tr, V3 bl, V3 br) { t.set_background(tv(tl), tv(tr), tv(bl), tv(br)); },
           py::arg("top_left"), py::arg("top_right"), py::arg("bottom_left"), py::arg("bottom_right"),
           "what camera rays that miss show instead of the sky (linear RGB, interpolated between the corners)")
      .def("disable_background", &TinyPathTracer::disable_background)
      .def("store_lights", &TinyPathTracer::store_lights, py::arg("index"),
           "keep the lights as they are now (sky, sun, lamp, background), with the exposure and the tonemapping, as "
           "light set `index`, for tiles with scenes of their own (TinyViewportTile.lights)")
      .def("light_set_count", &TinyPathTracer::light_set_count)
      .def("reset", &TinyPathTracer::reset, "drop the accumulated history")
      .def_property_readonly("frame_index", &TinyPathTracer::frame_index)
      .def_property_readonly("width", &TinyPathTracer::width)
      .def_property_readonly("height", &TinyPathTracer::height)
      .def_property_readonly("trace_width", &TinyPathTracer::trace_width, "the traced width (scale times width)")
      .def_property_readonly("trace_height", &TinyPathTracer::trace_height)
      .def_property_readonly("last_error", &TinyPathTracer::last_error)
      .def("read_pixels", [](TinyPathTracer& t) {
          std::vector<unsigned char> pixels = t.read_pixels();
          py::array_t<unsigned char> out({t.height(), t.width(), 4});
          if (!pixels.empty()) memcpy(out.mutable_data(), pixels.data(), pixels.size());
          return out;
      }, "the last traced frame, height x width x 4 (RGBA), top row first");
  py::class_<TinyPathTracerPanel>(m, "TinyPathTracerPanel",
      "An ImGui window with the path tracer's settings, hidden until its key (H). Make it after setting the "
      "window's callbacks (it goes in front of them); call draw() after render_scene(), before swap_buffer().")
      .def(py::init<TinyOpenGL3App&>(), py::arg("app"), py::keep_alive<1, 2>())
      .def_property("visible", &TinyPathTracerPanel::visible, &TinyPathTracerPanel::set_visible)
      .def_property("toggle_key", &TinyPathTracerPanel::toggle_key, &TinyPathTracerPanel::set_toggle_key,
                    "the key that shows or hides it (0: none)")
      .def_property("font_scale", &TinyPathTracerPanel::font_scale, &TinyPathTracerPanel::set_font_scale)
      .def("set_status", &TinyPathTracerPanel::set_status, "a line of the app's own, at the top")
      .def("set_help", &TinyPathTracerPanel::set_help,
           "a help page: '## title' lines head sections, 'key\\twhat it does' lines go in two columns")
      .def("set_choices", &TinyPathTracerPanel::set_choices, py::arg("title"), py::arg("items"), py::arg("current"),
           "a page of items to click (scenes, say), current highlighted; see take_choice()")
      .def("take_choice", &TinyPathTracerPanel::take_choice, "the item clicked since the last call, or -1")
      .def("draw", &TinyPathTracerPanel::draw)
      .def_property_readonly("want_capture_mouse", &TinyPathTracerPanel::want_capture_mouse)
      .def_property_readonly("want_capture_keyboard", &TinyPathTracerPanel::want_capture_keyboard)
      .def("close", &TinyPathTracerPanel::close, "release its OpenGL objects (while the window is open)");
  m.def("extract_path", &my_extract_path);
  m.def("compute_camera_view_matrix", &compute_camera_view_matrix);
  m.def("compute_camera_projection_matrix", &compute_camera_projection_matrix);
  
  m.def("get_triangle_vertex_shader", &get_triangle_vertex_shader);
  m.def("set_triangle_vertex_shader", &set_triangle_vertex_shader);
  
  m.def("get_triangle_fragment_shader", &get_triangle_fragment_shader);
  m.def("set_triangle_fragment_shader", &set_triangle_fragment_shader);
    
  m.def("get_use_shadowmap_instancing_vertex_shader",&get_use_shadowmap_instancing_vertex_shader);
  m.def("set_use_shadowmap_instancing_vertex_shader",&set_use_shadowmap_instancing_vertex_shader);
  
  m.def("get_create_shadowmap_instancing_vertex_shader",&get_create_shadowmap_instancing_vertex_shader);
  m.def("set_create_shadowmap_instancing_vertex_shader",&set_create_shadowmap_instancing_vertex_shader);

  m.def("get_use_shadowmap_instancing_fragment_shader",&get_use_shadowmap_instancing_fragment_shader);
  m.def("set_use_shadowmap_instancing_fragment_shader",&set_use_shadowmap_instancing_fragment_shader);
  
  m.def("get_create_shadowmap_instancing_fragment_shader",&get_create_shadowmap_instancing_fragment_shader);
  m.def("set_create_shadowmap_instancing_fragment_shader",&set_create_shadowmap_instancing_fragment_shader);

  m.def("get_segmentation_mask_instancing_vertex_shader",&get_segmentation_mask_instancing_vertex_shader);
  m.def("set_segmentation_mask_instancing_vertex_shader",&set_segmentation_mask_instancing_vertex_shader);

  m.def("get_segmentation_mask_instancing_fragment_shader",&get_segmentation_mask_instancing_fragment_shader);
  m.def("set_segmentation_mask_instancing_fragment_shader",&set_segmentation_mask_instancing_fragment_shader);

  m.def("get_instancing_vertex_shader", &get_instancing_vertex_shader);
  m.def("set_instancing_vertex_shader", &set_instancing_vertex_shader);

  m.def("get_instancing_fragment_shader", &get_instancing_fragment_shader);
  m.def("set_instancing_fragment_shader", &set_instancing_fragment_shader);



  py::class_<::tds::UrdfParser<MyAlgebra>>(m, "UrdfParser")
          .def(py::init<>())
      .def("load_urdf", &::tds::UrdfParser<MyAlgebra>::load_urdf,
          py::arg("file_name"),
          py::arg("verbose")=false
          )
      .def("load_urdf_from_string", &::tds::UrdfParser<MyAlgebra>::load_urdf_from_string)
      ;
  


  
  py::class_<::tds::UrdfStructures<MyAlgebra>>(m,"OpenGLUrdfStructures")
      .def(py::init<>())
      .def_readwrite("robot_name",
                     &::tds::UrdfStructures<MyAlgebra>::robot_name);
  

  py::class_<OpenGLUrdfVisualizer<MyAlgebra>>(m, "OpenGLUrdfVisualizer")
      .def(py::init([](int width, int height, const char* title, bool retina, int windowType,
                       int device, int capacity, int shapeCapacity, std::string library) {
      library = wayland_glfw_library(windowType, library);
      return std::unique_ptr<OpenGLUrdfVisualizer<MyAlgebra>>(new OpenGLUrdfVisualizer<MyAlgebra>(
          width, height, title, retina, windowType, device, capacity, shapeCapacity, library.c_str()));
    }),
      py::arg("width")=1024,
      py::arg("height")=768,
      py::arg("title")="pytinyopengl3",
      py::arg("allow_retina")=1,
      py::arg("window_type")=0,
      py::arg("render_device")=-1,
      py::arg("max_num_object_capacity")=256 * 1024,
      py::arg("max_shape_capacity_in_bytes")= 128 * 1024 * 1024,
      py::arg("glfw_library")="")

      .def("convert_visuals", &OpenGLUrdfVisualizer<MyAlgebra>::convert_visuals2)
      .def("render", &OpenGLUrdfVisualizer<MyAlgebra>::render,
          py::arg("do_swap_buffer")=true,
          py::arg("render_segmentation_mask")=false,
          py::arg("up_axis")=2,
          py::arg("write_transforms")=true
      )
      .def("render_tiled", &OpenGLUrdfVisualizer<MyAlgebra>::render_tiled,
          py::arg("tiles"),
          py::arg("do_swap_buffer")=true,
          py::arg("render_segmentation_mask")=false,
          py::arg("up_axis")=2,
          py::arg("write_transforms")=true
          )
      .def("swap_buffer", &OpenGLUrdfVisualizer<MyAlgebra>::swap_buffer)

      .def("create_instances",   &OpenGLUrdfVisualizer<MyAlgebra>::create_instances)
      .def("sync_visual_transforms",
           &OpenGLUrdfVisualizer<MyAlgebra>::sync_visual_transforms2,
          py::arg("all_instances"), py::arg("visual_world_transforms_array"),
           py::arg("visual_offset"), py::arg("sim_spacing"),
           py::arg("apply_visual_offset")=false,
          py::arg("link_mapping")=std::vector<int>()
          )

      .def_readwrite("opengl_app", &OpenGLUrdfVisualizer<MyAlgebra>::m_opengl_app)
      
      .def_readwrite("path_prefix", &OpenGLUrdfVisualizer<MyAlgebra>::m_path_prefix)
      ;

    PyModule_AddIntConstant(m.ptr(), "GL_TEXTURE_2D", GL_TEXTURE_2D);
    PyModule_AddIntConstant(m.ptr(), "SEGMENTATION_MASK_RENDERMODE", B3_SEGMENTATION_MASK_RENDERMODE);
    PyModule_AddIntConstant(m.ptr(), "DEFAULT_RENDERMODE", B3_DEFAULT_RENDERMODE);
    

  
  py::class_<TinyPose<float, FloatUtils>>(m, "TinyPosef")
      .def(py::init<>())
      .def(py::init<const TinyVector3<float, FloatUtils>&,const TinyQuaternion<float, FloatUtils>&>())
      .def(py::self * py::self)
      .def_readwrite("position", &TinyPose<float, FloatUtils>::m_position)
      .def_readwrite("orientation", &TinyPose<float, FloatUtils>::m_orientation)
      .def("set_identity", &TinyPose<float, FloatUtils>::set_identity);

  py::class_<TinyVector3<float, FloatUtils>>(m, "TinyVector3f")
      .def(py::init<float, float, float>())
      .def("set_zero", &TinyVector3<float, FloatUtils>::set_zero)
      .def_readwrite("x", &TinyVector3<float, FloatUtils>::m_x)
      .def_readwrite("y", &TinyVector3<float, FloatUtils>::m_y)
      .def_readwrite("z", &TinyVector3<float, FloatUtils>::m_z)
      .def(py::self * float())
      .def(py::self + py::self)
      .def(py::self - py::self)
      .def(py::self += py::self)
      .def(py::self -= py::self)
      .def(-py::self)
      .def("__repr__",
           [](const TinyVector3<float, FloatUtils> &a) {
             return "[" + std::to_string(a.m_x) + " " + std::to_string(a.m_y) +
                    " " + std::to_string(a.m_z) + "]";
           })
      .def("__getitem__", [](const TinyVector3<float, FloatUtils> &a,
                             int i) { return a[i]; })
      .def("__setitem__", [](TinyVector3<float, FloatUtils> &a, int i,
                             double v) { a[i] = v; });

    py::class_<TinyMatrix3x3<float, FloatUtils>>(m, "TinyMatrix3x3f")
        .def(py::init<float, float, float,
            float, float, float,
            float, float, float>())
        .def(py::init<TinyQuaternion<float, FloatUtils>>())
        .def("get_at", &TinyMatrix3x3<float, FloatUtils>::get_at)
        .def("get_row", &TinyMatrix3x3<float, FloatUtils>::getRow)
        .def("get_column", &TinyMatrix3x3<float, FloatUtils>::get_column)
        .def("set_identity", &TinyMatrix3x3<float, FloatUtils>::set_identity)
        .def("setRotation", &TinyMatrix3x3<float, FloatUtils>::setRotation)
        .def("getRotation", &TinyMatrix3x3<float, FloatUtils>::getRotation2);

  py::class_<TinyQuaternion<float, FloatUtils>>(m, "TinyQuaternionf")
      .def(py::init<float, float, float, float>())
      .def("set_identity", &TinyQuaternion<float, FloatUtils>::set_identity)
      .def("get_euler_rpy", &TinyQuaternion<float, FloatUtils>::get_euler_rpy)
      .def("get_euler_rpy2",
           &TinyQuaternion<float, FloatUtils>::get_euler_rpy2)
      .def("set_euler_rpy", &TinyQuaternion<float, FloatUtils>::set_euler_rpy)

      .def_readwrite("x", &TinyQuaternion<float, FloatUtils>::m_x)
      .def_readwrite("y", &TinyQuaternion<float, FloatUtils>::m_y)
      .def_readwrite("z", &TinyQuaternion<float, FloatUtils>::m_z)
      .def_readwrite("w", &TinyQuaternion<float, FloatUtils>::m_w)
      .def("__repr__",
           [](const TinyQuaternion<float, FloatUtils> &q) {
             return "[" + std::to_string(q.m_x) + " " + std::to_string(q.m_y) +
                    " " + std::to_string(q.m_z) + " " + std::to_string(q.m_w) +
                    "]";
           })
      .def("__getitem__", [](const TinyQuaternion<float, FloatUtils> &a,
                             int i) { return a[i]; })
      .def("__setitem__", [](TinyQuaternion<float, FloatUtils> &a, int i,
                             float v) { a[i] = v; });
    py::enum_<EnumSphereLevelOfDetail>(m, "EnumSphereLevelOfDetail")
        .value("SPHERE_LOD_POINT_SPRITE", SPHERE_LOD_POINT_SPRITE, "SPHERE_LOD_POINT_SPRITE")
        .value("SPHERE_LOD_LOW", SPHERE_LOD_LOW, "SPHERE_LOD_LOW")
        .value("SPHERE_LOD_MEDIUM", SPHERE_LOD_MEDIUM, "SPHERE_LOD_MEDIUM")
        .value("SPHERE_LOD_HIGH", SPHERE_LOD_HIGH, "SPHERE_LOD_HIGH") 
        .export_values();
        ;


#ifdef VERSION_INFO
  m.attr("__version__") = VERSION_INFO;
#else
  m.attr("__version__") = "dev";
#endif
 
}
