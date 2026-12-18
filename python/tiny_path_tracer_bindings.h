#pragma once

#include <pybind11/eval.h>
#include <pybind11/numpy.h>
#include <pybind11/operators.h>
#include <pybind11/stl.h>

#include "visualizer/cuda/tiny_path_tracer.h"
#include "visualizer/tiny_camera.h"
#include "visualizer/tiny_obj_shapes.h"
#ifndef __APPLE__
#include "utils/kernel_cuda_driver.hpp"
#include "utils/kernel_nvrtc.hpp"
#endif

namespace py = pybind11;

// Keep the original global types in pytinyopengl3. Local bindings in
// pytinypathtracer allow applications to import both modules in either order.
inline void bind_path_tracer(py::module_& m, bool local) {
  using namespace TINY;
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

#ifdef __APPLE__
  m.def("nvrtc_error", []() -> std::string { return std::string(); },
        "an empty string on macOS (Metal compiles path tracer kernels natively)");
  m.def("nvrtc_library", []() -> std::string { return std::string("Metal"); },
        "the Metal runtime on macOS");
  m.def("path_tracer_cubin", [](int /*cuda_device*/, int /*compute_capability*/) -> std::string {
          return std::string("metal");
        },
        py::arg("cuda_device") = 0, py::arg("compute_capability") = 0,
        "returns 'metal' on macOS where Metal compiles shaders natively");
  m.def("path_tracer_cubin_names", [](int /*cuda_device*/, int /*compute_capability*/) {
          return std::vector<std::string>();
        },
        py::arg("cuda_device") = 0, py::arg("compute_capability") = 0, "none on macOS (Metal)");
  m.def("path_tracer_cubin_cache_dir", []() { return tiny_path_tracer_cubin_cache_dir(); },
        "an empty string on macOS (Metal)");
  m.def("cuda_gl_devices", []() { return std::vector<int>(); }, "none on macOS (Metal)");
  m.def("path_tracer_compile_message", [](int cuda_device, int compute_capability) {
          return tiny_path_tracer_compile_message(cuda_device, compute_capability);
        },
        py::arg("cuda_device") = 0, py::arg("compute_capability") = 0,
        "what the path tracer prints before Metal compiles its kernels, at its first frame");
#else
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
  m.def("path_tracer_cubin_names", [](int cuda_device, int compute_capability) -> std::vector<std::string> {
          try {
            if (compute_capability <= 0) {
              compute_capability = tds::CudaDriver::get(cuda_device).compute_capability();
            }
            return tiny_path_tracer_cubin_names(compute_capability);
          } catch (const std::exception&) {
            return {};
          }
        },
        py::arg("cuda_device") = 0, py::arg("compute_capability") = 0,
        "the names of the cubins of these kernels that the path tracer loads on this CUDA device (or on a GPU of "
        "this compute capability), the best first: pathtracer-<hash of the kernels' source>-sm_<arch>.cubin. "
        "Empty if there is no CUDA");
  m.def("path_tracer_cubin_cache_dir", []() { return tiny_path_tracer_cubin_cache_dir(); },
        "the folder in the path tracer's cache that it also looks in for cubins, where pytinyopengl3_nvrtc "
        "puts those it downloads from PyPI. An empty string if there is no cache folder");
  m.def("cuda_gl_devices", []() { return tds::CudaDriver::gl_devices(); },
        "the CUDA devices that run the current OpenGL context (a window's: the GPU that displays it). Path trace "
        "on one of them: from another GPU, every frame goes through it (30 times slower, say). An empty list if "
        "there is no context, no CUDA, or the context is not on an NVIDIA GPU");
  m.def("path_tracer_compile_message", [](int cuda_device, int compute_capability) -> std::string {
          try {
            if (compute_capability <= 0) {
              compute_capability = tds::CudaDriver::get(cuda_device).compute_capability();
            }
            return tiny_path_tracer_compile_message(cuda_device, compute_capability);
          } catch (const std::exception&) {
            return std::string();
          }
        },
        py::arg("cuda_device") = 0, py::arg("compute_capability") = 0,
        "the line the path tracer prints before it compiles its kernels with NVRTC on this CUDA device, which it "
        "does at its first frame (about a minute): an empty string if it loads a cubin instead, compiled ahead of "
        "time or by NVRTC before. Show it while waiting for the first frame");
#endif

  py::class_<TinyCamera>(m, "TinyCamera", py::module_local(local))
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

  py::class_<TinyObjShape>(m, "TinyObjShape", py::module_local(local))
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
  py::class_<TinyPathTracer>(m, "TinyPathTracer", py::module_local(local),
      "A CUDA path tracer for the renderer's scene (renderer.path_tracer)")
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
      .def_readwrite("taa", &TinyPathTracer::taa)
      .def_readwrite("environment_rotation", &TinyPathTracer::environment_rotation)
      .def("register_environment", [](TinyPathTracer& t, py::array_t<float, py::array::c_style | py::array::forcecast> rgb) {
        if (rgb.ndim() != 3 || rgb.shape(2) != 3) throw std::invalid_argument("Expected H x W x 3 linear RGB");
        return t.register_environment(rgb.data(), int(rgb.shape(1)), int(rgb.shape(0)));
      }, "Register a linear RGB lat-long map, top row first. Returns its index.")
      .def("set_environment", &TinyPathTracer::set_environment)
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
      .def("synchronize", &TinyPathTracer::synchronize, "wait for the CUDA stream")
      .def("read_pixels", [](TinyPathTracer& t) {
          std::vector<unsigned char> pixels = t.read_pixels();
          if (pixels.empty()) return py::array_t<unsigned char>({0, 0, 4});
          py::array_t<unsigned char> out({t.height(), t.width(), 4});
          memcpy(out.mutable_data(), pixels.data(), pixels.size());
          return out;
      }, "the last traced frame, height x width x 4 (RGBA), top row first");
  py::class_<TinyVector3<float, FloatUtils>>(m, "TinyVector3f", py::module_local(local))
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

  py::class_<TinyQuaternion<float, FloatUtils>>(m, "TinyQuaternionf", py::module_local(local))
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
}

template <class Renderer>
void bind_path_tracer_renderer(py::class_<Renderer>& renderer_type) {
  renderer_type
    .def("set_shape_material",
         [](Renderer& r, int shape, int material, float param, std::array<float, 3> emission) {
             r.set_shape_material(shape, material, param, ::TINY::TinyVector3f(emission[0], emission[1], emission[2]));
         },
         py::arg("shape"), py::arg("material"), py::arg("param") = 0.f,
         py::arg("emission") = std::array<float, 3>{0.f, 0.f, 0.f},
         "the path tracer's material of a shape: MATERIAL_LAMBERTIAN, _METAL (param: fuzz), _GLASS (param: index "
         "of refraction) or _EMISSIVE (emission: radiance)")
    .def("set_shape_surface", [](Renderer& r, int shape, int normal, float scale, int map, float roughness,
                                py::object tangents, float anisotropy, float rotation, py::object film,
                                std::array<float, 3> absorption, bool single_sided_emission) {
        TinyPathTracerSurface m;
        m.normal_texture = normal;
        m.normal_scale = scale;
        m.roughness_texture = map;
        m.roughness = roughness;
        m.anisotropy = anisotropy;
        m.rotation = rotation;
        std::copy(absorption.begin(), absorption.end(), m.absorption);
        m.single_sided_emission = single_sided_emission;
        auto read = [](py::object obj, int cols, std::vector<float>& dst) {
          if (obj.is_none()) return;
          auto a = py::array_t<float, py::array::c_style | py::array::forcecast>::ensure(obj);
          if (!a || a.ndim() != 2 || a.shape(1) != cols || a.shape(0) < 1)
            throw std::invalid_argument("Expected N x 4 tangents or N x 3 film reflectance");
          dst.assign(a.data(), a.data() + a.size());
        };
        read(tangents, 4, m.tangents);
        read(film, 3, m.film);
        if ((normal >= 0 || anisotropy != 0.f) && m.tangents.empty())
          throw std::invalid_argument("Normal maps and anisotropy require tangents");
        r.set_shape_surface(shape, m);
      }, py::arg("shape"), py::arg("normal_texture") = -1, py::arg("normal_scale") = 1.f,
         py::arg("roughness_texture") = -1, py::arg("roughness") = 1.f, py::arg("tangents") = py::none(),
         py::arg("anisotropy") = 0.f, py::arg("rotation") = 0.f, py::arg("film") = py::none(),
         py::arg("absorption") = std::array<float, 3>{}, py::arg("single_sided_emission") = false)
    .def("set_shape_coat", &Renderer::set_shape_coat, py::arg("shape"), py::arg("reflectance"),
         py::arg("fuzz") = 0.f, py::arg("grazing") = 1.f,
         "a glossy coat on a MATERIAL_LAMBERTIAN shape, for the path tracer (varnish, lacquer, a dielectric's own "
         "reflection): its reflectance facing it (Schlick's F0, such as 0.04; 0: none), rising to `grazing` at "
         "grazing angles (1 for a smooth dielectric; less: subtler), and the fuzz of its reflections (as metal's)")
    .def("set_shape_sphere", &Renderer::set_shape_sphere)
    .def("write_single_instance_transform_to_cpu", &Renderer::write_single_instance_transform_to_cpu)
    // writes the transforms of many instances at once: instances[n],
    // positions[n, 3], orientations[n, 4] (quaternion x, y, z, w)
    .def("write_instance_transforms_to_cpu",
         [](Renderer& renderer,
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
         py::arg("instances"), py::arg("positions"), py::arg("orientations"));
}
