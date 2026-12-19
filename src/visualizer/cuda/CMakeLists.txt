cmake_minimum_required(VERSION 3.12)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(cuda_tinypathtracer LANGUAGES CXX)
endif()

# Standalone C++ build with no window system or CUDA toolkit dependency.
find_package(Threads REQUIRED)
set(THIRD_PARTY "${CMAKE_CURRENT_SOURCE_DIR}/../../../third_party")
add_library(cuda_tinypathtracer STATIC
  tiny_path_tracer.cpp
  tiny_headless_renderer.cpp
  ../tiny_camera.cpp
  ../tiny_obj_shapes.cpp
  "${THIRD_PARTY}/tinyobjloader/tiny_obj_loader.cc"
  "${THIRD_PARTY}/stb_image/stb_image.cpp")
set_target_properties(cuda_tinypathtracer PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(cuda_tinypathtracer PUBLIC cxx_std_17)
target_include_directories(cuda_tinypathtracer
  PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../.."
  PRIVATE "${THIRD_PARTY}" "${THIRD_PARTY}/tinyobjloader")
target_link_libraries(cuda_tinypathtracer PUBLIC Threads::Threads ${CMAKE_DL_LIBS})
