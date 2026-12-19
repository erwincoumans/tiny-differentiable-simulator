#pragma once

#include <cstddef>
#include <functional>
#include <vector>

#include "../cuda/tiny_path_tracer.h"
#include "tiny_path_tracer_shared.h"

// Optional OpenGL <-> Metal viewer interop. Headless rendering needs none of it.
// On Apple Silicon unified memory, shared MTLBuffers expose a direct CPU pointer
// so OpenGL buffers/textures can be copied cleanly without extra staging.
struct TinyPathTracerInterop {
  // Composite callback: traces pt_composite into shared RGBA8 & R32F output
  // buffers, waits for Metal completion, and returns CPU pointers to them.
  using Composite = std::function<void(const unsigned*& out_rgba, const float*& out_depth)>;

  virtual ~TinyPathTracerInterop() = default;
  virtual void read_indices(unsigned buffer, std::vector<int>& indices) = 0;
  virtual void texture_size(unsigned texture, int& width, int& height) = 0;
  virtual void copy_textures(const TinyPathTracerScene& sc, const std::vector<PtTexture>& table,
                             const std::vector<size_t>& read, void* destination_cpu) = 0;
  virtual void read_vbo_range(unsigned buffer, size_t offset, size_t bytes, void* destination_cpu) = 0;
  virtual void present(int width, int height, const Composite& composite) = 0;
  virtual void read_pixels(std::vector<unsigned char>& bottom_up) = 0;
};
