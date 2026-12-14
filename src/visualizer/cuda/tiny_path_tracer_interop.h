#pragma once

#include <functional>
#include "tiny_path_tracer.h"
#include "tiny_path_tracer_shared.h"
#include "utils/kernel_cuda_driver.hpp"

// Optional device interop for a viewer. Headless rendering needs none of it.
// The adapter owns all graphics resources, including the displayed frame.
struct TinyPathTracerInterop {
  using Driver = tds::CudaDriver;
  using CUdeviceptr = Driver::CUdeviceptr;
  using Composite = std::function<void(unsigned*, float*)>;
  const Driver* driver{nullptr};
  Driver::CUstream stream{nullptr};

  virtual ~TinyPathTracerInterop() = default;
  virtual void read_indices(unsigned buffer, std::vector<int>& indices) = 0;
  virtual void texture_size(unsigned texture, int& width, int& height) = 0;
  virtual void copy_textures(const TinyPathTracerScene& sc, const std::vector<PtTexture>& table,
                             const std::vector<size_t>& read, CUdeviceptr destination) = 0;
  virtual void map_vertices(unsigned buffer, CUdeviceptr& base, size_t& size) = 0;
  virtual void unmap_vertices() = 0;
  virtual void present(int width, int height, const Composite& composite) = 0;
  virtual void read_pixels(std::vector<unsigned char>& bottom_up) = 0;
};
