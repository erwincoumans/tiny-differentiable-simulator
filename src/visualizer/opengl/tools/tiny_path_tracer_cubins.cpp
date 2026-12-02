// Compiles TinyPathTracer's CUDA kernels ahead of time for a GPU architecture,
// into the cubin that the path tracer loads instead of compiling them at run
// time (tiny_path_tracer_kernels.h). build_manylinux_wheels.sh ships them in
// the wheels.
//
//   tiny_path_tracer_cubins OUT_DIR ARCH   # writes OUT_DIR/<the cubin's name>, unless it is there
//   tiny_path_tracer_cubins --name ARCH    # prints the cubin's name
//
// ARCH is a compute capability, such as 120 for sm_120. NVRTC is loaded as the
// path tracer loads it: $TDS_NVRTC_LIBRARY, a CUDA toolkit, ... One
// architecture per run: run several at once to compile them in parallel (one
// kernel, pt_shade, takes most of the time, so a run hardly uses a second
// core). Build it with
//
//   g++ -std=c++17 -O2 -Isrc src/visualizer/opengl/tools/tiny_path_tracer_cubins.cpp -ldl

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>

#include "utils/kernel_nvrtc.hpp"
#include "visualizer/opengl/tiny_path_tracer_kernels.h"

int main(int argc, char** argv) {
  if (argc == 3 && std::string(argv[1]) == "--name") {
    printf("%s\n", tiny_path_tracer_cubin_name(atoi(argv[2])).c_str());
    return 0;
  }
  if (argc != 3 || atoi(argv[2]) <= 0) {
    fprintf(stderr, "usage: %s OUT_DIR ARCH (such as 120 for sm_120) | --name ARCH\n", argv[0]);
    return 2;
  }
  const int arch = atoi(argv[2]);
  const std::string path = std::string(argv[1]) + "/" + tiny_path_tracer_cubin_name(arch);
  if (std::ifstream(path)) {
    printf("sm_%d: %s is there\n", arch, path.c_str());
    return 0;
  }
  try {
    const tds::Nvrtc* nvrtc_ = &tds::Nvrtc::get();  // a static instance
    const tds::Nvrtc& nvrtc = *nvrtc_;
    const auto start = std::chrono::steady_clock::now();
    const tds::Nvrtc::Result result = nvrtc.compile(tiny_path_tracer_kernel_source(), "tiny_path_tracer.cu", arch,
                                                    tiny_path_tracer_kernel_options());
    if (result.is_ptx) {
      fprintf(stderr, "sm_%d: NVRTC %s makes no cubin for it\n", arch, nvrtc.library_path().c_str());
      return 1;
    }
    std::ofstream file(path + ".tmp", std::ios::binary);
    file.write(result.image.data(), std::streamsize(result.image.size()));
    file.close();
    if (!file || std::rename((path + ".tmp").c_str(), path.c_str()) != 0) {
      fprintf(stderr, "sm_%d: cannot write %s\n", arch, path.c_str());
      return 1;
    }
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    printf("sm_%d: %s, %.1f MB in %.0f s (NVRTC %d.%d)\n", arch, path.c_str(), result.image.size() / 1e6, seconds,
           nvrtc.version() / 1000, nvrtc.version() % 1000 / 10);
    return 0;
  } catch (const std::exception& e) {
    fprintf(stderr, "sm_%d: %s\n", arch, e.what());
    return 1;
  }
}
