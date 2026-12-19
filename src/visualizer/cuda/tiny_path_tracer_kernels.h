#ifndef TINY_PATH_TRACER_KERNELS_H
#define TINY_PATH_TRACER_KERNELS_H

// The source of TinyPathTracer's CUDA kernels and the NVRTC options they are
// compiled with, for tiny_path_tracer.cpp, which compiles them at run time,
// and for tools/tiny_path_tracer_cubins.cpp, which compiles them ahead of time
// into cubins, which the wheels ship in the pytinydiffsim-cubins package
// (build_manylinux_wheels.sh) or a build can have built in (setup.py,
// $TINY_PATH_TRACER_CUBINS). A cubin's name holds a hash of the
// source and the options, so that the path tracer only loads cubins of its
// own kernels:
//
//   pathtracer-<hash>-sm_<arch>.cubin     (such as sm_120)

#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

// a cubin built into the program: TINY_PT_EMBEDDED_CUBINS defines
// tiny_pt_embedded_cubins, a table of them that ends with an entry without a
// name (setup.py generates it)
struct TinyPtEmbeddedCubin {
  const char* name;
  const unsigned char* data;
  size_t size;
};

#include "tiny_path_tracer_cuda.h"
#include "tiny_path_tracer_shared.h"

inline unsigned long long tiny_pt_fnv1a(const std::string& s,
                                        unsigned long long h = 1469598103934665603ull) {
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ull;
  }
  return h;
}

inline std::string tiny_path_tracer_kernel_source() {
  std::string source = tiny_pt_shared_source;
  source += "\n";
  for (const char* piece : tiny_path_tracer_cuda_sources) source += piece;
  return source;
}

inline const std::vector<std::string>& tiny_path_tracer_kernel_options() {
  static const std::vector<std::string> options = {"-DTINY_PATH_TRACER=1"};
  return options;
}

// the name of the kernels' cubin for an architecture (such as 120 for sm_120)
inline std::string tiny_path_tracer_cubin_name(int arch) {
  std::string key;
  for (const auto& o : tiny_path_tracer_kernel_options()) key += o + "\n";
  char name[64];
  snprintf(name, sizeof(name), "pathtracer-%016llx-sm_%d.cubin",
           tiny_pt_fnv1a(key, tiny_pt_fnv1a(tiny_path_tracer_kernel_source())), arch);
  return name;
}

#endif  // TINY_PATH_TRACER_KERNELS_H
