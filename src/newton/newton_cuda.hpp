#pragma once

// The Newton engine on CUDA: newton_kernel.h with the model's tables compiled in (newton_codegen.hpp), one warp per
// world, compiled at run time with NVRTC and launched with the driver API. Like tds_bake, it needs neither nvcc nor the
// CUDA headers: both libraries load at run time (utils/kernel_nvrtc.hpp, utils/kernel_cuda_driver.hpp). The CUBIN is
// cached in $TDS_BAKE_CACHE/newton (default ~/.cache/tds_bake/newton) by the hash of its source.
//
//   tds::newton::CudaEngine engine(tds::newton::build(spec), device);
//   tds::newton::CudaBatch batch(engine, n);    // the state of n worlds on the device, rows of stride n
//   batch.upload(qpos, qvel, ctrl);             // host arrays, the same layout as CpuEngine
//   batch.step(substeps);
//   batch.download(qpos, qvel);

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <sys/stat.h>
#ifdef _WIN32
#include <direct.h>
#endif
#include <vector>

#include "newton_codegen.hpp"
#include "../utils/kernel_cuda_driver.hpp"
#include "../utils/kernel_nvrtc.hpp"

namespace tds {
namespace newton {

class CudaEngine {
 public:
  using CUdeviceptr = CudaDriver::CUdeviceptr;
  using CUstream = CudaDriver::CUstream;

  CudaEngine(Model model, int device = 0, int worlds_per_block = 1)
      : model_(std::move(model)), tables_(pack(model_)), driver_(CudaDriver::get(device)), wpb_(worlds_per_block) {
    source_ = cuda_source(tables_, wpb_);
    image_ = compile(source_, driver_.compute_capability());
    module_ = driver_.load_module(image_.data());
    func_ = driver_.function(module_, "coop_step");
  }
  ~CudaEngine() { driver_.unload_module(module_); }
  CudaEngine(const CudaEngine&) = delete;
  CudaEngine& operator=(const CudaEngine&) = delete;

  const Model& model() const { return model_; }
  const std::string& source() const { return source_; }
  CudaDriver& driver() const { return driver_; }
  int worlds_per_block() const { return wpb_; }

  // `substeps` steps of n worlds on the stream, in place: device arrays qpos (nq, n), qvel (nv, n), ws (nv, n, the
  // Newton warm start; may be 0), ctrl (nu, n), fric (n, may be 0), rows of stride `stride` (default n)
  void step(int n, CUdeviceptr qpos, CUdeviceptr qvel, CUdeviceptr ws, CUdeviceptr ctrl, CUdeviceptr fric, int substeps,
            int stride = 0, CUstream stream = nullptr) const {
    if (stride <= 0) stride = n;
    CUdeviceptr stats = 0;
    void* args[] = {&n, &stride, &qpos, &qvel, &ws, &ctrl, &fric, &qpos, &qvel, &ws, &substeps, &stats};
    const unsigned grid = unsigned((n + wpb_ - 1) / wpb_);
    driver_.make_current();
    driver_.check(driver_.cuLaunchKernel(func_, grid, 1, 1, 32 * wpb_, 1, 1, 0, stream, args, nullptr), "cuLaunchKernel(coop_step)");
  }

 private:
  static uint64_t fnv1a(const std::string& s, uint64_t h = 1469598103934665603ull) {
    for (unsigned char c : s) { h ^= c; h *= 1099511628211ull; }
    return h;
  }
  static std::string cache_dir() {
    const char* env = std::getenv("TDS_BAKE_CACHE");
    std::string root = env ? env : "";
    if (root.empty()) {
      const char* home = std::getenv("HOME");
      if (!home) home = std::getenv("USERPROFILE");
      if (!home) return "";
      root = std::string(home) + "/.cache/tds_bake";
    }
    return root + "/newton";
  }
  static void make_dirs(const std::string& path) {
    for (size_t i = 1; i <= path.size(); ++i)
      if (i == path.size() || path[i] == '/') {
#ifdef _WIN32
        _mkdir(path.substr(0, i).c_str());
#else
        mkdir(path.substr(0, i).c_str(), 0755);
#endif
      }
  }
  static std::string compile(const std::string& source, int cc) {
    const std::vector<std::string> options = {"-default-device", "-lineinfo"};
    std::string key = std::to_string(cc);
    for (const auto& o : options) key += " " + o;
    char name[64];
    std::snprintf(name, sizeof(name), "newton-%016llx.img", (unsigned long long)fnv1a(source, fnv1a(key)));
    const std::string dir = cache_dir();
    const std::string path = dir.empty() ? "" : dir + "/" + name;
    if (!path.empty()) {
      std::ifstream f(path, std::ios::binary);
      if (f) {
        std::stringstream s;
        s << f.rdbuf();
        return s.str();
      }
    }
    Nvrtc::Result r = Nvrtc::get().compile(source, "newton.cu", cc, options);
    if (r.is_ptx) r.image.push_back('\0');
    if (!path.empty()) {
      make_dirs(dir);
      std::ofstream(path, std::ios::binary).write(r.image.data(), std::streamsize(r.image.size()));
    }
    return r.image;
  }

  Model model_;
  Tables tables_;
  CudaDriver& driver_;
  int wpb_;
  std::string source_, image_;
  CudaDriver::CUmodule module_ = nullptr;
  CudaDriver::CUfunction func_ = nullptr;
};

// The state of n worlds on the device (rows of stride n) and its transfers. ws, the Newton warm start, stays on the
// device; fric is optional.
class CudaBatch {
 public:
  using CUdeviceptr = CudaDriver::CUdeviceptr;
  CudaBatch(const CudaEngine& engine, int n) : e_(engine), d_(engine.driver()), n_(n) {
    const Model& m = e_.model();
    qpos_ = alloc(size_t(m.nq) * n);
    qvel_ = alloc(size_t(m.nv) * n);
    ws_ = alloc(size_t(m.nv) * n);
    ctrl_ = alloc(size_t(std::max(m.nu, 1)) * n);
    std::vector<float> zero(size_t(m.nv) * n, 0.f);
    d_.check(d_.cuMemcpyHtoDAsync(ws_, zero.data(), zero.size() * 4, nullptr), "cuMemcpyHtoD");
    d_.check(d_.cuStreamSynchronize(nullptr), "cuStreamSynchronize");
  }
  ~CudaBatch() {
    d_.make_current();
    for (CUdeviceptr p : {qpos_, qvel_, ws_, ctrl_, fric_})
      if (p) d_.cuMemFree(p);
  }
  CudaBatch(const CudaBatch&) = delete;
  CudaBatch& operator=(const CudaBatch&) = delete;

  int size() const { return n_; }
  void upload(const float* qpos, const float* qvel, const float* ctrl) {
    const Model& m = e_.model();
    copy_in(qpos_, qpos, size_t(m.nq) * n_);
    copy_in(qvel_, qvel, size_t(m.nv) * n_);
    if (ctrl) upload_ctrl(ctrl);
  }
  void upload_ctrl(const float* ctrl) { copy_in(ctrl_, ctrl, size_t(e_.model().nu) * n_); }
  void upload_friction(const float* fric) {
    if (!fric_) fric_ = alloc(n_);
    copy_in(fric_, fric, n_);
  }
  void download(float* qpos, float* qvel) const {
    const Model& m = e_.model();
    d_.make_current();
    if (qpos) d_.check(d_.cuMemcpyDtoHAsync(qpos, qpos_, size_t(m.nq) * n_ * 4, nullptr), "cuMemcpyDtoH");
    if (qvel) d_.check(d_.cuMemcpyDtoHAsync(qvel, qvel_, size_t(m.nv) * n_ * 4, nullptr), "cuMemcpyDtoH");
    synchronize();
  }
  void step(int substeps, CudaDriver::CUstream stream = nullptr) {
    e_.step(n_, qpos_, qvel_, ws_, ctrl_, fric_, substeps, n_, stream);
  }
  void synchronize() const { d_.check(d_.cuStreamSynchronize(nullptr), "cuStreamSynchronize"); }
  CUdeviceptr qpos() const { return qpos_; }
  CUdeviceptr qvel() const { return qvel_; }

 private:
  CUdeviceptr alloc(size_t floats) {
    d_.make_current();
    CUdeviceptr p = 0;
    d_.check(d_.cuMemAlloc(&p, std::max<size_t>(floats, 1) * 4), "cuMemAlloc");
    return p;
  }
  void copy_in(CUdeviceptr dst, const float* src, size_t floats) {
    d_.make_current();
    d_.check(d_.cuMemcpyHtoDAsync(dst, src, floats * 4, nullptr), "cuMemcpyHtoD");
    synchronize();
  }
  const CudaEngine& e_;
  CudaDriver& d_;
  int n_;
  CUdeviceptr qpos_ = 0, qvel_ = 0, ws_ = 0, ctrl_ = 0, fric_ = 0;
};

}  // namespace newton
}  // namespace tds
