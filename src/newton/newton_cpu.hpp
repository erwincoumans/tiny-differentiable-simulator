#pragma once

// The Newton engine on the CPU: the shared kernel (newton_kernel.h) with one lane per world, worlds spread over a pool
// of threads. The batch layout is the CUDA kernel's: rows of stride n (structure of arrays).
//
//   tds::newton::CpuEngine engine(tds::newton::build(spec));
//   engine.step(n, qpos, qvel, qacc_warmstart, ctrl, nullptr, substeps);  // qpos (nq, n), qvel (nv, n), ctrl (nu, n)
//
// threads = 1 runs on the calling thread (WebAssembly without pthreads).

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "newton_model.hpp"

namespace tds {
namespace newton {

// A minimal pool: run(count, f) calls f(item, thread) for every item, the calling thread included.
class ThreadPool {
 public:
  explicit ThreadPool(int threads = 0) {
    if (threads <= 0) threads = int(std::max(1u, std::thread::hardware_concurrency()));
    threads_ = threads;
    for (int t = 1; t < threads; ++t) workers_.emplace_back([this, t] { loop(t); });
  }
  ~ThreadPool() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
      ++generation_;
    }
    wake_.notify_all();
    for (auto& w : workers_) w.join();
  }
  ThreadPool(const ThreadPool&) = delete;
  ThreadPool& operator=(const ThreadPool&) = delete;
  int size() const { return threads_; }

  void run(int count, const std::function<void(int, int)>& f) {
    if (threads_ == 1 || count <= 1) {
      for (int i = 0; i < count; ++i) f(i, 0);
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      f_ = &f;
      count_ = count;
      next_.store(0);
      active_ = threads_ - 1;
      ++generation_;
    }
    wake_.notify_all();
    work(0);
    std::unique_lock<std::mutex> lock(mutex_);
    done_.wait(lock, [&] { return active_ == 0; });
  }

 private:
  void work(int t) {
    for (int i; (i = next_.fetch_add(1)) < count_;) (*f_)(i, t);
  }
  void loop(int t) {
    uint64_t seen = 0;
    for (;;) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [&] { return generation_ != seen; });
        seen = generation_;
        if (stop_) return;
      }
      work(t);
      std::lock_guard<std::mutex> lock(mutex_);
      if (--active_ == 0) done_.notify_one();
    }
  }
  int threads_ = 1;
  std::vector<std::thread> workers_;
  std::mutex mutex_;
  std::condition_variable wake_, done_;
  uint64_t generation_ = 0;
  bool stop_ = false;
  const std::function<void(int, int)>* f_ = nullptr;
  int count_ = 0, active_ = 0;
  std::atomic<int> next_{0};
};

class CpuEngine {
 public:
  explicit CpuEngine(Model model, int threads = 0)
      : model_(std::move(model)), tables_(pack(model_)), md_(view(tables_)), pool_(threads) {
    ws_.resize(pool_.size());
    for (auto& w : ws_) w.reset(new kernel::nw_ws());
  }
  const Model& model() const { return model_; }
  const Tables& tables() const { return tables_; }
  int threads() const { return pool_.size(); }

  // `substeps` steps of n worlds, in place. qpos (nq, n), qvel (nv, n), ws (nv, n, the Newton warm start: the last
  // qacc; may be null), ctrl (nu, n): rows of stride `stride` (default n); fric (n): the friction of every contact of a
  // world, or null for the model's.
  void step(int n, float* qpos, float* qvel, float* ws, const float* ctrl, const float* fric, int substeps, int stride = 0) {
    if (stride <= 0) stride = n;
    const int chunk = std::max(1, std::min(16, n / (4 * pool_.size())));
    pool_.run((n + chunk - 1) / chunk, [&](int item, int t) {
      kernel::nw_ws& w = *ws_[t];
      for (int i = item * chunk; i < std::min(n, (item + 1) * chunk); ++i) {
        kernel::nw_load(md_, w, 0, i, stride, qpos, qvel, ws, ctrl);
        const float mu = fric ? fric[i] : -1.f;
        for (int s = 0; s < substeps; ++s) kernel::nw_step(md_, w, 0, mu, nullptr);
        kernel::nw_store(md_, w, 0, i, stride, qpos, qvel, ws);
      }
    });
  }

  // Poses of the moving bodies of one state (qpos: nq values): positions (nb, 3) and quaternions (nb, 4: w x y z).
  void kinematics(const float* qpos, float* xpos, float* xquat) {
    kernel::nw_ws& w = *ws_[0];
    for (int k = 0; k < model_.nq; ++k) w.qpos[k] = qpos[k];
    for (int k = 0; k < model_.nv; ++k) w.qvel[k] = 0.f;
    for (int k = 0; k < model_.nu; ++k) w.ctrl[k] = 0.f;
    kernel::nw_smooth(md_, w, 0, nullptr);
    for (int b = 0; b < model_.nb; ++b) {
      for (int k = 0; k < 3; ++k) xpos[3 * b + k] = w.xpos[b][k];
      for (int k = 0; k < 4; ++k) xquat[4 * b + k] = w.u.s.xquat[b][k];
    }
  }

 private:
  Model model_;
  Tables tables_;
  kernel::nw_model md_;
  ThreadPool pool_;
  std::vector<std::unique_ptr<kernel::nw_ws>> ws_;
};

}  // namespace newton
}  // namespace tds
