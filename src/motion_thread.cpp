#include "stewart/motion_thread.hpp"

#include <utility>

namespace stewart {

MotionThread::MotionThread(MotionCore& core, std::chrono::microseconds period)
    : core_(core), period_(period) {}

MotionThread::~MotionThread() { stop(); }

void MotionThread::start() {
  if (running_.exchange(true)) return;
  thread_ = std::thread([this] { run(); });
}

void MotionThread::stop() {
  if (!running_.exchange(false)) return;
  if (thread_.joinable()) thread_.join();
}

void MotionThread::run() {
  using clock = std::chrono::steady_clock;
  const double dt = std::chrono::duration<double>(period_).count();
  auto deadline = clock::now() + period_;

  while (running_.load()) {
    std::this_thread::sleep_until(deadline);
    const auto woke = clock::now();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      core_.step(dt);
      ++timing_.cycles;
      const auto late = std::chrono::duration_cast<std::chrono::microseconds>(woke - deadline);
      if (late > timing_.max_lateness) timing_.max_lateness = late;
      if (late >= period_) ++timing_.overruns;
    }
    deadline += period_;
    // After a long stall, skip the missed cycles instead of running a burst.
    if (clock::now() > deadline + period_) deadline = clock::now() + period_;
  }
}

Status MotionThread::enable() {
  std::lock_guard<std::mutex> lock(mutex_);
  return core_.enable();
}

void MotionThread::disable() {
  std::lock_guard<std::mutex> lock(mutex_);
  core_.disable();
}

Status MotionThread::resetFault() {
  std::lock_guard<std::mutex> lock(mutex_);
  return core_.resetFault();
}

Status MotionThread::moveTo(const Pose& target) {
  std::lock_guard<std::mutex> lock(mutex_);
  return core_.moveTo(target);
}

Status MotionThread::home() {
  std::lock_guard<std::mutex> lock(mutex_);
  return core_.home();
}

Status MotionThread::startPreset(PresetMotion preset) {
  std::lock_guard<std::mutex> lock(mutex_);
  return core_.startPreset(std::move(preset));
}

void MotionThread::abort() {
  std::lock_guard<std::mutex> lock(mutex_);
  core_.abort();
}

Readout MotionThread::readout() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return core_.readout();
}

void MotionThread::execute(const std::function<void(MotionCore&)>& fn) {
  std::lock_guard<std::mutex> lock(mutex_);
  fn(core_);
}

LoopTiming MotionThread::timing() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return timing_;
}

}  // namespace stewart
