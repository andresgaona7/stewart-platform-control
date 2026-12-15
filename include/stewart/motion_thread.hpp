// Runs MotionCore on its own thread at a fixed rate, so the caller (an
// operator UI, a joystick loop) stays responsive while the platform moves.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

#include "stewart/motion_core.hpp"

namespace stewart {

struct LoopTiming {
  std::uint64_t cycles{0};
  std::chrono::microseconds max_lateness{0};  // worst wake-up delay past the deadline
  std::uint64_t overruns{0};                  // cycles that started a whole period late
};

class MotionThread {
 public:
  MotionThread(MotionCore& core, std::chrono::microseconds period = std::chrono::milliseconds(1));
  ~MotionThread();
  MotionThread(const MotionThread&) = delete;
  MotionThread& operator=(const MotionThread&) = delete;

  void start();
  void stop();
  bool running() const { return running_.load(); }

  // Thread-safe versions of the MotionCore commands. Each takes the lock
  // only long enough to queue the command; the motion itself happens on the
  // motion thread.
  Status enable();
  void disable();
  Status resetFault();
  Status moveTo(const Pose& target);
  Status home();
  Status startPreset(PresetMotion preset);
  void abort();

  Readout readout() const;
  LoopTiming timing() const;

  // Run fn while holding the motion lock, between two cycles. For things
  // that must not race the motion thread, such as simulation test hooks.
  void execute(const std::function<void(MotionCore&)>& fn);

 private:
  void run();

  MotionCore& core_;
  std::chrono::microseconds period_;
  mutable std::mutex mutex_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  LoopTiming timing_;
};

}  // namespace stewart
