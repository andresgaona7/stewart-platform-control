#include "stewart/motion_core.hpp"

#include <cstdio>
#include <utility>

namespace stewart {

const char* toString(MotionMode mode) {
  switch (mode) {
    case MotionMode::Idle: return "idle";
    case MotionMode::MovingToTarget: return "moving";
    case MotionMode::RunningPreset: return "preset";
    case MotionMode::Faulted: return "faulted";
  }
  return "?";
}

MotionCore::MotionCore(IPlatformController& controller, PlatformGeometry geometry,
                       WorkspaceLimits limits, MotionLimits motion_limits)
    : controller_(controller),
      geometry_(std::move(geometry)),
      limits_(limits),
      blender_(motion_limits) {
  syncFromController();
}

Status MotionCore::enable() {
  Status status = controller_.enable();
  if (status) {
    syncFromController();
    mode_ = MotionMode::Idle;
    message_.clear();
  } else {
    message_ = status.message();
  }
  return status;
}

void MotionCore::disable() {
  abort();
  controller_.disable();
}

Status MotionCore::resetFault() {
  Status status = controller_.resetFault();
  if (status) {
    mode_ = MotionMode::Idle;
    message_.clear();
    syncFromController();
  }
  return status;
}

Status MotionCore::checkReady() const {
  if (controller_.state() != ControllerState::Enabled) {
    return Status::error(std::string("servos are not enabled (state: ") +
                         toString(controller_.state()) + ")");
  }
  return Status::ok();
}

void MotionCore::syncFromController() {
  commanded_ = controller_.pose();
  blender_.reset(commanded_);
}

Status MotionCore::moveTo(const Pose& target) {
  if (Status ready = checkReady(); !ready) {
    message_ = ready.message();
    return ready;
  }
  const ReachResult reach = checkReachability(geometry_, limits_, target);
  if (!reach.ok()) {
    message_ = "target rejected: " + reach.message();
    return Status::error(message_);
  }
  if (mode_ == MotionMode::RunningPreset) {
    // Hand over from the preset to the blender without a jump in velocity.
    const double dt = 1e-3;
    const Pose now = samplePreset(*preset_, preset_centre_, preset_time_);
    const Pose before = samplePreset(*preset_, preset_centre_, preset_time_ - dt);
    auto v = now.toArray();
    const auto b = before.toArray();
    for (std::size_t a = 0; a < kAxisCount; ++a) v[a] = (v[a] - b[a]) / dt;
    blender_.reset(commanded_, Pose::fromArray(v));
    preset_.reset();
  }
  blender_.setTarget(target);
  mode_ = MotionMode::MovingToTarget;
  message_.clear();
  return Status::ok();
}

Status MotionCore::startPreset(PresetMotion preset) {
  if (Status ready = checkReady(); !ready) {
    message_ = ready.message();
    return ready;
  }
  if (mode_ == MotionMode::MovingToTarget) {
    message_ = "preset rejected: wait for the current move to finish, or abort it";
    return Status::error(message_);
  }
  const Pose centre = commanded_;
  const PresetCheck check =
      validatePreset(preset, centre, geometry_, limits_, blender_.limits());
  if (!check.ok) {
    char when[40];
    std::snprintf(when, sizeof when, " at t=%.3f s", check.time);
    message_ = "preset rejected: " + check.message + when;
    return Status::error(message_);
  }
  preset_ = std::move(preset);
  preset_centre_ = centre;
  preset_time_ = 0.0;
  mode_ = MotionMode::RunningPreset;
  message_.clear();
  return Status::ok();
}

void MotionCore::abort() {
  preset_.reset();
  blender_.reset(commanded_);
  if (mode_ != MotionMode::Faulted) mode_ = MotionMode::Idle;
}

void MotionCore::stopWithError(std::string message) {
  preset_.reset();
  blender_.reset(commanded_);
  message_ = std::move(message);
  mode_ = MotionMode::Faulted;
}

void MotionCore::step(double dt) {
  // A fault reported since the last cycle stops everything before any new
  // setpoint goes out.
  if (controller_.state() == ControllerState::Fault && mode_ != MotionMode::Faulted) {
    stopWithError("controller fault: " + controller_.lastError());
  }

  Pose next = commanded_;
  if (mode_ == MotionMode::MovingToTarget) {
    next = blender_.step(dt);
    if (blender_.atTarget()) mode_ = MotionMode::Idle;
  } else if (mode_ == MotionMode::RunningPreset) {
    preset_time_ += dt;
    next = samplePreset(*preset_, preset_centre_, preset_time_);
    if (preset_time_ >= preset_->duration) {
      preset_.reset();
      blender_.reset(next);
      mode_ = MotionMode::Idle;
    }
  }

  if (mode_ == MotionMode::MovingToTarget || mode_ == MotionMode::RunningPreset ||
      next.toArray() != commanded_.toArray()) {
    // Check every setpoint, not only the target: a blended path can bend.
    const ReachResult reach = checkReachability(geometry_, limits_, next);
    if (!reach.ok()) {
      stopWithError("motion stopped: " + reach.message());
    } else if (Status sent = controller_.moveTo(next); !sent) {
      stopWithError("motion stopped: " + sent.message());
    } else {
      commanded_ = next;
    }
  }

  controller_.cycle(dt);

  if (controller_.state() == ControllerState::Fault && mode_ != MotionMode::Faulted) {
    stopWithError("controller fault: " + controller_.lastError());
  }
}

Readout MotionCore::readout() const {
  Readout r;
  r.mode = mode_;
  r.controller = controller_.state();
  r.commanded = commanded_;
  r.measured = controller_.pose();
  r.legs = controller_.legLengths();
  if (preset_) {
    r.preset = preset_->name;
    r.preset_time = preset_time_;
  }
  r.message = message_;
  return r;
}

}  // namespace stewart
