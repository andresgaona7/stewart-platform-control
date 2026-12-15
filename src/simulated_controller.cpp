#include "stewart/simulated_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace stewart {

const char* toString(ControllerState state) {
  switch (state) {
    case ControllerState::Disabled: return "disabled";
    case ControllerState::Enabled: return "enabled";
    case ControllerState::Fault: return "fault";
  }
  return "?";
}

SimulatedPlatformController::SimulatedPlatformController(PlatformGeometry geometry,
                                                         WorkspaceLimits limits,
                                                         SimulatedActuators actuators)
    : geometry_(std::move(geometry)), limits_(limits), actuators_(actuators) {
  // The platform starts resting at home.
  actual_ = inverseKinematics(geometry_, Pose{});
  commanded_ = actual_;
}

Status SimulatedPlatformController::enable() {
  if (state_ == ControllerState::Fault) {
    return Status::error("cannot enable while faulted: reset the fault first");
  }
  // Bumpless: hold where the legs are now.
  commanded_ = actual_;
  state_ = ControllerState::Enabled;
  return Status::ok();
}

void SimulatedPlatformController::disable() {
  if (state_ == ControllerState::Enabled) state_ = ControllerState::Disabled;
}

Status SimulatedPlatformController::resetFault() {
  if (state_ != ControllerState::Fault) return Status::ok();
  state_ = ControllerState::Disabled;
  last_error_.clear();
  return Status::ok();
}

Status SimulatedPlatformController::moveTo(const Pose& pose) {
  if (state_ != ControllerState::Enabled) {
    return Status::error(std::string("servos are not enabled (state: ") + toString(state_) + ")");
  }
  const ReachResult reach = checkReachability(geometry_, limits_, pose);
  if (!reach.ok()) {
    // Refuse the pose; the platform keeps its last good setpoint.
    return Status::error("pose rejected: " + reach.message());
  }
  commanded_ = reach.legs;
  return Status::ok();
}

void SimulatedPlatformController::cycle(double dt) {
  if (state_ == ControllerState::Enabled) {
    const double max_step = actuators_.max_leg_speed * dt;
    for (std::size_t i = 0; i < kLegCount; ++i) {
      const double gap = commanded_[i] - actual_[i];
      if (std::abs(gap) > actuators_.following_error_limit) {
        char buf[100];
        std::snprintf(buf, sizeof buf, "following error on leg %zu: %.1f mm", i + 1,
                      std::abs(gap) * 1e3);
        fault(buf);
        break;
      }
      actual_[i] += std::clamp(gap, -max_step, max_step);
    }
  }
  if (auto pose = forwardKinematics(geometry_, actual_, measured_pose_)) {
    measured_pose_ = *pose;
  }
}

void SimulatedPlatformController::injectFault(const std::string& reason) { fault(reason); }

void SimulatedPlatformController::fault(std::string reason) {
  state_ = ControllerState::Fault;
  last_error_ = std::move(reason);
}

}  // namespace stewart
