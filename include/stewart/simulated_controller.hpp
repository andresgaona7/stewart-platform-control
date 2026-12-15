// A platform controller with no hardware behind it.
#pragma once

#include <string>

#include "stewart/controller.hpp"
#include "stewart/geometry.hpp"
#include "stewart/reachability.hpp"

namespace stewart {

struct SimulatedActuators {
  double max_leg_speed{0.25};          // m/s, how fast each actuator can follow
  double following_error_limit{0.005}; // m, command-to-actual gap that faults
};

// Six simulated linear actuators. Each follows its commanded length at up to
// max_leg_speed. If a command runs too far ahead of an actuator, the
// controller faults with a following error, as a real drive would. The
// measured pose comes from forward kinematics on the measured leg lengths.
class SimulatedPlatformController final : public IPlatformController {
 public:
  SimulatedPlatformController(PlatformGeometry geometry, WorkspaceLimits limits,
                              SimulatedActuators actuators = {});

  Status enable() override;
  void disable() override;
  Status resetFault() override;
  Status moveTo(const Pose& pose) override;
  void cycle(double dt) override;

  ControllerState state() const override { return state_; }
  LegLengths legLengths() const override { return actual_; }
  Pose pose() const override { return measured_pose_; }
  std::string lastError() const override { return last_error_; }

  // Test hook: make the controller fault as if a drive had reported an error.
  void injectFault(const std::string& reason);

 private:
  void fault(std::string reason);

  PlatformGeometry geometry_;
  WorkspaceLimits limits_;
  SimulatedActuators actuators_;
  ControllerState state_{ControllerState::Disabled};
  LegLengths commanded_{};
  LegLengths actual_{};
  Pose measured_pose_{};
  std::string last_error_;
};

}  // namespace stewart
