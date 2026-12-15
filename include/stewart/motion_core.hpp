// The operator-side motion logic: targets, presets, blending, errors, abort.
#pragma once

#include <optional>
#include <string>

#include "stewart/blender.hpp"
#include "stewart/controller.hpp"
#include "stewart/geometry.hpp"
#include "stewart/presets.hpp"
#include "stewart/reachability.hpp"
#include "stewart/status.hpp"

namespace stewart {

enum class MotionMode { Idle, MovingToTarget, RunningPreset, Faulted };
const char* toString(MotionMode mode);

// Everything the operator screen shows: the position readout.
struct Readout {
  MotionMode mode{MotionMode::Idle};
  ControllerState controller{ControllerState::Disabled};
  Pose commanded;          // setpoint sent this cycle
  Pose measured;           // from the controller
  LegLengths legs{};       // measured leg lengths
  std::string preset;      // name of the running preset, if any
  double preset_time{0.0}; // s into the running preset
  std::string message;     // last rejection or error, empty if none
};

// Single-threaded and deterministic: call step(dt) once per cycle. The motion
// thread (motion_thread.hpp) runs it on a timer; tests call it directly.
class MotionCore {
 public:
  MotionCore(IPlatformController& controller, PlatformGeometry geometry, WorkspaceLimits limits,
             MotionLimits motion_limits = MotionLimits::defaults());

  Status enable();
  void disable();
  Status resetFault();

  // Blend to a pose. The target is checked first; an unreachable target is
  // rejected with a reason and the platform keeps doing what it was doing.
  // A new target during a move or a preset blends into the current motion.
  Status moveTo(const Pose& target);
  Status home() { return moveTo(Pose{}); }

  // Run a preset around the current setpoint. The whole preset is checked
  // before it starts.
  Status startPreset(PresetMotion preset);

  // Stop now: hold the current setpoint, drop any target or preset.
  void abort();

  // One cycle: next setpoint, check it, send it, run the controller cycle,
  // and watch for controller errors.
  void step(double dt);

  Readout readout() const;
  const WorkspaceLimits& workspaceLimits() const { return limits_; }
  const PlatformGeometry& geometry() const { return geometry_; }

 private:
  Status checkReady() const;
  void syncFromController();
  void stopWithError(std::string message);

  IPlatformController& controller_;
  PlatformGeometry geometry_;
  WorkspaceLimits limits_;
  PoseBlender blender_;
  MotionMode mode_{MotionMode::Idle};
  std::optional<PresetMotion> preset_;
  Pose preset_centre_;
  double preset_time_{0.0};
  Pose commanded_;
  std::string message_;
};

}  // namespace stewart
