// The seam between the operator software and the machine.
#pragma once

#include <string>

#include "stewart/kinematics.hpp"
#include "stewart/pose.hpp"
#include "stewart/status.hpp"

namespace stewart {

enum class ControllerState { Disabled, Enabled, Fault };
const char* toString(ControllerState state);

// What the operator software needs from a platform controller. A real
// implementation would sit on a motion controller (for example an EtherCAT
// master driving six servo axes) and do the same things: switch the servos,
// take one pose setpoint per cycle, and report the measured leg lengths and
// pose. SimulatedPlatformController implements it with no hardware.
class IPlatformController {
 public:
  virtual ~IPlatformController() = default;

  virtual Status enable() = 0;          // switch the six servos on
  virtual void disable() = 0;           // switch them off
  virtual Status resetFault() = 0;      // clear a fault (servos stay off)

  // Command the next pose setpoint. A controller must refuse a pose it cannot
  // reach and say why, instead of attempting it.
  virtual Status moveTo(const Pose& pose) = 0;

  // One control cycle of dt seconds. A real controller would exchange
  // process data with the drives here.
  virtual void cycle(double dt) = 0;

  virtual ControllerState state() const = 0;
  virtual LegLengths legLengths() const = 0;  // measured
  virtual Pose pose() const = 0;              // measured
  virtual std::string lastError() const = 0;
};

}  // namespace stewart
