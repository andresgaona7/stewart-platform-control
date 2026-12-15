// Live control on the motion thread: a scripted joystick and keyboard drive
// the simulated platform while this (the "UI") thread stays free and prints
// the position readout. No real joystick needed.
//
//   ./live_control_demo
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>

#include "stewart/input.hpp"
#include "stewart/motion_thread.hpp"
#include "stewart/simulated_controller.hpp"

using namespace stewart;
using namespace std::chrono_literals;

namespace {

void show(const char* label, const Readout& r) {
  std::printf("  %-22s [%-7s] %s\n", label, toString(r.mode), toString(r.measured).c_str());
  if (!r.message.empty()) std::printf("  %-22s  -> %s\n", "", r.message.c_str());
}

void report(const char* what, const Status& s) {
  std::printf("  %-22s %s%s\n", what, s ? "ok" : "REJECTED: ", s ? "" : s.message().c_str());
}

void waitIdle(const MotionThread& motion) {
  for (int i = 0; i < 500 && motion.readout().mode != MotionMode::Idle &&
                  motion.readout().mode != MotionMode::Faulted;
       ++i) {
    std::this_thread::sleep_for(10ms);
  }
}

}  // namespace

int main() {
  const PlatformGeometry geometry = defaultGeometry();
  const WorkspaceLimits limits = WorkspaceLimits::defaults();
  SimulatedPlatformController controller(geometry, limits);
  MotionCore core(controller, geometry, limits);
  MotionThread motion(core, 1ms);
  motion.start();

  std::printf("Setup\n");
  report("enable servos", motion.enable());

  // 1. Joystick: the UI samples the stick at 50 Hz and sends the mapped pose.
  //    Each new pose blends into the motion already under way.
  std::printf("\nJoystick (scripted, 50 Hz): roll right, then circle, then release\n");
  const JoystickMapper stick = JoystickMapper::defaultMapping();
  for (int k = 0; k <= 150; ++k) {
    const double t = k * 0.02;
    std::vector<double> axes(4, 0.0);
    if (t < 1.0) {
      axes[0] = t;  // ease the stick to full right
    } else if (t < 2.5) {
      axes[0] = std::cos(2.0 * 3.14159 * (t - 1.0) / 1.5);  // stick around a circle
      axes[1] = std::sin(2.0 * 3.14159 * (t - 1.0) / 1.5);
    }  // then released: back to centre
    const Status s = motion.moveTo(stick.map(axes));
    if (!s) report("joystick", s);
    if (k % 25 == 0) show("stick", motion.readout());
    std::this_thread::sleep_for(20ms);
  }
  waitIdle(motion);
  show("released", motion.readout());

  // 2. Keyboard: hold "up" for 1 s, then "pitch +" for 1 s.
  std::printf("\nKeyboard jog (scripted): Z+ held 1 s, then Pitch+ held 1 s\n");
  KeyboardJog jog = KeyboardJog::defaultJog();
  for (int k = 0; k < 100; ++k) {
    const std::vector<JogKey> held = k < 50 ? std::vector<JogKey>{JogKey::ZPlus}
                                            : std::vector<JogKey>{JogKey::PitchPlus};
    motion.moveTo(jog.update(held, 0.02));
    std::this_thread::sleep_for(20ms);
  }
  waitIdle(motion);
  show("after jog", motion.readout());

  // 3. A typed pose the platform cannot reach is refused, not attempted.
  std::printf("\nTyped target outside the envelope\n");
  Pose too_far;
  too_far.z = 0.02;
  too_far.roll = deg2rad(14.0);
  report("move to roll 14 deg", motion.moveTo(too_far));

  // 4. A preset, aborted half way.
  std::printf("\nPreset, then abort\n");
  report("home", motion.home());
  waitIdle(motion);
  report("start roll vibration", motion.startPreset(rollVibration(deg2rad(5.0), 1.0, 6.0)));
  std::this_thread::sleep_for(1250ms);  // near a peak of the roll
  show("running", motion.readout());
  motion.abort();
  show("aborted", motion.readout());
  report("home", motion.home());
  waitIdle(motion);

  // 5. A drive fault while moving: motion stops and the error is shown.
  std::printf("\nFault while moving, then recovery\n");
  Pose tilt;
  tilt.pitch = deg2rad(6.0);
  motion.moveTo(tilt);
  std::this_thread::sleep_for(50ms);
  motion.execute([&](MotionCore&) {  // simulation hook, run between two cycles
    controller.injectFault("drive 2 reported an encoder error");
  });
  std::this_thread::sleep_for(10ms);
  show("fault", motion.readout());
  report("move while faulted", motion.home());
  report("reset fault", motion.resetFault());
  report("enable servos", motion.enable());
  report("home", motion.home());
  waitIdle(motion);
  show("home", motion.readout());

  motion.stop();
  const LoopTiming timing = motion.timing();
  std::printf("\nMotion thread: %llu cycles at 1 ms, worst wake-up %lld us late, %llu overruns\n",
              static_cast<unsigned long long>(timing.cycles),
              static_cast<long long>(timing.max_lateness.count()),
              static_cast<unsigned long long>(timing.overruns));
  std::printf("(This is an ordinary OS thread; a real controller would run its cycle on a "
              "real-time system.)\n");
  return 0;
}
