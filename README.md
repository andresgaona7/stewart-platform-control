# stewart-platform-control

A small C++17 library and two examples for driving a **Stewart platform**, a
six-legged parallel robot, the way an operator application does: preset
motions, live keyboard and joystick control, a position readout, and a check
on every pose before the platform tries to reach it. A simulated controller
stands in for the hardware, so everything builds, runs and is tested on an
ordinary laptop.

Project write-up: **[Steering a Six-Legged Platform to Simulate Drone Motion](TODO-WEBSITE-URL/posts/post_14/)**
<!-- TODO: replace TODO-WEBSITE-URL once the portfolio site is live. -->

## Where this comes from

At work I built the operator application for an in-house Stewart platform
used to reproduce drone motion on the ground: preset roll and pitch
vibrations, live keyboard control, a joystick prototype, the position readout
and the error handling. Colleagues built the platform itself and wrote its
inverse kinematics and coordinated motion in a real-time library that my
application called.

That code is not public. **This repository is a new sample written from
scratch**, using only public Stewart platform maths and general knowledge, to
show the same ideas. In particular, **the kinematics here are a new, textbook
implementation**, not the kinematics used on the real platform, which I did
not write.

## What it shows

- **Inverse kinematics** (`kinematics.hpp`). From a pose (x, y, z, roll,
  pitch, yaw) to six leg lengths: each platform anchor is rotated and
  translated into the base frame, and each leg is the distance to its base
  anchor. The geometry is configurable (`geometry.hpp`), with a helper for the
  usual "three pairs" layout.
- **Forward kinematics.** From six leg lengths back to the pose, by
  Newton-Raphson on the inverse kinematics. The simulated controller uses it
  for the position readout.
- **A reachability check before every move** (`reachability.hpp`). A pose is
  refused, with a reason an operator can read, if it leaves the agreed
  workspace envelope or would push any leg outside its stroke, for example
  `leg 4 too long: 403.1 mm > 400.0 mm`.
- **Blended motion** (`blender.hpp`). Live input arrives as a stream of small,
  uneven steps. The blender keeps its own velocity per axis, so a new target
  bends the current motion toward it instead of stopping and restarting, and
  it brakes in time to arrive without overshoot, within velocity and
  acceleration limits.
- **Preset motions** (`presets.hpp`). Roll vibration, pitch vibration, and
  combined roll and pitch (a quarter period apart, so the top wobbles around a
  circle). Each ramps in and out smoothly, and the whole preset is checked
  sample by sample (reachability, speed and acceleration) before it starts.
- **A separate motion thread** (`motion_thread.hpp`). The motion runs at a
  fixed 1 ms cycle on its own thread, so the caller (a UI, a joystick loop)
  stays responsive. Abort stops the motion at once.
- **Error handling** (`motion_core.hpp`). Unreachable targets are reported and
  not attempted; a controller fault stops all motion and is shown until it is
  reset.
- **Live input** (`input.hpp`). Joystick axes map to a limited range of motion
  (deadband, clamp, full range at full deflection); held keys jog an axis at a
  fixed rate up to a limit. Both are plain functions of their inputs, so they
  are tested without a joystick.
- **A controller interface** (`controller.hpp`): `IPlatformController` is
  where a real motion controller would plug in. `SimulatedPlatformController`
  models six actuators with a speed limit and a following-error fault, and
  reports the measured leg lengths and pose.

## Build, test, run

You need CMake 3.16 or newer and a C++17 compiler. It is tested on macOS
(Apple Clang) and Ubuntu (GCC). GoogleTest is downloaded at configure time.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

### Example 1: preset motions

```sh
./build/preset_demo preset_output
```

Runs the three presets on the simulated platform (in simulated time, so it
finishes at once), then tries two presets the checks refuse. For each preset
it writes a CSV log, an SVG chart of the six leg lengths against the stroke
limits, and an SVG of the platform at its peak tilt (a top view and two side
views). Open the SVG files in any browser.

```text
== roll vibration (6.0 s)
   peak tilt 5.00 deg; legs 332.3 to 353.8 mm (stroke 280 to 400 mm)
   margin to the stroke ends: 46.2 mm
...
== roll vibration (10.0 s)
   not started: preset rejected: roll 12.02 deg is outside the allowed range (limit 12.00 deg) at t=0.828 s
```

### Example 2: live control

```sh
./build/live_control_demo
```

Starts the motion thread and drives the platform from a scripted joystick and
keyboard (no device needed) while the main thread prints the readout. It also
shows a typed pose being refused, a preset being aborted, and a drive fault
stopping the motion and being reset. (The live numbers vary a little from run
to run, because the script runs in real time.)

```text
Typed target outside the envelope
  move to roll 14 deg    REJECTED: target rejected: roll 14.00 deg is outside the allowed range (limit 12.00 deg)
...
Fault while moving, then recovery
  fault                  [faulted] x=  +0.0 y=  +0.0 z=  +0.0 mm  roll= +0.00 pitch= +0.59 yaw= +0.00 deg
                          -> controller fault: drive 2 reported an encoder error
  move while faulted     REJECTED: servos are not enabled (state: fault)
```

## Tests

39 GoogleTest cases, including:

- leg lengths at home, in pure heave, pure roll and pure yaw, against values
  worked out by hand in the test;
- forward kinematics recovering the pose from the leg lengths;
- poses that are too high, too low, too tilted, or not a number, rejected
  with the right reason and the failing leg or axis;
- the blender reaching its target without overshoot, within its limits, and
  blending a change of target without a jump;
- every preset staying inside the stroke at every millisecond, and presets
  that are too large or too fast refused before they start;
- a controller fault stopping motion and recovery after a reset;
- the motion thread moving the platform in the background and stopping
  cleanly.

## Limits of this sample

- The geometry, stroke, envelope and motion limits are example values for a
  desk-sized platform, not those of the real machine.
- Each axis is blended on its own, so a long move does not follow a straight
  line in pose space. Every setpoint is checked for reachability, not only the
  target.
- The motion thread is an ordinary OS thread with `sleep_until`. A real
  platform would run its control cycle on a real-time system, and its
  controller would do its own trajectory checks too.
- There is no real hardware adapter. `IPlatformController` is the seam where
  one would go.

## License

MIT. See [LICENSE](LICENSE).
