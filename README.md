# libfranka_for_diana

[中文](README.cn.md)

**libfranka_for_diana is the project name; the library it builds is called libdiana**
(`libdiana.so`, CMake package `Diana`, Debian package `libdiana`, Python package `pylibdiana`).

**libdiana is a fork of [libfranka](https://github.com/frankarobotics/libfranka) `0.18.2`
by Franka Robotics GmbH**, adapted by Agile Robots SE for Diana arms (Diana3, Diana7, Diana7G2).
Version **1.0.0**. It is not an official Franka Robotics product; the original code remains under
its Apache-2.0 license and copyright.

## Why this fork

Diana arms speak the same protocol as the Franka Research robots that libfranka was written for,
but differ in their limits (joint acceleration/jerk, Cartesian and elbow limits, torque rate) and in
their joint conventions (for example joint 4 points in the opposite direction). Before this fork,
that was handled with one patch per arm type applied on top of upstream libfranka: the arm type was
fixed at compile time, every arm needed its own build and installation, and one process could not
control arms of different types at the same time.

The changes touch the core library (`src/`, `include/`), so they are maintained as a fork instead of
a patch series.

## What we changed

Compared to upstream libfranka 0.18.2:

**Library (C++)**
- **Arm type at runtime.** `franka::Robot` takes a required `franka::ArmType` (`kDiana3`, `kDiana7`,
  `kDiana7G2`); the old constructor without it was removed on purpose. Every `Robot` owns its own rate
  limits, so several arm types can be used in one process.
- **Per-arm limits.** The compile-time Franka (FR3) limit constants and the deprecated FR3 helpers were
  removed from `include/franka/rate_limiting.h`. They are replaced by per-arm tables in
  `include/franka/robot_limits.h`, reached through `RobotControl::rateLimits()`; the control loop
  uses them instead of global constants. `JointVelocityLimitsConfig` takes the per-arm tolerance.
- **Arm type check.** On connect, the arm type is compared with the robot type the controller reports
  (the `name` of the `<robot>` element of the URDF from `getRobotModel()`; the comparison ignores
  case and surrounding whitespace). A mismatch, or a URDF without a name, throws the new
  `ArmTypeMismatchException`. The check cannot be skipped.
- **Renamed to libdiana, so it can live next to the old libfranka.** Library `libdiana.so`, CMake
  package `Diana` (`Diana::Diana`), Debian package `libdiana`. Headers are installed to
  `<prefix>/include/libdiana/` (the CMake target adds that path), so your sources keep
  `#include <franka/robot.h>` and the `franka::` namespace.
- **Packaging.** Version 1.0.0 (SOVERSION `1.0`), vendor Agile Robots SE, `libfranka-common` vendored
  in `common/` instead of a git submodule, the examples are installed to
  `<prefix>/bin/libdiana-examples/`, NOTICE and Apache-2.0 attribution updated (Franka's copyright
  lines are kept), the original README moved to `docs/UPSTREAM_README.rst`.

**Python (`pylibdiana`)**
- Same API: `ArmType` enum and `Robot(ip, arm_type, realtime_config)`, `ArmTypeMismatchException`
  (exported from the package, so `except pylibdiana.ArmTypeMismatchException` works).
- Distribution and import name are `pylibdiana` (the source directory is still `pylibfranka/`).

**Examples (C++ and Python)**
- They take the arm type on the command line, keep all arm specific poses and gains in one
  `ArmProfile`, and refuse Franka style goals (negative joint 4), because the joint conventions of
  Diana arms differ from Franka (e.g. joint 4 is opposite, joint 6 of the Diana7 too).
- They use slower default accelerations than upstream.
- Real-time is enforced by default; `--ignore-realtime` switches the real-time kernel check off.
- The 100 N collision thresholds of the upstream collision examples are unchanged.
- The quick-start example `docs/assets/example_main.cpp` passes an `ArmType` as well.
- The `grasp_object` and `vacuum_object` examples were removed: they control Franka's gripper and
  vacuum gripper, which Diana arms do not have. The Python example `move_gripper.py` was removed for
  the same reason.
- `async_position_control` first moves to the ready pose (after a confirmation) instead of starting
  from the current pose.
- Every Python motion example (`joint_position_example.py`, `joint_impedance_example.py`, ...) also
  moves to the ready pose first. The joint 4 offsets of the joint position examples are per arm
  (on the Diana3 joint 4 moves towards 0 deg, away from its 175 deg limit).
- `motion_with_control_external_control_loop`: the joint 4 motion follows the arm's joint direction.
- Python examples aligned with their C++ counterparts: `cartesian_pose_example.py` runs 10 s (returns to
  the start pose) and moves to the ready pose at speed factor 0.5; `cartesian_velocity_example.py` moves
  down in z like C++ and uses the joint impedance controller (the Cartesian impedance controller
  vibrated on the Diana3).

**Tests, CI and tooling**
- Tests were adapted to the new API and extended (`test/robot_limits_tests.cpp`: per-arm limits,
  arm type check for every combination, case-insensitive matching); the mock server can report
  a configurable robot type.
- GitHub: new `.github/workflows/ci.yml` (build and `Default` tests); the
  Debian package workflow no longer uses submodules, runs only manually and creates no GitHub release; the upstream documentation workflows are manual
  only.
- `.ci/Dockerfile.focal` downloads a checked Boost tarball and builds only the Boost libraries that
  pinocchio needs, with parallel jobs (much faster than cloning all of Boost). It also stores the
  GoogleTest v1.15.2 source in the image; `cmake/SetupGoogleTest.cmake` uses it through the
  `FETCHCONTENT_SOURCE_DIR_GTEST` environment variable instead of cloning it from GitHub. The image
  also contains numpy, so `python3 -m pip install . --no-build-isolation` builds pylibdiana offline.
- The devcontainer switches off VS Code's automatic port forwarding (the mock servers of the tests
  listen on local ports).

The protocol implementation, the kinematic/dynamic model and everything else are unchanged from
upstream. The full list is in [CHANGELOG.md](CHANGELOG.md).

## Usage

The arm type is a **runtime argument**, so one installed library controls any Diana arm and
several arms of different types can be controlled from the same process:

```cpp
#include <franka/robot.h>

franka::Robot left("192.168.1.10", franka::ArmType::kDiana3);
franka::Robot right("192.168.1.11", franka::ArmType::kDiana7);
```

```python
from pylibdiana import ArmType, Robot

left = Robot("192.168.1.10", ArmType.kDiana3)
right = Robot("192.168.1.11", ArmType.kDiana7)
```

There is intentionally no default arm type. The arm type selects the rate limits applied when
`limit_rate` is enabled (`include/franka/robot_limits.h`). When connecting, it is checked against
the robot type reported by the controller (the `name` of the `<robot>` element of its URDF, e.g.
`diana7g2`, compared ignoring case); a mismatch, or a URDF without a robot name, throws `ArmTypeMismatchException`, so a wrong arm type is
always caught when connecting. Joint velocity limits and the kinematic / dynamic model come from the URDF that the
controller sends and need no arm type.

> The joint conventions of Diana arms differ from Franka robots (e.g. joint 4 points in the
> opposite direction). Do not send Franka poses to a Diana. The examples keep all arm specific
> poses and gains in `ArmProfile` (`examples/examples_common.*`,
> `pylibfranka/examples/example_common.py`).

## Build

Open the repository in VS Code and **Reopen in Container**, or on a host with the dependencies:

```bash
cmake -S . -B build -DBUILD_EXAMPLES=ON
cmake --build build
```

C++ examples: `./build/examples/generate_joint_position_motion diana7 <robot-hostname>`.
Python examples: `python pylibfranka/examples/joint_position_example.py --arm diana7 --ip <robot-ip>`.

The examples require a real-time kernel by default. Add `--ignore-realtime` (anywhere on the command line) to run
them without one, e.g. `./build/examples/echo_robot_state diana7 <robot-hostname> --ignore-realtime`.

Uninstall any other `libfranka` first (see below). To migrate an application from libfranka, change only the CMake lines
(`find_package(Franka REQUIRED)` -> `find_package(Diana REQUIRED)`, `Franka::Franka` -> `Diana::Diana`)
and pass an `ArmType` to `franka::Robot`. Your `#include <franka/...>` lines and the `franka::` namespace
stay as they are. The library file is `libdiana.so` (SOVERSION `1.0`).

## Installation: relation to an old libfranka

> **Note: libdiana is built to live next to an old libfranka, but the old one must not be used for it.**
> Nothing is installed under the same name any more (`libdiana.so`, `include/libdiana/`,
> `lib/cmake/Diana`, `pylibdiana`), so the files do not overwrite each other. The Debian package
> still declares a conflict with `libfranka` to keep it simple. The API of the old libfranka is **not
> compatible** (e.g. the `Robot` constructor now needs an `ArmType`): make sure your application
> finds `Diana`, and not an old `Franka`, in CMake, and rebuild it. Remove the old libfranka only if
> you do not need it any more.

Check what is installed:

```bash
ldconfig -p | grep -iE "franka|diana"    # shared libraries known to the loader
dpkg -l | grep -iE "franka|diana"        # Debian packages (libfranka, ros-*-libfranka, libdiana, ...)
ls /usr/local/lib/cmake                  # Franka = old libfranka, Diana = libdiana
pip list 2>/dev/null | grep -iE "pylibfranka|pylibdiana"
```

To remove an old libfranka (optional, see the note above):

- Debian package: `sudo apt remove libfranka 'ros-*-libfranka'`
- Built from source with `make install`: `sudo xargs rm < install_manifest.txt` from the old build
  directory, or delete by hand `libfranka.so*` in the library directory, `franka/` and
  `research_interface/` in the include directory and `lib/cmake/Franka/` (check both `/usr/local`
  and `/usr`), then run `sudo ldconfig`.
- Python: `pip uninstall pylibfranka pylibfranka-diana`

Rebuild your own applications against libdiana: binaries built against an old libfranka must not be
reused.

## Upstream, license

Based on libfranka 0.18.2 (upstream commit `b9091305`); see [CHANGELOG.md](CHANGELOG.md) for the
modifications. `libfranka-common` is vendored in `common/`. The original upstream README is kept in
`docs/UPSTREAM_README.rst`.

Licensed under the Apache License 2.0, the same as upstream (see [LICENSE](LICENSE) and
[NOTICE](NOTICE)). Copyright 2026 Agile Robots SE for the modifications; copyright of the original
code remains with Franka Robotics GmbH.
