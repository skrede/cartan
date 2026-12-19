<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/skrede/cartan/master/docs/cartan-banner-dark.svg">
    <img alt="Cartan" src="https://raw.githubusercontent.com/skrede/cartan/master/docs/cartan-banner.svg" width="640">
  </picture>
</p>

![Linux](https://github.com/skrede/cartan/actions/workflows/linux.yml/badge.svg)
![macOS](https://github.com/skrede/cartan/actions/workflows/macos.yml/badge.svg)
![Windows](https://github.com/skrede/cartan/actions/workflows/windows.yml/badge.svg)
[![codecov](https://codecov.io/gh/skrede/cartan/branch/master/graph/badge.svg)](https://codecov.io/gh/skrede/cartan)
![License](https://img.shields.io/badge/license-Apache_2.0-blue.svg)
![C++20](https://img.shields.io/badge/C%2B%2B-20-blue.svg)
![Status](https://img.shields.io/badge/status-public%20preview-orange.svg)

A C++20 rigid-motion and serial kinematics library, with Python bindings.

## Status

**Public preview.** The C++ API and Python bindings are under development;
expect breaking changes until `v1.0.0`.
The library builds and tests on Linux, macOS, and Windows. See Quick Install
below for the Python package and for the C++ library.

## Features

- **Lie groups:** SO(2), SE(2), SO(3), SE(3) with exp/log, adjoint, coadjoint, left/right Jacobians.
- **Header-only:** the Lie-group and serial-chain modules depend on no compiled library artifacts, with Eigen as their only required dependency. Use the system-install or have CMake fetch it automatically. The optional robot-description loader is the one exception &mdash; see Requirements.
- **Compile-time frame safety:** Transforms and rotations are templated on frames, `transform<From_frame, To_frame>` and `rotation<From_frame, To_frame>`.
- **Product of Exponentials kinematics:** Screw-theory-based FK through Product of Exponentials (PoE), either runtime-specified or compile-time (templated) for 1-7 DOF chains.
- **Policy-based IK solvers:** Damped Least Squares (DLS), Levenberg-Marquardt (LM), projected LM, L-BFGS-B and Newton-Raphson &mdash; or roll your own.
- **Policy-based solver runners:** Run one or multiple Cartan IK solvers until a solution is found; tunable convergence criteria.
- **Analytic IK solvers:** Solve kinematics analytically for 2R, 3R or 6R Pieper manipulators, or robots with Ortho-Parallel Wrists (OPW).
- **Singularity analysis:** Singular values, condition number, manipulability and isotropy of a body Jacobian.
- **Real-time friendly:** User controls the execution: solver runners can step until converged, follow a budget (perform N steps), or step once.

The Python bindings cover SO(3), SE(3), runtime-specified chains, iterative IK with projected LM and L-BFGS-B, the analytic
IK solvers, singularity analysis and robot-description loading. SO(2), SE(2), frame-typed transforms, compile-time chains,
the other IK policies, custom policies and stepwise solving are C++ only.

## Scope

Cartan is a Lie-group, forward-kinematics, and inverse-kinematics library &mdash; and
deliberately only that. It stays a small, composable library rather than a
robotics framework, so the following are **non-goals**, each better served by a
purpose-built tool cartan composes with:

- **Dynamics** (RNEA, mass matrix, gravity/Coriolis); use [Pinocchio](https://github.com/stack-of-tasks/pinocchio).
- **Collision detection** &mdash; use [hpp-fcl / Coal](https://github.com/coal-library/coal).
- **Motion / trajectory planning** &mdash; use a planner (OMPL) or a time-parameterizer
  ([TOPP-RA](https://github.com/hungpham2511/toppra)).
- **State estimation / filtering** &mdash; use a dedicated estimation library.
- **Visualization** &mdash; use [threepp](https://github.com/markaren/threepp) or your own renderer.
- **Middleware bindings** (ROS / KDL / orocos) &mdash; zero coupling by design.
- **Custom linear algebra** &mdash; Eigen only; cartan reinvents no matrix math.

Cartan composes with these rather than absorbing them: its `SE3` / `SO3` types
and FK / Jacobian outputs feed directly into a dynamics solver, a collision
checker, or a planner. The guiding principle is *library, not framework* &mdash;
cartan owns kinematics and stays out of everything else.

## Requirements

The Python wheels need only Python and NumPy. To build from source or use the C++ library:

- C++20 compiler &mdash; CI builds and tests GCC 14, Clang 18, AppleClang (Xcode 16.2), and MSVC 2022 (VS 17.x); older C++20 toolchains are untested
- CMake 3.28+
- Eigen 3.4+ (found, or fetched via FetchContent with `CARTAN_CMAKE_FETCH_DEPS=ON`) &mdash; the only dependency of the
  Lie-group and serial-chain modules
- For the robot-description loader (`CARTAN_BUILD_URDF`, off by default): a
  robot-description reader that handles URDF and xacro, which brings its own XML
  library with it. Enabling the loader is what makes cartan depend on more than
  Eigen; the rest of the library, including every embedded configuration, does not.
- For embedded targets: an exceptions-off C++20 GCC backend &mdash; ESP-IDF 5.1+
  (esp32, esp32c3) or arm-none-eabi (cortex-m7, cortex-m4f).

## Quick Install

### Python

```bash
pip install cartan-bindings
```

Wheels cover Python 3.10 to 3.14 on Linux (x86_64, aarch64), macOS (arm64, x86_64) and Windows (x64).
The package is imported as `cartan`:

```python
import cartan
import numpy as np

# A planar arm with two 1 m links, both joints turning about z
z = np.array([0.0, 0.0, 1.0])
joints = [
    cartan.ScrewAxis.revolute(z, np.array([0.0, 0.0, 0.0])),
    cartan.ScrewAxis.revolute(z, np.array([1.0, 0.0, 0.0])),
]
home = cartan.SE3.exp(np.array([0.0, 0.0, 0.0, 2.0, 0.0, 0.0]))
limits = [cartan.JointLimits(-np.pi, np.pi)] * 2
chain = cartan.KinematicChain(home, joints, limits)

target = cartan.forward_kinematics(chain, np.array([0.5, 0.8]))
result = cartan.solve_ik(chain, target, np.array([0.1, 0.1]))

print(result.converged, result.q)  # True, approximately [0.5 0.8]
```

### C++ with CMake FetchContent (recommended)

<!-- cartan:recipe kind=cmake name=fetchcontent -->
```cmake
include(FetchContent)
set(CARTAN_CMAKE_FETCH_DEPS ON)
FetchContent_Declare(
    cartan
    GIT_REPOSITORY https://github.com/skrede/cartan.git
    GIT_TAG        v0.4.3
)
FetchContent_MakeAvailable(cartan)

target_link_libraries(my_app PRIVATE cartan::cartan)
```

`CARTAN_CMAKE_FETCH_DEPS` is what pulls Eigen too; without it Cartan expects to
find an installed Eigen. This configuration builds but does not install: a
dependency fetched into your build tree belongs to no export set, so Cartan
generates no install rules under it.

### C++ with find_package

<!-- cartan:recipe kind=cmake name=find-package -->
```cmake
find_package(cartan CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE cartan::cartan)
```

Installing Cartan is the other way round: build it with Eigen, and the URDF
module's description reader if you enabled it, available as findable packages
rather than fetched, or the configure step refuses to generate an install surface
it cannot make resolvable.

### ESP-IDF Component Manager

Cartan ships an `idf_component.yml` at the repo root. Add it to your firmware
project's `main/idf_component.yml` once it is published to the ESP Component
Registry, or pin a Git revision directly:

<!-- cartan:unbuilt kind=sketch reason="a stanza for a consumer's component manifest, published for a registry this repository does not build against" -->
```yaml
dependencies:
  skrede/cartan:
    git: https://github.com/skrede/cartan.git
    version: "master"
```

Continuous integration cross-compiles a representative translation unit &mdash;
forward kinematics, the body Jacobian, an allocation-free projected
Levenberg-Marquardt IK step, and a Paden-Kahan subproblem &mdash; with C++
exceptions disabled (`-fno-exceptions`) for four target families: esp32
(xtensa) and esp32c3 (riscv32) via ESP-IDF, and Cortex-M7 and Cortex-M4F via
arm-none-eabi. This proves the public headers compile for those targets
exceptions-off; it does not run them on hardware. The compile-only sources
live under `tests/embedded/esp32-smoke/` (see that directory's README for the
`idf.py build` recipe) and `tests/embedded/arm-crosscompile/`.

## Documentation

- [Getting Started](https://github.com/skrede/cartan/blob/master/docs/getting-started.md) &mdash; zero to compiling in 5 minutes.
- [Documentation Index](https://github.com/skrede/cartan/blob/master/docs/README.md) &mdash; API reference, background theory, guides.
- [Examples](https://github.com/skrede/cartan/tree/master/examples) &mdash; runnable programs for the core feature areas (Lie basics, frame safety, FK/Jacobians, basic and composed IK).
- [Tutorials](https://github.com/skrede/cartan/tree/master/examples/tutorials) &mdash; step-by-step walkthroughs for FK, Jacobians, IK, and URDF loading.
- [Python](https://github.com/skrede/cartan/blob/master/docs/python.md) &mdash; setup guide and C++/Python parity for Cartan's Python API.

## Contributing

See [CONTRIBUTING.md](https://github.com/skrede/cartan/blob/master/CONTRIBUTING.md) for the contribution workflow, coding conventions, and commit message format.

## License

Apache License 2.0 &mdash; see [LICENSE](https://github.com/skrede/cartan/blob/master/LICENSE) for the full text.

Copyright 2026 Aleksander Skrede.

## Declaration of AI use
This library has been &mdash; and will be &mdash; developed with extensive use of Claude Code (Sonnet, Opus and Fable).
Development through Claude has been spec-driven using [GSD](https://github.com/open-gsd/gsd-core).
