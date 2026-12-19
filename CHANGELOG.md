# Changelog

All notable user-facing changes to this project are documented in this file.

The format is based on [Keep a Changelog 1.1.0](https://keepachangelog.com/en/1.1.0/),
and the project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [0.4.3] - 2026-12-19

### Added
- Singularity analysis over a body Jacobian in `cartan/serial/fk/singular_spectrum.h`
  and `singularity_analysis.h`: `singular_values`, `condition_number`, `manipulability`,
  `isotropy` and `is_near_singular`, each returning
  `cartan::expected<T, singularity_failure>`. Bound to Python under the same names.
- `cartan::chain_failure`, reported by the checked kinematics functions and by
  `joint_limits::make` and `static_chain::make`.
- `forward_kinematics_unchecked`, `forward_kinematics_matrix_unchecked`,
  `space_jacobian_unchecked`, `body_jacobian_unchecked` and
  `end_effector_velocity_unchecked`.
- `joint_limits::make`, `joint_limits::contains_or` and `static_chain::make`.
- `ik_status` values `aborted`, `not_initialized`, `dimension_mismatch`,
  `non_finite_input`, `unsupported_configuration` and `invalid_tolerance`;
  `ik_failure` values `dimension_mismatch`, `non_finite_input`,
  `unsupported_configuration` and `invalid_tolerance`;
  `message()` for both enums.
- `ik_objective::min_error_norm` and `ik_objective::min_joint_distance`.
- `solver_options::characteristic_length`, `ik_result::selection_metric`,
  `ik_result::selection_objective`, `ik_result::candidates_ranked`,
  `exhaustive_result::failure`, `exhaustive_options::characteristic_length`,
  `restart_wrapper::restarts()` and `restart_wrapper::status()`.
- `basic_ik_runner::setup()` and `exhaustive_ik_runner::solve()` overloads that take
  an `error_weight`, available when every policy has a weighted `setup`;
  `basic_ik_runner::policy_statuses()`.
- `lie_failure::non_finite_input`, `analytical_failure::non_finite_input` and
  `analytical_failure::invalid_tolerance`.
- `length_tolerance`, `direction_tolerance` and `verification_tolerance`, with
  per-scalar defaults, and the `analytical_tolerances` bundle of them, one per gate;
  `default_tolerances()` on the four analytical solvers; `spatial_3r_solver::make`; `paden_kahan_1_direction`;
  `opw_6r_solver::default_orientation_tolerance`.
- `load_urdf_transform`, `chain_from_model`, `transform_from_model` and
  `build_transform`; `urdf_diagnostic`, `urdf_severity`,
  `urdf_load_result::diagnostics` and `claims`, `urdf_error::meios_code`,
  `load_options::description`; `urdf_failure` values `invalid_joint_limit` and
  `no_movable_joint`. `load_urdf` accepts xacro.
- Python: `load_urdf_transform`, `analytical.paden_kahan_1_direction`,
  `UrdfDiagnostic`, `UrdfSourceLocation`, `UrdfLoadResult.diagnostics`,
  `UrdfError.meios_code`, `IkConfig.characteristic_length`,
  `IkConfig.error_weight`, `IkResult.selection_metric`, `selection_objective` and
  `candidates_ranked`, `IkFailure.invalid_tolerance`,
  `AnalyticalStatus.invalid_tolerance`, the
  `orientation_tolerance` keyword on `analytical.solve_opw_6r` and
  `solve_unwrapped_opw_6r`, and every `UrdfFailure` value.
- `examples/nlopt_policy`: the NLopt SLSQP and BOBYQA policies as an example, under
  `cartan_examples`, enabled by `CARTAN_EXAMPLE_NLOPT_POLICY`.
- CMake options `CARTAN_WERROR`, `CARTAN_ENABLE_INSTALL`, `CARTAN_MEIOS_SOURCE_DIR`,
  `CARTAN_BUILD_PACKAGING_TESTS` and `CARTAN_BUILD_INSTANTIATION_TESTS`; benchmark
  options `CARTAN_STRICT_COMPARATORS`, `CARTAN_TRAC_IK_SOURCE_DIR` and
  `CARTAN_OPW_KINEMATICS_SOURCE_DIR`; presets `golden` and `release-sanitize`.

### Changed
- `forward_kinematics`, `forward_kinematics_matrix`, `space_jacobian`,
  `body_jacobian` and `end_effector_velocity` return
  `cartan::expected<T, chain_failure>` and refuse a joint vector of the wrong length
  or with a non-finite entry. Python raises `ValueError` for both.
- `joint_limits` is a class constructed through `make`, with read-only accessors
  `position_min()`, `position_max()`, `velocity_max()`, `effort_max()` and
  `acceleration_max()`. `contains` returns `std::optional<bool>`. In Python the
  constructor raises `ValueError` on invalid limits, `position_min` and
  `position_max` are read-only, and `contains` returns `None` for non-finite input.
- `static_chain` is constructed through `make`; its constructor is private. A
  tag/axis mismatch is refused in every build type, and the comparison is exact
  (either sign of the principal axis).
- `kinematic_chain` refuses non-finite axes, a non-finite home pose and zero joints.
- `screw_axis::revolute` and `screw_axis::prismatic` refuse a zero direction with
  `std::invalid_argument`.
- `detect_joint_kind` compares against an absolute tolerance of `1e-9`, and a
  prismatic axis with residual rotation beyond it classifies as `general`.
- Forward kinematics renormalizes the rotation of a chain longer than seven joints
  when it drifts; shorter chains keep their exact results.
- The Lie-group factories and `screw_axis::from_vector` return `non_finite_input`
  for NaN or infinite input; Python raises `ValueError`.
- `basic_ik_runner::setup()` refuses a wrong-length or non-finite seed or target,
  an invalid `characteristic_length`, and a policy that refuses its own setup. Before a successful setup, status is
  `not_initialized` and `error_norm()`, `current_q()`, `ik_error::last_q` and
  `last_error_norm` are NaN.
- The work budget is `convergence_criteria::max_total_work_units` on every path,
  including racing and `step()`/`step_n()`, and `ik_result::iterations` counts
  work units. `solve()` leaves `status()` terminal.
- `abort()` latches `ik_status::aborted` in every policy, `restart_wrapper` and the
  runner; a following `solve()` fails with `ik_failure::aborted`, and only
  `setup()` clears it.
- The IK policies, `restart_wrapper` and both runners refuse a negative tolerance,
  policy option or `error_weight` component as `invalid_tolerance`, and a NaN or
  infinite one as `non_finite_input`. Zero is accepted.
- `solve_policy` requires `status()`, matching scalar type and joint count, and a
  limits policy that fits the chain; a policy of your own has to provide them.
- `dls::condition_number()` and `dls::manipulability()` return `std::optional`,
  empty until an iteration has measured them.
- `lm`, `newton_raphson` and `lbfgsb` bill one work unit for the pass that detects
  convergence, and a seed that already meets the target converges at the first step.
- A failed solve reports the reason, configuration and residual of one attempt, and
  a single policy that ends at a joint limit fails with `joint_limit_violation`.
- A single-policy solve under a non-`speed` objective re-seeds from Halton points
  and spends its budget.
- `exhaustive_ik_runner` deduplicates and ranks by the joint distance
  `min_joint_distance` uses: unbounded revolute joints are measured the short way
  round, and prismatic displacement is divided by the characteristic length on a
  chain that also has revolute joints. Solutions are returned at the turn nearest
  the seed. Python `ExhaustiveIKRunner.solve` raises `ValueError` for input the
  runner refuses.
- `max_manipulability` and `max_isotropy` rank racing candidates on their measures.
- `ik_result::final_error_norm` and `basic_ik_runner::error_norm()` report the
  residual of the returned solution.
- A race that exhausts its budget reports the lowest-residual iterate as `last_q`.
- `restart_wrapper`'s weighted `setup` exists only when the inner policy has one.
- `builtin_lm::setup` no longer accepts a temporary chain.
- `projected_lm` applies its `error_weight`, and `newton_raphson` builds its normal
  matrix from the weighted error.
- `lm` and `projected_lm` evaluate every step with a positive predicted reduction,
  and `lbfgsb` judges curvature relative to the step, instead of comparing either
  with machine epsilon. `float` solves that stopped short of the default tolerance
  now converge, and `lm` reaches tolerances below `1e-8` in `double`.
- `newton_raphson` keeps its configuration and reports `stalled` when the line
  search accepts no step.
- Halton seeds for a half-bounded joint are anchored to its finite bound, and a fully
  unbounded joint is seeded around the caller's reference configuration. The window
  of an unbounded prismatic joint follows the chain's own length scale.
- `planar_2r_solver`, `spatial_3r_solver` and `pieper_6r_solver` are constructed
  through `make`, which refuses degenerate geometry; the public constructors and the
  deduction guides of all four analytical solvers are gone. `make` of all four takes
  an `analytical_tolerances` and refuses a zero or negative tolerance as
  `invalid_tolerance`.
- `analytical_error<Scalar>::workspace_distance` is `std::optional<Scalar>`; Python
  `error_metric` may be `None`.
- `paden_kahan_1`, `paden_kahan_2` and `paden_kahan_3` take a `length_tolerance`
  and refuse non-finite input and a non-unit axis.
- Analytical solvers verify candidates at their own tolerance. A target whose
  candidates all fail verification reports `verification_failed`; a folded
  equal-link planar 2R reports `singular_configuration`.
- URDF descriptions are read by meios instead of pugixml. `load_options` is no longer
  an aggregate. A description with no movable joint reports `no_movable_joint`,
  invalid limits report `invalid_joint_limit`, and a link with several fixed leaves
  that are not `{parent}_sc` wrappers reports `branched_kinematic_tree`.
- The installed package config finds meios instead of pugixml when built with URDF.
  Install rules default on only for a top-level build that does not fetch its
  dependencies. Warning flags apply to cartan's own targets only.

### Removed
- `ik_objective::min_distance`, `ik_failure::unreachable`,
  `solver_options::max_total_iterations`, `ik_error::condition_number`,
  `ik_error::near_singular`, `error_weight::weighted_angular_norm`,
  `error_weight::weighted_linear_norm`, `static_chain::axes_match_tags` and
  `pieper_6r_solver::default_position_tolerance`.
- Python `IkObjective.min_distance`, `IkFailure.unreachable`,
  `IkConfig.max_total_iterations`, `IkResult.condition_number` and
  `IkResult.near_singular`.
- `cartan/urdf/parser.h` and `parse_urdf_file`.
- `nlopt_slsqp`, `nlopt_bobyqa`, the `cartan::nlopt` target, `CARTAN_HAS_NLOPT` and
  `CARTAN_BUILD_NLOPT`.
- The argmin-backed policies: `argmin_slsqp` and its aliases `argmin_slsqp_fast` and
  `argmin_slsqp_nlopt_compat`, `argmin_lm`, `argmin_lbfgsb`, `argmin_bobyqa`,
  `argmin_projected_gn`, `argmin_projected_gradient_gn`, `nw_sqp`, `filter_nw_sqp`,
  `filter_slsqp`, `augmented_lagrangian`, `cmaes`, `mma` and `gcmma`, with
  `CARTAN_BUILD_ARGMIN` and `CARTAN_ARGMIN_SOURCE_DIR`.
- `ik_termination_reason` and `ik_error::termination_reason`.
- Python `solve_ik_argmin_slsqp`, `solve_ik_argmin_lm`, `solve_ik_argmin_lbfgsb`,
  `has_argmin`, `IkTerminationReason` and `IkResult.termination_reason`.

## [0.4.2] - 2026-07-11

### Added
- `cartan-bindings` on PyPI: `pip install cartan-bindings` now resolves binary
  wheels for CPython 3.10 through 3.14 on Linux (x86_64 and aarch64, glibc 2.28
  and newer), macOS (arm64 and x86_64) and Windows (x64), alongside a source
  distribution. The import package remains `cartan`. Development builds are
  published to TestPyPI.
- Ortho-parallel spherical-wrist closed-form 6R solver covering the OPW geometry
  class, with a compile-time verification policy, construction-time geometry
  validation, a pinned wrist-fold threshold, and Python bindings beside the
  existing analytical solvers.
- `unwrapped_solver`, a composable post-filter over any analytical solver that
  reports joint-range admissibility through `range_status` and
  `unwrapped_result`, built on a reference-aware per-angle unwrap primitive.
- `closest_to_seed`, a public branch selector over an analytical solution set
  that carries the joint-range verdict through to the branch it picks.
- Closed-form planar 2R solution for bent-home geometries.
- Python tutorial documentation mirroring the C++ tutorials.
- ESP32 examples running forward kinematics, a Paden-Kahan subproblem and a
  float-precision IK solve on-device, plus an on-device IK timing bench over the
  native solvers.
- Closed-form IK cross-check benchmarks against `opw_kinematics`, IKFast and
  ik-geo.
- A README statement of cartan's forward- and inverse-kinematics scope and its
  non-goals.

### Changed
- The analytical solvers expose their kinematic chain by const reference.
- The ABB IRB 120 chain factory is reconciled to a spherical wrist.
- Benchmark builds are gated behind `CARTAN_BUILD_BENCHMARKS` and degrade
  gracefully when a comparison dependency is absent, rather than failing the
  configure step.
- Documentation C++ snippets are compiled against the real headers in continuous
  integration, so a documented call that no longer exists fails the build.
- `[[nodiscard]]` no longer appears anywhere in the public headers.

### Fixed
- IK error diagnostics defaulted to a plausible-looking value when no error had
  been computed, so an unpopulated diagnostic was indistinguishable from a
  measured one; they now default to a not-a-number poison.
- URDF numeric triples were parsed, and bound numbers formatted, under the
  active C locale, which could segfault NumPy; both paths are now
  locale-independent, and the URDF parse no longer depends on an
  availability-gated `from_chars` overload.
- The damped-least-squares working iterate was left uninitialized in
  size-optimized builds.
- Per-attempt iteration caps did not match the solver options' integer width,
  and the analytical result array was sized with a mismatched type.
- The generic Jacobian overloads were ambiguous to MSVC.
- Windows builds lost `/EHsc`, and exception availability was detected from a
  compiler name rather than from `_CPPUNWIND`.
- The ESP-IDF component manifest declared its dependencies through the wrong
  field, and the embedded builds had no path to Eigen.

## [0.4.1] - 2026-07-06

### Added
- Apache License 2.0 stamped at repo root; `CONTRIBUTING.md` covering issue
  filing, PR workflow, build/test instructions, coding conventions, commit
  message format, and the project's branching model.
- `cartan::version()`, `cartan::version_major()`, `cartan::version_minor()`,
  `cartan::version_patch()` runtime accessors in `cartan/version.h`, plus
  `CARTAN_VERSION_{MAJOR,MINOR,PATCH,STRING}` compile-time macros generated
  from the CMake project version.
- URDF loading module (`cartan-urdf`) — a pugixml-based URDF parser that builds
  product-of-exponentials kinematic chains, exposed through the `<cartan/urdf.h>`
  umbrella header. Gated behind `CARTAN_BUILD_URDF` (OFF by default).
- Python bindings (`cartan._core`) built with nanobind and packaged via
  scikit-build-core, exposing the `cartan` and `cartan.analytical` submodules.
  Gated behind `CARTAN_BUILD_PYTHON`.
- Embedded packaging — an `idf_component.yml` ESP-IDF component manifest at the
  repository root that declares its Eigen dependency and registers cartan's three
  public include trees, so `idf.py add-dependency "skrede/cartan"` yields a
  component that builds out of the box. A compile-only ESP32 smoke scaffold checks
  the public headers build under the Espressif xtensa and riscv32 toolchains, with
  the exceptions-disabled embedded build and the cross-compile toolchain enforced
  in continuous integration.
- Install/export layer — `find_package(cartan CONFIG REQUIRED)` now works: a
  full export set (`cartan::cartan` alongside the per-module targets), installed
  public headers, and generated `cartanConfig.cmake` / `cartanConfigVersion.cmake`
  files that re-discover Eigen3 (and pugixml for URDF-inclusive installs) through
  `find_dependency`. The interface targets declare a `cxx_std_20` compile feature,
  so a consumer building against an older standard receives a clear requirement
  error instead of a wall of header diagnostics.
- This `CHANGELOG.md` covering the 0.1.0 through 0.4.1 history.

### Changed
- Language baseline relaxed from C++23 to C++20, making C++20 the stated
  requirement across the README badge, `docs/getting-started.md`,
  `CONTRIBUTING.md`, and the package metadata. The one C++23 dependency,
  `std::expected`, is covered by an in-tree `<cartan/expected.h>` polyfill
  (`cartan::expected`), so the public headers compile on the exceptions-off
  embedded GCC backends that do not yet ship the C++23 standard library.
- README license badge and footer corrected from MIT to Apache 2.0 (the
  `LICENSE` file at repo root has always carried Apache 2.0 text; the badge
  and footer were the inconsistency).
- CMake `project(cartan VERSION ...)` is now the single source of the library
  version at `0.4.1`, with explicit `LANGUAGES CXX`. `cartan-lie` installs the
  generated `cartan/version.h` header so `find_package(cartan)` consumers can
  include it alongside the rest of the public API.
- The shared iterative-solver stall detection now keeps its recent-error window
  in a fixed-capacity ring buffer instead of a heap-backed growable container,
  removing per-iteration heap churn from the stall and divergence check. The
  retained window, and the stall and divergence decisions derived from it, are
  numerically identical to the previous unbounded history.
- `projected_lm` is now allocation-free per step on fixed-size chains: its
  active-set LDLT solve runs over max-size-fixed temporaries, so the documented
  steady-state IK path performs no heap allocation. This is a storage refactor
  only; solver outputs are bit-for-bit identical to the previous heap-backed
  implementation, and a host test proves the steady-state step loop allocates
  no heap using both an Eigen no-malloc trap and a global new/delete counter.

### Fixed
- Prismatic joint axis sign was dropped in the fast-path forward-kinematics and
  Jacobian specializations, so forward kinematics was off by `2q` for
  negative-axis prismatic joints; several latent dynamic-chain FK/Jacobian
  defects on the same path were closed alongside it.
- The thin-SVD null-space projection was wrong for dynamic redundant chains, and
  the low-discrepancy restart-seed generator read out of bounds above ten joints.
- The URDF loader is hardened against kinematic cycles and malformed or untrusted
  input instead of walking them unbounded.
- Screw-pitch parameterization was corrected for non-unit twists, matching the
  standard product-of-exponentials pitch convention.
- Analytical 6R solution output hygiene (angle wrapping, duplicate removal, and
  anti-parallel outer-wrist sign selection), plus construction-time geometry
  validation and an explicit shoulder-singularity error channel for the
  closed-form solvers.
- The first Paden-Kahan subproblem returned a not-a-number inside a success
  result when the query point lay on the rotation axis; it now reports the
  degenerate case through the error channel instead.
- Kinematic-chain axis access is now bounds-checked and chain sizes are validated
  at runtime, turning previously out-of-range access into a reported error.
- The compile-only ESP32 smoke invoked the first Paden-Kahan subproblem with the
  wrong arity and never actually built; it now calls the four-argument overload
  with a solvable rotation and compiles under the embedded toolchain.

### Removed
- The Arduino `library.properties` manifest, which advertised a `src/` source
  layout the header-only repository does not provide.

## [0.3.0] - 2026-05-13

### Added
- Stream A: per-policy algorithmic-work-unit accounting on `solve_concept`.
  Every iterative solver implements
  `step(chain, int N) -> step_result<Scalar>{ ik_status status; step_metrics{ int units_consumed; Scalar error_norm; } metrics; }`.
  The runner asks each solver for up to N units of work per cycle; the solver
  returns the actual units consumed. Wrapper-style restarts
  (`restart_wrapper`, `projected_lm`'s baked-in restart) charge zero for the
  restart event; only the underlying iterations bill.
- `cartan::ik::step_one(s, chain)` free helper as the ergonomic one-unit shim.
- Stream B: head-to-head closed-form vs iterative IK bench matrix on
  `(planar 2R, spatial 3R, ABB IRB120, KR6 R900)` with wall + accuracy +
  workspace-coverage cells. New `closest_to_seed` multi-solution selection
  wrapper over `analytical_result::solutions` gives apples-to-apples
  comparison vs seed-deterministic iterative solvers.
- Synthetic planar 2R (`l1=0.5`, `l2=0.4`) and spatial 3R (ZYZ, link offsets
  `0.5 / 0.3`) fixtures in `profiling/chain_factories.h` as paired
  `static_chain` / `kinematic_chain` factories.
- Per-family `*_total_units` bench-cell budget constants in
  `ik_comparison_pinocchio_benchmarks.cpp` with empirical-basis rationale
  comments.
- `tests/unit/solver_unit_count_test.cpp` regression test fan-out across the
  in-tree iterative solver types.

### Changed
- `convergence_criteria<Scalar>` split its single `max_iterations` field into
  `max_iterations_per_attempt{100}` (bounds a single solver attempt) and
  `max_total_work_units{200}` (bounds the runner-level total budget across
  restart attempts).
- `basic_ik_runner::solve()` cap is now literal — the previous `*2` slack
  factor is gone. Callers wanting restart slack set `max_total_work_units`
  higher explicitly.
- LM-family bench cells locked at `lm_family_total_units = 800` after a
  saturation-ladder walk (`lm=400/800/1600/3200`; saturation reached at 800,
  with `lm=1600` and `lm=3200` bit-identical cell-by-cell). +6.90 pp net
  Success_pct across the 36-cell LM gate vs the v0.2.0 baseline.

### Fixed
- `basic_ik_runner::solve()` infinite-loop guard when an inner solver returns
  `{units=0, status=converged}` on `min_distance`-objective restart.

### Notes
- The v0.3.0 runner-budget refactor moves cells off their baseline in a way no
  single per-family budget value can undo cell-by-cell: 5 `builtin_lm_restart`
  cells saturate at 100% (worst `ur3e_builtin_lm_restart` at +4.30 pp above the
  pre-refactor truncated baseline). The gate criterion is revised from
  cell-by-cell `±0.20 pp` to net-SR-non-regression with a per-cell `-1.00 pp`
  floor.

## [0.2.1] - 2026-04-13

### Added
- `cartan::ik::` namespace with structured directory hierarchy (`solver/`,
  `wrapper/`, `concepts/`, `policy/`). Suffix-free type names
  (`cartan::ik::lm`, `cartan::ik::projected_lm`, `cartan::ik::lbfgsb`, ...).
- `builtin_*`-prefixed implementations with short-alias defaults.
- Convenience headers `<cartan/serial/ik.h>` and `<cartan/serial/fk.h>`.
- `exhaustive_ik_runner` with FK validation, joint-space dedup, and three
  ranking strategies.

## [0.2.0] - 2026-04-03

### Added
- Module rename: `cartan-kinematics` → `cartan-serial-chain` with a unified
  chain concept.
- `static_chain<Scalar, Joints...>` with compile-time joint types alongside
  the existing `kinematic_chain<Scalar, N>` runtime form.
- FK / Jacobian / IK solver generalization over the chain concept; both chain
  types satisfy a unified concept and share the entire IK stack.
- Specialized FK and Jacobian for `static_chain` that exploit compile-time
  axis knowledge for measurable speedup.
- Analytical IK module `cartan-analytical` with closed-form solvers: planar
  2R, spatial 3R, 6R Pieper (spherical-wrist), plus Paden-Kahan subproblems
  SP1/SP2/SP3 as building blocks. Multi-solution output via
  `analytical_result<Scalar, N, MaxSolutions>`.

### Changed
- `liepp` → `Cartan` rename across all code, CMake, docs, and tests.
- Performance: fixed-size Eigen on hot paths; Lie algebra inner-loop tuning.

## [0.1.3] - 2026-03-31

### Added
- Variadic `basic_ik_solver<Policies...>` with cooperative racing replacing
  all scheduler types (`RacingScheduler`, `FallbackScheduler` deleted; one
  composable type via CTAD).
- Factory functions with builder-pattern materialization.
- Physical library split: `cartan-lie` (19 headers) and `cartan-kinematics`
  (35 headers, later renamed `cartan-serial-chain`) with three CMake
  INTERFACE targets and module umbrella headers.

### Changed
- Template arg reorder to `<Scalar, N>` across all 23 IK headers (enables
  CTAD).
- `_stepper` → `_solve_policy` rename with CTAD deduction guides.
- Function decomposition: `projected_lm`, `lbfgsb`, and `lm` step() methods
  decomposed from 105-192 lines down to 47-75 lines via named algorithmic
  sub-functions. ~350 lines of shared detail extracted into
  `cartan/serial/ik/detail/`.

## [0.1.2] - 2026-03-29

### Added
- SE(3) left Jacobian with Taylor-stable Q matrix.
- Analytical IK gradient via right-trivialized log differential.
- Projected Levenberg-Marquardt with active-set box projection and dogleg
  trust-region.
- L-BFGS-B with generalized Cauchy point active-set identification and Armijo
  line search.
- Restart wrapper with Halton low-discrepancy seed generator and Beeson-Ames
  joint wrapping; warm-start lambda preservation across restarts.
- SLSQP and Newton-Raphson solvers.
- Full matrix IK benchmark: 9 robots × 14 solvers proves Restart+LM matches
  TRAC-IK at 4-8× speed.

### Changed
- `sqp_stepper` renamed to `bobyqa_stepper` (derivative-free BOBYQA) with
  deprecated alias; new `slsqp_stepper` wrapping NLopt LD_SLSQP with
  analytical gradient via SE(3) log Jacobian.

## [0.1.1] - 2026-03-28

### Added
- Full project rename: spatialpp → liepp (predecessor of the later
  liepp → Cartan rename in v0.2.0).
- Convention cleanup across 76 files: `HPP_GUARD_` header guards (no
  `#pragma once`), include ordering, brace style.
- DOF sweep tests covering 1-7 × {double, float} × {fixed, dynamic} chain
  types with 8 robot chain geometries.
- Complete LaTeX background pages for SO(2), SE(2), SO(3), SE(3), PoE
  kinematics, space/body Jacobians, IK methods (DLS/LM/SQP), null-space
  projection, and frame tags.
- Benchmark infrastructure: 21 Lie group, 5 FK, 10 Jacobian, 13 IK
  benchmarks; head-to-head vs TRAC-IK across 9 robots.

### Fixed
- `lm_stepper<dynamic, float>` Eigen `MatrixXd`-hardcoding bug caught by the
  DOF sweep tests.

## [0.1.0] - 2026-03-27

### Added
- Lie group primitives (SO(2), SE(2), SO(3), SE(3)) with singularity-safe
  exp/log and property-based tests.
- Quaternion-based SO(3) with `atan2` log map (avoids θ ≈ π singularity
  branch).
- SE(3) with left Jacobian-based exp/log and 6×6 adjoint, validated by
  RapidCheck property tests.
- Compile-time frame-tagged wrappers (`transform<From, To>`,
  `rotation<From, To>`, twist, wrench) with structural template matching and
  zero runtime overhead.
- PoE-based kinematic chain with screw axis factories, joint limits, and
  fixed/dynamic storage via the `storage_selector` trait.
- Forward kinematics with intermediate caching; fixed-N unrolled fold for
  1-7 DOF; dynamic runtime loop.
- Space and body Jacobians with compile-time unrolling (N=1-7) and
  finite-difference validation within `1e-6`.
- DLS and LM IK steppers with the `ik_stepper` concept, SVD-based adaptive
  damping, Nielsen lambda update, and separate angular/linear convergence.
- Policy-based IK solver template with clamp/null-space limit enforcement,
  NLopt SQP stepper, and `ik_objective`-driven secondary optimization.
- Racing and fallback schedulers with tick policies for cooperative
  multi-solver IK.
- CMake project skeleton (originally C++23, later relaxed to a C++20 baseline
  in 0.4.1), Eigen INTERFACE target, NLopt optional backend, seven presets.
- CI pipeline with GCC-14 / Clang-18 matrix, ASan + UBSan + MSan sanitizer
  jobs, clang-tidy adapted for spatialpp headers.
