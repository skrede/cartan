# ik

Headers under `cartan/serial/ik/` (sublib `cartan-serial-chain`). Iterative IK
solvers, runners, status / result types, and convergence criteria all live in
the `cartan::` namespace. Link with `cartan::serial_chain`
(or the convenience target `cartan::cartan`). The umbrella header
`<cartan/serial/ik.h>` includes the runner, every solver, the wrappers, the
limits / weight policies, and the type aliases / builders.

Policy-based iterative IK with the work-unit accounting contract:
`step(chain, int N) -> step_result<Scalar>`. The runner asks each solver for
up to `N` algorithmic work units and accumulates the returned
`units_consumed` against `convergence_criteria::max_total_work_units`. Single
policy yields direct solve; two or more policies yield cooperative
round-robin racing. `restart_wrapper` adds an outer Halton-seed restart loop
on stall. `exhaustive_ik_runner` enumerates all valid solutions via
multi-start.

See [IK Methods](../background/ik-methods.md) | [IK Composition Guide](../guides/ik-composition.md) | [Analytical IK](analytical.md)

## Headers

| Form | Header |
|------|--------|
| All IK | `#include <cartan/serial/ik.h>` |
| `cartan::basic_ik_runner` | `#include <cartan/serial/ik/basic_ik_runner.h>` |
| `cartan::convergence_criteria`, `cartan::ik_status`, `cartan::ik_failure`, `cartan::ik_objective`, `cartan::step_metrics`, `cartan::step_result`, `cartan::solver_options` | `#include <cartan/serial/ik/ik_status.h>` |
| `cartan::ik_result`, `cartan::ik_error` | `#include <cartan/serial/ik/ik_result.h>` |
| `cartan::condition_number`, `manipulability`, `isotropy`, `is_near_singular` | `#include <cartan/serial/fk/singularity_analysis.h>` |
| `cartan::singular_values` | `#include <cartan/serial/fk/singular_spectrum.h>` |
| `cartan::singularity_failure` | `#include <cartan/serial/fk/singularity_failure.h>` |
| `cartan::solve_policy` and `cartan::limit_enforcement_policy` concepts, `cartan::step_one` | `#include <cartan/serial/ik/concepts/solve_concept.h>` |
| `cartan::no_limits`, `cartan::clamp_limits`, `cartan::null_space_limits` | `#include <cartan/serial/ik/policy/limits_policy.h>` |
| `cartan::error_weight` | `#include <cartan/serial/ik/policy/error_weight.h>` |
| `cartan::lm` (alias for `builtin_lm`) | `#include <cartan/serial/ik/solver/lm.h>` |
| `cartan::lbfgsb` (alias for `builtin_lbfgsb`) | `#include <cartan/serial/ik/solver/lbfgsb.h>` |
| `cartan::projected_lm`, `cartan::dls`, `cartan::newton_raphson` | `#include <cartan/serial/ik/solver/{projected_lm,dls,newton_raphson}.h>` |
| NLopt-backed: `cartan_examples::nlopt_slsqp`, `cartan_examples::nlopt_bobyqa` | carried as a solve-policy example, not library surface: see `examples/nlopt_policy/` |
| `cartan::restart_wrapper` | `#include <cartan/serial/ik/wrapper/restart_wrapper.h>` |
| `cartan::exhaustive_ik_runner`, `cartan::exhaustive_options`, `cartan::exhaustive_result`, `cartan::ranking_strategy` | `#include <cartan/serial/ik/solver/exhaustive_ik_runner.h>` |
| `cartan::verify_solution`, `cartan::filter_valid_solutions` | `#include <cartan/serial/ik/ik_validation.h>` |
| Type aliases + builders: `speed_ik_runner`, `robust_ik_runner`, `dual_ik_runner`, `make_solver`, `make_speed_ik_runner`, `make_robust_ik_runner`, `make_dual_ik_runner` | `#include <cartan/serial/ik/solvers.h>` |

## Quick Start

Minimal working example on a 3-DOF planar arm using the LM policy. This is a
fragment, not a program, so it has nowhere to return a failure to and unwraps
`joint_limits::make` and `forward_kinematics` with `.value()`. That accessor
throws `bad_expected_access` carrying the failure, or fail-stops on the
exceptions-off targets cartan supports — either way it is not the form to copy.
Branch on the result and report through `cartan::message` instead, as the
complete example in the
[IK composition guide](../guides/ik-composition.md#complete-example) does.

<!-- cartan:unbuilt kind=illustration reason="carries its own include directives above the statements, which a fragment wrapper cannot host inside a function" -->
```cpp
#include <cartan/serial_chain.h>
#include <iostream>
#include <numbers>

cartan::vector3<double> z{0, 0, 1};
auto s1 = cartan::screw_axis<double>::revolute(z, {0, 0, 0});
auto s2 = cartan::screw_axis<double>::revolute(z, {1, 0, 0});
auto s3 = cartan::screw_axis<double>::revolute(z, {2, 0, 0});
auto home = cartan::se3<double>(cartan::so3<double>::identity(), {3, 0, 0});
auto lim = cartan::joint_limits<double>::make(-std::numbers::pi, std::numbers::pi).value();
cartan::kinematic_chain<double, 3> chain(home, {s1, s2, s3}, {lim, lim, lim});

Eigen::Vector3d q_known{0.3, -0.5, 0.2};
auto target = cartan::forward_kinematics(chain, q_known).value().end_effector;

Eigen::Vector3d q0{0.0, 0.0, 0.0};
cartan::convergence_criteria<double> criteria{1e-6, 1e-6, 100, 200};

cartan::basic_ik_runner<cartan::lm<cartan::kinematic_chain<double, 3>>> solver;
solver.setup(chain, target, q0, criteria);
auto result = solver.solve();

if (result.has_value())
{
    std::cout << "Solution: " << result.value().solution.position.transpose() << "\n";
}
```

`setup()` initializes the solver state with chain, target, seed, and
convergence criteria. `solve()` drives the runner loop, asking the inner
policy for `max_total_work_units` total units of work and stopping at
convergence, divergence, or the work-unit cap. `result.has_value()`
distinguishes success (`ik_result` payload) from failure (`ik_error`
payload).

## basic_ik_runner

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename... Policies>
    requires (sizeof...(Policies) >= 1)
          && (cartan::solve_policy<Policies> && ...)
class basic_ik_runner;
```

Variadic policy-based IK runner. With a single policy, the policy's first
terminal status is the answer under `speed`; under any other objective the
runner starts the policy again until the budget is spent and returns the best
candidate, as described under [`solve`](#solve). With two or more policies,
provides cooperative round-robin racing: each `step()` ticks all active
policies once; converged policies are parked and the runner selects the
best result based on the configured objective.

All policies must agree on `chain_type`, `scalar_type`, and `joints`
(enforced by `static_assert`). Scalar and joint count are deduced from
the first policy.

### setup

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Derived>
void setup(
    const chain_type& chain,
    const se3<scalar_type>& target,
    const Eigen::MatrixBase<Derived>& q0,
    const convergence_criteria<scalar_type>& criteria,
    const solver_options<scalar_type>& options = {});

template <typename Derived>
void setup(
    const chain_type& chain,
    const se3<scalar_type>& target,
    const Eigen::MatrixBase<Derived>& q0,
    const convergence_criteria<scalar_type>& criteria,
    const solver_options<scalar_type>& options,
    const error_weight<scalar_type>& weight)
    requires (cartan::detail::weighted_setup_policy<Policies, chain_type> && ...);
```

Initialize with chain, target pose, seed configuration, convergence
criteria, and optional racing options. For multi-policy runners, the
first policy receives the user's `q0`; remaining policies receive
deterministic Halton seeds within joint limits.

The second overload also takes an [`error_weight`](#error_weight), after the
options, so a caller without options writes `{}` for them. Every policy applies the
weight, in its first start and in every later one the runner makes. Of cartan's own
policies, `newton_raphson`, `lbfgsb`, `projected_lm` and a `restart_wrapper` around one
of them accept a weight. On a runner that holds a policy without a weighted `setup()`,
such as `lm` or `dls`, alone or in a race, the call does not compile. A malformed
weight is refused before any policy is set up. A later `setup()` without a weight uses
the unit weight again.

### step

<!-- cartan:unbuilt kind=declaration -->
```cpp
ik_status step();
```

Execute one solver step. For single-policy: drives the inner policy for
one algorithmic work unit. For multi-policy: one round-robin across all
active (non-parked) policies.

### step_n

<!-- cartan:unbuilt kind=declaration -->
```cpp
ik_status step_n(int n);
```

Execute `n` round-robin rounds, stopping early on terminal status.

### solve

<!-- cartan:unbuilt kind=declaration -->
```cpp
cartan::expected<ik_result<scalar_type, joints>, ik_error<scalar_type, joints>>
solve();
```

Convenience method: drives the runner until the solve ends. `step()`, `step_n()`
and `solve()` share one charging path, so all three accumulate `units_consumed`
against `convergence_criteria::max_total_work_units`, stop once it is spent, and
latch a terminal status before returning. A multi-policy round-robin tick is
atomic and bills the sum of its policies' units, so the last tick can carry the
accumulator past the cap by at most one unit per still-active policy.

The three entry points give one answer under every objective: a runner stepped
until it no longer reads `running` holds the same configuration, metric, status,
residual and unit count, bit for bit, as one that was solved.

When a solve with a single policy ends depends on the objective:

- Under `speed` the policy's first terminal status ends it, converged or failed.
- Under every other objective the policy starts again from a fresh Halton seed after
  each convergence, and after each start that ended `stalled`, `diverged`,
  `iteration_limit` or `joint_limit_hit`, until the budget is spent. An abort or a
  refused setup ends the solve at once, because no other seed would change it, and
  so does a start that bills no work. When a later start is refused after an earlier
  one has converged, the solve returns the best candidate; without a candidate it
  reports the refusal.

With a single policy every start has seeds of its own, also where the policy restarts
itself: `projected_lm` and `restart_wrapper` continue the sequence behind the seeds the
earlier starts used, so a larger budget buys new attempts. `setup()` begins the sequence
anew.

### Query methods

<!-- cartan:unbuilt kind=declaration -->
```cpp
bool converged() const;
scalar_type error_norm() const;
int iterations() const;
const position_type& current_q() const;
ik_status status() const;
std::array<ik_status, sizeof...(Policies)> policy_statuses() const;
void abort();
```

Once a solve has ended, `status()` names the same reason as `ik_error::reason`.

`policy_statuses()` holds each policy's own status, in the order the policies were
given, and allocates nothing. A policy that a race stopped early still reads
`running`, and a single policy that starts again reads the status of its latest
start. While the runner's own refusal stands, and before the first `setup()`, no
policy has been configured and every entry reads the runner's status.

`setup()` also reads the status of every policy it has configured. If one refused
its setup, the runner latches the first refusal in that order, and no policy is
stepped, so another policy that would have converged at once cannot hide it.

What `current_q()` returns depends on the state of the solve:

- While it runs: the seed, or the best candidate so far where a single policy
  searches on under a non-`speed` objective.
- After success: the returned configuration, under every objective.
- After a failure or an abort: `ik_error::last_q`.
- After a refused setup, and before the first `setup()`: NaN.

`abort()` is terminal for the solve it interrupts. It latches `aborted`, every
policy observes that at its next step boundary and consumes no further work, and
a `solve()` afterwards fails with `ik_failure::aborted`. To run again, call
`setup()` afresh — that is what clears the abort; there is no resume. `last_q`
is then the best candidate that had converged, or, if none had, the configuration
with the lowest residual among the finished and the running attempts.

`abort()` acts only on a solve that is running. On a runner that has already
converged, given up, or had its `setup()` refused it does nothing: there is no
solve to interrupt, and latching would replace a result, or the reason a search
actually stopped, with a claim that the caller stopped it. A refused setup also
still holds the arguments that were rejected and no configured policy behind
them, so clearing that latch would let the next `solve()` run against nothing.

`error_norm()` and `current_q()` report NaN on a runner whose `setup()` was
refused, and on one that was never set up. No iteration ran, so neither was
measured; a policy that `setup()` never configured holds a zero residual and a
zero iterate, which read as a converged solve at the home configuration.

Once a candidate has been accepted, `error_norm()` is that candidate's residual
and agrees with the `final_error_norm` a `solve()` returns. Before then it is
the live policy's, which is what a caller stepping the solve is watching. After a
failure or an abort it equals `ik_error::last_error_norm`.

### Thread safety

Different runner instances may operate concurrently on the same
`const chain`. A single runner instance must not be used from multiple
threads without synchronization.

### Aliases

Defined in `<cartan/serial/ik/solvers.h>`:

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain>
using speed_ik_runner = cartan::restart_wrapper<Chain,
    cartan::projected_lm<Chain, no_limits>, no_limits>;

template <chain Chain>
using robust_ik_runner = cartan::restart_wrapper<Chain,
    cartan::builtin_lbfgsb<Chain, no_limits>, no_limits>;

template <chain Chain>
using dual_ik_runner = basic_ik_runner<
    speed_ik_runner<Chain>, robust_ik_runner<Chain>>;
```

`speed_ik_runner` wraps `projected_lm` in a restart loop for fast
per-iteration convergence with multi-start fallback. `robust_ik_runner`
wraps L-BFGS-B for robust convergence on stiff problems. `dual_ik_runner`
races the two via `basic_ik_runner`.

### Builders

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain> auto make_solver();
template <chain Chain> auto make_speed_ik_runner();
template <chain Chain> auto make_robust_ik_runner();
template <chain Chain> auto make_dual_ik_runner();
```

Preset builders return a builder type with `.build()` as the
materialization point. The composable `make_solver` accepts chained
`.policy(p)` calls and produces a `basic_ik_runner` of the accumulated
policies:

<!-- cartan:unbuilt kind=sketch reason="names a chain type the page never defines, so it shows the builder's shape" -->
```cpp
auto solver = cartan::make_solver<MyChain>()
    .policy(cartan::lm<MyChain>{})
    .policy(cartan::dls<MyChain>{})
    .build();
```

## solve_policy concept

<!-- cartan:unbuilt kind=declaration -->
```cpp
namespace cartan {

template <typename P, typename Chain>
concept limit_enforcement_policy = chain<Chain> && requires(
    typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type& q,
    const Chain& c)
{
    P::template enforce<Chain>(q, c.limits());
};

template <typename S>
concept solve_policy = requires
{
    typename S::chain_type;
    typename S::scalar_type;
    typename S::limits_type;
    { S::joints } -> std::convertible_to<int>;
} && chain<typename S::chain_type>
  && std::same_as<typename S::scalar_type, typename S::chain_type::scalar_type>
  && (S::joints == S::chain_type::joints)
  && limit_enforcement_policy<typename S::limits_type, typename S::chain_type>
  && requires(
    S& s,
    const typename S::chain_type& chain,
    const se3<typename S::scalar_type>& target,
    const typename joint_state<typename S::scalar_type, S::joints>::position_type& q0,
    const convergence_criteria<typename S::scalar_type>& criteria)
{
    { s.setup(chain, target, q0, criteria) };
    { s.step(chain, int{}) } -> std::same_as<step_result<typename S::scalar_type>>;
    { s.converged() } -> std::convertible_to<bool>;
    { s.solution() } -> std::convertible_to<
        typename joint_state<typename S::scalar_type, S::joints>::position_type>;
    { s.error_norm() } -> std::convertible_to<typename S::scalar_type>;
    { s.iterations() } -> std::convertible_to<int>;
    { s.status() } -> std::convertible_to<ik_status>;
    { s.abort() };
};

}
```

A conforming policy exposes `chain_type`, `scalar_type`, `joints`, and
`limits_type`, and they must agree with each other: `chain_type` satisfies
`chain`, `scalar_type` is the chain's scalar type, `joints` equals the chain's
`joints`, and `limits_type` satisfies `limit_enforcement_policy` over the chain,
that is, `limits_type::enforce<chain_type>(q, chain.limits())` accepts the
chain's joint position by lvalue. `no_limits`, `clamp_limits` and
`null_space_limits` all do. A policy that disagrees with its chain is rejected
by the concept instead of failing inside the runner. The `step(chain, int N) -> step_result<Scalar>` method drives
the solver for up to `N` algorithmic work units forward and returns the
status plus the metrics (`units_consumed`, `error_norm`). The runner
accumulates `units_consumed` against `convergence_criteria::max_total_work_units`.

`status()` reports the refusal latched by `setup()`, `running` while work
remains, and otherwise the terminal status of the attempt that `solution()`
describes.

### step_one helper

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename S>
    requires cartan::solve_policy<S>
auto step_one(S& s, const typename S::chain_type& chain);
```

Ergonomic single-unit helper. Drives the solver for one algorithmic-work
unit. Primary callers are enumeration drivers (e.g.
`exhaustive_ik_runner`), tests, and debug observers that want
step-by-step visibility into solver progress.

## convergence_criteria

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double>
struct convergence_criteria
{
    Scalar position_tol{detail::default_position_tol_v<Scalar>};
    Scalar orientation_tol{detail::default_orientation_tol_v<Scalar>};
    int max_iterations_per_attempt{100};
    int max_total_work_units{200};
};
```

Separate position (linear) and orientation (angular) tolerances per
Lynch & Park, Modern Robotics, Section 6.2.2, p. 228. Both tolerances default to `1e-6` for
`double` and `1e-4` for `float`.

- `position_tol` — pose-error position tolerance.
- `orientation_tol` — pose-error orientation tolerance.
- `max_iterations_per_attempt` — bounds a single solver attempt. The
  per-attempt cap consulted by every solver's internal iteration counter
  and by self-restarting solvers as the per-attempt budget before
  triggering a restart.
- `max_total_work_units` — bounds the runner-level total budget,
  measured in algorithmic work units (1 unit = one major iteration of
  the solver's design). The runner accumulates
  `step_result::metrics.units_consumed` against this cap. Internal
  restarts charge zero units beyond the failing inner attempt that
  triggered them. A single-policy runner honors the cap exactly; a racing
  round-robin tick is atomic and can carry the accumulator past it by at most
  one unit per still-active policy.

The tolerances are validated at `setup()`, which is their first use, rather than
at construction: `convergence_criteria` and every policy's `options` stay
aggregates, so nothing runs when one is built. A NaN or infinite tolerance is
refused as `non_finite_input` and a negative one as `invalid_tolerance`; the
finiteness test runs first, so a set holding both defects reports the non-finite
one. Zero is legal. The convergence test is a strict less-than, so a zero
tolerance is never met and the solve runs until its budget or its policy's stall
rule ends it. `basic_ik_runner`, every native policy, `restart_wrapper` and
`exhaustive_ik_runner` apply the same rule, and each native policy applies it to
its own floating-point options as well (listed under [Solvers](#solvers)).

## Status and Result Types

### ik_status

<!-- cartan:unbuilt kind=declaration -->
```cpp
enum class ik_status
{
    running,
    converged,
    diverged,
    stalled,
    joint_limit_hit,
    iteration_limit,
    aborted,
    not_initialized,
    dimension_mismatch,
    non_finite_input,
    unsupported_configuration,
    invalid_tolerance
};

constexpr const char* message(ik_status status);
```

Stepper-level control flow signal returned by `step()` calls.

The values from `not_initialized` onward are terminal before any iteration
runs. Every solve policy starts
in `not_initialized`, so stepping one that was never set up performs no iteration
and consumes no work units instead of reading a default-constructed joint
vector, and every policy's work loop refuses to run from a latched terminal
status.

`setup()` returns `void`, so it reports a rejected seed or target by latching
`dimension_mismatch` or `non_finite_input`, a rejected tolerance, error weight or
option by latching `non_finite_input` or `invalid_tolerance`, and `basic_ik_runner` reports a
selection it cannot rank by latching `unsupported_configuration`. Every solve policy validates its
arguments this way, as do `basic_ik_runner`, `restart_wrapper` and
`exhaustive_ik_runner`, so a solve driven straight through a policy, rather than
through a runner or the wrapper, is checked exactly as the others are. Because
the chain is a parameter of `step()` and not only of `setup()`, each policy also
records the setup-time joint count and refuses a `step()` whose chain does not
match it. The native policies, `basic_ik_runner`, `restart_wrapper` and
`exhaustive_ik_runner::solve()` take the seed at the caller's own Eigen type and
check it before converting it to the chain's position type, as forward
kinematics does: a matrix holding as many components as
the chain has joints is refused as `dimension_mismatch` whether or not assertions
are compiled in, and a row vector of the right length is accepted.
`basic_ik_runner` maps a latched status onto the same-named
`ik_failure` reason, including one latched by a policy's own `setup()`: a policy
that refuses its options ends the solve with that status, alone or in a race,
rather than leaving the runner to spend its budget and report `iteration_limit`.

`message()` returns a static diagnostic string; it allocates nothing.

### ik_objective

<!-- cartan:unbuilt kind=declaration -->
```cpp
enum class ik_objective
{
    speed,
    min_error_norm,
    min_joint_distance,
    max_manipulability,
    max_isotropy
};
```

Controls which converged candidate a runner returns. `speed` stops at the first
one; the other objectives let every policy of a race run to its end, or a single
policy start again until the budget is spent, and select the best candidate by min
error norm, min joint-space displacement from the seed configuration, max
manipulability (`product of singular values`), or max isotropy
(`sigma_min / sigma_max`).

Each objective has one definition, read by both the single-policy and the
racing selection paths. The two Jacobian measures divide the body Jacobian's
linear rows by `solver_options::characteristic_length` before the
decomposition, so the singular values are commensurable.

`min_joint_distance` ranks on the joint distance: the Euclidean norm of the
displacement from the seed, with two rules.

- A joint wraps when it is a zero-pitch revolute joint and both of its position
  bounds are infinite. Its displacement is taken the short way round, so 3.1 and
  -3.1 rad are 0.083 rad apart. A joint with a finite bound on either side does
  not wrap, even where its range spans several turns, because a full turn there is
  a motion the joint has to make; neither does a helical joint, whose pose changes
  with every turn. A pitch is told apart from zero down to rounding. On a chain of
  unit size, in meters, that is about 0.05 mm of lead per turn in `float` and far
  below a nanometer in `double`, and it grows with how far the chain reaches from
  the origin of its base frame in its home pose. An axis passed as a six-vector
  must therefore carry the full precision of its scalar: with rounded digits its
  angular and linear parts are not quite perpendicular, and the joint counts as
  helical and does not wrap.
- On a chain mixing revolute and prismatic joints, each prismatic displacement is
  divided by `solver_options::characteristic_length`. On a chain with only one
  of the two, nothing is scaled.

Under `min_joint_distance` the returned configuration is the turn nearest the
seed on each wrapping joint, so its distance from the seed is the reported
metric. Every other objective returns the angle the solver converged at.

The winning candidate's metric is reported on `ik_result::selection_metric`
together with the objective it was computed under. Under `speed` nothing is
ranked and the metric is absent.

Metrics are compared exactly, without a tolerance. Of two equal ones, the policy
listed first wins in a race, whichever converged first, and the candidate found
first wins where a single policy starts again. A converged candidate whose metric is
undefined is returned only if no candidate with a metric was found.

### ik_failure

<!-- cartan:unbuilt kind=declaration -->
```cpp
enum class ik_failure
{
    diverged,
    stalled,
    iteration_limit,
    joint_limit_violation,
    aborted,
    not_initialized,
    dimension_mismatch,
    non_finite_input,
    unsupported_configuration,
    invalid_tolerance
};

constexpr const char* message(ik_failure failure);
```

Failure reason reported in `ik_error`. The last five name a solve that was
refused before it ran: `solve()` without a preceding `setup()`, a seed that is
not a vector of the chain's joint count, a seed, target, error weight, tolerance
or solver option holding a NaN or an infinity, a characteristic length that is
zero, negative or not finite (`unsupported_configuration`), and a negative tolerance,
error weight or solver option.

`message()` returns a static diagnostic string; it allocates nothing.

### step_metrics

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double>
struct step_metrics
{
    int units_consumed{};
    Scalar error_norm{};
};
```

Accounting / observability metrics returned by `step()`. `units_consumed`
is the number of algorithmic work units charged by the call;
`error_norm` is the most recent task-error magnitude.

Every convergence-detecting pass bills one work unit, in every native policy:
the forward kinematics, the body twist and the tolerance test are the work, so a
`step()` that only detects convergence reports `units_consumed == 1`, never
zero, and the runner's rule that a zero-unit step has spent its budget never
sees a converged step. A runner driven one `step()` at a time and one driven by
`solve()` therefore charge the same total under every objective. A policy's
`iterations()` counts that pass in every native policy, and so equals the units
billed to the policy since its `setup()`.

The first `step()` after `setup()` tests the seed before updating it. A seed
already within tolerance is reported `converged` after one unit, with its
in-box representative as the solution (a revolute joint whole turns outside its
limits is wrapped back), or `joint_limit_hit` when its pose is reachable only
outside the joint box; [`projected_lm`](#cartanprojected_lm) restarts from there
instead. `newton_raphson`, `lbfgsb` and `projected_lm` clamp the
seed into the box in `setup()`; they run this test on the seed as given, before
the clamp, so a clamp cannot turn an on-target seed into a search.

### step_result

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double>
struct step_result
{
    ik_status status{ik_status::running};
    step_metrics<Scalar> metrics{};
};
```

Splits the control-flow signal (`status`) from accounting metrics. Future
metric fields extend `step_metrics` without changing the outer return
shape.

### solver_options

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double>
struct solver_options
{
    ik_objective objective{ik_objective::speed};
    unsigned int halton_seed{42};
    Scalar characteristic_length{1};
};
```

Controls multi-policy racing behavior: the racing objective, the Halton seed
offset for reproducible secondary-policy seeding, and the characteristic length
the selection objectives normalize by. The total work budget lives on
`convergence_criteria::max_total_work_units` and bounds the racing loop as well.

`halton_seed` is taken modulo 2^30, so two values that differ by a multiple of that
give the same seeds.

`characteristic_length` is in the chain's linear unit and applies to the
selection objectives alone; it is not a library-wide scale. It divides the
Jacobian's linear rows under `max_manipulability` and `max_isotropy`, and the
prismatic displacements under `min_joint_distance` on a chain mixing revolute and
prismatic joints. The default of one leaves both unscaled, so on a mixed chain it
weighs one radian against one linear unit of the chain. A zero, negative or
non-finite value is refused at `setup()` as `unsupported_configuration`, whatever
the objective.

### ik_result

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double, int N = dynamic>
struct ik_result
{
    joint_state<Scalar, N> solution;
    Scalar final_error_norm{};
    int iterations{};
    int solver_index{};
    std::optional<Scalar> selection_metric{};
    ik_objective selection_objective{ik_objective::speed};
    int candidates_ranked{};
};
```

Successful IK outcome. `final_error_norm` is the residual measured at
`solution` and not at any other configuration the solve passed through: under a
non-`speed` objective a single policy starts again after every convergence and every
failure, so the residual of its last start is generally not the winner's.
`solver_index` identifies which policy produced the solution in multi-policy
racing. `selection_metric` is the value that candidate was ranked on under
`selection_objective`, and is absent where the objective ranks nothing.

`candidates_ranked` is the number of converged candidates with a defined metric that
were compared to choose `solution`. For a single policy it counts the starts that
converged within the budget, in a race it is at most one per policy, and under
`speed` it is 0. Two starts that reached the same configuration count twice. The
number of starts attempted is not reported.

### ik_error

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double, int N = dynamic>
struct ik_error
{
    ik_failure reason{ik_failure::iteration_limit};
    typename joint_state<Scalar, N>::position_type last_q{detail::poison_joint_position<Scalar, N>()};
    Scalar last_error_norm{std::numeric_limits<Scalar>::quiet_NaN()};
};
```

Failure diagnostic. `reason`, `last_q` and `last_error_norm` describe one attempt,
the one with the lowest residual: how it ended, its configuration, and the
residual there. In a race, policies that failed and policies still running when
the budget ran out compete for it on equal terms. Where a single policy starts
again, so do all its starts, and the reason is that of the best one although the
whole budget was spent. Of two equal residuals the attempt that ended first is
reported, and within one round-robin the policy listed first. A NaN residual loses
to any number. After an abort `reason` is `aborted` whatever the attempt was doing,
and a candidate that had already converged is reported ahead of the failed
attempts.

Both numeric fields default to a NaN poison, so a refused setup -- which measured
neither -- reports them as unmeasured rather than as a home pose at an enormous
residual.

`iteration_limit` means that the total budget ran out on that attempt, or that the
attempt reached its own cap. A pose reachable only outside the joint limits reads
`joint_limit_violation`, except from `projected_lm` and `restart_wrapper`: those
keep the best feasible attempt and report how that one ended. A start of either that
the budget cuts off counts as one attempt with the reason `iteration_limit`, and its
configuration and residual are those of the best attempt within it, which can be one
that had ended before.

Jacobian conditioning is not carried here. It is computed from `last_q` through
[`fk/singularity_analysis.h`](#singularity-analysis), which answers the same
question at any configuration rather than only at the one a solve failed at.

## Singularity Analysis

Free functions over a body Jacobian, in `cartan/serial/fk/singularity_analysis.h`.
They need only a Jacobian, so singularity analysis and manipulability-ellipsoid
plotting along a trajectory do not pull in the IK stack. The selection
objectives read the same definitions.

<!-- cartan:unbuilt kind=declaration -->
```cpp
enum class singularity_failure
{
    zero_spectrum,
    invalid_configuration,
    invalid_length
};

constexpr const char* message(singularity_failure failure);
constexpr bool is_invalid_argument(singularity_failure failure);

template <typename Scalar>
bool is_valid_characteristic_length(Scalar length);

template <typename Derived>
cartan::expected<singular_values_t<Derived>, singularity_failure> singular_values(
    const Eigen::MatrixBase<Derived>& jacobian,
    typename Derived::Scalar length = typename Derived::Scalar(1));

template <typename Chain, typename Vector>
cartan::expected<
    singular_values_t<jacobian_matrix<typename Chain::scalar_type, Chain::joints>>,
    singularity_failure>
singular_values(const Chain& chain, const Vector& q, typename Chain::scalar_type length = 1);

template <typename Vector>
cartan::expected<typename Vector::Scalar, singularity_failure> condition_number(const Vector& sigma);
template <typename Vector>
cartan::expected<typename Vector::Scalar, singularity_failure> manipulability(const Vector& sigma);
template <typename Vector>
cartan::expected<typename Vector::Scalar, singularity_failure> isotropy(const Vector& sigma);

template <typename Scalar>
inline constexpr Scalar default_singularity_threshold_v = Scalar(1e3);

template <typename Vector>
cartan::expected<bool, singularity_failure> is_near_singular(
    const Vector& sigma,
    typename Vector::Scalar threshold = default_singularity_threshold_v<typename Vector::Scalar>);

template <typename Chain, typename Vector>
cartan::expected<bool, singularity_failure> is_near_singular(
    const Chain& chain, const Vector& q,
    typename Chain::scalar_type threshold = default_singularity_threshold_v<typename Chain::scalar_type>,
    typename Chain::scalar_type length = 1);
```

Ask for the spectrum once and read every measure off it; there is deliberately
no per-measure `(chain, q)` form, because four of them would hide four
decompositions behind four one-line calls.

`length` divides the Jacobian's three linear rows so they are commensurable with
the dimensionless angular rows above them. The default of one reproduces the
unnormalized arithmetic exactly. Only a positive finite value can divide, and
`is_valid_characteristic_length` is the one predicate that says so: the analysis
surface refuses anything else with `invalid_length`, and `solver_options`'
`characteristic_length` is admitted at `setup()` through the same test, so no
length one accepts is a length the other rejects.

Every way of having no answer carries a name. `zero_spectrum` is the entirely
zero Jacobian, where the isotropy ratio has nothing to divide by.
`invalid_configuration` is a `q` whose length disagrees with the chain or which
carries a non-finite component; the `(chain, q)` overloads run through the
checked forward kinematics and Jacobian, so such a `q` is reported rather than
read past. `invalid_length` is a characteristic length that cannot divide. A
zero or NaN one leaves the decomposition reporting a spectrum it never computed
-- with a negative largest value, which no spectrum has -- an infinite one
annihilates the linear rows and answers a plausible spectrum for a Jacobian the
caller did not ask about, and a negative one negates three rows, an orthogonal
transformation, so it answers exactly as its magnitude would without saying so.

`condition_number` is infinite at an exactly singular Jacobian. That is a
measurement and not a failure -- a singular configuration has an infinite
condition number.

`is_near_singular` takes the threshold as an argument because how close is too
close is a property of the robot and the task. Note that an errored `expected`
is falsy exactly as an empty optional was, so test the value rather than the
result: `is_near_singular(chain, q)` answers "was the question answerable", not
"is this configuration near a singularity".

<!-- cartan:unbuilt kind=sketch reason="names a chain and a configuration the page never defines, so it shows the call shape and the expected's truth-test trap" -->
```cpp
auto sigma = cartan::singular_values(chain, q);
if (!sigma)
{
    log(cartan::message(sigma.error()));
    return;
}
if (auto near = cartan::is_near_singular(*sigma); near && *near)
{
    // back off along the trajectory
}
```

Python splits the names by kind rather than mapping them all to one outcome, on
the classification `is_invalid_argument` carries. `invalid_configuration` and
`invalid_length` raise `ValueError`, the same exception `forward_kinematics` and
both Jacobians raise for the same underlying `chain_failure`: a mis-sized or
non-finite `q`, and a length that cannot divide, are bad arguments.
`zero_spectrum` returns `None`, because nothing was wrong with the call -- an
entirely zero Jacobian is a valid Jacobian, and the measure is simply
undefined on it. The annotations are
`float | None` and `bool | None`, and the idiom is:

```python
if (kappa := cartan.condition_number(sigma)) is not None:
    ...
```

## Limits Policies

Stateless policy structs controlling joint-limit enforcement on the hot path.

### no_limits

<!-- cartan:unbuilt kind=declaration -->
```cpp
struct no_limits;
```

No-op: applies no enforcement. Use when the policy handles constraints
internally (e.g., `projected_lm`). Default for `cartan::lm`,
`cartan::projected_lm` and `cartan::dls` — the damped family for which post-step clamping
would invalidate the trust-region step.
**Critical**: post-step `clamp_limits` invalidates LM trust-region
semantics; `no_limits` is the correct default for the LM family.

### clamp_limits

<!-- cartan:unbuilt kind=declaration -->
```cpp
struct clamp_limits;
```

Hard clamping: clamps each `q(i)` to `[position_min, position_max]`.
Simple and robust, but may cause discontinuities at boundaries. Default
for `lbfgsb` and `newton_raphson`.

### null_space_limits

<!-- cartan:unbuilt kind=declaration -->
```cpp
struct null_space_limits;
```

Null-space projection: for redundant chains (DOF > 6), pushes joints
toward their range midpoints via gradient projection into the Jacobian
null space, then safety-clamps. Improves distance from joint limits
without degrading the primary IK task.

Reference: Siciliano, Villani, Oriolo and De Luca, Foundations of Robotics,
           Section 3.6.2, Eqs. 3.63, 3.64 and 3.69, pp. 144-145.
           Liegeois, A., "Automatic Supervisory Control of Configuration
           and Behavior of Multibody Mechanisms," 1977.

## error_weight

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double>
struct error_weight
{
    vector6<Scalar> weights{vector6<Scalar>::Ones()};

    vector6<Scalar> apply(const vector6<Scalar>& v) const;
};
```

Per-component weight on the 6-vector pose error. Position and
orientation components can be weighted independently for tasks where
one dominates the other. The default (all-ones) gives equal weight to
all components.

A policy takes a weight through a five-argument `setup()` overload, which
`newton_raphson`, `lbfgsb` and `projected_lm` provide; those three apply it
throughout their step mathematics. Policies without that overload do not
accept a weight. `restart_wrapper` offers the overload only when its
inner policy does, and [`basic_ik_runner::setup()`](#setup) and
[`exhaustive_ik_runner::solve()`](#exhaustive_ik_runner) take a weight as their
last argument only when every policy they hold does, so passing one where it
cannot be honored fails to compile rather than being ignored.

The weight steers the step; the convergence gate always reads the raw component
norms. Every reported residual is the raw one, so `min_error_norm` ranks on it too.
A negative component is refused at `setup()` as `invalid_tolerance`, and a NaN or
infinite one as `non_finite_input`, which is tested first. Zero is legal and drops
that component from the step.

## Solvers

### cartan::lm

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain, typename LimitsPolicy = no_limits>
using lm = builtin_lm<Chain, LimitsPolicy>;
```

Public alias for the built-in Levenberg-Marquardt solver. Body-frame
Newton-Raphson with trust-region damping (Nielsen-style lambda update).
Each step: compute FK, body-frame error, Jacobian, Hessian approximation
`H = J^T J`, gradient `g = J^T V_b`, solve `(H + lambda*I) dq = g`,
evaluate gain ratio, accept/reject step, update lambda. The gain ratio is
evaluated whenever the predicted reduction is positive, however small.

Reference: Lynch & Park, Modern Robotics, Section 6.2.2, pp. 225-229.
           Nielsen, "Damping Parameter in Marquardt's Method", 1999.

`setup()` validates `initial_lambda_factor`, `stall_threshold` and
`divergence_factor` under the tolerance rule of
[convergence_criteria](#convergence_criteria).

### cartan::lbfgsb

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain, typename LimitsPolicy = clamp_limits>
using lbfgsb = builtin_lbfgsb<Chain, LimitsPolicy>;
```

Public alias for the built-in L-BFGS-B solver. Convergence-optimized via
analytical gradient through the SE(3) log Jacobian, with the generalized
Cauchy point to identify the active set followed by subspace
minimization on free variables and a backtracking Armijo line search.

Reference: Byrd, Lu, Nocedal, Zhu, "A Limited Memory Algorithm for Bound
           Constrained Optimization", SIAM J. Sci. Comput., 1995.

`setup()` validates `line_search_c`, `line_search_shrink`, `stall_threshold`
and `divergence_factor`.

An `error_weight` that scales all six components by the same factor between 0.001
and 10 leaves the solver converging about as often as the unit weight does, in
`float` and `double` alike. The first step is the bare gradient, so most solves fail
at uniform weights below about 3e-4 in `float` and 1e-8 in `double`. Unequal weights
can make convergence slow: with the linear components at 0.1 and the angular ones at
1, between 3 and 24% of the targets near the seed were reached.

### cartan::projected_lm

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain, typename LimitsPolicy = no_limits>
class projected_lm;
```

Projected Levenberg-Marquardt with active-set box projection and an
optional dogleg trust-region step. Enforces joint limits within the
optimization step (not post-hoc clamping). Carries a built-in
self-restart on stall via Halton re-seed, so an outer `restart_wrapper`
adds no new seeds to it.

A seed already on target but reachable only outside the joint limits is one
failed attempt: the first `step()` bills one unit for it and the solver restarts,
so the status is `running` while a restart is left. With `max_restarts` at 0 the
solve ends there as `joint_limit_hit`.

Each attempt that ends is ranked against the one retained so far. The attempt
that converged is always retained, so a `converged` solution meets both
tolerances. Otherwise a feasible attempt beats an infeasible one, and among
equally feasible attempts the lower residual wins. An attempt whose residual is NaN
loses to any attempt with a number, inside the limits or not. While the solve runs,
`solution()` and `error_norm()` describe the running attempt when it beats the
retained one by the same rule, and the retained one otherwise; the `step()` result
carries the residual of the running attempt. Once the restarts are spent,
`status()`, `solution()`, `error_norm()` and the last `step()` result all describe
the retained attempt. A pose reachable only outside the joint limits is therefore
reported as a feasible attempt's own failure, such as `stalled`, with its
residual, and not as `joint_limit_hit`, unless no attempt ended inside the
limits.

An attempt whose step cannot be computed, for instance because an `error_weight`
overflows when squared, ends as `diverged` at the configuration it had reached.

A trial step is judged by its gain ratio whenever the predicted reduction is
positive, however small. An `error_weight` that scales all six components by the same
factor between 0.001 and 10 therefore leaves the solver converging about as often as
the unit weight does, in `float` and `double` alike.

`setup()` validates `initial_lambda_factor`, `stall_threshold`,
`divergence_factor` and `trust_region_radius`, the last even when the dogleg step
is off.

### cartan::dls

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain, typename LimitsPolicy = no_limits>
class dls;
```

Damped Least Squares with SVD-based adaptive damping (Nakamura).
Body-frame Newton-Raphson iteration where the damping factor increases
as the smallest singular value drops below a threshold.

`setup()` validates `singularity_threshold`, `lambda_max`, `stall_threshold`
and `divergence_factor`.

<!-- cartan:unbuilt kind=declaration -->
```cpp
std::optional<scalar_type> condition_number() const;
std::optional<scalar_type> manipulability() const;
```

Both are empty until an iteration has measured them, so a seed already on target
leaves them empty, and every `setup()` empties them again. They describe the
Jacobian that the last completed step was taken with, which is not the Jacobian
at the returned configuration. For that one, take
`cartan::singular_values(chain, solver.solution())` and read the
[singularity analysis](#singularity-analysis) measures off it.

### cartan::newton_raphson

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain, typename LimitsPolicy = clamp_limits,
          typename ObjectivePolicy = ik_se3_objective<Chain>>
class newton_raphson;
```

Newton-Raphson IK with undamped Gauss-Newton Hessian and backtracking
Armijo line search for globalization. Separate angular and linear
convergence tolerances.

An `error_weight` enters the gradient, the normal matrix and the line search. The
normal matrix is then that of the weighted pose error, the Jacobian of the
logarithm included. At the default all-ones weight the step is the classical
Gauss-Newton one, whose normal matrix is built from the body Jacobian alone. A
weight so large that the step overflows ends the solve as `stalled`.

`setup()` validates `epsilon`, `line_search_c`, `line_search_shrink`,
`stall_threshold` and `divergence_factor`.

Reference: Nocedal & Wright, *Numerical Optimization*, Ch. 3 (line
           search), Ch. 10 (nonlinear least squares, Gauss-Newton).

## restart_wrapper

<!-- cartan:unbuilt kind=declaration -->
```cpp
namespace cartan {

template <chain Chain,
          typename InnerPolicy = projected_lm<Chain>,
          typename LimitsPolicy = typename InnerPolicy::limits_type>
class restart_wrapper;

}
```

Restart wrapper around any inner policy satisfying `solve_policy`. When
the inner policy reports `stalled`, `diverged`, or `iteration_limit`, the
wrapper generates a new seed configuration from a Halton sequence and
re-initializes the inner policy. A rejected seed, target or tolerance is not one
of those: every `setup()` overload validates its arguments and its
`convergence_criteria` and latches the terminal status in the wrapper before the
inner policy is set up, so `step()` returns `dimension_mismatch`,
`non_finite_input` or `invalid_tolerance` without consuming a restart, and
`restarts()` stays at zero. The criteria are checked in the wrapper rather than
left to the inner policy, so an inner policy that does not check them cannot run
on them. An option the inner policy refuses in its own `setup()` is reported the
same way: the wrapper returns that status and restarts nothing. A later
well-formed `setup()` clears the latch, so a wrapper that refused one call is
still usable. `converged()`, `solution()` and `error_norm()` read through the
same latch: a refused setup ran no attempt, so they report `false`, a
NaN-poisoned configuration and a NaN error norm rather than the previous
solve's answer, and `status()` reports the refusal. The best damping parameter
(lambda) from near-miss attempts is preserved across restarts for warm-starting
(when the inner policy supports `set_lambda()`/`lambda()`). Budgets via
the work-unit contract: the restart event itself charges zero additional
units beyond the inner attempt that triggered it; only the underlying
iterations bill.

When its restarts are spent the wrapper returns the best attempt it retained: a
feasible attempt beats an infeasible one, and among equally feasible attempts the
lower residual wins. An attempt whose residual is NaN loses to any attempt with a
number, inside the limits or not. `status()`, `solution()`, `error_norm()` and the last
`step()` result all describe that attempt. While the wrapper runs, `solution()` and
`error_norm()` describe the running attempt when it beats the retained one by the same
rule, and the retained one otherwise. For a pose reachable only outside the joint
limits the wrapper therefore reports a feasible attempt's own failure, such as
`stalled`, with its residual, and not `joint_limit_hit`, unless no attempt ended
inside the limits.

A policy that restarts itself can offer two optional members, as `restart_wrapper` and
`projected_lm` do:

<!-- cartan:unbuilt kind=declaration -->
```cpp
void set_restart_offset(std::uint32_t offset);
std::uint32_t next_restart_index() const;
```

`set_restart_offset()` names the index in the seed sequence at which the policy's own
restarts begin; it is 0 until set and outlasts `setup()`. `next_restart_index()` is the
first index those restarts have not used since the latest `setup()`. `basic_ik_runner`
uses both to give every start seeds of its own, and sets the offset back to 0 in its own
`setup()`. The wrapper passes its offset on to an inner policy that has the members. A
policy without both of them is still a `solve_policy` and needs no change. If it restarts
itself, it begins its own sequence again in every start.

Wrap a policy that does not restart itself (`lm`, `dls`, `newton_raphson`,
`lbfgsb`). `projected_lm` already restarts internally, and the wrapper draws its seeds
from the same part of the sequence. At the default options, wrapping it therefore runs
those restarts again from each of the wrapper's seeds: it adds units without adding new
seeds. The recommended general-purpose composition is
`restart_wrapper<Chain, lm<Chain>>`, which solves the most targets in the
fewest work units of the native compositions on the fixture robots.

Reference: Beeson & Ames, "TRAC-IK", 2015 (multi-start strategy).

## Exhaustive Enumeration

### exhaustive_ik_runner

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain, typename Policy>
    requires cartan::solve_policy<Policy>
class exhaustive_ik_runner;
```

Collects all valid IK solutions for a given target via multi-start
enumeration, deduplicating by joint-space proximity.

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Derived>
exhaustive_result<scalar_type, joints> solve(
    const Chain& chain,
    const se3<scalar_type>& target,
    const Eigen::MatrixBase<Derived>& seed,
    const convergence_criteria<scalar_type>& criteria,
    const exhaustive_options<scalar_type>& options = {});

template <typename Derived>
exhaustive_result<scalar_type, joints> solve(
    const Chain& chain,
    const se3<scalar_type>& target,
    const Eigen::MatrixBase<Derived>& seed,
    const convergence_criteria<scalar_type>& criteria,
    const exhaustive_options<scalar_type>& options,
    const error_weight<scalar_type>& weight)
    requires detail::weighted_setup_policy<Policy, Chain>;
```

The second overload solves every restart with the given
[`error_weight`](#error_weight), and does not compile for a policy that takes none. A
solution still has to meet the raw tolerances. `solve()` refuses a NaN or infinite
weight as `non_finite_input` and a negative one as `invalid_tolerance`.

### exhaustive_options

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double>
struct exhaustive_options
{
    int max_restarts{100};
    Scalar dedup_tolerance{Scalar(1e-3)};
    ranking_strategy ranking{ranking_strategy::distance_to_seed};
    Scalar characteristic_length{Scalar(1)};
};
```

- `max_restarts` — Halton-seed restart budget.
- `dedup_tolerance` — a solution closer than this to one already kept is dropped,
  by the joint distance [`min_joint_distance`](#ik_objective) ranks on. Solutions
  whole turns apart on a wrapping joint are therefore one solution. On a chain
  mixing revolute and prismatic joints the tolerance is in radians and in prismatic
  travel divided by `characteristic_length`.
  `solve()` refuses a NaN or infinite value as `non_finite_input` and a negative
  one as `invalid_tolerance`. Zero is legal and keeps every validated solution,
  since no distance is below it.
- `ranking` — how to order the deduplicated solutions.
- `characteristic_length` — in the chain's linear unit; divides prismatic
  displacement on a chain mixing revolute and prismatic joints, in the
  deduplication and in the distance rankings. `solve()` refuses a zero, negative or
  non-finite value as `unsupported_configuration`.

### exhaustive_result

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <typename Scalar = double, int N = dynamic>
struct exhaustive_result
{
    std::vector<ik_result<Scalar, N>> solutions;
    std::optional<ik_failure> failure{};
    int restarts_attempted{};
    int solutions_before_dedup{};
    int fk_validations_failed{};
};
```

`failure` is engaged only when the enumeration was refused before it could run:
a NaN, infinite or negative error weight, a NaN, infinite or negative tolerance in
the criteria or in `dedup_tolerance`, a
zero, negative or non-finite `characteristic_length`, a seed of the wrong length,
or a nonfinite seed or target. The weight, the tolerances and the length are checked
before the first restart, so a refused one reports `restarts_attempted` 0; a
refused seed or target is found at the first restart and reports 1. The runner
returns at once in either case rather than working through the remaining seeds.
An enumeration that ran and found nothing reports an empty `solutions` with no
`failure`, which is a different answer.

Each solution is returned at the turn nearest the caller's seed on every joint that
wraps, under every ranking, so the configurations match the distances they are
ranked by.

### ranking_strategy

<!-- cartan:unbuilt kind=declaration -->
```cpp
enum class ranking_strategy
{
    distance_to_seed,
    min_error,
    mid_range
};
```

Sorts the deduplicated `solutions`:

- `distance_to_seed` — nearest first by the joint distance to the seed.
- `min_error` — lowest residual error first.
- `mid_range` — nearest first to the middle of the joint limits, over the joints with
  two finite bounds. Equal distances are ordered by the joint distance to the seed,
  which decides alone on a chain where no joint has two finite bounds.

Solutions that still tie keep the order in which the restarts found them.

## Validation

FK-based validation free functions for IK results. Both live in
`namespace cartan` and are reachable transitively via
`<cartan/serial/ik.h>` and `<cartan/serial_chain.h>`.

### verify_solution

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain>
bool verify_solution(
    const Chain& chain,
    const se3<typename Chain::scalar_type>& target,
    const typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type& q,
    const convergence_criteria<typename Chain::scalar_type>& criteria);
```

Recomputes forward kinematics at `q` through the checked entry point, takes the
body-frame log of `fk.end_effector.inverse() * target`, and returns `true` iff
the orientation and position components are both below the corresponding
tolerances in `criteria`. A `q` the boundary refuses -- wrong length, or holding
a NaN or an infinity -- is not verified: the function returns `false`. Used by `exhaustive_ik_runner` and by callers
building custom multi-start drivers that need an explicit FK back-check.

### filter_valid_solutions

<!-- cartan:unbuilt kind=declaration -->
```cpp
template <chain Chain, typename Scalar, int N>
std::vector<ik_result<Scalar, N>> filter_valid_solutions(
    const Chain& chain,
    const se3<Scalar>& target,
    std::vector<ik_result<Scalar, N>> solutions,
    const convergence_criteria<Scalar>& criteria);
```

Drops every `ik_result` whose `solution.position` fails `verify_solution`
against the same `criteria`. Useful as a final pass over the output of
`exhaustive_ik_runner` or any other multi-solution driver that collected
candidates without an inline FK back-check.

## See also

- [Analytical IK](analytical.md) — closed-form solvers for analytic-friendly
  mechanisms (planar 2R, spatial 3R, Pieper-geometry 6R).
- [Kinematics](kinematics.md) — forward kinematics and Jacobians that the
  IK runners consume.
- [Background: IK Methods](../background/ik-methods.md) — theory survey.
- [Guide: IK Composition](../guides/ik-composition.md) — task-oriented
  walkthrough of policy, runner, and restart-wrapper composition, including
  variadic-policy racing via `basic_ik_runner` and multi-start via
  `restart_wrapper`.
