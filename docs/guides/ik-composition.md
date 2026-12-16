# IK Solver Composition Guide

This guide shows how to assemble inverse kinematics solvers from Cartan's
composable solve policies. The `basic_ik_runner<Policies...>` template accepts
one or more policies: a single policy gives a direct solve, multiple policies
give cooperative interleaved racing. Every policy is templated on the chain
type, so the same runner specializes to a fixed-size or dynamic chain with no
runtime dispatch.

**Prerequisites:** Familiarity with forward kinematics ([PoE Walkthrough](poe-walkthrough.md)) and basic IK concepts.

<!-- cartan:preamble -->
```cpp
#include <cartan/serial_chain.h>

#include <type_traits>

// Every snippet below solves over a fixed-size six-joint chain. Swap this for
// cartan::kinematic_chain<double, cartan::dynamic> for a runtime-sized arm.
using Chain = cartan::kinematic_chain<double, 6>;
```

## The Solve Interface

Every runner, regardless of how many policies it composes, exposes the same
four-step interface:

- `setup(chain, target, q0, criteria)` binds the problem. The runner *borrows*
  the chain by const reference and does not own it, so the chain must outlive
  the solve. Binding a temporary chain is rejected at compile time.
- `solve()` runs to completion and returns
  `cartan::expected<ik_result<Scalar, N>, ik_error<Scalar, N>>`.
- `step()` / `step_n(n)` advance the solve incrementally for interactive or
  budgeted use.
- On success, `ik_result` carries `solution` (a `joint_state`), `iterations`,
  `final_error_norm`, and `solver_index` (which policy won the race). On
  failure, `ik_error` carries `reason`, `last_q`, and `last_error_norm`.

The `cartan::expected` return gives structured success/failure without
exceptions.

## Single Policy

The simplest case: one solve policy. Under the default objective, `speed`, the
policy's first terminal status is the answer. Under any other objective the
runner starts the policy again from fresh seeds until the budget is spent and
returns the best candidate.

<!-- cartan:snippet name=single-policy -->
```cpp
// Plain Levenberg-Marquardt over the chain, no joint-limit projection.
cartan::basic_ik_runner solver{cartan::lm<Chain, cartan::no_limits>{}};
```

The `lm<Chain>`, `dls<Chain>`, `projected_lm<Chain, no_limits>`,
`newton_raphson<Chain>` and `builtin_lbfgsb<Chain, no_limits>` policies are the
native (dependency-free) steppers. Each takes the chain type as its first
template argument and a limit policy (`no_limits`, `clamp_limits` or
`null_space_limits`) as its second.

## Restart Wrapping

The `restart_wrapper` wraps any inner policy with multi-start capability. When
the inner policy stalls, diverges, or hits its per-attempt iteration limit, the
wrapper re-seeds from a Halton sequence and retries. For an inner policy that
exposes `set_lambda()` (currently `projected_lm`), it also carries the best
lambda from near-miss attempts forward to accelerate convergence.

<!-- cartan:snippet name=restart-wrap -->
```cpp
// restart_wrapper gives lm Halton multi-start.
cartan::basic_ik_runner solver{
    cartan::restart_wrapper<Chain, cartan::lm<Chain>>{}};
```

This is the recommended general-purpose composition: a single stepper stalls on
hard targets, while a restart-wrapped `lm` recovers by re-seeding and solves the
most targets in the fewest work units of the native compositions. Wrap only
policies that do not restart themselves; `projected_lm` already re-seeds
internally, so `restart_wrapper<projected_lm>` runs the same restarts again from
each of its own seeds, which spends more units without trying new seeds. The
`speed_ik_runner<Chain>` and `robust_ik_runner<Chain>` presets below wrap
`projected_lm` and `builtin_lbfgsb` respectively.

When you drive a restart-wrapped policy, give it room to restart: prefer the
four-argument `convergence_criteria{position_tol, orientation_tol,
max_iterations_per_attempt, max_total_work_units}` form. The three-argument form
leaves `max_total_work_units` at its default and can starve the outer restart
loop.

## Racing (Multiple Policies)

Pass two or more policies to `basic_ik_runner` for cooperative interleaved
racing. Each `step()` performs one round-robin across all active policies,
parking converged or terminated ones and selecting the best result based on the
configured objective.

<!-- cartan:snippet name=racing-construct -->
```cpp
// Two restart-wrapped policies racing cooperatively in one runner.
cartan::basic_ik_runner solver{
    cartan::speed_ik_runner<Chain>{},
    cartan::robust_ik_runner<Chain>{}};
```

The first policy receives the user's `q0`; the remaining policies receive
deterministic Halton seeds within the joint limits. A joint with a non-finite
bound, or with finite bounds so far apart that their difference overflows, is
seeded from a finite window. For an angular joint the window is two
full turns. For a prismatic joint it is four times the chain's length scale: the
largest distance from the home end-effector to the axis of an angular joint,
plus the travel of the bounded prismatic joints, or one chain unit when the
geometry offers no length. The window is anchored to whichever side is finite,
or centered on `q0` when neither is or the difference overflows, so its seeds
satisfy the chain's declared limits too. For the `speed` objective
(the default), the first policy to converge wins and the runner stops the rest.
For the other objectives (`min_error_norm`, `min_joint_distance`,
`max_manipulability`, `max_isotropy`), all policies run to completion and the
best is selected, on one definition of the objective's metric shared with the
single-policy path. The winning candidate's metric is reported on the result
together with the objective it was computed under, and `candidates_ranked` says how
many converged candidates were compared.

Every policy in the pack must agree on `chain_type`, `scalar_type` and `joints`; the runner
enforces this with a `static_assert`, so a mismatched mix fails to compile
rather than misbehaving at runtime.

This cooperative model is the key differentiator versus TRAC-IK: **all policies
run in the calling thread**, ticked round-robin, with no thread spawning or
proliferation. Racing is a scheduling choice, not a concurrency one.

## Weighting the Pose Error

An `error_weight` makes every step care more about some components of the pose error
than about others. The first three components weight orientation, the last three
position. It is the last argument of `setup()`, after the options:

<!-- cartan:snippet name=weighted-race tu -->
```cpp
#include <cartan/serial_chain.h>

using Chain = cartan::kinematic_chain<double, 6>;

// Race two policies whose steps weight the position error by ten.
cartan::expected<cartan::ik_result<double, 6>, cartan::ik_error<double, 6>> solve_position_first(
    const Chain& chain, const cartan::se3<double>& target, const Eigen::Vector<double, 6>& q0)
{
    cartan::error_weight<double> weight;
    weight.weights << 1, 1, 1, 10, 10, 10;

    cartan::dual_ik_runner<Chain> solver;
    solver.setup(chain, target, q0, cartan::convergence_criteria<double>{}, {}, weight);
    return solver.solve();
}
```

Every policy in the pack has to accept the weight. `projected_lm`, `lbfgsb`,
`newton_raphson` and a `restart_wrapper` around one of them do. Adding one that does
not, such as `lm` or `dls`, makes the call a compile error rather than leaving that
policy unweighted. `exhaustive_ik_runner::solve()` takes a weight in the same place, under the
same rule.

The weight steers the search, not the test that ends it. A solution still has to meet
both tolerances unweighted, and `min_error_norm` ranks on the unweighted residual, so a
small or zero weight does not free a component. How often a solve converges depends on
the weight, so try it on your own targets.

## Complete Example

A full setup-solve-inspect flow, racing the two preset runners against a
reachable target generated by forward kinematics. `examples/ik_composition.cpp`
races the same presets.

<!-- cartan:snippet name=complete-race tu -->
```cpp
#include <cartan/serial_chain.h>

#include <numbers>
#include <iostream>

int main()
{
    using vec3 = cartan::vector3<double>;
    using Chain = cartan::kinematic_chain<double, 6>;

    // KUKA KR 6 R900 SIXX screw axes in the space frame at the home pose.
    auto k1 = cartan::screw_axis<double>::revolute(vec3(0, 0, 1), vec3(0,     0, 0));
    auto k2 = cartan::screw_axis<double>::revolute(vec3(0, 1, 0), vec3(0,     0, 0.400));
    auto k3 = cartan::screw_axis<double>::revolute(vec3(0, 1, 0), vec3(0.455, 0, 0.400));
    auto k4 = cartan::screw_axis<double>::revolute(vec3(1, 0, 0), vec3(0.875, 0, 0.400));
    auto k5 = cartan::screw_axis<double>::revolute(vec3(0, 1, 0), vec3(0.875, 0, 0.400));
    auto k6 = cartan::screw_axis<double>::revolute(vec3(1, 0, 0), vec3(0.935, 0, 0.400));

    auto home = cartan::se3<double>(
        cartan::so3<double>::identity(), vec3(0.935, 0, 0.400));
    auto lim = cartan::joint_limits<double>::make(-std::numbers::pi, std::numbers::pi);
    if (!lim.has_value())
    {
        std::cerr << "joint limits rejected: " << cartan::message(lim.error()) << "\n";
        return 1;
    }

    Chain chain(home, {k1, k2, k3, k4, k5, k6},
                {*lim, *lim, *lim, *lim, *lim, *lim});

    // Target: forward kinematics of a known configuration -- guaranteed reachable.
    Eigen::Vector<double, 6> q_truth{0.2, -0.4, 0.3, -0.5, 0.6, -0.2};
    auto fk_truth = cartan::forward_kinematics(chain, q_truth);
    if (!fk_truth.has_value())
    {
        std::cerr << "forward kinematics rejected q_truth: "
                  << cartan::message(fk_truth.error()) << "\n";
        return 1;
    }

    auto target = fk_truth->end_effector;

    // Race the speed and robust presets cooperatively in the calling thread.
    cartan::dual_ik_runner<Chain> solver;

    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    cartan::convergence_criteria<double> criteria{1e-6, 1e-6, 100, 400};

    solver.setup(chain, target, q0, criteria);
    auto result = solver.solve();

    if (result.has_value())
    {
        const auto& r = *result;
        std::cout << "Policy " << r.solver_index << " won; "
                  << r.iterations << " work units spent in total\n";
        std::cout << "Solution: " << r.solution.position.transpose() << "\n";
    }
    else
    {
        std::cout << "Failed: error norm = "
                  << result.error().last_error_norm << "\n";
    }

    return 0;
}
```

## CTAD

Class template argument deduction lets you construct `basic_ik_runner` without
naming its `Policies...` pack. The scalar type and joint count are carried by
the policies, which are themselves templated on the chain type:

<!-- cartan:snippet name=ctad -->
```cpp
// Policies... deduced from the constructor arguments via the runner's
// deduction guide.
cartan::basic_ik_runner single{cartan::projected_lm<Chain, cartan::no_limits>{}};

cartan::basic_ik_runner racing{
    cartan::speed_ik_runner<Chain>{},
    cartan::robust_ik_runner<Chain>{}};
```

Specify the chain type only at the leaf policy level. The runner deduces
everything above it.

## Preset Runners

Three type aliases provide ready-to-use runner configurations, each templated
on the chain type:

| Alias | Composition | Use Case |
|-------|-------------|----------|
| `speed_ik_runner<Chain>` | `restart_wrapper<Chain, projected_lm<Chain, no_limits>, no_limits>` | Fast per-iteration, multi-start |
| `robust_ik_runner<Chain>` | `restart_wrapper<Chain, builtin_lbfgsb<Chain, no_limits>, no_limits>` | Robust convergence, multi-start |
| `dual_ik_runner<Chain>` | `basic_ik_runner<speed_ik_runner<Chain>, robust_ik_runner<Chain>>` | Races both, first convergence wins |

<!-- cartan:snippet name=preset-alias -->
```cpp
// Use the default racing runner directly -- it is a basic_ik_runner underneath.
cartan::dual_ik_runner<Chain> solver;
```

## Builder Pattern

Cartan exposes three layers of solver construction: the type aliases above for
direct use, preset factories that return a builder, and a composable builder for
custom policy stacks. In every case `.build()` is the materialization point --
everything before it is configuration, which leaves room for future extensions
like `.from_config(cfg).build()`.

### Preset Builders

A preset factory wraps the aliased policy in a single-policy runner; the dual
preset builds a two-policy runner from the speed and robust policies, which is
`dual_ik_runner<Chain>`.

<!-- cartan:snippet name=preset-builders -->
```cpp
auto speed  = cartan::make_speed_ik_runner<Chain>().build();
auto robust = cartan::make_robust_ik_runner<Chain>().build();
auto dual   = cartan::make_dual_ik_runner<Chain>().build();

static_assert(std::is_same_v<decltype(speed),
    cartan::basic_ik_runner<cartan::speed_ik_runner<Chain>>>);
static_assert(std::is_same_v<decltype(robust),
    cartan::basic_ik_runner<cartan::robust_ik_runner<Chain>>>);
static_assert(std::is_same_v<decltype(dual), cartan::dual_ik_runner<Chain>>);
```

### Composable Builder

Chain `.policy()` calls to accumulate policies, then finish with `.build()`.
The accumulated policies become the runner's template arguments, in the order
they were added:

<!-- cartan:snippet name=composable-builder -->
```cpp
auto solver = cartan::make_solver<Chain>()
    .policy(cartan::restart_wrapper<Chain,
        cartan::lm<Chain, cartan::no_limits>, cartan::no_limits>{})
    .policy(cartan::dls<Chain>{})
    .build();

static_assert(std::is_same_v<decltype(solver), cartan::basic_ik_runner<
    cartan::restart_wrapper<Chain, cartan::lm<Chain, cartan::no_limits>,
        cartan::no_limits>,
    cartan::dls<Chain>>>);
```

## NLopt Solvers

NLopt-backed policies are not library surface. They are carried as a solve-policy
example under `examples/nlopt_policy/`, which owns its own option and acquires
NLopt itself, so a cartan build depends on Eigen alone. Enabling
`CARTAN_EXAMPLE_NLOPT_POLICY` defines `cartan_examples::nlopt_policy`, an
interface target carrying the headers and the dependency, when an installed
NLopt is found; otherwise the example is omitted with a warning:

```cmake
target_link_libraries(app PRIVATE cartan::cartan cartan_examples::nlopt_policy)
```

The example exists because wrapping an optimizer that only runs to completion is
the case a natively steppable policy cannot demonstrate. See that directory's
README for what it does and does not claim.

## Further Reading

- [IK Methods Theory](../background/ik-methods.md) -- mathematical derivation of DLS, LM, convergence criteria, and null-space projection
- [API Reference: IK](../api/ik.md) -- full signatures for the runner, policies, and result types
- [PoE Walkthrough](poe-walkthrough.md) -- building kinematic chains from scratch
