/// @file later_start_test.cpp
/// @brief A start that is refused after another has converged ends the search
///        with the candidate found, and a runner can be set up at its own
///        configuration.

#include "../support/scripted_policy.h"
#include "../support/kinematics_helpers.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <limits>
#include <vector>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;
using scripted_t = cartan::testing::scripted_policy<chain_t>;
using attempt_t  = cartan::testing::scripted_attempt<chain_t>;
using lm_runner  = cartan::basic_ik_runner<cartan::lm<chain_t>>;
using enum cartan::ik_status;

const chain_t k_chain = cartan::fixtures::make_ur5_like_chain<double>();
const cartan::se3<double> k_unreachable(cartan::so3<double>::identity(), {5, 5, 5});
const cartan::convergence_criteria<double> k_criteria{1e-6, 1e-6, 100, 50};

/// Reports an unusable input where the script ends in joint_limit_hit, after the
/// setup was accepted and the units were billed.
struct refused_while_stepping : scripted_t
{
    using scripted_t::scripted_t;

    cartan::step_result<double> step(const chain_t& chain, int units)
    {
        auto stepped = scripted_t::step(chain, units);
        if (stepped.status == joint_limit_hit)
        {
            stepped.status = non_finite_input;
        }
        return stepped;
    }
};

attempt_t start(cartan::ik_status status, double joint_angle, double residual, int units = 5)
{
    return {status, position_t::Constant(joint_angle), residual, units};
}

template <typename Runner>
void set_up_ranked(Runner& runner)
{
    runner.setup(k_chain, k_unreachable, position_t::Zero(), k_criteria, {.objective = cartan::ik_objective::min_error_norm});
}

/// Zero rounds per call leaves all the work to solve().
template <typename Runner>
void drive(Runner& runner, int rounds_per_call)
{
    while (rounds_per_call > 0 && runner.step_n(rounds_per_call) == running)
    {
    }
}

cartan::se3<double> reachable_target()
{
    return cartan::testing::fk_at(k_chain, position_t{0.3, -0.5, 0.8, 0.1, -0.4, 0.7}).end_effector;
}

}

TEST_CASE("A start refused after a convergence leaves the candidate as the answer", "[ik][runner][multistart][refusal]")
{
    const auto refusal = GENERATE(start(invalid_tolerance, 2.0, 0.0), start(joint_limit_hit, 2.0, 0.0));
    cartan::basic_ik_runner<refused_while_stepping> runner{refused_while_stepping({start(converged, 1.0, 1e-8), refusal, start(converged, 3.0, 0.0)})};
    set_up_ranked(runner);
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE(solved.has_value());
    CHECK(solved->solution.position == position_t::Constant(1.0));
    CHECK(solved->final_error_norm == 1e-8);
    CHECK(solved->candidates_ranked == 1);
    CHECK(runner.status() == converged);
    CHECK(runner.current_q() == position_t::Constant(1.0));
    CHECK(runner.error_norm() == 1e-8);
}

TEST_CASE("A refusal is what a search without a candidate reports", "[ik][runner][multistart][refusal]")
{
    const auto refused = start(invalid_tolerance, 2.0, 0.0);
    const auto starts  = GENERATE_COPY(std::vector{start(stalled, 1.0, 0.5), refused}, std::vector{refused});
    cartan::basic_ik_runner<scripted_t> runner{scripted_t(starts)};
    set_up_ranked(runner);
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::invalid_tolerance);
    CHECK_FALSE(runner.current_q().allFinite());
}

TEST_CASE("A refusal ends a race also when another policy has converged", "[ik][runner][race][refusal]")
{
    const scripted_t quick({start(converged, 1.0, 1e-8, 2)});
    const refused_while_stepping refusing({start(joint_limit_hit, 2.0, 0.0, 4)});
    cartan::basic_ik_runner runner{quick, refusing};
    set_up_ranked(runner);
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::non_finite_input);
}

TEST_CASE("A runner can be set up at its own configuration", "[ik][runner][seed]")
{
    const auto goal  = GENERATE(cartan::ik_objective::speed, cartan::ik_objective::min_joint_distance);
    const auto first = GENERATE(reachable_target(), k_unreachable);
    const auto next  = cartan::testing::fk_at(k_chain, position_t{0.4, -0.6, 0.9, 0.2, -0.5, 0.6}).end_effector;
    lm_runner runner;
    runner.setup(k_chain, first, position_t::Constant(0.1), k_criteria, {.objective = goal});
    runner.solve();

    const position_t reached = runner.current_q();
    lm_runner fresh;
    fresh.setup(k_chain, next, reached, k_criteria, {.objective = goal});
    const auto expected = fresh.solve();

    runner.setup(k_chain, next, runner.current_q(), k_criteria, {.objective = goal});
    CHECK(runner.status() == running);
    CHECK(runner.current_q() == reached);
    const auto solved = runner.solve();
    REQUIRE(solved.has_value() == expected.has_value());
    CHECK(runner.status() == fresh.status());
    CHECK(runner.current_q() == fresh.current_q());
    CHECK(runner.error_norm() == fresh.error_norm());
    CHECK(runner.iterations() == fresh.iterations());
}

TEST_CASE("The configuration of a refused setup is refused as a seed", "[ik][runner][seed][refusal]")
{
    lm_runner runner;
    runner.setup(k_chain, reachable_target(), position_t::Constant(std::numeric_limits<double>::infinity()), k_criteria);
    REQUIRE(runner.status() == non_finite_input);
    runner.setup(k_chain, reachable_target(), runner.current_q(), k_criteria);
    CHECK(runner.status() == non_finite_input);
    CHECK_FALSE(runner.solve().has_value());
}
