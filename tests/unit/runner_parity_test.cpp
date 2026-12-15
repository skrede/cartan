/// @file runner_parity_test.cpp
/// @brief A runner driven by step(), by step_n() or by solve() gives one answer,
///        bit for bit, under every objective.

#include "../support/kinematics_helpers.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/solvers.h>
#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <array>
#include <tuple>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;
using lm_t       = cartan::lm<chain_t>;
using objective  = cartan::ik_objective;

using single_runners = std::tuple<cartan::basic_ik_runner<lm_t>,
                                  cartan::basic_ik_runner<cartan::dls<chain_t>>,
                                  cartan::basic_ik_runner<cartan::newton_raphson<chain_t>>,
                                  cartan::basic_ik_runner<cartan::lbfgsb<chain_t>>,
                                  cartan::basic_ik_runner<cartan::projected_lm<chain_t>>,
                                  cartan::basic_ik_runner<cartan::restart_wrapper<chain_t, lm_t>>,
                                  cartan::basic_ik_runner<cartan::speed_ik_runner<chain_t>>,
                                  cartan::basic_ik_runner<cartan::robust_ik_runner<chain_t>>>;

using races = std::tuple<cartan::dual_ik_runner<chain_t>, cartan::basic_ik_runner<lm_t, cartan::newton_raphson<chain_t>>>;

using all_runners = decltype(std::tuple_cat(single_runners{}, races{}));

cartan::se3<double> reachable_target(const chain_t& chain)
{
    return cartan::testing::fk_at(chain, position_t{0.3, -0.5, 0.8, 0.1, -0.4, 0.7}).end_effector;
}

/// One runner per entry point, each driven until it no longer runs. The number of
/// calls is bounded, so a runner that never ends fails the comparison instead of
/// hanging.
template <typename Runner>
std::array<Runner, 3> driven(const chain_t& chain, const cartan::se3<double>& target, objective goal, int budget)
{
    constexpr int max_calls = 5000;
    std::array<Runner, 3> runners;
    for (Runner& runner : runners)
    {
        runner.setup(chain, target, position_t::Zero(), {1e-6, 1e-6, 200, budget}, {.objective = goal});
    }
    for (int i = 0; i < max_calls && runners[0].step() == cartan::ik_status::running; ++i)
    {
    }
    for (int i = 0; i < max_calls && runners[1].step_n(7) == cartan::ik_status::running; ++i)
    {
    }
    runners[2].solve();
    return runners;
}

template <typename Runner>
void expect_same_state(const Runner& stepped, const Runner& solved)
{
    CHECK(stepped.status() == solved.status());
    CHECK(stepped.iterations() == solved.iterations());
    CHECK(stepped.error_norm() == solved.error_norm());
}

objective any_objective()
{
    return GENERATE(objective::speed, objective::min_error_norm, objective::min_joint_distance, objective::max_manipulability, objective::max_isotropy);
}

}

TEMPLATE_LIST_TEST_CASE("The entry points agree on a target that is reached", "[ik][runner][parity]", all_runners)
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    const auto goal  = any_objective();
    CAPTURE(goal);
    auto runners        = driven<TestType>(chain, reachable_target(chain), goal, 600);
    const auto expected = runners[2].solve();
    REQUIRE(runners[2].status() == cartan::ik_status::converged);
    REQUIRE(expected.has_value());

    for (int i = 0; i < 2; ++i)
    {
        CAPTURE(i);
        TestType& runner = runners[static_cast<std::size_t>(i)];
        expect_same_state(runner, runners[2]);
        const auto solved = runner.solve();
        REQUIRE(solved.has_value());
        CHECK(solved->solution.position == expected->solution.position);
        CHECK(solved->selection_metric == expected->selection_metric);
        CHECK(solved->final_error_norm == expected->final_error_norm);
        CHECK(solved->iterations == expected->iterations);
        CHECK(solved->solver_index == expected->solver_index);
    }
}

TEMPLATE_LIST_TEST_CASE("The entry points agree on a target that cannot be reached", "[ik][runner][parity]", all_runners)
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    const auto goal  = any_objective();
    CAPTURE(goal);
    const cartan::se3<double> target(cartan::so3<double>::identity(), {5.0, 5.0, 5.0});
    auto runners        = driven<TestType>(chain, target, goal, 100);
    const auto expected = runners[2].solve();
    REQUIRE_FALSE(expected.has_value());

    for (int i = 0; i < 2; ++i)
    {
        CAPTURE(i);
        TestType& runner = runners[static_cast<std::size_t>(i)];
        expect_same_state(runner, runners[2]);
        const auto solved = runner.solve();
        REQUIRE_FALSE(solved.has_value());
        CHECK(solved.error().reason == expected.error().reason);
        CHECK(solved.error().last_q == expected.error().last_q);
        CHECK(solved.error().last_error_norm == expected.error().last_error_norm);
    }
}

TEMPLATE_LIST_TEST_CASE("A budget of zero ends every entry point before any work", "[ik][runner][parity]", single_runners)
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    auto runners     = driven<TestType>(chain, reachable_target(chain), any_objective(), 0);
    for (TestType& runner : runners)
    {
        CHECK(runner.status() == cartan::ik_status::iteration_limit);
        CHECK(runner.iterations() == 0);
        const auto solved = runner.solve();
        REQUIRE_FALSE(solved.has_value());
        CHECK(solved.error().reason == cartan::ik_failure::iteration_limit);
    }
}
