/// @file attempt_retention_test.cpp
/// @brief Of two attempts of a policy that restarts itself, one without a residual
///        is never kept over one with, and a step that overflows fails its attempt.

#include "../support/scripted_policy.h"
#include "../support/restart_fixtures.h"
#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/policy/error_weight.h>
#include <cartan/serial/ik/wrapper/restart_wrapper.h>
#include <cartan/serial/ik/detail/retained_attempt.h>
#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <cmath>
#include <limits>
#include <vector>
#include <utility>
#include <concepts>
#include <iterator>

namespace
{

using position_t   = Eigen::Vector<double, 6>;
using attempt_t    = cartan::detail::retained_attempt<double, 6>;
using rail_chain_t = cartan::kinematic_chain<double, 3>;

constexpr double k_nan = std::numeric_limits<double>::quiet_NaN();

const position_t k_first   = position_t::Constant(0.5);
const position_t k_second  = position_t::Constant(-0.5);
const position_t k_outside = position_t::Constant(3.0);

attempt_t ended(cartan::ik_status status, double residual, bool feasible)
{
    return {status, k_first, residual, feasible};
}

/// Two collinear rails open above and a wrist: a seed near the largest double is
/// inside the limits, and its pose overflows.
rail_chain_t rail_chain()
{
    const double inf  = std::numeric_limits<double>::infinity();
    const auto rail   = cartan::screw_axis<double>::prismatic({1, 0, 0});
    const auto wrist  = cartan::screw_axis<double>::revolute({0, 0, 1}, {0, 0, 0});
    const auto upward = cartan::testing::limits(0.0, inf);
    return rail_chain_t(cartan::se3<double>::identity(), {rail, rail, wrist}, {upward, upward, cartan::testing::limits(-3.0, 3.0)});
}

}

TEST_CASE("An attempt with a residual beats one without, whichever came first", "[ik][retention]")
{
    const bool nan_feasible = GENERATE(true, false);
    const bool feasible     = GENERATE(true, false);
    const auto unmeasured   = ended(cartan::ik_status::stalled, k_nan, nan_feasible);
    const auto measured     = ended(cartan::ik_status::diverged, 100.0, feasible);
    CHECK(beats(measured, unmeasured));
    CHECK_FALSE(beats(unmeasured, measured));
    CHECK_FALSE(beats(unmeasured, ended(cartan::ik_status::diverged, k_nan, feasible)));
}

TEST_CASE("Convergence ranks before the limits, the limits before the residual", "[ik][retention]")
{
    const auto converged = ended(cartan::ik_status::converged, 1.0, false);
    const auto inside    = ended(cartan::ik_status::stalled, 0.5, true);
    const auto closer    = ended(cartan::ik_status::stalled, 0.1, false);
    const auto ranked    = {converged, inside, closer, ended(cartan::ik_status::stalled, 0.2, false), ended(cartan::ik_status::stalled, k_nan, true)};
    for (auto better = ranked.begin(); better != ranked.end(); ++better)
    {
        CHECK_FALSE(beats(*better, *better));
        for (auto worse = std::next(better); worse != ranked.end(); ++worse)
        {
            CHECK(beats(*better, *worse));
            CHECK_FALSE(beats(*worse, *better));
        }
    }
}

TEST_CASE("The wrapper keeps the attempt with a residual", "[ik][wrapper][retention]")
{
    const position_t measured_q = GENERATE(k_second, k_outside);
    const bool nan_first        = GENERATE(true, false);
    const auto chain            = cartan::testing::narrowed_ur3e_chain();
    std::vector<cartan::testing::scripted_attempt<cartan::testing::ur3e_chain>> attempts{
        {cartan::ik_status::diverged, k_first, k_nan, 1}, {cartan::ik_status::stalled, measured_q, 0.5, 1}, {cartan::ik_status::running, k_outside, 0.9, 0}};
    if (!nan_first)
    {
        std::swap(attempts[0], attempts[1]);
    }
    for (const int max_restarts : {1, 20})
    {
        const auto wrapper = cartan::testing::stepped_wrapper(chain, 2, max_restarts, attempts);
        CHECK(wrapper.status() == (max_restarts == 1 ? cartan::ik_status::stalled : cartan::ik_status::running));
        CHECK(wrapper.solution() == measured_q);
        CHECK(wrapper.error_norm() == 0.5);
    }
}

TEMPLATE_TEST_CASE("A policy drops an attempt whose pose overflowed", "[ik][retention]", cartan::projected_lm<rail_chain_t>, (cartan::restart_wrapper<rail_chain_t, cartan::lm<rail_chain_t>>))
{
    const auto chain = rail_chain();
    const cartan::se3<double> target(cartan::so3<double>::identity(), {1, 5, 0});
    TestType policy;
    policy.setup(chain, target, Eigen::Vector3d(1.5e308, 1.5e308, 0.1), {});
    REQUIRE(std::isnan(policy.error_norm()));
    while (policy.step(chain, 1).status == cartan::ik_status::running)
    {
    }
    CHECK_FALSE(policy.converged());
    CHECK(std::abs(policy.error_norm() - 5) < 1e-6);
    CHECK(cartan::testing::residual_at<double, 3>(chain, target, policy.solution()) == policy.error_norm());
}

TEMPLATE_TEST_CASE("A weight whose square overflows fails the solve where it stands", "[ik][projected_lm][weight]", double, float)
{
    using chain_t    = cartan::kinematic_chain<TestType, 6>;
    using position_t = Eigen::Vector<TestType, 6>;
    const bool use_dogleg = GENERATE(false, true);
    const auto chain      = cartan::fixtures::make_ur3e_chain<TestType>();
    const auto target     = cartan::testing::fk_at(chain, position_t(position_t::Constant(TestType(0.2)))).end_effector;
    const position_t seed = position_t::Constant(TestType(0.4));
    cartan::error_weight<TestType> weight;
    weight.weights.setConstant(std::same_as<TestType, double> ? TestType(1e155) : TestType(1e20));
    const cartan::projected_lm<chain_t> policy({.use_dogleg = use_dogleg});

    auto alone = policy;
    alone.setup(chain, target, seed, {}, weight);
    while (alone.step(chain, 1).status == cartan::ik_status::running)
    {
    }
    CHECK(alone.status() == cartan::ik_status::diverged);
    CHECK(cartan::detail::within_limits(alone.solution(), chain, TestType(0)));
    CHECK(alone.error_norm() == cartan::testing::residual_at<TestType, 6>(chain, target, alone.solution()));

    cartan::basic_ik_runner runner{policy};
    runner.setup(chain, target, seed, {}, {}, weight);
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved);
    CHECK(solved.error().reason == cartan::ik_failure::diverged);
    CHECK(solved.error().last_q == alone.solution());
    CHECK(solved.error().last_error_norm == alone.error_norm());
}

TEST_CASE("A weight whose square stays finite solves the pose", "[ik][projected_lm][weight]")
{
    const auto chain  = cartan::fixtures::make_ur3e_chain<double>();
    const auto target = cartan::testing::fk_at(chain, position_t(position_t::Constant(0.2))).end_effector;
    cartan::error_weight<double> weight;
    weight.weights.setConstant(1e150);
    cartan::projected_lm<cartan::testing::ur3e_chain> policy;
    policy.setup(chain, target, position_t::Constant(0.4), {}, weight);
    CHECK(policy.step(chain, 100).status == cartan::ik_status::converged);
}
