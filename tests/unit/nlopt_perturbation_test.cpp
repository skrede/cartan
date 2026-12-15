/// @file nlopt_perturbation_test.cpp
/// @brief A restart of an NLopt policy starts from a finite configuration inside
///        the joint limits, whatever bounds the chain carries.

#ifdef CARTAN_EXAMPLE_HAS_NLOPT

#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan_examples/nlopt/nlopt_slsqp.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <vector>
#include <cstddef>
#include <algorithm>

namespace
{

constexpr double inf = std::numeric_limits<double>::infinity();

using axis   = cartan::screw_axis<double>;
using chain3 = cartan::kinematic_chain<double, 3>;
using chain6 = cartan::kinematic_chain<double, 6>;

chain3 turn_rail_turn(const std::array<cartan::joint_limits<double>, 3>& limits)
{
    const cartan::se3<double> home(cartan::so3<double>::identity(), {0.8, 0.2, 0.3});
    return {home, {axis::revolute({0, 0, 1}, {0, 0, 0}), axis::prismatic({1, 0, 0}), axis::revolute({0, 1, 0}, {0.5, 0, 0.3})}, limits};
}

chain6 unbounded_arm()
{
    const auto arm = cartan::fixtures::make_ur3e_chain<double>();
    auto limits    = arm.limits();
    limits.fill(cartan::testing::limits(-inf, inf));
    return {arm.home(), arm.axes(), limits};
}

}

TEST_CASE("A perturbation is finite and inside the limits on unbounded joints", "[ik][nlopt][unbounded]")
{
    const auto open  = cartan::testing::limits(-inf, inf);
    const auto chain = turn_rail_turn({open, open, cartan::testing::limits(-1.0, inf)});
    std::mt19937 rng(7);
    for (int i = 0; i < 1000; ++i)
    {
        std::vector<double> x{0.1, 0.2, 0.3};
        cartan_examples::detail::perturb_nlopt_solution<double, 3>(x, chain, 0.5, rng);
        INFO("draw " << i << ": " << x[0] << ' ' << x[1] << ' ' << x[2]);
        CHECK(std::ranges::all_of(x, [](double value) { return std::isfinite(value); }));
        CHECK(x[2] >= -1.0);
    }
}

TEST_CASE("A perturbation on bounded joints is the scaled joint range", "[ik][nlopt]")
{
    const std::array<double, 3> lower{-2.0, -0.25, -1.0};
    const std::array<double, 3> upper{1.0, 0.5, 3.0};
    const auto chain = turn_rail_turn({cartan::testing::limits(lower[0], upper[0]),
        cartan::testing::limits(lower[1], upper[1]), cartan::testing::limits(lower[2], upper[2])});
    std::mt19937 rng(7);
    std::mt19937 twin(7);
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    for (int i = 0; i < 100; ++i)
    {
        const std::vector<double> start{0.1, 0.2, 0.3};
        std::vector<double> x = start;
        cartan_examples::detail::perturb_nlopt_solution<double, 3>(x, chain, 0.5, rng);
        for (std::size_t joint = 0; joint < 3; ++joint)
        {
            const double moved = start[joint] + dist(twin) * 0.5 * (upper[joint] - lower[joint]);
            CHECK_THAT(x[joint], Catch::Matchers::WithinAbs(std::clamp(moved, lower[joint], upper[joint]), 1e-14));
        }
    }
}

TEST_CASE("nlopt_slsqp ends at a finite configuration on an arm without limits", "[ik][nlopt][unbounded]")
{
    const auto chain = unbounded_arm();
    std::mt19937 rng(11);
    for (int i = 0; i < 20; ++i)
    {
        const auto target = cartan::fixtures::random_reachable_target(chain, rng);
        const auto seed   = cartan::fixtures::random_joint_config(chain, rng);
        cartan_examples::nlopt_slsqp<chain6> policy;
        policy.setup(chain, target, seed, cartan::convergence_criteria<double>{});
        policy.step(chain, 100);
        INFO("solve " << i << ", restarts " << policy.nlopt_restart_count());
        CHECK(policy.solution().allFinite());
    }
}

#else

#include <catch2/catch_test_macros.hpp>

TEST_CASE("NLopt perturbation tests skipped - NLopt not available", "[ik][nlopt]")
{
    WARN("NLopt not available - perturbation tests skipped");
}

#endif
