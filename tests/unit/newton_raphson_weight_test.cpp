/// @file newton_raphson_weight_test.cpp
/// @brief A weighted newton_raphson converges about as often as projected_lm,
///        and neither a zero nor an overflowing weight gives a non-finite step.

#include "../support/nearby_problems.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <limits>

namespace
{

template <typename S>
using chain_t = cartan::kinematic_chain<S, 6>;

template <typename S>
using problem_t = cartan::testing::nearby_problem<chain_t<S>>;

using cartan::testing::solved;
using cartan::testing::weighted;
using cartan::testing::converged_count;
using cartan::testing::nearby_problems;

template <typename S>
void check_about_as_often(int count, S tolerance, S linear)
{
    const auto chain     = cartan::fixtures::make_ur5_like_chain<S>();
    const auto problems  = nearby_problems(chain, count);
    const auto weight    = weighted(S(1), linear);
    const int newton     = converged_count<cartan::newton_raphson<chain_t<S>>>(chain, problems, tolerance, weight);
    const int restarting = converged_count<cartan::projected_lm<chain_t<S>>>(chain, problems, tolerance, weight);
    CAPTURE(linear, newton, restarting);
    CHECK(restarting > 0);
    CHECK(10 * newton >= 9 * restarting);
}

template <typename S>
cartan::newton_raphson<chain_t<S>> finite_solve(const chain_t<S>& chain, const problem_t<S>& problem, const cartan::error_weight<S>& weight)
{
    cartan::newton_raphson<chain_t<S>> policy;
    policy.setup(chain, problem.target, problem.seed, {.position_tol = S(1e-4), .orientation_tol = S(1e-4)}, weight);
    while (policy.status() == cartan::ik_status::running)
    {
        policy.step(chain, 1);
        REQUIRE(policy.solution().allFinite());
        REQUIRE(std::isfinite(policy.error_norm()));
    }
    return policy;
}

}

TEST_CASE("A linear weight leaves newton_raphson converging about as often as projected_lm", "[ik][newton_raphson][weight]")
{
    check_about_as_often(300, 1e-6, GENERATE(0.1, 1.0, 10.0, 100.0));
}

TEST_CASE("A linear weight leaves newton_raphson converging in single precision", "[ik][newton_raphson][weight]")
{
    check_about_as_often(100, 1e-4F, 10.0F);
}

TEST_CASE("Restarts of a weighted newton_raphson reach the target", "[ik][newton_raphson][weight][restart]")
{
    using policy_t      = cartan::restart_wrapper<chain_t<double>, cartan::newton_raphson<chain_t<double>>>;
    const auto chain    = cartan::fixtures::make_ur5_like_chain<double>();
    const auto problems = nearby_problems(chain, 1);
    CHECK(solved<policy_t>(chain, problems.front(), 1e-6, weighted(1.0, 10.0)).converged());
}

TEMPLATE_TEST_CASE("A zero weight keeps every iterate finite and the convergence test raw", "[ik][newton_raphson][weight]", double, float)
{
    using S           = TestType;
    const int dropped = GENERATE(1, 3);
    const auto chain  = cartan::fixtures::make_ur5_like_chain<S>();
    auto weight       = cartan::error_weight<S>{};
    weight.weights.tail(dropped).setZero();

    for (const auto& problem : nearby_problems(chain, 25))
    {
        const auto policy = finite_solve(chain, problem, weight);
        CHECK_FALSE(policy.converged());
        CHECK(cartan::testing::residual_at(chain, problem, policy.solution()).template tail<3>().norm() >= S(1e-4));
    }
}

TEMPLATE_TEST_CASE("A weight the step cannot be computed with stalls the solve", "[ik][newton_raphson][weight]", double, float)
{
    using S            = TestType;
    const S largest    = std::numeric_limits<S>::max();
    const S linear     = GENERATE_COPY(std::sqrt(largest) / 2, largest);
    const auto chain   = cartan::fixtures::make_ur5_like_chain<S>();
    const auto problem = nearby_problems(chain, 1).front();
    CHECK(finite_solve(chain, problem, weighted(S(1), linear)).status() == cartan::ik_status::stalled);
}
