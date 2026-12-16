/// @file lbfgsb_weight_test.cpp
/// @brief lbfgsb converges about as often when the error weight is scaled as a whole
///        or raised on the position, and returns finite configurations at extreme weights.

#include "../support/nearby_problems.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <concepts>

namespace
{

constexpr int k_problems = 100;

template <typename S>
int converged_at(const cartan::error_weight<S>& weight)
{
    using chain_t     = cartan::kinematic_chain<S, 6>;
    const auto chain  = cartan::fixtures::make_ur5_like_chain<S>();
    const S tolerance = std::same_as<S, double> ? S(1e-6) : S(1e-4);
    int converged     = 0;
    for (const auto& problem : cartan::testing::nearby_problems(chain, k_problems))
    {
        const auto policy = cartan::testing::solved<cartan::lbfgsb<chain_t>>(chain, problem, tolerance, weight);
        REQUIRE(policy.solution().allFinite());
        REQUIRE(std::isfinite(policy.error_norm()));
        converged += policy.converged() ? 1 : 0;
    }
    return converged;
}

template <typename S>
void check_about_as_often_as_unweighted(S angular, S linear)
{
    const int unweighted = converged_at(cartan::testing::weighted(S(1), S(1)));
    const int converged  = converged_at(cartan::testing::weighted(angular, linear));
    CAPTURE(angular, linear, unweighted, converged);
    CHECK(10 * converged >= 9 * unweighted);
}

}

TEMPLATE_TEST_CASE("lbfgsb reaches most nearby targets", "[ik][lbfgsb][weight]", double, float)
{
    using S = TestType;
    CHECK(converged_at(cartan::testing::weighted(S(1), S(1))) >= 85);
}

TEMPLATE_TEST_CASE("A uniform weight leaves lbfgsb converging about as often", "[ik][lbfgsb][weight]", double, float)
{
    using S         = TestType;
    const S uniform = GENERATE(S(0.001), S(0.01), S(0.1), S(10));
    check_about_as_often_as_unweighted(uniform, uniform);
}

TEMPLATE_TEST_CASE("A raised linear weight leaves lbfgsb converging about as often", "[ik][lbfgsb][weight]", double, float)
{
    using S = TestType;
    check_about_as_often_as_unweighted(S(1), GENERATE(S(2), S(10)));
}

TEST_CASE("lbfgsb returns finite configurations at extreme uniform weights", "[ik][lbfgsb][weight]")
{
    const float uniform = GENERATE(1e-6F, 1e4F);
    converged_at(cartan::testing::weighted(uniform, uniform));
}
