/// @file projected_lm_weight_test.cpp
/// @brief projected_lm converges in single precision about as often at a small or a
///        large linear weight as at the unit weight.

#include "../support/nearby_problems.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/solver/projected_lm.h>

#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

namespace
{

using chain_t  = cartan::kinematic_chain<float, 6>;
using policy_t = cartan::projected_lm<chain_t>;

constexpr int k_problems = 100;

int converged_at(float linear)
{
    const auto chain    = cartan::fixtures::make_ur5_like_chain<float>();
    const auto problems = cartan::testing::nearby_problems(chain, k_problems);
    return cartan::testing::converged_count<policy_t>(chain, problems, 1e-4F, cartan::testing::weighted(1.0F, linear));
}

}

TEST_CASE("projected_lm reaches nearly every nearby target in single precision", "[ik][projected_lm][weight]")
{
    CHECK(converged_at(1.0F) >= 95);
}

TEST_CASE("A linear weight leaves projected_lm converging in single precision", "[ik][projected_lm][weight]")
{
    const float linear   = GENERATE(0.1F, 10.0F, 100.0F);
    const int unweighted = converged_at(1.0F);
    const int converged  = converged_at(linear);
    CAPTURE(linear, unweighted, converged);
    CHECK(10 * converged >= 9 * unweighted);
}
