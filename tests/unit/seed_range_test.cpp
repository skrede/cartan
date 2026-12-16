/// @file seed_range_test.cpp
/// @brief Any halton_seed gives every start a seed of its own, and finite joint
///        limits whose range overflows are seeded and solved like infinite ones.

#include "../support/seed_recorder.h"
#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/solvers.h>
#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/exhaustive_ik_runner.h>
#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <set>
#include <limits>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <concepts>
#include <algorithm>

namespace
{

template <typename Scalar>
using chain_of = cartan::kinematic_chain<Scalar, 6>;

template <typename Scalar>
using vector_of = Eigen::Vector<Scalar, 6>;

using chain_t    = chain_of<double>;
using position_t = vector_of<double>;
using recorder_t = cartan::testing::seed_recorder<cartan::lm<chain_t>>;

constexpr std::uint32_t k_seed_period = std::uint32_t{1} << 30;

const chain_t k_chain = cartan::fixtures::make_ur3e_chain<double>();
const cartan::se3<double> k_unreachable(cartan::so3<double>::identity(), {5, 5, 5});

template <typename Runner>
void solve_unreachable(Runner& runner, unsigned int halton_seed)
{
    runner.setup(k_chain, k_unreachable, position_t::Zero(), {1e-6, 1e-6, 20, 600}, {.objective = cartan::ik_objective::min_error_norm, .halton_seed = halton_seed});
    REQUIRE_FALSE(runner.solve().has_value());
}

std::vector<position_t> seeds_of_starts(unsigned int halton_seed)
{
    recorder_t recorder;
    cartan::basic_ik_runner runner{recorder};
    solve_unreachable(runner, halton_seed);
    return *recorder.seeds;
}

template <typename Scalar>
chain_of<Scalar> with_symmetric_limits(Scalar bound)
{
    const auto base = cartan::fixtures::make_ur3e_chain<Scalar>();
    auto limits     = base.limits();
    limits.fill(cartan::testing::limits(-bound, bound));
    return {base.home(), base.axes(), limits};
}

template <typename Scalar>
cartan::convergence_criteria<Scalar> criteria_of()
{
    const Scalar tolerance = std::same_as<Scalar, float> ? Scalar(1e-4) : Scalar(1e-6);
    return {tolerance, tolerance, 100, 2000};
}

template <typename Runner, typename Scalar>
void check_reaches(const chain_of<Scalar>& chain, const cartan::se3<Scalar>& target)
{
    Runner runner;
    runner.setup(chain, target, vector_of<Scalar>::Zero(), criteria_of<Scalar>(), {.objective = cartan::ik_objective::max_manipulability});
    const auto solved = runner.solve();
    REQUIRE(solved.has_value());
    const auto reached = cartan::testing::fk_at(chain, solved->solution.position).end_effector;
    CHECK((reached.inverse() * target).log().norm() < Scalar(1e-3));
}

}

TEST_CASE("Every start has a seed of its own for any halton_seed", "[ik][runner][seed]")
{
    const auto halton_seed = GENERATE(2147483647u, 2147483648u, 3000000000u, 4294967295u);
    CAPTURE(halton_seed);
    const auto seeds = seeds_of_starts(halton_seed);
    std::set<std::vector<double>> distinct;
    std::ranges::for_each(seeds, [&](const position_t& seed) { distinct.emplace(seed.begin(), seed.end()); });
    REQUIRE(seeds.size() > 20);
    CHECK(distinct.size() == seeds.size());

    recorder_t second;
    cartan::basic_ik_runner race{cartan::lm<chain_t>{}, second};
    solve_unreachable(race, halton_seed);
    REQUIRE(second.seeds->size() == 1);
    CHECK(second.seeds->front() == seeds[1]);
}

TEST_CASE("halton_seed is taken modulo 2^30", "[ik][runner][seed]")
{
    const auto halton_seed = GENERATE(0u, 42u, 1000000u, k_seed_period - 1);
    CAPTURE(halton_seed);
    const auto seeds = seeds_of_starts(halton_seed);
    CHECK(seeds_of_starts(halton_seed + k_seed_period) == seeds);
    CHECK(seeds_of_starts(halton_seed + 3 * k_seed_period) == seeds);
}

TEST_CASE("A seed is the element of the sequence at its index", "[ik][seed]")
{
    using generator_t = cartan::halton_seed_generator<chain_t>;
    const auto index  = GENERATE(0u, 42u, 1000000u, k_seed_period - 1, k_seed_period, generator_t::period - 1);
    const generator_t seeds{k_chain, position_t::Zero()};
    const position_t seed = seeds(index);
    for (int j = 0; j < 6; ++j)
    {
        const auto limit     = k_chain.limits()[static_cast<std::size_t>(j)];
        const double element = cartan::halton_element<double>(static_cast<int>(index) + generator_t::skip_count + 1, generator_t::bases[static_cast<std::size_t>(j)]);
        CHECK(seed[j] == limit.position_min() + element * (limit.position_max() - limit.position_min()));
    }
    CHECK(seeds(index + generator_t::period) == seed);
}

TEMPLATE_TEST_CASE("Finite limits whose range overflows are solved like infinite ones", "[ik][runner][limits][seed]", double, float)
{
    using chain_type  = chain_of<TestType>;
    const auto bound  = GENERATE(std::numeric_limits<TestType>::infinity(), std::numeric_limits<TestType>::max());
    const auto chain  = with_symmetric_limits<TestType>(bound);
    const auto target = cartan::testing::fk_at(chain, position_t{0.3, -0.5, 0.8, 0.1, -0.4, 0.7}.cast<TestType>()).end_effector;
    CAPTURE(bound);
    SECTION("by one policy")
    {
        check_reaches<cartan::basic_ik_runner<cartan::lm<chain_type>>>(chain, target);
    }
    SECTION("by a race")
    {
        check_reaches<cartan::dual_ik_runner<chain_type>>(chain, target);
    }
    SECTION("by the exhaustive runner")
    {
        cartan::exhaustive_ik_runner<chain_type, cartan::lm<chain_type>> runner;
        const auto found = runner.solve(chain, target, vector_of<TestType>::Zero(), criteria_of<TestType>(), {.max_restarts = 10});
        CHECK_FALSE(found.failure.has_value());
        CHECK_FALSE(found.solutions.empty());
    }
}
