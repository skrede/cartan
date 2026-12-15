/// @file exhaustive_topology_test.cpp
/// @brief The exhaustive runner deduplicates, ranks and returns solutions by the
///        joint distance of the chain, and refuses a length it cannot divide by.

#include "../support/scripted_policy.h"
#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/ur5_like_chain.h"
#include "../fixtures/chain_factories.h"
#include "../fixtures/prismatic_chains.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/exhaustive_ik_runner.h>
#include <cartan/serial/ik/solver/detail/solution_ranking.h>

#include <cartan/serial/chain/joint_state.h>
#include <cartan/serial/chain/joint_limits.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <limits>
#include <vector>
#include <cstddef>
#include <numbers>
#include <iterator>
#include <algorithm>

namespace
{

constexpr double pi  = std::numbers::pi;
constexpr double inf = std::numeric_limits<double>::infinity();

using limit_t   = cartan::joint_limits<double>;
using chain_3r  = cartan::kinematic_chain<double, 3>;
using chain_6r  = cartan::kinematic_chain<double, 6>;
using chain_4   = cartan::kinematic_chain<double, 4>;
using vector_3  = Eigen::Vector3d;
using vector_4  = Eigen::Vector4d;
using vector_6  = Eigen::Vector<double, 6>;
using options_t = cartan::exhaustive_options<double>;

chain_3r planar_3r(const limit_t& limit)
{
    const auto base = cartan::fixtures::make_3r_planar_chain<double>();
    return chain_3r(base.home(), base.axes(), {limit, limit, limit});
}

chain_6r unbounded_6r()
{
    const auto limit = cartan::testing::limits(-inf, inf);
    return cartan::fixtures::make_ur5_like_chain<double>({limit, limit, limit, limit, limit, limit});
}

template <typename Chain, typename Vector>
cartan::exhaustive_result<double, Chain::joints> enumerate(const Chain& chain, const Vector& target_q, const Vector& seed, const options_t& options)
{
    const auto target = cartan::testing::fk_at(chain, target_q).end_effector;
    return cartan::exhaustive_ik_runner<Chain, cartan::projected_lm<Chain>>{}.solve(chain, target, seed, {}, options);
}

template <typename Vector>
bool differ_by_turns(const Vector& a, const Vector& b)
{
    const Vector turns = (a - b) / (2 * pi);
    const Vector whole = turns.array().round().matrix();
    return (turns - whole).norm() < 1e-4 && whole.norm() > 0.5;
}

template <typename Solutions>
int turn_pairs(const Solutions& solutions)
{
    int pairs = 0;
    for (auto a = solutions.begin(); a != solutions.end(); ++a)
    {
        pairs += static_cast<int>(std::count_if(solutions.begin(), a, [&](const auto& b) { return differ_by_turns(a->solution.position, b.solution.position); }));
    }
    return pairs;
}

struct next_outcome : cartan::testing::scripted_policy<chain_4>
{
    inline static std::size_t constructed = 0;

    next_outcome()
        : scripted_policy({outcome(constructed++ % 2 == 0 ? 0.2 : 0.205)})
    {
    }

    static attempt_type outcome(double prismatic)
    {
        return {.status = cartan::ik_status::converged, .position = vector_4(0.1, prismatic, 0.3, 0.4), .residual = 1e-3, .units = 1};
    }
};

cartan::ik_result<double, 3> solution_at(double a, double b, double c)
{
    return {.solution = cartan::joint_state<double, 3>::from_position(vector_3(a, b, c))};
}

}

TEST_CASE("A planar pose with two arm configurations is reported twice", "[ik][exhaustive][wrap]")
{
    const auto chain     = planar_3r(cartan::testing::limits(-inf, inf));
    const vector_3 seed  = GENERATE(vector_3(0.0, 0.0, 0.0), vector_3(9.0, -4.0, 20.0));
    const auto solutions = enumerate(chain, vector_3(0.3, -0.5, 0.7), seed, {.max_restarts = 200}).solutions;

    CHECK(solutions.size() == 2);
    CHECK(turn_pairs(solutions) == 0);
    for (const auto& found : solutions)
    {
        CHECK((found.solution.position - seed).cwiseAbs().maxCoeff() <= pi + 1e-12);
    }
}

TEST_CASE("Turns on a joint with a finite bound stay distinct solutions", "[ik][exhaustive][wrap]")
{
    const auto limit = GENERATE(cartan::testing::limits(-3 * pi, 3 * pi), cartan::testing::limits(-1.0, inf));
    CHECK(turn_pairs(enumerate(planar_3r(limit), vector_3(0.3, -0.5, 0.7), vector_3(0.0, 0.0, 0.0), {.max_restarts = 200}).solutions) > 0);
}

TEST_CASE("Returned configurations are in order of their distance to the seed", "[ik][exhaustive][ranking]")
{
    const auto ranking = GENERATE(cartan::ranking_strategy::distance_to_seed, cartan::ranking_strategy::mid_range);
    const vector_6 seed(2.0, -1.0, 4.0, 0.5, -2.5, 1.0);
    const auto solutions = enumerate(unbounded_6r(), vector_6(0.5, -0.9, 1.3, -0.6, 0.4, 1.7), seed, {.max_restarts = 100, .ranking = ranking}).solutions;

    REQUIRE(solutions.size() > 2);
    CHECK(std::ranges::is_sorted(solutions, {}, [&](const auto& found) { return (found.solution.position - seed).norm(); }));
}

TEST_CASE("mid_range reads the joints with two finite bounds, then the distance to the seed", "[ik][exhaustive][ranking]")
{
    const auto base = planar_3r(cartan::testing::limits(-inf, inf));
    const chain_3r chain(base.home(), base.axes(), {cartan::testing::limits(-inf, inf), cartan::testing::limits(0.0, 2.0), cartan::testing::limits(-1.0, inf)});

    std::vector solutions{solution_at(0.1, 1.5, 0.0), solution_at(2.0, 1.25, 0.0), solution_at(0.1, 0.75, 1.0), solution_at(3.0, 1.0, 9.0)};
    cartan::detail::rank_solutions(solutions, vector_3(0.0, 1.0, 0.0), chain, cartan::ranking_strategy::mid_range, 1.0);

    std::vector<double> order;
    std::ranges::transform(solutions, std::back_inserter(order), [](const auto& ranked) { return ranked.solution.position(1); });
    CHECK(order == std::vector{1.0, 0.75, 1.25, 1.5});
}

TEST_CASE("Solutions that tie keep the order they were found in", "[ik][exhaustive][ranking]")
{
    std::vector<cartan::ik_result<double, 3>> solutions(40, solution_at(0.5, 0.5, 0.5));
    for (std::size_t i = 0; i < solutions.size(); ++i)
    {
        solutions[i].solver_index = static_cast<int>(i);
    }
    const auto ranking = GENERATE(cartan::ranking_strategy::distance_to_seed, cartan::ranking_strategy::min_error, cartan::ranking_strategy::mid_range);
    cartan::detail::rank_solutions(solutions, vector_3(0.0, 0.0, 0.0), planar_3r(cartan::testing::limits(-1.0, 1.0)), ranking, 1.0);
    CHECK(std::ranges::is_sorted(solutions, {}, &cartan::ik_result<double, 3>::solver_index));
}

TEST_CASE("The length decides whether a prismatic displacement is a duplicate", "[ik][exhaustive][length]")
{
    const auto chain  = cartan::fixtures::make_rppr_signed_chain<double>();
    const auto target = cartan::testing::fk_at(chain, vector_4(0.1, 0.2, 0.3, 0.4)).end_effector;
    const auto found  = [&](double length)
    {
        next_outcome::constructed = 0;
        const options_t options{.max_restarts = 2, .characteristic_length = length};
        return cartan::exhaustive_ik_runner<chain_4, next_outcome>{}.solve(chain, target, vector_4(0.0, 0.0, 0.0, 0.0), {.position_tol = 0.01}, options);
    };
    CHECK(found(0.1).solutions.size() == 2);
    CHECK(found(10.0).solutions.size() == 1);
    CHECK(found(10.0).solutions_before_dedup == 2);
}

TEST_CASE("A length that cannot divide is refused before the first restart", "[ik][exhaustive][length]")
{
    const double length = GENERATE(0.0, -1.0, inf, std::numeric_limits<double>::quiet_NaN());
    const auto chain    = planar_3r(cartan::testing::limits(-pi, pi));
    const auto result   = enumerate(chain, vector_3(0.3, -0.5, 0.7), vector_3(0.0, 0.0, 0.0), {.characteristic_length = length});

    CHECK(result.failure == cartan::ik_failure::unsupported_configuration);
    CHECK(result.restarts_attempted == 0);
    CHECK(result.solutions.empty());
}
