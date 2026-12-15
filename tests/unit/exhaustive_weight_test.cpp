/// @file exhaustive_weight_test.cpp
/// @brief The exhaustive runner solves every restart with the weight it is given,
///        judges solutions by the raw tolerances, and refuses a malformed weight.

#include "../support/kinematics_helpers.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/exhaustive_ik_runner.h>
#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <limits>
#include <cstddef>
#include <numbers>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using policy_t   = cartan::projected_lm<chain_t>;
using runner_t   = cartan::exhaustive_ik_runner<chain_t, policy_t>;
using position_t = Eigen::Vector<double, 6>;
using weight_t   = cartan::error_weight<double>;
using options_t  = cartan::exhaustive_options<double>;

struct problem
{
    chain_t chain              = cartan::fixtures::make_ur5_like_chain<double>();
    cartan::se3<double> target = cartan::testing::fk_at(chain, position_t{0.3, -0.5, 0.8, 0.1, -0.4, 0.7}).end_effector;
    position_t seed            = position_t::Zero();
    cartan::convergence_criteria<double> criteria{1e-6, 1e-6, 100, 1000};
};

weight_t linear_weight(double linear)
{
    weight_t weight{};
    weight.weights.tail<3>().setConstant(linear);
    return weight;
}

/// The restart the runner numbers `index`, driven by hand.
policy_t restart(const problem& posed, int index, const weight_t& weight)
{
    const cartan::halton_seed_generator<chain_t> seeds{posed.chain, posed.seed};
    policy_t policy;
    policy.setup(posed.chain, posed.target, index == 0 ? posed.seed : seeds(index - 1), posed.criteria, weight);
    policy.step(posed.chain, posed.criteria.max_iterations_per_attempt);
    return policy;
}

bool equal_up_to_turns(const position_t& a, const position_t& b)
{
    const position_t turns = (a - b) / (2 * std::numbers::pi);
    return (turns.array() - turns.array().round()).abs().maxCoeff() < 1e-12;
}

}

TEST_CASE("Every restart of an enumeration is solved with the weight", "[ik][exhaustive][weight]")
{
    const problem posed;
    const int restarts = GENERATE(1, 20);
    const auto found   = runner_t{}.solve(posed.chain, posed.target, posed.seed, posed.criteria, {.max_restarts = restarts, .dedup_tolerance = 0.0}, linear_weight(10.0));
    REQUIRE_FALSE(found.failure.has_value());
    REQUIRE(static_cast<int>(found.solutions.size()) == restarts);

    int changed_by_the_weight = 0;
    for (const auto& solution : found.solutions)
    {
        const auto weighted   = restart(posed, solution.solver_index, linear_weight(10.0));
        const auto unweighted = restart(posed, solution.solver_index, weight_t{});
        CHECK(solution.iterations == weighted.iterations());
        CHECK(solution.final_error_norm == weighted.error_norm());
        CHECK(equal_up_to_turns(solution.solution.position, weighted.solution()));
        changed_by_the_weight += weighted.error_norm() != unweighted.error_norm() ? 1 : 0;
    }
    CHECK(changed_by_the_weight == restarts);
}

TEST_CASE("A weighted enumeration finds distinct solutions that meet the raw tolerances", "[ik][exhaustive][weight]")
{
    const problem posed;
    const auto found = runner_t{}.solve(posed.chain, posed.target, posed.seed, posed.criteria, {}, linear_weight(10.0));
    CHECK(found.restarts_attempted == 100);
    CHECK(found.solutions.size() >= 2);
    for (const auto& solution : found.solutions)
    {
        const auto reached  = cartan::testing::fk_at(posed.chain, solution.solution.position).end_effector;
        const auto residual = (posed.target.inverse() * reached).log();
        CHECK(residual.head<3>().norm() < posed.criteria.orientation_tol);
        CHECK(residual.tail<3>().norm() < posed.criteria.position_tol);
    }
}

TEST_CASE("An enumeration without a weight is one with the unit weight", "[ik][exhaustive][weight]")
{
    const problem posed;
    const auto plain = runner_t{}.solve(posed.chain, posed.target, posed.seed, posed.criteria);
    const auto unit  = runner_t{}.solve(posed.chain, posed.target, posed.seed, posed.criteria, options_t{}, weight_t{});
    REQUIRE(plain.solutions.size() == unit.solutions.size());
    CHECK(plain.solutions_before_dedup == unit.solutions_before_dedup);
    for (std::size_t i = 0; i < plain.solutions.size(); ++i)
    {
        CHECK(plain.solutions[i].iterations == unit.solutions[i].iterations);
        CHECK(plain.solutions[i].solution.position == unit.solutions[i].solution.position);
    }
}

TEST_CASE("A malformed weight is refused before the first restart", "[ik][exhaustive][weight][refusal]")
{
    const problem posed;
    const double bad = GENERATE(-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity());
    const auto found = runner_t{}.solve(posed.chain, posed.target, posed.seed, posed.criteria, {}, linear_weight(bad));
    CHECK(found.failure == (std::isfinite(bad) ? cartan::ik_failure::invalid_tolerance : cartan::ik_failure::non_finite_input));
    CHECK(found.restarts_attempted == 0);
    CHECK(found.solutions.empty());
}
