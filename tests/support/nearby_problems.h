#ifndef HPP_GUARD_CARTAN_TESTS_SUPPORT_NEARBY_PROBLEMS_H
#define HPP_GUARD_CARTAN_TESTS_SUPPORT_NEARBY_PROBLEMS_H

#include "kinematics_helpers.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/types.h>

#include <cartan/lie/se3.h>

#include <catch2/catch_test_macros.hpp>

#include <random>
#include <vector>
#include <numbers>

namespace cartan::testing
{

template <typename Chain>
struct nearby_problem
{
    using scalar_type   = typename Chain::scalar_type;
    using position_type = Eigen::Vector<scalar_type, Chain::joints>;

    cartan::se3<scalar_type> target;
    position_type seed;
};

// Scaled by hand because std::uniform_real_distribution may draw different values
// in each standard library.
template <typename Position>
Position drawn_within(double bound, std::mt19937& generator)
{
    Position drawn;
    for (auto& value : drawn)
    {
        const double unit = static_cast<double>(generator()) / 4294967296.0;
        value             = static_cast<typename Position::Scalar>(bound * (2.0 * unit - 1.0));
    }
    return drawn;
}

// Seeds near a solution, since projected_lm restarts itself from a distant one
// and a comparison of policies would count its restarts.
template <typename Chain>
std::vector<nearby_problem<Chain>> nearby_problems(const Chain& chain, int count)
{
    using position_t = typename nearby_problem<Chain>::position_type;

    std::mt19937 generator(20);
    std::vector<nearby_problem<Chain>> problems;
    for (int i = 0; i < count; ++i)
    {
        const auto solution = drawn_within<position_t>(std::numbers::pi, generator);
        const auto moved    = drawn_within<position_t>(0.5, generator);
        problems.push_back({fk_at(chain, solution).end_effector, solution + moved});
    }
    return problems;
}

template <typename S>
cartan::error_weight<S> weighted(S angular, S linear)
{
    cartan::error_weight<S> weight{};
    weight.weights.template head<3>().setConstant(angular);
    weight.weights.template tail<3>().setConstant(linear);
    return weight;
}

template <typename Policy, typename Chain, typename S>
Policy solved(const Chain& chain, const nearby_problem<Chain>& problem, S tolerance, const cartan::error_weight<S>& weight)
{
    Policy policy;
    policy.setup(chain, problem.target, problem.seed, {.position_tol = tolerance, .orientation_tol = tolerance}, weight);
    for (int i = 0; i < 100 && policy.status() == cartan::ik_status::running; ++i)
    {
        policy.step(chain, 100);
    }
    REQUIRE(policy.status() != cartan::ik_status::running);
    return policy;
}

template <typename Chain, typename S>
cartan::vector6<S> residual_at(const Chain& chain, const nearby_problem<Chain>& problem, const Eigen::Vector<S, Chain::joints>& q)
{
    return (problem.target.inverse() * fk_at(chain, q).end_effector).log();
}

/// How many of the problems converge, each solution checked by forward kinematics.
template <typename Policy, typename Chain, typename S>
int converged_count(const Chain& chain, const std::vector<nearby_problem<Chain>>& problems, S tolerance, const cartan::error_weight<S>& weight)
{
    int converged = 0;
    for (const auto& problem : problems)
    {
        const auto policy = solved<Policy>(chain, problem, tolerance, weight);
        if (policy.converged())
        {
            const auto residual = residual_at(chain, problem, policy.solution());
            CHECK(residual.template head<3>().norm() < tolerance);
            CHECK(residual.template tail<3>().norm() < tolerance);
            ++converged;
        }
    }
    return converged;
}

}

#endif
