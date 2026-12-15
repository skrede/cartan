/// @file newton_raphson_weight_test.cpp
/// @brief A weighted newton_raphson converges about as often as projected_lm,
///        and neither a zero nor an overflowing weight gives a non-finite step.

#include "../support/kinematics_helpers.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <limits>
#include <random>
#include <vector>
#include <numbers>

namespace
{

template <typename S>
using chain_t = cartan::kinematic_chain<S, 6>;

template <typename S>
using position_t = Eigen::Vector<S, 6>;

template <typename S>
struct posed
{
    cartan::se3<S> target;
    position_t<S> seed;
};

// Seeds near a solution, since projected_lm restarts itself from a distant one
// and the comparison would count its restarts.
template <typename S>
std::vector<posed<S>> nearby_problems(const chain_t<S>& chain, int count)
{
    std::mt19937 generator(20);
    std::uniform_real_distribution<S> angle(-std::numbers::pi_v<S>, std::numbers::pi_v<S>);
    std::uniform_real_distribution<S> offset(S(-0.5), S(0.5));

    std::vector<posed<S>> problems;
    for (int i = 0; i < count; ++i)
    {
        const position_t<S> solution = position_t<S>::NullaryExpr([&] { return angle(generator); });
        const position_t<S> moved    = position_t<S>::NullaryExpr([&] { return offset(generator); });
        problems.push_back({cartan::testing::fk_at(chain, solution).end_effector, solution + moved});
    }
    return problems;
}

template <typename S>
cartan::error_weight<S> linear_weight(S linear)
{
    cartan::error_weight<S> weight{};
    weight.weights.template tail<3>().setConstant(linear);
    return weight;
}

template <typename S>
cartan::vector6<S> residual_at(const chain_t<S>& chain, const cartan::se3<S>& target, const position_t<S>& q)
{
    return (target.inverse() * cartan::testing::fk_at(chain, q).end_effector).log();
}

template <typename Policy, typename S>
Policy solved(const chain_t<S>& chain, const posed<S>& problem, S tolerance, const cartan::error_weight<S>& weight)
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

template <typename Policy, typename S>
int converged_count(const chain_t<S>& chain, const std::vector<posed<S>>& problems, S tolerance, S linear)
{
    int converged = 0;
    for (const auto& problem : problems)
    {
        const auto policy = solved<Policy>(chain, problem, tolerance, linear_weight(linear));
        if (policy.converged())
        {
            const auto residual = residual_at(chain, problem.target, policy.solution());
            CHECK(residual.template head<3>().norm() < tolerance);
            CHECK(residual.template tail<3>().norm() < tolerance);
            ++converged;
        }
    }
    return converged;
}

template <typename S>
void check_about_as_often(int count, S tolerance, S linear)
{
    const auto chain     = cartan::fixtures::make_ur5_like_chain<S>();
    const auto problems  = nearby_problems(chain, count);
    const int newton     = converged_count<cartan::newton_raphson<chain_t<S>>>(chain, problems, tolerance, linear);
    const int restarting = converged_count<cartan::projected_lm<chain_t<S>>>(chain, problems, tolerance, linear);
    CAPTURE(linear, newton, restarting);
    CHECK(restarting > 0);
    CHECK(10 * newton >= 9 * restarting);
}

template <typename S>
cartan::newton_raphson<chain_t<S>> finite_solve(const chain_t<S>& chain, const posed<S>& problem, const cartan::error_weight<S>& weight)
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
    CHECK(solved<policy_t>(chain, problems.front(), 1e-6, linear_weight(10.0)).converged());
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
        CHECK(residual_at(chain, problem.target, policy.solution()).template tail<3>().norm() >= S(1e-4));
    }
}

TEMPLATE_TEST_CASE("A weight the step cannot be computed with stalls the solve", "[ik][newton_raphson][weight]", double, float)
{
    using S            = TestType;
    const S largest    = std::numeric_limits<S>::max();
    const S linear     = GENERATE_COPY(std::sqrt(largest) / 2, largest);
    const auto chain   = cartan::fixtures::make_ur5_like_chain<S>();
    const auto problem = nearby_problems(chain, 1).front();
    CHECK(finite_solve(chain, problem, linear_weight(linear)).status() == cartan::ik_status::stalled);
}
