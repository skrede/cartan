/// @file policy_residual_test.cpp
/// @brief While a solve runs, and where it fails, the residual a policy reports
///        is the one forward kinematics gives at the configuration it returns,
///        under every built-in limits policy.

#include "../support/kinematics_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/policy/limits_policy.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/joint_state.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <cmath>
#include <tuple>
#include <random>
#include <vector>
#include <cstddef>
#include <algorithm>

namespace
{

template <int N>
using chain_t = cartan::kinematic_chain<double, N>;

template <int N>
using position_t = typename cartan::joint_state<double, N>::position_type;

template <template <typename, typename> class Policy, typename Limits, int Targets>
struct under
{
    static constexpr int targets = Targets;

    template <int N>
    using policy = Policy<chain_t<N>, Limits>;
};

template <template <typename, typename> class Policy, int Targets>
using under_each_limit = std::tuple<under<Policy, cartan::no_limits, Targets>, under<Policy, cartan::clamp_limits, Targets>, under<Policy, cartan::null_space_limits, Targets>>;

template <typename Chain, typename Limits>
using newton_raphson = cartan::newton_raphson<Chain, Limits>;

using native_policies = decltype(std::tuple_cat(under_each_limit<cartan::dls, 100>{}, under_each_limit<cartan::lm, 25>{}, under_each_limit<newton_raphson, 25>{},
                                                under_each_limit<cartan::lbfgsb, 25>{}, under_each_limit<cartan::projected_lm, 25>{}));

template <int N>
struct problem
{
    cartan::se3<double> target;
    position_t<N> seed;
    int attempt_cap;
};

struct census
{
    int unconverged;
    int stale;
    double worst;
};

// Scaled by hand because std::uniform_real_distribution may draw different values
// in each standard library.
template <int N>
position_t<N> draw_q(const chain_t<N>& chain, std::mt19937& rng)
{
    position_t<N> q;
    for (int i = 0; i < N; ++i)
    {
        const auto& limits = chain.limits()[static_cast<std::size_t>(i)];
        const double unit  = static_cast<double>(rng()) / 4294967296.0;
        q(i)               = limits.position_min() + unit * (limits.position_max() - limits.position_min());
    }
    return q;
}

// Every other problem caps its attempt below the larger budget, so a solve ends
// in iteration_limit as well as mid-flight.
template <int N>
std::vector<problem<N>> problems(const chain_t<N>& chain, int count)
{
    std::mt19937 rng(62);
    std::vector<problem<N>> drawn;
    for (int i = 0; i < count; ++i)
    {
        const auto target = cartan::testing::fk_at(chain, draw_q(chain, rng)).end_effector;
        drawn.push_back({target, draw_q(chain, rng), i % 2 == 0 ? 500 : 40});
    }
    return drawn;
}

template <int N>
cartan::convergence_criteria<double> criteria(const problem<N>& posed, int total_units)
{
    return {.position_tol = 1e-6, .orientation_tol = 1e-6, .max_iterations_per_attempt = posed.attempt_cap, .max_total_work_units = total_units};
}

template <int N>
double residual_at(const chain_t<N>& chain, const cartan::se3<double>& target, const position_t<N>& q)
{
    return (cartan::testing::fk_at(chain, q).end_effector.inverse() * target).log().norm();
}

bool agrees(double reported, double measured)
{
    return std::abs(reported - measured) <= 1e-9 * (1 + measured);
}

template <typename Policy, int N>
void record(census& found, const Policy& policy, const chain_t<N>& chain, const cartan::se3<double>& target)
{
    if (policy.converged())
    {
        return;
    }
    const double measured = residual_at<N>(chain, target, policy.solution());
    ++found.unconverged;
    found.stale += agrees(policy.error_norm(), measured) ? 0 : 1;
    found.worst = std::max(found.worst, std::abs(policy.error_norm() - measured));
}

template <typename Policy, int N>
census survey(const chain_t<N>& chain, int count, int budget, int units_per_step)
{
    census found{};
    for (const auto& posed : problems(chain, count))
    {
        Policy policy;
        policy.setup(chain, posed.target, posed.seed, criteria(posed, budget));
        auto status = cartan::ik_status::running;
        for (int spent = 0; spent < budget && status == cartan::ik_status::running; spent += units_per_step)
        {
            status = policy.step(chain, units_per_step).status;
            record(found, policy, chain, posed.target);
        }
    }
    return found;
}

void check_none_stale(const census& found)
{
    CAPTURE(found.unconverged, found.worst);
    CHECK(found.stale == 0);
}

}

TEMPLATE_LIST_TEST_CASE("A solve that did not converge reports the residual at its configuration", "[ik][residual]", native_policies)
{
    const int budget = GENERATE(7, 60);
    CAPTURE(budget);
    SECTION("six joints")
    {
        check_none_stale(survey<typename TestType::template policy<6>>(cartan::fixtures::make_ur3e_chain<double>(), TestType::targets, budget, budget));
    }
    SECTION("seven joints")
    {
        check_none_stale(survey<typename TestType::template policy<7>>(cartan::fixtures::make_lbr_med14_chain<double>(), TestType::targets, budget, budget));
    }
}

TEMPLATE_LIST_TEST_CASE("A running solve reports the residual at its configuration after every unit", "[ik][residual]", native_policies)
{
    const auto found = survey<typename TestType::template policy<7>>(cartan::fixtures::make_lbr_med14_chain<double>(), 20, 60, 1);
    REQUIRE(found.unconverged > 0);
    check_none_stale(found);
}

TEST_CASE("A failed solve through the runner names the residual at last_q", "[ik][residual][runner]")
{
    const int budget = GENERATE(7, 500);
    CAPTURE(budget);
    const auto chain = cartan::fixtures::make_ur3e_chain<double>();
    int failed       = 0;
    for (const auto& posed : problems(chain, 50))
    {
        cartan::basic_ik_runner<cartan::dls<chain_t<6>>> runner;
        runner.setup(chain, posed.target, posed.seed, criteria(posed, budget));
        if (const auto solved = runner.solve(); !solved)
        {
            ++failed;
            CHECK(agrees(solved.error().last_error_norm, residual_at<6>(chain, posed.target, solved.error().last_q)));
        }
    }
    CHECK(failed > 0);
}
