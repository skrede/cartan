/// @file running_attempt_test.cpp
/// @brief While a policy that restarts itself runs, solution() and error_norm()
///        describe the best attempt, the running one included, and a solve that
///        runs out of budget reports that attempt.

#include "../support/restart_fixtures.h"
#include "../support/kinematics_helpers.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <cmath>
#include <limits>
#include <random>
#include <vector>
#include <numbers>
#include <concepts>
#include <algorithm>

namespace
{

using chain_t    = cartan::testing::ur3e_chain;
using position_t = Eigen::Vector<double, 6>;
using lm_t       = cartan::lm<chain_t>;
using plm_t      = cartan::projected_lm<chain_t>;

template <typename Policy>
using wrapped = cartan::restart_wrapper<chain_t, Policy>;

struct problem
{
    cartan::se3<double> target;
    position_t seed;
};

// Scaled by hand because std::uniform_real_distribution may draw different values
// in each standard library.
double draw_angle(std::mt19937& rng)
{
    const double low  = static_cast<double>(rng());
    const double high = static_cast<double>(rng());
    return 1.95 * (2 * (low + high * 4294967296.0) / 18446744073709551616.0 - 1);
}

// The stretch of the sequence is chosen: in three of its ten solves the attempt
// cut off by the default budget has the lowest residual.
std::vector<problem> problems(const chain_t& chain)
{
    std::mt19937 rng(3);
    rng.discard(1488);
    std::vector<problem> drawn;
    for (int i = 0; i < 10; ++i)
    {
        position_t q;
        position_t seed;
        for (int joint = 0; joint < 6; ++joint)
        {
            q(joint)    = draw_angle(rng);
            seed(joint) = draw_angle(rng);
        }
        drawn.push_back({cartan::testing::fk_at(chain, q).end_effector, seed});
    }
    return drawn;
}

/// The residual of the attempt still running once the budget of `criteria` is spent.
double running_residual(const chain_t& chain, const problem& posed, const cartan::convergence_criteria<double>& criteria)
{
    plm_t policy;
    policy.setup(chain, posed.target, posed.seed, criteria);
    double residual = std::numeric_limits<double>::quiet_NaN();
    for (int i = 0; i < criteria.max_total_work_units; ++i)
    {
        residual = policy.step(chain, 1).metrics.error_norm;
    }
    REQUIRE(policy.status() == cartan::ik_status::running);
    return residual;
}

const position_t k_inside  = position_t::Constant(0.5);
const position_t k_other   = position_t::Constant(-0.5);
const position_t k_outside = position_t::Constant(3.0);

}

TEST_CASE("The wrapper reports the running attempt when it beats the retained one", "[ik][wrapper][running]")
{
    struct pairing
    {
        position_t ended_q;
        double ended_residual;
        position_t running_q;
        double running_residual;
        bool running_wins;
    };
    const auto posed = GENERATE(
        pairing{k_inside, 0.5, k_other, 0.1, true},
        pairing{k_inside, 0.5, k_other, 0.9, false},
        pairing{k_inside, 0.5, k_other, 0.5, false},
        pairing{k_inside, 0.5, k_outside, 0.1, false},
        pairing{k_outside, 0.1, k_inside, 0.5, true},
        pairing{k_outside, 0.5, k_outside, 0.1, true});
    const auto chain = cartan::testing::narrowed_ur3e_chain();
    auto wrapper     = cartan::testing::stepped_wrapper(chain, 1, 20, {{cartan::ik_status::stalled, posed.ended_q, posed.ended_residual, 1}, {cartan::ik_status::running, posed.running_q, posed.running_residual, 0}});
    for (int i = 0; i < 3; ++i)
    {
        CHECK(wrapper.solution() == (posed.running_wins ? posed.running_q : posed.ended_q));
        CHECK(wrapper.error_norm() == (posed.running_wins ? posed.running_residual : posed.ended_residual));
        CHECK(wrapper.step(chain, 1).status == cartan::ik_status::running);
    }
}

TEST_CASE("The wrapper returns a running attempt at its turn inside the limits", "[ik][wrapper][running]")
{
    const auto chain        = cartan::testing::narrowed_ur3e_chain();
    const position_t turned = k_other.array() + 2 * std::numbers::pi;
    auto wrapper            = cartan::testing::stepped_wrapper(chain, 1, 20, {{cartan::ik_status::stalled, k_inside, 0.5, 1}, {cartan::ik_status::running, turned, 0.1, 0}});
    CHECK(wrapper.error_norm() == 0.1);
    CHECK(wrapper.solution().isApprox(k_other));
    wrapper.abort();
    CHECK(wrapper.error_norm() == 0.1);
    CHECK(wrapper.solution().isApprox(k_other));
}

TEST_CASE("With its restarts spent the wrapper describes one ended attempt", "[ik][wrapper][running]")
{
    const auto chain = cartan::testing::narrowed_ur3e_chain();
    auto wrapper     = cartan::testing::stepped_wrapper(chain, 1, 1, {{cartan::ik_status::stalled, k_inside, 0.5, 1}, {cartan::ik_status::diverged, k_outside, 0.1, 1}});
    const auto last  = wrapper.step(chain, 1);
    CHECK(last.status == cartan::ik_status::stalled);
    CHECK(wrapper.status() == cartan::ik_status::stalled);
    CHECK(last.metrics.error_norm == 0.5);
    CHECK(wrapper.error_norm() == 0.5);
    CHECK(wrapper.solution() == k_inside);
}

TEMPLATE_TEST_CASE("The reported residual is the one at the reported configuration after every unit", "[ik][running]", plm_t, wrapped<lm_t>, wrapped<plm_t>)
{
    const auto chain = cartan::testing::narrowed_ur3e_chain();
    for (const auto& posed : problems(chain))
    {
        TestType policy;
        policy.setup(chain, posed.target, posed.seed, {1e-6, 1e-6, 15, 200});
        double reported = std::numeric_limits<double>::infinity();
        for (int i = 0; i < 200 && policy.status() == cartan::ik_status::running; ++i)
        {
            const double running = policy.step(chain, 1).metrics.error_norm;
            CHECK(std::abs(policy.error_norm() - cartan::testing::residual_at(chain, posed.target, policy.solution())) < 1e-9);
            // projected_lm keeps every attempt inside the limits, so the residual alone ranks them.
            if constexpr (std::same_as<TestType, plm_t>)
            {
                CHECK(policy.error_norm() <= std::min(reported, running));
                reported = policy.error_norm();
            }
        }
    }
}

TEST_CASE("A solve out of budget reports no more than the residual of the running attempt", "[ik][runner][running]")
{
    const auto chain = cartan::testing::narrowed_ur3e_chain();
    const cartan::convergence_criteria<double> criteria;
    int failed = 0;
    for (const auto& posed : problems(chain))
    {
        cartan::basic_ik_runner<plm_t> runner;
        runner.setup(chain, posed.target, posed.seed, criteria);
        if (const auto solved = runner.solve(); !solved)
        {
            ++failed;
            CHECK(solved.error().last_error_norm <= running_residual(chain, posed, criteria));
        }
    }
    CHECK(failed > 0);
}
