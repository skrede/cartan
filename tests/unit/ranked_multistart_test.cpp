/// @file ranked_multistart_test.cpp
/// @brief Under an objective that ranks, a single policy starts again after a
///        convergence or a failed start until the budget is spent, and the
///        result counts the candidates that were compared.

#include "../support/scripted_policy.h"
#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/ur5_like_chain.h"
#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <memory>
#include <vector>
#include <cstdint>
#include <utility>
#include <concepts>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;
using scripted_t = cartan::testing::scripted_policy<chain_t>;
using attempt_t  = cartan::testing::scripted_attempt<chain_t>;
using objective  = cartan::ik_objective;
using enum cartan::ik_status;

using newton_raphson_t = cartan::newton_raphson<chain_t>;

/// Scripted starts that count how often the runner set one up.
struct counted_policy : scripted_t
{
    explicit counted_policy(std::vector<attempt_t> attempts)
        : scripted_t(std::move(attempts))
        , setups(std::make_shared<int32_t>(0))
    {
    }

    void setup(const chain_t& chain, const cartan::se3<double>& target, const position_t& seed, const cartan::convergence_criteria<double>& criteria)
    {
        ++*setups;
        scripted_t::setup(chain, target, seed, criteria);
    }

    std::shared_ptr<int32_t> setups;
};

const position_t k_reachable{0.3, -0.5, 0.8, 0.1, -0.4, 0.7};

attempt_t start(cartan::ik_status status, double joint_angle, double residual, int units = 5)
{
    return {status, position_t::Constant(joint_angle), residual, units};
}

template <typename Runner>
void set_up(Runner& runner, const chain_t& chain, objective goal, int budget)
{
    const auto target = cartan::testing::fk_at(chain, k_reachable).end_effector;
    runner.setup(chain, target, position_t::Zero(), {1e-6, 1e-6, 200, budget}, {.objective = goal});
}

/// Zero rounds per call leaves all the work to solve().
template <typename Runner>
void drive(Runner& runner, int rounds_per_call)
{
    while (rounds_per_call > 0 && runner.step_n(rounds_per_call) == running)
    {
    }
}

}

TEMPLATE_TEST_CASE("A ranked solve spends its budget and counts its candidates, however it is driven", "[ik][runner][multistart]", newton_raphson_t, cartan::lbfgsb<chain_t>)
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    cartan::basic_ik_runner<TestType> whole;
    set_up(whole, chain, objective::max_manipulability, 600);
    const auto expected = whole.solve();
    REQUIRE(expected.has_value());
    CHECK(expected->iterations == 600);
    CHECK(expected->candidates_ranked >= 2);
    CHECK(*expected->selection_metric > (std::same_as<TestType, newton_raphson_t> ? 0.0331 : 0.033));

    cartan::basic_ik_runner<TestType> stepped;
    set_up(stepped, chain, objective::max_manipulability, 600);
    drive(stepped, GENERATE(1, 7));
    CHECK(stepped.solve()->candidates_ranked == expected->candidates_ranked);

    cartan::basic_ik_runner<TestType> first;
    set_up(first, chain, objective::speed, 600);
    const auto accepted = first.solve();
    REQUIRE(accepted.has_value());
    CHECK(accepted->iterations < 100);
    CHECK(accepted->candidates_ranked == 0);
}

TEST_CASE("A search continues past every kind of failed start", "[ik][runner][multistart]")
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    const std::vector starts{start(stalled, 1.0, 0.5), start(diverged, 2.0, 0.4), start(iteration_limit, 3.0, 0.3), start(joint_limit_hit, 4.0, 0.2), start(converged, 5.0, 1e-8)};
    cartan::basic_ik_runner<scripted_t> runner{scripted_t(starts)};
    set_up(runner, chain, objective::min_error_norm, 25);
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE(solved.has_value());
    CHECK(solved->solution.position(0) == 5.0);
    CHECK(solved->candidates_ranked == 1);
    CHECK(solved->iterations == 25);
}

TEST_CASE("A search ends at what a fresh seed cannot repair", "[ik][runner][multistart]")
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    struct row
    {
        objective goal;
        std::vector<attempt_t> starts;
        cartan::ik_failure reason;
        int32_t setups;
        int units;
    };
    const auto good  = start(converged, 9.0, 1e-8);
    const auto tried = GENERATE_COPY(row{objective::min_error_norm, {start(aborted, 1.0, 0.5), good}, cartan::ik_failure::aborted, 1, 5},
                                     row{objective::min_error_norm, {start(stalled, 1.0, 0.5), start(invalid_tolerance, 2.0, 0.0), good}, cartan::ik_failure::invalid_tolerance, 2, 5},
                                     row{objective::min_error_norm, {start(stalled, 1.0, 0.5), start(diverged, 2.0, 0.1, 0), good}, cartan::ik_failure::diverged, 2, 5},
                                     row{objective::speed, {start(stalled, 1.0, 0.5), good}, cartan::ik_failure::stalled, 1, 5});
    CAPTURE(tried.reason);

    counted_policy policy(tried.starts);
    cartan::basic_ik_runner<counted_policy> runner{policy};
    set_up(runner, chain, tried.goal, 50);
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == tried.reason);
    CHECK(*policy.setups == tried.setups);
    CHECK(runner.iterations() == tried.units);
}

TEST_CASE("A start that fails on the last unit is reported, not the one that would follow", "[ik][runner][multistart]")
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    counted_policy policy({start(stalled, 1.0, 0.5), start(running, 2.0, 0.0)});
    cartan::basic_ik_runner<counted_policy> runner{policy};
    set_up(runner, chain, objective::min_error_norm, 5);
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::stalled);
    CHECK(solved.error().last_error_norm == 0.5);
    CHECK(*policy.setups == 1);
}

TEST_CASE("A candidate is ranked only if the budget covers its last unit, and the first of equals wins", "[ik][runner][multistart]")
{
    const auto chain   = cartan::fixtures::make_ur5_like_chain<double>();
    const int budget   = GENERATE(10, 9);
    const double later = GENERATE(1e-8, 1e-9);
    cartan::basic_ik_runner<scripted_t> runner{scripted_t({start(converged, 1.0, 1e-8), start(converged, 2.0, later)})};
    set_up(runner, chain, objective::min_error_norm, budget);
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE(solved.has_value());
    CHECK(solved->iterations == budget);
    CHECK(solved->candidates_ranked == (budget == 10 ? 2 : 1));
    CHECK(solved->solution.position(0) == (budget == 10 && later < 1e-8 ? 2.0 : 1.0));
}

TEST_CASE("A pose reachable only outside the limits is reported as that after the whole budget", "[ik][runner][multistart][failure]")
{
    const auto base = cartan::fixtures::make_ur3e_chain<double>();
    auto limits     = base.limits();
    limits[2]       = cartan::testing::limits(-1.0, 1.0);
    const chain_t narrowed(base.home(), base.axes(), limits);
    const auto target = cartan::testing::fk_at(narrowed, position_t{0.2, -0.3, 2.0, -0.2, 0.3, 0.1}).end_effector;

    cartan::basic_ik_runner<cartan::lm<chain_t>> runner;
    runner.setup(narrowed, target, position_t::Zero(), {1e-6, 1e-6, 200, 300}, {.objective = objective::min_error_norm});
    drive(runner, GENERATE(0, 1, 7));
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::joint_limit_violation);
    CHECK(runner.iterations() == 300);
    CHECK(solved.error().last_error_norm < 1e-6);
}
