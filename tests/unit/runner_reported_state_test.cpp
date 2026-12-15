/// @file runner_reported_state_test.cpp
/// @brief After a solve ends, current_q() and error_norm() are bit for bit the
///        configuration and residual of the result or the error, whichever way it
///        ended, and policy_statuses() says how each policy ended.

#include "../support/scripted_policy.h"
#include "../support/kinematics_helpers.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/solvers.h>
#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <array>
#include <limits>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;
using scripted_t = cartan::testing::scripted_policy<chain_t>;
using attempt_t  = cartan::testing::scripted_attempt<chain_t>;
using lm_t       = cartan::lm<chain_t>;
using statuses_t = std::array<cartan::ik_status, 2>;
using objective  = cartan::ik_objective;

using scripted_race = cartan::basic_ik_runner<scripted_t, scripted_t>;

struct idle_policy : scripted_t
{
    using scripted_t::scripted_t;

    cartan::step_result<double> step(const chain_t&, int) { return {cartan::ik_status::running, {0, error_norm()}}; }
};

chain_t arm()
{
    return cartan::fixtures::make_ur5_like_chain<double>();
}

cartan::se3<double> reachable_target(const chain_t& chain)
{
    return cartan::testing::fk_at(chain, position_t{0.3, -0.5, 0.8, 0.1, -0.4, 0.7}).end_effector;
}

cartan::convergence_criteria<double> criteria(int total_units)
{
    return {.position_tol = 1e-6, .orientation_tol = 1e-6, .max_iterations_per_attempt = 60, .max_total_work_units = total_units};
}

attempt_t attempt(cartan::ik_status status, double joint_angle, double residual, int units)
{
    return {status, position_t::Constant(joint_angle), residual, units};
}

template <typename Runner>
void set_up(Runner& runner, const chain_t& chain, objective goal)
{
    runner.setup(chain, reachable_target(chain), position_t::Zero(), criteria(600), {.objective = goal});
}

template <typename Runner>
void expect_abort_reports(Runner& runner, double joint_angle, double residual)
{
    runner.abort();
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::aborted);
    CHECK(solved.error().last_q(0) == joint_angle);
    CHECK(solved.error().last_error_norm == residual);
    CHECK(runner.current_q() == solved.error().last_q);
    CHECK(runner.error_norm() == residual);
}

}

TEMPLATE_TEST_CASE("The accessors agree with the result and with the error", "[ik][runner][reported-state]", cartan::basic_ik_runner<lm_t>,
                   cartan::basic_ik_runner<cartan::dls<chain_t>>, cartan::basic_ik_runner<cartan::newton_raphson<chain_t>>, cartan::basic_ik_runner<cartan::lbfgsb<chain_t>>,
                   cartan::basic_ik_runner<cartan::projected_lm<chain_t>>, cartan::dual_ik_runner<chain_t>, (cartan::basic_ik_runner<lm_t, cartan::newton_raphson<chain_t>>))
{
    const auto chain     = arm();
    const auto goal      = GENERATE(objective::speed, objective::min_error_norm, objective::min_joint_distance, objective::max_manipulability, objective::max_isotropy);
    const bool reachable = GENERATE(true, false);
    CAPTURE(goal, reachable);
    const auto target = reachable ? reachable_target(chain) : cartan::se3<double>(cartan::so3<double>::identity(), {5.0, 5.0, 5.0});

    TestType runner;
    runner.setup(chain, target, position_t::Zero(), criteria(600), {.objective = goal});
    const auto solved = runner.solve();
    REQUIRE(solved.has_value() == reachable);
    CHECK(runner.current_q() == (reachable ? solved->solution.position : solved.error().last_q));
    CHECK(runner.error_norm() == (reachable ? solved->final_error_norm : solved.error().last_error_norm));
}

TEST_CASE("An abort before any convergence reports the lowest residual measured", "[ik][runner][reported-state][abort]")
{
    const auto chain         = arm();
    const double live        = GENERATE(0.1, 0.9);
    const bool finished_wins = live > 0.5;
    scripted_race runner(scripted_t({attempt(cartan::ik_status::stalled, 1.0, 0.5, 1)}), scripted_t({attempt(cartan::ik_status::running, 2.0, live, 1)}));
    set_up(runner, chain, objective::speed);
    runner.step_n(3);
    expect_abort_reports(runner, finished_wins ? 1.0 : 2.0, finished_wins ? 0.5 : live);
}

TEST_CASE("An abort after a convergence reports the best candidate so far", "[ik][runner][reported-state][abort]")
{
    const auto chain     = arm();
    const auto converged = attempt(cartan::ik_status::converged, 1.0, 1e-9, 2);
    const auto running   = attempt(cartan::ik_status::running, 2.0, 0.3, 1);
    SECTION("single policy")
    {
        cartan::basic_ik_runner<scripted_t> runner(scripted_t({converged, running}));
        set_up(runner, chain, objective::max_manipulability);
        runner.step_n(5);
        expect_abort_reports(runner, 1.0, 1e-9);
    }
    SECTION("race")
    {
        scripted_race runner(scripted_t({running}), scripted_t({converged}));
        set_up(runner, chain, objective::max_manipulability);
        runner.step_n(5);
        expect_abort_reports(runner, 1.0, 1e-9);
    }
}

TEST_CASE("A running solve reads the live residual until it has a candidate", "[ik][runner][reported-state]")
{
    const auto chain = arm();
    scripted_race runner(scripted_t({attempt(cartan::ik_status::running, 2.0, 0.3, 1)}), scripted_t({attempt(cartan::ik_status::converged, 1.0, 0.4, 2)}));
    set_up(runner, chain, objective::min_error_norm);
    runner.step();
    CHECK(runner.error_norm() == 0.3);
    runner.step();
    CHECK(runner.error_norm() == 0.4);
    CHECK(runner.status() == cartan::ik_status::running);
}

TEST_CASE("A policy that bills nothing ends the solve as a spent budget", "[ik][runner][reported-state]")
{
    const auto chain = arm();
    cartan::basic_ik_runner<idle_policy> runner(idle_policy({attempt(cartan::ik_status::running, 1.0, 0.2, 1)}));
    set_up(runner, chain, objective::speed);
    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::iteration_limit);
    CHECK(solved.error().last_error_norm == 0.2);
    CHECK(runner.iterations() == 0);
}

TEST_CASE("A policy that a race stopped early still reads running", "[ik][runner][reported-state]")
{
    const auto chain = arm();
    scripted_race runner(scripted_t({attempt(cartan::ik_status::running, 0.0, 0.1, 1)}), scripted_t({attempt(cartan::ik_status::converged, 1.0, 0.0, 1)}));
    set_up(runner, chain, objective::speed);
    CHECK(runner.solve().has_value());
    CHECK(runner.policy_statuses() == statuses_t{cartan::ik_status::running, cartan::ik_status::converged});
}

TEST_CASE("Every policy reads the runner's own refusal", "[ik][runner][reported-state][refusal]")
{
    const auto chain = arm();
    cartan::basic_ik_runner<lm_t, cartan::dls<chain_t>> runner;
    CHECK(runner.policy_statuses() == statuses_t{cartan::ik_status::not_initialized, cartan::ik_status::not_initialized});

    set_up(runner, chain, objective::speed);
    CHECK(runner.solve().has_value());
    runner.setup(chain, cartan::se3<double>::identity(), position_t::Constant(std::numeric_limits<double>::quiet_NaN()), criteria(600));
    CHECK(runner.policy_statuses() == statuses_t{cartan::ik_status::non_finite_input, cartan::ik_status::non_finite_input});
}
