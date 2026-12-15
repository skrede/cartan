/// @file runner_failure_report_test.cpp
/// @brief A failed solve reports the reason, configuration and residual of one
///        attempt, the one with the lowest residual, for a single policy and for
///        a race, and a policy that refuses its setup ends the solve there.

#include "../support/scripted_policy.h"
#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/ur5_like_chain.h"
#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/serial/ik/detail/attempt_outcome.h>

#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <optional>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;
using outcome_t  = cartan::detail::attempt_outcome<double, 6>;
using scripted_t = cartan::testing::scripted_policy<chain_t>;
using lm_t       = cartan::lm<chain_t>;
using dls_t      = cartan::dls<chain_t>;
using statuses_t = std::array<cartan::ik_status, 2>;

using newton_raphson_t = cartan::newton_raphson<chain_t>;

constexpr double unmeasured = std::numeric_limits<double>::quiet_NaN();

cartan::convergence_criteria<double> criteria(int attempt_cap, int total_units)
{
    return {.position_tol = 1e-6, .orientation_tol = 1e-6, .max_iterations_per_attempt = attempt_cap, .max_total_work_units = total_units};
}

double residual_at(const chain_t& chain, const cartan::se3<double>& target, const position_t& q)
{
    return (cartan::testing::fk_at(chain, q).end_effector.inverse() * target).log().norm();
}

// Ends after one unit at `residual`, or never when the status is running.
scripted_t scripted(cartan::ik_status status, double residual, double joint_angle)
{
    return scripted_t({{status, position_t::Constant(joint_angle), residual, 1}});
}

template <typename Runner>
void set_up_on_target(Runner& runner, const chain_t& chain)
{
    const position_t on_target{0.3, -0.5, 0.8, 0.1, -0.4, 0.7};
    runner.setup(chain, cartan::testing::fk_at(chain, on_target).end_effector, on_target, criteria(50, 10));
}

dls_t misconfigured_dls()
{
    return dls_t({.lambda_max = -1.0});
}

template <typename Runner>
void expect_refused_at_setup(Runner runner, const statuses_t& statuses)
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    set_up_on_target(runner, chain);
    CHECK(runner.status() == cartan::ik_status::invalid_tolerance);
    CHECK(runner.policy_statuses() == statuses);

    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::invalid_tolerance);
    CHECK(runner.iterations() == 0);
    CHECK(runner.current_q().array().isNaN().all());
    CHECK(std::isnan(runner.error_norm()));
}

}

TEMPLATE_TEST_CASE("A pose reachable only outside the joint limits is reported as that", "[ik][runner][failure]", lm_t, dls_t,
                   newton_raphson_t, cartan::lbfgsb<chain_t>)
{
    const auto base = cartan::fixtures::make_ur3e_chain<double>();
    auto limits     = base.limits();
    limits[2]       = cartan::testing::limits(-1.0, 1.0);
    const chain_t narrowed(base.home(), base.axes(), limits);
    const position_t outside{0.2, -0.3, 2.0, -0.2, 0.3, 0.1};
    const auto target = cartan::testing::fk_at(narrowed, outside).end_effector;

    cartan::basic_ik_runner<TestType> runner;
    runner.setup(narrowed, target, outside, criteria(200, 3000));
    const int units_per_call = GENERATE(0, 1, 10);
    for (int i = 0; units_per_call > 0 && i < 3000 && runner.step_n(units_per_call) == cartan::ik_status::running; ++i)
    {
    }

    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == cartan::ik_failure::joint_limit_violation);
    CHECK(runner.status() == cartan::ik_status::joint_limit_hit);
    CHECK(runner.iterations() == 1);
    CHECK(solved.error().last_error_norm < 1e-6);
    CHECK(std::abs(solved.error().last_error_norm - residual_at(narrowed, target, solved.error().last_q)) < 1e-12);
}

TEST_CASE("The lowest residual is kept, the first on a tie, and a NaN never over a number", "[ik][runner][failure]")
{
    struct row
    {
        double first;
        double second;
        bool second_kept;
    };
    const auto tried = GENERATE(row{0.5, 0.1, true}, row{0.1, 0.5, false}, row{0.5, 0.5, false}, row{0.5, unmeasured, false}, row{unmeasured, 0.5, true}, row{unmeasured, unmeasured, false});
    CAPTURE(tried.first, tried.second);

    std::optional<outcome_t> kept;
    cartan::detail::keep_lowest_residual(kept, outcome_t{cartan::ik_status::stalled, position_t::Constant(1.0), tried.first});
    cartan::detail::keep_lowest_residual(kept, outcome_t{cartan::ik_status::diverged, position_t::Constant(2.0), tried.second});

    CHECK(kept->status == (tried.second_kept ? cartan::ik_status::diverged : cartan::ik_status::stalled));
    CHECK(kept->q(0) == (tried.second_kept ? 2.0 : 1.0));
}

TEST_CASE("A race on an unreachable target names the failure of the policy it reports", "[ik][runner][failure][race]")
{
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    const cartan::se3<double> target(cartan::so3<double>::identity(), {5.0, 5.0, 5.0});
    const position_t seed = position_t::Zero();
    cartan::basic_ik_runner<dls_t, newton_raphson_t> runner;
    runner.setup(chain, target, seed, criteria(50, 100000), {.halton_seed = 42});
    cartan::basic_ik_runner<newton_raphson_t> alone;
    alone.setup(chain, target, cartan::halton_seed_generator<chain_t>{chain, seed}(42), criteria(50, 100000));

    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(runner.policy_statuses() == statuses_t{cartan::ik_status::iteration_limit, cartan::ik_status::stalled});
    CHECK(solved.error().reason == cartan::ik_failure::stalled);
    CHECK(solved.error().last_q == alone.solve().error().last_q);
    CHECK(std::abs(solved.error().last_error_norm - residual_at(chain, target, solved.error().last_q)) < 1e-9);
}

TEST_CASE("Finished and running policies compete for the report of a failed race", "[ik][runner][failure][race]")
{
    using enum cartan::ik_status;
    struct row
    {
        statuses_t ends;
        std::array<double, 2> residuals;
        int reported;
        cartan::ik_failure reason;
    };
    const auto tried = GENERATE(row{{stalled, running}, {0.5, 0.1}, 1, cartan::ik_failure::iteration_limit}, row{{stalled, running}, {0.1, 0.5}, 0, cartan::ik_failure::stalled},
                                row{{stalled, diverged}, {0.3, 0.3}, 0, cartan::ik_failure::stalled}, row{{stalled, diverged}, {unmeasured, 0.3}, 1, cartan::ik_failure::diverged},
                                row{{stalled, diverged}, {0.3, unmeasured}, 0, cartan::ik_failure::stalled});
    CAPTURE(tried.residuals, tried.reported);

    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    cartan::basic_ik_runner<scripted_t, scripted_t> runner(scripted(tried.ends[0], tried.residuals[0], 0.0), scripted(tried.ends[1], tried.residuals[1], 1.0));
    set_up_on_target(runner, chain);

    const auto solved = runner.solve();
    REQUIRE_FALSE(solved.has_value());
    CHECK(solved.error().reason == tried.reason);
    CHECK(solved.error().last_q(0) == tried.reported);
    CHECK(solved.error().last_error_norm == tried.residuals[static_cast<std::size_t>(tried.reported)]);
    CHECK(runner.policy_statuses() == tried.ends);
}

TEST_CASE("A misconfigured policy ends a race at setup, wherever it is listed", "[ik][runner][refusal][race]")
{
    expect_refused_at_setup(cartan::basic_ik_runner<lm_t, dls_t>(lm_t{}, misconfigured_dls()), {cartan::ik_status::running, cartan::ik_status::invalid_tolerance});
    expect_refused_at_setup(cartan::basic_ik_runner<dls_t, lm_t>(misconfigured_dls(), lm_t{}), {cartan::ik_status::invalid_tolerance, cartan::ik_status::running});
}
