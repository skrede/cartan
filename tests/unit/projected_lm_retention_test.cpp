/// @file projected_lm_retention_test.cpp
/// @brief projected_lm restarts from a seed on target outside the box, reports
///        status, configuration and residual of the one attempt it retained, and
///        never calls a configuration converged that misses a tolerance.

#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/ur5_like_chain.h"
#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/detail/limit_enforcement.h>
#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <optional>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using policy_t   = cartan::projected_lm<chain_t>;
using position_t = Eigen::Vector<double, 6>;

// The pose of outside_only_q() needs an elbow angle the narrowed third joint
// does not reach, so no in-box configuration meets it.
chain_t narrowed_chain()
{
    const auto base = cartan::fixtures::make_ur3e_chain<double>();
    auto limits     = base.limits();
    limits[2]       = cartan::testing::limits(-1.0, 1.0);
    return chain_t(base.home(), base.axes(), limits);
}

position_t outside_only_q()
{
    return position_t(0.2, -0.3, 2.0, -0.2, 0.3, 0.1);
}

cartan::convergence_criteria<double> criteria(double position_tol, double orientation_tol, int attempt_cap)
{
    return {.position_tol = position_tol, .orientation_tol = orientation_tol, .max_iterations_per_attempt = attempt_cap, .max_total_work_units = 100000};
}

cartan::vector6<double> residual_at(const chain_t& chain, const cartan::se3<double>& target, const position_t& q)
{
    return (cartan::testing::fk_at(chain, q).end_effector.inverse() * target).log();
}

struct driven
{
    cartan::step_result<double> last;
    int units;
};

driven drive(policy_t& policy, const chain_t& chain)
{
    driven run{{}, 0};
    for (int i = 0; i < 10000 && run.last.status == cartan::ik_status::running; ++i)
    {
        run.last = policy.step(chain, 1);
        run.units += run.last.metrics.units_consumed;
    }
    REQUIRE(run.last.status != cartan::ik_status::running);
    return run;
}

}

TEST_CASE("A seed on target outside the box costs one unit and starts a restart", "[ik][projected_lm][restart]")
{
    const auto chain  = narrowed_chain();
    const auto target = cartan::testing::fk_at(chain, outside_only_q()).end_effector;

    policy_t direct({.max_restarts = 0});
    direct.setup(chain, target, cartan::halton_seed_generator<chain_t>{chain, outside_only_q()}(0), criteria(1e-6, 1e-6, 200));
    const int attempt_units = drive(direct, chain).units;

    policy_t policy({.max_restarts = 1});
    policy.setup(chain, target, outside_only_q(), criteria(1e-6, 1e-6, 200));
    const auto first = policy.step(chain, 1);
    CHECK(first.status == cartan::ik_status::running);
    CHECK(first.metrics.units_consumed == 1);
    CHECK(policy.error_norm() == first.metrics.error_norm);
    CHECK(cartan::detail::within_limits(policy.solution(), chain, 0.0));
    CHECK(drive(policy, chain).units == attempt_units);
    CHECK(policy.iterations() == attempt_units + 1);
}

TEST_CASE("Without a restart left the joint-limit failure stands and later steps are free", "[ik][projected_lm][restart]")
{
    const auto chain = narrowed_chain();
    policy_t policy({.max_restarts = 0});
    policy.setup(chain, cartan::testing::fk_at(chain, outside_only_q()).end_effector, outside_only_q(), criteria(1e-6, 1e-6, 200));
    for (const int expected_units : {1, 0})
    {
        const auto stepped = policy.step(chain, 10);
        CHECK(stepped.status == cartan::ik_status::joint_limit_hit);
        CHECK(stepped.metrics.units_consumed == expected_units);
        CHECK(policy.iterations() == 1);
    }
}

// Attempts do not depend on the restart budget, so a larger budget may change
// the reported status only where it also changed the retained configuration.
TEST_CASE("After its last restart the policy describes the attempt it retained", "[ik][projected_lm][restart]")
{
    const int attempt_cap = GENERATE(15, 200);
    const position_t seed = GENERATE(position_t(position_t::Zero()), outside_only_q());
    const auto chain      = narrowed_chain();
    const auto target     = cartan::testing::fk_at(chain, outside_only_q()).end_effector;

    std::optional<position_t> previous_q;
    auto previous_status = cartan::ik_status::running;
    for (int restarts = 0; restarts <= 10; ++restarts)
    {
        CAPTURE(attempt_cap, restarts);
        policy_t policy({.max_restarts = restarts});
        policy.setup(chain, target, seed, criteria(1e-6, 1e-6, attempt_cap));
        const auto last = drive(policy, chain).last;

        CHECK(last.status == policy.status());
        CHECK(last.metrics.error_norm == policy.error_norm());
        CHECK(policy.error_norm() == Catch::Approx(residual_at(chain, target, policy.solution()).norm()).margin(1e-9));
        const bool feasible = cartan::detail::within_limits(policy.solution(), chain, cartan::detail::default_feasibility_tol<double>());
        CHECK(feasible == (policy.status() != cartan::ik_status::joint_limit_hit));
        if (previous_q == policy.solution())
        {
            CHECK(policy.status() == previous_status);
        }
        previous_q      = policy.solution();
        previous_status = policy.status();
    }
}

// In each case an earlier attempt ends with a smaller total residual than the
// converged one, yet with its orientation outside the tighter tolerance.
TEST_CASE("A converged solve returns a configuration within both tolerances", "[ik][projected_lm][restart]")
{
    struct failing_case
    {
        position_t target_q;
        position_t seed;
    };
    const auto posed = GENERATE(
        failing_case{{0.7, 0.55, 0.18, -1.39, -2.37, 1.63}, {2.56, -2.74, 0.77, -1.12, 0.68, -0.32}},
        failing_case{{-2.33, -2.9, 2.96, -1.17, 2.07, 1.87}, {1.85, 0.07, -0.99, 2.91, 0.99, 0.71}},
        failing_case{{1.34, -0.51, 1.28, 1.85, 1.48, -1.12}, {-2.88, -0.34, -0.55, 1.65, -2.72, 2.82}},
        failing_case{{-2.45, -1.97, -1.34, -0.5, -1.26, 2.17}, {-1.28, -2.86, 0.29, -0.68, 0.93, -1.76}});
    const auto chain  = cartan::fixtures::make_ur5_like_chain<double>();
    const auto target = cartan::testing::fk_at(chain, posed.target_q).end_effector;

    policy_t policy;
    policy.setup(chain, target, posed.seed, criteria(1e-2, 1e-4, 20));
    (void)drive(policy, chain);
    REQUIRE(policy.converged());
    const auto residual = residual_at(chain, target, policy.solution());
    CHECK(residual.head<3>().norm() < 1e-4);
    CHECK(residual.tail<3>().norm() < 1e-2);
}
