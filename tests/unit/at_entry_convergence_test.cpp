/// @file at_entry_convergence_test.cpp
/// @brief A seed that already meets the target is reported at the first step,
///        after one work unit, by every native policy, and every pass that
///        detects convergence bills one unit. projected_lm restarts instead when
///        the pose is reachable only outside the box.
///
/// Measured before the rule held: lm, newton_raphson and lbfgsb billed zero
/// units for a detecting pass, so a runner driven one step at a time under
/// min_error_norm stopped long before solve() did; the clamping policies tested
/// the clamped seed, so newton_raphson reported an on-target seed a full turn
/// outside the box as stalled and lbfgsb and projected_lm ran on past it.

#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>
#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <tuple>
#include <numbers>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;

constexpr double full_turn = 2 * std::numbers::pi;

using single_attempt_policies = std::tuple<cartan::lm<chain_t>, cartan::dls<chain_t>, cartan::newton_raphson<chain_t>, cartan::lbfgsb<chain_t>>;
using native_policies         = decltype(std::tuple_cat(single_attempt_policies{}, std::tuple<cartan::projected_lm<chain_t>>{}));

chain_t box_chain()
{
    return cartan::fixtures::make_ur3e_chain<double>();
}

// The third joint limited to [-1, 1]: the elbow angle of outside_only_q() is
// fixed by the wrist-center distance, so its pose has no in-box representative.
chain_t narrowed_chain()
{
    auto base   = box_chain();
    auto limits = base.limits();
    limits[2]   = cartan::testing::limits(-1.0, 1.0);
    return chain_t(base.home(), base.axes(), limits);
}

position_t on_target_q()
{
    position_t q;
    q << 0.2, -0.3, 0.4, -0.2, 0.3, 0.1;
    return q;
}

position_t turned_seed()
{
    position_t q = on_target_q();
    q(0) += full_turn;
    return q;
}

position_t outside_only_q()
{
    position_t q = on_target_q();
    q(2)         = 2.0;
    return q;
}

cartan::se3<double> pose_at(const chain_t& chain, const position_t& q)
{
    return cartan::testing::fk_at(chain, q).end_effector;
}

cartan::convergence_criteria<double> criteria()
{
    return {.position_tol = 1e-6, .orientation_tol = 1e-6, .max_iterations_per_attempt = 200, .max_total_work_units = 100};
}

bool inside_box(const position_t& q, const chain_t& chain)
{
    return cartan::detail::within_limits(q, chain, cartan::detail::default_feasibility_tol<double>());
}

template <typename Policy>
cartan::step_result<double> first_step(Policy& policy, const chain_t& chain, const position_t& seed, const position_t& on_target)
{
    policy.setup(chain, pose_at(chain, on_target), seed, criteria());
    return policy.step(chain, 1);
}

}

TEMPLATE_LIST_TEST_CASE("A seed on target inside the box converges after one unit", "[ik][at-entry]", native_policies)
{
    auto chain = box_chain();
    TestType policy;
    auto stepped = first_step(policy, chain, on_target_q(), on_target_q());
    CHECK(stepped.status == cartan::ik_status::converged);
    CHECK(stepped.metrics.units_consumed == 1);
}

TEMPLATE_LIST_TEST_CASE("A seed on target a full turn outside the box converges to its in-box representative", "[ik][at-entry]", native_policies)
{
    auto chain = box_chain();
    TestType policy;
    auto stepped = first_step(policy, chain, turned_seed(), on_target_q());
    CHECK(stepped.status == cartan::ik_status::converged);
    CHECK(stepped.metrics.units_consumed == 1);
    CHECK(policy.iterations() == 1);
    CHECK((policy.solution() - on_target_q()).norm() < 1e-12);
    CHECK(inside_box(policy.solution(), chain));
}

TEMPLATE_LIST_TEST_CASE("A seed on target reachable only outside the box reports the joint limit", "[ik][at-entry]", single_attempt_policies)
{
    auto chain = narrowed_chain();
    TestType policy;
    auto stepped = first_step(policy, chain, outside_only_q(), outside_only_q());
    CHECK(stepped.status == cartan::ik_status::joint_limit_hit);
    CHECK(stepped.metrics.units_consumed == 1);
    CHECK(policy.iterations() == 1);
}

TEMPLATE_LIST_TEST_CASE("Through the runner an on-target seed is a success with its in-box representative", "[ik][at-entry][runner]", native_policies)
{
    auto chain     = box_chain();
    auto seed      = GENERATE(on_target_q(), turned_seed());
    auto objective = GENERATE(cartan::ik_objective::speed, cartan::ik_objective::min_error_norm);
    cartan::basic_ik_runner<TestType> runner;
    runner.setup(chain, pose_at(chain, on_target_q()), seed, criteria(), {.objective = objective});
    auto solved = runner.solve();
    REQUIRE(solved.has_value());
    CHECK(inside_box(solved->solution.position, chain));
    if (objective == cartan::ik_objective::speed)
    {
        CHECK(runner.iterations() == 1);
        CHECK((solved->solution.position - on_target_q()).norm() < 1e-12);
    }
}

TEMPLATE_LIST_TEST_CASE("Through the runner a seed reachable only outside the box is not a success", "[ik][at-entry][runner]", native_policies)
{
    auto chain = narrowed_chain();
    cartan::basic_ik_runner<TestType> runner;
    runner.setup(chain, pose_at(chain, outside_only_q()), outside_only_q(), criteria());
    auto solved = runner.solve();
    CHECK_FALSE(solved.has_value());
}

TEMPLATE_TEST_CASE("Through the restart wrapper an on-target seed converges after one unit", "[ik][at-entry][restart]",
                   (cartan::restart_wrapper<chain_t, cartan::newton_raphson<chain_t>>), (cartan::restart_wrapper<chain_t, cartan::lm<chain_t>>))
{
    auto chain = box_chain();
    TestType wrapper;
    auto stepped = first_step(wrapper, chain, GENERATE(on_target_q(), turned_seed()), on_target_q());
    CHECK(stepped.status == cartan::ik_status::converged);
    CHECK(stepped.metrics.units_consumed == 1);
    CHECK((wrapper.solution() - on_target_q()).norm() < 1e-12);
}

TEMPLATE_TEST_CASE("Under min_error_norm a one-unit step loop and solve() bill the same units", "[ik][at-entry][runner]", cartan::lm<chain_t>, cartan::dls<chain_t>,
                   cartan::newton_raphson<chain_t>, cartan::lbfgsb<chain_t>, cartan::projected_lm<chain_t>)
{
    auto chain  = box_chain();
    auto target = pose_at(chain, on_target_q());
    const cartan::solver_options<double> options{.objective = cartan::ik_objective::min_error_norm};

    cartan::basic_ik_runner<TestType> stepped;
    stepped.setup(chain, target, position_t::Zero(), criteria(), options);
    for (int i = 0; i < 1000 && stepped.step() == cartan::ik_status::running; ++i)
    {
    }

    cartan::basic_ik_runner<TestType> solved;
    solved.setup(chain, target, position_t::Zero(), criteria(), options);
    (void)solved.solve();

    CHECK(stepped.iterations() == solved.iterations());
    CHECK(stepped.status() == solved.status());
}
