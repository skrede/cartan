#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/wrapper/restart_wrapper.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <cartan/types.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>

#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/joint_state.h>
#include <cartan/serial/chain/joint_limits.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <cartan/serial/fk/forward_kinematics.h>

#include "../fixtures/chain_factories.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <limits>
#include <numbers>

namespace spp = cartan;

// ============================================================================
// Helper: UR5-like 6R chain
// ============================================================================

static spp::kinematic_chain<double, 6> make_ur5_like_chain()
{
    auto s1 = spp::screw_axis<double>::revolute({0, 0, 1}, {0, 0, 0});
    auto s2 = spp::screw_axis<double>::revolute({0, 1, 0}, {0, 0, 0.089});
    auto s3 = spp::screw_axis<double>::revolute({0, 1, 0}, {0.425, 0, 0.089});
    auto s4 = spp::screw_axis<double>::revolute({0, 1, 0}, {0.817, 0, 0.089});
    auto s5 = spp::screw_axis<double>::revolute({0, 0, -1}, {0.817, 0.109, 0});
    auto s6 = spp::screw_axis<double>::revolute({0, 1, 0}, {0.817, 0, -0.006});

    spp::vector3<double> home_trans;
    home_trans << 0.817, 0.191, -0.006;
    auto home = spp::se3<double>(spp::so3<double>::identity(), home_trans);

    auto lim = spp::testing::limits(-2 * std::numbers::pi, 2 * std::numbers::pi);
    return spp::kinematic_chain<double, 6>(home, {s1, s2, s3, s4, s5, s6},
                                  {lim, lim, lim, lim, lim, lim});
}

// ============================================================================
// Helper: run stepper to completion
// ============================================================================

template <int N, typename Scalar, typename Stepper>
spp::ik_status run_stepper(
    Stepper& stepper,
    const spp::kinematic_chain<Scalar, N>& chain,
    int max_steps)
{
    spp::ik_status status = spp::ik_status::running;
    for (int i = 0; i < max_steps && status == spp::ik_status::running; ++i)
    {
        status = stepper.step(chain, 1).status;
    }
    return status;
}

// ============================================================================
// Concept satisfaction
// ============================================================================

TEST_CASE("restart_wrapper concept satisfaction", "[ik][restart]")
{
    static_assert(spp::solve_policy<
        spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>>>);
}

// ============================================================================
// Trivial convergence (FK roundtrip, no restart needed)
// ============================================================================

TEST_CASE("restart_wrapper trivial convergence", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>> stepper;
    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 200;
    criteria.max_total_work_units = 2000;  // matches run_stepper outer bound; allow multiple restart attempts

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 2000);

    REQUIRE(status == spp::ik_status::converged);
    REQUIRE(stepper.status() == spp::ik_status::converged);

    auto fk_sol = spp::testing::fk_at(chain, stepper.solution());
    auto err = (fk_sol.end_effector.inverse() * target).log();
    REQUIRE(err.head<3>().norm() < 1e-6);
    REQUIRE(err.tail<3>().norm() < 1e-6);
}

// ============================================================================
// Re-seeds after stall
// ============================================================================

TEST_CASE("restart_wrapper re-seeds after stall", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    // Target reachable but far from a zero seed -- inner stepper may stall
    // on the first attempt with very few iterations allowed
    Eigen::Vector<double, 6> q_known;
    q_known << 2.5, -1.8, 1.2, -2.0, 1.5, -1.0;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    // Use inner stepper options that make first attempt likely to stall
    spp::lm<spp::kinematic_chain<double, 6>>::options inner_opts;
    inner_opts.stall_window = 3;
    inner_opts.stall_threshold = 1e-4;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>>::options opts;
    opts.max_restarts = 20;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>> stepper(
        opts, spp::lm<spp::kinematic_chain<double, 6>>(inner_opts));

    // Seed far from solution with tight iteration limit to force stalls
    Eigen::Vector<double, 6> q0;
    q0 << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 15;          // per-attempt cap forces stall + restart
    criteria.max_total_work_units = 5000;              // matches run_stepper max_steps; permits many restart attempts

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 5000);

    // Post-refactor invariant: stepper.iterations() returns cumulative inner units
    // across all restart attempts. Exceeding max_iterations_per_attempt indicates
    // that the wrapper triggered at least one restart and the second attempt
    // billed additional inner units.
    REQUIRE(stepper.iterations() > criteria.max_iterations_per_attempt);

    // If it converged, great. If not, it at least tried multiple restarts.
    if (status == spp::ik_status::converged)
    {
        auto fk_sol = spp::testing::fk_at(chain, stepper.solution());
        auto err = (fk_sol.end_effector.inverse() * target).log();
        REQUIRE(err.head<3>().norm() < 1e-5);
        REQUIRE(err.tail<3>().norm() < 1e-5);
    }
}

// ============================================================================
// Warm-start lambda
// ============================================================================

TEST_CASE("restart_wrapper warm-start lambda", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 2.5, -1.8, 1.2, -2.0, 1.5, -1.0;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    // Run with warm-start (the default)
    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>>::options opts;
    opts.max_restarts = 30;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>> stepper(opts);

    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 20;
    criteria.max_total_work_units = 10000;  // matches run_stepper outer bound; allow many warm-restart attempts

    stepper.setup(chain, target, q0, criteria);
    run_stepper(stepper, chain, 10000);

    // Warm-start lambda should help convergence -- just verify it does not crash
    // and that iterations are tracked correctly
    REQUIRE(stepper.iterations() > 0);
}

// ============================================================================
// max_restarts exhaustion
// ============================================================================

TEST_CASE("restart_wrapper max_restarts exhaustion", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    // Use unreachable target
    spp::vector3<double> far_trans;
    far_trans << 100.0, 100.0, 100.0;
    auto target = spp::se3<double>(spp::so3<double>::identity(), far_trans);

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>>::options opts;
    opts.max_restarts = 0;  // no restarts allowed

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>> stepper(opts);

    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 50;
    criteria.max_total_work_units = 100;

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 200);

    // With max_restarts=0, behaves like single-start -- should not converge on unreachable
    REQUIRE(status != spp::ik_status::converged);
    REQUIRE((status == spp::ik_status::stalled ||
             status == spp::ik_status::diverged ||
             status == spp::ik_status::iteration_limit));
}

// ============================================================================
// Iterations is cumulative across restarts
// ============================================================================

TEST_CASE("restart_wrapper iterations is cumulative", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 2.5, -1.8, 1.2, -2.0, 1.5, -1.0;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    spp::lm<spp::kinematic_chain<double, 6>>::options inner_opts;
    inner_opts.stall_window = 3;
    inner_opts.stall_threshold = 1e-4;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>>::options opts;
    opts.max_restarts = 10;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>> stepper(
        opts, spp::lm<spp::kinematic_chain<double, 6>>(inner_opts));

    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 10;  // very few to force restarts
    criteria.max_total_work_units = 5000;       // matches run_stepper outer bound; permits cumulative billing across many restarts

    stepper.setup(chain, target, q0, criteria);
    run_stepper(stepper, chain, 5000);

    // Cumulative billing: iterations() aggregates inner units across all restart
    // attempts. When the wrapper triggered at least one restart and the
    // second attempt billed additional inner units, the total exceeds the
    // per-attempt cap. criteria.max_iterations_per_attempt is per-attempt, not global.
    REQUIRE(stepper.iterations() > criteria.max_iterations_per_attempt);
}

// ============================================================================
// Abort propagates to inner stepper
// ============================================================================

TEST_CASE("restart_wrapper abort propagates", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>> stepper;
    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;

    stepper.setup(chain, target, q0, criteria);

    // Just verify abort() compiles and doesn't crash
    stepper.abort();
}

// ============================================================================
// Composes with racing_scheduler (compile check)
// ============================================================================

TEST_CASE("restart_wrapper composes with racing_scheduler", "[ik][restart]")
{
    // This is a compile-time check: racing_scheduler accepts restart_wrapper
    // via its Solver template parameter. racing_scheduler uses basic_ik_solver<..., Stepper>
    // so we check that basic_ik_solver accepts restart_wrapper.
    using restart_type = spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>>;
    static_assert(spp::solve_policy<restart_type>);

    // Instantiation check: just create the type alias to verify it compiles
    using solver_type = spp::basic_ik_runner<restart_type>;
    solver_type solver;
    (void)solver;
}

// ============================================================================
// projected_lm inner policy: step() after abort() short-circuits
// ============================================================================

TEST_CASE("restart_wrapper step after abort short-circuits", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;
    auto target = spp::testing::fk_at(chain, q_known).end_effector;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>> stepper;
    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;

    stepper.setup(chain, target, q0, criteria);
    stepper.abort();
    REQUIRE(stepper.status() == spp::ik_status::aborted);

    auto r = stepper.step(chain, 5);
    REQUIRE(r.status == spp::ik_status::aborted);
    REQUIRE(r.metrics.units_consumed == 0);
}

// ============================================================================
// projected_lm inner policy: best-so-far retention on a terminal solve
// ============================================================================

TEST_CASE("restart_wrapper retains best-so-far on terminal solve", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    // Unreachable target: the wrapper can never converge, so every attempt is
    // terminal and folds into the feasibility-first best-so-far. solution()
    // must then return that retained iterate (not the last discarded seed) and
    // error_norm() must equal the pose error that solution() actually produces.
    spp::vector3<double> far_trans;
    far_trans << 100.0, 100.0, 100.0;
    auto target = spp::se3<double>(spp::so3<double>::identity(), far_trans);

    spp::restart_wrapper<spp::kinematic_chain<double, 6>>::options opts;
    opts.max_restarts = 5;
    spp::restart_wrapper<spp::kinematic_chain<double, 6>> stepper(opts);

    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 20;
    criteria.max_total_work_units = 300;

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 300);

    REQUIRE(status != spp::ik_status::converged);

    double reported = stepper.error_norm();
    REQUIRE(std::isfinite(reported));
    REQUIRE(reported < std::numeric_limits<double>::max());

    auto sol = stepper.solution();
    auto fk_sol = spp::testing::fk_at(chain, sol);
    double actual = (fk_sol.end_effector.inverse() * target).log().norm();
    REQUIRE(std::abs(actual - reported) < 1e-6);
}

// ============================================================================
// projected_lm inner policy: retained solution respects joint limits
// ============================================================================

TEST_CASE("restart_wrapper retained best is feasible in limits", "[ik][restart]")
{
    // A real chain with [-pi, pi] limits. A tight per-attempt cap forces the
    // inner policy into terminal attempts, so the wrapper's feasibility-first
    // best-so-far bookkeeping (feasible_after_canonicalization) runs. The
    // retained solution() must lie within the chain's joint limits.
    auto chain = cartan::fixtures::make_kr6_sixx_chain<double>();

    Eigen::Vector<double, 6> q_known;
    q_known << 2.6, -1.4, 1.1, -2.2, 1.3, 2.9;
    auto target = spp::testing::fk_at(chain, q_known).end_effector;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>>::options opts;
    opts.max_restarts = 6;
    spp::restart_wrapper<spp::kinematic_chain<double, 6>> stepper(opts);

    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 8;
    criteria.max_total_work_units = 400;

    stepper.setup(chain, target, q0, criteria);
    run_stepper(stepper, chain, 400);

    auto sol = stepper.solution();
    const double slack = 1e-6;
    for (int i = 0; i < 6; ++i)
    {
        double lo = chain.limits()[static_cast<std::size_t>(i)].position_min();
        double hi = chain.limits()[static_cast<std::size_t>(i)].position_max();
        CHECK(sol(i) >= lo - slack);
        CHECK(sol(i) <= hi + slack);
    }
}

// ============================================================================
// projected_lm inner policy: weighted setup drives the weighted restart path
// ============================================================================

TEST_CASE("restart_wrapper weighted setup restarts and progresses", "[ik][restart]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 2.5, -1.8, 1.2, -2.0, 1.5, -1.0;
    auto target = spp::testing::fk_at(chain, q_known).end_effector;

    // De-weight orientation (angular head), keep full position (linear tail).
    spp::error_weight<double> weight;
    weight.weights << 0.05, 0.05, 0.05, 1.0, 1.0, 1.0;

    spp::restart_wrapper<spp::kinematic_chain<double, 6>>::options opts;
    opts.max_restarts = 20;
    spp::restart_wrapper<spp::kinematic_chain<double, 6>> stepper(opts);

    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 15;   // tight cap forces >=1 restart
    criteria.max_total_work_units = 4000;

    stepper.setup(chain, target, q0, criteria, weight);
    run_stepper(stepper, chain, 4000);

    // The weighted restart path must have billed inner work and produced a
    // finite best error via the weighted setup/restart branches.
    REQUIRE(stepper.iterations() > criteria.max_iterations_per_attempt);
    REQUIRE(std::isfinite(stepper.error_norm()));
}

// The target's elbow angle is fixed by the wrist-center distance, so an elbow
// limited to [-1, 1] leaves the pose reachable only outside the box.
TEST_CASE("restart_wrapper status, configuration and residual describe one attempt", "[ik][restart]")
{
    auto ur3e = spp::fixtures::make_ur3e_chain<double>();
    auto limits = ur3e.limits();
    limits[2] = spp::testing::limits(-1.0, 1.0);
    const spp::kinematic_chain<double, 6> chain(ur3e.home(), ur3e.axes(), limits);
    const Eigen::Vector<double, 6> q_outside{{0.2, -0.3, 2.0, -0.2, 0.3, 0.1}};
    const auto target = spp::testing::fk_at(chain, q_outside).end_effector;

    const int restarts = GENERATE(0, 2);
    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>>::options opts{restarts};
    spp::restart_wrapper<spp::kinematic_chain<double, 6>, spp::lm<spp::kinematic_chain<double, 6>>> stepper(opts);
    CHECK(stepper.status() == spp::ik_status::not_initialized);
    stepper.setup(chain, target, q_outside, {});
    auto last = stepper.step(chain, 1);
    CHECK(last.status == (restarts > 0 ? spp::ik_status::running : spp::ik_status::joint_limit_hit));
    for (int i = 0; i < 1000 && last.status == spp::ik_status::running; ++i)
    {
        CHECK(stepper.status() == spp::ik_status::running);
        last = stepper.step(chain, 1);
    }

    const bool inside = spp::detail::within_limits(stepper.solution(), chain, spp::detail::default_feasibility_tol<double>());
    const auto reached = spp::testing::fk_at(chain, stepper.solution()).end_effector;
    CHECK(inside == (restarts > 0));
    CHECK(inside == (stepper.status() != spp::ik_status::joint_limit_hit));
    CHECK(last.status == stepper.status());
    CHECK(last.metrics.error_norm == stepper.error_norm());
    CHECK(std::abs((reached.inverse() * target).log().norm() - stepper.error_norm()) < 1e-9);
}
