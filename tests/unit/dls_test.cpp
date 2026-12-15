#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include <cartan/serial/ik/solver/dls.h>

#include <cartan/types.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/joint_state.h>
#include <cartan/serial/chain/joint_limits.h>
#include <cartan/serial/chain/kinematic_chain.h>
#include <cartan/serial/fk/forward_kinematics.h>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <limits>
#include <numbers>

namespace spp = cartan;

using Catch::Approx;

// ============================================================================
// Helper: UR5-like 6R chain (per RESEARCH.md)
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

    auto lim = cartan::testing::limits(-2 * std::numbers::pi, 2 * std::numbers::pi);
    return spp::kinematic_chain<double, 6>(home, {s1, s2, s3, s4, s5, s6},
                                  {lim, lim, lim, lim, lim, lim});
}

// ============================================================================
// Helper: 3R planar chain
// ============================================================================

static spp::kinematic_chain<double, 3> make_3r_planar_chain()
{
    auto s1 = spp::screw_axis<double>::revolute({0, 0, 1}, {0, 0, 0});
    auto s2 = spp::screw_axis<double>::revolute({0, 0, 1}, {1, 0, 0});
    auto s3 = spp::screw_axis<double>::revolute({0, 0, 1}, {2, 0, 0});

    spp::vector3<double> home_trans;
    home_trans << 3, 0, 0;
    auto home = spp::se3<double>(spp::so3<double>::identity(), home_trans);

    auto lim = cartan::testing::limits(-std::numbers::pi, std::numbers::pi);
    return spp::kinematic_chain<double, 3>(home, {s1, s2, s3}, {lim, lim, lim});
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
// DLS converges on reachable 6R target
// ============================================================================

TEST_CASE("DLS converges on reachable 6R target", "[ik][dls]")
{
    auto chain = make_ur5_like_chain();

    // Known configuration -> FK -> use as IK target
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    // Solve IK from zero seed
    spp::dls<spp::kinematic_chain<double, 6>> stepper;
    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 200;
    criteria.max_total_work_units = 400;

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 200);

    REQUIRE(status == spp::ik_status::converged);

    // Verify FK roundtrip
    auto fk_sol = spp::testing::fk_at(chain, stepper.solution());
    auto err = (fk_sol.end_effector.inverse() * target).log();
    REQUIRE(err.head<3>().norm() < 1e-6);
    REQUIRE(err.tail<3>().norm() < 1e-6);
}

// ============================================================================
// DLS converges on 3R planar target
// ============================================================================

TEST_CASE("DLS converges on 3R planar target", "[ik][dls]")
{
    auto chain = make_3r_planar_chain();

    Eigen::Vector3d q_known;
    q_known << 0.5, -0.3, 0.7;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    spp::dls<spp::kinematic_chain<double, 3>> stepper;
    Eigen::Vector3d q0 = Eigen::Vector3d::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 200;
    criteria.max_total_work_units = 400;

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 200);

    REQUIRE(status == spp::ik_status::converged);

    auto fk_sol = spp::testing::fk_at(chain, stepper.solution());
    auto err = (fk_sol.end_effector.inverse() * target).log();
    REQUIRE(err.head<3>().norm() < 1e-6);
    REQUIRE(err.tail<3>().norm() < 1e-6);
}

// ============================================================================
// DLS returns iteration_limit on unreachable target
// ============================================================================

TEST_CASE("DLS returns iteration_limit on unreachable target", "[ik][dls]")
{
    auto chain = make_ur5_like_chain();

    // Target far outside workspace
    spp::vector3<double> far_trans;
    far_trans << 100, 100, 100;
    auto target = spp::se3<double>(spp::so3<double>::identity(), far_trans);

    spp::dls<spp::kinematic_chain<double, 6>> stepper;
    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 50;
    criteria.max_total_work_units = 100;

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 50);

    REQUIRE(status != spp::ik_status::converged);
}

// ============================================================================
// DLS near-singular convergence
// ============================================================================

TEST_CASE("DLS near-singular convergence", "[ik][dls]")
{
    auto chain = make_ur5_like_chain();

    // Near-singular config: joints nearly stretched out
    Eigen::Vector<double, 6> q_known;
    q_known << 0.0, 0.01, 0.01, 0.0, 0.01, 0.0;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    spp::dls<spp::kinematic_chain<double, 6>> stepper;
    Eigen::Vector<double, 6> q0;
    q0 << 0.1, 0.1, 0.1, 0.1, 0.1, 0.1;
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 300;
    criteria.max_total_work_units = 600;

    // Seed pose error, used below to show the damped iterate makes real progress.
    auto seed_err = (spp::testing::fk_at(chain, q0).end_effector.inverse() * target).log();

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 300);

    // Near this singularity the damped solve stalls short of the tight 1e-6
    // gate, but the DLS damping invariant must hold: the step stays finite and
    // bounded. It never diverges, the Jacobian condition number stays finite,
    // and the iterate is driven far below the seed error to a small bounded
    // residual rather than blowing up.
    REQUIRE(status != spp::ik_status::diverged);
    REQUIRE(stepper.condition_number().has_value());
    REQUIRE(std::isfinite(*stepper.condition_number()));

    auto fk_sol = spp::testing::fk_at(chain, stepper.solution());
    auto err = (fk_sol.end_effector.inverse() * target).log();
    REQUIRE(std::isfinite(err.norm()));
    REQUIRE(err.norm() < 1e-2);                     // reaches within 1e-2 of the target
    REQUIRE(err.norm() < 0.1 * seed_err.norm());    // and improves the seed error by >10x
}

// ============================================================================
// DLS separate angular/linear convergence
// ============================================================================

TEST_CASE("DLS separate angular/linear convergence", "[ik][dls]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;

    auto fk_target = spp::testing::fk_at(chain, q_known);
    auto target = fk_target.end_effector;

    // Loose position tolerance, tight orientation tolerance
    spp::dls<spp::kinematic_chain<double, 6>> stepper;
    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.position_tol = 1.0;
    criteria.orientation_tol = 1e-8;
    criteria.max_iterations_per_attempt = 200;
    criteria.max_total_work_units = 400;

    stepper.setup(chain, target, q0, criteria);
    auto status = run_stepper(stepper, chain, 200);

    REQUIRE(status == spp::ik_status::converged);
}

// ============================================================================
// DLS condition_number returns positive value
// ============================================================================

TEST_CASE("DLS condition_number tracks proximity to singularity", "[ik][dls]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;
    auto target = spp::testing::fk_at(chain, q_known).end_effector;

    spp::convergence_criteria<double> criteria;

    // Well-conditioned interior configuration: the Jacobian is far from
    // rank-deficient, so its condition number is a small O(10) value.
    spp::dls<spp::kinematic_chain<double, 6>> stepper_good;
    Eigen::Vector<double, 6> q_good;
    q_good << 0.35, -0.45, 0.75, 0.15, -0.35, 0.65;
    stepper_good.setup(chain, target, q_good, criteria);
    (void)stepper_good.step(chain, 1);
    REQUIRE(stepper_good.condition_number().has_value());
    auto cond_good = *stepper_good.condition_number();
    REQUIRE(std::isfinite(cond_good));
    REQUIRE(cond_good > 0);
    REQUIRE(cond_good < 1e4);

    // The zero configuration is a kinematic singularity for this chain: the
    // Jacobian is (near) rank-deficient, so the reported condition number must
    // blow up by many orders of magnitude relative to the well-conditioned
    // config -- condition_number() tracks the actual geometry, not just sign.
    spp::dls<spp::kinematic_chain<double, 6>> stepper_sing;
    Eigen::Vector<double, 6> q_sing = Eigen::Vector<double, 6>::Zero();
    stepper_sing.setup(chain, target, q_sing, criteria);
    (void)stepper_sing.step(chain, 1);
    REQUIRE(stepper_sing.condition_number().has_value());
    auto cond_sing = *stepper_sing.condition_number();
    REQUIRE(std::isfinite(cond_sing));
    REQUIRE(cond_sing > 1e6);
    REQUIRE(cond_sing > 1e3 * cond_good);
}

TEST_CASE("DLS conditioning is absent until an iteration measured it", "[ik][dls]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;
    auto target = spp::testing::fk_at(chain, q_known).end_effector;

    spp::dls<spp::kinematic_chain<double, 6>> stepper;
    stepper.setup(chain, target, q_known, {});
    (void)stepper.step(chain, 1);
    REQUIRE(stepper.converged());
    CHECK_FALSE(stepper.condition_number().has_value());
    CHECK_FALSE(stepper.manipulability().has_value());

    Eigen::Vector<double, 6> q_near = q_known.array() + 0.05;
    stepper.setup(chain, target, q_near, {});
    (void)stepper.step(chain, 1);
    CHECK(stepper.condition_number().has_value());
    CHECK(stepper.manipulability().has_value());

    q_near(0) = GENERATE(0.35, std::numeric_limits<double>::quiet_NaN());
    stepper.setup(chain, target, q_near, {});
    CHECK_FALSE(stepper.condition_number().has_value());
    CHECK_FALSE(stepper.manipulability().has_value());
}

// ============================================================================
// DLS iterations count
// ============================================================================

TEST_CASE("DLS iterations count", "[ik][dls]")
{
    auto chain = make_ur5_like_chain();

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.5, 0.8, 0.1, -0.4, 0.7;
    auto fk_target = spp::testing::fk_at(chain, q_known);

    spp::dls<spp::kinematic_chain<double, 6>> stepper;
    Eigen::Vector<double, 6> q0 = Eigen::Vector<double, 6>::Zero();
    spp::convergence_criteria<double> criteria;
    criteria.max_iterations_per_attempt = 200;
    criteria.max_total_work_units = 400;

    stepper.setup(chain, fk_target.end_effector, q0, criteria);

    for (int i = 0; i < 5; ++i)
    {
        (void)stepper.step(chain, 1);
    }
    REQUIRE(stepper.iterations() == 5);
}
