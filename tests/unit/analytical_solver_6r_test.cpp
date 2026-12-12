#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"
#include "../support/analytical_tolerance_helpers.h"

#include "cartan/analytical.h"
#include "cartan/serial_chain.h"

#include "../fixtures/analytical_chains.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>
#include <algorithm>
#include <type_traits>

using namespace cartan;
using Catch::Matchers::WithinAbs;

static constexpr double check_tolerance = 1e-6;

/// The validating factory is the only way to a solver, so a case whose subject
/// is a solve says so by failing here rather than by exercising a solver whose
/// geometry was never gated.
template <typename Chain>
pieper_6r_solver<Chain> made(
    const Chain& chain,
    analytical_tolerances<double> tol = pieper_6r_solver<Chain>::default_tolerances())
{
    auto solver = pieper_6r_solver<Chain>::make(chain, tol);
    REQUIRE(solver.has_value());
    return *solver;
}

/// The FK back-check's tolerance parameter carries no default, so a solver that
/// forgets to forward its own cannot fall back to a third one. Detected rather
/// than asserted in prose: the first trait must be false and the second true, or
/// the pair proves nothing.
template <typename... Args>
struct back_check_accepts : std::false_type
{
};

template <typename... Args>
    requires requires(Args... args) { detail::verify_analytical_solution(args...); }
struct back_check_accepts<Args...> : std::true_type
{
};

using probe_chain = kinematic_chain<double, dynamic>;
using probe_config = Eigen::Vector<double, 6>;

static_assert(!back_check_accepts<const probe_chain&, const probe_config&,
                  const se3<double>&, bool>::value,
    "the FK back-check must not be callable without a tolerance");
static_assert(back_check_accepts<const probe_chain&, const probe_config&,
                  const se3<double>&, bool,
                  const verification_tolerance<double>&>::value,
    "the FK back-check must be callable with a two-field tolerance");

using zyy_zyz_6r_chain = static_chain<double, revolute_z, revolute_y, revolute_y,
    revolute_z, revolute_y, revolute_z>;
using zyy_zyx_6r_chain = static_chain<double, revolute_z, revolute_y, revolute_y,
    revolute_z, revolute_y, revolute_x>;

/// Pieper's default bundle with only the back-check's thresholds replaced. The
/// double defaults do not depend on the chain type.
static analytical_tolerances<double> back_check_at(double position, double orientation)
{
    return testing::verified_to<pieper_6r_solver<zyy_zyz_6r_chain>>(
        verification_tolerance<double>(position, orientation));
}

/// The smallest positive threshold: no computed residual is below it, and
/// unlike zero the factory accepts it.
static constexpr double smallest = std::numeric_limits<double>::denorm_min();

/// Build a PUMA-type 6R chain with Pieper geometry.
///
/// Joints 1-3: shoulder-elbow (Z, Y, Y) for position.
/// Joints 4-6: spherical wrist (Z, Y, Z).
/// Axes 4, 5, 6 all intersect at the wrist center point.
///
/// Dimensions: d1=0.5, a2=0.4, a3=0.3, d6=0.1
static zyy_zyz_6r_chain make_puma_chain()
{
    double d1 = 0.5, a2 = 0.4, a3 = 0.3, d6 = 0.1;
    Eigen::Vector3d wrist_point(a2 + a3, 0, d1);
    Eigen::Vector3d ee_point(a2 + a3 + d6, 0, d1);

    auto s0 = screw_axis<double>::revolute({0, 0, 1}, {0, 0, 0});
    auto s1 = screw_axis<double>::revolute({0, 1, 0}, {0, 0, d1});
    auto s2 = screw_axis<double>::revolute({0, 1, 0}, {a2, 0, d1});
    auto s3 = screw_axis<double>::revolute({0, 0, 1}, wrist_point);
    auto s4 = screw_axis<double>::revolute({0, 1, 0}, wrist_point);
    auto s5 = screw_axis<double>::revolute({0, 0, 1}, wrist_point);

    auto home = se3<double>(so3<double>::identity(), ee_point);
    auto no_limits = testing::limits(-10.0, 10.0);
    std::array<joint_limits<double>, 6> limits = {
        no_limits, no_limits, no_limits, no_limits, no_limits, no_limits};

    return testing::unwrap(
        zyy_zyz_6r_chain::make(home, {s0, s1, s2, s3, s4, s5}, limits),
        "make_puma_chain");
}

/// Build a 6R chain where the last 3 axes do NOT intersect (non-Pieper).
/// Axes 4, 5, 6 are offset from each other so they cannot intersect.
static zyy_zyx_6r_chain make_non_pieper_chain()
{
    auto s0 = screw_axis<double>::revolute({0, 0, 1}, {0, 0, 0});
    auto s1 = screw_axis<double>::revolute({0, 1, 0}, {0, 0, 0.5});
    auto s2 = screw_axis<double>::revolute({0, 1, 0}, {0.4, 0, 0.5});
    // Axes 4, 5, 6 pass through widely separated points:
    auto s3 = screw_axis<double>::revolute({0, 0, 1}, {0.7, 0, 0.5});
    auto s4 = screw_axis<double>::revolute({0, 1, 0}, {0.7, 2.0, 0.5});  // large y offset
    auto s5 = screw_axis<double>::revolute({1, 0, 0}, {0.7, 0, 3.0});    // large z offset, x-axis

    auto home = se3<double>(so3<double>::identity(), Eigen::Vector3d(0.8, 0, 0.5));
    auto no_limits = testing::limits(-10.0, 10.0);
    std::array<joint_limits<double>, 6> limits = {
        no_limits, no_limits, no_limits, no_limits, no_limits, no_limits};

    return testing::unwrap(
        zyy_zyx_6r_chain::make(home, {s0, s1, s2, s3, s4, s5}, limits),
        "make_non_pieper_chain");
}

/// Build a PUMA-type 6R chain whose wrist is an ASYMMETRIC (ZYX) triple:
/// axes 4, 5, 6 point along z, y, x through the common wrist center. The
/// canonical PUMA fixtures all use a symmetric ZYZ wrist, so this is the only
/// chain that drives extract_asymmetric_euler.
static zyy_zyx_6r_chain make_asymmetric_wrist_puma()
{
    double d1 = 0.5, a2 = 0.4, a3 = 0.3, d6 = 0.1;
    Eigen::Vector3d wrist_point(a2 + a3, 0, d1);
    Eigen::Vector3d ee_point(a2 + a3 + d6, 0, d1);

    auto s0 = screw_axis<double>::revolute({0, 0, 1}, {0, 0, 0});
    auto s1 = screw_axis<double>::revolute({0, 1, 0}, {0, 0, d1});
    auto s2 = screw_axis<double>::revolute({0, 1, 0}, {a2, 0, d1});
    auto s3 = screw_axis<double>::revolute({0, 0, 1}, wrist_point);
    auto s4 = screw_axis<double>::revolute({0, 1, 0}, wrist_point);
    auto s5 = screw_axis<double>::revolute({1, 0, 0}, wrist_point);

    auto home = se3<double>(so3<double>::identity(), ee_point);
    auto no_limits = testing::limits(-10.0, 10.0);
    std::array<joint_limits<double>, 6> limits = {
        no_limits, no_limits, no_limits, no_limits, no_limits, no_limits};

    return testing::unwrap(
        zyy_zyx_6r_chain::make(home, {s0, s1, s2, s3, s4, s5}, limits),
        "make_asymmetric_wrist_puma");
}

/// Build a 6-joint chain whose third axis is PRISMATIC. Geometry is otherwise
/// PUMA-like; the point is that the joint-kind guard must reject it.
static kinematic_chain<double, 6> make_prismatic_third_joint_chain()
{
    double d1 = 0.5, a2 = 0.4, a3 = 0.3, d6 = 0.1;
    Eigen::Vector3d wrist_point(a2 + a3, 0, d1);
    Eigen::Vector3d ee_point(a2 + a3 + d6, 0, d1);

    auto s0 = screw_axis<double>::revolute({0, 0, 1}, {0, 0, 0});
    auto s1 = screw_axis<double>::revolute({0, 1, 0}, {0, 0, d1});
    auto s2 = screw_axis<double>::prismatic({0, 0, 1});
    auto s3 = screw_axis<double>::revolute({0, 0, 1}, wrist_point);
    auto s4 = screw_axis<double>::revolute({0, 1, 0}, wrist_point);
    auto s5 = screw_axis<double>::revolute({0, 0, 1}, wrist_point);

    auto home = se3<double>(so3<double>::identity(), ee_point);
    auto lim = testing::limits(-10.0, 10.0);
    std::array<joint_limits<double>, 6> limits = {lim, lim, lim, lim, lim, lim};

    return kinematic_chain<double, 6>(home, {s0, s1, s2, s3, s4, s5}, limits);
}

TEST_CASE("6R Pieper: reachable target from known FK returns solutions")
{
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;

    auto fk = testing::fk_at(chain, q_known);
    auto result = made(chain).solve(fk.end_effector);

    REQUIRE(result.has_value());
    REQUIRE(result->count >= 1);

    for (int i = 0; i < result->count; ++i)
    {
        auto fk_check = testing::fk_at(
            chain, result->solutions[static_cast<std::size_t>(i)]);
        double position_error = (fk_check.end_effector.translation()
            - fk.end_effector.translation()).norm();
        double orientation_error = (fk_check.end_effector.rotation().inverse()
            * fk.end_effector.rotation()).log().norm();
        CHECK(position_error < check_tolerance);
        CHECK(orientation_error < check_tolerance);
    }
}

TEST_CASE("6R Pieper: recovers original angles as one of the solutions")
{
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;

    auto fk = testing::fk_at(chain, q_known);
    auto result = made(chain).solve(fk.end_effector);

    REQUIRE(result.has_value());

    bool found_match = false;
    for (int i = 0; i < result->count; ++i)
    {
        auto fk_check = testing::fk_at(
            chain, result->solutions[static_cast<std::size_t>(i)]);
        double position_error = (fk_check.end_effector.translation()
            - fk.end_effector.translation()).norm();
        double orientation_error = (fk_check.end_effector.rotation().inverse()
            * fk.end_effector.rotation()).log().norm();
        if (position_error < check_tolerance && orientation_error < check_tolerance)
        {
            found_match = true;
            break;
        }
    }
    CHECK(found_match);
}

TEST_CASE("6R Pieper: multiple solutions are distinct")
{
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;

    auto fk = testing::fk_at(chain, q_known);
    auto result = made(chain).solve(fk.end_effector);

    REQUIRE(result.has_value());

    if (result->count >= 2)
    {
        for (int i = 0; i < result->count; ++i)
        {
            for (int j = i + 1; j < result->count; ++j)
            {
                double diff = (result->solutions[static_cast<std::size_t>(i)]
                    - result->solutions[static_cast<std::size_t>(j)]).norm();
                CHECK(diff > 1e-8);
            }
        }
    }
}

TEST_CASE("6R Pieper: unreachable target returns error")
{
    auto chain = make_puma_chain();
    auto far_target = se3<double>(
        so3<double>::identity(),
        Eigen::Vector3d(100.0, 100.0, 100.0));

    auto result = made(chain).solve(far_target);

    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().reason == analytical_failure::unreachable);
}

TEST_CASE("6R Pieper: a target whose branches are all rejected reports a failed "
          "verification")
{
    // A target inside the reachable set, taken straight from the chain's own FK,
    // with the orientation field of the acceptance tolerance driven to the
    // smallest positive value: the subproblems still place every branch, and the
    // back-check refuses all of them because no residual rotation is below it. Pre-fix the terminal
    // report called that target unreachable and handed back 0.2632769720, the
    // displacement between the requested and home wrist centers -- a number that
    // certifies nothing about the workspace and is not a deficit at any
    // inequality the solver evaluated.
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto target = testing::fk_at(chain, q_known).end_effector;

    // The premise: at the module default this same target solves, so nothing
    // about it is out of reach.
    REQUIRE(made(chain).solve(target).has_value());

    auto result = made(chain, back_check_at(1e-6, smallest)).solve(target);

    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().reason == analytical_failure::verification_failed);
    CHECK_FALSE(result.error().workspace_distance.has_value());
}

TEST_CASE("6R Pieper: a target for which no branch was placed is not a failed "
          "verification")
{
    // The terminal report is also reached when the second subproblem places no
    // branch for any theta3, where there is no rejected candidate to report at
    // all. Pre-fix that path claimed a failed verification, which the enum
    // documents as candidates existing and none surviving: a false attestation
    // in place of the false certification it replaced. Driving it needs the
    // smallest positive length threshold, since no residual is below it and the
    // subproblem then places nothing.
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto target = testing::fk_at(chain, q_known).end_effector;

    auto tolerances = pieper_6r_solver<decltype(chain)>::default_tolerances();
    tolerances.length = length_tolerance<double>(smallest);
    auto result = made(chain, tolerances).solve(target);

    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().reason == analytical_failure::singular_configuration);
    CHECK_FALSE(result.error().workspace_distance.has_value());
}

TEST_CASE("6R Pieper: wrist singularity (theta5 near zero)")
{
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_singular;
    q_singular << 0.3, -0.4, 0.5, 0.0, 0.0, 0.0;

    auto fk = testing::fk_at(chain, q_singular);
    auto result = made(chain).solve(fk.end_effector);

    REQUIRE(result.has_value());
    REQUIRE(result->count >= 1);

    // All returned solutions must FK-verify (no NaN)
    for (int i = 0; i < result->count; ++i)
    {
        auto& sol = result->solutions[static_cast<std::size_t>(i)];
        // Check no NaN in solution
        for (int k = 0; k < 6; ++k)
        {
            CHECK_FALSE(std::isnan(sol(k)));
        }
        auto fk_check = testing::fk_at(chain, sol);
        double position_error = (fk_check.end_effector.translation()
            - fk.end_effector.translation()).norm();
        double orientation_error = (fk_check.end_effector.rotation().inverse()
            * fk.end_effector.rotation()).log().norm();
        CHECK(position_error < check_tolerance);
        CHECK(orientation_error < check_tolerance);
    }
}

TEST_CASE("6R Pieper: identity target")
{
    auto chain = make_puma_chain();
    auto home_target = chain.home();

    auto result = made(chain).solve(home_target);

    // Home pose should be reachable (all zeros is a solution)
    REQUIRE(result.has_value());
    REQUIRE(result->count >= 1);

    bool found_near_zero = false;
    for (int i = 0; i < result->count; ++i)
    {
        if (result->solutions[static_cast<std::size_t>(i)].norm() < 0.1)
        {
            found_near_zero = true;
            break;
        }
    }
    CHECK(found_near_zero);
}

TEST_CASE("6R Pieper: convenience function solve_6r works")
{
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;

    auto fk = testing::fk_at(chain, q_known);

    auto result_direct = made(chain).solve(fk.end_effector);
    auto result_convenience = solve_6r(chain, fk.end_effector);

    REQUIRE(result_direct.has_value());
    REQUIRE(result_convenience.has_value());
    CHECK(result_direct->count == result_convenience->count);
}

TEST_CASE("6R Pieper: anti-parallel outer wrist solves reachable poses")
{
    auto chain = fixtures::make_anti_parallel_wrist_puma<double>();

    // Sweep a handful of reachable configurations within [-pi, pi]. Each must
    // solve and every returned solution must FK-back-verify to solve tolerance.
    // FK-back-verification is used deliberately rather than trusting the
    // solver's own success report.
    std::array<Eigen::Vector<double, 6>, 4> configs;
    configs[0] << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    configs[1] << -0.6, 0.5, -0.7, 0.9, 0.4, -1.1;
    configs[2] << 1.0, -0.8, 0.6, -1.2, 0.7, 0.5;
    configs[3] << 0.2, 0.3, -0.4, 0.6, -0.5, 1.3;

    for (const auto& q_known : configs)
    {
        auto fk = testing::fk_at(chain, q_known);
        auto result = made(chain).solve(fk.end_effector);

        REQUIRE(result.has_value());
        REQUIRE(result->count >= 1);

        bool found_match = false;
        for (int i = 0; i < result->count; ++i)
        {
            auto& sol = result->solutions[static_cast<std::size_t>(i)];
            for (int k = 0; k < 6; ++k)
                REQUIRE_FALSE(std::isnan(sol(k)));

            auto fk_check = testing::fk_at(chain, sol);
            double position_error = (fk_check.end_effector.translation()
                - fk.end_effector.translation()).norm();
            double orientation_error = (fk_check.end_effector.rotation().inverse()
                * fk.end_effector.rotation()).log().norm();
            CHECK(position_error < check_tolerance);
            CHECK(orientation_error < check_tolerance);
            if (position_error < check_tolerance && orientation_error < check_tolerance)
                found_match = true;
        }
        CHECK(found_match);
    }
}

TEST_CASE("6R Pieper: solutions are wrapped to (-pi, pi] and deduplicated")
{
    auto chain = fixtures::make_puma_realistic_limits<double>();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;

    auto fk = testing::fk_at(chain, q_known);
    auto result = made(chain).solve(fk.end_effector);

    REQUIRE(result.has_value());
    REQUIRE(result->count >= 1);

    constexpr double pi = std::numbers::pi;
    const double wrap_eps = 1e-9;

    // Every solution component must lie in (-pi, pi], and each solution must
    // FK-back-verify (re-verified, not trusted from the solver report).
    for (int i = 0; i < result->count; ++i)
    {
        auto& sol = result->solutions[static_cast<std::size_t>(i)];
        for (int k = 0; k < 6; ++k)
        {
            CHECK(sol(k) > -pi - wrap_eps);
            CHECK(sol(k) <= pi + wrap_eps);
        }
        auto fk_check = testing::fk_at(chain, sol);
        double position_error = (fk_check.end_effector.translation()
            - fk.end_effector.translation()).norm();
        double orientation_error = (fk_check.end_effector.rotation().inverse()
            * fk.end_effector.rotation()).log().norm();
        CHECK(position_error < check_tolerance);
        CHECK(orientation_error < check_tolerance);
    }

    // No two returned solutions may coincide modulo 2*pi on every joint.
    auto wrap = [](double a)
    {
        double w = std::remainder(a, 2.0 * pi);
        if (w <= -pi) w += 2.0 * pi;
        return w;
    };
    for (int i = 0; i < result->count; ++i)
    {
        for (int j = i + 1; j < result->count; ++j)
        {
            bool all_equal = true;
            for (int k = 0; k < 6; ++k)
            {
                double d = wrap(result->solutions[static_cast<std::size_t>(i)](k)
                    - result->solutions[static_cast<std::size_t>(j)](k));
                if (std::abs(d) > 1e-6)
                {
                    all_equal = false;
                    break;
                }
            }
            CHECK_FALSE(all_equal);
        }
    }
}

TEST_CASE("6R Pieper: non-Pieper chain fails gracefully")
{
    auto chain = make_non_pieper_chain();
    auto solver = pieper_6r_solver<decltype(chain)>::make(chain);

    REQUIRE_FALSE(solver.has_value());
    CHECK(solver.error().reason == analytical_failure::degenerate_geometry);
    CHECK_FALSE(solver.error().workspace_distance.has_value());
}

// FK-back-verify every returned solution against the target to the acceptance
// tolerance (never trust the solver's own success report). Returns true when at
// least one returned solution verifies to `tolerance` on both position and
// orientation.
template <typename Chain>
static bool fk_solvable(const Chain& chain, const se3<double>& target, double miss)
{
    // The callers hand this chains their own geometry gate refuses, so entry is
    // bought with a position bound just past that chain's own miss rather than
    // a blanket loose one. Every branch is judged against the acceptance
    // tolerance below, independently of what the solver reports.
    auto result = made(chain,
        back_check_at(std::max(2.0 * miss, check_tolerance), check_tolerance)).solve(target);
    if (!result || result->count < 1)
        return false;
    for (int i = 0; i < result->count; ++i)
    {
        auto& sol = result->solutions[static_cast<std::size_t>(i)];
        for (int k = 0; k < 6; ++k)
            if (std::isnan(sol(k)))
                return false;
        auto fk = testing::fk_at(chain, sol);
        double pe = (fk.end_effector.translation() - target.translation()).norm();
        double oe = (fk.end_effector.rotation().inverse()
            * target.rotation()).log().norm();
        if (pe < check_tolerance && oe < check_tolerance)
            return true;
    }
    return false;
}

TEST_CASE("6R Pieper: factory validates a canonical PUMA and solves")
{
    auto chain = make_puma_chain();
    auto solver = pieper_6r_solver<decltype(chain)>::make(chain);

    REQUIRE(solver.has_value());

    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto fk = testing::fk_at(chain, q_known);
    auto result = solver->solve(fk.end_effector);

    REQUIRE(result.has_value());
    REQUIRE(result->count >= 1);
}

TEST_CASE("6R Pieper: offset shoulder is rejected at construction")
{
    // Axes 1 and 2 do not intersect (shoulder offset a1 = 0.15). On pre-fix
    // code this chain constructed silently and returned a misleading per-pose
    // `unreachable`; the factory must reject it up front with the typed reason.
    auto chain = fixtures::make_offset_shoulder_puma<double>();
    auto solver = pieper_6r_solver<decltype(chain)>::make(chain);

    REQUIRE_FALSE(solver.has_value());
    CHECK(solver.error().reason == analytical_failure::degenerate_geometry);
    // The separation between axes 1 and 2 is a distance to a singular locus,
    // not an amount by which a target exceeds the workspace, so the diagnostic
    // carries no magnitude at all.
    CHECK_FALSE(solver.error().workspace_distance.has_value());
}

TEST_CASE("6R Pieper: near-spherical wrist is rejected at construction")
{
    // The wrist axes miss the common center by 5e-4: within the legacy 1e-3
    // sphericity gate, but three orders of magnitude beyond the solve
    // tolerance, so the chain is not actually solvable. The factory (anchored
    // to the acceptance tolerance) must reject it, unlike the old 1e-3 default.
    const double wrist_offset = 5e-4;
    auto chain = testing::unwrap(
        fixtures::make_near_spherical_wrist_puma<double>(wrist_offset),
        "make_near_spherical_wrist_puma");
    auto solver = pieper_6r_solver<decltype(chain)>::make(chain);

    REQUIRE_FALSE(solver.has_value());
    CHECK(solver.error().reason == analytical_failure::degenerate_geometry);

    // Confirm the premise: this chain really is unsolvable to tolerance, so
    // rejecting it is correct (not an over-eager gate).
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto fk = testing::fk_at(chain, q_known);
    CHECK_FALSE(fk_solvable(chain, fk.end_effector, 5e-4));
}

TEST_CASE("6R Pieper: the convenience function rejects an offset shoulder")
{
    // Pre-fix the free function built the solver through the public
    // constructor, which ran no shoulder gate at any tolerance, so this chain
    // reached the Paden-Kahan decomposition and came back with a per-pose
    // `unreachable`. Routed through the factory it fails at construction.
    auto chain = fixtures::make_offset_shoulder_puma<double>();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.2, -0.5, 0.6, 0.1, -0.2, 0.4;
    auto fk = testing::fk_at(chain, q_known);

    auto result = solve_6r(chain, fk.end_effector);

    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().reason == analytical_failure::degenerate_geometry);
    CHECK_FALSE(result.error().workspace_distance.has_value());
}

TEST_CASE("6R Pieper: a near-spherical wrist is rejected on both public paths")
{
    // Pre-fix the public constructor called the wrist-intersection helper
    // without a tolerance and took its 1e-3 default, so a 5e-4 miss was
    // admitted there and by the free function above it, while the factory
    // already refused it at the 1e-6 acceptance length. One tolerance now
    // governs both surviving paths.
    const double wrist_offset = 5e-4;
    auto chain = testing::unwrap(
        fixtures::make_near_spherical_wrist_puma<double>(wrist_offset),
        "make_near_spherical_wrist_puma");
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto fk = testing::fk_at(chain, q_known);

    auto factory = pieper_6r_solver<decltype(chain)>::make(chain);
    REQUIRE_FALSE(factory.has_value());
    CHECK(factory.error().reason == analytical_failure::degenerate_geometry);
    CHECK_FALSE(factory.error().workspace_distance.has_value());

    auto convenience = solve_6r(chain, fk.end_effector);
    REQUIRE_FALSE(convenience.has_value());
    CHECK(convenience.error().reason == analytical_failure::degenerate_geometry);
    CHECK_FALSE(convenience.error().workspace_distance.has_value());
}

TEST_CASE("6R Pieper: the shoulder-axis gate judges its distance against the "
          "position field")
{
    // The swept near-spherical family has a shoulder gap of exactly zero at
    // every offset, so the sweep above never reaches this gate. Driving it needs
    // a chain with a real gap and a tolerance whose two fields disagree: an
    // orientation field a million times looser must not admit an offset shoulder.
    auto chain = fixtures::make_offset_shoulder_puma<double>();
    auto lax_orientation = pieper_6r_solver<decltype(chain)>::make(
        chain, back_check_at(1e-6, 1.0));

    REQUIRE_FALSE(lax_orientation.has_value());
    CHECK(lax_orientation.error().reason == analytical_failure::degenerate_geometry);

    // The premise: this chain's gap is far above the position field and far
    // below the orientation one, so the two fields genuinely disagree here.
    const auto& a0 = chain.axis(0);
    const auto& a1 = chain.axis(1);
    double gap = detail::closest_approach_distance<double>(
        a0.omega().cross(a0.v()), a0.omega(),
        a1.omega().cross(a1.v()), a1.omega());
    CHECK(gap > 1e-6);
    CHECK(gap < 1.0);
}

TEST_CASE("6R Pieper: shoulder singularity returns the error channel")
{
    // Wrist center placed on the axis-1 line: joint 1 is undetermined. The
    // target IS reachable, so the pre-fix false `unreachable` is wrong; the
    // solver must signal `singular_configuration` out of band and populate NO
    // solutions (no 0 / NaN / inf sentinel in the success channel).
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_singular;
    q_singular << 0.0, -std::numbers::pi / 2, 0.0, 0.0, 0.0, 0.0;

    auto fk = testing::fk_at(chain, q_singular);

    // Precondition: the wrist center lies on the base (axis-1) z-line.
    Eigen::Vector3d wrist_center = fk.end_effector.translation()
        - fk.end_effector.rotation().act(Eigen::Vector3d(0.1, 0, 0));
    REQUIRE(std::hypot(wrist_center.x(), wrist_center.y()) < 1e-9);

    auto result = made(chain).solve(fk.end_effector);

    REQUIRE_FALSE(result.has_value());
    // The reason is asserted, never a joint value.
    CHECK(result.error().reason == analytical_failure::singular_configuration);
    CHECK(result.error().reason != analytical_failure::unreachable);
}

TEST_CASE("6R Pieper: wrist-intersection tolerance sweep (construction gate)")
{
    // Empirical sweep backing the choice of construction tolerance == the FK
    // acceptance tolerance (1e-6). For a family of near-spherical wrists whose
    // axes miss the common center by a swept distance d, we measure whether the
    // chain is FK-solvable to `tolerance` and whether the factory admits it.
    //
    // Measured on this geometry, by an independent forward map: the branches'
    // end-effector position error spreads over 0.21*d to 2.04*d. Only the lower
    // factor is sub-unit, so an admitted wrist yields at least one verifying
    // branch and not all eight -- the count assertion below pins that. The gate
    // takes d = 9e-7 and refuses d = 1e-6, and by d = 5e-6 no branch verifies.
    // The orientation field is set three orders away from the position field on
    // purpose: both gates judge a distance, so a gate that read the orientation
    // field would admit the unsolvable wrists below.
    const analytical_tolerances<double> pos_tol = back_check_at(1e-6, 1e-3);

    struct sample { double offset; bool expect_solvable; };
    const std::array<sample, 9> samples = {{
        {1e-8, true},  {1e-7, true},  {5e-7, true}, {8e-7, true}, {9e-7, true},
        {5e-6, false}, {1e-5, false}, {1e-4, false}, {1e-3, false},
    }};

    Eigen::Vector<double, 6> q_probe;
    q_probe << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;

    for (const auto& s : samples)
    {
        auto chain = testing::unwrap(
            fixtures::make_near_spherical_wrist_puma<double>(s.offset),
            "make_near_spherical_wrist_puma");
        auto fk = testing::fk_at(chain, q_probe);

        INFO("wrist offset = " << s.offset);
        bool solvable = fk_solvable(chain, fk.end_effector, s.offset);
        CHECK(solvable == s.expect_solvable);

        // The construction gate (anchored to pos_tol) must agree with actual
        // FK-solvability across the swept range.
        auto solver = pieper_6r_solver<decltype(chain)>::make(chain, pos_tol);
        CHECK(solver.has_value() == s.expect_solvable);
    }

    // Admission promises one verifying branch, not eight. The wide end of the
    // admitted band loses half of them, which is the claim the header makes and
    // the reason it does not claim more.
    auto wide = testing::unwrap(
        fixtures::make_near_spherical_wrist_puma<double>(9e-7),
        "make_near_spherical_wrist_puma");
    auto narrow = testing::unwrap(
        fixtures::make_near_spherical_wrist_puma<double>(1e-7),
        "make_near_spherical_wrist_puma");
    auto wide_result = made(wide).solve(
        testing::fk_at(wide, q_probe).end_effector);
    auto narrow_result = made(narrow).solve(
        testing::fk_at(narrow, q_probe).end_effector);
    REQUIRE(wide_result.has_value());
    REQUIRE(narrow_result.has_value());
    CHECK(narrow_result->count == 8);
    CHECK(wide_result->count == 4);
}

// Worst and best FK position residual over the branches a solver returned,
// measured by an independent forward map rather than by the solver.
template <typename Chain, typename Result>
static std::pair<double, double> position_residual_range(
    const Chain& chain, const Result& result, const se3<double>& target)
{
    double best = std::numeric_limits<double>::infinity();
    double worst = 0.0;
    for (int i = 0; i < result->count; ++i)
    {
        auto fk = testing::fk_at(chain, result->solutions[static_cast<std::size_t>(i)]);
        double pe = (fk.end_effector.translation() - target.translation()).norm();
        best = std::min(best, pe);
        worst = std::max(worst, pe);
    }
    return {best, worst};
}

TEST_CASE("6R Pieper: an acceptance tolerance below the module default rejects "
          "branches the default admits")
{
    // Wrist offset 1e-7 puts every branch's FK position residual in
    // [2.07e-08, 2.04e-07], strictly between a configured 1e-9 and the module
    // default 1e-6. Pre-fix the solve-time back-check took the helper's 1e-6
    // default, so a solver built at 1e-9 reported success with eight branches
    // whose worst residual was 204 times the configured bound.
    auto chain = testing::unwrap(
        fixtures::make_near_spherical_wrist_puma<double>(1e-7),
        "make_near_spherical_wrist_puma");
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto target = testing::fk_at(chain, q_known).end_effector;

    auto at_default = made(chain).solve(target);
    REQUIRE(at_default.has_value());
    REQUIRE(at_default->count > 0);
    auto [best, worst] = position_residual_range(chain, at_default, target);
    CHECK(best > 1e-9);
    CHECK(worst < 1e-6);

    // The sphericity gate admits this wrist at exactly its own miss distance,
    // so 1e-7 is the tightest back-check this chain can be asked for: below it
    // construction refuses and no back-check runs at all.
    auto at_banded = made(chain, back_check_at(1e-7, 1e-7)).solve(target);
    REQUIRE(at_banded.has_value());
    CHECK(at_banded->count < at_default->count);
    auto [tight_best, tight_worst] = position_residual_range(chain, at_banded, target);
    CHECK(tight_best > 1e-9);
    CHECK(tight_worst < 1e-7);
}

TEST_CASE("6R Pieper: an acceptance tolerance above the module default admits "
          "branches the default rejects")
{
    // Wrist offset 1e-4 misses the module default by two decades, so the
    // sphericity gate refuses the chain outright and no back-check runs; the
    // admission that follows is what the looser bound buys. Pre-fix the bare
    // constructor admitted this wrist at the intersection helper's 1e-3
    // default whatever tolerance it was handed.
    auto chain = testing::unwrap(
        fixtures::make_near_spherical_wrist_puma<double>(1e-4),
        "make_near_spherical_wrist_puma");
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto target = testing::fk_at(chain, q_known).end_effector;

    CHECK_FALSE(pieper_6r_solver<decltype(chain)>::make(chain).has_value());

    auto at_loose = made(chain, back_check_at(1e-3, 1e-3)).solve(target);
    REQUIRE(at_loose.has_value());
    REQUIRE(at_loose->count > 0);
    auto [best, worst] = position_residual_range(chain, at_loose, target);
    CHECK(best > 1e-6);
    CHECK(worst < 1e-3);
}

TEST_CASE("6R Pieper: the solver forwards both fields of its own tolerance to "
          "the back-check")
{
    // The helper-level case below pins the helper. This one pins the forward:
    // it is the solver's own stored tolerance that must arrive there, field for
    // field. The smallest positive threshold needs no residual band -- no
    // computed norm is below it -- so each probe is decided by which field the
    // comparison read.
    auto exact = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto target = testing::fk_at(exact, q_known).end_effector;

    auto baseline = made(exact).solve(target);
    REQUIRE(baseline.has_value());
    CHECK(baseline->count == 8);

    // That orientation field must reject every branch: a solver that passed
    // its position field to both comparisons would return all eight.
    CHECK_FALSE(made(exact, back_check_at(1e-6, smallest)).solve(target).has_value());

    // And the same position field, for the mirror substitution.
    CHECK_FALSE(made(exact, back_check_at(smallest, 1e-6)).solve(target).has_value());

    // Neither probe separates the fields from a swap of the two, because on an
    // exact chain both residuals sit at round-off, below either 1e-6. This one
    // does: the near-spherical wrist's position residual is ~2e-7 while its
    // orientation residual stays at round-off, so a swapped pair rejects.
    auto skewed = testing::unwrap(
        fixtures::make_near_spherical_wrist_puma<double>(1e-7),
        "make_near_spherical_wrist_puma");
    auto skewed_target = testing::fk_at(skewed, q_known).end_effector;
    CHECK(made(skewed, back_check_at(1e-6, 1e-12)).solve(skewed_target).has_value());
}

TEST_CASE("the FK back-check reads a length against the position field and an "
          "angle against the orientation field")
{
    // Two targets displaced from an exactly reachable pose by a known amount in
    // one quantity each: the rotated target's residual is exactly the rotation
    // vector's norm, the shifted target's is exactly the translation offset, and
    // the other residual is zero. Each pair of probes brackets its own residual,
    // so a threshold read from the wrong field flips one of the four.
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;
    auto exact = testing::fk_at(chain, q_known).end_effector;

    const double displacement = 1e-4;
    auto rotated = se3<double>(
        exact.rotation() * so3<double>::exp(Eigen::Vector3d(0, 0, displacement)),
        exact.translation());
    auto shifted = se3<double>(exact.rotation(),
        exact.translation() + Eigen::Vector3d(displacement, 0, 0));

    CHECK(detail::verify_analytical_solution(chain, q_known, rotated, true,
        verification_tolerance<double>(1e-6, 2 * displacement)));
    CHECK_FALSE(detail::verify_analytical_solution(chain, q_known, rotated, true,
        verification_tolerance<double>(1e-3, displacement / 2)));

    CHECK(detail::verify_analytical_solution(chain, q_known, shifted, true,
        verification_tolerance<double>(2 * displacement, 1e-6)));
    CHECK_FALSE(detail::verify_analytical_solution(chain, q_known, shifted, true,
        verification_tolerance<double>(displacement / 2, 1e-3)));
}

TEST_CASE("6R Pieper: asymmetric ZYX wrist solves via Euler extraction")
{
    // The ZYX wrist (w4 || z, w6 || x) is not symmetric, so the solver routes
    // through extract_asymmetric_euler rather than the ZYZ closed form. Every
    // returned solution must FK-back-verify (never trust the success report).
    auto chain = make_asymmetric_wrist_puma();
    Eigen::Vector<double, 6> q_known;
    q_known << 0.3, -0.4, 0.5, 0.2, -0.3, 0.1;

    auto fk = testing::fk_at(chain, q_known);
    auto result = made(chain).solve(fk.end_effector);

    REQUIRE(result.has_value());
    REQUIRE(result->count >= 1);

    bool found_match = false;
    for (int i = 0; i < result->count; ++i)
    {
        auto& sol = result->solutions[static_cast<std::size_t>(i)];
        for (int k = 0; k < 6; ++k)
            REQUIRE_FALSE(std::isnan(sol(k)));

        auto fk_check = testing::fk_at(chain, sol);
        double position_error = (fk_check.end_effector.translation()
            - fk.end_effector.translation()).norm();
        double orientation_error = (fk_check.end_effector.rotation().inverse()
            * fk.end_effector.rotation()).log().norm();
        CHECK(position_error < check_tolerance);
        CHECK(orientation_error < check_tolerance);
        if (position_error < check_tolerance && orientation_error < check_tolerance)
            found_match = true;
    }
    CHECK(found_match);
}

TEST_CASE("6R Pieper: theta5 near pi drives the symmetric gimbal branch")
{
    // A symmetric ZYZ wrist at theta5 = pi lands in the gimbal-lock case with
    // cos(theta5) < 0, exercising the R_mid_pi correction. The pose is
    // reachable, so a solution must be returned and FK-back-verify.
    auto chain = make_puma_chain();
    Eigen::Vector<double, 6> q_gimbal;
    q_gimbal << 0.3, -0.4, 0.5, 0.0, std::numbers::pi, 0.0;

    auto fk = testing::fk_at(chain, q_gimbal);
    auto result = made(chain).solve(fk.end_effector);

    REQUIRE(result.has_value());
    REQUIRE(result->count >= 1);

    bool found_match = false;
    for (int i = 0; i < result->count; ++i)
    {
        auto& sol = result->solutions[static_cast<std::size_t>(i)];
        for (int k = 0; k < 6; ++k)
            REQUIRE_FALSE(std::isnan(sol(k)));

        auto fk_check = testing::fk_at(chain, sol);
        double position_error = (fk_check.end_effector.translation()
            - fk.end_effector.translation()).norm();
        double orientation_error = (fk_check.end_effector.rotation().inverse()
            * fk.end_effector.rotation()).log().norm();
        CHECK(position_error < check_tolerance);
        CHECK(orientation_error < check_tolerance);
        if (position_error < check_tolerance && orientation_error < check_tolerance)
            found_match = true;
    }
    CHECK(found_match);
}

TEST_CASE("6R Pieper: make() rejects a prismatic joint up front")
{
    // The validating factory's joint-kind gate rejects a non-revolute axis with
    // degenerate_geometry before ever attempting a solve.
    auto chain = make_prismatic_third_joint_chain();
    auto solver = pieper_6r_solver<decltype(chain)>::make(chain);

    REQUIRE_FALSE(solver.has_value());
    CHECK(solver.error().reason == analytical_failure::degenerate_geometry);
}


/// A wrist center 1e-4 from the first axis: clear of the default shoulder gate,
/// inside a widened one, and well inside the reach.
static se3<double> near_shoulder_axis_target()
{
    return se3<double>(so3<double>::identity(), Eigen::Vector3d(0.1 + 1e-4, 0, 1.0));
}

TEST_CASE("6R Pieper: widening the back-check does not move the shoulder gate")
{
    auto chain = make_puma_chain();
    const auto target = near_shoulder_axis_target();
    REQUIRE(made(chain).solve(target).has_value());
    CHECK(made(chain, back_check_at(3e-3, 3e-3)).solve(target).has_value());

    auto shoulder = pieper_6r_solver<decltype(chain)>::default_tolerances();
    shoulder.shoulder_singularity = length_tolerance<double>(3e-3);
    auto refused = made(chain, shoulder).solve(target);
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().reason == analytical_failure::singular_configuration);
}

TEST_CASE("6R Pieper: the subproblem gates read the length field, not the "
          "back-check")
{
    // The second subproblem judges the wrist center's radius about the first
    // axis against the length threshold, so the same near-axis target that a
    // widened back-check solves is refused once only the length field widens.
    auto chain = make_puma_chain();
    auto length = pieper_6r_solver<decltype(chain)>::default_tolerances();
    length.length = length_tolerance<double>(3e-3);
    CHECK_FALSE(made(chain, length).solve(near_shoulder_axis_target()).has_value());

    // Out of reach by 1e-4 with the arm stretched along x: no back-check
    // threshold lets it through.
    const auto beyond = se3<double>(so3<double>::identity(), Eigen::Vector3d(0.8 + 1e-4, 0, 0.5));
    for (const auto& solver : {made(chain), made(chain, back_check_at(3e-3, 3e-3))})
    {
        auto result = solver.solve(beyond);
        REQUIRE_FALSE(result.has_value());
        CHECK(result.error().reason == analytical_failure::unreachable);
    }
}

TEST_CASE("6R Pieper: make() refuses a non-finite tolerance as such and a zero or "
          "negative one as invalid, before any geometry check")
{
    testing::check_tolerance_validation<
        pieper_6r_solver<decltype(fixtures::make_offset_shoulder_puma<double>())>>(
        fixtures::make_offset_shoulder_puma<double>());
    testing::check_tolerance_validation<
        pieper_6r_solver<decltype(fixtures::make_offset_shoulder_puma<float>())>>(
        fixtures::make_offset_shoulder_puma<float>());
}

TEST_CASE("6R Pieper: the default tolerances tie the length and shoulder gates "
          "to the back-check's position")
{
    using double_solver = pieper_6r_solver<zyy_zyz_6r_chain>;
    using float_solver = pieper_6r_solver<decltype(fixtures::make_offset_shoulder_puma<float>())>;
    constexpr auto at_double = double_solver::default_tolerances();
    constexpr auto at_float = float_solver::default_tolerances();

    CHECK(at_double.verification.position() == 1e-6);
    CHECK(at_double.verification.orientation() == 1e-6);
    CHECK(at_double.length.value() == 1e-6);
    CHECK(at_double.direction.value() == 1e-6);
    CHECK(at_double.shoulder_singularity.value() == 1e-6);
    CHECK(at_float.verification.position() == 1e-4f);
    CHECK(at_float.verification.orientation() == 1e-4f);
    CHECK(at_float.length.value() == 1e-4f);
    CHECK(at_float.direction.value() == 1e-6f);
    CHECK(at_float.shoulder_singularity.value() == 1e-4f);
    CHECK(at_double.wrist_singularity.value() == 2.5e-8);
    CHECK(at_float.wrist_singularity.value() == 2.5e-8f);
}
