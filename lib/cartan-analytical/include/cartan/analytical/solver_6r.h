#ifndef HPP_GUARD_CARTAN_ANALYTICAL_SOLVER_6R_H
#define HPP_GUARD_CARTAN_ANALYTICAL_SOLVER_6R_H

#include "cartan/analytical/analytical_types.h"
#include "cartan/analytical/analytical_solver.h"
#include "cartan/analytical/analytical_tolerances.h"
#include "cartan/analytical/paden_kahan.h"
#include "cartan/analytical/detail/axis_rotation.h"
#include "cartan/analytical/detail/clamped_trig.h"
#include "cartan/analytical/detail/fk_verification.h"
#include "cartan/analytical/detail/wrist_center.h"

#include "cartan/serial/chain/joint_tags.h"
#include "cartan/serial/chain/chain_concept.h"
#include "cartan/serial/chain/static_chain.h"
#include "cartan/serial/chain/kinematic_chain.h"

#include "cartan/lie/se3.h"
#include "cartan/lie/so3.h"
#include "cartan/detail/epsilon.h"

#include <array>
#include <cmath>
#include "cartan/expected.h"
#include <numbers>
#include <optional>

namespace cartan
{

/// Closed-form IK solver for 6R mechanisms with Pieper geometry
/// (last three revolute axes intersecting at a common wrist center).
///
/// Decomposes IK into:
///   1. Inverse position: find joints 1-3 from wrist center position
///      using SP3 + SP2/SP1 (up to 4 solutions).
///   2. Inverse orientation: for each position solution, find joints 4-6
///      from wrist rotation matrix via Euler angle extraction
///      (up to 2 per position solution = 8 total).
///
/// All solutions are FK-verified with both position and orientation checks.
///
/// Reference: Lynch & Park, Modern Robotics, Sec. 6.1.1, pp. 219-223.
///            Murray, Li and Sastry (1994), Section 3.3.
template <chain Chain>
class pieper_6r_solver
{
public:
    using chain_type = Chain;
    using scalar_type = typename Chain::scalar_type;
    static constexpr int joints = 6;
    static constexpr int max_solutions = 8;

    /// Construction-time geometry validation. Returns a ready solver only when
    /// the chain satisfies the Pieper preconditions this closed form relies on;
    /// otherwise fails loudly with `degenerate_geometry` rather than deferring
    /// to a misleading per-pose `unreachable`. Validated:
    ///   1. exactly 6 revolute joints;
    ///   2. axes 1 and 2 intersect (their closest-approach distance is below the
    ///      acceptance tolerance) -- an offset shoulder breaks the SP2 reference
    ///      point and cannot be solved by this decomposition;
    ///   3. the wrist is spherical: axes 4, 5, 6 meet at a common center within
    ///      the acceptance tolerance.
    ///
    /// Both gates judge a distance, so both read the verification position field
    /// -- the same threshold the FK back-check applies to its position residual.
    /// The solve-time gates each read their own field instead. This is the only
    /// place the wrist intersection is computed, so no path can take the
    /// intersection helper's far looser default. The tolerances are validated
    /// before any of the geometry.
    ///
    /// What admission does and does not promise, measured on the swept
    /// near-spherical family in the 6R solver test suite: a wrist whose axes
    /// miss each other by a distance d spreads its branches' end-effector
    /// position error over 0.21*d to 2.04*d. Only the lower factor is below one,
    /// so an admitted chain is guaranteed to yield **at least one** verifying
    /// branch -- not all eight. Branches do fall out inside the admitted band:
    /// at the default tolerance the family returns eight branches at d = 1e-7
    /// and four at d = 9e-7. Above the gate the whole family fails, which is
    /// what the old 1e-3 sphericity default let through.
    ///
    /// The gate admits d strictly below the position tolerance: it takes
    /// d = 9e-7 and refuses d = 1e-6 at a tolerance of 1e-6. That edge is
    /// conservative rather than exact -- d = 1e-6 still yields four verifying
    /// branches -- and it is the edge a caller can rely on.
    static cartan::expected<pieper_6r_solver, analytical_error<scalar_type>>
    make(const Chain& chain,
         analytical_tolerances<scalar_type> tolerances = default_tolerances())
    {
        if (std::optional<analytical_failure> failure = detail::tolerance_failure(tolerances))
        {
            return cartan::unexpected(analytical_error<scalar_type>{*failure, std::nullopt});
        }
        if (chain.num_joints() != 6)
        {
            return cartan::unexpected(analytical_error<scalar_type>{
                analytical_failure::degenerate_geometry, std::nullopt});
        }
        for (int i = 0; i < 6; ++i)
        {
            if (!chain.axis(i).is_revolute())
            {
                return cartan::unexpected(analytical_error<scalar_type>{
                    analytical_failure::degenerate_geometry, std::nullopt});
            }
        }

        // Assumption (2): shoulder axes 1 and 2 must intersect.
        const auto& a0 = chain.axis(0);
        const auto& a1 = chain.axis(1);
        scalar_type shoulder_gap = detail::closest_approach_distance<scalar_type>(
            a0.omega().cross(a0.v()), a0.omega(),
            a1.omega().cross(a1.v()), a1.omega());
        if (shoulder_gap > tolerances.verification.position())
        {
            return cartan::unexpected(analytical_error<scalar_type>{
                analytical_failure::degenerate_geometry, std::nullopt});
        }

        // Assumption (3): spherical wrist at the acceptance tolerance.
        auto wrist = detail::find_wrist_intersection(
            chain.axis(3), chain.axis(4), chain.axis(5),
            tolerances.verification.position());
        if (!wrist)
        {
            return cartan::unexpected(analytical_error<scalar_type>{
                analytical_failure::degenerate_geometry, std::nullopt});
        }

        return pieper_6r_solver(chain, tolerances, *wrist);
    }

    /// The length and shoulder gates take the back-check's position threshold,
    /// so the float widening that keeps reachable poses verifying reaches them.
    static constexpr analytical_tolerances<scalar_type> default_tolerances()
    {
        constexpr scalar_type position = default_verification_tolerance_v<scalar_type>.position();
        return analytical_tolerances<scalar_type>{
            .verification = default_verification_tolerance_v<scalar_type>,
            .length = length_tolerance<scalar_type>(position),
            .direction = default_direction_tolerance_v<scalar_type>,
            .shoulder_singularity = length_tolerance<scalar_type>(position),
            .wrist_singularity = default_wrist_singularity_tolerance_v<scalar_type>};
    }

    cartan::expected<
        analytical_result<scalar_type, 6, 8>,
        analytical_error<scalar_type>>
    solve(const se3<scalar_type>& target) const
    {
        // Step 1: Compute wrist center position from target pose
        vector3<scalar_type> p_wrist = detail::compute_wrist_center(target, m_tool_offset);

        // Shoulder singularity: when the wrist center lies on the axis-1 line,
        // joint 1 is undetermined (the arm can spin about axis 1 without moving
        // the wrist center). The target IS reachable, but the configuration is
        // singular -- so this is signaled out of band with the error channel,
        // NOT as a false `unreachable` and NEVER by writing a representative
        // into `result.solutions`. A success-channel sentinel (0 / NaN / inf)
        // would flow into the exhaustive runner's seed-selection and could be
        // executed as a real solution (jump-to-zero at a singularity).
        {
            vector3<scalar_type> to_wrist = p_wrist - m_q[0];
            vector3<scalar_type> radial =
                to_wrist - m_omega[0].dot(to_wrist) * m_omega[0];
            if (radial.norm() < m_tolerances.shoulder_singularity.value())
            {
                return cartan::unexpected(analytical_error<scalar_type>{
                    analytical_failure::singular_configuration, std::nullopt});
            }
        }

        // Step 2: Inverse position -- find joints 1-3 from wrist center.
        // Same SP3+SP2 decomposition as the 3R solver.

        // Reference point: intersection of axes 1 and 2
        vector3<scalar_type> r = detail::closest_approach_midpoint<scalar_type>(
            m_q[0], m_omega[0], m_q[1], m_omega[1]);

        // SP3: find theta3 such that rotating wrist_center_home about axis 3
        // gives a point at distance ||p_wrist - r|| from r.
        scalar_type delta = (p_wrist - r).norm();

        auto sp3_result = paden_kahan_3(
            m_omega[2], m_q[2], m_wrist_center_home, r, delta, m_tolerances.length);

        if (!sp3_result)
        {
            return cartan::unexpected(
                subproblem_error<scalar_type>(sp3_result.error()));
        }

        analytical_result<scalar_type, 6, 8> result;
        bool any_candidate = false;

        // For each theta3 candidate, find theta1/theta2 and then wrist angles
        for (int i = 0; i < sp3_result->count; ++i)
        {
            scalar_type theta3 = sp3_result->solutions[static_cast<std::size_t>(i)];

            vector3<scalar_type> p_prime = detail::rotate_point_about_axis(
                m_omega[2], m_q[2], m_wrist_center_home, theta3);

            // SP2: find (theta1, theta2) via two successive rotations
            auto sp2_result = paden_kahan_2(
                m_omega[0], m_omega[1], r, p_prime, p_wrist, m_tolerances.length);
            if (!sp2_result)
                continue;

            for (int j = 0; j < sp2_result->count; ++j)
            {
                auto [theta1, theta2] =
                    sp2_result->solutions[static_cast<std::size_t>(j)];

                // Step 3: Inverse orientation -- extract joints 4-6
                // Compute R_03: rotation due to joints 1-3
                auto R_03 = compute_rotation_123(theta1, theta2, theta3);
                // Desired wrist rotation: R_wrist = R_03^(-1) * R_target
                auto R_wrist = R_03.inverse() * target.rotation();

                // Extract Euler angles from R_wrist for joints 4-6
                auto euler_solutions = extract_wrist_angles(R_wrist);

                for (int k = 0; k < euler_solutions.count; ++k)
                {
                    auto [theta4, theta5, theta6] =
                        euler_solutions.solutions[static_cast<std::size_t>(k)];

                    Eigen::Vector<scalar_type, 6> q_candidate;
                    q_candidate << theta1, theta2, theta3, theta4, theta5, theta6;
                    any_candidate = true;

                    if (detail::verify_analytical_solution(
                            m_chain, q_candidate, target, true, m_tolerances.verification))
                    {
                        // Return a single canonical representative per physical
                        // configuration: wrap to (-pi, pi] and drop duplicates
                        // that coincide modulo 2*pi (including pi/-pi boundary
                        // aliases).
                        Eigen::Vector<scalar_type, 6> q_wrapped =
                            wrap_config(q_candidate);
                        if (is_duplicate_config(result, q_wrapped))
                            continue;

                        result.solutions[static_cast<std::size_t>(result.count)]
                            = q_wrapped;
                        ++result.count;
                        if (result.count >= max_solutions)
                            return result;
                    }
                }
            }
        }

        if (result.count > 0)
            return result;

        // Rejecting every branch is not a proof that no solution exists, so the
        // report names the rejection and claims nothing about the workspace.
        // Where the second subproblem placed no branch at all there is nothing
        // to have rejected, and the decomposition broke down instead.
        return cartan::unexpected(analytical_error<scalar_type>{
            any_candidate ? analytical_failure::verification_failed
                          : analytical_failure::singular_configuration,
            std::nullopt});
    }

private:
    /// Alias for the chain's floating-point type, used throughout the private
    /// helpers below. Keeps the body verbatim after the class template was
    /// re-shaped from <typename Scalar, joint_tag... Joints> to <chain Chain>.
    using Scalar = scalar_type;

    /// The wrist center comes from the caller because make() has already
    /// computed it while gating sphericity; deriving it a second time here
    /// would be a second gate at a second tolerance.
    pieper_6r_solver(
        const Chain& chain,
        const analytical_tolerances<scalar_type>& tolerances,
        const vector3<scalar_type>& wrist_center)
        : m_chain(chain)
        , m_wrist_center_home(wrist_center)
        , m_tolerances(tolerances)
    {
        for (std::size_t i = 0; i < 6; ++i)
        {
            const auto& s = chain.axis(static_cast<int>(i));
            m_omega[i] = s.omega();
            m_q[i] = s.omega().cross(s.v());
        }

        // Tool offset: vector from wrist center to EE in home config,
        // expressed in the home rotation frame (body frame).
        vector3<scalar_type> tool_offset_world =
            chain.home().translation() - m_wrist_center_home;
        m_tool_offset = chain.home().rotation().inverse().act(tool_offset_world);
    }

    /// Wrap a joint angle to the half-open interval (-pi, pi]. std::remainder
    /// maps into [-pi, pi]; the boundary is nudged so the interval is
    /// half-open, giving a single canonical representative per angle.
    static Scalar wrap_angle(Scalar theta)
    {
        Scalar w = std::remainder(theta, Scalar(2) * std::numbers::pi_v<Scalar>);
        if (w <= -std::numbers::pi_v<Scalar>)
            w += Scalar(2) * std::numbers::pi_v<Scalar>;
        return w;
    }

    /// Wrap every component of a joint configuration to (-pi, pi].
    static Eigen::Vector<Scalar, 6> wrap_config(
        const Eigen::Vector<Scalar, 6>& q)
    {
        Eigen::Vector<Scalar, 6> w;
        for (int i = 0; i < 6; ++i)
            w(i) = wrap_angle(q(i));
        return w;
    }

    /// Return true when q coincides, joint-by-joint modulo 2*pi, with a
    /// configuration already stored in result. Comparing the wrapped difference
    /// also collapses boundary duplicates (a joint at +pi versus -pi).
    static bool is_duplicate_config(
        const analytical_result<Scalar, 6, 8>& result,
        const Eigen::Vector<Scalar, 6>& q)
    {
        for (int i = 0; i < result.count; ++i)
        {
            const auto& other = result.solutions[static_cast<std::size_t>(i)];
            bool same = true;
            for (int j = 0; j < 6; ++j)
            {
                if (std::abs(wrap_angle(q(j) - other(j)))
                    > detail::sqrt_epsilon_v<Scalar>)
                {
                    same = false;
                    break;
                }
            }
            if (same)
                return true;
        }
        return false;
    }

    /// Compute the rotation from base to joint 3 frame:
    /// R_03 = exp(omega1*t1) * exp(omega2*t2) * exp(omega3*t3) * R_home_03
    ///
    /// For the rotation contribution of joints 1-3, we compute
    /// the cumulative rotation from the home configuration.
    so3<Scalar> compute_rotation_123(
        Scalar theta1, Scalar theta2, Scalar theta3) const
    {
        // Rotation contribution of each joint
        auto R1 = so3<Scalar>::exp(m_omega[0] * theta1);
        auto R2 = so3<Scalar>::exp(m_omega[1] * theta2);
        auto R3 = so3<Scalar>::exp(m_omega[2] * theta3);

        // R_03 = R1 * R2 * R3 * R_home
        // But for the PoE formulation, the home rotation already encodes
        // the reference orientation. We need the rotation at the wrist:
        // T(q) = exp(S1*q1) * ... * exp(S6*q6) * M
        // The rotation at the wrist (after joints 1-3) in space frame is:
        // R_03 = R1 * R2 * R3
        // And the target rotation = R_03 * R_wrist_home * R_456
        // So R_wrist = (R_03 * R_wrist_home)^(-1) * R_target
        // = R_wrist_home^(-1) * R_03^(-1) * R_target

        // Actually in PoE formulation:
        // R_target = R1 * R2 * R3 * R4 * R5 * R6 * R_home
        // So R4 * R5 * R6 = (R1*R2*R3)^(-1) * R_target * R_home^(-1)
        // We return R1*R2*R3 and the caller handles it.
        return R1 * R2 * R3;
    }

    /// Euler angle result for the wrist: up to 2 solutions.
    struct euler_result
    {
        struct angles { Scalar theta4, theta5, theta6; };
        std::array<angles, 2> solutions;
        int count{0};
    };

    /// Extract wrist joint angles (theta4, theta5, theta6) from the wrist
    /// rotation matrix. Uses the joint tag types at positions 3,4,5 to
    /// determine the Euler angle convention.
    ///
    /// R_wrist = R_03^(-1) * R_target * R_home^(-1)
    /// = exp(omega4*t4) * exp(omega5*t5) * exp(omega6*t6)
    euler_result extract_wrist_angles(
        const so3<Scalar>& R_wrist_input) const
    {
        // The actual wrist rotation to decompose:
        // R_target = R_03 * R4 * R5 * R6 * R_home
        // R4*R5*R6 = R_03^(-1) * R_target * R_home^(-1)
        // The caller passes R_03^(-1) * R_target, so we need to
        // post-multiply by R_home^(-1)
        auto R = R_wrist_input * m_chain.home().rotation().inverse();
        matrix3<Scalar> M = R.matrix();

        return extract_euler_dispatch(M);
    }

    /// Dispatch to the correct Euler angle extraction. The runtime axis-pattern
    /// detection lives in extract_euler_general; the wrist-axis dispatch used
    /// to be parameterized on the joint tags but those parameters were dropped
    /// when the solver was re-templated against the chain concept.
    euler_result extract_euler_dispatch(
        const matrix3<Scalar>& R) const
    {
        return extract_euler_general(R);
    }

    /// General Euler angle extraction using the stored wrist axis directions.
    ///
    /// Decompose R = exp(omega4*t4) * exp(omega5*t5) * exp(omega6*t6)
    /// using the approach from Murray, Li & Sastry.
    ///
    /// For the middle axis (joint 5), we can extract theta5 from the
    /// known rotation structure. Then theta4 and theta6 follow from
    /// single-axis subproblems.
    euler_result extract_euler_general(
        const matrix3<Scalar>& R) const
    {
        euler_result result;

        // Use Paden-Kahan subproblem approach for Euler angle extraction.
        // Pick a reference vector not aligned with any wrist axis.
        // Apply R to it, then decompose using subproblems.
        //
        // R * v = exp(w4*t4) * exp(w5*t5) * exp(w6*t6) * v
        //
        // We choose a reference point p and target p' = R * p, then:
        //   1. SP3 for theta5: ||exp(w5*t5)*exp(w6*t6)*p - q|| = ||R^T * exp(w4*t4)^(-1) * p' - q||
        //   ... This gets complicated. Instead, use the closed-form ZYZ/ZYX approach
        //   when axes match standard patterns, and a general subproblem approach otherwise.

        // Detect the axis pattern from stored omega directions
        const auto& w4 = m_omega[3];
        const auto& w5 = m_omega[4];
        const auto& w6 = m_omega[5];

        // Check for ZYZ pattern (omega4 || omega6, both perpendicular to omega5)
        Scalar w4_dot_w6 = std::abs(w4.dot(w6));
        Scalar w4_dot_w5 = std::abs(w4.dot(w5));

        bool is_symmetric = w4_dot_w6 > Scalar(1) - detail::sqrt_epsilon_v<Scalar>
            && w4_dot_w5 < detail::sqrt_epsilon_v<Scalar>;

        if (is_symmetric)
        {
            // Symmetric Euler angles (like ZYZ, XYX, etc.)
            // theta5 from the diagonal element along the common axis direction.
            // w6 is passed so the extractor can correct the theta6 sign when the
            // outer wrist axis opposes the inner one (w4 anti-parallel to w6).
            return extract_symmetric_euler(R, w4, w5, w6);
        }

        // Asymmetric Euler angles (like ZYX, XYZ, etc.)
        return extract_asymmetric_euler(R, w4, w5, w6);
    }

    /// Symmetric Euler angle extraction (e.g., ZYZ, XYX).
    /// R = Rot(w4, t4) * Rot(w5, t5) * Rot(w6, t6) where w4 || w6.
    euler_result extract_symmetric_euler(
        const matrix3<Scalar>& R,
        const vector3<Scalar>& w_outer,
        const vector3<Scalar>& w_middle,
        const vector3<Scalar>& w6) const
    {
        euler_result result;

        // The extraction below expresses both outer rotations about w_outer.
        // When joint 6 rotates about an axis anti-parallel to w_outer, the
        // recovered angle is about w_outer, i.e. the negative of the actual
        // joint-6 angle; flip its sign so the returned theta6 is about w6.
        const Scalar t6_sign = (w_outer.dot(w6) < Scalar(0)) ? Scalar(-1) : Scalar(1);

        // Build a frame: w_outer is one axis, w_middle is perpendicular
        // Express R in this frame to get standard Euler angles.
        // For a ZYZ-like wrist: the outer axis is w_outer, middle is w_middle.
        //
        // theta5 = acos(w_outer^T * R * w_outer)
        // When sin(theta5) != 0:
        //   theta4 = atan2(w_middle^T * R * w_outer, -(w_outer x w_middle)^T * R * w_outer)
        //   theta6 = atan2(w_outer^T * R * w_middle, w_outer^T * R * (w_outer x w_middle))

        vector3<Scalar> w_cross = w_outer.cross(w_middle);

        Scalar cos_theta5 = w_outer.dot(R * w_outer);
        Scalar theta5 = detail::safe_acos(cos_theta5);

        Scalar sin_theta5 = std::sin(theta5);

        if (std::abs(sin_theta5) < detail::sqrt_epsilon_v<Scalar>)
        {
            // Gimbal lock: only theta4 + theta6 (or theta4 - theta6) is determined.
            // Set theta6 = 0 and solve for theta4.
            Scalar theta4_plus_theta6;

            if (cos_theta5 > Scalar(0))
            {
                // theta5 ~ 0: R ~ Rot(w_outer, theta4 + theta6)
                // Extract combined angle from rotation in the plane perpendicular to w_outer
                Scalar c = w_middle.dot(R * w_middle);
                Scalar s = w_cross.dot(R * w_middle);
                theta4_plus_theta6 = std::atan2(s, c);
            }
            else
            {
                // theta5 ~ pi: R ~ Rot(w_outer, theta4 - theta6) * Rot(w_middle, pi)
                // The rotation flips the middle axis direction.
                // R * w_middle should be close to Rot(w_outer, theta4-theta6) * (-w_middle)
                // for ZYZ with theta5=pi.
                // Let R2 = R * Rot(w_middle, pi)^(-1) = R * Rot(w_middle, -pi)
                // Then R2 ~ Rot(w_outer, theta4 - theta6)
                matrix3<Scalar> R_mid_pi = (Scalar(2) * w_middle * w_middle.transpose()
                    - matrix3<Scalar>::Identity());
                matrix3<Scalar> R2 = R * R_mid_pi;
                Scalar c = w_middle.dot(R2 * w_middle);
                Scalar s = w_cross.dot(R2 * w_middle);
                theta4_plus_theta6 = std::atan2(s, c);
            }

            result.solutions[0] = {theta4_plus_theta6, theta5, Scalar(0)};
            result.count = 1;
            return result;
        }

        // Non-degenerate case: two solutions from theta5 sign ambiguity
        for (int sign = 0; sign < 2; ++sign)
        {
            Scalar t5 = (sign == 0) ? theta5 : -theta5;
            Scalar st5 = std::sin(t5);

            Scalar t4 = std::atan2(
                w_middle.dot(R * w_outer) / st5,
                -w_cross.dot(R * w_outer) / st5);

            Scalar t6 = std::atan2(
                w_outer.dot(R * w_middle) / st5,
                w_outer.dot(R * w_cross) / st5);

            result.solutions[static_cast<std::size_t>(result.count)] =
                {t4, t5, t6_sign * t6};
            ++result.count;
        }

        return result;
    }

    /// Asymmetric Euler angle extraction (e.g., ZYX, XYZ).
    /// R = Rot(w4, t4) * Rot(w5, t5) * Rot(w6, t6) where w4, w5, w6 are distinct.
    euler_result extract_asymmetric_euler(
        const matrix3<Scalar>& R,
        const vector3<Scalar>& w4,
        const vector3<Scalar>& w5,
        const vector3<Scalar>& w6) const
    {
        euler_result result;

        // For asymmetric Euler: sin(theta5) comes from a specific element.
        // General approach: w4^T * R * w6 = w4^T * Rot(w4,t4) * Rot(w5,t5) * Rot(w6,t6) * w6
        // Since Rot(w4,t4) * w4 = w4 and w6^T * Rot(w6,t6) = w6^T:
        //   w4^T * R * w6 = w4^T * Rot(w5, t5) * w6
        //
        // For perpendicular axes: w4^T * Rot(w5,t5) * w6 involves sin/cos of t5.
        // Let's use the Paden-Kahan SP1 approach for the general case.

        // Use subproblem decomposition:
        // Choose reference vector p (not aligned with any axis).
        // p' = R * p
        // exp(w4*t4) * exp(w5*t5) * exp(w6*t6) * p = p'
        //
        // SP3 on w5: rotate p'' about w5 to match a distance constraint.
        // This is the most robust general approach.

        // SP3: find theta5 such that
        // || exp(w5*t5) * exp(w6*t6) * p - q || = || exp(-w4*t4) * p' - q ||
        // Since we don't know t4 yet, use the distance trick:
        // || rotated_p - origin || is preserved by rotation about w4 through origin,
        // so || p' - origin || = || exp(w4*t4)^(-1) * p' - origin ||.
        // Then: || exp(w5*t5) * (exp(w6*t6) * p) - origin || = || p' ||
        // But that's just ||p|| = ||p'|| = 1 (if p is unit), which is always true.
        //
        // Better approach: use a point NOT on the wrist center.
        // Actually for pure rotations through origin, all points preserve distance.
        //
        // Use the direct approach: compute w4^T * R * w6 to get theta5 info.

        // Direct element extraction for general 3-axis rotation:
        // R = Rot(w4, t4) * Rot(w5, t5) * Rot(w6, t6)
        // Key relation: w4^T * R * w6 depends only on t5 (not t4 or t6)
        // because w4 is eigenvector of Rot(w4,t4) and w6 is eigenvector of Rot(w6,t6).
        //
        // w4^T * Rot(w5, t5) * w6 = cos(t5)*(w4.w6) + (1-cos(t5))*(w4.w5)*(w5.w6) + sin(t5)*(w4.(w5 x w6))

        Scalar a = w4.dot(w6);
        Scalar b = w4.dot(w5) * w5.dot(w6);
        Scalar c_coeff = w4.dot(w5.cross(w6));
        Scalar rhs = w4.dot(R * w6);

        // rhs = cos(t5)*a + (1-cos(t5))*b + sin(t5)*c_coeff
        // rhs = cos(t5)*(a - b) + b + sin(t5)*c_coeff
        // A*cos(t5) + C*sin(t5) = rhs - b
        Scalar A = a - b;
        Scalar C = c_coeff;
        Scalar D = rhs - b;

        Scalar amplitude = std::sqrt(A * A + C * C);
        if (amplitude < detail::sqrt_epsilon_v<Scalar>)
        {
            // Degenerate: axes are aligned in a way that prevents decomposition.
            // Try a single solution with theta5 = 0.
            result.solutions[0] = {Scalar(0), Scalar(0), Scalar(0)};
            result.count = 0; // Will rely on FK verification to filter
            return result;
        }

        Scalar ratio = D / amplitude;
        if (std::abs(ratio) > Scalar(1) + detail::sqrt_epsilon_v<Scalar>)
            return result; // No solution

        Scalar base_angle = std::atan2(C, A);
        Scalar offset = detail::safe_acos(ratio);

        // Two theta5 candidates
        std::array<Scalar, 2> theta5_candidates = {
            base_angle + offset,
            base_angle - offset
        };
        int num_t5 = (offset < detail::sqrt_epsilon_v<Scalar>) ? 1 : 2;

        for (int idx = 0; idx < num_t5; ++idx)
        {
            Scalar t5 = theta5_candidates[static_cast<std::size_t>(idx)];

            // With theta5 known, compute R5 = Rot(w5, t5)
            // R = Rot(w4, t4) * R5 * Rot(w6, t6)
            // Rot(w4, t4) = R * Rot(w6, t6)^(-1) * R5^(-1)
            // Let R_left = R * R5^(-1)... no, order matters.
            // R * Rot(w6, -t6) = Rot(w4, t4) * R5
            // R5^(-1) * Rot(w4, -t4) * R = Rot(w6, t6)
            //
            // Use SP1 to find t4 and t6:
            // Rot(w4, t4) * (R5 * w6) = R * w6  (since Rot(w6,t6)*w6 = w6)
            // -> SP1 for t4
            // Rot(w6, t6) * w4 = R5^(-1) * Rot(w4, -t4) * R * w4... complex.
            //
            // Simpler: after finding t5,
            // R4 * R5 * R6 = R
            // R4 = R * R6^(-1) * R5^(-1)
            // Since R6 * w6 = w6: R * w6 = R4 * R5 * w6
            // SP1: find t4 such that Rot(w4, t4) rotates (R5*w6) to (R*w6)

            auto R5 = so3<Scalar>::exp(w5 * t5);
            vector3<Scalar> R5_w6 = R5.act(w6);
            vector3<Scalar> R_w6 = R * w6;

            auto t4_result = paden_kahan_1_direction(w4, R5_w6, R_w6, m_tolerances.direction);
            if (!t4_result)
                continue;
            Scalar t4 = *t4_result;

            // Now find t6:
            // R4^(-1) * R * R6 = R5 (where R6 rotates about w6)
            // R6 = R5^(-1) * R4^(-1) * R
            // Since R4^(-1) * w4 = w4: w4^T * R = w4^T * R4 * R5 * R6
            // w4 stays fixed under R4, so: R4^T * R = R5 * R6
            // SP1: Rot(w6, t6) rotates some reference to match
            // R6 * (R5^(-1) * w4) = (R4^(-1) * R)^(-1)... getting complicated.
            //
            // Direct: R6 = R5^(-1) * R4^(-1) * R
            // t6 via SP1: Rot(w6, t6) * (some_vec) = R6 * (some_vec)
            // where some_vec is not aligned with w6.

            auto R4 = so3<Scalar>::exp(w4 * t4);
            auto R6_computed = R5.inverse() * (R4.inverse() * so3<Scalar>(Eigen::Quaternion<Scalar>(R)));

            // Extract t6 from R6_computed using SP1 with a reference vector
            // perpendicular to w6
            vector3<Scalar> ref = w5; // w5 is not parallel to w6 (asymmetric case)
            if (std::abs(ref.dot(w6)) > Scalar(1) - detail::sqrt_epsilon_v<Scalar>)
            {
                ref = w4;
            }
            vector3<Scalar> ref_rotated = R6_computed.act(ref);

            auto t6_result = paden_kahan_1_direction(
                w6, ref, ref_rotated, m_tolerances.direction);
            if (!t6_result)
                continue;
            Scalar t6 = *t6_result;

            result.solutions[static_cast<std::size_t>(result.count)] =
                {t4, t5, t6};
            ++result.count;
        }

        return result;
    }

    chain_type m_chain;
    std::array<vector3<Scalar>, 6> m_omega;
    std::array<vector3<Scalar>, 6> m_q;
    vector3<Scalar> m_wrist_center_home;
    vector3<Scalar> m_tool_offset;
    analytical_tolerances<Scalar> m_tolerances;
};

static_assert(analytical_solver<pieper_6r_solver<static_chain<double,
    revolute_z, revolute_y, revolute_y, revolute_z, revolute_y, revolute_z>>>,
    "pieper_6r_solver must satisfy analytical_solver concept");

static_assert(analytical_solver<pieper_6r_solver<kinematic_chain<double, dynamic>>>,
    "pieper_6r_solver must also satisfy analytical_solver concept against dynamic chain");

/// A chain the Pieper decomposition does not support is reported through the
/// same channel as an unsolvable pose, so a caller that only inspects the
/// error never sees an unvalidated solver.
template <typename Scalar, joint_tag... Joints>
cartan::expected<analytical_result<Scalar, 6, 8>, analytical_error<Scalar>>
solve_6r(
    const static_chain<Scalar, Joints...>& chain,
    const se3<Scalar>& target)
{
    auto solver = pieper_6r_solver<static_chain<Scalar, Joints...>>::make(chain);
    if (!solver)
        return cartan::unexpected(solver.error());
    return solver->solve(target);
}

}

#endif
