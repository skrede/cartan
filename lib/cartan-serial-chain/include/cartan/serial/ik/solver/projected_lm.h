#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_PROJECTED_LM_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_PROJECTED_LM_H

/// Projected Levenberg-Marquardt IK solve policy with active-set box
///        projection, optional dogleg trust-region step, and built-in
///        Halton-seed re-seed on stall.
///
/// Speed-optimized solver: active-set projection handles joint limits
/// within the optimization step (not post-hoc clamping). The dogleg
/// option interpolates between Cauchy point and Gauss-Newton step.
///
/// On stall / divergence / per-attempt iteration_limit, the solver
/// internally re-seeds the joint configuration from a deterministic Halton
/// sequence and continues. Empirical falsification confirmed that for
/// projected LM the load-bearing recovery mechanism is the fresh
/// low-discrepancy seed, not warm-start lambda preservation; the restart
/// loop therefore lives inside the solver rather than in a separate
/// wrapper layer.
///
/// Reference: Lynch & Park, Modern Robotics, Sec. 6.2, pp. 224-230.
///            Nielsen, H.B., Damping Parameter in Marquardt's Method, 1999.
///            Nocedal & Wright, Numerical Optimization, Ch. 4 (dogleg).
///            Beeson & Ames, "TRAC-IK", 2015 (multi-start strategy).

#include "cartan/types.h"

#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/policy/limits_policy.h"
#include "cartan/serial/ik/policy/error_weight.h"
#include "cartan/serial/ik/concepts/solve_concept.h"
#include "cartan/serial/ik/detail/convergence.h"
#include "cartan/serial/ik/detail/stall_detection.h"
#include "cartan/serial/ik/detail/setup_validation.h"
#include "cartan/serial/ik/detail/entry_convergence.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"
#include "cartan/serial/ik/detail/criteria_validation.h"
#include "cartan/serial/ik/solver/detail/halton_seed_generator.h"

#include "cartan/lie/se3.h"
#include "cartan/serial/fk/jacobian.h"
#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"
#include "cartan/serial/fk/forward_kinematics.h"

#include <Eigen/Dense>

#include <cmath>
#include <array>
#include <vector>
#include <limits>
#include <optional>
#include <algorithm>
#include <type_traits>

namespace cartan
{

/// Square storage for the active (free) joint sub-Hessian. For a compile-time
/// joint count N the storage is max-size-fixed: an N x N capacity buffer held
/// inline (no heap) that is resized to the runtime free-joint count without
/// allocating. Because the operand is still dispatched at runtime size, the
/// factorization operates on the identical n_free x n_free block and yields
/// bit-identical results to the heap-backed dynamic matrix it replaces. For a
/// runtime-DOF chain (N == dynamic) it falls back to the dynamic matrix.
template <typename Scalar, int N>
using free_matrix = std::conditional_t<
    N == dynamic,
    Eigen::MatrixX<Scalar>,
    Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic, 0, N, N>>;

/// Column-vector counterpart of free_matrix (max-size-fixed N x 1 for fixed N).
template <typename Scalar, int N>
using free_vector = std::conditional_t<
    N == dynamic,
    Eigen::VectorX<Scalar>,
    Eigen::Matrix<Scalar, Eigen::Dynamic, 1, 0, N, 1>>;

/// Projected Levenberg-Marquardt IK solve policy with active-set box projection
/// and built-in Halton-seed re-seed on stall.
template <chain Chain, typename LimitsPolicy = no_limits>
class projected_lm
{
public:
    using chain_type = Chain;
    using scalar_type = typename Chain::scalar_type;
    static constexpr int joints = Chain::joints;
    using limits_type = LimitsPolicy;

    using position_type = typename joint_state<scalar_type, joints>::position_type;

    static_assert(std::is_floating_point_v<scalar_type>, "projected_lm requires a floating-point Scalar type");

private:
    // Max-size-fixed temporaries for the per-step active-set solve. On a
    // fixed-N chain these hold their storage inline and resize within the N
    // bound without heap allocation; the LDLT path therefore performs no
    // per-step allocation. (dls uses JacobiSVD, which may allocate internally,
    // so the allocation-free guarantee is scoped to this solver.)
    static constexpr int active_capacity = (joints == dynamic) ? 1 : joints;

    using free_mat = free_matrix<scalar_type, joints>;
    using free_vec = free_vector<scalar_type, joints>;
    using free_jac = std::conditional_t<
        joints == dynamic,
        Eigen::Matrix<scalar_type, 6, Eigen::Dynamic>,
        Eigen::Matrix<scalar_type, 6, Eigen::Dynamic, 0, 6, active_capacity>>;

    using free_index_storage = std::conditional_t<
        joints == dynamic,
        std::vector<int>,
        std::array<int, static_cast<std::size_t>(active_capacity)>>;

    // Active (non-clamped) joint index list. For fixed N this is a std::array
    // plus a runtime count -- no std::vector, so no per-step heap allocation.
    struct active_set
    {
        free_index_storage indices{};
        int count{0};

        int operator[](int i) const
        {
            return indices[static_cast<std::size_t>(i)];
        }
    };

public:

    struct options
    {
        scalar_type initial_lambda_factor{scalar_type(1e-3)};
        scalar_type stall_threshold{scalar_type(1e-6)};
        scalar_type divergence_factor{scalar_type(10)};
        int stall_window{5};
        int max_restarts{20};
        bool use_dogleg{false};
        scalar_type trust_region_radius{scalar_type(1.0)};
    };

    projected_lm()
        : projected_lm(options{})
    {
    }

    explicit projected_lm(const options& opts)
        : m_q(detail::poison_joint_position<scalar_type, joints>())
        , m_best_q(detail::poison_joint_position<scalar_type, joints>())
        , m_q_min(detail::poison_joint_position<scalar_type, joints>())
        , m_q_max(detail::poison_joint_position<scalar_type, joints>())
        , m_seed_reference(detail::poison_joint_position<scalar_type, joints>())
        , m_options(opts)
    {
    }

    void setup(
        const Chain& chain,
        const se3<scalar_type>& target,
        const position_type& q0,
        const convergence_criteria<scalar_type>& criteria)
    {
        setup(chain, target, q0, criteria, error_weight<scalar_type>{});
    }

    void setup(
        const Chain& chain,
        const se3<scalar_type>& target,
        const position_type& q0,
        const convergence_criteria<scalar_type>& criteria,
        const error_weight<scalar_type>& weight)
    {
        // Half of what every attempt below is entitled to assume; the joint
        // count recorded here is the other half, re-checked against the chain
        // step() is handed. Latching a failure into the status member is how a
        // void setup() reports.
        if (auto held = cartan::detail::validate_solve_inputs(chain, target, q0); !held)
        {
            m_status = held.error();
            return;
        }
        if (auto refused = tolerance_refusal(criteria); refused)
        {
            m_status = *refused;
            return;
        }

        m_setup_joints = chain.num_joints();

        m_seed_reference = q0;
        m_restart_count = 0;
        m_total_iterations = 0;
        m_best_error = std::numeric_limits<scalar_type>::max();
        m_best_feasible = false;
        m_best_valid = false;
        m_aborted = false;

        initialize_attempt(chain, target, q0, criteria, weight);
        m_entry_seed = m_q != q0 ? std::optional<position_type>(q0) : std::nullopt;
    }

    step_result<scalar_type> step(const Chain& chain, int N)
    {
        m_status = cartan::detail::chain_bound_status(m_status, m_setup_joints, chain);

        // The loop below admits any status that is not converged, which a
        // terminal setup status would pass. The predicate is load-bearing for
        // restart-on-stall and is left alone; the failed setup returns here.
        if (cartan::detail::is_setup_failure(m_status))
        {
            return {m_status, {0, m_error_norm}};
        }

        int units = 0;
        if (m_aborted)
        {
            return {ik_status::aborted, {0, m_error_norm}};
        }
        if (auto entry = entry_status(chain, N); entry)
        {
            ++m_total_iterations;
            update_best(chain);
            return {*entry, {1, m_error_norm}};
        }
        while (units < N && m_status != ik_status::converged)
        {
            auto inner_status = perform_lm_iteration(chain);
            ++m_total_iterations;
            ++units;

            if (inner_status == ik_status::converged)
            {
                m_status = ik_status::converged;
                update_best(chain);
                break;
            }
            if (inner_status == ik_status::running)
            {
                continue;
            }

            // Terminal attempt: fold its final iterate into the feasibility-first
            // best-so-far before discarding it for a fresh seed.
            update_best(chain);

            if (m_restart_count >= m_options.max_restarts)
            {
                m_status = inner_status;
                break;
            }

            auto q_new = halton_seed_generator<Chain>{chain, m_seed_reference}(m_restart_count);
            ++m_restart_count;

            // Free restart event: re-initialize the attempt without billing
            // additional units beyond the failing inner attempt's per-iter charge.
            initialize_attempt(chain, m_target, q_new, m_criteria, m_weight);
        }
        return {m_status, {units, m_error_norm}};
    }

    bool converged() const { return m_status == ik_status::converged; }
    // Report the feasibility-first best-so-far iterate, not the last attempt's
    // final configuration, so a terminal solve still surfaces its best result.
    const position_type& solution() const { return m_best_valid ? m_best_q : m_q; }
    scalar_type error_norm() const { return m_best_valid ? m_best_error : m_error_norm; }
    int iterations() const { return m_total_iterations; }
    // The step loop admits any non-converged status, so the latch rather than
    // the status is what stops it; the status is set so status() agrees.
    void abort()
    {
        m_aborted = true;
        m_status = ik_status::aborted;
    }
    scalar_type lambda() const { return m_lambda; }
    void set_lambda(scalar_type l) { m_lambda = l; }
    ik_status status() const { return m_status; }

private:
    std::optional<ik_status> tolerance_refusal(const convergence_criteria<scalar_type>& criteria) const
    {
        if (auto refused = cartan::detail::criteria_status(criteria); refused)
        {
            return refused;
        }
        return cartan::detail::tolerance_status<scalar_type>({m_options.initial_lambda_factor, m_options.stall_threshold,
            m_options.divergence_factor, m_options.trust_region_radius});
    }

    // Held only when clamping moved the seed, which can hide a target it already meets.
    std::optional<ik_status> entry_status(const Chain& chain, int N)
    {
        if (!m_entry_seed || N <= 0 || m_status != ik_status::running)
        {
            return std::nullopt;
        }
        auto entry = cartan::detail::converged_at_entry(chain, m_target, *m_entry_seed, m_criteria, m_error_norm);
        if (entry)
        {
            m_q = *m_entry_seed;
            m_status = *entry;
        }
        m_entry_seed.reset();
        return entry;
    }

    // Retain the best-so-far iterate lexicographically: a feasible iterate always
    // beats an infeasible one, and among equally-feasible iterates the lower pose
    // error wins. Uses the shared feasibility predicate.
    void update_best(const Chain& chain)
    {
        // Rank the pose-equivalence class, not the raw iterate: canonicalize a
        // COPY into limits (m_q, the working iterate, is left untouched -- wrapping
        // it would be a clamp) and store the in-limits representative as best. The
        // pose is invariant under the wrap, so m_error_norm is unchanged.
        position_type q_canon = m_q;
        bool feasible = cartan::detail::feasible_after_canonicalization(
            q_canon, chain, cartan::detail::default_feasibility_tol<scalar_type>());
        bool better = !m_best_valid
            || (feasible && !m_best_feasible)
            || (feasible == m_best_feasible && m_error_norm < m_best_error);
        if (better)
        {
            m_best_q = q_canon;
            m_best_error = m_error_norm;
            m_best_feasible = feasible;
            m_best_valid = true;
        }
    }

    void initialize_attempt(
        const Chain& chain,
        const se3<scalar_type>& target,
        const position_type& q0,
        const convergence_criteria<scalar_type>& criteria,
        const error_weight<scalar_type>& weight)
    {
        m_target = target;
        m_q = q0;
        m_criteria = criteria;
        m_weight = weight;
        m_iterations = 0;
        m_status = ik_status::running;
        m_nu = scalar_type(2);
        m_delta = m_options.trust_region_radius;
        m_error_history.clear();

        int n = chain.num_joints();
        if constexpr (joints == dynamic)
        {
            m_q_min.resize(n);
            m_q_max.resize(n);
        }
        for (int i = 0; i < n; ++i)
        {
            m_q_min(i) = chain.limits()[static_cast<std::size_t>(i)].position_min();
            m_q_max(i) = chain.limits()[static_cast<std::size_t>(i)].position_max();
        }

        m_q = m_q.cwiseMax(m_q_min).cwiseMin(m_q_max);

        auto fk = forward_kinematics_unchecked(chain, m_q);
        m_V_b = (fk.end_effector.inverse() * m_target).log();
        m_error_norm = m_V_b.norm();
        m_weighted_error_norm = m_weight.apply(m_V_b).norm();
        m_initial_error = m_weighted_error_norm;

        auto J_b = body_jacobian_unchecked(chain, fk);
        auto J_w = weighted_jacobian(J_b);
        auto JtJ = (J_w.transpose() * J_w).eval();
        scalar_type max_diag{0};
        for (int i = 0; i < n; ++i)
        {
            max_diag = std::max(max_diag, JtJ(i, i));
        }
        m_lambda = m_options.initial_lambda_factor * max_diag;
        if (m_lambda < std::numeric_limits<scalar_type>::epsilon())
        {
            m_lambda = scalar_type(1e-4);
        }
    }

    ik_status perform_lm_iteration(const Chain& chain)
    {
        if (m_status != ik_status::running)
        {
            return m_status;
        }

        auto fk = forward_kinematics_unchecked(chain, m_q);
        m_V_b = (fk.end_effector.inverse() * m_target).log();

        if (auto s = check_convergence_and_limits(chain); s != ik_status::running)
        {
            return s;
        }

        auto J_b = body_jacobian_unchecked(chain, fk);
        auto J_w = weighted_jacobian(J_b);
        auto e_w = m_weight.apply(m_V_b);
        int n = static_cast<int>(J_w.cols());
        auto H = (J_w.transpose() * J_w).eval();
        auto g = (J_w.transpose() * e_w).eval();

        auto free_indices = identify_active_set(g, n);
        position_type dq = solve_projected_system(J_w, H, g, free_indices, n);

        auto [q_trial, V_b_trial, rho] = evaluate_trial_step(chain, dq, H, g);

        update_damping(rho, dq, q_trial, V_b_trial);

        m_error_norm = m_V_b.norm();
        m_weighted_error_norm = m_weight.apply(m_V_b).norm();
        auto stall_result = cartan::detail::check_stall_divergence(
            m_error_history, m_weighted_error_norm, m_initial_error,
            m_options.stall_window, m_options.stall_threshold,
            m_options.divergence_factor);
        if (stall_result != ik_status::running)
        {
            m_status = stall_result;
            return m_status;
        }

        cartan::detail::enforce_limits<LimitsPolicy>(m_q, chain);
        return m_status;
    }

    // Scaling the Jacobian's rows up front, rather than placing a diagonal
    // between the transpose and its operand, keeps the normal-equation products
    // in the same two-factor expression shape Eigen sees today. At a unit weight
    // the scaling is an exact multiply by one, so the trajectory is unchanged to
    // the last mantissa bit.
    jacobian_matrix<scalar_type, joints> weighted_jacobian(
        const jacobian_matrix<scalar_type, joints>& J_b) const
    {
        return m_weight.weights.asDiagonal() * J_b;
    }

    ik_status check_convergence_and_limits(const Chain& chain)
    {
        // Raw (unweighted) stopping test for cross-solver uniformity; m_weight
        // continues to shape the objective and step, not the tolerance gate.
        if (cartan::detail::is_converged_unweighted(m_V_b, m_criteria))
        {
            m_error_norm = m_V_b.norm();
            // Converged implies feasible as a property of the pose-equivalence
            // class. The active-set projection keeps m_q inside the box, so the
            // canonicalization is structurally a no-op here; it is applied for
            // uniformity with the unconstrained trust-region solvers and to stay
            // correct should the projection ever be relaxed. Never a clamp.
            m_status = cartan::detail::feasible_after_canonicalization(
                    m_q, chain, cartan::detail::default_feasibility_tol<scalar_type>())
                ? ik_status::converged
                : ik_status::joint_limit_hit;
            return m_status;
        }

        ++m_iterations;
        if (m_iterations >= m_criteria.max_iterations_per_attempt)
        {
            m_error_norm = m_V_b.norm();
            m_status = ik_status::iteration_limit;
            return m_status;
        }

        return ik_status::running;
    }

    active_set identify_active_set(const auto& g, int n)
    {
        active_set free_indices;
        if constexpr (joints == dynamic)
        {
            free_indices.indices.reserve(static_cast<std::size_t>(n));
        }
        for (int i = 0; i < n; ++i)
        {
            bool at_lower = (m_q(i) <= m_q_min(i) + std::numeric_limits<scalar_type>::epsilon());
            bool at_upper = (m_q(i) >= m_q_max(i) - std::numeric_limits<scalar_type>::epsilon());
            bool active = (at_lower && g(i) < scalar_type(0)) ||
                          (at_upper && g(i) > scalar_type(0));
            if (!active)
            {
                if constexpr (joints == dynamic)
                {
                    free_indices.indices.push_back(i);
                }
                else
                {
                    free_indices.indices[static_cast<std::size_t>(free_indices.count)] = i;
                }
                ++free_indices.count;
            }
        }
        return free_indices;
    }

    template <typename JacobianType, typename HessianType, typename GradientType>
    position_type solve_projected_system(
        const JacobianType& J_w,
        const HessianType& H,
        const GradientType& g,
        const active_set& free_indices,
        int n)
    {
        int n_free = free_indices.count;
        position_type dq;
        if constexpr (joints == dynamic)
        {
            dq = position_type::Zero(n);
        }
        else
        {
            dq = position_type::Zero();
        }

        if (n_free == 0)
        {
            return dq;
        }

        free_mat H_free(n_free, n_free);
        free_vec g_free(n_free);
        for (int i = 0; i < n_free; ++i)
        {
            g_free(i) = g(free_indices[i]);
            for (int j = 0; j < n_free; ++j)
            {
                H_free(i, j) = H(free_indices[i], free_indices[j]);
            }
        }

        free_vec dq_free;
        if (m_options.use_dogleg)
        {
            dq_free = dogleg_step(J_w, H_free, g_free, free_indices, n_free);
        }
        else
        {
            free_mat A = H_free;
            for (int i = 0; i < n_free; ++i)
            {
                A(i, i) += m_lambda;
            }
            dq_free = A.ldlt().solve(g_free);
        }

        for (int i = 0; i < n_free; ++i)
        {
            dq(free_indices[i]) = dq_free(i);
        }
        return dq;
    }

    template <typename HessianType, typename GradientType>
    struct trial_result
    {
        position_type q_trial;
        vector6<scalar_type> V_b_trial;
        scalar_type rho;
    };

    template <typename HessianType, typename GradientType>
    auto evaluate_trial_step(
        const Chain& chain,
        const position_type& dq,
        const HessianType& H,
        const GradientType& g) -> trial_result<HessianType, GradientType>
    {
        position_type q_trial = (m_q + dq).cwiseMax(m_q_min).cwiseMin(m_q_max);
        auto fk_trial = forward_kinematics_unchecked(chain, q_trial);
        auto V_b_trial = (fk_trial.end_effector.inverse() * m_target).log();

        scalar_type error_old_sq = m_weight.apply(m_V_b).squaredNorm();
        scalar_type error_new_sq = m_weight.apply(V_b_trial).squaredNorm();
        scalar_type actual_reduction = scalar_type(0.5) * (error_old_sq - error_new_sq);

        scalar_type predicted_reduction;
        if (m_options.use_dogleg)
        {
            predicted_reduction = dq.dot(g) - scalar_type(0.5) * dq.dot(H * dq);
        }
        else
        {
            predicted_reduction = scalar_type(0.5) * (dq.transpose() * (m_lambda * dq + g)).value();
        }

        scalar_type rho{0};
        if (std::abs(predicted_reduction) > std::numeric_limits<scalar_type>::epsilon())
        {
            rho = actual_reduction / predicted_reduction;
        }

        return {q_trial, V_b_trial, rho};
    }

    void update_damping(
        scalar_type rho,
        const position_type& dq,
        const position_type& q_trial,
        const vector6<scalar_type>& V_b_trial)
    {
        if (rho > scalar_type(0))
        {
            m_q = q_trial;
            m_V_b = V_b_trial;

            if (m_options.use_dogleg)
            {
                if (rho > scalar_type(0.75))
                {
                    m_delta = std::max(m_delta, scalar_type(3) * dq.norm());
                }
                else if (rho < scalar_type(0.25))
                {
                    m_delta *= scalar_type(0.25);
                }
            }
            else
            {
                scalar_type factor = scalar_type(1) - std::pow(scalar_type(2) * rho - scalar_type(1), scalar_type(3));
                m_lambda *= std::max(scalar_type(1) / scalar_type(3), factor);
                m_nu = scalar_type(2);
            }
        }
        else
        {
            if (m_options.use_dogleg)
            {
                m_delta *= scalar_type(0.25);
            }
            else
            {
                m_lambda *= m_nu;
                m_nu *= scalar_type(2);
            }
        }
    }

    template <typename JacobianType>
    free_vec dogleg_step(
        const JacobianType& J_w,
        const free_mat& H_free,
        const free_vec& g_free,
        const active_set& free_indices,
        int n_free)
    {
        free_vec delta_sd = g_free;

        free_jac J_w_free(6, n_free);
        for (int i = 0; i < n_free; ++i)
        {
            J_w_free.col(i) = J_w.col(free_indices[i]);
        }

        scalar_type g_sq = g_free.squaredNorm();
        auto Jg = (J_w_free * g_free).eval();
        scalar_type Jg_sq = Jg.squaredNorm();
        scalar_type t = (Jg_sq > std::numeric_limits<scalar_type>::epsilon())
            ? g_sq / Jg_sq
            : scalar_type(1);

        free_mat H_reg = H_free;
        for (int i = 0; i < n_free; ++i)
        {
            H_reg(i, i) += std::numeric_limits<scalar_type>::epsilon() * scalar_type(100);
        }
        free_vec delta_gn = H_reg.ldlt().solve(g_free);

        scalar_type delta_gn_norm = delta_gn.norm();
        scalar_type sd_scaled_norm = t * delta_sd.norm();

        if (delta_gn_norm <= m_delta)
        {
            return delta_gn;
        }

        if (sd_scaled_norm >= m_delta)
        {
            return (m_delta / delta_sd.norm()) * delta_sd;
        }

        free_vec a = t * delta_sd;
        free_vec b = delta_gn;
        free_vec d = b - a;

        // These vectors are max-size-fixed, so Eigen picks its vectorized reduction
        // traversal from the dynamic-size branch and computes the packet count at
        // run time. Whenever the run-time free-joint count is below the packet
        // width that count is zero and the loop body never executes, but GCC cannot
        // prove it and models a speculative full-width load bounded by the
        // compile-time maximum instead. Clang is clean on the same source and the
        // reported access width follows the vector register width, which is what
        // marks this as a modeling artifact rather than a live over-read.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Warray-bounds"
#endif
        scalar_type a_sq = a.squaredNorm();
        scalar_type d_sq = d.squaredNorm();
        scalar_type a_dot_d = a.dot(d);
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif
        scalar_type delta_sq = m_delta * m_delta;

        scalar_type discriminant = a_dot_d * a_dot_d - d_sq * (a_sq - delta_sq);
        scalar_type beta = (-a_dot_d + std::sqrt(std::max(scalar_type(0), discriminant))) / d_sq;
        beta = std::clamp(beta, scalar_type(0), scalar_type(1));

        return a + beta * d;
    }

    se3<scalar_type> m_target{se3<scalar_type>::identity()};
    position_type m_q;
    position_type m_best_q;
    position_type m_q_min;
    position_type m_q_max;
    position_type m_seed_reference;
    std::optional<position_type> m_entry_seed;
    vector6<scalar_type> m_V_b{vector6<scalar_type>::Zero()};
    convergence_criteria<scalar_type> m_criteria{};
    error_weight<scalar_type> m_weight{};
    options m_options{};
    cartan::detail::error_ring<scalar_type> m_error_history;
    scalar_type m_initial_error{};
    // The reported norm keeps its unweighted meaning for the public accessor and
    // the best-so-far ranking; the weighted one is what the step minimizes, so it
    // is the quantity the stall and divergence detector watches.
    scalar_type m_error_norm{};
    scalar_type m_weighted_error_norm{};
    scalar_type m_lambda{};
    scalar_type m_nu{scalar_type(2)};
    scalar_type m_delta{scalar_type(1)};
    scalar_type m_best_error{std::numeric_limits<scalar_type>::max()};
    int m_iterations{};
    int m_total_iterations{};
    int m_restart_count{};
    int m_setup_joints{-1};
    ik_status m_status{ik_status::not_initialized};
    bool m_best_feasible{false};
    bool m_best_valid{false};
    bool m_aborted{false};
};

}

#endif
