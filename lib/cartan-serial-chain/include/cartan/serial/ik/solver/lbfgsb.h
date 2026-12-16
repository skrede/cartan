#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_LBFGSB_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_LBFGSB_H

/// L-BFGS-B IK solve policy with generalized Cauchy point and subspace minimization.
///
/// Convergence-optimized IK solver using the analytical gradient (SE(3) log
/// Jacobian) for box-constrained optimization. Joint limits are enforced via
/// the generalized Cauchy point, which identifies the active set, followed by
/// subspace minimization on free variables.
///
/// Reference: Byrd, Lu, Nocedal, Zhu. A Limited Memory Algorithm for Bound
///            Constrained Optimization. SIAM J. Scientific Computing, 1995.

#include "cartan/types.h"

#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/policy/limits_policy.h"
#include "cartan/serial/ik/policy/error_weight.h"
#include "cartan/serial/ik/concepts/solve_concept.h"
#include "cartan/serial/ik/solver/detail/box_step.h"
#include "cartan/serial/ik/solver/detail/analytical_gradient.h"
#include "cartan/serial/ik/detail/convergence.h"
#include "cartan/serial/ik/detail/position_bounds.h"
#include "cartan/serial/ik/detail/stall_detection.h"
#include "cartan/serial/ik/detail/setup_validation.h"
#include "cartan/serial/ik/detail/entry_convergence.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"

#include "cartan/lie/se3.h"
#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <tuple>
#include <vector>
#include <utility>
#include <concepts>
#include <optional>
#include <algorithm>

namespace cartan
{

/// L-BFGS-B IK solve policy: convergence-optimized via analytical gradient.
///
/// Each step() call performs one L-BFGS-B iteration:
/// 1. Convergence check
/// 2. Generalized Cauchy point (GCP) to identify active set
/// 3. Two-loop recursion for L-BFGS direction on free variables
/// 4. Subspace minimization
/// 5. Backtracking Armijo line search with bound clamping
/// 6. L-BFGS history update
/// 7. Stall/divergence detection
///
/// Reference: Byrd, Lu, Nocedal, Zhu, SIAM J. Sci. Comput., 1995.
template <chain Chain, typename LimitsPolicy = clamp_limits,
          typename ObjectivePolicy = ik_se3_objective<Chain>>
class builtin_lbfgsb
{
public:
    using chain_type = Chain;
    using scalar_type = typename Chain::scalar_type;
    static constexpr int joints = Chain::joints;
    using limits_type = LimitsPolicy;

    using position_type = typename joint_state<scalar_type, joints>::position_type;

    static_assert(std::is_floating_point_v<scalar_type>, "builtin_lbfgsb requires a floating-point Scalar type");

    struct options
    {
        int history_depth{5};
        scalar_type line_search_c{scalar_type(1e-4)};
        scalar_type line_search_shrink{scalar_type(0.5)};
        int max_line_search_steps{20};
        scalar_type stall_threshold{scalar_type(1e-10)};
        scalar_type divergence_factor{scalar_type(10)};
        int stall_window{15};
    };

    builtin_lbfgsb()
        : builtin_lbfgsb(options{})
    {
    }

    explicit builtin_lbfgsb(const options& opts)
        : m_q(detail::poison_joint_position<scalar_type, joints>())
        , m_gradient(detail::poison_joint_position<scalar_type, joints>())
        , m_lower(detail::poison_joint_position<scalar_type, joints>())
        , m_upper(detail::poison_joint_position<scalar_type, joints>())
        , m_options(opts)
    {
    }

    template <typename Derived>
    void setup(
        const Chain& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria)
    {
        setup(chain, target, q0, criteria, error_weight<scalar_type>{});
    }

    template <typename Derived>
    void setup(
        const Chain& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria,
        const error_weight<scalar_type>& weight)
    {
        // Half of what the iteration loop below is entitled to assume; the
        // joint count recorded here is the other half, re-checked against the
        // chain step() is handed. Latching a failure into the status member is
        // how a void setup() reports: the loop's running guard refuses to run.
        auto refused = cartan::detail::setup_refusal(chain, target, q0, criteria, {m_options.line_search_c,
            m_options.line_search_shrink, m_options.stall_threshold, m_options.divergence_factor}, weight);
        if (refused)
        {
            m_status = *refused;
            return;
        }

        m_setup_joints = chain.num_joints();
        m_target = target;
        m_criteria = criteria;
        m_weight = weight;
        start_at(chain, q0.derived());
    }

    step_result<scalar_type> step(const Chain& chain, int N)
    {
        m_status = cartan::detail::chain_bound_status(m_status, m_setup_joints, chain);
        if (auto entry = m_entry.run(chain, N, m_target, m_criteria, m_q, m_error_norm, m_status); entry)
        {
            ++m_iterations;
            return {*entry, {1, m_error_norm}};
        }
        int units = 0;
        while (units < N && m_status == ik_status::running)
        {
            ++units;
            iterate(chain);
        }
        if (units > 0)
        {
            measure_residual(chain);
        }
        return {m_status, {units, m_error_norm}};
    }

    bool converged() const { return m_status == ik_status::converged; }
    const position_type& solution() const { return m_q; }
    scalar_type error_norm() const { return m_error_norm; }
    int iterations() const { return m_iterations; }
    void abort() { m_status = ik_status::aborted; }
    ik_status status() const { return m_status; }

private:
    struct descent_result
    {
        position_type direction;
        scalar_type directional_derivative;
        scalar_type max_alpha;
    };

    void start_at(const Chain& chain, const position_type& q0)
    {
        m_iterations = 0;
        m_status = ik_status::running;
        m_error_history.clear();
        m_gamma = scalar_type(1);
        std::tie(m_lower, m_upper) = cartan::detail::position_bounds(chain);
        m_q = q0.cwiseMax(m_lower).cwiseMin(m_upper);
        m_entry.arm(q0, m_q);
        auto result = ObjectivePolicy::evaluate_with_gradient(chain, m_target, m_q, m_weight);
        m_f = result.info.objective;
        m_gradient = result.gradient;
        m_body_error = result.info.body_error;
        m_weighted_error = result.info.weighted_error;
        m_error_norm = result.info.body_error.norm();
        m_stall_error = m_error_norm;
        m_initial_error = m_error_norm;
        m_s_history.clear();
        m_y_history.clear();
        m_rho_history.clear();
    }

    void iterate(const Chain& chain)
    {
        if (auto halt = terminal_status(); halt)
        {
            m_status = *halt;
            return;
        }
        auto [direction, directional_derivative, max_alpha] = compute_descent_direction();
        if (max_alpha < std::numeric_limits<scalar_type>::epsilon() || directional_derivative >= scalar_type(0))
        {
            update_stall_detection();
            return;
        }
        position_type q_old = m_q;
        position_type g_old = m_gradient;
        if (!armijo_line_search(chain, direction, directional_derivative, max_alpha, m_f))
        {
            update_stall_detection();
            return;
        }
        update_lbfgs_history(q_old, g_old);
        update_stall_detection();
        cartan::detail::enforce_limits<LimitsPolicy>(m_q, chain);
    }

    // The line search keeps the iterate inside the box, so only a policy that
    // moves it further leaves the residual measured there behind.
    void measure_residual(const Chain& chain)
    {
        m_error_norm = m_stall_error;
        if constexpr (!std::same_as<LimitsPolicy, no_limits> && !std::same_as<LimitsPolicy, clamp_limits>)
        {
            if (m_status != ik_status::converged)
            {
                m_error_norm = cartan::detail::entry_error(chain, m_target, m_q).norm();
            }
        }
    }

    // Raw (unweighted) stopping test: error_weight biases the objective and
    // step, but the convergence tolerance is checked on the unweighted body
    // error so it matches every other solver's gate.
    std::optional<ik_status> terminal_status()
    {
        if (cartan::detail::is_converged_unweighted(m_body_error, m_criteria))
        {
            ++m_iterations;
            return ik_status::converged;
        }
        if (++m_iterations >= m_criteria.max_iterations_per_attempt)
        {
            return ik_status::iteration_limit;
        }
        return std::nullopt;
    }

    descent_result compute_descent_direction()
    {
        position_type direction = compute_lbfgs_direction();
        scalar_type max_alpha = cartan::detail::max_box_step(direction, m_q, m_lower, m_upper);

        if (max_alpha < std::numeric_limits<scalar_type>::epsilon())
        {
            return {direction, scalar_type(0), max_alpha};
        }

        scalar_type dd = m_gradient.dot(direction);

        if (dd >= scalar_type(0))
        {
            direction = -m_gradient;
            cartan::detail::block_at_bounds(direction, m_q, m_lower, m_upper);
            dd = m_gradient.dot(direction);
            max_alpha = cartan::detail::max_box_step(direction, m_q, m_lower, m_upper);
        }

        return {direction, dd, max_alpha};
    }

    bool armijo_line_search(
        const Chain& chain,
        const position_type& direction,
        scalar_type directional_derivative,
        scalar_type max_alpha,
        scalar_type f_old)
    {
        scalar_type alpha = std::min(scalar_type(1), max_alpha);

        for (int ls = 0; ls < m_options.max_line_search_steps; ++ls)
        {
            position_type q_trial = (m_q + alpha * direction)
                .cwiseMax(m_lower).cwiseMin(m_upper);

            auto result = ObjectivePolicy::evaluate_with_gradient(
                chain, m_target, q_trial, m_weight);
            scalar_type f_trial = result.info.objective;

            if (f_trial <= f_old + m_options.line_search_c * alpha * directional_derivative)
            {
                m_q = q_trial;
                m_f = f_trial;
                m_gradient = result.gradient;
                m_body_error = result.info.body_error;
                m_weighted_error = result.info.weighted_error;
                m_stall_error = result.info.body_error.norm();
                return true;
            }

            alpha *= m_options.line_search_shrink;
        }

        return false;
    }

    void update_lbfgs_history(const position_type& q_old, const position_type& g_old)
    {
        position_type s_k = m_q - q_old;
        position_type y_k = m_gradient - g_old;
        scalar_type ys = y_k.dot(s_k);

        // Skips a curvature at rounding level, as L-BFGS-B 3.0 does in mainlb
        // (Morales and Nocedal, ACM TOMS 38(1), 2011).
        if (ys > std::numeric_limits<scalar_type>::epsilon() * std::abs(g_old.dot(s_k)))
        {
            if (static_cast<int>(m_s_history.size()) >= m_options.history_depth)
            {
                m_s_history.erase(m_s_history.begin());
                m_y_history.erase(m_y_history.begin());
                m_rho_history.erase(m_rho_history.begin());
            }
            m_s_history.push_back(s_k);
            m_y_history.push_back(y_k);
            m_rho_history.push_back(scalar_type(1) / ys);

            scalar_type yy = y_k.squaredNorm();
            if (yy > scalar_type(0))
            {
                m_gamma = ys / yy;
            }
        }
    }

    position_type compute_lbfgs_direction()
    {
        position_type q_r = m_gradient;

        std::size_t m = m_s_history.size();
        std::vector<scalar_type> alpha_store(m);

        for (std::size_t k = 0; k < m; ++k)
        {
            const std::size_t i = m - 1 - k;
            alpha_store[i] = m_rho_history[i] * m_s_history[i].dot(q_r);
            q_r -= alpha_store[i] * m_y_history[i];
        }

        q_r *= m_gamma;

        for (std::size_t i = 0; i < m; ++i)
        {
            scalar_type beta = m_rho_history[i] * m_y_history[i].dot(q_r);
            q_r += (alpha_store[i] - beta) * m_s_history[i];
        }

        position_type direction = -q_r;

        cartan::detail::block_at_bounds(direction, m_q, m_lower, m_upper);

        return direction;
    }

    void update_stall_detection()
    {
        auto stall_result = cartan::detail::check_stall_divergence(
            m_error_history, m_stall_error, m_initial_error,
            m_options.stall_window, m_options.stall_threshold,
            m_options.divergence_factor);
        if (stall_result != ik_status::running)
        {
            m_status = stall_result;
        }
    }

    se3<scalar_type> m_target{se3<scalar_type>::identity()};
    position_type m_q;
    position_type m_gradient;
    position_type m_lower;
    position_type m_upper;
    cartan::detail::entry_check<Chain> m_entry;
    vector6<scalar_type> m_body_error{vector6<scalar_type>::Zero()};
    vector6<scalar_type> m_weighted_error{vector6<scalar_type>::Zero()};
    convergence_criteria<scalar_type> m_criteria{};
    error_weight<scalar_type> m_weight{};
    options m_options{};
    cartan::detail::error_ring<scalar_type> m_error_history;
    std::vector<position_type> m_s_history;
    std::vector<position_type> m_y_history;
    std::vector<scalar_type> m_rho_history;
    scalar_type m_initial_error{};
    // Held apart from the reported residual: an iteration that measures nothing
    // feeds the stall test the last line search's value again.
    scalar_type m_stall_error{};
    scalar_type m_error_norm{};
    scalar_type m_f{};
    scalar_type m_gamma{scalar_type(1)};
    int m_iterations{};
    int m_setup_joints{-1};
    ik_status m_status{ik_status::not_initialized};
};

template <chain Chain, typename LimitsPolicy = clamp_limits>
using lbfgsb = builtin_lbfgsb<Chain, LimitsPolicy>;

}

#endif
