#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_NEWTON_RAPHSON_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_NEWTON_RAPHSON_H

/// Newton-Raphson IK solve policy with undamped Gauss-Newton Hessian
///        and backtracking Armijo line search for globalization.
///
/// Reference: Nocedal & Wright, Numerical Optimization, Ch. 3 (line search),
///            Ch. 10 (nonlinear least squares, Gauss-Newton).

#include "cartan/types.h"

#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/policy/limits_policy.h"
#include "cartan/serial/ik/policy/error_weight.h"
#include "cartan/serial/ik/concepts/solve_concept.h"
#include "cartan/serial/ik/solver/detail/analytical_gradient.h"
#include "cartan/serial/ik/detail/convergence.h"
#include "cartan/serial/ik/detail/position_bounds.h"
#include "cartan/serial/ik/detail/stall_detection.h"
#include "cartan/serial/ik/detail/setup_validation.h"
#include "cartan/serial/ik/detail/entry_convergence.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"

#include "cartan/lie/se3.h"
#include "cartan/serial/fk/jacobian.h"
#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"
#include "cartan/serial/fk/forward_kinematics.h"

#include <Eigen/Dense>

#include <cmath>
#include <tuple>
#include <vector>
#include <utility>
#include <concepts>
#include <optional>
#include <algorithm>

namespace cartan
{

/// Newton-Raphson IK solve policy with Gauss-Newton Hessian and Armijo line search.
template <chain Chain, typename LimitsPolicy = clamp_limits,
          typename ObjectivePolicy = ik_se3_objective<Chain>>
class newton_raphson
{
public:
    using chain_type = Chain;
    using scalar_type = typename Chain::scalar_type;
    static constexpr int joints = Chain::joints;
    using limits_type = LimitsPolicy;

    using position_type = typename joint_state<scalar_type, joints>::position_type;

    static_assert(std::is_floating_point_v<scalar_type>, "newton_raphson requires a floating-point Scalar type");

    struct options
    {
        scalar_type epsilon{scalar_type(1e-8)};
        scalar_type line_search_c{scalar_type(1e-4)};
        scalar_type line_search_shrink{scalar_type(0.5)};
        int max_line_search_steps{20};
        scalar_type stall_threshold{scalar_type(1e-10)};
        scalar_type divergence_factor{scalar_type(10)};
        int stall_window{10};
    };

    newton_raphson()
        : newton_raphson(options{})
    {
    }

    explicit newton_raphson(const options& opts)
        : m_q(detail::poison_joint_position<scalar_type, joints>())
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
        auto refused = cartan::detail::setup_refusal(chain, target, q0, criteria, {m_options.epsilon,
            m_options.line_search_c, m_options.line_search_shrink, m_options.stall_threshold, m_options.divergence_factor},
            weight);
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
        return {m_status, {units, m_error_norm}};
    }

    bool converged() const { return m_status == ik_status::converged; }
    const position_type& solution() const { return m_q; }
    scalar_type error_norm() const { return m_error_norm; }
    int iterations() const { return m_iterations; }
    void abort() { m_status = ik_status::aborted; }
    ik_status status() const { return m_status; }

private:
    se3<scalar_type> m_target{se3<scalar_type>::identity()};
    position_type m_q;
    position_type m_lower;
    position_type m_upper;
    cartan::detail::entry_check<Chain> m_entry;
    convergence_criteria<scalar_type> m_criteria{};
    error_weight<scalar_type> m_weight{};
    options m_options{};
    cartan::detail::error_ring<scalar_type> m_error_history;
    scalar_type m_initial_error{std::numeric_limits<scalar_type>::max()};
    scalar_type m_error_norm{std::numeric_limits<scalar_type>::max()};
    int m_iterations{};
    int m_setup_joints{-1};
    ik_status m_status{ik_status::not_initialized};

    void start_at(const Chain& chain, const position_type& q0)
    {
        m_iterations = 0;
        m_status = ik_status::running;
        m_error_history.clear();
        std::tie(m_lower, m_upper) = cartan::detail::position_bounds(chain);
        m_q = q0.cwiseMax(m_lower).cwiseMin(m_upper);
        m_entry.arm(q0, m_q);
        m_error_norm = ObjectivePolicy::evaluate(chain, m_target, m_q, m_weight).body_error.norm();
        m_initial_error = m_error_norm;
    }

    void iterate(const Chain& chain)
    {
        auto result = ObjectivePolicy::evaluate_with_gradient(chain, m_target, m_q, m_weight);
        const position_type& grad = result.gradient;
        auto halt = terminal_status(result.info.body_error);
        if (!halt && !line_search(chain, newton_direction(chain, grad, result.info.body_error), grad, result.info.objective))
        {
            halt = ik_status::stalled;
        }
        if (halt)
        {
            m_error_norm = result.info.body_error.norm();
            m_status = *halt;
            return;
        }
        m_status = cartan::detail::check_stall_divergence(m_error_history, m_error_norm, m_initial_error,
            m_options.stall_window, m_options.stall_threshold, m_options.divergence_factor);
        if (m_status == ik_status::running)
        {
            enforce_limits(chain);
        }
    }

    // The line search keeps the iterate inside the box, so only a policy that
    // moves it further leaves the residual measured there behind.
    void enforce_limits(const Chain& chain)
    {
        cartan::detail::enforce_limits<LimitsPolicy>(m_q, chain);
        if constexpr (!std::same_as<LimitsPolicy, no_limits> && !std::same_as<LimitsPolicy, clamp_limits>)
        {
            m_error_norm = cartan::detail::entry_error(chain, m_target, m_q).norm();
        }
    }

    // The stopping test uses the raw (unweighted) body error so every
    // solver agrees on what "converged" means; error_weight steers the
    // objective and step direction only, not the tolerance gate.
    std::optional<ik_status> terminal_status(const vector6<scalar_type>& body_error)
    {
        if (cartan::detail::is_converged_unweighted(body_error, m_criteria))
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

    position_type newton_direction(const Chain& chain, const position_type& grad, const vector6<scalar_type>& body_error) const
    {
        auto fk = forward_kinematics_unchecked(chain, m_q);
        auto J_b = body_jacobian_unchecked(chain, fk);
        auto J = cartan::detail::weighted_error_jacobian<scalar_type, joints>(J_b, body_error, m_weight);
        auto H = (J.transpose() * J).eval();
        H.diagonal().array() += m_options.epsilon;
        return -H.ldlt().solve(grad);
    }

    bool line_search(const Chain& chain, const position_type& dq, const position_type& grad, scalar_type f_current)
    {
        // Squaring a very large weight can overflow the step, and no fraction of that is worth trying.
        const int trials = dq.allFinite() ? m_options.max_line_search_steps : 0;
        scalar_type alpha = scalar_type(1);
        for (int ls = 0; ls < trials; ++ls)
        {
            position_type q_trial = (m_q + alpha * dq).cwiseMax(m_lower).cwiseMin(m_upper);
            auto trial = ObjectivePolicy::evaluate(chain, m_target, q_trial, m_weight);
            // Projected-arc Armijo condition (Bertsekas, SIAM J. Control Optim. 20(2), 1982;
            // Nocedal & Wright section 16.7): the projected displacement already carries the
            // step length, and a projected arc need not descend, so every trial can be rejected.
            scalar_type projected_decrease = grad.dot(q_trial - m_q);
            if (trial.objective <= f_current + m_options.line_search_c * projected_decrease)
            {
                m_q = q_trial;
                m_error_norm = trial.body_error.norm();
                return true;
            }
            alpha *= m_options.line_search_shrink;
        }
        return false;
    }
};

}

#endif
