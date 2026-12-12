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
#include "cartan/serial/ik/detail/stall_detection.h"
#include "cartan/serial/ik/detail/setup_validation.h"
#include "cartan/serial/ik/detail/entry_convergence.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"
#include "cartan/serial/ik/detail/criteria_validation.h"

#include "cartan/lie/se3.h"
#include "cartan/serial/fk/jacobian.h"
#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"
#include "cartan/serial/fk/forward_kinematics.h"

#include <Eigen/Dense>

#include <cmath>
#include <vector>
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
        // Half of what the iteration loop below is entitled to assume; the
        // joint count recorded here is the other half, re-checked against the
        // chain step() is handed. Latching a failure into the status member is
        // how a void setup() reports: the loop's running guard refuses to run.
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

        m_target = target;
        m_q = q0;
        m_criteria = criteria;
        m_weight = weight;
        m_iterations = 0;
        m_status = ik_status::running;
        m_error_history.clear();

        int n = chain.num_joints();
        if constexpr (joints == dynamic)
        {
            m_lower.resize(n);
            m_upper.resize(n);
        }
        for (int i = 0; i < n; ++i)
        {
            m_lower(i) = chain.limits()[static_cast<std::size_t>(i)].position_min();
            m_upper(i) = chain.limits()[static_cast<std::size_t>(i)].position_max();
        }

        m_q = m_q.cwiseMax(m_lower).cwiseMin(m_upper);
        m_entry_seed = m_q != q0 ? std::optional<position_type>(q0) : std::nullopt;

        auto result = ObjectivePolicy::evaluate(chain, m_target, m_q, m_weight);
        m_error_norm = result.body_error.norm();
        m_initial_error = m_error_norm;
    }

    step_result<scalar_type> step(const Chain& chain, int N)
    {
        m_status = cartan::detail::chain_bound_status(m_status, m_setup_joints, chain);
        if (auto entry = entry_status(chain, N); entry)
        {
            return {*entry, {1, m_error_norm}};
        }

        int units = 0;
        while (units < N && m_status == ik_status::running)
        {
            auto result = ObjectivePolicy::evaluate_with_gradient(
                chain, m_target, m_q, m_weight);
            scalar_type f_current = result.info.objective;
            auto& grad = result.gradient;
            auto& body_error = result.info.body_error;

            // The stopping test uses the raw (unweighted) body error so every
            // solver agrees on what "converged" means; error_weight steers the
            // objective and step direction only, not the tolerance gate.
            if (cartan::detail::is_converged_unweighted(body_error, m_criteria))
            {
                m_error_norm = body_error.norm();
                m_status = ik_status::converged;
                ++units;
                break;
            }

            ++m_iterations;
            ++units;
            if (m_iterations >= m_criteria.max_iterations_per_attempt)
            {
                m_error_norm = body_error.norm();
                m_status = ik_status::iteration_limit;
                break;
            }

            auto fk = forward_kinematics_unchecked(chain, m_q);
            auto J_b = body_jacobian_unchecked(chain, fk);
            int n = static_cast<int>(J_b.cols());

            auto H = (J_b.transpose() * J_b).eval();
            for (int i = 0; i < n; ++i)
            {
                H(i, i) += m_options.epsilon;
            }

            position_type dq = -H.ldlt().solve(grad);

            scalar_type alpha = scalar_type(1);
            bool step_accepted = false;

            for (int ls = 0; ls < m_options.max_line_search_steps; ++ls)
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
                    step_accepted = true;
                    break;
                }

                alpha *= m_options.line_search_shrink;
            }

            if (!step_accepted)
            {
                m_error_norm = body_error.norm();
                m_status = ik_status::stalled;
                break;
            }

            auto stall_result = cartan::detail::check_stall_divergence(
                m_error_history, m_error_norm, m_initial_error,
                m_options.stall_window, m_options.stall_threshold,
                m_options.divergence_factor);
            if (stall_result != ik_status::running)
            {
                m_status = stall_result;
                break;
            }

            cartan::detail::enforce_limits<LimitsPolicy>(m_q, chain);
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
    std::optional<position_type> m_entry_seed;
    convergence_criteria<scalar_type> m_criteria{};
    error_weight<scalar_type> m_weight{};
    options m_options{};
    cartan::detail::error_ring<scalar_type> m_error_history;
    scalar_type m_initial_error{std::numeric_limits<scalar_type>::max()};
    scalar_type m_error_norm{std::numeric_limits<scalar_type>::max()};
    int m_iterations{};
    int m_setup_joints{-1};
    ik_status m_status{ik_status::not_initialized};

    std::optional<ik_status> tolerance_refusal(const convergence_criteria<scalar_type>& criteria) const
    {
        if (auto refused = cartan::detail::criteria_status(criteria); refused)
        {
            return refused;
        }
        return cartan::detail::tolerance_status<scalar_type>({m_options.epsilon, m_options.line_search_c, m_options.line_search_shrink,
            m_options.stall_threshold, m_options.divergence_factor});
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
};

}

#endif
