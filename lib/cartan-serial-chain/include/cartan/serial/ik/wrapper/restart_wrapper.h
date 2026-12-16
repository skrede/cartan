#ifndef HPP_GUARD_CARTAN_SERIAL_IK_WRAPPER_RESTART_WRAPPER_H
#define HPP_GUARD_CARTAN_SERIAL_IK_WRAPPER_RESTART_WRAPPER_H

/// Restart wrapper solve policy that re-seeds from Halton sequences on
///        stall or diverge, with warm-start lambda preservation.
///
/// Wraps any inner policy satisfying solve_policy. When the inner policy
/// reports stalled, diverged, or iteration_limit, the wrapper generates a
/// new seed configuration from a Halton sequence and re-initializes the
/// inner policy. The best damping parameter (lambda) from near-miss
/// attempts is preserved across restarts for warm-starting.
///
/// Reference: Beeson & Ames, "TRAC-IK", 2015 (multi-start strategy).

#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/policy/error_weight.h"
#include "cartan/serial/ik/concepts/solve_concept.h"
#include "cartan/serial/ik/detail/restart_sequence.h"
#include "cartan/serial/ik/detail/setup_validation.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"
#include "cartan/serial/ik/solver/detail/halton_seed_generator.h"
#include "cartan/serial/ik/solver/projected_lm.h"

#include "cartan/lie/se3.h"
#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <limits>
#include <cstdint>
#include <concepts>
#include <optional>
#include <algorithm>
#include <functional>
#include <type_traits>

namespace cartan
{

namespace detail
{

/// Detect if a policy has a set_lambda(Scalar) method for warm-start support.
template <typename S>
concept has_set_lambda = requires(S& s, typename S::scalar_type l)
{
    { s.set_lambda(l) };
};

/// Detect if a policy has a lambda() const method for reading current damping.
template <typename S>
concept has_lambda = requires(const S& s)
{
    { s.lambda() } -> std::convertible_to<typename S::scalar_type>;
};

}

/// Restart wrapper solve policy with warm-start lambda preservation.
///
/// Satisfies solve_policy so it composes transparently with basic_ik_runner
/// and racing. When the inner policy reports a terminal non-converged
/// status (stalled, diverged, iteration_limit), the wrapper re-seeds from
/// Halton sequences. The best lambda from near-miss attempts is carried
/// forward to accelerate convergence on subsequent restarts.
template <chain Chain,
          typename InnerPolicy = projected_lm<Chain>,
          typename LimitsPolicy = typename InnerPolicy::limits_type>
class restart_wrapper
{
    using scalar_type_impl = typename Chain::scalar_type;
    static_assert(std::is_floating_point_v<scalar_type_impl>,
        "restart_wrapper requires a floating-point Scalar type");

public:
    using chain_type = Chain;
    using scalar_type = scalar_type_impl;
    static constexpr int joints = Chain::joints;
    using limits_type = LimitsPolicy;

    using position_type = typename joint_state<scalar_type, joints>::position_type;

    struct options
    {
        int max_restarts{20};
    };

    restart_wrapper()
        : m_best_q(detail::poison_joint_position<scalar_type, joints>())
        , m_seed_reference(detail::poison_joint_position<scalar_type, joints>())
        , m_best_status(ik_status::not_initialized)
    {
    }

    explicit restart_wrapper(InnerPolicy inner)
        : m_inner(std::move(inner))
        , m_best_q(detail::poison_joint_position<scalar_type, joints>())
        , m_seed_reference(detail::poison_joint_position<scalar_type, joints>())
        , m_best_status(ik_status::not_initialized)
    {
    }

    explicit restart_wrapper(const options& opts)
        : m_options(opts)
        , m_best_q(detail::poison_joint_position<scalar_type, joints>())
        , m_seed_reference(detail::poison_joint_position<scalar_type, joints>())
        , m_best_status(ik_status::not_initialized)
    {
    }

    restart_wrapper(const options& opts, InnerPolicy inner)
        : m_inner(std::move(inner))
        , m_options(opts)
        , m_best_q(detail::poison_joint_position<scalar_type, joints>())
        , m_seed_reference(detail::poison_joint_position<scalar_type, joints>())
        , m_best_status(ik_status::not_initialized)
    {
    }

    template <typename Derived>
    void setup(
        const Chain& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria)
    {
        if (begin_search(chain, target, q0, criteria, error_weight<scalar_type>{}))
        {
            m_inner.setup(chain, target, m_seed_reference, criteria);
        }
    }

    template <typename Derived>
    void setup(
        const Chain& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria,
        const error_weight<scalar_type>& weight)
        requires detail::weighted_setup_policy<InnerPolicy, Chain>
    {
        if (begin_search(chain, target, q0, criteria, weight))
        {
            m_inner.setup(chain, target, m_seed_reference, criteria, weight);
        }
    }

    /// Deleted rvalue overloads: the wrapper borrows the chain for its whole
    /// lifetime without owning it, so a temporary bound here would dangle the
    /// moment setup() returns. A plain `const Chain&` parameter would silently
    /// bind an rvalue, so the temporary is rejected at the call boundary
    /// instead -- effectively `setup(Chain&&) = delete` (borrowed-not-owned:
    /// the chain must outlive the wrapper).
    template <typename Derived>
    void setup(
        Chain&&,
        const se3<scalar_type>&,
        const Eigen::MatrixBase<Derived>&,
        const convergence_criteria<scalar_type>&) = delete;

    template <typename Derived>
    void setup(
        Chain&&,
        const se3<scalar_type>&,
        const Eigen::MatrixBase<Derived>&,
        const convergence_criteria<scalar_type>&,
        const error_weight<scalar_type>&)
        requires detail::weighted_setup_policy<InnerPolicy, Chain> = delete;

    step_result<scalar_type> step(const Chain& chain, int N)
    {
        // The restart path re-seeds from a generator built on the setup-time
        // chain and hands the result to the step-time one, so the two must be
        // the same chain before either is touched.
        m_precondition = cartan::detail::chain_bound_status(
            m_precondition, m_setup_joints, chain);

        // A wrapper-level rejection never reached the inner solver, so there is
        // nothing to step and nothing to restart from.
        if (cartan::detail::is_setup_failure(m_precondition))
        {
            return {m_precondition, {0, error_norm()}};
        }

        if (m_aborted)
        {
            return {ik_status::aborted, {0, m_inner.error_norm()}};
        }

        auto inner_result = m_inner.step(chain, N);
        m_total_iterations += inner_result.metrics.units_consumed;

        if (inner_result.status == ik_status::converged
            || inner_result.status == ik_status::running)
        {
            return inner_result;
        }

        // A bad argument is not a failed attempt: it is returned before the
        // best-candidate tracking so it neither counts against the restart
        // budget nor pollutes the best-so-far, and no fresh seed can repair it.
        if (cartan::detail::is_setup_failure(inner_result.status))
        {
            return inner_result;
        }

        // Inner terminal-but-not-converged: try a fresh Halton seed restart.
        // Restart events charge zero additional units beyond what the failing
        // inner attempt already billed.
        track_best_lambda(inner_result.status);

        if (m_restart_count >= m_options.max_restarts)
        {
            return {status(), {inner_result.metrics.units_consumed, error_norm()}};
        }

        reseed_inner(chain,
            halton_seed_generator<Chain>{m_chain->get(), m_seed_reference}(next_own_index()));
        apply_warm_start_lambda();

        ++m_restart_count;
        return {ik_status::running, {inner_result.metrics.units_consumed, m_inner.error_norm()}};
    }

    // All three read through the same gate: a refused setup ran no attempt, so
    // the inner solver still holds the previous solve's answer and reporting it
    // would present that solve as this one's. They are part of the solve_policy
    // concept, so a caller reading them instead of step()'s status must not see
    // a converged solve with an error norm of zero.
    bool converged() const
    {
        return !cartan::detail::is_setup_failure(m_precondition) && m_inner.converged();
    }

    // On a converged solve the live inner iterate is the answer; on a terminal
    // solve report the feasibility-first best-so-far captured across restarts
    // rather than the last (discarded) attempt. A refused setup ran no attempt,
    // so both report the poison: a zero configuration reads as the home pose and
    // the largest representable residual as a measured distance. The sentinel
    // the retention below minimizes against keeps that largest value, which is
    // what it is for -- it is never reported.
    position_type solution() const
    {
        if (cartan::detail::is_setup_failure(m_precondition))
        {
            return m_best_q;
        }
        if (m_inner.converged() || !m_best_valid)
        {
            return m_inner.solution();
        }
        return m_best_q;
    }

    scalar_type error_norm() const
    {
        if (cartan::detail::is_setup_failure(m_precondition))
        {
            return std::numeric_limits<scalar_type>::quiet_NaN();
        }
        if (m_inner.converged() || !m_best_valid)
        {
            return m_inner.error_norm();
        }
        return m_best_q_error;
    }

    // Once the search ends this is the status of the attempt solution() and
    // error_norm() describe, which need not be the last one run.
    ik_status status() const
    {
        if (cartan::detail::is_setup_failure(m_precondition))
        {
            return m_precondition;
        }
        if (m_aborted)
        {
            return ik_status::aborted;
        }
        const ik_status inner = m_inner.status();
        const bool live = inner == ik_status::running
            || inner == ik_status::converged
            || cartan::detail::is_setup_failure(inner);
        return live || !m_best_valid ? inner : m_best_status;
    }

    int iterations() const { return m_total_iterations; }
    int restarts() const { return m_restart_count; }
    std::uint32_t next_restart_index() const { return detail::next_restart_index(m_inner, std::max(m_inner_index, next_own_index())); }

    void set_restart_offset(std::uint32_t offset)
    {
        m_restart_offset = offset;
        detail::set_restart_offset(m_inner, offset);
    }

    void abort()
    {
        m_aborted = true;
        m_inner.abort();
    }

private:
    // Assigned on both outcomes, not only on failure: a wrapper is reusable,
    // and a latch written only when a check fails would report the stale
    // rejection for every later solve. The criteria and the weight are checked
    // here rather than left to the inner policy, which may not check them.
    template <typename Derived>
    bool begin_search(
        const Chain& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria,
        const error_weight<scalar_type>& weight)
    {
        m_chain = std::cref(chain);
        m_target = target;
        m_criteria = criteria;
        m_weight = weight;
        reset_search(chain.num_joints());
        auto refused = cartan::detail::setup_refusal(chain, target, q0, criteria, {}, weight);
        m_precondition = refused.value_or(ik_status::running);
        if (refused)
        {
            return false;
        }
        m_seed_reference = q0;
        return true;
    }

    void reset_search(int joint_count)
    {
        m_restart_count = 0;
        m_inner_index = 0;
        m_total_iterations = 0;
        m_best_lambda = scalar_type(0);
        m_best_error = std::numeric_limits<scalar_type>::max();
        m_best_q_error = std::numeric_limits<scalar_type>::max();
        m_best_feasible = false;
        m_best_valid = false;
        m_best_status = ik_status::not_initialized;
        m_aborted = false;
        m_best_q = detail::poison_joint_position<scalar_type, joints>(joint_count);
        m_setup_joints = joint_count;
    }

    std::uint32_t next_own_index() const { return m_restart_offset + static_cast<std::uint32_t>(m_restart_count); }

    void track_best_lambda(ik_status attempt_status)
    {
        scalar_type current_error = m_inner.error_norm();
        if (current_error < m_best_error)
        {
            m_best_error = current_error;
            if constexpr (detail::has_lambda<InnerPolicy>)
            {
                m_best_lambda = m_inner.lambda();
            }
        }
        update_best_q(current_error, attempt_status);
    }

    // Feasibility-first best-so-far retention, independent of the warm-start
    // lambda bookkeeping above: a feasible attempt always beats an infeasible
    // one, and among equally-feasible attempts the lower pose error wins.
    void update_best_q(scalar_type current_error, ik_status attempt_status)
    {
        // Rank the pose-equivalence class: canonicalize a COPY of the inner
        // solution into limits and retain the in-limits representative. The inner
        // iterate is not mutated (this wrapper only reads its solution), and the
        // pose is invariant under the wrap so current_error is unchanged. When no
        // chain is bound the class cannot be evaluated, so the raw solution is
        // retained as before.
        position_type q_canon = m_inner.solution();
        bool feasible = m_chain.has_value()
            && cartan::detail::feasible_after_canonicalization(
                q_canon, m_chain->get(),
                cartan::detail::default_feasibility_tol<scalar_type>());
        bool better = !m_best_valid
            || (feasible && !m_best_feasible)
            || (feasible == m_best_feasible && current_error < m_best_q_error);
        if (better)
        {
            m_best_q = q_canon;
            m_best_q_error = current_error;
            m_best_feasible = feasible;
            m_best_status = attempt_status;
            m_best_valid = true;
        }
    }

    void reseed_inner(const Chain& chain, const position_type& q0)
    {
        m_inner_index = detail::next_restart_index(m_inner, m_inner_index);
        if constexpr (detail::weighted_setup_policy<InnerPolicy, Chain>)
        {
            m_inner.setup(chain, m_target, q0, m_criteria, m_weight);
        }
        else
        {
            m_inner.setup(chain, m_target, q0, m_criteria);
        }
    }

    void apply_warm_start_lambda()
    {
        if constexpr (detail::has_set_lambda<InnerPolicy>)
        {
            if (m_best_lambda > scalar_type(0))
            {
                m_inner.set_lambda(m_best_lambda);
            }
        }
    }

    InnerPolicy m_inner{};
    options m_options{};
    std::optional<std::reference_wrapper<const Chain>> m_chain{};
    se3<scalar_type> m_target{se3<scalar_type>::identity()};
    convergence_criteria<scalar_type> m_criteria{};
    error_weight<scalar_type> m_weight{};
    ik_status m_precondition{ik_status::not_initialized};
    int m_restart_count{};
    int m_setup_joints{-1};
    int m_total_iterations{};
    std::uint32_t m_inner_index{};
    std::uint32_t m_restart_offset{};
    scalar_type m_best_lambda{};
    scalar_type m_best_error{std::numeric_limits<scalar_type>::max()};
    position_type m_best_q;
    position_type m_seed_reference;
    ik_status m_best_status;
    scalar_type m_best_q_error{std::numeric_limits<scalar_type>::max()};
    bool m_best_feasible{false};
    bool m_best_valid{false};
    bool m_aborted{false};
};

// Deduction guide: deduce everything from inner policy
template <typename InnerPolicy>
restart_wrapper(InnerPolicy) -> restart_wrapper<
    typename InnerPolicy::chain_type,
    InnerPolicy,
    typename InnerPolicy::limits_type>;

// Deduction guide: deduce from options + inner policy
template <typename InnerPolicy>
restart_wrapper(typename restart_wrapper<
    typename InnerPolicy::chain_type,
    InnerPolicy,
    typename InnerPolicy::limits_type>::options,
    InnerPolicy) -> restart_wrapper<
    typename InnerPolicy::chain_type,
    InnerPolicy,
    typename InnerPolicy::limits_type>;

}

#endif
