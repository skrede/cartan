#ifndef HPP_GUARD_CARTAN_SERIAL_IK_BASIC_IK_RUNNER_H
#define HPP_GUARD_CARTAN_SERIAL_IK_BASIC_IK_RUNNER_H

/// Variadic policy-based IK solver with cooperative interleaved racing.
///
/// Reference: Lynch & Park, Modern Robotics, Sec. 6.2, pp. 224-230.

#include "cartan/serial/ik/ik_result.h"
#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/detail/convergence.h"
#include "cartan/serial/ik/policy/error_weight.h"
#include "cartan/serial/ik/concepts/solve_concept.h"
#include "cartan/serial/ik/detail/attempt_outcome.h"
#include "cartan/serial/ik/detail/restart_sequence.h"
#include "cartan/serial/ik/detail/setup_validation.h"
#include "cartan/serial/ik/detail/selection_metrics.h"
#include "cartan/serial/ik/detail/candidate_selection.h"
#include "cartan/serial/ik/solver/detail/halton_seed_generator.h"

#include "cartan/lie/se3.h"
#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <array>
#include <cmath>
#include <tuple>
#include <limits>
#include <cstdint>
#include <optional>
#include "cartan/expected.h"
#include <concepts>
#include <algorithm>
#include <functional>
#include <type_traits>

namespace cartan
{

/// Check that all policies in a variadic pack agree on chain_type, scalar_type, and joints.
template <typename First, typename... Rest>
consteval bool all_policies_agree()
{
    if constexpr (sizeof...(Rest) == 0)
        return true;
    else
        return ((std::same_as<typename First::scalar_type, typename Rest::scalar_type>
                 && std::same_as<typename First::chain_type, typename Rest::chain_type>
                 && First::joints == Rest::joints) && ...);
}

/// Variadic policy-based IK solver with cooperative interleaved racing.
///
/// With a single policy, the policy's first terminal status is the answer under
/// `speed`; under any other objective the runner starts the policy again until
/// the budget is spent and returns the best candidate. With two or more policies,
/// each step() ticks every policy that has not ended, and the objective selects
/// among the candidates.
///
/// Thread safety: Different solver instances may safely operate concurrently
/// on the same const chain. A single solver instance must not be
/// used from multiple threads without synchronization.
template <typename... Policies>
    requires (sizeof...(Policies) >= 1) && (solve_policy<Policies> && ...)
class basic_ik_runner
{
    using first_policy = std::tuple_element_t<0, std::tuple<Policies...>>;

    static_assert(std::is_floating_point_v<typename first_policy::scalar_type>,
        "basic_ik_runner requires a floating-point Scalar type");
    static_assert(all_policies_agree<Policies...>(),
        "All policies must agree on chain_type, scalar_type, and joints");

public:
    using chain_type = typename first_policy::chain_type;
    using scalar_type = typename first_policy::scalar_type;
    static constexpr int joints = first_policy::joints;

    using position_type = typename joint_state<scalar_type, joints>::position_type;

    basic_ik_runner()
        : m_best_q(detail::poison_joint_position<scalar_type, joints>())
        , m_reference_q(detail::poison_joint_position<scalar_type, joints>())
    {
    }

    explicit basic_ik_runner(Policies... policies)
        : m_policies(std::move(policies)...)
        , m_best_q(detail::poison_joint_position<scalar_type, joints>())
        , m_reference_q(detail::poison_joint_position<scalar_type, joints>())
    {
    }

    template <typename Derived>
    void setup(
        const chain_type& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria,
        const solver_options<scalar_type>& options = {})
    {
        begin(chain, target, q0, criteria, options, {});
    }

    template <typename Derived>
    void setup(
        const chain_type& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria,
        const solver_options<scalar_type>& options,
        const error_weight<scalar_type>& weight)
        requires (cartan::detail::weighted_setup_policy<Policies, chain_type> && ...)
    {
        begin(chain, target, q0, criteria, options, weight);
    }

    /// Deleted rvalue overloads: the runner borrows the chain without owning it,
    /// so binding a temporary here would leave a dangling reference the moment
    /// setup() returns. Rejecting the temporary at the call boundary is the
    /// only safe guard -- a `const chain_type&` parameter alone would silently
    /// bind (and then dangle) an rvalue.
    template <typename Derived>
    void setup(
        chain_type&&,
        const se3<scalar_type>&,
        const Eigen::MatrixBase<Derived>&,
        const convergence_criteria<scalar_type>&,
        const solver_options<scalar_type>& = {}) = delete;

    template <typename Derived>
    void setup(
        chain_type&&,
        const se3<scalar_type>&,
        const Eigen::MatrixBase<Derived>&,
        const convergence_criteria<scalar_type>&,
        const solver_options<scalar_type>&,
        const error_weight<scalar_type>&)
        requires (cartan::detail::weighted_setup_policy<Policies, chain_type> && ...) = delete;

    /// Precondition: setup() must be called before step(). Invoked beforehand,
    /// step() has no chain to drive and returns ik_status::not_initialized --
    /// the same answer status() and solve() give -- rather than dereferencing
    /// an empty borrow.
    ik_status step()
    {
        return charge_and_step(1).status;
    }

    ik_status step_n(int n)
    {
        for (int i = 0; i < n; ++i)
        {
            if (charge_and_step(1).status != ik_status::running)
            {
                break;
            }
        }
        return m_status;
    }

    cartan::expected<ik_result<scalar_type, joints>, ik_error<scalar_type, joints>> solve()
    {
        if (!m_chain)
        {
            return cartan::unexpected(
                ik_error<scalar_type, joints>{.reason = ik_failure::not_initialized});
        }

        while (charge_and_step(m_criteria.max_total_work_units).status == ik_status::running)
        {
        }

        return build_result();
    }

    bool converged() const { return m_status == ik_status::converged; }

    /// A runner whose setup was refused, or never called, has no policy behind
    /// it that measured anything; a policy's own accumulator reads zero there,
    /// which is the value a converged solve reports.
    scalar_type error_norm() const
    {
        if (cartan::detail::is_setup_failure(m_status))
        {
            return std::numeric_limits<scalar_type>::quiet_NaN();
        }
        if (!m_selection.empty())
        {
            return m_selection.best().error_norm;
        }
        if (m_status != ik_status::running)
        {
            return m_best_failure->error_norm;
        }
        return lowest_error_norm(std::index_sequence_for<Policies...>{});
    }

    int iterations() const { return m_total_iterations; }
    const position_type& current_q() const { return m_best_q; }
    ik_status status() const { return m_status; }

    /// A policy that a race stopped early still reads running.
    std::array<ik_status, sizeof...(Policies)> policy_statuses() const
    {
        std::array<ik_status, sizeof...(Policies)> statuses;
        statuses.fill(m_status);
        if (m_policies_configured)
        {
            std::apply([&](const Policies&... policies) { statuses = {policies.status()...}; }, m_policies);
        }
        return statuses;
    }

    /// Abort interrupts a solve that is running and nothing else. There is no
    /// terminal state a caller can abort out of: latching over one would replace
    /// a converged result, or the reason a search actually gave up, with a claim
    /// that the caller stopped it. A refused setup is the same case -- the
    /// arguments are still the ones setup() rejected, so clearing the latch
    /// would let the next solve() run against a policy that was never
    /// configured. Call setup() again to start over.
    void abort()
    {
        if (m_status != ik_status::running)
        {
            return;
        }
        // An aborted policy need not keep its iterate, so the outcome is settled first.
        settle();
        abort_all(std::index_sequence_for<Policies...>{});
        m_status = ik_status::aborted;
    }

private:
    template <typename Derived>
    void begin(const chain_type& chain, const se3<scalar_type>& target, const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria, const solver_options<scalar_type>& options,
        const error_weight<scalar_type>& weight)
    {
        m_chain = std::cref(chain);
        m_target = target;
        m_criteria = criteria;
        m_weight = weight;
        m_objective = options.objective;
        m_length = options.characteristic_length;
        // Leaves later starts 2^30 indices before the generator's sequence repeats.
        m_restart_index = options.halton_seed % (std::uint32_t{1} << 30);

        if (const auto refused = refuse_setup(chain, target, q0, criteria); refused)
        {
            reset_state(chain);
            latch_refusal(*refused);
            return;
        }
        // q0 may refer to m_best_q through current_q(), so it is read before the reset.
        m_reference_q = q0;
        reset_state(chain);
        m_best_q = m_reference_q;
        setup_policies(m_restart_index);
        latch_policy_refusal();
    }

    /// Everything setup() establishes before a policy is touched, so a rejected
    /// call leaves neither a half-configured policy nor the previous solve's
    /// convergence flag, iterate and counters readable.
    template <typename Derived>
    std::optional<ik_status> refuse_setup(
        const chain_type& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& q0,
        const convergence_criteria<scalar_type>& criteria) const
    {
        if (auto refused = cartan::detail::setup_refusal(chain, target, q0, criteria, {}, m_weight); refused)
        {
            return refused;
        }
        return cartan::detail::characteristic_length_refusal(m_length);
    }

    /// A refused solve measured nothing. The poison carries the chain's joint
    /// count, so its size stays readable on a dynamic chain.
    void latch_refusal(ik_status status)
    {
        m_status = status;
        m_best_q = detail::poison_joint_position<scalar_type, joints>(m_chain->get().num_joints());
    }

    /// Read before the first step: under `speed` another policy may converge
    /// before the refused one is ever stepped, and would hide the caller's error.
    void latch_policy_refusal()
    {
        const auto statuses = policy_statuses();
        const auto refused = std::ranges::find_if(statuses, cartan::detail::is_setup_failure);
        if (refused != statuses.end())
        {
            latch_refusal(*refused);
        }
    }

    /// The single owner of the work-unit accumulator and of the total-budget
    /// comparison. step(), step_n() and solve() reach the policies only through
    /// here, so the three agree on the budget, on the terminal status they
    /// latch and on the metrics they report by construction rather than by
    /// three implementations happening to coincide.
    ///
    /// min_units_per_step contract: a step that returns ik_status::running must
    /// bill at least one work unit. A `{running, units=0}` return signals a
    /// solver that cannot make forward progress, and is terminated on the same
    /// rule as an exhausted budget.
    step_result<scalar_type> charge_and_step(int requested)
    {
        if (m_status != ik_status::running)
        {
            return {m_status, {0, error_norm()}};
        }

        const int remaining = m_criteria.max_total_work_units - m_total_iterations;
        auto stepped = dispatch_step(std::min(requested, remaining));
        m_total_iterations += stepped.metrics.units_consumed;

        const bool spent = stepped.metrics.units_consumed == 0
            || m_total_iterations >= m_criteria.max_total_work_units;

        if (spent && m_status == ik_status::running)
        {
            settle();
        }

        return {m_status, stepped.metrics};
    }

    step_result<scalar_type> dispatch_step(int units)
    {
        if constexpr (sizeof...(Policies) == 1)
        {
            return step_single(units);
        }
        else
        {
            return step_multi();
        }
    }

    /// Ends a solve whose attempts may still be running. Each of those competes
    /// with the finished ones as an attempt the budget cut short.
    void settle()
    {
        if (m_selection.empty())
        {
            record_running_attempts(std::index_sequence_for<Policies...>{});
        }
        latch_outcome();
    }

    template <std::size_t... Is>
    void record_running_attempts(std::index_sequence<Is...>)
    {
        ((m_parked[Is] ? void() : record_failure(std::get<Is>(m_policies), ik_status::iteration_limit)), ...);
    }

    template <typename Policy>
    void record_failure(const Policy& policy, ik_status status)
    {
        const scalar_type error_norm = policy.error_norm();
        cartan::detail::keep_lowest_residual(
            m_best_failure,
            cartan::detail::attempt_outcome<scalar_type, joints>{status, policy.solution(), error_norm});
    }

    /// Every solve that ran ends here, so the accessors, the result and the error
    /// all report the reason, configuration and residual of one attempt.
    void latch_outcome()
    {
        if (!m_selection.empty())
        {
            m_status = ik_status::converged;
            m_best_q = m_selection.best().q;
            return;
        }
        m_status = m_best_failure->status;
        m_best_q = m_best_failure->q;
    }

    void reset_state(const chain_type& chain)
    {
        m_status = ik_status::running;
        m_selection = {};
        m_best_failure = std::nullopt;
        m_policies_configured = false;
        m_total_iterations = 0;
        m_best_q = detail::poison_joint_position<scalar_type, joints>(chain.num_joints());
        m_parked = {};
    }

    /// A finished start is replaced when the next step needs one and not before, so
    /// a start the budget never reached cannot stand in for one that ran.
    step_result<scalar_type> step_single(int units)
        requires (sizeof...(Policies) == 1)
    {
        if (m_parked[0])
        {
            start_again();
        }
        const auto stepped = std::get<0>(m_policies).step(m_chain->get(), units);
        close_attempt<0>(stepped.status);

        const bool searches_on = m_objective != ik_objective::speed
            && (stepped.status == ik_status::converged || depends_on_seed(stepped.status));
        if (m_parked[0] && !searches_on)
        {
            end_search();
        }
        return {m_status, stepped.metrics};
    }

    /// One round-robin across the active policies. A tick is atomic, so it bills
    /// the sum of the units its policies consumed and the caller's budget is
    /// honored at tick granularity: the last tick can carry the accumulator
    /// past the budget by at most one unit per still-active policy.
    step_result<scalar_type> step_multi()
        requires (sizeof...(Policies) > 1)
    {
        int units = 0;
        [&]<std::size_t... Is>(std::index_sequence<Is...>)
        {
            (tick_policy<Is>(units), ...);
        }(std::index_sequence_for<Policies...>{});

        if (std::ranges::find(m_parked, false) == m_parked.end())
        {
            end_search();
        }
        return {m_status, {units, error_norm()}};
    }

    template <std::size_t I>
    void tick_policy(int& units)
        requires (sizeof...(Policies) > 1)
    {
        if (m_parked[I])
        {
            return;
        }
        const auto ticked = std::get<I>(m_policies).step(m_chain->get(), 1);
        units += ticked.metrics.units_consumed;
        close_attempt<I>(ticked.status);
    }

    /// A policy that refused its own setup is a caller error no other policy's
    /// result can stand in for, so a race ends on it. A single policy that is
    /// refused after it has converged was accepted before, so its candidate stands.
    template <std::size_t I>
    void close_attempt(ik_status status)
    {
        if (cartan::detail::is_setup_failure(status))
        {
            bool accepted_before = false;
            if constexpr (sizeof...(Policies) == 1)
            {
                accepted_before = !m_selection.empty();
            }
            if (!accepted_before)
            {
                latch_refusal(status);
            }
            m_parked.fill(true);
        }
        else if (status == ik_status::converged)
        {
            offer_converged<I>();
        }
        else if (is_terminal(status))
        {
            m_parked[I] = true;
            record_failure(std::get<I>(m_policies), status);
        }
    }

    void end_search()
    {
        if (m_status == ik_status::running)
        {
            latch_outcome();
        }
    }

    template <std::size_t I>
    void offer_converged()
    {
        const auto& policy = std::get<I>(m_policies);
        const position_type q = returned_turn(policy.solution());
        const scalar_type error_norm = policy.error_norm();
        m_selection.offer(m_objective, {q, error_norm, candidate_metric(q, error_norm), static_cast<int>(I)});
        m_parked[I] = true;
        if (m_objective == ik_objective::speed)
        {
            m_parked.fill(true);
        }
        if constexpr (sizeof...(Policies) == 1)
        {
            m_best_q = m_selection.best().q;
        }
    }

    /// The failures another seed may avoid. An abort is the caller's decision, and
    /// a refused setup is refused again whatever the seed.
    static bool depends_on_seed(ik_status s)
    {
        return s == ik_status::stalled || s == ik_status::diverged
            || s == ik_status::iteration_limit || s == ik_status::joint_limit_hit;
    }

    /// Total by construction: an enumeration of the terminal statuses would read
    /// a status added later as still running, and the policy holding it would
    /// never be parked.
    static bool is_terminal(ik_status s)
    {
        return s != ik_status::running && s != ik_status::converged;
    }

    void setup_policies(std::uint32_t halton_seed_offset)
    {
        m_policies_configured = true;
        std::apply([](Policies&... policies) { (cartan::detail::set_restart_offset(policies, 0), ...); }, m_policies);
        setup_policy<0>(m_reference_q);
        if constexpr (sizeof...(Policies) > 1)
        {
            setup_remaining_policies(halton_seed_offset, std::make_index_sequence<sizeof...(Policies) - 1>{});
        }
    }

    template <std::size_t... Is>
    void setup_remaining_policies(std::uint32_t halton_seed_offset, std::index_sequence<Is...>)
    {
        (setup_policy<Is + 1>(halton_seed_at(static_cast<std::uint32_t>(Is) + halton_seed_offset)), ...);
    }

    /// Every start goes through here. The plain branch can only drop the unit
    /// weight, because the weighted setup() is constrained on every policy.
    template <std::size_t I>
    void setup_policy(const position_type& seed)
    {
        auto& policy = std::get<I>(m_policies);
        if constexpr (cartan::detail::weighted_setup_policy<std::tuple_element_t<I, std::tuple<Policies...>>, chain_type>)
        {
            policy.setup(m_chain->get(), m_target, seed, m_criteria, m_weight);
        }
        else
        {
            policy.setup(m_chain->get(), m_target, seed, m_criteria);
        }
    }

    position_type halton_seed_at(std::uint32_t index) const
    {
        return halton_seed_generator<chain_type>{m_chain->get(), m_reference_q}(index);
    }

    /// `min_joint_distance` measures to the turn nearest the seed, so that is the
    /// turn it returns.
    position_type returned_turn(const position_type& q) const
    {
        return m_objective == ik_objective::min_joint_distance ? detail::nearest_turn(m_chain->get(), q, m_reference_q) : q;
    }

    std::optional<scalar_type> candidate_metric(const position_type& q, scalar_type error_norm) const
    {
        return cartan::detail::selection_metric(
            m_objective, m_chain->get(), q, m_reference_q, error_norm, m_length);
    }

    /// The seed is fresh because a policy set up again at the configuration it
    /// returned converges there at once, and would spend the rest of the budget
    /// one unit at a time on the same candidate. The policy's own restarts draw from
    /// the same sequence, so a start begins past what they used and they continue after it.
    void start_again()
        requires (sizeof...(Policies) == 1)
    {
        auto& policy = std::get<0>(m_policies);
        const auto index = cartan::detail::next_restart_index(policy, m_restart_index);
        m_restart_index = index + 1;
        cartan::detail::set_restart_offset(policy, m_restart_index);
        setup_policy<0>(halton_seed_at(index));
        m_parked[0] = false;
    }

    cartan::expected<ik_result<scalar_type, joints>, ik_error<scalar_type, joints>> build_result() const
    {
        if (m_selection.empty() || m_status != ik_status::converged)
        {
            return build_error();
        }

        const auto& best = m_selection.best();
        ik_result<scalar_type, joints> result;
        result.solution = joint_state<scalar_type, joints>::from_position(best.q);
        result.iterations = m_total_iterations;
        result.final_error_norm = best.error_norm;
        result.solver_index = best.solver_index;
        result.selection_metric = best.metric;
        result.selection_objective = m_objective;
        result.candidates_ranked = m_selection.ranked();
        return result;
    }

    cartan::expected<ik_result<scalar_type, joints>, ik_error<scalar_type, joints>> build_error() const
    {
        return cartan::unexpected(ik_error<scalar_type, joints>{
            .reason = cartan::detail::failure_reason_for(m_status),
            .last_q = m_best_q,
            .last_error_norm = error_norm()});
    }

    template <std::size_t... Is>
    scalar_type lowest_error_norm(std::index_sequence<Is...>) const
    {
        scalar_type lowest = std::numeric_limits<scalar_type>::quiet_NaN();
        ((lowest = std::fmin(lowest, std::get<Is>(m_policies).error_norm())), ...);
        return lowest;
    }

    template <std::size_t... Is>
    void abort_all(std::index_sequence<Is...>)
    {
        (std::get<Is>(m_policies).abort(), ...);
    }

    std::tuple<Policies...> m_policies{};
    std::optional<std::reference_wrapper<const chain_type>> m_chain{};
    se3<scalar_type> m_target{se3<scalar_type>::identity()};
    convergence_criteria<scalar_type> m_criteria{};
    error_weight<scalar_type> m_weight{};
    position_type m_best_q;
    position_type m_reference_q;
    cartan::detail::candidate_selection<scalar_type, joints> m_selection{};
    std::optional<cartan::detail::attempt_outcome<scalar_type, joints>> m_best_failure{};
    ik_objective m_objective{ik_objective::speed};
    ik_status m_status{ik_status::not_initialized};
    scalar_type m_length{1};
    int m_total_iterations{};
    std::uint32_t m_restart_index{};
    bool m_policies_configured{false};

    std::array<bool, sizeof...(Policies)> m_parked{};
};

// CTAD deduction guide: deduce Policies... from constructor arguments
template <typename... Policies>
basic_ik_runner(Policies...) -> basic_ik_runner<Policies...>;

}

#endif
