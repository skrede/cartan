#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_EXHAUSTIVE_IK_RUNNER_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_EXHAUSTIVE_IK_RUNNER_H

/// Exhaustive IK solver that collects all valid solutions via multi-start.

#include "cartan/serial/ik/solver/exhaustive_types.h"

#include "cartan/serial/ik/ik_result.h"
#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/ik_validation.h"

#include "cartan/serial/ik/policy/error_weight.h"

#include "cartan/serial/ik/concepts/solve_concept.h"
#include "cartan/serial/ik/detail/joint_distance.h"
#include "cartan/serial/ik/detail/setup_validation.h"
#include "cartan/serial/ik/detail/selection_metrics.h"
#include "cartan/serial/ik/detail/criteria_validation.h"

#include "cartan/serial/ik/solver/detail/solution_ranking.h"
#include "cartan/serial/ik/solver/detail/halton_seed_generator.h"

#include "cartan/lie/se3.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <vector>
#include <optional>
#include <algorithm>

namespace cartan
{

template <chain Chain, typename Policy>
    requires solve_policy<Policy>
class exhaustive_ik_runner
{
public:
    using chain_type = Chain;
    using scalar_type = typename Chain::scalar_type;
    static constexpr int joints = Chain::joints;
    using position_type = typename joint_state<scalar_type, joints>::position_type;

    static_assert(std::is_floating_point_v<scalar_type>,
        "exhaustive_ik_runner requires a floating-point Scalar type");

    template <typename Derived>
    exhaustive_result<scalar_type, joints> solve(
        const Chain& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& seed,
        const convergence_criteria<scalar_type>& criteria,
        const exhaustive_options<scalar_type>& options = {})
    {
        return run(chain, target, seed, criteria, options, {});
    }

    template <typename Derived>
    exhaustive_result<scalar_type, joints> solve(
        const Chain& chain,
        const se3<scalar_type>& target,
        const Eigen::MatrixBase<Derived>& seed,
        const convergence_criteria<scalar_type>& criteria,
        const exhaustive_options<scalar_type>& options,
        const error_weight<scalar_type>& weight)
        requires detail::weighted_setup_policy<Policy, Chain>
    {
        return run(chain, target, seed, criteria, options, weight);
    }

private:
    using solution_list = std::vector<ik_result<scalar_type, joints>>;

    template <typename Derived>
    static exhaustive_result<scalar_type, joints> run(const Chain& chain, const se3<scalar_type>& target, const Eigen::MatrixBase<Derived>& seed,
        const convergence_criteria<scalar_type>& criteria, const exhaustive_options<scalar_type>& options, const error_weight<scalar_type>& weight)
    {
        exhaustive_result<scalar_type, joints> result{};
        auto refused = detail::weight_refusal(weight);
        if (!refused)
            refused = detail::tolerance_refusal<scalar_type>(criteria, {options.dedup_tolerance});
        if (!refused)
            refused = detail::characteristic_length_refusal(options.characteristic_length);
        if (refused)
        {
            result.failure = detail::failure_reason_for(*refused);
            return result;
        }
        // The caller's seed is the first restart's, refused before it is
        // converted to the chain's position type rather than after.
        if (auto held = detail::validate_solve_inputs(chain, target, seed); !held)
        {
            result.restarts_attempted = 1;
            result.failure = detail::failure_reason_for(held.error());
            return result;
        }
        enumerate(chain, target, seed.derived(), criteria, options, weight, result);
        return result;
    }

    static void enumerate(const Chain& chain, const se3<scalar_type>& target, const position_type& seed,
        const convergence_criteria<scalar_type>& criteria, const exhaustive_options<scalar_type>& options,
        const error_weight<scalar_type>& weight, exhaustive_result<scalar_type, joints>& result)
    {
        auto validated = run_restarts(chain, target, seed, criteria, weight, options.max_restarts, result);
        if (result.failure)
            return;

        result.solutions_before_dedup = static_cast<int>(validated.size());
        result.solutions = deduplicated(std::move(validated), chain, options.dedup_tolerance, options.characteristic_length);
        for (auto& kept : result.solutions)
            kept.solution.position = detail::nearest_turn(chain, kept.solution.position, seed);
        detail::rank_solutions(result.solutions, seed, chain, options.ranking, options.characteristic_length);
    }

    static solution_list run_restarts(const Chain& chain, const se3<scalar_type>& target, const position_type& seed,
        const convergence_criteria<scalar_type>& criteria, const error_weight<scalar_type>& weight, int max_restarts,
        exhaustive_result<scalar_type, joints>& result)
    {
        halton_seed_generator<Chain> seed_gen{chain, seed};
        solution_list validated;
        for (int restart = 0; restart < max_restarts; ++restart)
        {
            position_type seed_q = (restart == 0) ? seed : seed_gen(restart - 1);
            // Checked before the policy is handed the seed: one that does not
            // validate for itself would already have read past it. No fresh seed
            // repairs a caller's bad argument, so the enumeration returns here.
            if (auto held = detail::validate_solve_inputs(chain, target, seed_q); !held)
            {
                result.restarts_attempted = restart + 1;
                result.failure = detail::failure_reason_for(held.error());
                return {};
            }
            if (auto found = attempt(chain, target, seed_q, criteria, weight, restart, result.fk_validations_failed))
                validated.push_back(std::move(*found));
        }
        result.restarts_attempted = max_restarts;
        return validated;
    }

    static std::optional<ik_result<scalar_type, joints>> attempt(const Chain& chain, const se3<scalar_type>& target, const position_type& seed_q,
        const convergence_criteria<scalar_type>& criteria, const error_weight<scalar_type>& weight, int restart, int& fk_validations_failed)
    {
        Policy policy{};
        if constexpr (detail::weighted_setup_policy<Policy, Chain>)
            policy.setup(chain, target, seed_q, criteria, weight);
        else
            policy.setup(chain, target, seed_q, criteria);
        if (!converges(policy, chain, criteria.max_iterations_per_attempt))
            return std::nullopt;

        auto q = policy.solution();
        if (!verify_solution(chain, target, q, criteria))
        {
            ++fk_validations_failed;
            return std::nullopt;
        }
        return ik_result<scalar_type, joints>{
            .solution = joint_state<scalar_type, joints>::from_position(q),
            .final_error_norm = policy.error_norm(),
            .iterations = policy.iterations(),
            .solver_index = restart};
    }

    static bool converges(Policy& policy, const Chain& chain, int max_iterations)
    {
        for (int i = 0; i < max_iterations; ++i)
        {
            auto status = step_one(policy, chain).status;
            if (status != ik_status::running)
                return status == ik_status::converged;
        }
        return false;
    }

    // O(n^2) dedup: keep first-encountered per cluster
    static solution_list deduplicated(solution_list validated, const Chain& chain, scalar_type tolerance, scalar_type length)
    {
        solution_list kept;
        for (auto& candidate : validated)
        {
            auto duplicates = [&](const auto& k) { return detail::joint_distance(chain, candidate.solution.position, k.solution.position, length) < tolerance; };
            if (std::ranges::none_of(kept, duplicates))
                kept.push_back(std::move(candidate));
        }
        return kept;
    }
};

}

#endif
