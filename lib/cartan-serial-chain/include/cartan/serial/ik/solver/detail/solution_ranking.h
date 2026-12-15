#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_SOLUTION_RANKING_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_SOLUTION_RANKING_H

#include "cartan/serial/ik/solver/exhaustive_types.h"

#include "cartan/serial/ik/ik_result.h"

#include "cartan/serial/ik/detail/joint_distance.h"

#include "cartan/serial/chain/chain_concept.h"

#include <cmath>
#include <vector>
#include <cstddef>
#include <numeric>
#include <utility>
#include <algorithm>

namespace cartan::detail
{

/// Distance from the middle of the joint box, over the joints with two finite
/// bounds: the others have no middle, and a chain without any ties everywhere.
template <chain Chain>
typename Chain::scalar_type mid_range_distance(
    const Chain& chain,
    const configuration<Chain>& q,
    typename Chain::scalar_type length)
{
    configuration<Chain> displacement = configuration<Chain>::Zero(chain.num_joints());
    for (int j = 0; j < chain.num_joints(); ++j)
    {
        const auto& limit = chain.limits()[static_cast<std::size_t>(j)];
        if (std::isfinite(limit.position_min()) && std::isfinite(limit.position_max()))
        {
            const auto middle = std::midpoint(limit.position_min(), limit.position_max());
            displacement(j) = (q(j) - middle) / displacement_divisor(chain, j, length);
        }
    }
    return displacement.norm();
}

template <chain Chain>
void rank_solutions(
    std::vector<ik_result<typename Chain::scalar_type, Chain::joints>>& solutions,
    const configuration<Chain>& seed,
    const Chain& chain,
    ranking_strategy strategy,
    typename Chain::scalar_type length)
{
    const auto to_seed = [&](const auto& found) { return joint_distance(chain, found.solution.position, seed, length); };
    const auto to_middle = [&](const auto& found) { return std::pair(mid_range_distance(chain, found.solution.position, length), to_seed(found)); };

    switch (strategy)
    {
        case ranking_strategy::distance_to_seed:
            std::ranges::stable_sort(solutions, {}, to_seed);
            break;

        case ranking_strategy::min_error:
            std::ranges::stable_sort(solutions, {}, [](const auto& found) { return found.final_error_norm; });
            break;

        case ranking_strategy::mid_range:
            std::ranges::stable_sort(solutions, {}, to_middle);
            break;
    }
}

}

#endif
