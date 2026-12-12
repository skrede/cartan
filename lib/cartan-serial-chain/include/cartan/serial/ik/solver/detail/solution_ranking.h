#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_SOLUTION_RANKING_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_SOLUTION_RANKING_H

#include "cartan/serial/ik/solver/exhaustive_types.h"

#include "cartan/serial/ik/ik_result.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <vector>
#include <cstddef>
#include <algorithm>

namespace cartan::detail
{

template <chain Chain>
typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type mid_range(const Chain& chain)
{
    using scalar_type = typename Chain::scalar_type;
    typename joint_state<scalar_type, Chain::joints>::position_type mid;
    int n = chain.num_joints();
    if constexpr (Chain::joints == dynamic)
        mid.resize(n);
    for (int j = 0; j < n; ++j)
    {
        auto lim = chain.limits()[static_cast<std::size_t>(j)];
        mid[j] = (lim.position_min() + lim.position_max()) / scalar_type(2);
    }
    return mid;
}

template <typename Solutions, typename Position>
void sort_by_distance_to(Solutions& solutions, const Position& reference)
{
    std::ranges::sort(solutions, [&](const auto& a, const auto& b)
    {
        return (a.solution.position - reference).norm()
             < (b.solution.position - reference).norm();
    });
}

template <typename Solutions>
void sort_by_error(Solutions& solutions)
{
    std::ranges::sort(solutions, [](const auto& a, const auto& b) { return a.final_error_norm < b.final_error_norm; });
}

template <chain Chain>
void rank_solutions(
    std::vector<ik_result<typename Chain::scalar_type, Chain::joints>>& solutions,
    const typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type& seed,
    const Chain& chain,
    ranking_strategy strategy)
{
    if (solutions.size() < 2)
        return;

    switch (strategy)
    {
        case ranking_strategy::distance_to_seed:
            sort_by_distance_to(solutions, seed);
            break;

        case ranking_strategy::min_error:
            sort_by_error(solutions);
            break;

        case ranking_strategy::mid_range:
            sort_by_distance_to(solutions, mid_range(chain));
            break;
    }
}

}

#endif
