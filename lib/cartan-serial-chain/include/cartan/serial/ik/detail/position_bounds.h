#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_POSITION_BOUNDS_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_POSITION_BOUNDS_H

#include "cartan/types.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <cstddef>
#include <utility>

namespace cartan::detail
{

template <chain Chain>
using bound_position = typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type;

/// The lower and upper position limits of every joint, as the box a projected
/// iterate is clamped into.
template <chain Chain>
std::pair<bound_position<Chain>, bound_position<Chain>> position_bounds(const Chain& chain)
{
    const int n = chain.num_joints();
    std::pair<bound_position<Chain>, bound_position<Chain>> bounds;
    if constexpr (Chain::joints == dynamic)
    {
        bounds.first.resize(n);
        bounds.second.resize(n);
    }
    for (int i = 0; i < n; ++i)
    {
        const auto& limit = chain.limits()[static_cast<std::size_t>(i)];
        bounds.first(i) = limit.position_min();
        bounds.second(i) = limit.position_max();
    }
    return bounds;
}

}

#endif
