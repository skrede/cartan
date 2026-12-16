#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_RESTART_SEQUENCE_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_RESTART_SEQUENCE_H

#include <cstdint>
#include <concepts>
#include <algorithm>

namespace cartan::detail
{

/// A policy that draws seeds for restarts of its own and can be told at which
/// index of the sequence to begin. Optional: solve_policy does not ask for it.
/// The offset holds until it is set again, also across setup(); the restarts are
/// counted anew by every setup(), so the next index is read before one.
template <typename S>
concept offset_restart_policy = requires(S& policy, const S& used, std::uint32_t index)
{
    { policy.set_restart_offset(index) };
    { used.next_restart_index() } -> std::convertible_to<std::uint32_t>;
};

template <typename Policy>
void set_restart_offset(Policy& policy, std::uint32_t offset)
{
    if constexpr (offset_restart_policy<Policy>)
    {
        policy.set_restart_offset(offset);
    }
}

/// The first index from `index` on that the policy's own restarts have not used.
template <typename Policy>
std::uint32_t next_restart_index(const Policy& policy, std::uint32_t index)
{
    if constexpr (offset_restart_policy<Policy>)
    {
        return std::max(index, static_cast<std::uint32_t>(policy.next_restart_index()));
    }
    else
    {
        return index;
    }
}

}

#endif
