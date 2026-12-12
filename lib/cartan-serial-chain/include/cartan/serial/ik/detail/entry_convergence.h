#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_ENTRY_CONVERGENCE_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_ENTRY_CONVERGENCE_H

#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/detail/convergence.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"

#include "cartan/lie/se3.h"
#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"
#include "cartan/serial/fk/forward_kinematics.h"

#include <optional>

namespace cartan::detail
{

template <chain Chain>
using entry_position = typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type;

/// The convergence test a policy that clamps its seed in setup() runs on the
/// seed as given, which it holds only when the clamp moved it, since clamping
/// can hide a target the seed already meets. The held seed is consumed: one
/// within tolerance becomes the in-box representative q and is reported
/// converged, or joint_limit_hit when its pose is reachable only outside the
/// box; any other seed yields no status and leaves q and error_norm alone.
template <chain Chain>
std::optional<ik_status> converged_at_entry(
    const Chain& chain,
    const se3<typename Chain::scalar_type>& target,
    const convergence_criteria<typename Chain::scalar_type>& criteria,
    std::optional<entry_position<Chain>>& held,
    entry_position<Chain>& q,
    typename Chain::scalar_type& error_norm)
{
    if (!held)
    {
        return std::nullopt;
    }
    entry_position<Chain> seed = *held;
    held.reset();
    auto twist = (forward_kinematics_unchecked(chain, seed).end_effector.inverse() * target).log();
    if (!is_converged_unweighted(twist, criteria))
    {
        return std::nullopt;
    }
    error_norm = twist.norm();
    q = seed;
    return feasible_after_canonicalization(q, chain, default_feasibility_tol<typename Chain::scalar_type>())
        ? ik_status::converged
        : ik_status::joint_limit_hit;
}

}

#endif
