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

/// The convergence test a policy that clamps its seed in setup() runs on the
/// seed as given. A seed within tolerance is replaced by its in-box
/// representative and reported converged, or joint_limit_hit when its pose is
/// reachable only outside the box; any other seed yields no status.
template <chain Chain>
std::optional<ik_status> converged_at_entry(
    const Chain& chain,
    const se3<typename Chain::scalar_type>& target,
    typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type& seed,
    const convergence_criteria<typename Chain::scalar_type>& criteria,
    typename Chain::scalar_type& error_norm)
{
    using scalar_type = typename Chain::scalar_type;
    auto twist = (forward_kinematics_unchecked(chain, seed).end_effector.inverse() * target).log();
    if (!is_converged_unweighted(twist, criteria))
    {
        return std::nullopt;
    }
    error_norm = twist.norm();
    return feasible_after_canonicalization(seed, chain, default_feasibility_tol<scalar_type>())
        ? ik_status::converged
        : ik_status::joint_limit_hit;
}

}

#endif
