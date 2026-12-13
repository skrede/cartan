#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_ENTRY_CONVERGENCE_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_ENTRY_CONVERGENCE_H

#include "cartan/serial/ik/detail/convergence.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"

#include "cartan/serial/ik/ik_status.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include "cartan/serial/fk/forward_kinematics.h"

#include "cartan/lie/se3.h"

#include "cartan/types.h"

#include <utility>
#include <optional>

namespace cartan::detail
{

template <chain Chain>
using entry_position = typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type;

template <chain Chain>
vector6<typename Chain::scalar_type> entry_error(
    const Chain& chain,
    const se3<typename Chain::scalar_type>& target,
    const entry_position<Chain>& q)
{
    return (forward_kinematics_unchecked(chain, q).end_effector.inverse() * target).log();
}

/// The convergence test a policy that clamps its seed in setup() runs once on the
/// seed as given, and only when the clamp moved it, since clamping can hide a
/// target the seed already meets. A clamped seed q that meets the target is left
/// to the first iteration, which reports it as it reports any in-box seed.
/// Otherwise a seed within tolerance becomes the in-box representative q and is
/// reported converged, or joint_limit_hit when its pose is reachable only outside
/// the box; any other seed yields no status and leaves q and error_norm alone.
template <chain Chain>
std::optional<ik_status> converged_at_entry(
    const Chain& chain,
    const se3<typename Chain::scalar_type>& target,
    const convergence_criteria<typename Chain::scalar_type>& criteria,
    const entry_position<Chain>& seed,
    entry_position<Chain>& q,
    typename Chain::scalar_type& error_norm)
{
    auto twist = entry_error(chain, target, seed);
    if (!is_converged_unweighted(twist, criteria) || is_converged_unweighted(entry_error(chain, target, q), criteria))
    {
        return std::nullopt;
    }
    error_norm = twist.norm();
    q = seed;
    return feasible_after_canonicalization(q, chain, default_feasibility_tol<typename Chain::scalar_type>())
        ? ik_status::converged
        : ik_status::joint_limit_hit;
}

/// The seed a clamping policy's setup() moved, held until its first step with
/// work to do runs the at-entry test on it.
template <chain Chain>
class entry_check
{
    using scalar_type = typename Chain::scalar_type;

public:
    entry_check()
        : m_seed(poison_joint_position<scalar_type, Chain::joints>())
        , m_held(false)
    {
    }

    void arm(const entry_position<Chain>& seed, const entry_position<Chain>& clamped)
    {
        m_seed = seed;
        m_held = clamped != seed;
    }

    std::optional<ik_status> run(
        const Chain& chain,
        int N,
        const se3<scalar_type>& target,
        const convergence_criteria<scalar_type>& criteria,
        entry_position<Chain>& q,
        scalar_type& error_norm,
        ik_status& status)
    {
        if (N <= 0 || status != ik_status::running || !std::exchange(m_held, false))
        {
            return std::nullopt;
        }
        auto entry = converged_at_entry(chain, target, criteria, m_seed, q, error_norm);
        status = entry.value_or(status);
        return entry;
    }

private:
    entry_position<Chain> m_seed;
    bool m_held;
};

}

#endif
