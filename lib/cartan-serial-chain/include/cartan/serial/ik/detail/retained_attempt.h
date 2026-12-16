#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_RETAINED_ATTEMPT_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_RETAINED_ATTEMPT_H

#include "cartan/serial/ik/ik_status.h"
#include "cartan/serial/ik/detail/limit_enforcement.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <cmath>
#include <optional>

namespace cartan::detail
{

/// One attempt of a policy that restarts itself. q is the turn inside the joint
/// limits wherever the pose has one.
template <typename Scalar, int N>
struct retained_attempt
{
    ik_status status;
    typename joint_state<Scalar, N>::position_type q;
    Scalar error_norm;
    bool feasible;
};

/// Convergence comes before the residual, since under unequal tolerances another
/// attempt can have the lower one and still miss the tighter tolerance. A NaN
/// residual measured nothing, so it loses to any number, inside the limits or not.
template <typename Scalar, int N>
bool beats(const retained_attempt<Scalar, N>& attempt, const retained_attempt<Scalar, N>& kept)
{
    const bool converged = attempt.status == ik_status::converged;
    if (converged != (kept.status == ik_status::converged))
    {
        return converged;
    }
    if (std::isnan(attempt.error_norm) || std::isnan(kept.error_norm))
    {
        return !std::isnan(attempt.error_norm);
    }
    if (attempt.feasible != kept.feasible)
    {
        return attempt.feasible;
    }
    return attempt.error_norm < kept.error_norm;
}

template <chain Chain>
using attempt_of = retained_attempt<typename Chain::scalar_type, Chain::joints>;

/// The attempt as it would be kept, or nothing where `kept` stands. The limits are
/// consulted only when the attempt would win from inside them.
template <chain Chain>
std::optional<attempt_of<Chain>> better_attempt(
    const Chain& chain,
    const std::optional<attempt_of<Chain>>& kept,
    ik_status status,
    const typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type& q,
    typename Chain::scalar_type error_norm)
{
    attempt_of<Chain> attempt{status, q, error_norm, true};
    if (kept && !beats(attempt, *kept))
    {
        return std::nullopt;
    }
    attempt.feasible = feasible_after_canonicalization(attempt.q, chain, default_feasibility_tol<typename Chain::scalar_type>());
    if (kept && !beats(attempt, *kept))
    {
        return std::nullopt;
    }
    return attempt;
}

}

#endif
