#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_ATTEMPT_OUTCOME_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_ATTEMPT_OUTCOME_H

#include "cartan/serial/ik/ik_status.h"

#include "cartan/serial/chain/joint_state.h"

#include <cmath>
#include <utility>
#include <optional>

namespace cartan::detail
{

/// How one attempt ended, where, and at what residual. The three travel together
/// because a failed solve reports them side by side.
template <typename Scalar, int N>
struct attempt_outcome
{
    ik_status status;
    typename joint_state<Scalar, N>::position_type q;
    Scalar error_norm;
};

/// Ties keep the attempt recorded first. A NaN residual measured nothing, so it
/// loses to any number, whichever of the two is recorded first.
template <typename Scalar, int N>
void keep_lowest_residual(std::optional<attempt_outcome<Scalar, N>>& kept, attempt_outcome<Scalar, N> attempt)
{
    if (!kept
        || attempt.error_norm < kept->error_norm
        || (std::isnan(kept->error_norm) && !std::isnan(attempt.error_norm)))
    {
        kept = std::move(attempt);
    }
}

}

#endif
