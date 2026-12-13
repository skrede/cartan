#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_CRITERIA_VALIDATION_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_CRITERIA_VALIDATION_H

#include "cartan/serial/ik/ik_status.h"

#include <cmath>
#include <optional>
#include <algorithm>
#include <initializer_list>

namespace cartan::detail
{

/// The status a set of iterative tolerances latches, or none when every value
/// is usable.
///
/// Zero is legal: the convergence test is a strict less-than, so a zero
/// tolerance never converges and the solve runs until its budget or its
/// policy's stall rule ends it. Finiteness is tested before sign, so a set
/// holding both defects reports the non-finite one.
template <typename Scalar>
std::optional<ik_status> tolerance_status(std::initializer_list<Scalar> values)
{
    if (!std::all_of(values.begin(), values.end(), [](Scalar v) { return std::isfinite(v); }))
    {
        return ik_status::non_finite_input;
    }
    if (std::any_of(values.begin(), values.end(), [](Scalar v) { return v < Scalar(0); }))
    {
        return ik_status::invalid_tolerance;
    }
    return std::nullopt;
}

template <typename Scalar>
std::optional<ik_status> criteria_status(const convergence_criteria<Scalar>& criteria)
{
    return tolerance_status<Scalar>({criteria.position_tol, criteria.orientation_tol});
}

/// A malformed convergence criterion first, then a malformed policy option.
template <typename Scalar>
std::optional<ik_status> tolerance_refusal(
    const convergence_criteria<Scalar>& criteria,
    std::initializer_list<Scalar> option_tolerances)
{
    if (auto refused = criteria_status(criteria); refused)
    {
        return refused;
    }
    return tolerance_status<Scalar>(option_tolerances);
}

}

#endif
