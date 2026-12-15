#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_SETUP_VALIDATION_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_SETUP_VALIDATION_H

/// The precondition every solver's setup() establishes once, so its iteration
/// loop can call the unchecked kinematics entry points.

#include "cartan/serial/ik/detail/criteria_validation.h"

#include "cartan/serial/ik/ik_status.h"

#include "cartan/serial/ik/policy/error_weight.h"

#include "cartan/serial/fk/detail/shape_validation.h"

#include "cartan/lie/se3.h"

#include "cartan/expected.h"

#include <optional>
#include <initializer_list>

namespace cartan::detail
{

/// Shape and finiteness of everything a solve reads from its caller, tested
/// once before the first forward-kinematics call. The seed is tested at the
/// caller's own type, before any conversion to the chain's position type: a
/// fixed-size conversion reads a matrix of the right component count as a
/// plausible configuration once assertions are compiled out.
///
/// Reports an `ik_status` rather than an `ik_failure` because the caller's
/// immediate need is a value to latch into its status member; the runner maps
/// status onto failure reason where it builds the error, which is where that
/// mapping already lives.
template <typename Chain, typename Scalar, typename Policy, typename Vector>
cartan::expected<void, ik_status> validate_solve_inputs(
    const Chain& chain,
    const se3<Scalar, Policy>& target,
    const Vector& q0)
{
    if (auto held = check_joint_vector(chain, q0); !held)
    {
        return cartan::unexpected(held.error() == chain_failure::dimension_mismatch
            ? ik_status::dimension_mismatch
            : ik_status::non_finite_input);
    }
    if (!target.translation().allFinite()
        || !target.rotation().quaternion_ref().coeffs().allFinite())
    {
        return cartan::unexpected(ik_status::non_finite_input);
    }
    return {};
}

/// Finiteness is tested before the sign, so a negative infinity is reported as
/// non-finite. Zero is admitted: it drops that component from the step.
template <typename Scalar>
std::optional<ik_status> weight_refusal(const error_weight<Scalar>& weight)
{
    if (!weight.weights.allFinite())
    {
        return ik_status::non_finite_input;
    }
    if ((weight.weights.array() < Scalar(0)).any())
    {
        return ik_status::invalid_tolerance;
    }
    return std::nullopt;
}

/// The status a setup latches, in the order a caller can act on it: a malformed
/// input, then a malformed convergence criterion, then a malformed policy option.
template <typename Chain, typename Scalar, typename Policy, typename Vector>
std::optional<ik_status> setup_refusal(
    const Chain& chain,
    const se3<Scalar, Policy>& target,
    const Vector& q0,
    const convergence_criteria<Scalar>& criteria,
    std::initializer_list<Scalar> option_tolerances,
    const error_weight<Scalar>& weight = {})
{
    if (auto held = validate_solve_inputs(chain, target, q0); !held)
    {
        return held.error();
    }
    if (auto refused = weight_refusal(weight); refused)
    {
        return refused;
    }
    return tolerance_refusal(criteria, option_tolerances);
}

/// The chain is a parameter of every solve policy's step(), not the object
/// setup() validated, so the setup-time shape check does not by itself bind the
/// chain the iteration reads. Comparing the joint count against the one setup
/// recorded restores the binding for an integer compare, without the
/// per-iteration shape scan the unchecked hot path exists to avoid.
template <typename Chain>
ik_status chain_bound_status(ik_status status, int setup_joints, const Chain& chain)
{
    if (status != ik_status::running)
    {
        return status;
    }
    return chain.num_joints() == setup_joints ? status : ik_status::dimension_mismatch;
}

/// The statuses a failed precondition latches. A wrapper that restarts on a
/// terminal inner status tests this to tell a caller's bad argument, which no
/// fresh seed can repair, from a stalled or diverged attempt, which one can.
constexpr bool is_precondition_failure(ik_status status)
{
    return status == ik_status::dimension_mismatch
        || status == ik_status::non_finite_input
        || status == ik_status::unsupported_configuration
        || status == ik_status::invalid_tolerance;
}

/// The statuses from which no iteration may run: a failed precondition, or a
/// setup that never happened.
constexpr bool is_setup_failure(ik_status status)
{
    return status == ik_status::not_initialized || is_precondition_failure(status);
}

/// The failure reason a latched status is reported as.
///
/// Total over ik_status, so a caller building an error never has to invent a
/// reason for a value it did not expect. The statuses that are not failures at
/// all report not_initialized, which is the one reason that claims nothing
/// about how a solve went.
constexpr ik_failure failure_reason_for(ik_status status)
{
    switch (status)
    {
    case ik_status::diverged:                  return ik_failure::diverged;
    case ik_status::stalled:                   return ik_failure::stalled;
    case ik_status::iteration_limit:           return ik_failure::iteration_limit;
    case ik_status::joint_limit_hit:           return ik_failure::joint_limit_violation;
    case ik_status::aborted:                   return ik_failure::aborted;
    case ik_status::dimension_mismatch:        return ik_failure::dimension_mismatch;
    case ik_status::non_finite_input:          return ik_failure::non_finite_input;
    case ik_status::unsupported_configuration: return ik_failure::unsupported_configuration;
    case ik_status::invalid_tolerance:         return ik_failure::invalid_tolerance;
    case ik_status::running:
    case ik_status::converged:
    case ik_status::not_initialized:
        break;
    }
    return ik_failure::not_initialized;
}

}

#endif
