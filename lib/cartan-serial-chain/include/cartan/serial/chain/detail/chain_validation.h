#ifndef HPP_GUARD_CARTAN_SERIAL_CHAIN_DETAIL_CHAIN_VALIDATION_H
#define HPP_GUARD_CARTAN_SERIAL_CHAIN_DETAIL_CHAIN_VALIDATION_H

/// Refusal predicates shared by the screw-axis factories and kinematic_chain.

#include "cartan/types.h"

#include "cartan/detail/compat.h"
#include "cartan/detail/epsilon.h"

#include <stdexcept>

namespace cartan::detail
{

/// A direction no normalization can turn into a unit vector. False for a NaN,
/// so a nonfinite direction is left to the chain's finiteness check.
template <typename Scalar>
bool is_null_direction(const vector3<Scalar>& direction)
{
    return direction.squaredNorm() <= epsilon_v<Scalar>;
}

template <typename Axis>
bool moves_nothing(const Axis& axis)
{
    return is_null_direction(axis.omega()) && is_null_direction(axis.v());
}

/// Throws std::invalid_argument, or stops the process where exceptions are
/// disabled, so a refusal never compiles to a bare throw on such targets.
[[noreturn]] inline void refuse_invalid_argument(const char* message)
{
#if defined(__cpp_exceptions) || defined(_CPPUNWIND)
    throw std::invalid_argument(message);
#else
    static_cast<void>(message);
    ::cartan::detail::fail_stop();
#endif
}

}

#endif
