#ifndef HPP_GUARD_CARTAN_SERIAL_CHAIN_DETAIL_CHAIN_VALIDATION_H
#define HPP_GUARD_CARTAN_SERIAL_CHAIN_DETAIL_CHAIN_VALIDATION_H

/// Normalization and refusal helpers shared by the screw-axis factories and kinematic_chain.

#include "cartan/types.h"

#include "cartan/detail/compat.h"
#include "cartan/detail/epsilon.h"

#include <cmath>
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

/// Eigen's normalized() squares the input, so a finite nonzero direction whose
/// square underflows comes back unchanged and one whose square overflows comes
/// back as zero. Only those are first divided by their largest magnitude; every
/// other input keeps normalized()'s exact bits.
template <typename Scalar>
vector3<Scalar> unit_direction(const vector3<Scalar>& direction)
{
    if (!direction.allFinite() || std::isnormal(direction.squaredNorm()))
    {
        return direction.normalized();
    }
    const Scalar largest = direction.cwiseAbs().maxCoeff();
    if (largest == Scalar(0))
    {
        return direction;
    }
    return vector3<Scalar>(direction / largest).normalized();
}

/// Throws std::invalid_argument, or stops the process where exceptions are
/// disabled, so a refusal never compiles to a bare throw on such targets.
inline void refuse_invalid_argument(const char* message)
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
