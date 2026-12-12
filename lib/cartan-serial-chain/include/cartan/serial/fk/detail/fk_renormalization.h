#ifndef HPP_GUARD_CARTAN_SERIAL_FK_DETAIL_FK_RENORMALIZATION_H
#define HPP_GUARD_CARTAN_SERIAL_FK_DETAIL_FK_RENORMALIZATION_H

/// Drift repair for the forward-kinematics accumulators, which compose with the
/// trusted product and so never renormalize on their own.

#include "cartan/types.h"
#include "cartan/detail/epsilon.h"

#include "cartan/lie/se3.h"
#include "cartan/lie/policy.h"

#include <cmath>
#include <algorithm>

namespace cartan::detail
{

/// Sixteen times inside the trusted_unit assertion bound, so the few-epsilon
/// increments after a repair cannot reach the assertion. Measured float drift is
/// 1.3e-6 at seven joints and 4.6e-5 at 1,000, so float chains below about 500
/// joints, and double chains in practice, never reach it and stay bit-identical.
template <typename Scalar>
inline constexpr Scalar fk_drift_threshold_v = sqrt_epsilon_v<Scalar> / Scalar(16);

/// Seven joints is the longest the unrolled fold covers, and seven cannot reach
/// the threshold, so those lengths compile to the code they had without a check.
template <int N>
inline constexpr bool fk_can_drift_v = N == dynamic || N > 7;

template <int N, typename Scalar>
void renormalize_if_drifted(se3<Scalar, fast_policy>& accum)
{
    if constexpr (fk_can_drift_v<N>)
    {
        const quaternion<Scalar>& q = accum.rotation().quaternion_ref();
        if (std::abs(q.squaredNorm() - Scalar(1)) > fk_drift_threshold_v<Scalar>)
        {
            accum = se3<Scalar, fast_policy>(
                so3<Scalar, fast_policy>(q.normalized(), trusted_unit), accum.translation());
        }
    }
}

/// Reads four of the six independent terms of R^T R - I to keep the per-joint
/// check cheap; the two it skips grow no faster, and the repair resets all six.
template <typename Scalar>
Scalar orthonormality_drift(const matrix3<Scalar>& R)
{
    return std::max({std::abs(R.col(0).squaredNorm() - Scalar(1)),
        std::abs(R.col(1).squaredNorm() - Scalar(1)),
        std::abs(R.col(2).squaredNorm() - Scalar(1)),
        std::abs(R.col(0).dot(R.col(1)))});
}

/// Gram-Schmidt on the first two columns, the third their cross product, which
/// keeps the determinant at +1.
template <int N, typename Scalar>
void reorthonormalize_if_drifted(matrix3<Scalar>& R)
{
    if constexpr (fk_can_drift_v<N>)
    {
        if (orthonormality_drift(R) > fk_drift_threshold_v<Scalar>)
        {
            const vector3<Scalar> x = R.col(0).normalized();
            const vector3<Scalar> y = (R.col(1) - x.dot(R.col(1)) * x).normalized();
            R.col(0) = x;
            R.col(1) = y;
            R.col(2) = x.cross(y);
        }
    }
}

}

#endif
