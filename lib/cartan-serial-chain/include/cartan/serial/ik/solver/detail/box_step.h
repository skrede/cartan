#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_BOX_STEP_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_BOX_STEP_H

#include <Eigen/Core>

#include <limits>
#include <algorithm>

namespace cartan::detail
{

/// Zeroes every component of direction that would leave the box through a bound
/// q already sits on.
template <typename Vector>
void block_at_bounds(Vector& direction, const Vector& q, const Vector& lower, const Vector& upper)
{
    using scalar_type = typename Vector::Scalar;
    constexpr scalar_type tol = std::numeric_limits<scalar_type>::epsilon();
    for (Eigen::Index i = 0; i < q.size(); ++i)
    {
        if (q(i) <= lower(i) + tol && direction(i) < scalar_type(0))
        {
            direction(i) = scalar_type(0);
        }
        if (q(i) >= upper(i) - tol && direction(i) > scalar_type(0))
        {
            direction(i) = scalar_type(0);
        }
    }
}

/// The largest step along direction that keeps q inside the box.
template <typename Vector>
typename Vector::Scalar max_box_step(
    const Vector& direction, const Vector& q, const Vector& lower, const Vector& upper)
{
    using scalar_type = typename Vector::Scalar;
    constexpr scalar_type tol = std::numeric_limits<scalar_type>::epsilon();
    scalar_type max_alpha = std::numeric_limits<scalar_type>::max();
    for (Eigen::Index i = 0; i < q.size(); ++i)
    {
        if (direction(i) > tol)
        {
            max_alpha = std::min<scalar_type>(max_alpha, (upper(i) - q(i)) / direction(i));
        }
        else if (direction(i) < -tol)
        {
            max_alpha = std::min<scalar_type>(max_alpha, (lower(i) - q(i)) / direction(i));
        }
    }
    return max_alpha;
}

}

#endif
