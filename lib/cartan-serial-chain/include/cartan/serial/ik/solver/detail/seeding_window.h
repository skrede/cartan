#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_SEEDING_WINDOW_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_SEEDING_WINDOW_H

#include "cartan/types.h"

#include "cartan/detail/epsilon.h"

#include "cartan/serial/chain/screw_axis.h"
#include "cartan/serial/chain/joint_limits.h"
#include "cartan/serial/chain/chain_concept.h"

#include <cmath>
#include <cstddef>
#include <algorithm>

namespace cartan::detail
{

/// Distance from a point to the axis line, with any screw pitch removed. One
/// that is no larger than the rounding of its own terms is zero, so that an
/// axis through the point does not give the chain a length made of noise.
template <typename Scalar>
Scalar axis_lever(const screw_axis<Scalar>& axis, const vector3<Scalar>& point)
{
    const vector3<Scalar>& w = axis.omega();
    const vector3<Scalar>& v = axis.v();
    const Scalar lever = (v + w.cross(point) - w * w.dot(v)).norm();
    const Scalar noise = Scalar(64) * epsilon_v<Scalar> * (v.norm() + point.norm());
    return lever < noise ? Scalar(0) : lever;
}

/// The largest distance from the home end-effector to an angular joint's axis
/// plus the travel of the bounded prismatic joints, or one when both are zero.
template <chain Chain>
typename Chain::scalar_type length_scale(const Chain& chain)
{
    using Scalar = typename Chain::scalar_type;
    const vector3<Scalar> end_effector = chain.home().translation();
    Scalar lever{0};
    Scalar travel{0};
    for (int i = 0; i < chain.num_joints(); ++i)
    {
        if (chain.axis(i).is_revolute())
        {
            lever = std::max(lever, axis_lever<Scalar>(chain.axis(i), end_effector));
            continue;
        }
        const auto& limit = chain.limits()[static_cast<std::size_t>(i)];
        travel += finite_range_or(limit.position_max() - limit.position_min(), Scalar(0));
    }
    const Scalar length = lever + travel;
    return length > Scalar(0) ? length : Scalar(1);
}

/// The width substituted for a joint's range when a bound is infinite. A bounded
/// prismatic joint gets its own range, so seeding it never walks the chain.
template <chain Chain>
typename Chain::scalar_type seeding_window(const Chain& chain, int joint)
{
    using Scalar = typename Chain::scalar_type;
    if (chain.axis(joint).is_revolute())
    {
        return k_unbounded_angular_range_v<Scalar>;
    }
    const auto& limit  = chain.limits()[static_cast<std::size_t>(joint)];
    const Scalar range = limit.position_max() - limit.position_min();
    // Two lengths either side of the reference, because a folded home pose
    // understates the reach. Factors from one to eight measured alike, and
    // thirty-two and above measured worse.
    return std::isfinite(range) ? range : Scalar(4) * length_scale(chain);
}

}

#endif
