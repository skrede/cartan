#ifndef HPP_GUARD_CARTAN_TESTS_SUPPORT_PLACED_CHAINS_H
#define HPP_GUARD_CARTAN_TESTS_SUPPORT_PLACED_CHAINS_H

#include "joint_limits_helpers.h"

#include <cartan/types.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>

#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <limits>
#include <random>
#include <vector>
#include <numbers>

namespace cartan::testing
{

template <typename S>
using axis_t = cartan::screw_axis<S>;

template <typename S>
using chain_t = cartan::kinematic_chain<S, cartan::dynamic>;

// Scaled by hand because the distributions of <random> may draw different values
// in each standard library.
template <typename S>
S symmetric(std::mt19937& rng)
{
    return static_cast<S>(static_cast<double>(rng()) / 2147483648.0 - 1.0);
}

template <typename S>
cartan::vector3<S> random_vector(std::mt19937& rng)
{
    return {symmetric<S>(rng), symmetric<S>(rng), symmetric<S>(rng)};
}

template <typename S>
chain_t<S> with_lower_bound(const cartan::se3<S>& home, const std::vector<axis_t<S>>& joints, S lower)
{
    return chain_t<S>(home, joints, std::vector(joints.size(), cartan::testing::limits(lower, std::numeric_limits<S>::infinity())));
}

template <typename S>
chain_t<S> unbounded(const cartan::se3<S>& home, const std::vector<axis_t<S>>& joints)
{
    return with_lower_bound(home, joints, -std::numeric_limits<S>::infinity());
}

template <typename Chain>
chain_t<typename Chain::scalar_type> unbounded(const Chain& chain)
{
    return unbounded(chain.home(), {chain.axes().begin(), chain.axes().end()});
}

template <typename S>
cartan::so3<S> random_tilt(std::mt19937& rng)
{
    return cartan::so3<S>::exp(std::numbers::pi_v<S> * random_vector<S>(rng));
}

// Each axis gets a reference point up to a meter from the foot of the
// end-effector's perpendicular, where |v| does not show how far the point is.
template <typename S>
chain_t<S> placed(const chain_t<S>& robot, S unit, const cartan::se3<S>& base, std::mt19937& rng)
{
    std::vector<axis_t<S>> joints;
    for (const auto& joint : robot.axes())
    {
        const auto& w = joint.omega();
        const S along = w.dot(robot.home().translation()) + symmetric<S>(rng);
        const cartan::vector3<S> point = unit * (w.cross(joint.v()) + along * w);
        joints.push_back(axis_t<S>::revolute(base.rotation().act(w), base.act(point)));
    }
    return unbounded(base * cartan::se3<S>(robot.home().rotation(), unit * robot.home().translation()), joints);
}

template <typename S>
chain_t<S> placed_at_distance(const chain_t<S>& robot, S unit, S distance, std::mt19937& rng)
{
    const auto tilt = random_tilt<S>(rng);
    return placed(robot, unit, cartan::se3<S>(tilt, unit * distance * random_vector<S>(rng).normalized()), rng);
}

/// The home end-effector lies at the origin of the base frame.
template <typename S>
chain_t<S> placed_at_home_tool(const chain_t<S>& robot, S unit, std::mt19937& rng)
{
    const auto tilt = random_tilt<S>(rng);
    return placed(robot, unit, cartan::se3<S>(tilt, -tilt.act(unit * robot.home().translation())), rng);
}

}

#endif
