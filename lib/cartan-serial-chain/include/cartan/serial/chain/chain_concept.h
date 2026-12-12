#ifndef HPP_GUARD_CARTAN_SERIAL_CHAIN_CHAIN_CONCEPT_H
#define HPP_GUARD_CARTAN_SERIAL_CHAIN_CHAIN_CONCEPT_H

/// Concept constraining serial chain types for FK/Jacobian/IK consumers.
///
/// The chain concept captures the minimal surface needed by forward kinematics,
/// Jacobian computation, and IK solvers. Designed top-down from consumer needs:
/// home configuration, per-joint axis access, bulk axes/limits access, joint count,
/// scalar type, and compile-time joint count constant.

#include "cartan/serial/chain/screw_axis.h"
#include "cartan/serial/chain/joint_limits.h"

#include "cartan/lie/se3.h"

#include <ranges>
#include <concepts>

namespace cartan
{

/// Concept for a serial kinematic chain.
///
/// Requires the minimal interface consumed by FK, Jacobian, and IK:
///   - scalar_type: the floating-point type used throughout
///   - joints: static constexpr int (cartan::dynamic or compile-time count)
///   - home(): the end-effector home configuration (M matrix)
///   - num_joints(): runtime joint count
///   - axis(i): per-element screw axis access
///   - axes(): a sized random-access range of screw axes
///   - limits(): a sized random-access range of joint limits
///
/// The range requirements are what the implementations index, so a type that
/// fails them is rejected here rather than inside a solver.
template <typename C>
concept chain = requires(const C& c, int i)
{
    typename C::scalar_type;
    { C::joints } -> std::convertible_to<int>;
    { c.home() } -> std::convertible_to<const se3<typename C::scalar_type>&>;
    { c.num_joints() } -> std::convertible_to<int>;
    { c.axis(i) } -> std::convertible_to<screw_axis<typename C::scalar_type>>;
    { c.axes() } -> std::ranges::random_access_range;
    { c.limits() } -> std::ranges::random_access_range;
    requires std::ranges::sized_range<decltype(c.axes())>;
    requires std::ranges::sized_range<decltype(c.limits())>;
    requires std::convertible_to<std::ranges::range_value_t<decltype(c.axes())>,
        screw_axis<typename C::scalar_type>>;
    requires std::convertible_to<std::ranges::range_value_t<decltype(c.limits())>,
        joint_limits<typename C::scalar_type>>;
};

}

#endif
