#ifndef HPP_GUARD_CARTAN_TESTS_SUPPORT_LONG_CHAIN_FIXTURES_H
#define HPP_GUARD_CARTAN_TESTS_SUPPORT_LONG_CHAIN_FIXTURES_H

// Chains of arbitrary length whose axes are tilted off the coordinate axes, so
// the accumulated rotation exercises every quaternion component, with one joint
// in thirty-five landing on the x axis to keep the kind dispatch in play.

#include "expected_helpers.h"

#include "../boundary/boundary_fixtures.h"

#include <cartan/serial_chain.h>
#include <cartan/serial/fk/forward_kinematics_matrix.h>

#include <array>
#include <cmath>
#include <memory>
#include <vector>
#include <utility>
#include <algorithm>

namespace cartan::testing
{

template <typename Scalar>
screw_axis<Scalar> tilted_axis(int i)
{
    const vector3<Scalar> direction(1, Scalar(0.3) * Scalar(i % 7), Scalar(0.2) * Scalar(i % 5));
    const vector3<Scalar> point(Scalar(0.1), Scalar(0.05) * Scalar(i % 3), 0);
    return screw_axis<Scalar>::revolute(direction.normalized(), point);
}

template <typename Scalar>
se3<Scalar> lifted_home()
{
    return se3<Scalar>(so3<Scalar>::identity(), vector3<Scalar>(0, 0, Scalar(0.2)));
}

template <typename Scalar>
kinematic_chain<Scalar, dynamic> tilted_dynamic_chain(int joints)
{
    std::vector<screw_axis<Scalar>> axes;
    for (int i = 0; i < joints; ++i)
    {
        axes.push_back(tilted_axis<Scalar>(i));
    }
    std::vector<joint_limits<Scalar>> limits(
        static_cast<std::size_t>(joints), fixtures::full_turn_limits<Scalar>());
    return kinematic_chain<Scalar, dynamic>(lifted_home<Scalar>(), std::move(axes), std::move(limits));
}

/// Heap-allocated so a fixed chain thousands of joints long does not share the
/// stack with the arrays it is built from and the result it produces.
template <typename Scalar, int N>
std::unique_ptr<kinematic_chain<Scalar, N>> tilted_fixed_chain()
{
    using chain_type = kinematic_chain<Scalar, N>;
    return []<std::size_t... Is>(std::index_sequence<Is...>)
    {
        return std::make_unique<chain_type>(lifted_home<Scalar>(),
            typename chain_type::screw_storage{tilted_axis<Scalar>(static_cast<int>(Is))...},
            typename chain_type::limits_storage{
                (static_cast<void>(Is), fixtures::full_turn_limits<Scalar>())...});
    }(std::make_index_sequence<static_cast<std::size_t>(N)>{});
}

/// A class template rather than an alias: an alias that ignores its parameter
/// leaves the expansion below without a pack on some compilers.
template <std::size_t>
struct z_joint
{
    using type = revolute_z;
};

template <typename Scalar, std::size_t... Is>
static_chain<Scalar, typename z_joint<Is>::type...> static_z_chain(std::index_sequence<Is...>)
{
    using chain_type = static_chain<Scalar, typename z_joint<Is>::type...>;
    return unwrap(chain_type::make(lifted_home<Scalar>(),
        {screw_axis<Scalar>::revolute(vector3<Scalar>::UnitZ(),
            vector3<Scalar>(Scalar(0.4) * Scalar(Is), Scalar(0.1) * Scalar(Is % 3), 0))...},
        {(static_cast<void>(Is), fixtures::full_turn_limits<Scalar>())...}), "static_z_chain");
}

template <typename Scalar>
Eigen::VectorX<Scalar> spread_angles(int joints)
{
    return Eigen::VectorX<Scalar>::LinSpaced(joints, Scalar(-1.3), Scalar(1.1));
}

template <typename Scalar>
Scalar drift(const se3<Scalar>& pose)
{
    return std::abs(pose.rotation().quaternion_ref().squaredNorm() - Scalar(1));
}

template <typename Scalar>
Scalar drift(const pose_matrix<Scalar>& pose)
{
    return (pose.R.transpose() * pose.R - matrix3<Scalar>::Identity()).cwiseAbs().maxCoeff();
}

template <typename Fk>
float worst_drift(const Fk& fk)
{
    float worst = drift(fk.end_effector);
    for (const auto& pose : fk.intermediates)
    {
        worst = std::max(worst, drift(pose));
    }
    return worst;
}

}

#endif
