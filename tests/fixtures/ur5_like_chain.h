#ifndef HPP_GUARD_CARTAN_TESTS_FIXTURES_UR5_LIKE_CHAIN_H
#define HPP_GUARD_CARTAN_TESTS_FIXTURES_UR5_LIKE_CHAIN_H

#include "../support/joint_limits_helpers.h"

#include <cartan/types.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>

#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/joint_limits.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <array>
#include <numbers>

namespace cartan::fixtures
{

/// A six-joint arm with the link lengths of a UR5 and a simplified home pose.
template <typename Scalar>
cartan::kinematic_chain<Scalar, 6> make_ur5_like_chain(const std::array<cartan::joint_limits<Scalar>, 6>& limits)
{
    using vec3 = cartan::vector3<Scalar>;
    using axis = cartan::screw_axis<Scalar>;

    const Scalar zero{0};
    const Scalar one{1};
    const vec3 y(zero, one, zero);
    const vec3 z(zero, zero, one);

    const cartan::se3<Scalar> home(cartan::so3<Scalar>::identity(), vec3(Scalar(0.817), Scalar(0.191), Scalar(-0.006)));
    return cartan::kinematic_chain<Scalar, 6>(
        home,
        {axis::revolute(z, vec3(zero, zero, zero)),
         axis::revolute(y, vec3(zero, zero, Scalar(0.089))),
         axis::revolute(y, vec3(Scalar(0.425), zero, Scalar(0.089))),
         axis::revolute(y, vec3(Scalar(0.817), zero, Scalar(0.089))),
         axis::revolute(-z, vec3(Scalar(0.817), Scalar(0.109), zero)),
         axis::revolute(y, vec3(Scalar(0.817), zero, Scalar(-0.006)))},
        limits);
}

/// Every joint bounded one full turn either way.
template <typename Scalar>
cartan::kinematic_chain<Scalar, 6> make_ur5_like_chain()
{
    const Scalar full_turn = 2 * std::numbers::pi_v<Scalar>;
    const auto limit       = cartan::testing::limits(-full_turn, full_turn);
    return make_ur5_like_chain<Scalar>({limit, limit, limit, limit, limit, limit});
}

}

#endif
