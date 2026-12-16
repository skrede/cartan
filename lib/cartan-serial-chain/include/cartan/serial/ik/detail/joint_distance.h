#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_JOINT_DISTANCE_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_JOINT_DISTANCE_H

/// Distance between two configurations, in the topology and the units the chain declares.

#include "cartan/serial/ik/detail/limit_enforcement.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <cmath>
#include <cstddef>
#include <numbers>

namespace cartan::detail
{

template <chain Chain>
using configuration = typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type;

template <chain Chain>
bool mixes_revolute_and_prismatic(const Chain& chain)
{
    bool revolute = false;
    bool prismatic = false;
    for (int i = 0; i < chain.num_joints(); ++i)
    {
        (chain.axis(i).is_revolute() ? revolute : prismatic) = true;
    }
    return revolute && prismatic;
}

/// A joint with a finite bound does not wrap even where it spans several turns:
/// a full turn there is a motion the joint has to make. The reach is the chain's
/// frame_reach, passed in so that a loop over the joints measures it once.
template <chain Chain>
bool wraps(const Chain& chain, int joint, typename Chain::scalar_type reach)
{
    const auto& limit = chain.limits()[static_cast<std::size_t>(joint)];
    return std::isinf(limit.position_min()) && std::isinf(limit.position_max())
        && is_zero_pitch_revolute(chain.axis(joint), reach);
}

/// The configuration of the same pose whose wrapping joints are all within half
/// a turn of the reference.
template <chain Chain>
configuration<Chain> nearest_turn(
    const Chain& chain,
    configuration<Chain> q,
    const configuration<Chain>& reference)
{
    using scalar = typename Chain::scalar_type;

    constexpr scalar full_turn = scalar(2) * std::numbers::pi_v<scalar>;
    const scalar reach         = frame_reach(chain);
    for (int i = 0; i < chain.num_joints(); ++i)
    {
        if (wraps(chain, i, reach))
        {
            q(i) += full_turn * std::round((reference(i) - q(i)) / full_turn);
        }
    }
    return q;
}

/// What a displacement of one joint is divided by before it is summed with the
/// others: the length on the prismatic joints of a chain that also has revolute
/// ones, and one everywhere else.
template <chain Chain>
typename Chain::scalar_type displacement_divisor(
    const Chain& chain,
    int joint,
    typename Chain::scalar_type length)
{
    const bool scaled = !chain.axis(joint).is_revolute() && mixes_revolute_and_prismatic(chain);
    return scaled ? length : typename Chain::scalar_type(1);
}

template <chain Chain>
typename Chain::scalar_type joint_distance(
    const Chain& chain,
    const configuration<Chain>& q,
    const configuration<Chain>& reference,
    typename Chain::scalar_type length)
{
    configuration<Chain> displacement = nearest_turn(chain, q, reference) - reference;
    for (int i = 0; i < chain.num_joints(); ++i)
    {
        displacement(i) /= displacement_divisor(chain, i, length);
    }
    return displacement.norm();
}

}

#endif
