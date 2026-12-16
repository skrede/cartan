#ifndef HPP_GUARD_CARTAN_TESTS_SUPPORT_RESTART_FIXTURES_H
#define HPP_GUARD_CARTAN_TESTS_SUPPORT_RESTART_FIXTURES_H

#include "scripted_policy.h"
#include "kinematics_helpers.h"
#include "joint_limits_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <vector>
#include <utility>

namespace cartan::testing
{

using ur3e_chain       = cartan::kinematic_chain<double, 6>;
using scripted_wrapper = cartan::restart_wrapper<ur3e_chain, scripted_policy<ur3e_chain>>;

/// Every joint stays within two radians, so a whole turn cannot bring an angle of
/// three radians back inside.
inline ur3e_chain narrowed_ur3e_chain()
{
    const auto base = cartan::fixtures::make_ur3e_chain<double>();
    auto narrowed   = base.limits();
    narrowed.fill(limits(-2.0, 2.0));
    return ur3e_chain(base.home(), base.axes(), narrowed);
}

/// A wrapper over the scripted attempts, stepped `units` times by one unit.
inline scripted_wrapper stepped_wrapper(const ur3e_chain& chain, int units, int max_restarts, std::vector<scripted_attempt<ur3e_chain>> attempts)
{
    scripted_wrapper wrapper({.max_restarts = max_restarts}, scripted_policy<ur3e_chain>(std::move(attempts)));
    wrapper.setup(chain, cartan::se3<double>::identity(), Eigen::Vector<double, 6>::Zero(), {});
    for (int i = 0; i < units; ++i)
    {
        wrapper.step(chain, 1);
    }
    return wrapper;
}

template <typename Scalar, int N>
Scalar residual_at(const cartan::kinematic_chain<Scalar, N>& chain, const cartan::se3<Scalar>& target, const Eigen::Vector<Scalar, N>& q)
{
    return (fk_at(chain, q).end_effector.inverse() * target).log().norm();
}

}

#endif
