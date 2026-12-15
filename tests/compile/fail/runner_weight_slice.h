#ifndef HPP_GUARD_CARTAN_TESTS_COMPILE_RUNNER_WEIGHT_SLICE_H
#define HPP_GUARD_CARTAN_TESTS_COMPILE_RUNNER_WEIGHT_SLICE_H

// The weighted calls shared by the runner rejections and their control, so they
// differ only in the policies and a rejection is attributable to those.

#include "restart_wrapper_weight_slice.h"

#include "cartan/serial/ik/basic_ik_runner.h"
#include "cartan/serial/ik/solver/exhaustive_ik_runner.h"

namespace cartan::compile_gate
{

inline cartan::error_weight<double> position_weight()
{
    cartan::error_weight<double> weight;
    weight.weights << 0.1, 0.1, 0.1, 1.0, 1.0, 1.0;
    return weight;
}

template <typename Runner>
int setup_runner_with_weight(Runner& runner)
{
    const auto chain = make_planar_2r();
    const auto q0    = cartan::joint_state<double, 2>::position_type::Zero().eval();
    runner.setup(chain, cartan::se3<double>::identity(), q0, {}, {}, position_weight());
    return 0;
}

template <typename Runner>
int enumerate_with_weight(Runner& runner)
{
    const auto chain = make_planar_2r();
    const auto seed  = cartan::joint_state<double, 2>::position_type::Zero().eval();
    runner.solve(chain, cartan::se3<double>::identity(), seed, {}, {}, position_weight());
    return 0;
}

}

#endif
