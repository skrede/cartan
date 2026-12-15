/// @file error_weight_refusal_test.cpp
/// @brief Every weighted setup refuses a NaN or infinite error weight with
///        non_finite_input and a negative one with invalid_tolerance before any
///        attempt, and admits a zero of either sign.

#include "../support/kinematics_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <tuple>
#include <limits>

namespace
{

template <typename S>
using chain_t = cartan::kinematic_chain<S, 6>;

template <typename S>
using position_t = Eigen::Vector<S, 6>;

template <typename S>
using weighted_policies = std::tuple<cartan::newton_raphson<chain_t<S>>, cartan::lbfgsb<chain_t<S>>, cartan::projected_lm<chain_t<S>>,
    cartan::restart_wrapper<chain_t<S>>, cartan::restart_wrapper<chain_t<S>, cartan::newton_raphson<chain_t<S>>>>;

using policies = decltype(std::tuple_cat(weighted_policies<double>{}, weighted_policies<float>{}));

template <typename S>
cartan::se3<S> near_target(const chain_t<S>& chain)
{
    position_t<S> q;
    q << S(0.2), S(-0.3), S(0.4), S(-0.2), S(0.3), S(0.1);
    return cartan::testing::fk_at(chain, q).end_effector;
}

template <typename S>
cartan::error_weight<S> weight_with(int component, S value)
{
    cartan::error_weight<S> weight{};
    weight.weights << S(0.5), S(0.5), S(0.5), S(1), S(1), S(1);
    weight.weights(component) = value;
    return weight;
}

template <typename Policy, typename S>
cartan::step_result<S> first_steps(Policy& policy, const chain_t<S>& chain, const cartan::error_weight<S>& weight)
{
    policy.setup(chain, near_target(chain), position_t<S>::Zero(), cartan::convergence_criteria<S>{}, weight);
    return policy.step(chain, 20);
}

}

TEMPLATE_LIST_TEST_CASE("A NaN or infinite error weight is refused before any attempt", "[ik][weight][refusal]", policies)
{
    using S          = typename TestType::scalar_type;
    const auto chain = cartan::fixtures::make_ur3e_chain<S>();
    for (S value : {std::numeric_limits<S>::quiet_NaN(), std::numeric_limits<S>::infinity(), -std::numeric_limits<S>::infinity()})
    {
        for (int component : {0, 5})
        {
            TestType policy;
            auto stepped = first_steps(policy, chain, weight_with(component, value));
            CHECK(stepped.status == cartan::ik_status::non_finite_input);
            CHECK(stepped.metrics.units_consumed == 0);
        }
    }
}

TEMPLATE_LIST_TEST_CASE("A negative error weight is refused before any attempt", "[ik][weight][refusal]", policies)
{
    using S          = typename TestType::scalar_type;
    const auto chain = cartan::fixtures::make_ur3e_chain<S>();
    for (int component = 0; component < 6; ++component)
    {
        CAPTURE(component);
        TestType policy;
        auto stepped = first_steps(policy, chain, weight_with(component, S(-1)));
        CHECK(stepped.status == cartan::ik_status::invalid_tolerance);
        CHECK(stepped.metrics.units_consumed == 0);
    }
}

TEMPLATE_LIST_TEST_CASE("A NaN beside a negative error weight is reported as non-finite", "[ik][weight][refusal]", policies)
{
    using S          = typename TestType::scalar_type;
    const auto chain = cartan::fixtures::make_ur3e_chain<S>();
    for (int negative : {0, 5})
    {
        auto weight                  = weight_with(negative, S(-1));
        weight.weights(5 - negative) = std::numeric_limits<S>::quiet_NaN();
        TestType policy;
        auto stepped = first_steps(policy, chain, weight);
        CHECK(stepped.status == cartan::ik_status::non_finite_input);
        CHECK(stepped.metrics.units_consumed == 0);
    }
}

TEMPLATE_LIST_TEST_CASE("A zero error weight of either sign is admitted", "[ik][weight][refusal]", policies)
{
    using S                   = typename TestType::scalar_type;
    using weight_t            = cartan::error_weight<S>;
    const auto chain          = cartan::fixtures::make_ur3e_chain<S>();
    const weight_t all_zero   = {cartan::vector6<S>::Zero()};
    const weight_t minus_zero = weight_with(2, -S(0));
    for (const auto& weight : {all_zero, minus_zero})
    {
        TestType policy;
        policy.setup(chain, near_target(chain), position_t<S>::Zero(), cartan::convergence_criteria<S>{}, weight);
        CHECK(policy.step(chain, 0).status == cartan::ik_status::running);
    }
}
