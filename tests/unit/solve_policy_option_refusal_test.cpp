/// @file solve_policy_option_refusal_test.cpp
/// @brief Every native solve policy refuses a NaN, infinite or negative
///        floating-point option or convergence tolerance at setup(), called
///        directly and without a runner in front of it.

#include "../support/kinematics_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <limits>

namespace spp = cartan;

namespace
{

template <typename S>
using chain_t = spp::kinematic_chain<S, 6>;

template <typename S>
using position_t = Eigen::Vector<S, 6>;

template <typename Policy>
spp::step_result<typename Policy::scalar_type> setup_then_step(
    const typename Policy::options& options,
    const spp::convergence_criteria<typename Policy::scalar_type>& criteria = {})
{
    using S = typename Policy::scalar_type;
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    position_t<S> q_near;
    q_near << S(0.2), S(-0.3), S(0.4), S(-0.2), S(0.3), S(0.1);

    Policy policy(options);
    policy.setup(chain, spp::testing::fk_at(chain, q_near).end_effector, position_t<S>::Zero(), criteria);
    return policy.step(chain, 200);
}

template <typename Policy>
void expect_step_refused(const spp::step_result<typename Policy::scalar_type>& stepped, spp::ik_status status)
{
    CHECK(stepped.status == status);
    CHECK(stepped.metrics.units_consumed == 0);
}

template <typename Policy, typename Field>
void expect_option_refused(Field field)
{
    using S = typename Policy::scalar_type;
    const auto with = [field](S value)
    {
        typename Policy::options options{};
        options.*field = value;
        return setup_then_step<Policy>(options);
    };
    for (const S value : {std::numeric_limits<S>::quiet_NaN(), std::numeric_limits<S>::infinity(),
             -std::numeric_limits<S>::infinity()})
    {
        expect_step_refused<Policy>(with(value), spp::ik_status::non_finite_input);
    }
    expect_step_refused<Policy>(with(S(-1)), spp::ik_status::invalid_tolerance);
    CHECK(with(S(0)).metrics.units_consumed > 0);
}

template <typename Policy, typename... Fields>
void expect_options_refused(Fields... fields)
{
    (expect_option_refused<Policy>(fields), ...);
}

}

TEMPLATE_TEST_CASE("dls refuses a non-finite or negative option at setup", "[ik][policy][tolerance]", float, double)
{
    using policy = spp::dls<chain_t<TestType>>;
    using o = typename policy::options;
    expect_options_refused<policy>(&o::singularity_threshold, &o::lambda_max, &o::stall_threshold, &o::divergence_factor);
}

TEMPLATE_TEST_CASE("lm refuses a non-finite or negative option at setup", "[ik][policy][tolerance]", float, double)
{
    using policy = spp::lm<chain_t<TestType>>;
    using o = typename policy::options;
    expect_options_refused<policy>(&o::initial_lambda_factor, &o::stall_threshold, &o::divergence_factor);
}

TEMPLATE_TEST_CASE("newton_raphson refuses a non-finite or negative option at setup", "[ik][policy][tolerance]", float, double)
{
    using policy = spp::newton_raphson<chain_t<TestType>>;
    using o = typename policy::options;
    expect_options_refused<policy>(
        &o::epsilon, &o::line_search_c, &o::line_search_shrink, &o::stall_threshold, &o::divergence_factor);
}

TEMPLATE_TEST_CASE("lbfgsb refuses a non-finite or negative option at setup", "[ik][policy][tolerance]", float, double)
{
    using policy = spp::lbfgsb<chain_t<TestType>>;
    using o = typename policy::options;
    expect_options_refused<policy>(&o::line_search_c, &o::line_search_shrink, &o::stall_threshold, &o::divergence_factor);
}

TEMPLATE_TEST_CASE("projected_lm refuses a non-finite or negative option at setup", "[ik][policy][tolerance]", float, double)
{
    using policy = spp::projected_lm<chain_t<TestType>>;
    using o = typename policy::options;
    expect_options_refused<policy>(
        &o::initial_lambda_factor, &o::stall_threshold, &o::divergence_factor, &o::trust_region_radius);
}

TEST_CASE("dls with a NaN damping threshold and ceiling is refused rather than run undamped", "[ik][policy][tolerance]")
{
    using policy = spp::dls<chain_t<double>>;
    policy::options options{};
    options.singularity_threshold = std::numeric_limits<double>::quiet_NaN();
    options.lambda_max = std::numeric_limits<double>::quiet_NaN();
    expect_step_refused<policy>(setup_then_step<policy>(options), spp::ik_status::non_finite_input);
}

TEMPLATE_TEST_CASE("each policy refuses an unusable tolerance and accepts its defaults at setup", "[ik][policy][tolerance]",
    spp::dls<chain_t<double>>, spp::lm<chain_t<double>>, spp::newton_raphson<chain_t<double>>,
    spp::lbfgsb<chain_t<double>>, spp::projected_lm<chain_t<double>>)
{
    using policy = TestType;
    constexpr double inf = std::numeric_limits<double>::infinity();
    expect_step_refused<policy>(
        setup_then_step<policy>({}, {.position_tol = inf, .orientation_tol = inf}), spp::ik_status::non_finite_input);
    expect_step_refused<policy>(setup_then_step<policy>({}, {.position_tol = -1e-6}), spp::ik_status::invalid_tolerance);

    const auto defaults = setup_then_step<policy>({});
    CHECK(defaults.status == spp::ik_status::converged);
    CHECK(defaults.metrics.units_consumed > 0);
}
