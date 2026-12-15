/// @file composite_tolerance_refusal_test.cpp
/// @brief The restart wrapper and the exhaustive runner refuse a NaN, infinite
///        or negative tolerance before running any attempt.
///
/// Measured before the refusal existed: the wrapper handed bad criteria to its
/// inner policy and ran whatever that policy made of them, so one that did not
/// check its tolerances converged or ran its budget; the exhaustive runner ran
/// every restart under refused criteria and returned no solutions and no failure,
/// and a NaN dedup tolerance kept every candidate as distinct.

#include "../support/kinematics_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>

#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/exhaustive_ik_runner.h>

#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/serial/ik/wrapper/restart_wrapper.h>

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

// A caller's own policy that ignores the tolerances it is given, so only the
// wrapper's own check can refuse them.
template <typename Base>
struct criteria_blind : Base
{
    using S = typename Base::scalar_type;

    void setup(const typename Base::chain_type& chain, const spp::se3<S>& target, const position_t<S>& q0, const spp::convergence_criteria<S>&)
    {
        Base::setup(chain, target, q0, spp::convergence_criteria<S>{});
    }

    void setup(const typename Base::chain_type& chain, const spp::se3<S>& target, const position_t<S>& q0, const spp::convergence_criteria<S>&, const spp::error_weight<S>& weight)
        requires spp::detail::weighted_setup_policy<Base, typename Base::chain_type>
    {
        Base::setup(chain, target, q0, spp::convergence_criteria<S>{}, weight);
    }
};

template <typename S>
spp::se3<S> near_target(const chain_t<S>& chain)
{
    position_t<S> q_near;
    q_near << S(0.2), S(-0.3), S(0.4), S(-0.2), S(0.3), S(0.1);
    return spp::testing::fk_at(chain, q_near).end_effector;
}

template <typename S>
spp::convergence_criteria<S> tolerances(S position, S orientation)
{
    return {.position_tol = position, .orientation_tol = orientation};
}

template <typename Wrapper, typename... Weight>
void expect_wrapper_refused(Wrapper wrapper, const spp::convergence_criteria<typename Wrapper::scalar_type>& criteria, spp::ik_status status, const Weight&... weight)
{
    using S          = typename Wrapper::scalar_type;
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    wrapper.setup(chain, near_target(chain), position_t<S>::Zero(), criteria, weight...);
    CHECK(wrapper.status() == status);

    const auto stepped = wrapper.step(chain, 200);
    CHECK(stepped.status == status);
    CHECK(stepped.metrics.units_consumed == 0);
    CHECK(wrapper.restarts() == 0);
    CHECK(wrapper.iterations() == 0);
}

template <typename Wrapper, typename... Weight>
void expect_wrapper_refuses_each(const Weight&... weight)
{
    using S         = typename Wrapper::scalar_type;
    constexpr S inf = std::numeric_limits<S>::infinity();
    constexpr S nan = std::numeric_limits<S>::quiet_NaN();
    expect_wrapper_refused(Wrapper{}, tolerances(inf, inf), spp::ik_status::non_finite_input, weight...);
    expect_wrapper_refused(Wrapper{}, tolerances(nan, S(1e-4)), spp::ik_status::non_finite_input, weight...);
    expect_wrapper_refused(Wrapper{}, tolerances(S(-1e-6), S(1e-4)), spp::ik_status::invalid_tolerance, weight...);
}

template <typename S>
using exhaustive_t = spp::exhaustive_ik_runner<chain_t<S>, spp::lm<chain_t<S>>>;

template <typename S>
spp::exhaustive_result<S, 6> enumerate(const spp::convergence_criteria<S>& criteria, S dedup_tolerance)
{
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    spp::exhaustive_options<S> options{};
    options.max_restarts    = 4;
    options.dedup_tolerance = dedup_tolerance;
    return exhaustive_t<S>{}.solve(chain, near_target(chain), position_t<S>::Zero(), criteria, options);
}

template <typename S>
void expect_enumeration_refused(const spp::convergence_criteria<S>& criteria, S dedup_tolerance, spp::ik_failure reason)
{
    const auto result = enumerate(criteria, dedup_tolerance);
    REQUIRE(result.failure.has_value());
    CHECK(*result.failure == reason);
    CHECK(result.restarts_attempted == 0);
    CHECK(result.solutions.empty());
}

}

TEMPLATE_TEST_CASE("the restart wrapper refuses a tolerance its inner policy would accept", "[ik][restart][tolerance]", float, double)
{
    using S = TestType;
    expect_wrapper_refuses_each<spp::restart_wrapper<chain_t<S>, criteria_blind<spp::lm<chain_t<S>>>>>();
    expect_wrapper_refuses_each<spp::restart_wrapper<chain_t<S>, criteria_blind<spp::projected_lm<chain_t<S>>>>>(spp::error_weight<S>{});
}

TEMPLATE_TEST_CASE("the restart wrapper over a native policy refuses a bad tolerance without an attempt", "[ik][restart][tolerance]", float, double)
{
    using S = TestType;
    expect_wrapper_refuses_each<spp::restart_wrapper<chain_t<S>, spp::lm<chain_t<S>>>>();
    expect_wrapper_refuses_each<spp::restart_wrapper<chain_t<S>>>(spp::error_weight<S>{});
}

TEMPLATE_TEST_CASE("a reused restart wrapper does not report a stale tolerance refusal", "[ik][restart][tolerance]", float, double)
{
    using S          = TestType;
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    spp::restart_wrapper<chain_t<S>, criteria_blind<spp::lm<chain_t<S>>>> wrapper;
    wrapper.setup(chain, near_target(chain), position_t<S>::Zero(), tolerances(S(-1), S(-1)));
    CHECK(wrapper.step(chain, 1).status == spp::ik_status::invalid_tolerance);

    wrapper.setup(chain, near_target(chain), position_t<S>::Zero(), spp::convergence_criteria<S>{});
    const auto stepped = wrapper.step(chain, 1);
    CHECK_FALSE(spp::detail::is_setup_failure(stepped.status));
    CHECK(stepped.metrics.units_consumed > 0);
}

TEMPLATE_TEST_CASE("the restart wrapper reports its inner policy's refused option and restarts nothing", "[ik][restart][tolerance]", float, double)
{
    using S     = TestType;
    using dls_t = spp::dls<chain_t<S>>;
    typename dls_t::options options{};
    options.lambda_max = std::numeric_limits<S>::quiet_NaN();
    expect_wrapper_refused(spp::restart_wrapper<chain_t<S>, dls_t>(dls_t(options)), spp::convergence_criteria<S>{}, spp::ik_status::non_finite_input);
}

TEMPLATE_TEST_CASE("the exhaustive runner refuses bad criteria before its first restart", "[ik][exhaustive][tolerance]", float, double)
{
    using S         = TestType;
    constexpr S nan = std::numeric_limits<S>::quiet_NaN();
    expect_enumeration_refused(tolerances(nan, S(1e-6)), S(1e-3), spp::ik_failure::non_finite_input);
    expect_enumeration_refused(tolerances(S(1e-6), S(-1e-6)), S(1e-3), spp::ik_failure::invalid_tolerance);
}

TEMPLATE_TEST_CASE("the exhaustive runner refuses a NaN, infinite or negative dedup tolerance", "[ik][exhaustive][tolerance]", float, double)
{
    using S = TestType;
    const spp::convergence_criteria<S> criteria{};
    expect_enumeration_refused(criteria, std::numeric_limits<S>::quiet_NaN(), spp::ik_failure::non_finite_input);
    expect_enumeration_refused(criteria, std::numeric_limits<S>::infinity(), spp::ik_failure::non_finite_input);
    expect_enumeration_refused(criteria, S(-1e-3), spp::ik_failure::invalid_tolerance);
}

TEMPLATE_TEST_CASE("the exhaustive runner accepts a zero dedup tolerance and runs", "[ik][exhaustive][tolerance]", float, double)
{
    using S           = TestType;
    const auto result = enumerate(spp::convergence_criteria<S>{}, S(0));
    CHECK_FALSE(result.failure.has_value());
    CHECK(result.restarts_attempted == 4);
    CHECK_FALSE(result.solutions.empty());
}
