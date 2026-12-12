/// @file iterative_tolerance_refusal_test.cpp
/// @brief The runner refuses a NaN, infinite or negative convergence tolerance
///        at setup, reports the refusal under its own failure reason, and
///        reports a solve policy's own refused option the same way.
///
/// Measured before the refusal existed, on this fixture: an infinite pair of
/// tolerances made every pose pass the strict-less-than convergence test, so the
/// solve reported success at the seed with a pose error of 2.45; a NaN and a
/// negative tolerance can never be passed, so both solves ran out their budget
/// and were reported as diverged (float) or iteration_limit (double). Zero stays
/// legal: it never converges and runs until a budget or a stall ends the solve.

#include "../support/kinematics_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/solver/dls.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/basic_ik_runner.h>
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
using runner_t = spp::basic_ik_runner<spp::lm<chain_t<S>>>;

template <typename S>
using position_t = Eigen::Vector<S, 6>;

template <typename S>
spp::se3<S> distant_target(const chain_t<S>& chain)
{
    position_t<S> q_known;
    q_known << S(2.5), S(-1.8), S(1.2), S(-2.0), S(1.5), S(-1.0);
    return spp::testing::fk_at(chain, q_known).end_effector;
}

template <typename S>
spp::convergence_criteria<S> tolerances(S position, S orientation)
{
    return {.position_tol = position,
            .orientation_tol = orientation,
            .max_iterations_per_attempt = 50,
            .max_total_work_units = 50};
}

template <typename S>
void expect_refused(const spp::convergence_criteria<S>& criteria,
    spp::ik_status status, spp::ik_failure reason)
{
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    runner_t<S> runner;
    runner.setup(chain, distant_target(chain), position_t<S>::Zero(), criteria);
    CHECK(runner.status() == status);

    const auto result = runner.solve();
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().reason == reason);
    CHECK(runner.iterations() == 0);
}

template <typename... Policies>
void expect_policy_refusal_reported(spp::basic_ik_runner<Policies...> runner, spp::ik_status status, spp::ik_failure reason)
{
    using S = typename spp::basic_ik_runner<Policies...>::scalar_type;
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    runner.setup(chain, distant_target(chain), position_t<S>::Zero(), tolerances(S(1e-4), S(1e-4)));

    const auto result = runner.solve();
    REQUIRE_FALSE(result.has_value());
    CHECK(runner.status() == status);
    CHECK(result.error().reason == reason);
}

}

TEMPLATE_TEST_CASE("an infinite tolerance is refused rather than met by every pose",
    "[ik][runner][tolerance]", float, double)
{
    using S = TestType;
    constexpr S inf = std::numeric_limits<S>::infinity();
    expect_refused(tolerances(inf, inf), spp::ik_status::non_finite_input,
        spp::ik_failure::non_finite_input);
    expect_refused(tolerances(inf, S(1e-4)), spp::ik_status::non_finite_input,
        spp::ik_failure::non_finite_input);
}

TEMPLATE_TEST_CASE("a NaN tolerance is refused as a non-finite input",
    "[ik][runner][tolerance]", float, double)
{
    using S = TestType;
    constexpr S nan = std::numeric_limits<S>::quiet_NaN();
    expect_refused(tolerances(nan, S(1e-4)), spp::ik_status::non_finite_input,
        spp::ik_failure::non_finite_input);
    expect_refused(tolerances(S(1e-4), nan), spp::ik_status::non_finite_input,
        spp::ik_failure::non_finite_input);
}

TEMPLATE_TEST_CASE("a negative tolerance is refused as an invalid tolerance",
    "[ik][runner][tolerance]", float, double)
{
    using S = TestType;
    expect_refused(tolerances(S(-1e-6), S(1e-4)), spp::ik_status::invalid_tolerance,
        spp::ik_failure::invalid_tolerance);
    expect_refused(tolerances(S(1e-4), S(-1e-6)), spp::ik_status::invalid_tolerance,
        spp::ik_failure::invalid_tolerance);
}

// The finiteness test runs before the sign test, so a set holding both defects
// names the non-finite one.
TEMPLATE_TEST_CASE("a NaN beside a negative tolerance is reported as non-finite",
    "[ik][runner][tolerance]", float, double)
{
    using S = TestType;
    constexpr S nan = std::numeric_limits<S>::quiet_NaN();
    expect_refused(tolerances(nan, S(-1)), spp::ik_status::non_finite_input,
        spp::ik_failure::non_finite_input);
    expect_refused(tolerances(S(-1), nan), spp::ik_status::non_finite_input,
        spp::ik_failure::non_finite_input);
}

TEMPLATE_TEST_CASE("a zero tolerance is accepted and never reports convergence",
    "[ik][runner][tolerance]", float, double)
{
    using S = TestType;
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    runner_t<S> runner;
    runner.setup(chain, distant_target(chain), position_t<S>::Zero(), tolerances(S(0), S(0)));
    CHECK(runner.status() == spp::ik_status::running);

    runner.step();
    CHECK(runner.iterations() > 0);

    const auto result = runner.solve();
    REQUIRE_FALSE(result.has_value());
    CHECK(result.error().reason != spp::ik_failure::invalid_tolerance);
    CHECK(result.error().reason != spp::ik_failure::non_finite_input);
}

TEMPLATE_TEST_CASE("default tolerances are accepted and a reachable target converges",
    "[ik][runner][tolerance]", float, double)
{
    using S = TestType;
    const auto chain = spp::fixtures::make_ur3e_chain<S>();
    position_t<S> q_near;
    q_near << S(0.2), S(-0.3), S(0.4), S(-0.2), S(0.3), S(0.1);
    const auto target = spp::testing::fk_at(chain, q_near).end_effector;

    runner_t<S> runner;
    runner.setup(chain, target, position_t<S>::Zero(), spp::convergence_criteria<S>{});
    CHECK(runner.status() == spp::ik_status::running);

    const auto result = runner.solve();
    REQUIRE(result.has_value());
    CHECK(runner.status() == spp::ik_status::converged);
}

TEMPLATE_TEST_CASE("the runner reports a policy's refused option rather than a spent budget", "[ik][runner][tolerance]",
    spp::dls<chain_t<double>>, spp::lm<chain_t<double>>, spp::newton_raphson<chain_t<double>>,
    spp::lbfgsb<chain_t<double>>, spp::projected_lm<chain_t<double>>)
{
    typename TestType::options negative{};
    negative.stall_threshold = -1.0;
    typename TestType::options non_finite{};
    non_finite.divergence_factor = std::numeric_limits<double>::quiet_NaN();

    expect_policy_refusal_reported(spp::basic_ik_runner<TestType>(TestType(negative)),
        spp::ik_status::invalid_tolerance, spp::ik_failure::invalid_tolerance);
    expect_policy_refusal_reported(spp::basic_ik_runner<TestType>(TestType(non_finite)),
        spp::ik_status::non_finite_input, spp::ik_failure::non_finite_input);
}

TEMPLATE_TEST_CASE("a race reports a misconfigured policy's refusal rather than a spent budget", "[ik][runner][tolerance]", float, double)
{
    using S = TestType;
    using dls_t = spp::dls<chain_t<S>>;
    typename dls_t::options options{};
    options.singularity_threshold = std::numeric_limits<S>::quiet_NaN();
    options.lambda_max = std::numeric_limits<S>::quiet_NaN();

    expect_policy_refusal_reported(spp::basic_ik_runner<spp::lm<chain_t<S>>, dls_t>(spp::lm<chain_t<S>>{}, dls_t(options)),
        spp::ik_status::non_finite_input, spp::ik_failure::non_finite_input);
}
