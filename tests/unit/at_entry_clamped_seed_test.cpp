/// @file at_entry_clamped_seed_test.cpp
/// @brief A seed outside the box by more than the feasibility tolerance, whose
///        clamped value already meets the target, converges at the first step
///        after one unit rather than being reported as a joint-limit failure.

#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lbfgsb.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>
#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <tuple>
#include <type_traits>

namespace
{

template <typename S>
using chain_t = cartan::kinematic_chain<S, 6>;

template <typename S>
using position_t = Eigen::Vector<S, 6>;

template <typename S>
using clamping_policies = std::tuple<cartan::newton_raphson<chain_t<S>>, cartan::lbfgsb<chain_t<S>>, cartan::projected_lm<chain_t<S>>>;

using policies = decltype(std::tuple_cat(clamping_policies<double>{}, clamping_policies<float>{}));

// Past the square-root-epsilon feasibility tolerance, so the seed has no in-box
// representative, yet far enough inside the convergence tolerance that the
// clamped seed meets the target as well.
template <typename S>
constexpr S outside_offset = std::is_same_v<S, float> ? S(5e-4) : S(1e-7);

template <typename S>
constexpr S tolerance = std::is_same_v<S, float> ? S(1e-3) : S(1e-6);

template <typename S>
chain_t<S> narrowed_chain()
{
    auto base   = cartan::fixtures::make_ur3e_chain<S>();
    auto limits = base.limits();
    limits[2]   = cartan::testing::limits(S(-1), S(1));
    return chain_t<S>(base.home(), base.axes(), limits);
}

template <typename S>
position_t<S> barely_outside_q()
{
    position_t<S> q;
    q << S(0.2), S(-0.3), S(1) + outside_offset<S>, S(-0.2), S(0.3), S(0.1);
    return q;
}

template <typename S>
cartan::convergence_criteria<S> criteria()
{
    return {.position_tol = tolerance<S>, .orientation_tol = tolerance<S>, .max_iterations_per_attempt = 200, .max_total_work_units = 100};
}

template <typename S>
cartan::se3<S> pose_at(const chain_t<S>& chain, const position_t<S>& q)
{
    return cartan::testing::fk_at(chain, q).end_effector;
}

}

TEMPLATE_TEST_CASE("The seed is outside the box by more than the feasibility tolerance", "[ik][at-entry]", double, float)
{
    auto chain = narrowed_chain<TestType>();
    position_t<TestType> q = barely_outside_q<TestType>();
    CHECK_FALSE(cartan::detail::feasible_after_canonicalization(q, chain, cartan::detail::default_feasibility_tol<TestType>()));
}

TEMPLATE_LIST_TEST_CASE("A seed just outside the box whose clamp meets the target converges after one unit", "[ik][at-entry]", policies)
{
    using S    = typename TestType::scalar_type;
    auto chain = narrowed_chain<S>();
    auto seed  = barely_outside_q<S>();
    TestType policy;
    policy.setup(chain, pose_at(chain, seed), seed, criteria<S>());
    auto stepped = policy.step(chain, 1);
    CHECK(stepped.status == cartan::ik_status::converged);
    CHECK(stepped.metrics.units_consumed == 1);
    CHECK(cartan::detail::within_limits(policy.solution(), chain, S(0)));
}

TEMPLATE_LIST_TEST_CASE("Through the runner a seed just outside the box whose clamp meets the target succeeds in one unit", "[ik][at-entry][runner]", policies)
{
    using S    = typename TestType::scalar_type;
    auto chain = narrowed_chain<S>();
    auto seed  = barely_outside_q<S>();
    cartan::basic_ik_runner<TestType> runner;
    runner.setup(chain, pose_at(chain, seed), seed, criteria<S>());
    auto solved = runner.solve();
    REQUIRE(solved.has_value());
    CHECK(runner.iterations() == 1);
    CHECK(cartan::detail::within_limits(solved->solution.position, chain, S(0)));
}
