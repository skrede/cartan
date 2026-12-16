/// @file helical_wrap_test.cpp
/// @brief A joint with a lead of a few millimeters is never moved by a whole
///        turn: a solution stands where forward kinematics puts the target.

#include "../support/expected_helpers.h"
#include "../support/kinematics_helpers.h"
#include "../support/joint_limits_helpers.h"

#include <cartan/serial/ik/ik_result.h>
#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/basic_ik_runner.h>

#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/exhaustive_ik_runner.h>

#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <cartan/types.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>

#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <cstdint>

namespace
{

template <typename S, std::int32_t Millimeters>
struct lead
{
    using scalar   = S;
    using axis     = cartan::screw_axis<S>;
    using chain    = cartan::kinematic_chain<S, 4>;
    using position = Eigen::Vector<S, 4>;
    using criteria = cartan::convergence_criteria<S>;
    using policy   = cartan::projected_lm<chain>;

    static constexpr S inf       = std::numeric_limits<S>::infinity();
    static constexpr S full_turn = S(2) * std::numbers::pi_v<S>;
    static constexpr S pitch     = S(Millimeters) / S(1000) / full_turn;

    static chain make_chain(S lower)
    {
        const auto screw = cartan::testing::unwrap(axis::from_vector(cartan::vector6<S>(0, 0, 1, 0, 0, pitch)), "helical");
        const auto elbow = cartan::testing::limits(S(-3), S(3));
        return chain(cartan::se3<S>(cartan::so3<S>::identity(), {S(0.7), S(0.1), S(0.2)}),
                     {screw, axis::prismatic({0, 0, 1}), axis::revolute({0, 1, 0}, {0, 0, 0}), axis::revolute({0, 1, 0}, {S(0.4), 0, 0})},
                     {cartan::testing::limits(lower, inf), cartan::testing::limits(S(-0.2), S(0.2)), elbow, elbow});
    }

    static cartan::se3<S> target(const chain& arm)
    {
        return cartan::testing::fk_at(arm, position(S(0.3), S(0.05), S(-0.5), S(0.8))).end_effector;
    }

    static position seed(S angle)
    {
        return position(angle, S(0), S(-0.4), S(0.7));
    }

    static criteria tolerances()
    {
        criteria result{};
        result.position_tol         = S(1e-4);
        result.orientation_tol      = S(1e-3);
        result.max_total_work_units = 2000;
        return result;
    }

    static void check_on_target(const chain& arm, const position& q, S reported)
    {
        const cartan::vector6<S> error = (cartan::testing::fk_at(arm, q).end_effector.inverse() * target(arm)).log();
        INFO("q = " << q.transpose() << ", reported " << reported << ", linear error " << error.template tail<3>().norm());
        CHECK(error.template tail<3>().norm() < tolerances().position_tol);
        CHECK(std::abs(error.norm() - reported) < S(1e-5));
    }
};

}

TEMPLATE_TEST_CASE("Every enumerated solution of a chain with a small lead meets the target", "[ik][wrap]", (lead<float, 2>), (lead<float, 5>), (lead<double, 2>))
{
    using chain      = typename TestType::chain;
    const auto arm   = TestType::make_chain(-TestType::inf);
    const auto found = cartan::exhaustive_ik_runner<chain, typename TestType::policy>{}.solve(arm, TestType::target(arm), TestType::seed(0), TestType::tolerances(), {.max_restarts = 30});

    REQUIRE_FALSE(found.solutions.empty());
    for (const auto& solution : found.solutions)
    {
        TestType::check_on_target(arm, solution.solution.position, solution.final_error_norm);
    }
}

TEMPLATE_TEST_CASE("The solution nearest the seed of a chain with a small lead meets the target", "[ik][wrap]", (lead<float, 2>), (lead<float, 5>), (lead<double, 2>))
{
    using scalar     = typename TestType::scalar;
    const auto arm   = TestType::make_chain(-TestType::inf);
    const auto angle = GENERATE(0.0, 3.1, 6.0);
    cartan::basic_ik_runner<typename TestType::policy> runner;
    runner.setup(arm, TestType::target(arm), TestType::seed(scalar(angle)), TestType::tolerances(), {.objective = cartan::ik_objective::min_joint_distance});
    const auto result = runner.solve();

    REQUIRE(result.has_value());
    TestType::check_on_target(arm, result->solution.position, result->final_error_norm);
}

TEMPLATE_TEST_CASE("A joint with a small lead stays a turn outside its one finite bound", "[ik][wrap]", (lead<float, 2>), (lead<float, 5>), (lead<double, 2>))
{
    using scalar       = typename TestType::scalar;
    const auto arm     = TestType::make_chain(0);
    const auto outside = TestType::seed(scalar(0.3) - TestType::full_turn);
    auto q             = outside;
    cartan::detail::canonicalize_into_limits(q, arm, cartan::detail::default_feasibility_tol<scalar>());

    CHECK(q == outside);
}
