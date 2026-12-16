/// @file joint_distance_test.cpp
/// @brief Which joints wrap, what the distance between two configurations is,
///        and that the runner returns the configuration its metric describes.

#include "../support/scripted_policy.h"
#include "../support/expected_helpers.h"
#include "../support/joint_limits_helpers.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/basic_ik_runner.h>

#include <cartan/serial/ik/detail/joint_distance.h>

#include <cartan/types.h>

#include <cartan/lie/se3.h>

#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <cmath>
#include <limits>
#include <vector>
#include <numbers>

using Catch::Matchers::WithinAbs;

namespace
{

constexpr double pi  = std::numbers::pi;
constexpr double inf = std::numeric_limits<double>::infinity();

using axis       = cartan::screw_axis<double>;
using chain_1r   = cartan::kinematic_chain<double, 1>;
using policy_t   = cartan::testing::scripted_policy<chain_1r>;
using chain_dyn  = cartan::kinematic_chain<double, cartan::dynamic>;
using position_1 = Eigen::Vector<double, 1>;

axis revolute()
{
    return axis::revolute({0, 0, 1}, {1, 0, 0});
}

axis prismatic()
{
    return axis::prismatic({0, 0, 1});
}

axis helical()
{
    return cartan::testing::unwrap(axis::from_vector(cartan::vector6<double>(0, 0, 1, 0, 0, 0.1)), "helical");
}

chain_1r one_joint(const axis& joint, double lower, double upper)
{
    return chain_1r(cartan::se3<double>::identity(), {joint}, {cartan::testing::limits(lower, upper)});
}

chain_dyn unbounded(const std::vector<axis>& joints)
{
    return chain_dyn(cartan::se3<double>::identity(), joints, std::vector(joints.size(), cartan::testing::limits(-inf, inf)));
}

double distance(const chain_1r& chain, double q, double reference)
{
    return cartan::detail::joint_distance(chain, position_1(q), position_1(reference), 1.0);
}

policy_t::attempt_type converged_at(double angle, double residual)
{
    return {.status = cartan::ik_status::converged, .position = position_1(angle), .residual = residual, .units = 1};
}

policy_t::attempt_type across_the_seam()
{
    return converged_at(-3.1, 1e-9);
}

policy_t::attempt_type same_side()
{
    return converged_at(2.5, 1e-8);
}

template <typename Runner>
cartan::ik_result<double, 1> solve_from_3_1(Runner runner, cartan::ik_objective objective)
{
    const auto chain = one_joint(revolute(), -inf, inf);
    runner.setup(chain, cartan::se3<double>::identity(), position_1(3.1), {.max_total_work_units = 2}, {.objective = objective});
    const auto result = runner.solve();
    REQUIRE(result.has_value());
    return *result;
}

}

TEST_CASE("Only an unbounded zero-pitch revolute joint wraps", "[ik][wrap]")
{
    const auto wraps = [](const chain_1r& chain, int joint) { return cartan::detail::wraps(chain, joint, cartan::detail::frame_reach(chain)); };
    CHECK(wraps(one_joint(revolute(), -inf, inf), 0));
    CHECK_FALSE(wraps(one_joint(revolute(), -3 * pi, 3 * pi), 0));
    CHECK_FALSE(wraps(one_joint(revolute(), -1.0, inf), 0));
    CHECK_FALSE(wraps(one_joint(revolute(), -inf, 1.0), 0));
    CHECK_FALSE(wraps(one_joint(helical(), -inf, inf), 0));
    CHECK_FALSE(wraps(one_joint(prismatic(), -inf, inf), 0));
}

TEST_CASE("nearest_turn moves the wrapping joints alone, by whole turns", "[ik][wrap]")
{
    const auto chain = unbounded({revolute(), helical(), prismatic(), revolute()});
    const Eigen::Vector4d q(-9.0, 9.0, 9.0, 40.0);
    const Eigen::Vector4d reference(3.1, 0.0, 0.0, -2.0);

    const Eigen::VectorXd moved = cartan::detail::nearest_turn(chain, q, reference);
    CHECK_THAT(moved(0), WithinAbs(-9.0 + 4 * pi, 1e-12));
    CHECK(moved(1) == 9.0);
    CHECK(moved(2) == 9.0);
    CHECK_THAT(moved(3), WithinAbs(40.0 - 14 * pi, 1e-12));
}

TEST_CASE("The distance goes the short way round a wrapping joint and no other", "[ik][wrap]")
{
    CHECK_THAT(distance(one_joint(revolute(), -inf, inf), -3.1, 3.1), WithinAbs(2 * pi - 6.2, 1e-12));
    CHECK_THAT(distance(one_joint(revolute(), -inf, inf), 3.1 - 5 * pi, 3.1), WithinAbs(pi, 1e-12));
    CHECK_THAT(distance(one_joint(revolute(), -3 * pi, 3 * pi), -3.1, 3.1), WithinAbs(6.2, 1e-12));
    CHECK_THAT(distance(one_joint(revolute(), -4.0, inf), -3.1, 3.1), WithinAbs(6.2, 1e-12));
    CHECK_THAT(distance(one_joint(helical(), -inf, inf), -3.1, 3.1), WithinAbs(6.2, 1e-12));
}

TEST_CASE("The length divides prismatic displacement on a mixed chain only", "[ik][wrap]")
{
    const Eigen::Vector2d q(0.3, 0.4);
    const Eigen::Vector2d origin(0.0, 0.0);
    const auto at_length = [&](const chain_dyn& chain, double length) { return cartan::detail::joint_distance(chain, q, origin, length); };

    CHECK_THAT(at_length(unbounded({revolute(), prismatic()}), 0.1), WithinAbs(std::hypot(0.3, 4.0), 1e-12));
    CHECK_THAT(at_length(unbounded({helical(), prismatic()}), 10.0), WithinAbs(std::hypot(0.3, 0.04), 1e-12));
    CHECK_THAT(at_length(unbounded({prismatic(), prismatic()}), 0.1), WithinAbs(0.5, 1e-12));
    CHECK_THAT(at_length(unbounded({revolute(), revolute()}), 0.1), WithinAbs(0.5, 1e-12));
}

TEST_CASE("min_joint_distance selects and returns the turn nearest the seed", "[ik][selection][wrap]")
{
    const auto check = [](const cartan::ik_result<double, 1>& result)
    {
        CHECK_THAT(result.solution.position(0), WithinAbs(-3.1 + 2 * pi, 1e-12));
        REQUIRE(result.selection_metric.has_value());
        CHECK_THAT(*result.selection_metric, WithinAbs(std::abs(result.solution.position(0) - 3.1), 1e-12));
        CHECK(result.final_error_norm == 1e-9);
    };
    const auto objective = cartan::ik_objective::min_joint_distance;

    SECTION("one policy, two starts")
    {
        check(solve_from_3_1(cartan::basic_ik_runner{policy_t({across_the_seam(), same_side()})}, objective));
        check(solve_from_3_1(cartan::basic_ik_runner{policy_t({same_side(), across_the_seam()})}, objective));
    }
    SECTION("a race")
    {
        check(solve_from_3_1(cartan::basic_ik_runner{policy_t({across_the_seam()}), policy_t({same_side()})}, objective));
        check(solve_from_3_1(cartan::basic_ik_runner{policy_t({same_side()}), policy_t({across_the_seam()})}, objective));
    }
}

TEST_CASE("every other objective returns the solver's own angle", "[ik][selection][wrap]")
{
    const auto objective = GENERATE(cartan::ik_objective::speed, cartan::ik_objective::min_error_norm,
        cartan::ik_objective::max_manipulability, cartan::ik_objective::max_isotropy);
    CAPTURE(static_cast<int>(objective));

    const auto single = solve_from_3_1(cartan::basic_ik_runner{policy_t({across_the_seam(), same_side()})}, objective);
    CHECK(single.solution.position(0) == -3.1);
    const auto raced = solve_from_3_1(cartan::basic_ik_runner{policy_t({across_the_seam()}), policy_t({same_side()})}, objective);
    CHECK(raced.solution.position(0) == -3.1);
}
