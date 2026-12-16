/// @file zero_pitch_revolute_test.cpp
/// @brief A revolute axis built from a direction and a point wraps wherever the
///        point lies, and one with a lead of 2 mm does not.

#include "../support/placed_chains.h"
#include "../support/expected_helpers.h"

#include "../fixtures/chain_factories.h"
#include "../fixtures/prismatic_chains.h"

#include <cartan/serial/ik/detail/joint_distance.h>
#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <cartan/types.h>

#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <random>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <numbers>

namespace
{

using namespace cartan::testing;

template <typename S>
std::vector<chain_t<S>> robots()
{
    using namespace cartan::fixtures;
    return {unbounded(make_ur3e_chain<S>()), unbounded(make_lbr_med14_chain<S>()), unbounded(make_kr6_sixx_chain<S>())};
}

template <typename S>
std::vector<chain_t<S>> fixture_chains()
{
    using namespace cartan::fixtures;
    return {unbounded(make_3r_planar_chain<S>()), unbounded(make_ur3e_chain<S>()), unbounded(make_lbr_med14_chain<S>()), unbounded(make_kr6_sixx_chain<S>()), unbounded(make_panda_chain<S>()),
            unbounded(make_abb_irb120_chain<S>()), unbounded(make_jaco2_chain<S>()), unbounded(make_fetch_chain<S>()), unbounded(make_baxter_chain<S>()), unbounded(make_kuka_lwr4_chain<S>()),
            unbounded(make_planar_2r_chain<S>()), unbounded(make_planar_2r_static<S>()), unbounded(make_spatial_3r_chain<S>()), unbounded(make_spatial_3r_static<S>()), unbounded(make_abb_irb120_static<S>()),
            unbounded(make_kr6_sixx_static<S>()), unbounded(make_ur3e_chain_dynamic<S>()), unbounded(make_lbr_med14_chain_dynamic<S>()), unbounded(make_cartanbot_chain<S>()), unbounded(make_rppr_signed_chain<S>()),
            unbounded(make_ur3e_chain_extended<S>()), unbounded(make_ur5e_chain_extended<S>()), unbounded(make_ur10_chain_extended<S>()), unbounded(make_ur16_chain_extended<S>()), unbounded(make_iiwa14_chain_extended<S>()),
            unbounded(make_lbr_med14_r820_chain_extended<S>()), unbounded(make_panda_chain_extended<S>()), unbounded(make_lbr_iiwa7_chain_extended<S>()), unbounded(make_kr6_sixx_chain_extended<S>()), unbounded(make_abb_irb120_chain_extended<S>())};
}

template <typename S>
axis_t<S> with_lead(const axis_t<S>& joint, S lead)
{
    cartan::vector6<S> screw = joint.to_vector();
    screw.template tail<3>() += lead / (S(2) * std::numbers::pi_v<S>) * joint.omega();
    return cartan::testing::unwrap(axis_t<S>::from_vector(screw), "with_lead");
}

// The frame reach of such a chain comes from its home pose alone.
template <typename S>
chain_t<S> with_axes_through_origin(const chain_t<S>& robot)
{
    std::vector<axis_t<S>> joints;
    for (const auto& joint : robot.axes())
    {
        joints.push_back(axis_t<S>::revolute(joint.omega(), cartan::vector3<S>::Zero()));
    }
    return unbounded(robot.home(), joints);
}

template <typename S>
std::int32_t unwrapped_joints(const chain_t<S>& chain)
{
    const S reach        = cartan::detail::frame_reach(chain);
    std::int32_t refused = 0;
    for (int i = 0; i < chain.num_joints(); ++i)
    {
        refused += chain.axis(i).is_revolute() && !cartan::detail::wraps(chain, i, reach) ? 1 : 0;
    }
    return refused;
}

template <typename S>
std::int32_t uncanonicalized_joints(const chain_t<S>& chain)
{
    cartan::detail::configuration<chain_t<S>> q = Eigen::VectorX<S>::Constant(chain.num_joints(), S(-1));
    cartan::detail::canonicalize_into_limits(q, with_lower_bound(chain.home(), chain.axes(), S(0)), S(0));
    return static_cast<std::int32_t>((q.array() < S(0)).count());
}

template <typename S, typename Place>
void check_every_joint_wraps(const Place& place)
{
    const auto arms = robots<S>();
    std::mt19937 rng(2);
    std::int32_t not_wrapped       = 0;
    std::int32_t not_canonicalized = 0;
    for (std::size_t i = 0; i < 450; ++i)
    {
        const auto chain = place(arms[i % arms.size()], rng);
        not_wrapped += unwrapped_joints(chain);
        not_canonicalized += uncanonicalized_joints(chain);
    }
    CHECK(not_wrapped == 0);
    CHECK(not_canonicalized == 0);
}

template <typename Place>
std::int32_t wrapped_leads(float lead, const Place& place)
{
    const auto arms = robots<float>();
    std::mt19937 rng(3);
    std::int32_t wrapped = 0;
    for (std::size_t i = 0; i < 450; ++i)
    {
        const auto chain = place(arms[i % arms.size()], rng);
        const auto joint = i / arms.size() % chain.axes().size();
        auto joints      = chain.axes();
        joints[joint]    = with_lead(joints[joint], lead);
        const auto arm   = unbounded(chain.home(), joints);
        wrapped += cartan::detail::wraps(arm, static_cast<int>(joint), cartan::detail::frame_reach(arm)) ? 1 : 0;
    }
    return wrapped;
}

}

TEMPLATE_TEST_CASE("An axis has zero pitch wherever on it the reference point lies", "[ik][wrap]", float, double)
{
    using vector3 = cartan::vector3<TestType>;
    std::mt19937 rng(1);
    std::int32_t refused = 0;
    for (std::int32_t i = 0; i < 4000; ++i)
    {
        const vector3 w     = random_vector<TestType>(rng).normalized();
        const vector3 lever = w.cross(random_vector<TestType>(rng)).normalized();
        const vector3 point = TestType(1000) * (symmetric<TestType>(rng) * lever + symmetric<TestType>(rng) * w);
        refused += cartan::detail::is_zero_pitch_revolute(axis_t<TestType>::revolute(w, point), point.norm()) ? 0 : 1;
    }
    CHECK(refused == 0);
}

TEMPLATE_TEST_CASE("Every joint of a robot placed at a distance wraps", "[ik][wrap]", float, double)
{
    const auto unit     = GENERATE(1.0, 1000.0);
    const auto distance = GENERATE(0.0, 1.0, 100.0, 1000.0);
    CAPTURE(unit, distance);
    check_every_joint_wraps<TestType>([=](const auto& arm, auto& rng) { return placed_at_distance(arm, TestType(unit), TestType(distance), rng); });
}

TEMPLATE_TEST_CASE("Every joint of a robot whose frame lies at its home tool wraps", "[ik][wrap]", float, double)
{
    const auto unit = GENERATE(1.0, 1000.0);
    CAPTURE(unit);
    check_every_joint_wraps<TestType>([=](const auto& arm, auto& rng) { return placed_at_home_tool(arm, TestType(unit), rng); });
}

TEMPLATE_TEST_CASE("Every joint wraps where all axes pass the origin of a frame in millimeters", "[ik][wrap]", float, double)
{
    check_every_joint_wraps<TestType>([](const auto& arm, auto& rng) { return placed_at_distance(with_axes_through_origin(arm), TestType(1000), TestType(0), rng); });
}

TEST_CASE("A lead of 2 mm within 10 m of the base frame does not wrap in float", "[ik][wrap]")
{
    const auto unit     = GENERATE(1.0f, 1000.0f);
    const auto distance = GENERATE(0.0f, 1.0f, 10.0f);
    CAPTURE(unit, distance);
    CHECK(wrapped_leads(0.002f * unit, [=](const auto& arm, auto& rng) { return placed_at_distance(arm, unit, distance, rng); }) == 0);
}

TEST_CASE("A lead of 2 mm does not wrap in float where the frame lies at the home tool", "[ik][wrap]")
{
    const auto unit = GENERATE(1.0f, 1000.0f);
    CAPTURE(unit);
    CHECK(wrapped_leads(0.002f * unit, [=](const auto& arm, auto& rng) { return placed_at_home_tool(arm, unit, rng); }) == 0);
}

TEMPLATE_TEST_CASE("Every revolute joint of the fixture chains wraps once unbounded", "[ik][wrap]", float, double)
{
    for (const auto& chain : fixture_chains<TestType>())
    {
        CHECK(unwrapped_joints(chain) == 0);
    }
}
