/// @file zero_pitch_revolute_test.cpp
/// @brief A revolute axis built from a direction and a point wraps wherever the
///        point lies, and one with a lead of 2 mm does not.

#include "../support/expected_helpers.h"
#include "../support/joint_limits_helpers.h"

#include "../fixtures/chain_factories.h"
#include "../fixtures/prismatic_chains.h"

#include <cartan/serial/ik/detail/joint_distance.h>
#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <cartan/types.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>

#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <limits>
#include <random>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <numbers>

namespace
{

template <typename S>
using axis_t = cartan::screw_axis<S>;

template <typename S>
using chain_t = cartan::kinematic_chain<S, cartan::dynamic>;

// Scaled by hand because the distributions of <random> may draw different values
// in each standard library.
template <typename S>
S symmetric(std::mt19937& rng)
{
    return static_cast<S>(static_cast<double>(rng()) / 2147483648.0 - 1.0);
}

template <typename S>
cartan::vector3<S> random_vector(std::mt19937& rng)
{
    return {symmetric<S>(rng), symmetric<S>(rng), symmetric<S>(rng)};
}

template <typename S>
chain_t<S> with_lower_bound(const cartan::se3<S>& home, const std::vector<axis_t<S>>& joints, S lower)
{
    return chain_t<S>(home, joints, std::vector(joints.size(), cartan::testing::limits(lower, std::numeric_limits<S>::infinity())));
}

template <typename S>
chain_t<S> unbounded(const cartan::se3<S>& home, const std::vector<axis_t<S>>& joints)
{
    return with_lower_bound(home, joints, -std::numeric_limits<S>::infinity());
}

template <typename Chain>
chain_t<typename Chain::scalar_type> unbounded(const Chain& chain)
{
    return unbounded(chain.home(), {chain.axes().begin(), chain.axes().end()});
}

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

// Each axis gets a reference point up to a meter from the foot of the
// end-effector's perpendicular, where |v| does not show how far the point is.
template <typename S>
chain_t<S> placed(const chain_t<S>& robot, S unit, S distance, std::mt19937& rng)
{
    const auto tilt = cartan::so3<S>::exp(std::numbers::pi_v<S> * random_vector<S>(rng));
    const cartan::se3<S> base(tilt, unit * distance * random_vector<S>(rng).normalized());

    std::vector<axis_t<S>> joints;
    for (const auto& joint : robot.axes())
    {
        const auto& w = joint.omega();
        const S along = w.dot(robot.home().translation()) + symmetric<S>(rng);
        const cartan::vector3<S> point = unit * (w.cross(joint.v()) + along * w);
        joints.push_back(axis_t<S>::revolute(tilt.act(w), base.act(point)));
    }
    return unbounded(base * cartan::se3<S>(robot.home().rotation(), unit * robot.home().translation()), joints);
}

template <typename S>
axis_t<S> with_lead(const axis_t<S>& joint, S lead)
{
    cartan::vector6<S> screw = joint.to_vector();
    screw.template tail<3>() += lead / (S(2) * std::numbers::pi_v<S>) * joint.omega();
    return cartan::testing::unwrap(axis_t<S>::from_vector(screw), "with_lead");
}

template <typename S>
std::int32_t unwrapped_joints(const chain_t<S>& chain)
{
    std::int32_t refused = 0;
    for (int i = 0; i < chain.num_joints(); ++i)
    {
        refused += chain.axis(i).is_revolute() && !cartan::detail::wraps(chain, i) ? 1 : 0;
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

TEMPLATE_TEST_CASE("Every joint of a placed robot wraps", "[ik][wrap]", float, double)
{
    const auto unit     = GENERATE(1.0, 1000.0);
    const auto distance = GENERATE(0.0, 1.0, 100.0, 1000.0);
    const auto arms     = robots<TestType>();
    std::mt19937 rng(2);
    std::int32_t not_wrapped       = 0;
    std::int32_t not_canonicalized = 0;
    for (std::size_t i = 0; i < 450; ++i)
    {
        const auto chain = placed(arms[i % arms.size()], TestType(unit), TestType(distance), rng);
        not_wrapped += unwrapped_joints(chain);
        not_canonicalized += uncanonicalized_joints(chain);
    }
    CAPTURE(unit, distance);
    CHECK(not_wrapped == 0);
    CHECK(not_canonicalized == 0);
}

TEST_CASE("A lead of 2 mm within 10 m of the base frame does not wrap in float", "[ik][wrap]")
{
    const auto unit     = GENERATE(1.0f, 1000.0f);
    const auto distance = GENERATE(0.0f, 1.0f, 10.0f);
    const auto arms     = robots<float>();
    std::mt19937 rng(3);
    std::int32_t wrapped = 0;
    for (std::size_t i = 0; i < 450; ++i)
    {
        const auto chain = placed(arms[i % arms.size()], unit, distance, rng);
        const auto joint = i / arms.size() % chain.axes().size();
        auto joints      = chain.axes();
        joints[joint]    = with_lead(joints[joint], 0.002f * unit);
        wrapped += cartan::detail::wraps(unbounded(chain.home(), joints), static_cast<int>(joint)) ? 1 : 0;
    }
    CAPTURE(unit, distance);
    CHECK(wrapped == 0);
}

TEMPLATE_TEST_CASE("Every revolute joint of the fixture chains wraps once unbounded", "[ik][wrap]", float, double)
{
    for (const auto& chain : fixture_chains<TestType>())
    {
        CHECK(unwrapped_joints(chain) == 0);
    }
}
