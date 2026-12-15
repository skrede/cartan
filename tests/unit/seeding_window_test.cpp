/// @file seeding_window_test.cpp
/// @brief An unbounded prismatic joint is seeded over a window that has the
///        chain's own length scale and does not depend on its base frame.

#include "../support/expected_helpers.h"
#include "../support/joint_limits_helpers.h"

#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/screw_axis.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <array>
#include <limits>
#include <cstddef>
#include <numbers>

using Catch::Matchers::WithinRel;

namespace
{

template <typename S>
constexpr S inf = std::numeric_limits<S>::infinity();

template <typename S>
constexpr S tolerance = S(64) * std::numeric_limits<S>::epsilon();

template <typename S>
using axis_t = cartan::screw_axis<S>;

template <typename S, int N>
using seeds_t = cartan::halton_seed_generator<cartan::kinematic_chain<S, N>>;

template <typename S, int N>
using position_t = Eigen::Vector<S, N>;

template <typename S>
cartan::joint_limits<S> open()
{
    return cartan::testing::limits(-inf<S>, inf<S>);
}

template <typename S, std::size_t N>
cartan::kinematic_chain<S, static_cast<int>(N)> chain_at(const cartan::vector3<S>& end_effector,
    const std::array<axis_t<S>, N>& axes, const std::array<cartan::joint_limits<S>, N>& limits)
{
    return {cartan::se3<S>(cartan::so3<S>::identity(), end_effector), axes, limits};
}

/// An unbounded rail, three revolute joints and a bounded quill, with one meter
/// written as `meter` length units.
cartan::kinematic_chain<double, 5> rail_arm(double meter)
{
    const auto turn     = cartan::testing::limits(-3.0, 3.0);
    const auto quill    = cartan::testing::limits(-0.1 * meter, 0.2 * meter);
    const auto base     = axis_t<double>::revolute({0, 0, 1}, {0.1 * meter, 0, 0});
    const auto shoulder = axis_t<double>::revolute({0, 1, 0}, {0.1 * meter, 0, 0.4 * meter});
    const auto elbow    = axis_t<double>::revolute({0, 1, 0}, {0.5 * meter, 0, 0.4 * meter});
    return chain_at<double, 5>({0.8 * meter, 0.2 * meter, 0.3 * meter},
        {axis_t<double>::prismatic({1, 0, 0}), base, shoulder, axis_t<double>::prismatic({0, 0, 1}), elbow},
        {open<double>(), turn, turn, quill, open<double>()});
}

/// The same mechanism described from a displaced base frame.
template <typename S, int N>
cartan::kinematic_chain<S, N> moved(const cartan::kinematic_chain<S, N>& chain, const cartan::se3<S>& base)
{
    auto axes = chain.axes();
    for (auto& axis : axes)
    {
        const cartan::vector6<S> screw = base.adjoint() * axis.to_vector();
        axis = cartan::testing::unwrap(axis_t<S>::from_vector(screw), "moved");
    }
    return {base * chain.home(), axes, chain.limits()};
}

template <typename S, int N>
S unit_draw(int index, int joint)
{
    return cartan::halton_element<S>(
        index + seeds_t<S, N>::skip_count + 1, seeds_t<S, N>::bases[static_cast<std::size_t>(joint)]);
}

/// The width a joint open on both sides is drawn over, read back from a seed.
template <typename S, int N>
S drawn_width(const cartan::kinematic_chain<S, N>& chain, int joint)
{
    const seeds_t<S, N> seeds(chain, position_t<S, N>::Zero());
    return seeds(0)[joint] / (unit_draw<S, N>(0, joint) - S(0.5));
}

}

TEST_CASE("Seeds scale with the chain's length unit", "[halton][window]")
{
    const auto meters      = rail_arm(1.0);
    const auto millimeters = rail_arm(1000.0);
    const seeds_t<double, 5> seeds(meters, {0.3, 0.1, -0.2, 0.05, 0.4});
    const seeds_t<double, 5> scaled_seeds(millimeters, {300.0, 0.1, -0.2, 50.0, 0.4});
    for (int i = 0; i < 32; ++i)
    {
        const auto seed   = seeds(i);
        const auto scaled = scaled_seeds(i);
        INFO("seed index " << i);
        CHECK_THAT(scaled[0], WithinRel(1000.0 * seed[0], 1e-12));
        CHECK_THAT(scaled[3], WithinRel(1000.0 * seed[3], 1e-12));
        CHECK(scaled[1] == seed[1]);
        CHECK(scaled[2] == seed[2]);
        CHECK(scaled[4] == seed[4]);
    }
}

TEST_CASE("Seeds do not depend on the base frame", "[halton][window]")
{
    const position_t<double, 5> reference{0.3, 0.1, -0.2, 0.05, 0.4};
    const cartan::se3<double> base(cartan::so3<double>::exp({0.4, -0.7, 1.1}), {3.0, -20.0, 7.0});
    const auto chain     = rail_arm(1.0);
    const auto displaced = moved(chain, base);
    for (int i = 0; i < 160; ++i)
    {
        INFO("seed index " << i / 5 << ", joint " << i % 5);
        CHECK_THAT((seeds_t<double, 5>(displaced, reference)(i / 5)[i % 5]),
            WithinRel(seeds_t<double, 5>(chain, reference)(i / 5)[i % 5], 1e-9));
    }
}

TEMPLATE_TEST_CASE("Rails without a lever are seeded over four times their travel or unit", "[halton][window]", double, float)
{
    using S = TestType;
    const auto travel = cartan::testing::limits(S(-1), S(1));
    const std::array axes{axis_t<S>::prismatic({1, 0, 0}), axis_t<S>::prismatic({0, 1, 0}), axis_t<S>::prismatic({0, 0, 1})};
    const auto gantry = chain_at<S, 3>({0, 0, 0}, axes, {open<S>(), open<S>(), open<S>()});
    const auto partly = chain_at<S, 3>({0, 0, 0}, axes, {open<S>(), open<S>(), travel});
    for (int joint : {0, 1, 2})
    {
        CHECK_THAT(drawn_width(gantry, joint), WithinRel(S(4), tolerance<S>));
    }
    CHECK_THAT(drawn_width(partly, 0), WithinRel(S(8), tolerance<S>));
}

TEMPLATE_TEST_CASE("An axis through the end-effector offers no length", "[halton][window]", double, float)
{
    using S = TestType;
    const cartan::vector3<S> tip{S(0.7), S(0.3), S(0.2)};
    const auto chain = chain_at<S, 2>(tip, {axis_t<S>::prismatic({1, 0, 0}), axis_t<S>::revolute({1, 2, -1}, tip)}, {open<S>(), open<S>()});
    const cartan::se3<S> far(cartan::so3<S>::exp({S(0.4), S(-0.7), S(1.1)}), {S(600), S(-480), S(640)});
    CHECK_THAT(drawn_width(chain, 0), WithinRel(S(4), tolerance<S>));
    CHECK_THAT(drawn_width(moved(chain, far), 0), WithinRel(S(4), tolerance<S>));
}

TEMPLATE_TEST_CASE("Screw pitch is not a length and a helical joint is an angle", "[halton][window]", double, float)
{
    using S = TestType;
    const auto screw = cartan::testing::unwrap(axis_t<S>::from_vector({S(0), S(0), S(1), S(0), S(-0.5), S(3)}), "screw");
    const auto chain = chain_at<S, 2>({0, 0, 0}, {axis_t<S>::prismatic({1, 0, 0}), screw}, {open<S>(), open<S>()});
    CHECK_THAT(drawn_width(chain, 0), WithinRel(S(2), tolerance<S>));
    CHECK_THAT(drawn_width(chain, 1), WithinRel(S(4) * std::numbers::pi_v<S>, tolerance<S>));
}

TEMPLATE_TEST_CASE("A rail bounded on one side is seeded inward from that side", "[halton][window]", double, float)
{
    using S = TestType;
    const auto chain = chain_at<S, 2>({0, 0, 0}, {axis_t<S>::prismatic({1, 0, 0}), axis_t<S>::revolute({0, 0, 1}, {S(0.5), 0, 0})},
        {cartan::testing::limits(S(10), inf<S>), open<S>()});
    for (int i = 0; i < 32; ++i)
    {
        const S seed = seeds_t<S, 2>(chain, position_t<S, 2>::Zero())(i)[0];
        CHECK((seed >= S(10) && seed <= S(12)));
    }
}

TEMPLATE_TEST_CASE("Bounded and angular joints keep their own ranges", "[halton][window]", double, float)
{
    using S = TestType;
    const auto turn  = cartan::testing::limits(S(-2), S(1));
    const auto quill = cartan::testing::limits(S(-0.25), S(0.5));
    const std::array axes{axis_t<S>::revolute({0, 0, 1}, {0, 0, 0}), axis_t<S>::prismatic({0, 0, 1}), axis_t<S>::revolute({0, 1, 0}, {1, 0, 1})};
    const auto bounded = chain_at<S, 3>({1, 0, 0}, axes, {turn, quill, turn});
    const auto angular = chain_at<S, 3>({1, 0, 0}, axes, {turn, quill, open<S>()});
    for (int i = 0; i < 32; ++i)
    {
        const position_t<S, 3> draw{unit_draw<S, 3>(i, 0), unit_draw<S, 3>(i, 1), unit_draw<S, 3>(i, 2)};
        position_t<S, 3> expected{S(-2) + S(3) * draw[0], S(-0.25) + S(0.75) * draw[1], S(-2) + S(3) * draw[2]};
        CHECK((seeds_t<S, 3>(bounded, position_t<S, 3>::Zero())(i) - expected).norm() < tolerance<S>);
        expected[2] = (draw[2] - S(0.5)) * S(4) * std::numbers::pi_v<S>;
        CHECK((seeds_t<S, 3>(angular, position_t<S, 3>::Zero())(i) - expected).norm() < tolerance<S>);
    }
}
