#include "../fixtures/chain_factories.h"

#include "../boundary/boundary_fixtures.h"

#include <cartan/lie.h>
#include <cartan/serial_chain.h>

#include <cartan/serial/fk/forward_kinematics_matrix.h>

#include <cartan/serial/fk/detail/fk_renormalization.h>

#include <cartan/serial/ik/detail/limit_enforcement.h>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <limits>
#include <cstdint>
#include <concepts>

namespace
{

using ld = long double;

namespace fx = cartan::fixtures;

const ld tolerance = ld(1e-12);

// lm does not reach 1e-10 where long double has double's representation (MSVC, arm64 macOS).
const ld solve_tolerance = std::numeric_limits<ld>::digits > std::numeric_limits<double>::digits
    ? ld(1e-10) : ld(1e-8);

Eigen::Vector<ld, 6> known_q()
{
    Eigen::Vector<ld, 6> q;
    q << ld(0.3), ld(-0.7), ld(1.1), ld(-0.4), ld(0.9), ld(-1.3);
    return q;
}

template <typename Chain, typename Derived>
cartan::se3<typename Chain::scalar_type> fk_of(const Chain& chain, const Eigen::MatrixBase<Derived>& q)
{
    return cartan::forward_kinematics(chain, q).value().end_effector;
}

ld pose_distance(const cartan::se3<ld>& a, const cartan::se3<ld>& b)
{
    return (a.inverse() * b).log().norm();
}

}

TEST_CASE("float and double keep their sqrt epsilon constants", "[long_double][epsilon]")
{
    CHECK(std::bit_cast<std::uint32_t>(cartan::detail::sqrt_epsilon_v<float>)
        == std::bit_cast<std::uint32_t>(3.4526698e-4f));
    CHECK(std::bit_cast<std::uint64_t>(cartan::detail::sqrt_epsilon_v<double>)
        == std::bit_cast<std::uint64_t>(1.4901161193847656e-8));
}

TEST_CASE("sqrt epsilon at long double is the long double square root", "[long_double][epsilon]")
{
    constexpr ld actual = cartan::detail::sqrt_epsilon_v<ld>;
    const ld expected = std::sqrt(std::numeric_limits<ld>::epsilon());
    // Where long double has double's representation (MSVC) it is still a distinct
    // type and takes the iterated branch, so one ulp is the honest bound.
    CHECK(actual >= std::nextafter(expected, ld(0)));
    CHECK(actual <= std::nextafter(expected, ld(1)));
    if constexpr (std::numeric_limits<ld>::digits > std::numeric_limits<double>::digits)
    {
        CHECK(actual < ld(cartan::detail::sqrt_epsilon_v<double>));
    }
}

TEST_CASE("thresholds derived from sqrt epsilon are long double values", "[long_double][epsilon]")
{
    STATIC_REQUIRE(std::same_as<decltype(cartan::detail::fk_drift_threshold_v<ld>), const ld>);
    STATIC_REQUIRE(std::same_as<decltype(cartan::detail::default_feasibility_tol<ld>()), ld>);
    CHECK(cartan::detail::fk_drift_threshold_v<ld> == cartan::detail::sqrt_epsilon_v<ld> / ld(16));
    CHECK(cartan::detail::default_feasibility_tol<ld>()
        == std::sqrt(std::numeric_limits<ld>::epsilon()));
}

TEST_CASE("the rotation groups run at long double", "[long_double][lie]")
{
    const auto r2 = cartan::so2<ld>::exp(ld(0.4));
    CHECK(std::abs(r2.log() - ld(0.4)) < tolerance);
    CHECK(std::abs((r2 * r2.inverse()).log()) < tolerance);
    CHECK((r2.inverse().act(r2.act(cartan::vector2<ld>(1, 2))) - cartan::vector2<ld>(1, 2)).norm()
        < tolerance);

    const cartan::vector3<ld> phi(ld(0.1), ld(-0.2), ld(0.3));
    const auto r3 = cartan::so3<ld>::exp(phi);
    CHECK((r3.log() - phi).norm() < tolerance);
    CHECK((r3 * r3.inverse()).log().norm() < tolerance);
    CHECK((r3.inverse().act(r3.act(phi)) - phi).norm() < tolerance);
}

TEST_CASE("the rigid motion groups run at long double", "[long_double][lie]")
{
    const cartan::vector3<ld> xi2(ld(0.5), ld(-0.25), ld(0.3));
    const auto g2 = cartan::se2<ld>::exp(xi2);
    CHECK((g2.log() - xi2).norm() < tolerance);
    CHECK((g2 * g2.inverse()).log().norm() < tolerance);
    CHECK((g2.inverse().act(g2.act(cartan::vector2<ld>(1, 2))) - cartan::vector2<ld>(1, 2)).norm()
        < tolerance);

    cartan::vector6<ld> xi3;
    xi3 << ld(0.5), ld(-0.25), ld(0.3), ld(0.1), ld(-0.2), ld(0.3);
    const auto g3 = cartan::se3<ld>::exp(xi3);
    CHECK((g3.log() - xi3).norm() < tolerance);
    CHECK((g3 * g3.inverse()).log().norm() < tolerance);
    const cartan::vector3<ld> p(ld(0.1), ld(-0.2), ld(0.3));
    CHECK((g3.inverse().act(g3.act(p)) - p).norm() < tolerance);
}

TEST_CASE("both chain types and a static chain agree at long double", "[long_double][fk]")
{
    const auto fixed = fx::make_six_joint_fixed_chain<ld>();
    const auto dynamic = fx::make_six_joint_dynamic_chain<ld>();
    const auto tagged = fx::make_six_joint_static_chain<ld>();
    const auto pose = fk_of(fixed, known_q());

    CHECK(pose_distance(pose, fk_of(dynamic, known_q())) < tolerance);
    CHECK(pose_distance(pose, fk_of(tagged, known_q())) < tolerance);
    const auto matrix = cartan::forward_kinematics_matrix(fixed, known_q()).value();
    CHECK((matrix.end_effector.R - pose.rotation().matrix()).norm() < tolerance);
    CHECK((matrix.end_effector.p - pose.translation()).norm() < tolerance);

    const auto as_double = fk_of(
        fx::make_six_joint_fixed_chain<double>(), known_q().cast<double>());
    CHECK((pose.matrix().cast<double>() - as_double.matrix()).norm() < 1e-12);
}

TEST_CASE("the Jacobian and the velocity run at long double", "[long_double][fk]")
{
    const auto chain = fx::make_six_joint_fixed_chain<ld>();
    const auto fk = cartan::forward_kinematics(chain, known_q()).value();
    const auto jacobian = cartan::body_jacobian(chain, fk).value();
    const Eigen::Vector<ld, 6> dq = Eigen::Vector<ld, 6>::Constant(ld(0.1));
    const auto twist = cartan::end_effector_velocity(chain, known_q(), dq).value();

    const cartan::vector6<ld> body_twist = jacobian * dq;
    const cartan::vector6<ld> space_twist = fk.end_effector.adjoint() * body_twist;
    CHECK((twist - space_twist).norm() < tolerance);
}

TEST_CASE("a one-joint long double chain runs forward kinematics", "[long_double][fk]")
{
    const cartan::kinematic_chain<ld, 1> chain(fx::spaced_home<ld>(1),
        {fx::spaced_revolute_axis<ld>(0)}, {fx::full_turn_limits<ld>()});
    const Eigen::Vector<ld, 1> q = Eigen::Vector<ld, 1>::Constant(ld(0.5));
    const auto pose = fk_of(chain, q);

    const cartan::vector3<ld> expected(ld(0.4) * std::cos(ld(0.5)), ld(0.4) * std::sin(ld(0.5)), 0);
    CHECK((pose.translation() - expected).norm() < tolerance);
}

TEST_CASE("an lm solve through the runner reaches a reachable pose at long double", "[long_double][ik]")
{
    const auto chain = cartan::fixtures::make_ur3e_chain<ld>();
    const auto target = fk_of(chain, known_q());
    const Eigen::Vector<ld, 6> seed = known_q() + Eigen::Vector<ld, 6>::Constant(ld(0.2));
    const cartan::convergence_criteria<ld> criteria{.position_tol = solve_tolerance,
        .orientation_tol = solve_tolerance, .max_iterations_per_attempt = 100,
        .max_total_work_units = 400};

    cartan::basic_ik_runner<cartan::lm<cartan::kinematic_chain<ld, 6>>> runner;
    runner.setup(chain, target, seed, criteria);
    const auto result = runner.solve();
    REQUIRE(result.has_value());
    CHECK(pose_distance(fk_of(chain, result->solution.position), target) < ld(10) * solve_tolerance);
}
