#include "../support/long_chain_fixtures.h"
#include "../support/kinematics_helpers.h"

#include "cartan/serial/fk/detail/fk_renormalization.h"
#include "cartan/serial/fk/detail/axis_specializations.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <utility>

namespace
{

using namespace cartan;
using namespace cartan::testing;

template <typename Scalar>
void matrix_step(joint_kind kind, Scalar q, const screw_axis<Scalar>& axis,
    matrix3<Scalar>& R, vector3<Scalar>& t)
{
    switch (kind)
    {
        case joint_kind::revolute_x:  detail::exp_joint_matrix<revolute_x>(q, axis, R, t); return;
        case joint_kind::revolute_y:  detail::exp_joint_matrix<revolute_y>(q, axis, R, t); return;
        case joint_kind::revolute_z:  detail::exp_joint_matrix<revolute_z>(q, axis, R, t); return;
        case joint_kind::prismatic_x: detail::exp_joint_matrix<prismatic_x>(q, axis, R, t); return;
        case joint_kind::prismatic_y: detail::exp_joint_matrix<prismatic_y>(q, axis, R, t); return;
        case joint_kind::prismatic_z: detail::exp_joint_matrix<prismatic_z>(q, axis, R, t); return;
        case joint_kind::general:
        default:
        {
            const se3<Scalar> step = detail::exp_joint_runtime(kind, q, axis);
            R = step.rotation().matrix();
            t = step.translation();
        }
    }
}

/// The products the matrix loops formed before they could repair R.
template <typename Scalar, typename Step>
fk_matrix_result<Scalar, dynamic> unrepaired_products(int joints, const se3<Scalar>& home, Step step)
{
    fk_matrix_result<Scalar, dynamic> reference;
    matrix3<Scalar> R = matrix3<Scalar>::Identity();
    vector3<Scalar> p = vector3<Scalar>::Zero();
    for (int i = 0; i < joints; ++i)
    {
        matrix3<Scalar> R_step;
        vector3<Scalar> t_step;
        step(i, R_step, t_step);
        p = (R * t_step + p).eval();
        R = (R * R_step).eval();
        reference.intermediates.push_back(pose_matrix<Scalar>{R, p});
    }
    reference.end_effector.p = R * home.translation() + p;
    reference.end_effector.R = R * home.rotation().matrix();
    return reference;
}

template <typename Fk, typename Scalar>
void require_same_bits(const Fk& fk, const fk_matrix_result<Scalar, dynamic>& reference)
{
    REQUIRE(fk.intermediates.size() == reference.intermediates.size());
    for (std::size_t i = 0; i < reference.intermediates.size(); ++i)
    {
        REQUIRE(fk.intermediates[i].R == reference.intermediates[i].R);
        REQUIRE(fk.intermediates[i].p == reference.intermediates[i].p);
    }
    REQUIRE(fk.end_effector.R == reference.end_effector.R);
    REQUIRE(fk.end_effector.p == reference.end_effector.p);
}

}

TEST_CASE("A long float chain keeps an orthonormal matrix-form rotation", "[forward_kinematics][drift]")
{
    constexpr int joints = 100000;
    const auto chain = tilted_dynamic_chain<float>(joints);
    const Eigen::VectorXf q = Eigen::VectorXf::Constant(joints, 0.001f);

    CHECK(worst_drift(fk_matrix_at(chain, q)) <= 4 * detail::fk_drift_threshold_v<float>);
}

TEMPLATE_TEST_CASE("Ordinary chains keep their unrepaired matrix-form bits",
    "[forward_kinematics][drift]", float, double)
{
    for (int joints : {6, 7, 16, 100})
    {
        CAPTURE(joints);
        const auto chain = tilted_dynamic_chain<TestType>(joints);
        const Eigen::VectorX<TestType> q = spread_angles<TestType>(joints);
        require_same_bits(fk_matrix_at(chain, q), unrepaired_products(joints, chain.home(),
            [&](int i, matrix3<TestType>& R, vector3<TestType>& t)
            { matrix_step(chain.kind(i), q(i), chain.axis(i), R, t); }));
    }

    const auto chain = static_z_chain<TestType>(std::make_index_sequence<6>{});
    const Eigen::VectorX<TestType> q = spread_angles<TestType>(6);
    require_same_bits(fk_matrix_at(chain, q), unrepaired_products(6, chain.home(),
        [&](int i, matrix3<TestType>& R, vector3<TestType>& t)
        { detail::exp_joint_matrix<revolute_z>(q(i), chain.axis(i), R, t); }));
}
