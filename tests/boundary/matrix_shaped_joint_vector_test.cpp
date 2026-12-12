#include "boundary_fixtures.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <array>

namespace spp = cartan;

using spp::fixtures::dynamic_chain_adapter;
using spp::fixtures::joint_vector;
using spp::fixtures::make_six_joint_dynamic_chain;
using spp::fixtures::make_six_joint_fixed_chain;
using spp::fixtures::make_six_joint_static_chain;

/// Both shapes hold exactly as many components as the chain has joints, so
/// nothing but the shape can refuse them.
template <typename Scalar>
static std::array<Eigen::MatrixX<Scalar>, 2> matrix_shaped_vectors()
{
    return {Eigen::MatrixX<Scalar>::Constant(2, 3, Scalar(0.1)),
        Eigen::MatrixX<Scalar>::Constant(3, 2, Scalar(0.1))};
}

template <typename Result, typename Failure>
static void require_refused(const Result& result, Failure failure)
{
    REQUIRE_FALSE(result.has_value());
    REQUIRE(result.error() == failure);
}

template <typename Scalar, typename Chain>
static void expect_fk_refuses_matrix(const Chain& chain)
{
    for (const auto& q : matrix_shaped_vectors<Scalar>())
    {
        require_refused(spp::forward_kinematics(chain, q), spp::chain_failure::dimension_mismatch);
        require_refused(spp::singular_values(chain, q),
            spp::singularity_failure::invalid_configuration);
    }
}

template <typename Scalar, typename Chain>
static void expect_fk_matrix_refuses_matrix(const Chain& chain)
{
    for (const auto& q : matrix_shaped_vectors<Scalar>())
    {
        require_refused(spp::forward_kinematics_matrix(chain, q),
            spp::chain_failure::dimension_mismatch);
    }
}

template <typename Scalar, typename Chain>
static void expect_velocity_refuses_matrix(const Chain& chain)
{
    const auto column = joint_vector(chain.num_joints(), Scalar(0.2));
    for (const auto& shaped : matrix_shaped_vectors<Scalar>())
    {
        require_refused(spp::end_effector_velocity(chain, shaped, column),
            spp::chain_failure::dimension_mismatch);
        require_refused(spp::end_effector_velocity(chain, column, shaped),
            spp::chain_failure::dimension_mismatch);
    }
}

template <typename Scalar, typename Chain>
static void expect_row_vector_matches_column(const Chain& chain)
{
    const Eigen::VectorX<Scalar> column =
        Eigen::VectorX<Scalar>::LinSpaced(chain.num_joints(), Scalar(-0.5), Scalar(0.7));
    const Eigen::RowVectorX<Scalar> row = column.transpose();
    auto from_column = spp::forward_kinematics(chain, column);
    auto from_row = spp::forward_kinematics(chain, row);
    REQUIRE(from_column.has_value());
    REQUIRE(from_row.has_value());
    REQUIRE(from_row->end_effector.matrix() == from_column->end_effector.matrix());
}

TEMPLATE_TEST_CASE("forward_kinematics refuses a matrix-shaped joint vector",
    "[fk][boundary]", double, float)
{
    using Scalar = TestType;
    auto dynamic = make_six_joint_dynamic_chain<Scalar>();
    expect_fk_refuses_matrix<Scalar>(dynamic);
    expect_fk_refuses_matrix<Scalar>(dynamic_chain_adapter<Scalar>(dynamic));
    expect_fk_refuses_matrix<Scalar>(make_six_joint_fixed_chain<Scalar>());
    expect_fk_refuses_matrix<Scalar>(make_six_joint_static_chain<Scalar>());
}

TEMPLATE_TEST_CASE("forward_kinematics_matrix refuses a matrix-shaped joint vector",
    "[fk][boundary]", double, float)
{
    using Scalar = TestType;
    expect_fk_matrix_refuses_matrix<Scalar>(make_six_joint_dynamic_chain<Scalar>());
    expect_fk_matrix_refuses_matrix<Scalar>(make_six_joint_fixed_chain<Scalar>());
    expect_fk_matrix_refuses_matrix<Scalar>(make_six_joint_static_chain<Scalar>());
}

TEMPLATE_TEST_CASE("end_effector_velocity refuses a matrix-shaped q or dq",
    "[velocity][boundary]", double, float)
{
    using Scalar = TestType;
    expect_velocity_refuses_matrix<Scalar>(make_six_joint_dynamic_chain<Scalar>());
    expect_velocity_refuses_matrix<Scalar>(make_six_joint_fixed_chain<Scalar>());
}

TEMPLATE_TEST_CASE("a row vector of the chain's length gives the column vector's pose",
    "[fk][boundary]", double, float)
{
    using Scalar = TestType;
    auto dynamic = make_six_joint_dynamic_chain<Scalar>();
    expect_row_vector_matches_column<Scalar>(dynamic);
    expect_row_vector_matches_column<Scalar>(dynamic_chain_adapter<Scalar>(dynamic));
    expect_row_vector_matches_column<Scalar>(make_six_joint_fixed_chain<Scalar>());
    expect_row_vector_matches_column<Scalar>(make_six_joint_static_chain<Scalar>());
}
