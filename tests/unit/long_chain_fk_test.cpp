#include "../support/long_chain_fixtures.h"
#include "../support/kinematics_helpers.h"

#include "cartan/serial/fk/detail/fk_renormalization.h"

#include "../boundary/boundary_fixtures.h"

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <utility>

namespace
{

using namespace cartan;
using namespace cartan::testing;
using fixtures::dynamic_chain_adapter;

constexpr int long_chain = 100000;
constexpr float drift_bound = detail::fk_drift_threshold_v<float> + 8 * detail::epsilon_v<float>;

/// The accumulation the loops performed before they could renormalize.
template <typename Scalar, typename Step>
fk_result<Scalar, dynamic> unrepaired_fold(int joints, const se3<Scalar>& home, Step step)
{
    fk_result<Scalar, dynamic> reference;
    se3<Scalar, fast_policy> accum(se3<Scalar>::identity(), trusted_unit);
    for (int i = 0; i < joints; ++i)
    {
        accum = accum.compose_trusted(step(i));
        reference.intermediates.emplace_back(accum, trusted_unit);
    }
    reference.end_effector = se3<Scalar>(accum.compose_trusted(home), trusted_unit);
    return reference;
}

template <typename Scalar>
bool same_bits(const se3<Scalar>& a, const se3<Scalar>& b)
{
    return a.rotation().quaternion_ref().coeffs() == b.rotation().quaternion_ref().coeffs()
        && a.translation() == b.translation();
}

template <typename Fk, typename Scalar>
void require_same_bits(const Fk& fk, const fk_result<Scalar, dynamic>& reference)
{
    REQUIRE(fk.intermediates.size() == reference.intermediates.size());
    for (std::size_t i = 0; i < reference.intermediates.size(); ++i)
    {
        REQUIRE(same_bits(fk.intermediates[i], reference.intermediates[i]));
    }
    REQUIRE(same_bits(fk.end_effector, reference.end_effector));
}

template <typename Chain, typename Scalar>
void require_unchanged_by_kind(const Chain& chain, const Eigen::VectorX<Scalar>& q)
{
    require_same_bits(fk_at(chain, q), unrepaired_fold(chain.num_joints(), chain.home(),
        [&](int i) { return detail::exp_joint_runtime(chain.kind(i), q(i), chain.axis(i)); }));
}

template <typename Chain, typename Scalar>
void require_unchanged_by_exp(const Chain& chain, const Eigen::VectorX<Scalar>& q)
{
    require_same_bits(fk_at(chain, q), unrepaired_fold(chain.num_joints(), chain.home(),
        [&](int i) { return se3<Scalar>::exp(chain.axis(i).to_vector() * q(i)); }));
}

template <typename Scalar, int N>
void require_fixed_unchanged()
{
    require_unchanged_by_kind(*tilted_fixed_chain<Scalar, N>(), spread_angles<Scalar>(N));
}

template <typename Scalar, std::size_t N>
void require_static_unchanged()
{
    const auto chain = static_z_chain<Scalar>(std::make_index_sequence<N>{});
    const Eigen::VectorX<Scalar> q = spread_angles<Scalar>(static_cast<int>(N));
    require_same_bits(fk_at(chain, q), unrepaired_fold(chain.num_joints(), chain.home(),
        [&](int i) { return detail::exp_joint<revolute_z>(q(i), chain.axis(i)); }));
}

}

TEST_CASE("A long float chain stays on the group", "[forward_kinematics][drift]")
{
    const auto chain = tilted_dynamic_chain<float>(long_chain);
    const Eigen::VectorXf q = Eigen::VectorXf::Constant(long_chain, 0.001f);

    CHECK(worst_drift(fk_at(chain, q)) <= drift_bound);
    CHECK(worst_drift(fk_at(dynamic_chain_adapter<float>(chain), q)) <= drift_bound);
}

TEST_CASE("A long fixed-size float chain stays on the group", "[forward_kinematics][drift]")
{
    constexpr int joints = 2048;
    const auto chain = tilted_fixed_chain<float, joints>();

    CHECK(worst_drift(fk_at(*chain, spread_angles<float>(joints))) <= drift_bound);
}

TEMPLATE_TEST_CASE("Ordinary chains keep their unrenormalized bits", "[forward_kinematics][drift]",
    float, double)
{
    for (int joints : {6, 7, 16, 100})
    {
        CAPTURE(joints);
        const auto chain = tilted_dynamic_chain<TestType>(joints);
        const Eigen::VectorX<TestType> q = spread_angles<TestType>(joints);
        require_unchanged_by_kind(chain, q);
        require_unchanged_by_exp(dynamic_chain_adapter<TestType>(chain), q);
    }
    require_fixed_unchanged<TestType, 6>();
    require_fixed_unchanged<TestType, 7>();
    require_fixed_unchanged<TestType, 16>();
    require_fixed_unchanged<TestType, 100>();
    require_static_unchanged<TestType, 6>();
    require_static_unchanged<TestType, 16>();
}
