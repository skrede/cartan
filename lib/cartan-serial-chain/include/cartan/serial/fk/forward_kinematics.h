#ifndef HPP_GUARD_CARTAN_SERIAL_FK_FORWARD_KINEMATICS_H
#define HPP_GUARD_CARTAN_SERIAL_FK_FORWARD_KINEMATICS_H

/// Forward kinematics via Product of Exponentials (PoE).
///
/// Computes T(q) = exp([S1]q1) * ... * exp([Sn]qn) * M with intermediate
/// product caching for Jacobian reuse. Fixed-size chains (N=1-7) use
/// compile-time unrolled fold expressions; dynamic/large chains use a
/// runtime loop.
///
/// Lynch & Park, Modern Robotics, Eq. 4.10, p. 138:
///   T(q) = exp([S1]q1) * exp([S2]q2) * ... * exp([Sn]qn) * M
///
/// Reference: Lynch & Park, Modern Robotics, Ch. 4, pp. 135-158.

#include "cartan/serial/fk/fk_result.h"
#include "cartan/serial/fk/detail/shape_validation.h"
#include "cartan/serial/fk/detail/fk_renormalization.h"
#include "cartan/serial/fk/detail/axis_specializations.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"
#include "cartan/serial/chain/static_chain.h"
#include "cartan/serial/chain/kinematic_chain.h"

#include <tuple>
#include <utility>

namespace cartan
{

namespace detail
{

/// Runtime-loop PoE accumulation for dynamic or large (N >= 8) chains.
/// Lynch & Park, Modern Robotics, Eq. 4.10, p. 138.
///
/// The accumulator composes with the trusted product, whose drift grows as
/// O(N * eps) with no bound on N here, so it is renormalized whenever the drift
/// passes fk_drift_threshold_v, before it reaches an intermediate.
template <typename Scalar, int N>
fk_result<Scalar, N> fk_loop(
    const kinematic_chain<Scalar, N>& chain,
    const typename joint_state<Scalar, N>::position_type& q)
{
    fk_result<Scalar, N> result;
    const auto& axes = chain.axes();
    int n = chain.num_joints();

    se3<Scalar, fast_policy> accum(
        se3<Scalar>::identity(), trusted_unit);

    if constexpr (N == dynamic)
    {
        result.intermediates.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i)
        {
            accum = accum.compose_trusted(
                detail::exp_joint_runtime(
                    chain.kind(i), q(i),
                    axes[static_cast<std::size_t>(i)]));
            detail::renormalize_if_drifted<N>(accum);
            result.intermediates.emplace_back(accum, trusted_unit);
        }
    }
    else
    {
        for (int i = 0; i < n; ++i)
        {
            accum = accum.compose_trusted(
                detail::exp_joint_runtime(
                    chain.kind(i), q(i),
                    axes[static_cast<std::size_t>(i)]));
            detail::renormalize_if_drifted<N>(accum);
            result.intermediates[static_cast<std::size_t>(i)] =
                se3<Scalar>(accum, trusted_unit);
        }
    }

    result.end_effector = se3<Scalar>(accum.compose_trusted(chain.home()), trusted_unit);
    return result;
}

/// Compile-time unrolled PoE accumulation for fixed-size chains (N=1-7).
/// Uses index_sequence fold expression for zero-overhead expansion.
/// Lynch & Park, Modern Robotics, Eq. 4.10, p. 138.
///
/// Accumulator runs in fast_policy to skip per-step quaternion renormalize;
/// seven trusted products stay far inside the drift threshold, so none is needed.
template <typename Scalar, int N, std::size_t... Is>
fk_result<Scalar, N> fk_unrolled_impl(
    const kinematic_chain<Scalar, N>& chain,
    const typename joint_state<Scalar, N>::position_type& q,
    std::index_sequence<Is...>)
{
    fk_result<Scalar, N> result;
    const auto& axes = chain.axes();

    se3<Scalar, fast_policy> accum(
        se3<Scalar>::identity(), trusted_unit);

    ((accum = accum.compose_trusted(
              detail::exp_joint_runtime(
                  chain.kind(static_cast<int>(Is)),
                  q(static_cast<int>(Is)),
                  axes[Is])),
      result.intermediates[Is] = se3<Scalar>(accum, trusted_unit)), ...);

    result.end_effector = se3<Scalar>(accum.compose_trusted(chain.home()), trusted_unit);
    return result;
}

/// Entry point for compile-time unrolled PoE.
template <typename Scalar, int N>
fk_result<Scalar, N> fk_unrolled(
    const kinematic_chain<Scalar, N>& chain,
    const typename joint_state<Scalar, N>::position_type& q)
{
    return fk_unrolled_impl(chain, q, std::make_index_sequence<static_cast<std::size_t>(N)>{});
}

}

/// Forward kinematics for a caller that has already established that q holds
/// exactly chain.num_joints() finite components. Neither precondition is
/// checked here, and violating either is undefined behavior: a vector shorter
/// than the joint count reads past its end, and an over-long one is truncated
/// to the joint count and yields a plausible pose for a configuration the
/// caller never asked about.
///
/// For fixed-size chains with N=1-7 joints, dispatches to a compile-time
/// unrolled fold expression. For dynamic or larger chains, uses a runtime loop.
///
/// Lynch & Park, Modern Robotics, Eq. 4.10, p. 138:
///   T(q) = exp([S1]q1) * ... * exp([Sn]qn) * M
template <typename Scalar, int N>
fk_result<Scalar, N> forward_kinematics_unchecked(
    const kinematic_chain<Scalar, N>& chain,
    const typename joint_state<Scalar, N>::position_type& q)
{
    if constexpr (N >= 1 && N <= 7)
    {
        return detail::fk_unrolled(chain, q);
    }
    else
    {
        return detail::fk_loop(chain, q);
    }
}

/// Compute forward kinematics for a kinematic chain at joint configuration q.
///
/// Returns the end-effector SE(3) pose and all intermediate products
/// for Jacobian computation reuse.
///
/// q is taken at the caller's own type and validated before anything converts
/// it. Spelling the parameter as the chain's position_type would not do: that
/// is a non-deduced context, so an ill-sized vector is converted in the
/// caller's frame, reading past its end before this function is entered, and
/// Eigen's converting constructor checks the size only through eigen_assert,
/// which NDEBUG removes.
template <typename Scalar, int N, typename Derived>
cartan::expected<fk_result<Scalar, N>, chain_failure> forward_kinematics(
    const kinematic_chain<Scalar, N>& chain,
    const Eigen::MatrixBase<Derived>& q)
{
    return detail::guarded(detail::check_joint_positions(chain, q),
        [&] { return forward_kinematics_unchecked(chain, q.derived()); });
}

/// Specialized forward kinematics for static_chain exploiting compile-time
/// joint tag knowledge. Each joint's SE3 exponential uses axis-specific
/// quaternion construction and sparse left Jacobian entries instead of the
/// generic Rodrigues exponential map. q must satisfy the same unchecked
/// precondition as the dynamic overload above.
///
/// Wins over the generic chain overload via partial ordering on
/// static_chain<Scalar, Joints...>.
template <typename Scalar, joint_tag... Joints>
fk_result<Scalar, static_cast<int>(sizeof...(Joints))>
forward_kinematics_unchecked(
    const static_chain<Scalar, Joints...>& chain,
    const typename joint_state<Scalar, static_cast<int>(sizeof...(Joints))>::position_type& q)
{
    constexpr int N = static_cast<int>(sizeof...(Joints));
    fk_result<Scalar, N> result;
    se3<Scalar, fast_policy> accum(
        se3<Scalar>::identity(), trusted_unit);

    [&]<std::size_t... Is>(std::index_sequence<Is...>)
    {
        using joint_tuple = std::tuple<Joints...>;
        ((
            [&]<std::size_t I>()
            {
                using Joint = std::tuple_element_t<I, joint_tuple>;
                accum = accum.compose_trusted(detail::exp_joint<Joint>(
                    q(static_cast<int>(I)), chain.axis(static_cast<int>(I))));
                detail::renormalize_if_drifted<N>(accum);
                result.intermediates[I] = se3<Scalar>(accum, trusted_unit);
            }.template operator()<Is>()
        ), ...);
    }(std::make_index_sequence<static_cast<std::size_t>(N)>{});

    result.end_effector = se3<Scalar>(accum.compose_trusted(chain.home()), trusted_unit);
    return result;
}

/// Forward kinematics for a static_chain, exploiting the compile-time joint
/// tags of the unchecked overload above.
///
/// The joint count being in the chain's type does not make an ill-sized q
/// unreachable: the caller may still hand over a dynamically-sized vector, and
/// it is rejected here rather than converted at the call site.
template <typename Scalar, joint_tag... Joints, typename Derived>
cartan::expected<fk_result<Scalar, static_cast<int>(sizeof...(Joints))>, chain_failure>
forward_kinematics(
    const static_chain<Scalar, Joints...>& chain,
    const Eigen::MatrixBase<Derived>& q)
{
    return detail::guarded(detail::check_joint_positions(chain, q),
        [&] { return forward_kinematics_unchecked(chain, q.derived()); });
}

/// Generic forward kinematics for any chain type satisfying the chain concept,
/// under the same unchecked precondition on q as the overloads above.
///
/// Uses per-element axis(i) access and a runtime loop. The existing
/// kinematic_chain overload is more constrained and wins for kinematic_chain
/// arguments via partial ordering; this overload handles static_chain and
/// any future chain types.
///
/// Lynch & Park, Modern Robotics, Eq. 4.10, p. 138.
template <chain Chain>
fk_result<typename Chain::scalar_type, Chain::joints>
forward_kinematics_unchecked(
    const Chain& chain,
    const typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type& q)
{
    using Scalar = typename Chain::scalar_type;
    constexpr int N = Chain::joints;

    fk_result<Scalar, N> result;
    se3<Scalar, fast_policy> accum(
        se3<Scalar>::identity(), trusted_unit);
    int n = chain.num_joints();

    if constexpr (N == dynamic)
    {
        result.intermediates.resize(
            static_cast<std::size_t>(n), se3<Scalar>::identity());
    }

    for (int i = 0; i < n; ++i)
    {
        accum = accum.compose_trusted(
            se3<Scalar>::exp(chain.axis(i).to_vector() * q(i)));
        detail::renormalize_if_drifted<N>(accum);
        result.intermediates[static_cast<std::size_t>(i)] =
            se3<Scalar>(accum, trusted_unit);
    }

    result.end_effector = se3<Scalar>(accum.compose_trusted(chain.home()), trusted_unit);
    return result;
}

/// Generic forward kinematics for any chain type satisfying the chain concept.
template <chain Chain, typename Derived>
cartan::expected<fk_result<typename Chain::scalar_type, Chain::joints>, chain_failure>
forward_kinematics(
    const Chain& chain,
    const Eigen::MatrixBase<Derived>& q)
{
    return detail::guarded(detail::check_joint_positions(chain, q),
        [&] { return forward_kinematics_unchecked(chain, q.derived()); });
}

}

#endif
