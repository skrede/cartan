#ifndef HPP_GUARD_CARTAN_SERIAL_IK_CONCEPTS_SOLVE_CONCEPT_H
#define HPP_GUARD_CARTAN_SERIAL_IK_CONCEPTS_SOLVE_CONCEPT_H

/// Single-parameter concept for IK solve policies.
///
/// The solve_policy concept extracts S::chain_type to determine the chain
/// type the policy operates on, along with S::scalar_type, S::joints, and
/// S::limits_type for trait access. This enables policies to work with any
/// chain type satisfying the chain concept.

#include "cartan/serial/ik/ik_status.h"

#include "cartan/serial/ik/policy/error_weight.h"

#include "cartan/lie/se3.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/chain_concept.h"

#include <concepts>

namespace cartan
{

/// Concept for a limit enforcement policy over a chain: P::enforce<Chain> takes
/// the chain's joint position by lvalue together with the chain's limits().
template <typename P, typename Chain>
concept limit_enforcement_policy = chain<Chain> && requires(
    typename joint_state<typename Chain::scalar_type, Chain::joints>::position_type& q,
    const Chain& c)
{
    P::template enforce<Chain>(q, c.limits());
};

/// Concept for a single-parameter IK solve policy.
///
/// A conforming type S must expose:
///   - S::chain_type    (satisfying chain)
///   - S::scalar_type   (the chain's scalar type)
///   - S::joints        (static constexpr int, equal to the chain's joints)
///   - S::limits_type   (a limit_enforcement_policy over the chain)
///
/// And satisfy the step/query lifecycle interface parameterized by those traits.
template <typename S>
concept solve_policy = requires
{
    typename S::chain_type;
    typename S::scalar_type;
    typename S::limits_type;
    { S::joints } -> std::convertible_to<int>;
} && chain<typename S::chain_type>
  && std::same_as<typename S::scalar_type, typename S::chain_type::scalar_type>
  && (S::joints == S::chain_type::joints)
  && limit_enforcement_policy<typename S::limits_type, typename S::chain_type>
  && requires(
    S& s,
    const typename S::chain_type& chain,
    const se3<typename S::scalar_type>& target,
    const typename joint_state<typename S::scalar_type, S::joints>::position_type& q0,
    const convergence_criteria<typename S::scalar_type>& criteria)
{
    { s.setup(chain, target, q0, criteria) };
    { s.step(chain, int{}) } -> std::same_as<step_result<typename S::scalar_type>>;
    { s.converged() } -> std::convertible_to<bool>;
    { s.solution() } -> std::convertible_to<
        typename joint_state<typename S::scalar_type, S::joints>::position_type>;
    { s.error_norm() } -> std::convertible_to<typename S::scalar_type>;
    { s.iterations() } -> std::convertible_to<int>;
    { s.status() } -> std::convertible_to<ik_status>;
    { s.abort() };
};

namespace detail
{

/// Detect whether a policy accepts a task weight through a five-argument
/// setup. Only some policies apply a weight, so whatever composes them constrains
/// its own weighted setup on this rather than accepting a weight it cannot pass on.
template <typename S, typename C>
concept weighted_setup_policy = requires(
    S& s,
    const C& chain,
    const se3<typename C::scalar_type>& target,
    const typename joint_state<typename C::scalar_type, C::joints>::position_type& q0,
    const convergence_criteria<typename C::scalar_type>& criteria,
    const error_weight<typename C::scalar_type>& weight)
{
    { s.setup(chain, target, q0, criteria, weight) };
};

}

/// Ergonomic single-unit helper. Drives the solver for one algorithmic-work
/// unit. Primary callers are enumeration drivers (e.g.,
/// `exhaustive_ik_runner`), tests, and debug observers that want
/// step-by-step visibility into solver progress.
template <typename S>
    requires solve_policy<S>
inline auto step_one(S& s, const typename S::chain_type& chain)
{
    return s.step(chain, 1);
}

}

#endif
