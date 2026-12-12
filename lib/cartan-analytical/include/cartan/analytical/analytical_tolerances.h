#ifndef HPP_GUARD_CARTAN_ANALYTICAL_ANALYTICAL_TOLERANCES_H
#define HPP_GUARD_CARTAN_ANALYTICAL_ANALYTICAL_TOLERANCES_H

#include "cartan/analytical/analytical_types.h"

#include <array>
#include <cmath>
#include <optional>
#include <algorithm>

namespace cartan
{

/// One threshold per gate an analytical solver applies, so that widening one
/// gate moves no other. Each solver reads the fields its decomposition has a
/// gate for, and validates every field at make().
template <typename Scalar>
struct analytical_tolerances
{
    verification_tolerance<Scalar> verification;
    length_tolerance<Scalar> length;
    direction_tolerance<Scalar> direction;
    /// Compared absolutely against the wrist center's distance from the first
    /// axis, unlike the relative Paden-Kahan length gates.
    length_tolerance<Scalar> shoulder_singularity;
    /// The |sin(theta5)| bound below which the ortho-parallel solver reports a
    /// wrist singularity.
    direction_tolerance<Scalar> wrist_singularity;
};

/// Pinned empirically, not copied from the ortho-parallel reference
/// implementation's hardcoded 1e-6. Near the wrist-singular locus the naive
/// theta4/theta6 atan2 decomposition amplifies rounding as ~eps/|sin(theta5)|,
/// while pinning theta4 = 0 injects an O(|sin(theta5)|) residual because that
/// pin is exact only at |sin(theta5)| = 0. A worst-case FK-error sweep of the two
/// paths against a fixed spherical-wrist arm, over many shoulder/elbow
/// configurations, locates their crossover in the band |sin(theta5)| ~= 2.2e-8 ..
/// 3.1e-8: above it the naive decomposition wins, below it the fold wins. This
/// default sits inside that band. The reference's 1e-6 folds a whole decade where
/// the naive path is more accurate; the swept value caps worst-case near-singular
/// FK error two orders of magnitude lower.
template <typename Scalar>
inline constexpr direction_tolerance<Scalar> default_wrist_singularity_tolerance_v{
    Scalar(2.5e-8)};

namespace detail
{

/// Zero is refused along with the negatives because no analytical gate has a
/// meaning at zero: the back-check accepts a residual strictly below its bound,
/// so a zero there rejects every candidate. Non-finite is tested first so that
/// a NaN beside a negative is named as such.
template <typename Scalar>
std::optional<analytical_failure> tolerance_failure(
    const analytical_tolerances<Scalar>& tolerances) noexcept
{
    const std::array<Scalar, 6> values = {
        tolerances.verification.position(), tolerances.verification.orientation(),
        tolerances.length.value(), tolerances.direction.value(),
        tolerances.shoulder_singularity.value(), tolerances.wrist_singularity.value()};

    if (!std::ranges::all_of(values, [](Scalar value) { return std::isfinite(value); }))
        return analytical_failure::non_finite_input;
    if (!std::ranges::all_of(values, [](Scalar value) { return value > Scalar(0); }))
        return analytical_failure::invalid_tolerance;
    return std::nullopt;
}

}

}

#endif
