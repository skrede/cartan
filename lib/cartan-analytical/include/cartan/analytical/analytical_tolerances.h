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
/// implementation's hardcoded 1e-6. Over 1000 KR6 R900 configurations at
/// |sin(theta5)| >= 1e-7 the naive theta4/theta6 atan2 decomposition stays below
/// 2.2e-8 worst-case FK error, while the fold's pinned theta4 = 0 leaves an
/// O(|sin(theta5)|) residual of 2e-7 to 2e-6. Nearer the locus the compared
/// sqrt(1 - m^2) is quantized in double to 0 or sqrt(k) * 2^-26 (1.49e-8,
/// 2.11e-8, 2.58e-8, ...). Folding wins only below a true |sin(theta5)| of
/// about 1.5e-8 (4.8e-8 against up to 6e-7 at 1e-9), but such poses can compute
/// above 3.2e-8, as do poses near 4e-8 where the naive path wins, so no
/// threshold isolates them. This default folds the first three levels; on the
/// sweep it lowers no worst case by more than 8% against folding only an exact
/// zero, and raises it by up to 1.5x between 2e-8 and 6e-8.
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
