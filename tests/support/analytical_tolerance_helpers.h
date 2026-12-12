#ifndef HPP_GUARD_CARTAN_TESTS_SUPPORT_ANALYTICAL_TOLERANCE_HELPERS_H
#define HPP_GUARD_CARTAN_TESTS_SUPPORT_ANALYTICAL_TOLERANCE_HELPERS_H

#include <cartan/analytical/analytical_tolerances.h>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <limits>
#include <optional>

namespace cartan::testing
{

/// The solver's default bundle with only the back-check's thresholds replaced.
template <typename Solver>
analytical_tolerances<typename Solver::scalar_type> verified_to(
    verification_tolerance<typename Solver::scalar_type> verification)
{
    auto tolerances = Solver::default_tolerances();
    tolerances.verification = verification;
    return tolerances;
}

/// Six copies of the solver's default bundle, the i-th with its i-th scalar
/// replaced by value.
template <typename Solver>
std::array<analytical_tolerances<typename Solver::scalar_type>, 6> with_each_field(
    typename Solver::scalar_type value)
{
    using Scalar = typename Solver::scalar_type;
    const auto base = Solver::default_tolerances();
    std::array<analytical_tolerances<Scalar>, 6> bundles = {base, base, base, base, base, base};
    bundles[0].verification = verification_tolerance<Scalar>(value, base.verification.orientation());
    bundles[1].verification = verification_tolerance<Scalar>(base.verification.position(), value);
    bundles[2].length = length_tolerance<Scalar>(value);
    bundles[3].direction = direction_tolerance<Scalar>(value);
    bundles[4].shoulder_singularity = length_tolerance<Scalar>(value);
    bundles[5].wrist_singularity = direction_tolerance<Scalar>(value);
    return bundles;
}

/// The leading arguments are the ones a factory takes between the chain and the
/// tolerances, such as the ortho-parallel solver's parameter set.
template <typename Solver, typename... Leading>
std::optional<analytical_failure> refusal(
    const typename Solver::chain_type& chain,
    const analytical_tolerances<typename Solver::scalar_type>& tolerances,
    const Leading&... leading)
{
    auto solver = Solver::make(chain, leading..., tolerances);
    if (solver)
        return std::nullopt;
    return solver.error().reason;
}

/// A chain the factory's geometry gates refuse shows the tolerance check runs
/// first: every report below would otherwise be degenerate_geometry.
template <typename Solver, typename... Leading>
void check_tolerance_validation(const typename Solver::chain_type& rejected_chain, const Leading&... leading)
{
    using Scalar = typename Solver::scalar_type;
    using limits = std::numeric_limits<Scalar>;
    REQUIRE(refusal<Solver>(rejected_chain, Solver::default_tolerances(), leading...)
        == analytical_failure::degenerate_geometry);

    for (Scalar value : {limits::quiet_NaN(), limits::infinity(), -limits::infinity()})
        for (const auto& bundle : with_each_field<Solver>(value))
            CHECK(refusal<Solver>(rejected_chain, bundle, leading...) == analytical_failure::non_finite_input);
    for (Scalar value : {Scalar(0), Scalar(-1e-6)})
        for (const auto& bundle : with_each_field<Solver>(value))
            CHECK(refusal<Solver>(rejected_chain, bundle, leading...) == analytical_failure::invalid_tolerance);

    auto mixed = with_each_field<Solver>(limits::quiet_NaN())[0];
    mixed.length = length_tolerance<Scalar>(Scalar(-1));
    CHECK(refusal<Solver>(rejected_chain, mixed, leading...) == analytical_failure::non_finite_input);
}

}

#endif
