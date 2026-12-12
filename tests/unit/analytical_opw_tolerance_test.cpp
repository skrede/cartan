#include "../support/kinematics_helpers.h"
#include "../support/analytical_tolerance_helpers.h"

#include "cartan/analytical.h"
#include "cartan/serial_chain.h"

#include "../fixtures/opw_chains.h"
#include "../fixtures/chain_factories.h"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>

using namespace cartan;

namespace
{

using kr6_solver = opw_6r_solver<decltype(fixtures::make_kr6_r900_opw_chain<double>())>;

template <typename Scalar>
void check_opw_tolerance_validation()
{
    testing::check_tolerance_validation<opw_6r_solver<kinematic_chain<Scalar, 3>>>(
        fixtures::make_3r_planar_chain<Scalar>(), fixtures::kr6_r900_opw_parameters<Scalar>());
}

}

// A three-joint chain is refused by the first geometry gate, so every report
// shows the tolerance check ran before it.
TEST_CASE("OPW: make() refuses a non-finite tolerance as such and a zero or "
          "negative one as invalid, before any geometry check")
{
    check_opw_tolerance_validation<double>();
    check_opw_tolerance_validation<float>();
}

TEST_CASE("OPW: the default wrist fold threshold is the measured crossover value")
{
    CHECK(kr6_solver::default_tolerances().wrist_singularity.value() == 2.5e-8);
    CHECK(kr6_solver::default_singularity_tolerance == 2.5e-8);
    using float_solver = opw_6r_solver<decltype(fixtures::make_kr6_r900_opw_chain<float>())>;
    CHECK(float_solver::default_tolerances().wrist_singularity.value() == 2.5e-8f);
}

// A pose 1e-4 off the wrist-singular locus. At the default threshold the naive
// decomposition answers it; a threshold above the offset folds the wrist, and
// the pinned theta4 then misses the default back-check.
TEST_CASE("OPW: the wrist fold reads wrist_singularity, and widening the back-check "
          "does not move it")
{
    auto chain = fixtures::make_kr6_r900_opw_chain<double>();
    auto params = fixtures::kr6_r900_opw_parameters<double>();
    Eigen::Vector<double, 6> q;
    q << 0.3, -0.4, 0.5, 0.2, 1e-4, 0.1;
    const auto target = testing::fk_at(chain, q).end_effector;
    auto solve_with = [&](const analytical_tolerances<double>& tolerances)
    { return kr6_solver::make(chain, params, tolerances)->solve(target); };

    const auto naive = solve_with(kr6_solver::default_tolerances());
    REQUIRE(naive.has_value());

    const auto widened = solve_with(testing::verified_to<kr6_solver>(verification_tolerance<double>(3e-3, 3e-3)));
    REQUIRE(widened.has_value());
    REQUIRE(widened->count == naive->count);
    for (std::size_t i = 0; i < static_cast<std::size_t>(naive->count); ++i)
        CHECK(widened->solutions[i] == naive->solutions[i]);

    auto folding = kr6_solver::default_tolerances();
    folding.wrist_singularity = direction_tolerance<double>(3e-4);
    const auto folded = solve_with(folding);
    REQUIRE(folded.has_value());
    CHECK(folded->count < naive->count);
}
