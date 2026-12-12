#include "../support/kinematics_helpers.h"
#include "../support/analytical_tolerance_helpers.h"

#include "cartan/analytical.h"
#include "cartan/serial_chain.h"

#include "../fixtures/chain_factories.h"

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <random>
#include <vector>
#include <numbers>
#include <algorithm>

using namespace cartan;

// Solve and re-verify at the same 1e-9 bar the OPW round-trip uses: the closed
// form never gets to grade its own homework, every returned branch is checked
// by an independent forward map.
static constexpr double check_tolerance = 1e-9;
static constexpr verification_tolerance<double> acceptance(check_tolerance, check_tolerance);

// Worst of position and orientation reconstruction error of q against target.
template <typename Chain>
static double fk_error(const Chain& chain,
                       const Eigen::Vector<double, 6>& q,
                       const se3<double>& target)
{
    auto fk = testing::fk_at(chain, q);
    const double pe =
        (fk.end_effector.translation() - target.translation()).norm();
    const double oe = (fk.end_effector.rotation().inverse()
        * target.rotation()).log().norm();
    return std::max(pe, oe);
}

TEST_CASE("IRB120: the reconciled chain factory is a spherical wrist Pieper "
          "admits")
{
    auto chain = fixtures::make_abb_irb120_chain<double>();
    using solver_type = pieper_6r_solver<decltype(chain)>;
    auto solver = solver_type::make(chain, testing::verified_to<solver_type>(acceptance));

    // Before the wrist-center reconciliation axes 4,5,6 missed a common point
    // and this gate rejected the chain; now it passes.
    REQUIRE(solver.has_value());
}

TEST_CASE("IRB120: reconciled-geometry FK accuracy over a workspace-spanning "
          "sample")
{
    auto chain = fixtures::make_abb_irb120_chain<double>();
    using solver_type = pieper_6r_solver<decltype(chain)>;
    auto solver = solver_type::make(chain, testing::verified_to<solver_type>(acceptance));
    REQUIRE(solver.has_value());

    std::mt19937_64 rng(0xABB120ull);
    std::uniform_real_distribution<double> angle(
        -std::numbers::pi, std::numbers::pi);

    constexpr int samples = 1200;
    double worst = 0.0;
    for (int t = 0; t < samples; ++t)
    {
        Eigen::Vector<double, 6> q_known;
        for (int k = 0; k < 6; ++k)
            q_known(k) = angle(rng);

        auto target = testing::fk_at(chain, q_known).end_effector;
        auto result = solver->solve(target);

        INFO("sample " << t << " q_known = " << q_known.transpose());
        REQUIRE(result.has_value());
        REQUIRE(result->count >= 1);

        for (int i = 0; i < result->count; ++i)
        {
            const auto& sol = result->solutions[static_cast<std::size_t>(i)];
            for (int k = 0; k < 6; ++k)
                CHECK_FALSE(std::isnan(sol(k)));
            const double e = fk_error(chain, sol, target);
            worst = std::max(worst, e);
            CHECK(e < check_tolerance);
        }
    }
    INFO("worst per-call FK error = " << worst);
    CHECK(worst < check_tolerance);
}

TEST_CASE("IRB120: reconciled chain and static factory agree on FK away from "
          "home")
{
    auto kc = fixtures::make_abb_irb120_chain<double>();
    auto sc = fixtures::make_abb_irb120_static<double>();

    std::array<Eigen::Vector<double, 6>, 5> configs = {{
        {0.3, -0.2, 0.4, 0.1, -0.3, 0.2},
        {0.5, -0.4, 0.3, -0.2, 0.1, 0.4},
        {-0.3, 0.2, -0.4, 0.5, -0.1, 0.3},
        {0.1, -0.1, 0.1, -0.1, 0.1, -0.1},
        {1.0, 0.6, -0.7, 0.9, -1.1, 0.5}
    }};

    constexpr double tol = 1e-12;
    for (const auto& q : configs)
    {
        auto a = testing::fk_at(kc, q).end_effector;
        auto b = testing::fk_at(sc, q).end_effector;
        const double pe = (a.translation() - b.translation()).norm();
        const double oe =
            (a.rotation().inverse() * b.rotation()).log().norm();
        CHECK(pe < tol);
        CHECK(oe < tol);
    }
}

template <typename Chain, typename Solver>
static std::vector<int> refused_poses(const Chain& chain, const Solver& solver)
{
    std::mt19937_64 rng(7);
    std::uniform_real_distribution<double> angle(-std::numbers::pi, std::numbers::pi);
    std::vector<int> refused;
    for (int t = 0; t < 2048; ++t)
    {
        Eigen::Vector<double, 6> q;
        for (int k = 0; k < 6; ++k)
            q(k) = angle(rng);
        if (!solver.solve(testing::fk_at(chain, q).end_effector))
            refused.push_back(t);
    }
    return refused;
}

TEST_CASE("IRB120: widening the back-check alone refuses no pose the default "
          "solves")
{
    auto chain = fixtures::make_abb_irb120_chain<double>();
    using solver_type = pieper_6r_solver<decltype(chain)>;
    auto at_default = solver_type::make(chain);
    auto at_widened = solver_type::make(chain,
        testing::verified_to<solver_type>(verification_tolerance<double>(3e-3, 3e-3)));
    REQUIRE(at_default.has_value());
    REQUIRE(at_widened.has_value());

    const std::vector<int> by_default = refused_poses(chain, *at_default);
    const std::vector<int> by_widened = refused_poses(chain, *at_widened);
    INFO("refused at default " << by_default.size() << ", widened " << by_widened.size());
    CHECK(std::includes(by_default.begin(), by_default.end(),
        by_widened.begin(), by_widened.end()));
}
