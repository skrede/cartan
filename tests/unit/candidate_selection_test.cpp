/// @file candidate_selection_test.cpp
/// @brief The rule that keeps the best converged candidate and counts the ranked
///        ones, on its own and as a race applies it.

#include "../support/scripted_policy.h"
#include "../support/kinematics_helpers.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/basic_ik_runner.h>

#include <cartan/serial/ik/detail/candidate_selection.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <vector>
#include <optional>

namespace
{

using chain_t     = cartan::kinematic_chain<double, 6>;
using position_t  = Eigen::Vector<double, 6>;
using scripted_t  = cartan::testing::scripted_policy<chain_t>;
using selection_t = cartan::detail::candidate_selection<double, 6>;
using objective   = cartan::ik_objective;

using scripted_race = cartan::basic_ik_runner<scripted_t, scripted_t, scripted_t>;

struct offered
{
    std::optional<double> metric;
    int solver_index;
};

selection_t after(objective goal, const std::vector<offered>& offers)
{
    selection_t selection;
    for (std::size_t i = 0; i < offers.size(); ++i)
    {
        selection.offer(goal, {position_t::Constant(static_cast<double>(i)), 1e-9, offers[i].metric, offers[i].solver_index});
    }
    return selection;
}

scripted_t scripted(cartan::ik_status status, double joint_angle, double residual, int units)
{
    return scripted_t({{status, position_t::Constant(joint_angle), residual, units}});
}

void set_up(scripted_race& race, const chain_t& chain, objective goal)
{
    race.setup(chain, cartan::se3<double>::identity(), position_t::Zero(), {1e-6, 1e-6, 100, 100}, {.objective = goal});
}

}

TEST_CASE("The best candidate is kept, the lower solver index on a tie, and one without a metric only as a fallback", "[ik][selection]")
{
    struct row
    {
        objective goal;
        std::vector<offered> offers;
        int kept;
        int ranked;
    };
    const auto tried = GENERATE(row{objective::min_error_norm, {{0.2, 0}, {0.1, 0}, {0.3, 0}}, 1, 3},
                                row{objective::max_manipulability, {{0.2, 0}, {0.1, 0}, {0.3, 0}}, 2, 3},
                                row{objective::min_error_norm, {{0.1, 0}, {0.1, 0}}, 0, 2},
                                row{objective::min_error_norm, {{0.1, 0}, {0.1, 1}}, 0, 2},
                                row{objective::max_isotropy, {{0.1, 1}, {0.1, 0}}, 1, 2},
                                row{objective::max_isotropy, {{std::nullopt, 0}}, 0, 0},
                                row{objective::max_isotropy, {{std::nullopt, 1}, {std::nullopt, 0}}, 0, 0},
                                row{objective::max_isotropy, {{std::nullopt, 0}, {0.1, 1}}, 1, 1},
                                row{objective::max_isotropy, {{0.1, 1}, {std::nullopt, 0}}, 0, 1});
    const auto selection = after(tried.goal, tried.offers);
    REQUIRE(selection.best().has_value());
    CHECK(selection.best()->q(0) == tried.kept);
    CHECK(selection.ranked() == tried.ranked);
}

TEST_CASE("A selection that was offered nothing holds nothing", "[ik][selection]")
{
    CHECK_FALSE(selection_t{}.best().has_value());
    CHECK(selection_t{}.ranked() == 0);
}

TEST_CASE("A race counts the policies that converged, and a tie goes to the policy listed first", "[ik][selection][race]")
{
    using enum cartan::ik_status;
    const auto chain        = cartan::fixtures::make_ur5_like_chain<double>();
    const double residual   = GENERATE(1e-8, 1e-9);
    const int rounds        = GENERATE(0, 1, 7);
    const bool first_is_tie = residual == 1e-8;
    scripted_race race(scripted(converged, 1.0, 1e-8, 4), scripted(converged, 2.0, residual, 3), scripted(stalled, 3.0, 0.0, 1));
    set_up(race, chain, objective::min_error_norm);
    while (rounds > 0 && race.step_n(rounds) == running)
    {
    }

    const auto solved = race.solve();
    REQUIRE(solved.has_value());
    CHECK(solved->candidates_ranked == 2);
    CHECK(solved->solver_index == (first_is_tie ? 0 : 1));
    CHECK(solved->solution.position(0) == (first_is_tie ? 1.0 : 2.0));
    CHECK(race.iterations() == 8);
}

TEST_CASE("A race under speed ranks nothing and ends in the round that reached the target", "[ik][selection][race]")
{
    using enum cartan::ik_status;
    const auto chain = cartan::fixtures::make_ur5_like_chain<double>();
    scripted_race race(scripted(running, 1.0, 0.1, 1), scripted(converged, 2.0, 0.0, 2), scripted(converged, 3.0, 0.0, 2));
    set_up(race, chain, objective::speed);
    CHECK(race.step() == running);
    CHECK(race.step() == converged);
    CHECK(race.iterations() == 5);

    race.abort();
    const auto solved = race.solve();
    REQUIRE(solved.has_value());
    CHECK(solved->solver_index == 1);
    CHECK(solved->candidates_ranked == 0);
}
