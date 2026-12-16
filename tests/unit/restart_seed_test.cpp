/// @file restart_seed_test.cpp
/// @brief Every start of a ranked solve draws seeds that no earlier start has
///        used, also where the policy restarts itself, and a reused runner gives
///        the result of a fresh one.

#include "../support/seed_recorder.h"
#include "../support/kinematics_helpers.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/wrapper/restart_wrapper.h>
#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/catch_template_test_macros.hpp>

#include <set>
#include <memory>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <algorithm>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;
using criteria_t = cartan::convergence_criteria<double>;
using seed_log   = std::vector<std::vector<double>>;
using lm_t       = cartan::lm<chain_t>;
using plm_t      = cartan::projected_lm<chain_t>;

template <typename Policy>
using wrapped = cartan::restart_wrapper<chain_t, Policy>;

const chain_t k_chain = cartan::fixtures::make_ur3e_chain<double>();
const cartan::se3<double> k_unreachable(cartan::so3<double>::identity(), {5, 5, 5});

/// projected_lm that logs the residual at the seed of each of its attempts. With
/// one iteration per attempt every step that leaves it running has just restarted.
struct attempt_logger : plm_t
{
    explicit attempt_logger(std::shared_ptr<seed_log> shared)
        : log(std::move(shared))
    {
    }

    void setup(const chain_t& chain, const cartan::se3<double>& target, const position_t& seed, const criteria_t& criteria)
    {
        plm_t::setup(chain, target, seed, criteria);
        log->back().push_back(error_norm());
    }

    cartan::step_result<double> step(const chain_t& chain, int units)
    {
        const auto stepped = plm_t::step(chain, units);
        if (stepped.status == cartan::ik_status::running)
        {
            log->back().push_back(stepped.metrics.error_norm);
        }
        return stepped;
    }

    std::shared_ptr<seed_log> log;
};

/// Opens a list of its own for each start the runner makes.
template <typename Policy>
struct start_logger : Policy
{
    start_logger(std::shared_ptr<seed_log> shared, Policy policy)
        : Policy(std::move(policy))
        , starts(std::move(shared))
    {
    }

    void setup(const chain_t& chain, const cartan::se3<double>& target, const position_t& seed, const criteria_t& criteria)
    {
        starts->emplace_back();
        Policy::setup(chain, target, seed, criteria);
    }

    std::shared_ptr<seed_log> starts;
};

template <typename Runner>
void set_up(Runner& runner, const criteria_t& criteria, cartan::ik_objective goal, unsigned int halton_seed)
{
    runner.setup(k_chain, k_unreachable, position_t::Constant(0.1), criteria, {.objective = goal, .halton_seed = halton_seed});
}

template <typename Policy>
seed_log logged_starts(Policy policy, const std::shared_ptr<seed_log>& log, unsigned int halton_seed, int budget)
{
    cartan::basic_ik_runner runner{start_logger<Policy>(log, std::move(policy))};
    set_up(runner, {1e-6, 1e-6, 1, budget}, cartan::ik_objective::min_error_norm, halton_seed);
    while (runner.step() == cartan::ik_status::running)
    {
    }
    return *log;
}

std::size_t repeated_from_earlier_starts(const seed_log& starts)
{
    std::set<double> seen;
    std::size_t repeated = 0;
    for (const auto& start : starts)
    {
        repeated += static_cast<std::size_t>(std::ranges::count_if(start, [&](double seed) { return seen.contains(seed); }));
        seen.insert(start.begin(), start.end());
    }
    return repeated;
}

}

TEST_CASE("projected_lm restarts from the elements of the sequence at its offset", "[ik][seed]")
{
    const auto offset = GENERATE(0u, 5u, 1000u);
    const cartan::halton_seed_generator<chain_t> seeds{k_chain, position_t::Zero()};
    plm_t policy;
    policy.set_restart_offset(offset);
    policy.setup(k_chain, k_unreachable, position_t::Zero(), {1e-6, 1e-6, 1, 100});
    for (std::uint32_t i = offset; i < offset + 20; ++i)
    {
        CHECK(policy.next_restart_index() == i);
        const auto reached = cartan::testing::fk_at(k_chain, seeds(i)).end_effector;
        CHECK(policy.step(k_chain, 1).metrics.error_norm == (reached.inverse() * k_unreachable).log().norm());
    }
    CHECK(policy.next_restart_index() == offset + 20);
}

TEST_CASE("No start of a ranked solve over projected_lm repeats a seed of an earlier one", "[ik][runner][multistart][seed]")
{
    const auto halton_seed = GENERATE(42u, 5u, 4294967290u);
    const auto log         = std::make_shared<seed_log>();
    CAPTURE(halton_seed);
    SECTION("alone")
    {
        const auto starts = logged_starts(attempt_logger(log), log, halton_seed, 200);
        REQUIRE(starts.size() == 10);
        CHECK(repeated_from_earlier_starts(starts) == 0);
        CHECK(std::set<double>(starts[1].begin(), starts[1].end()).size() == 21);
    }
    SECTION("wrapped")
    {
        const auto starts = logged_starts(wrapped<attempt_logger>(attempt_logger(log)), log, halton_seed, 1500);
        REQUIRE(starts.size() == 4);
        CHECK(repeated_from_earlier_starts(starts) == 0);
    }
}

TEST_CASE("No start of a ranked solve over a wrapped lm repeats a seed", "[ik][runner][multistart][seed]")
{
    const auto halton_seed = GENERATE(42u, 5u, 4294967290u);
    cartan::testing::seed_recorder<lm_t> recorder;
    cartan::basic_ik_runner runner{wrapped<cartan::testing::seed_recorder<lm_t>>(recorder)};
    set_up(runner, {1e-6, 1e-6, 1, 300}, cartan::ik_objective::min_error_norm, halton_seed);
    runner.solve();

    std::set<std::vector<double>> seeds;
    std::ranges::for_each(*recorder.seeds, [&](const position_t& seed) { seeds.emplace(seed.begin(), seed.end()); });
    CAPTURE(halton_seed);
    REQUIRE(recorder.seeds->size() > 10 * 21);
    CHECK(seeds.size() == recorder.seeds->size());
}

TEMPLATE_TEST_CASE("A runner that solved a ranked problem gives the result of a fresh one", "[ik][runner][multistart][seed]", plm_t, wrapped<lm_t>, wrapped<plm_t>)
{
    const auto goal  = GENERATE(cartan::ik_objective::speed, cartan::ik_objective::min_error_norm);
    const criteria_t criteria{1e-6, 1e-6, 5, 3000};
    cartan::basic_ik_runner<TestType> used;
    set_up(used, criteria, cartan::ik_objective::min_error_norm, 42);
    used.solve();
    set_up(used, criteria, goal, 42);
    const auto again = used.solve();

    cartan::basic_ik_runner<TestType> fresh;
    set_up(fresh, criteria, goal, 42);
    const auto first = fresh.solve();
    REQUIRE_FALSE(first.has_value());
    REQUIRE_FALSE(again.has_value());
    CHECK(again.error().reason == first.error().reason);
    CHECK(again.error().last_q == first.error().last_q);
    CHECK(again.error().last_error_norm == first.error().last_error_norm);
    CHECK(used.iterations() == fresh.iterations());
}
