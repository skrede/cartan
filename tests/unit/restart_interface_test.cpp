/// @file restart_interface_test.cpp
/// @brief The offset into the seed sequence is optional: a policy without it is
///        seeded as the runner and the wrapper always did, alone and in a race.

#include "../support/seed_recorder.h"
#include "../support/scripted_policy.h"

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/lm.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/solver/newton_raphson.h>
#include <cartan/serial/ik/wrapper/restart_wrapper.h>
#include <cartan/serial/ik/concepts/solve_concept.h>
#include <cartan/serial/ik/detail/restart_sequence.h>
#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <vector>
#include <cstddef>
#include <cstdint>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using position_t = Eigen::Vector<double, 6>;
using lm_t       = cartan::lm<chain_t>;
using plm_t      = cartan::projected_lm<chain_t>;
using newton_t   = cartan::newton_raphson<chain_t>;
using scripted_t = cartan::testing::scripted_policy<chain_t>;
using plain_t    = cartan::testing::seed_recorder<scripted_t>;

template <typename Policy>
using wrapped = cartan::restart_wrapper<chain_t, Policy>;

template <typename Policy>
concept offset_free_policy = cartan::solve_policy<Policy> && !cartan::detail::offset_restart_policy<Policy>;

static_assert(offset_free_policy<lm_t>);
static_assert(offset_free_policy<newton_t>);
static_assert(offset_free_policy<scripted_t>);
static_assert(cartan::detail::offset_restart_policy<plm_t>);
static_assert(cartan::detail::offset_restart_policy<wrapped<lm_t>>);
static_assert(cartan::detail::offset_restart_policy<wrapped<plm_t>>);
static_assert(cartan::detail::offset_restart_policy<wrapped<scripted_t>>);

const position_t k_seed = position_t::Constant(0.1);
const cartan::se3<double> k_unreachable(cartan::so3<double>::identity(), {5, 5, 5});

/// Every attempt fails after one unit.
plain_t failing_policy()
{
    return plain_t(scripted_t({{cartan::ik_status::stalled, position_t::Zero(), 1.0, 1}}));
}

/// Fails every attempt, and claims seven restarts in the first and two in each later one.
struct restarting_policy : scripted_t
{
    restarting_policy()
        : scripted_t({{cartan::ik_status::stalled, position_t::Zero(), 1.0, 1}})
        , used(0)
        , offset(0)
    {
    }

    void setup(const chain_t& chain, const cartan::se3<double>& target, const position_t& seed, const cartan::convergence_criteria<double>& criteria)
    {
        used = used == 0 ? 7 : 2;
        scripted_t::setup(chain, target, seed, criteria);
    }

    void set_restart_offset(std::uint32_t first) { offset = first; }

    std::uint32_t next_restart_index() const { return offset + used; }

    std::uint32_t used;
    std::uint32_t offset;
};

template <typename Runner>
void run(Runner& runner, const chain_t& chain, cartan::ik_objective goal, int budget)
{
    runner.setup(chain, k_unreachable, k_seed, {1e-6, 1e-6, 5, budget}, {.objective = goal, .halton_seed = 42});
    runner.solve();
}

void check_seeds(const std::vector<position_t>& seeds, const chain_t& chain, std::uint32_t first_index)
{
    const cartan::halton_seed_generator<chain_t> generator{chain, k_seed};
    CHECK(seeds.front() == k_seed);
    for (std::size_t i = 1; i < seeds.size(); ++i)
    {
        CAPTURE(i);
        CHECK(seeds[i] == generator(first_index + static_cast<std::uint32_t>(i) - 1));
    }
}

}

TEST_CASE("A policy without an offset starts again at the elements from halton_seed on", "[ik][runner][seed]")
{
    const auto chain  = cartan::fixtures::make_ur3e_chain<double>();
    const auto policy = failing_policy();
    cartan::basic_ik_runner runner{policy};
    run(runner, chain, cartan::ik_objective::min_error_norm, 12);
    REQUIRE(policy.seeds->size() == 12);
    check_seeds(*policy.seeds, chain, 42);
}

TEST_CASE("A race seeds a policy with an offset and one without it alike", "[ik][runner][seed]")
{
    const auto goal     = GENERATE(cartan::ik_objective::speed, cartan::ik_objective::min_error_norm);
    const auto chain    = cartan::fixtures::make_ur3e_chain<double>();
    const auto expected = cartan::halton_seed_generator<chain_t>{chain, k_seed}(42);
    const auto plain    = failing_policy();
    const cartan::testing::seed_recorder<plm_t> restarting;

    cartan::basic_ik_runner plain_first{plain, restarting};
    run(plain_first, chain, goal, 50);
    cartan::basic_ik_runner plain_last{restarting, plain};
    run(plain_last, chain, goal, 50);
    CHECK(*plain.seeds == std::vector<position_t>{k_seed, expected});
    CHECK(*restarting.seeds == std::vector<position_t>{expected, k_seed});
}

TEST_CASE("The wrapper restarts a policy without an offset from its own", "[ik][wrapper][seed]")
{
    const auto offset = GENERATE(0u, 100u);
    const auto chain  = cartan::fixtures::make_ur3e_chain<double>();
    const auto policy = failing_policy();
    wrapped<plain_t> wrapper(policy);
    wrapper.set_restart_offset(offset);
    wrapper.setup(chain, k_unreachable, k_seed, {1e-6, 1e-6, 5, 100});
    while (wrapper.step(chain, 1).status == cartan::ik_status::running)
    {
    }
    REQUIRE(policy.seeds->size() == 21);
    CHECK(wrapper.next_restart_index() == offset + 20);
    check_seeds(*policy.seeds, chain, offset);
}

TEST_CASE("The wrapper counts the restarts of every attempt of its inner policy", "[ik][wrapper][seed]")
{
    const auto chain = cartan::fixtures::make_ur3e_chain<double>();
    wrapped<restarting_policy> wrapper;
    wrapper.set_restart_offset(100);
    wrapper.setup(chain, k_unreachable, k_seed, {1e-6, 1e-6, 5, 100});
    CHECK(wrapper.next_restart_index() == 107);
    wrapper.step(chain, 1);
    CHECK(wrapper.restarts() == 1);
    CHECK(wrapper.next_restart_index() == 107);
}

TEST_CASE("A wrapper set up again begins the seed sequence anew", "[ik][wrapper][seed]")
{
    const auto chain = cartan::fixtures::make_ur3e_chain<double>();
    const cartan::convergence_criteria<double> criteria{1e-6, 1e-6, 5, 100};
    wrapped<plm_t> used;
    used.setup(chain, k_unreachable, k_seed, criteria);
    used.step(chain, 200);
    REQUIRE(used.restarts() == 1);
    REQUIRE(used.next_restart_index() == 20);
    used.setup(chain, k_unreachable, k_seed, criteria);

    wrapped<plm_t> fresh;
    fresh.setup(chain, k_unreachable, k_seed, criteria);
    CHECK(used.next_restart_index() == fresh.next_restart_index());
}
