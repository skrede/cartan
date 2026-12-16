/// @file restart_damping_test.cpp
/// @brief restart_wrapper goes on searching after an attempt whose damping factor
///        overflowed.

#include "../fixtures/chain_factories.h"

#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/solver/projected_lm.h>
#include <cartan/serial/ik/wrapper/restart_wrapper.h>

#include <cartan/lie/se3.h>
#include <cartan/lie/so3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <cmath>
#include <memory>
#include <vector>
#include <cstddef>
#include <cstdint>
#include <algorithm>

namespace
{

using chain_t = cartan::kinematic_chain<float, 6>;
using plm_t   = cartan::projected_lm<chain_t>;

struct ended_attempt
{
    std::int32_t units;
    float lambda;
};

/// A single attempt per setup, whose stall window leaves the damping factor time to
/// overflow in single precision. Copies share the list of the attempts that ended.
struct attempt_recorder : plm_t
{
    attempt_recorder()
        : plm_t({.stall_window = 20, .max_restarts = 0})
        , ended(std::make_shared<std::vector<ended_attempt>>())
    {
    }

    cartan::step_result<float> step(const chain_t& chain, int units)
    {
        const auto stepped = plm_t::step(chain, units);
        if (stepped.status != cartan::ik_status::running)
        {
            ended->push_back({iterations(), lambda()});
        }
        return stepped;
    }

    std::shared_ptr<std::vector<ended_attempt>> ended;
};

}

TEST_CASE("The wrapper searches on after an attempt whose damping factor overflowed", "[ik][wrapper][restart]")
{
    const cartan::vector3<float> beyond_reach = GENERATE(cartan::vector3<float>(5, 5, 5), cartan::vector3<float>(5, 0, 0), cartan::vector3<float>(0, -5, 0));
    const auto chain                          = cartan::fixtures::make_ur3e_chain<float>();
    const attempt_recorder attempts;
    cartan::restart_wrapper<chain_t, attempt_recorder> wrapper(attempts);
    wrapper.setup(chain, cartan::se3<float>(cartan::so3<float>::identity(), beyond_reach), Eigen::Vector<float, 6>::Constant(0.4F), {1e-4F, 1e-4F, 200, 3000});
    while (wrapper.step(chain, 1).status == cartan::ik_status::running)
    {
    }
    REQUIRE(attempts.ended->size() == 21);
    CHECK(std::ranges::any_of(*attempts.ended, [](const ended_attempt& attempt) { return std::isinf(attempt.lambda); }));
    for (std::size_t i = 0; i < attempts.ended->size(); ++i)
    {
        CAPTURE(i);
        CHECK((*attempts.ended)[i].units > 1);
    }
}
