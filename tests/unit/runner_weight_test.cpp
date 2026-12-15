/// @file runner_weight_test.cpp
/// @brief A weight given to the runner reaches every policy and every start it
///        makes, a later setup without one forgets it, and a malformed one is refused.

#include "../support/kinematics_helpers.h"

#include "../fixtures/ur5_like_chain.h"

#include <cartan/serial/ik/solvers.h>
#include <cartan/serial/ik/ik_status.h>
#include <cartan/serial/ik/basic_ik_runner.h>
#include <cartan/serial/ik/solver/newton_raphson.h>
#include <cartan/serial/ik/solver/detail/halton_seed_generator.h>

#include <cartan/serial/ik/policy/error_weight.h>

#include <cartan/lie/se3.h>
#include <cartan/serial/chain/kinematic_chain.h>

#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_template_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <limits>
#include <memory>
#include <vector>
#include <utility>
#include <algorithm>

namespace
{

using chain_t    = cartan::kinematic_chain<double, 6>;
using pose_t     = cartan::se3<double>;
using position_t = Eigen::Vector<double, 6>;
using weight_t   = cartan::error_weight<double>;
using criteria_t = cartan::convergence_criteria<double>;
using plm_t      = cartan::projected_lm<chain_t>;
using lbfgsb_t   = cartan::lbfgsb<chain_t>;
using newton_t   = cartan::newton_raphson<chain_t>;
using wrapped_t  = cartan::restart_wrapper<chain_t, plm_t>;

struct problem
{
    chain_t chain       = cartan::fixtures::make_ur5_like_chain<double>();
    pose_t target       = cartan::testing::fk_at(chain, position_t{0.3, -0.5, 0.8, 0.1, -0.4, 0.7}).end_effector;
    position_t seed     = position_t::Zero();
    criteria_t criteria = {1e-6, 1e-6, 200, 1200};

    cartan::vector6<double> residual_at(const position_t& q) const
    {
        return (target.inverse() * cartan::testing::fk_at(chain, q).end_effector).log();
    }
};

const cartan::solver_options<double> k_ranked{.objective = cartan::ik_objective::min_error_norm};

/// Records the linear weight of each weighted start.
struct recording_policy : plm_t
{
    using plm_t::setup;

    void setup(const chain_t& chain, const pose_t& target, const position_t& seed, const criteria_t& criteria, const weight_t& weight)
    {
        starts->push_back(weight.weights(5));
        plm_t::setup(chain, target, seed, criteria, weight);
    }

    std::shared_ptr<std::vector<double>> starts = std::make_shared<std::vector<double>>();
};

template <typename Runner, typename Chain>
concept accepts_weight_with = requires(Runner runner, Chain chain, problem posed)
{
    runner.setup(std::forward<Chain>(chain), posed.target, posed.seed, posed.criteria, {}, weight_t{});
};

weight_t linear_weight(double linear)
{
    weight_t weight{};
    weight.weights.tail<3>().setConstant(linear);
    return weight;
}

/// The starts the runner makes under an objective that ranks, driven by hand.
std::vector<lbfgsb_t> converged_starts(const problem& posed, const weight_t& weight)
{
    const cartan::halton_seed_generator<chain_t> seeds{posed.chain, posed.seed};
    std::vector<lbfgsb_t> converged;
    int restart = static_cast<int>(k_ranked.halton_seed);
    int spare   = posed.criteria.max_total_work_units;
    for (position_t seed = posed.seed; spare > 0; seed = seeds(restart++))
    {
        lbfgsb_t policy;
        policy.setup(posed.chain, posed.target, seed, posed.criteria, weight);
        while (policy.status() == cartan::ik_status::running && spare > 0)
        {
            spare -= policy.step(posed.chain, 1).metrics.units_consumed;
        }
        if (policy.converged())
        {
            converged.push_back(policy);
        }
    }
    return converged;
}

}

TEMPLATE_TEST_CASE("The first step of a weighted runner is that of the weighted policy", "[ik][runner][weight]", plm_t, lbfgsb_t, newton_t, wrapped_t)
{
    const problem posed;
    const auto driven = [&](int units, auto&&... weight)
    {
        TestType policy;
        policy.setup(posed.chain, posed.target, posed.seed, posed.criteria, weight...);
        policy.step(posed.chain, units);
        return policy;
    };
    cartan::basic_ik_runner<TestType> runner;
    runner.setup(posed.chain, posed.target, posed.seed, posed.criteria, {}, linear_weight(10.0));
    runner.step();
    CHECK(runner.error_norm() == driven(1, linear_weight(10.0)).error_norm());
    CHECK(runner.error_norm() != driven(1).error_norm());

    runner.setup(posed.chain, posed.target, posed.seed, posed.criteria);
    runner.step();
    CHECK(runner.error_norm() == driven(1).error_norm());
    CHECK(driven(1200).error_norm() == driven(1200, weight_t{}).error_norm());
    CHECK(driven(1200).solution() == driven(1200, weight_t{}).solution());
}

TEST_CASE("A multistart returns the best of the starts under its own weight by the raw residual", "[ik][runner][weight][multistart]")
{
    const problem posed;
    cartan::basic_ik_runner<lbfgsb_t> runner;
    const auto check_against = [&](const std::vector<lbfgsb_t>& starts)
    {
        const auto solved = runner.solve();
        const auto best   = std::ranges::min_element(starts, {}, &lbfgsb_t::error_norm);
        REQUIRE(solved.has_value());
        CHECK(starts.size() >= 2);
        CHECK(solved->candidates_ranked == std::ssize(starts));
        CHECK(solved->solution.position == best->solution());
        CHECK_THAT(solved->selection_metric.value(), Catch::Matchers::WithinAbs(posed.residual_at(best->solution()).norm(), 1e-14));
        return best->solution();
    };
    runner.setup(posed.chain, posed.target, posed.seed, posed.criteria, k_ranked, linear_weight(10.0));
    const position_t weighted = check_against(converged_starts(posed, linear_weight(10.0)));
    runner.setup(posed.chain, posed.target, posed.seed, posed.criteria, k_ranked);
    const position_t unweighted = check_against(converged_starts(posed, weight_t{}));
    CHECK(weighted != unweighted);
}

TEST_CASE("Every start of a search and of a race is given the weight", "[ik][runner][weight][multistart]")
{
    const problem posed;
    const recording_policy searching, racing;
    cartan::basic_ik_runner<recording_policy> search{searching};
    cartan::basic_ik_runner<recording_policy, recording_policy> race{racing, racing};

    search.setup(posed.chain, posed.target, posed.seed, posed.criteria, k_ranked, linear_weight(10.0));
    search.solve();
    CHECK(searching.starts->size() > 3);
    CHECK(std::ranges::count(*searching.starts, 10.0) == std::ssize(*searching.starts));
    race.setup(posed.chain, posed.target, posed.seed, posed.criteria, k_ranked, linear_weight(10.0));
    CHECK(*racing.starts == std::vector{10.0, 10.0});
}

TEST_CASE("A weighted race meets the raw tolerances", "[ik][runner][weight][race]")
{
    const problem posed;
    cartan::dual_ik_runner<chain_t> runner;
    runner.setup(posed.chain, posed.target, posed.seed, posed.criteria, {}, linear_weight(GENERATE(0.1, 10.0)));
    const auto solved = runner.solve();
    REQUIRE(solved.has_value());
    const auto residual = posed.residual_at(solved->solution.position);
    CHECK(residual.head<3>().norm() < posed.criteria.orientation_tol);
    CHECK(residual.tail<3>().norm() < posed.criteria.position_tol);
}

TEST_CASE("A malformed weight and a temporary chain are refused", "[ik][runner][weight][refusal]")
{
    const problem posed;
    const recording_policy policy;
    const double bad = GENERATE(-1.0, std::numeric_limits<double>::quiet_NaN());
    cartan::basic_ik_runner<recording_policy, recording_policy> runner{policy, policy};
    runner.setup(posed.chain, posed.target, posed.seed, posed.criteria, {}, linear_weight(bad));
    CHECK(std::ranges::count(runner.policy_statuses(), runner.status()) == 2);
    const auto refused = runner.solve();
    REQUIRE_FALSE(refused.has_value());
    CHECK(refused.error().reason == (bad < 0.0 ? cartan::ik_failure::invalid_tolerance : cartan::ik_failure::non_finite_input));
    CHECK(refused.error().last_q.array().isNaN().all());
    CHECK(policy.starts->empty());
    CHECK(runner.iterations() == 0);

    STATIC_REQUIRE(accepts_weight_with<cartan::dual_ik_runner<chain_t>, const chain_t&>);
    STATIC_REQUIRE_FALSE(accepts_weight_with<cartan::dual_ik_runner<chain_t>, chain_t>);
}
