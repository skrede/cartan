#ifndef HPP_GUARD_CARTAN_TESTS_SUPPORT_SEED_RECORDER_H
#define HPP_GUARD_CARTAN_TESTS_SUPPORT_SEED_RECORDER_H

#include <cartan/serial/ik/ik_status.h>

#include <cartan/serial/ik/concepts/solve_concept.h>

#include <cartan/lie/se3.h>

#include <cartan/serial/chain/joint_state.h>

#include <memory>
#include <vector>
#include <utility>
#include <concepts>

namespace cartan::testing
{

/// The wrapped policy, with a list of the seeds it was set up at. Copies share the list.
template <cartan::solve_policy Policy>
struct seed_recorder : Policy
{
    using chain_type = typename Policy::chain_type;
    using scalar_type = typename Policy::scalar_type;
    using position_type = typename cartan::joint_state<scalar_type, Policy::joints>::position_type;

    seed_recorder()
        requires std::default_initializable<Policy>
        : seed_recorder(Policy{})
    {
    }

    explicit seed_recorder(Policy policy)
        : Policy(std::move(policy))
        , seeds(std::make_shared<std::vector<position_type>>())
    {
    }

    void setup(const chain_type& chain, const cartan::se3<scalar_type>& target, const position_type& seed, const cartan::convergence_criteria<scalar_type>& criteria)
    {
        seeds->push_back(seed);
        Policy::setup(chain, target, seed, criteria);
    }

    std::shared_ptr<std::vector<position_type>> seeds;
};

}

#endif
