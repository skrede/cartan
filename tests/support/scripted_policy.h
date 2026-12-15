#ifndef HPP_GUARD_CARTAN_TESTS_SUPPORT_SCRIPTED_POLICY_H
#define HPP_GUARD_CARTAN_TESTS_SUPPORT_SCRIPTED_POLICY_H

#include <cartan/serial/ik/ik_status.h>

#include <cartan/serial/ik/detail/setup_validation.h>

#include <cartan/serial/ik/policy/limits_policy.h>

#include <cartan/lie/se3.h>

#include <cartan/serial/chain/joint_state.h>
#include <cartan/serial/chain/chain_concept.h>

#include <vector>
#include <cstddef>
#include <utility>
#include <algorithm>

namespace cartan::testing
{

template <cartan::chain Chain>
struct scripted_attempt
{
    cartan::ik_status status;
    typename cartan::joint_state<typename Chain::scalar_type, Chain::joints>::position_type position;
    typename Chain::scalar_type residual;
    int units;
};

/// A solve policy that computes nothing and plays back the outcomes it is given,
/// one per setup(); the last one repeats. An attempt runs until it has billed its
/// units, one whose status is `running` never ends, and one whose status refuses
/// a setup reports it at once.
template <cartan::chain Chain>
class scripted_policy
{
public:
    using chain_type = Chain;
    using scalar_type = typename Chain::scalar_type;
    using limits_type = cartan::no_limits;
    using attempt_type = scripted_attempt<Chain>;
    using position_type = typename cartan::joint_state<scalar_type, Chain::joints>::position_type;
    static constexpr int joints = Chain::joints;

    /// Precondition: `attempts` is not empty.
    explicit scripted_policy(std::vector<attempt_type> attempts)
        : m_billed(0)
        , m_next(0)
        , m_current(0)
        , m_status(cartan::ik_status::not_initialized)
        , m_attempts(std::move(attempts))
    {
    }

    void setup(const Chain&, const cartan::se3<scalar_type>&, const position_type&, const cartan::convergence_criteria<scalar_type>&)
    {
        m_current = std::min(m_next, m_attempts.size() - 1);
        ++m_next;
        m_billed = 0;
        m_status = cartan::detail::is_setup_failure(attempt().status) ? attempt().status : cartan::ik_status::running;
    }

    cartan::step_result<scalar_type> step(const Chain&, int n)
    {
        if (m_status != cartan::ik_status::running)
        {
            return {m_status, {0, error_norm()}};
        }
        const bool endless = attempt().status == cartan::ik_status::running;
        const int units = endless ? n : std::min(n, attempt().units - m_billed);
        m_billed += units;
        if (m_billed == attempt().units)
        {
            m_status = attempt().status;
        }
        return {m_status, {units, error_norm()}};
    }

    void abort() { m_status = cartan::ik_status::aborted; }

    bool converged() const { return m_status == cartan::ik_status::converged; }

    cartan::ik_status status() const { return m_status; }

    int iterations() const { return m_billed; }

    scalar_type error_norm() const { return attempt().residual; }

    const position_type& solution() const { return attempt().position; }

private:
    int m_billed;
    std::size_t m_next;
    std::size_t m_current;
    cartan::ik_status m_status;
    std::vector<attempt_type> m_attempts;

    const attempt_type& attempt() const { return m_attempts[m_current]; }
};

}

#endif
