#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_CANDIDATE_SELECTION_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_CANDIDATE_SELECTION_H

#include "cartan/serial/ik/detail/selection_metrics.h"

#include "cartan/serial/ik/ik_status.h"

#include "cartan/serial/chain/joint_state.h"

#include <utility>
#include <optional>

namespace cartan::detail
{

/// Keeps the best converged candidate and counts the ones that were ranked.
/// Metrics are compared exactly; of two equal ones the lower solver index wins,
/// then the one offered first.
template <typename Scalar, int N>
class candidate_selection
{
public:
    /// The residual travels with the configuration it was measured at: the policy
    /// that produced it may have started again since.
    struct candidate
    {
        typename joint_state<Scalar, N>::position_type q;
        Scalar error_norm;
        std::optional<Scalar> metric;
        int solver_index;
    };

    candidate_selection()
        : m_ranked(0)
    {
    }

    /// The first candidate without a metric is kept until a ranked one arrives,
    /// because a solve that converged has to return a configuration.
    void offer(ik_objective objective, candidate offered)
    {
        if (offered.metric)
        {
            ++m_ranked;
        }
        if (!m_best || improves_on(objective, offered.metric, m_best->metric) || wins_tie(offered))
        {
            m_best = std::move(offered);
        }
    }

    const std::optional<candidate>& best() const { return m_best; }

    int ranked() const { return m_ranked; }

private:
    int m_ranked;
    std::optional<candidate> m_best;

    bool wins_tie(const candidate& offered) const
    {
        return offered.metric && offered.metric == m_best->metric && offered.solver_index < m_best->solver_index;
    }
};

}

#endif
