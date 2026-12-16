#ifndef HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_CANDIDATE_SELECTION_H
#define HPP_GUARD_CARTAN_SERIAL_IK_DETAIL_CANDIDATE_SELECTION_H

#include "cartan/serial/ik/detail/selection_metrics.h"

#include "cartan/serial/ik/ik_status.h"

#include "cartan/serial/chain/joint_state.h"

#include <limits>
#include <utility>
#include <optional>

namespace cartan::detail
{

/// Keeps the best converged candidate and counts the ones that were ranked.
/// Metrics are compared exactly; of two equal ones the lower solver index wins,
/// then the one offered first. The candidate is constructor-initialized beside a
/// flag rather than held in an optional, whose unwritten payload GCC 14 reports
/// as maybe-uninitialized once a runner is inlined into its caller.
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
        , m_held(false)
        , m_best{poison_joint_position<Scalar, N>(), std::numeric_limits<Scalar>::quiet_NaN(), std::nullopt, 0}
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
        if (!m_held || improves_on(objective, offered.metric, m_best.metric) || wins_tie(offered))
        {
            m_held = true;
            m_best = std::move(offered);
        }
    }

    bool empty() const { return !m_held; }

    /// Precondition: not empty().
    const candidate& best() const { return m_best; }

    int ranked() const { return m_ranked; }

private:
    int m_ranked;
    bool m_held;
    candidate m_best;

    bool wins_tie(const candidate& offered) const
    {
        return offered.metric && offered.metric == m_best.metric && offered.solver_index < m_best.solver_index;
    }
};

}

#endif
