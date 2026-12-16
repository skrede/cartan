#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_HALTON_SEED_GENERATOR_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_HALTON_SEED_GENERATOR_H

/// Halton sequence seed generator with Beeson-Ames joint wrapping.
///
/// Produces deterministic low-discrepancy seed configurations for multi-start
/// IK by mapping Halton sequences from [0,1]^N to joint limit ranges. Uses
/// Beeson-Ames wrapping to handle past-limit joints via modulo 2pi with
/// fallback to clamping.
///
/// Reference: Beeson & Ames, "TRAC-IK: An Open-Source Library for Improved
/// Solving of Generic Inverse Kinematics", 2015.

#include "cartan/serial/ik/solver/detail/seeding_window.h"

#include "cartan/serial/chain/joint_state.h"
#include "cartan/serial/chain/joint_limits.h"
#include "cartan/serial/chain/chain_concept.h"

#include <array>
#include <cmath>
#include <limits>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <utility>
#include <concepts>

namespace cartan
{

/// Compute a single element of the Halton (van der Corput) sequence.
template <typename Scalar>
constexpr Scalar halton_element(int index, int base)
{
    Scalar result{0};
    Scalar f = Scalar(1) / static_cast<Scalar>(base);
    int i = index;
    while (i > 0)
    {
        result += f * static_cast<Scalar>(i % base);
        i /= base;
        f /= static_cast<Scalar>(base);
    }
    return result;
}

/// Beeson-Ames joint angle wrapping.
///
/// If q is outside [q_min, q_max], wraps modulo 2pi towards the violated
/// limit. Falls back to clamping when the wrapped value lands outside the
/// opposite limit (occurs when the joint range is less than 2pi).
template <typename Scalar>
Scalar wrap_joint_angle(Scalar q, Scalar q_min, Scalar q_max)
{
    constexpr Scalar two_pi = Scalar(2) * std::numbers::pi_v<Scalar>;

    if (q >= q_min && q <= q_max)
        return q;

    if (q < q_min)
    {
        Scalar diff = std::fmod(q_min - q, two_pi);
        Scalar wrapped = q_min - diff + two_pi;
        return (wrapped > q_max) ? q_min : wrapped;
    }

    // q > q_max
    Scalar diff = std::fmod(q - q_max, two_pi);
    Scalar wrapped = q_max + diff - two_pi;
    return (wrapped < q_min) ? q_max : wrapped;
}

/// Deterministic low-discrepancy seed generator for multi-start IK.
///
/// Uses Halton sequences (one per joint dimension, each with a distinct
/// prime base) to generate seed configurations that uniformly cover the
/// joint space. The first `skip_count` entries are dropped to reduce
/// initial correlation between dimensions.
template <chain Chain>
class halton_seed_generator
{
    using Scalar = typename Chain::scalar_type;
    static constexpr int N = Chain::joints;

public:
    using position_type = typename joint_state<Scalar, N>::position_type;

    /// Prime bases for the per-joint Halton sequences.
    ///
    /// The table holds the first 32 primes. Thirty-two comfortably exceeds the
    /// joint count of any physical serial manipulator (industrial arms are at
    /// most seven or eight DOF, and even hyper-redundant research arms rarely
    /// pass twenty), so every realistic chain gets a distinct prime base. The
    /// per-joint lookup wraps modulo the table size, which guarantees an
    /// in-bounds access for any joint count: a chain longer than the table
    /// simply reuses bases. That reuse correlates the affected seed
    /// dimensions, but raw Halton already decorrelates poorly beyond roughly
    /// ten dimensions, and these are multi-start IK seeds rather than a
    /// precision quasi-random sample, so bounded reuse is preferable to either
    /// an out-of-bounds read or an unbounded table.
    static constexpr std::array<int, 32> bases = {
        2,  3,  5,  7,  11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53,
        59, 61, 67, 71, 73, 79, 83, 89, 97, 101, 103, 107, 109, 113, 127, 131};

    /// Drop first 20 entries to reduce initial correlation between dimensions.
    static constexpr int skip_count = 20;

    /// Indices are taken modulo this, so that the index plus the skip fits an int.
    static constexpr std::uint32_t period = static_cast<std::uint32_t>(std::numeric_limits<int>::max() - skip_count);

    /// Construct from a chain (borrows reference; chain must outlive generator)
    /// and the configuration a joint unbounded on both sides is seeded around.
    halton_seed_generator(const Chain& chain, position_type reference)
        : m_chain(chain)
        , m_reference(std::move(reference))
    {
    }

    /// Generate seed configuration for the given restart index (0-based).
    ///
    /// Maps Halton [0,1]^N to joint limits via linear scaling.
    template <std::integral Index>
    position_type operator()(Index index) const
    {
        int n = m_chain.num_joints();
        position_type q;
        if constexpr (N == dynamic)
            q.resize(n);

        // The + 1 skips halton_element(0), which is 0.
        int halton_index = static_cast<int>(static_cast<std::uint32_t>(index) % period) + skip_count + 1;

        for (int j = 0; j < n; ++j)
        {
            // Wrap the base index modulo the table size so any joint count is
            // in-bounds; see the `bases` documentation for the reuse tradeoff.
            const std::size_t base_index = static_cast<std::size_t>(j) % bases.size();
            Scalar h = halton_element<Scalar>(halton_index, bases[base_index]);
            auto lim = m_chain.limits()[static_cast<std::size_t>(j)];
            const auto bounds = cartan::detail::anchor_bounds(lim.position_min(),
                lim.position_max(), cartan::detail::seeding_window(m_chain, j), m_reference[j]);
            q[j] = bounds.lower + h * (bounds.upper - bounds.lower);
        }
        return q;
    }

private:
    const Chain& m_chain;
    position_type m_reference;
};

}

#endif
