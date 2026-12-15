#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_ACTIVE_SET_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_ACTIVE_SET_H

#include "cartan/types.h"

#include <Eigen/Core>

#include <array>
#include <limits>
#include <vector>
#include <cstddef>
#include <type_traits>

namespace cartan
{

/// Square storage for the active (free) joint sub-Hessian. For a compile-time
/// joint count N the storage is max-size-fixed: an N x N capacity buffer held
/// inline (no heap) that is resized to the runtime free-joint count without
/// allocating. Because the operand is still dispatched at runtime size, the
/// factorization operates on the identical n_free x n_free block and yields
/// bit-identical results to the heap-backed dynamic matrix it replaces. For a
/// runtime-DOF chain (N == dynamic) it falls back to the dynamic matrix.
template <typename Scalar, int N>
using free_matrix = std::conditional_t<
    N == dynamic,
    Eigen::MatrixX<Scalar>,
    Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic, 0, N, N>>;

/// Column-vector counterpart of free_matrix (max-size-fixed N x 1 for fixed N).
template <typename Scalar, int N>
using free_vector = std::conditional_t<
    N == dynamic,
    Eigen::VectorX<Scalar>,
    Eigen::Matrix<Scalar, Eigen::Dynamic, 1, 0, N, 1>>;

}

namespace cartan::detail
{

/// The Jacobian columns of the free joints, stored like free_matrix.
template <typename Scalar, int N>
using free_jacobian = std::conditional_t<
    N == dynamic,
    Eigen::Matrix<Scalar, 6, Eigen::Dynamic>,
    Eigen::Matrix<Scalar, 6, Eigen::Dynamic, 0, 6, N>>;

/// The indices of the joints a projected step may move; the rest sit on a bound
/// the step would push them through.
template <int N>
struct active_set
{
    using storage_type = std::conditional_t<
        N == dynamic,
        std::vector<int>,
        std::array<int, static_cast<std::size_t>(N == dynamic ? 1 : N)>>;

    active_set()
        : indices{}
        , count{0}
    {
    }

    int operator[](int i) const
    {
        return indices[static_cast<std::size_t>(i)];
    }

    void push_back(int i)
    {
        if constexpr (N == dynamic)
        {
            indices.push_back(i);
        }
        else
        {
            indices[static_cast<std::size_t>(count)] = i;
        }
        ++count;
    }

    storage_type indices;
    int count;
};

/// g points along steepest descent, the negative of the objective gradient, so a
/// joint on its lower bound is held where g is negative and one on its upper
/// bound where g is positive.
template <int N, typename Position, typename Gradient>
active_set<N> identify_active_set(
    const Position& q, const Position& q_min, const Position& q_max, const Gradient& g)
{
    using scalar_type = typename Position::Scalar;
    constexpr scalar_type tol = std::numeric_limits<scalar_type>::epsilon();
    const int n = static_cast<int>(q.size());
    active_set<N> free_indices;
    if constexpr (N == dynamic)
    {
        free_indices.indices.reserve(static_cast<std::size_t>(n));
    }
    for (int i = 0; i < n; ++i)
    {
        const bool at_lower = q(i) <= q_min(i) + tol;
        const bool at_upper = q(i) >= q_max(i) - tol;
        if (!((at_lower && g(i) < scalar_type(0)) || (at_upper && g(i) > scalar_type(0))))
        {
            free_indices.push_back(i);
        }
    }
    return free_indices;
}

}

#endif
