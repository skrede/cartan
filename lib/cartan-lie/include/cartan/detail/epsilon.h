#ifndef HPP_GUARD_CARTAN_DETAIL_EPSILON_H
#define HPP_GUARD_CARTAN_DETAIL_EPSILON_H

#include <cartan/detail/compat.h>

#include <cmath>
#include <limits>
#include <cstdint>
#include <type_traits>

namespace cartan::detail
{

// Heron's method (Newton's iteration for the square root), for a constant
// expression where std::sqrt is not constexpr. The bound stops a last-digit
// oscillation between two neighbors.
template <typename Scalar>
constexpr Scalar heron_sqrt(Scalar x)
{
    Scalar root = Scalar(1e-9);
    for (std::int32_t i = 0; i < 128; ++i)
    {
        const Scalar next = (root + x / root) / Scalar(2);
        if (next == root)
            return root;
        root = next;
    }
    return root;
}

template <typename Scalar>
struct epsilon_traits
{
    static_assert(std::is_floating_point_v<Scalar>);

    static constexpr Scalar value = std::numeric_limits<Scalar>::epsilon();
#if CARTAN_HAS_CONSTEXPR_CMATH
    static constexpr Scalar sqrt_value = std::sqrt(std::numeric_limits<Scalar>::epsilon());
#else
    static constexpr Scalar sqrt_value = []() -> Scalar
    {
        if (std::is_constant_evaluated())
        {
            if constexpr (std::is_same_v<Scalar, float>)
                return 3.4526698e-4f;
            else if constexpr (std::is_same_v<Scalar, double>)
                return 1.4901161193847656e-8;
            else
                return heron_sqrt(std::numeric_limits<Scalar>::epsilon());
        }
        else
        {
            return std::sqrt(std::numeric_limits<Scalar>::epsilon());
        }
    }();
#endif
};

template <typename Scalar>
inline constexpr Scalar epsilon_v = epsilon_traits<Scalar>::value;

template <typename Scalar>
inline constexpr Scalar sqrt_epsilon_v = epsilon_traits<Scalar>::sqrt_value;

}

#endif
