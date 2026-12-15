#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_EXHAUSTIVE_TYPES_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_EXHAUSTIVE_TYPES_H

#include "cartan/serial/ik/ik_result.h"
#include "cartan/serial/ik/ik_status.h"

#include "cartan/types.h"

#include <vector>
#include <optional>

namespace cartan
{

enum class ranking_strategy
{
    distance_to_seed,
    min_error,
    mid_range
};

template <typename Scalar = double>
struct exhaustive_options
{
    int max_restarts{100};
    Scalar dedup_tolerance{Scalar(1e-3)};
    ranking_strategy ranking{ranking_strategy::distance_to_seed};
    Scalar characteristic_length{Scalar(1)};
};

/// `failure` is engaged only when the enumeration was refused before it could
/// run -- a NaN, infinite or negative tolerance or error weight, a characteristic
/// length that is not positive and finite, a seed of the wrong length, or a
/// nonfinite seed or target. An enumeration that ran and found nothing reports an
/// empty `solutions` with no failure, which is a different answer and must not
/// read as the same one.
template <typename Scalar = double, int N = dynamic>
struct exhaustive_result
{
    std::vector<ik_result<Scalar, N>> solutions;
    std::optional<ik_failure> failure{};
    int restarts_attempted{};
    int solutions_before_dedup{};
    int fk_validations_failed{};
};

}

#endif
