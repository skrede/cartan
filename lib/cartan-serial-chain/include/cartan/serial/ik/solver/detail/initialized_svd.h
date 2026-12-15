#ifndef HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_INITIALIZED_SVD_H
#define HPP_GUARD_CARTAN_SERIAL_IK_SOLVER_DETAIL_INITIALIZED_SVD_H

#include <Eigen/SVD>

namespace cartan::detail
{

/// JacobiSVD whose singular values are zeroed before the decomposition runs.
/// Eigen leaves them unwritten for an input that is not finite, and writes them
/// in a loop bounded by a run-time diagonal size even for a fixed-size matrix, so
/// without this a read of them is not provably preceded by a write. A finite
/// input overwrites every one, so the decomposition itself is unchanged.
template <typename Matrix>
class initialized_svd : public Eigen::JacobiSVD<Matrix>
{
public:
    initialized_svd(const Matrix& matrix, unsigned int options)
        : Eigen::JacobiSVD<Matrix>(matrix.rows(), matrix.cols(), options)
    {
        this->m_singularValues.setZero();
        this->compute(matrix, options);
    }
};

}

#endif
