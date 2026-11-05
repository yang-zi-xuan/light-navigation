#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace g1_lio
{
// Huber IRLS multiplier for a point-to-plane residual in metres. Invalid
// measurements have zero information rather than contaminating the normal equations.
inline double lidarHuberWeight(double residual_m, double delta_m)
{
    if (!std::isfinite(residual_m) || !std::isfinite(delta_m) || delta_m <= 0.0) return 0.0;
    const double magnitude = std::abs(residual_m);
    return magnitude <= delta_m ? 1.0 : delta_m / magnitude;
}

// Restrict measurement sensitivity before the Kalman update: H' = H*T^T,
// I' = T*I*T^T and b' = T*b. The full posterior still uses prior cross covariance,
// so states without direct LiDAR columns can receive legitimate joint corrections.
// Outputs commit together only after all projected coefficients are finite.
template <typename Scalar, int Dimension>
bool projectLidarInformation(
    Eigen::Matrix<Scalar, Dimension, Dimension> &information,
    Eigen::Matrix<Scalar, Dimension, 1> &information_vector,
    const Eigen::Matrix<Scalar, Dimension, Dimension> &projection)
{
    using Information = Eigen::Matrix<Scalar, Dimension, Dimension>;
    if (!information.allFinite() || !information_vector.allFinite() ||
        !projection.allFinite()) return false;
    Information projected = projection * information * projection.transpose();
    projected = (Scalar(0.5) * (projected + projected.transpose())).eval();
    const Eigen::Matrix<Scalar, Dimension, 1> vector = projection * information_vector;
    if (!projected.allFinite() || !vector.allFinite()) return false;
    information = projected;
    information_vector = vector;
    return true;
}
} // namespace g1_lio
