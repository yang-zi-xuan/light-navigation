#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace g1_lio
{
// Points expose x/y/z fields. Compute in double relative coordinates so metre
// scale neighborhoods retain their shape after a large world-frame translation.
// The second principal standard deviation supplies two-dimensional support;
// max_eigen_ratio distinguishes a plane from a thick cluster. Distances are metres.
template <typename Scalar, typename Points>
bool fitPlaneGeometry(Eigen::Matrix<Scalar, 4, 1> &coefficients, const Points &points,
                       double max_distance_m, double max_eigen_ratio = 0.1,
                       double min_tangent_std_m = 0.02)
{
    if (points.size() < 8 || !std::isfinite(max_distance_m) || max_distance_m <= 0.0 ||
        !std::isfinite(max_eigen_ratio) || max_eigen_ratio <= 0.0 || max_eigen_ratio > 1.0 ||
        !std::isfinite(min_tangent_std_m) || min_tangent_std_m <= 0.0) return false;
    const Eigen::Vector3d anchor(static_cast<double>(points[0].x),
                                 static_cast<double>(points[0].y), static_cast<double>(points[0].z));
    if (!anchor.allFinite()) return false;
    Eigen::Vector3d mean_relative = Eigen::Vector3d::Zero();
    for (const auto &point : points)
    {
        const Eigen::Vector3d value(static_cast<double>(point.x), static_cast<double>(point.y),
                                    static_cast<double>(point.z));
        if (!value.allFinite()) return false;
        mean_relative += value - anchor;
    }
    mean_relative /= static_cast<double>(points.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto &point : points)
    {
        const Eigen::Vector3d centered = Eigen::Vector3d(static_cast<double>(point.x),
            static_cast<double>(point.y), static_cast<double>(point.z)) - anchor - mean_relative;
        covariance.noalias() += centered * centered.transpose();
    }
    covariance /= static_cast<double>(points.size());
    if (!covariance.allFinite()) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite() ||
        !solver.eigenvectors().allFinite()) return false;
    const double smallest = solver.eigenvalues()(0);
    const double tangent = solver.eigenvalues()(1);
    const double largest = solver.eigenvalues()(2);
    if (largest <= 0.0 || smallest < -1e-10 * largest || tangent <= 0.0 ||
        std::sqrt(tangent) < min_tangent_std_m ||
        std::max(0.0, smallest) > max_eigen_ratio * tangent) return false;
    const Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();
    const double offset = -normal.dot(anchor + mean_relative);
    if (!normal.allFinite() || !std::isfinite(offset)) return false;
    Eigen::Matrix<Scalar, 4, 1> candidate;
    candidate.template head<3>() = normal.template cast<Scalar>();
    candidate(3) = static_cast<Scalar>(offset);
    if (!candidate.allFinite()) return false;
    const Eigen::Vector3d stored_normal = candidate.template head<3>().template cast<double>();
    const double stored_norm = stored_normal.norm();
    if (!std::isfinite(stored_norm) || stored_norm <= 0.0) return false;
    for (const auto &point : points)
    {
        const Eigen::Vector3d value(static_cast<double>(point.x), static_cast<double>(point.y),
                                    static_cast<double>(point.z));
        // Validate both the double fit and the coefficients actually consumed by
        // the matcher. A rounded float intercept must not bypass the distance gate.
        const double fitted_distance = std::abs(normal.dot(value - anchor - mean_relative));
        const double stored_distance = std::abs(stored_normal.dot(value) +
                                      static_cast<double>(candidate(3))) / stored_norm;
        if (!std::isfinite(fitted_distance) || !std::isfinite(stored_distance) ||
            fitted_distance > max_distance_m || stored_distance > max_distance_m) return false;
    }
    coefficients = candidate;
    return true;
}
} // namespace g1_lio
