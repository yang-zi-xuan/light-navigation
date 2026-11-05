#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1_lio
{
struct LidarObservabilityConfig
{
    int min_matched_points = 30;
    // Engineering initial value for the dimensionless translation information ratio.
    double min_eigen_ratio = 0.01;

    void validate() const
    {
        if (min_matched_points < 1 || !std::isfinite(min_eigen_ratio) ||
            min_eigen_ratio <= 0.0 || min_eigen_ratio > 1.0)
            throw std::invalid_argument("invalid lidar observability configuration");
    }
};

struct LidarObservability
{
    bool observable = false;
    double min_eigenvalue = 0.0;
    double max_eigenvalue = 0.0;
    double eigen_ratio = 0.0;
    int observable_dimensions = 0;
    // Orthogonal projector in the normals' frame. Invalid or unsupported
    // information leaves it zero, so it cannot authorize a point-cloud correction.
    Eigen::Matrix3d strong_projection = Eigen::Matrix3d::Zero();
    // Same frame as the accumulated normals. Sign is arbitrary; repeated minimum
    // eigenvalues admit several weak directions, of which this is one representative.
    Eigen::Vector3d weak_direction = Eigen::Vector3d::Zero();
    const char *reason = "zero_information";
};

// Evaluate one scan's sum(w * n * n.transpose()) for matched unit plane normals.
// This translation-only geometry check is necessary for a trusted checkpoint. It
// does not prove that correspondences are correct or that matched objects are static.
inline LidarObservability evaluateLidarObservability(
    const Eigen::Matrix3d &information, int matched_points,
    const LidarObservabilityConfig &config = {})
{
    config.validate();
    LidarObservability result;
    if (!information.allFinite())
    {
        result.reason = "nonfinite_information";
        return result;
    }
    const double scale = information.cwiseAbs().maxCoeff();
    if (scale == 0.0)
        return result;

    const Eigen::Matrix3d normalized = information / scale;
    if ((normalized - normalized.transpose()).cwiseAbs().maxCoeff() > 1e-8)
    {
        result.reason = "asymmetric_information";
        return result;
    }
    // Accumulation roundoff may break exact symmetry. Normalize before solving so
    // a global weight or point-count scale does not affect the geometry decision.
    const Eigen::Matrix3d symmetric = 0.5 * normalized + 0.5 * normalized.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(symmetric);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite())
    {
        result.reason = "eigendecomposition_failed";
        return result;
    }
    const double minimum = solver.eigenvalues()(0);
    const double maximum = solver.eigenvalues()(2);
    if (minimum < -1e-10 || maximum <= 0.0)
    {
        result.reason = "indefinite_information";
        return result;
    }
    result.min_eigenvalue = std::max(0.0, minimum) * scale;
    result.max_eigenvalue = maximum * scale;
    result.eigen_ratio = std::max(0.0, minimum) / maximum;
    result.weak_direction = solver.eigenvectors().col(0);
    if (!std::isfinite(result.min_eigenvalue) || !std::isfinite(result.max_eigenvalue))
    {
        result.reason = "nonfinite_eigenvalues";
        return result;
    }
    if (matched_points < config.min_matched_points)
    {
        result.reason = "insufficient_matches";
        return result;
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        if (solver.eigenvalues()(axis) / maximum >= config.min_eigen_ratio)
        {
            const Eigen::Vector3d direction = solver.eigenvectors().col(axis);
            result.strong_projection.noalias() += direction * direction.transpose();
            ++result.observable_dimensions;
        }
    }
    if (result.observable_dimensions < 3)
    {
        result.reason = "weak_translation_direction";
        return result;
    }
    result.observable = true;
    result.reason = "observable_geometry";
    return result;
}

// Pose information uses [world translation, world rotation-vector] coordinates.
// Marginalizing freely adjustable translation removes apparent rotation evidence
// that can be explained by shifting the scan. Numerical null translation modes
// must have negligible cross information, otherwise no rotation is authorized.
inline LidarObservability evaluateStrongRotationProjection(
    const Eigen::Matrix<double, 6, 6> &pose_information_world, int matched_points,
    const LidarObservabilityConfig &config = {})
{
    config.validate();
    LidarObservability result;
    result.reason = "zero_rotation_information";
    if (!pose_information_world.allFinite())
    {
        result.reason = "nonfinite_pose_information";
        return result;
    }
    const double scale = pose_information_world.cwiseAbs().maxCoeff();
    if (scale == 0.0) return result;
    const Eigen::Matrix<double, 6, 6> normalized = pose_information_world / scale;
    if ((normalized - normalized.transpose()).cwiseAbs().maxCoeff() > 1e-8)
    {
        result.reason = "asymmetric_pose_information";
        return result;
    }
    const Eigen::Matrix<double, 6, 6> symmetric = 0.5 * (normalized + normalized.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> full_solver(symmetric);
    if (full_solver.info() != Eigen::Success || !full_solver.eigenvalues().allFinite() ||
        full_solver.eigenvalues()(0) < -1e-10)
    {
        result.reason = "indefinite_pose_information";
        return result;
    }
    if (matched_points < config.min_matched_points)
    {
        result.reason = "insufficient_matches";
        return result;
    }
    const Eigen::Matrix3d Ipp = symmetric.block<3, 3>(0, 0);
    const Eigen::Matrix3d Ipr = symmetric.block<3, 3>(0, 3);
    const Eigen::Matrix3d Irr = symmetric.block<3, 3>(3, 3);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> translation_solver(Ipp);
    if (translation_solver.info() != Eigen::Success || !translation_solver.eigenvalues().allFinite())
    {
        result.reason = "translation_eigendecomposition_failed";
        return result;
    }
    const double largest_translation = translation_solver.eigenvalues().maxCoeff();
    Eigen::Matrix3d inverse = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d null_translation = Eigen::Matrix3d::Zero();
    for (int axis = 0; axis < 3; ++axis)
    {
        const double eigenvalue = translation_solver.eigenvalues()(axis);
        const Eigen::Vector3d direction = translation_solver.eigenvectors().col(axis);
        if (eigenvalue > largest_translation * 1e-12 && eigenvalue > 0.0)
            inverse.noalias() += direction * direction.transpose() / eigenvalue;
        else
            null_translation.noalias() += direction * direction.transpose();
    }
    if (!inverse.allFinite())
    {
        result.reason = "nonfinite_translation_pseudoinverse";
        return result;
    }
    const double rotation_reference = Irr.cwiseAbs().maxCoeff();
    const double cross_tolerance = 1e-10 * std::sqrt(std::max(0.0, largest_translation) * rotation_reference);
    if ((Ipr.transpose() * null_translation).cwiseAbs().maxCoeff() > cross_tolerance)
    {
        result.reason = "unresolved_translation_rotation_coupling";
        return result;
    }
    const Eigen::Matrix3d raw_schur = Irr - Ipr.transpose() * inverse * Ipr;
    if (!raw_schur.allFinite())
    {
        result.reason = "nonfinite_rotation_information";
        return result;
    }
    const Eigen::Matrix3d schur = 0.5 * (raw_schur + raw_schur.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> rotation_solver(schur);
    if (rotation_solver.info() != Eigen::Success || !rotation_solver.eigenvalues().allFinite() ||
        rotation_solver.eigenvalues()(0) < -1e-8 * rotation_reference)
    {
        result.reason = "indefinite_rotation_information";
        return result;
    }
    // A cancelled Schur complement contains roundoff, not a new strong direction.
    const double largest_rotation = rotation_solver.eigenvalues()(2);
    const double rotation_floor = 1e-10 * rotation_reference;
    if (largest_rotation <= rotation_floor) return result;
    const double minimum = std::max(0.0, rotation_solver.eigenvalues()(0));
    result.min_eigenvalue = minimum * scale;
    result.max_eigenvalue = largest_rotation * scale;
    result.eigen_ratio = minimum / largest_rotation;
    result.weak_direction = rotation_solver.eigenvectors().col(0);
    if (!std::isfinite(result.min_eigenvalue) || !std::isfinite(result.max_eigenvalue))
    {
        result.reason = "nonfinite_rotation_eigenvalues";
        return result;
    }
    for (int axis = 0; axis < 3; ++axis)
    {
        const double eigenvalue = rotation_solver.eigenvalues()(axis);
        if (eigenvalue > rotation_floor && eigenvalue / largest_rotation >= config.min_eigen_ratio)
        {
            const Eigen::Vector3d direction = rotation_solver.eigenvectors().col(axis);
            result.strong_projection.noalias() += direction * direction.transpose();
            ++result.observable_dimensions;
        }
    }
    result.observable = result.observable_dimensions == 3;
    result.reason = result.observable ? "observable_rotation_geometry" : "weak_rotation_direction";
    return result;
}
} // namespace g1_lio
