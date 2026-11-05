#include "point_lio_enhance/lidar_observability.h"
#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <limits>

using namespace g1_lio;

TEST(LidarObservability, MultiDirectionRoomPassesWithSufficientMatches)
{
    const Eigen::Matrix3d information = Eigen::Vector3d(500.0, 700.0, 1000.0).asDiagonal();
    const auto result = evaluateLidarObservability(information, 2200);
    ASSERT_TRUE(result.observable);
    EXPECT_DOUBLE_EQ(result.min_eigenvalue, 500.0);
    EXPECT_DOUBLE_EQ(result.max_eigenvalue, 1000.0);
    EXPECT_DOUBLE_EQ(result.eigen_ratio, 0.5);
    EXPECT_NEAR(std::abs(result.weak_direction.x()), 1.0, 1e-12);
    EXPECT_EQ(result.observable_dimensions, 3);
    EXPECT_TRUE(result.strong_projection.isApprox(Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(LidarObservability, MorePointsOnPlaneOrTunnelCannotSupplyMissingDirection)
{
    const Eigen::Matrix3d plane = Eigen::Vector3d(0.0, 0.0, 1000.0).asDiagonal();
    const auto plane_result = evaluateLidarObservability(plane, 1000);
    EXPECT_FALSE(plane_result.observable);
    EXPECT_EQ(plane_result.observable_dimensions, 1);
    const Eigen::Matrix3d plane_projection = Eigen::Vector3d(0.0, 0.0, 1.0).asDiagonal();
    EXPECT_TRUE(plane_result.strong_projection.isApprox(plane_projection, 1e-12));
    const Eigen::Matrix3d tunnel = Eigen::Vector3d(0.0, 1000.0, 2000.0).asDiagonal();
    for (double scale : {1.0, 1000000.0})
    {
        const auto result = evaluateLidarObservability(tunnel * scale, 1000000);
        EXPECT_FALSE(result.observable);
        EXPECT_DOUBLE_EQ(result.eigen_ratio, 0.0);
        EXPECT_STREQ(result.reason, "weak_translation_direction");
        EXPECT_NEAR(std::abs(result.weak_direction.x()), 1.0, 1e-12);
        EXPECT_EQ(result.observable_dimensions, 2);
        const Eigen::Matrix3d tunnel_projection = Eigen::Vector3d(0.0, 1.0, 1.0).asDiagonal();
        EXPECT_TRUE(result.strong_projection.isApprox(tunnel_projection, 1e-12));
    }
}

TEST(LidarObservability, WeakDirectionFollowsNormalCoordinateFrame)
{
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d tunnel = Eigen::Vector3d(0.0, 800.0, 1000.0).asDiagonal();
    const auto result = evaluateLidarObservability(rotation * tunnel * rotation.transpose(), 1800);
    EXPECT_FALSE(result.observable);
    EXPECT_NEAR(std::abs(result.weak_direction.dot(rotation.col(0))), 1.0, 1e-12);
    EXPECT_EQ(result.observable_dimensions, 2);
    const Eigen::Matrix3d expected = Eigen::Matrix3d::Identity() - rotation.col(0) * rotation.col(0).transpose();
    EXPECT_TRUE(result.strong_projection.isApprox(expected, 1e-12));
    EXPECT_TRUE((result.strong_projection * result.strong_projection).isApprox(result.strong_projection, 1e-12));
}

TEST(LidarObservability, RatioThresholdIsConfigurableAndIncludesBoundary)
{
    const Eigen::Matrix3d information = Eigen::Vector3d(1.0, 50.0, 100.0).asDiagonal();
    EXPECT_TRUE(evaluateLidarObservability(information, 151).observable);
    LidarObservabilityConfig config;
    config.min_eigen_ratio = 0.02;
    const auto result = evaluateLidarObservability(information, 151, config);
    EXPECT_FALSE(result.observable);
    EXPECT_DOUBLE_EQ(result.eigen_ratio, 0.01);
    EXPECT_EQ(result.observable_dimensions, 2);
}

TEST(LidarObservability, FullRankWithFewMatchesCannotPromoteCheckpoint)
{
    const auto result = evaluateLidarObservability(Eigen::Matrix3d::Identity(), 29);
    EXPECT_FALSE(result.observable);
    EXPECT_STREQ(result.reason, "insufficient_matches");
    EXPECT_DOUBLE_EQ(result.eigen_ratio, 1.0);
    EXPECT_EQ(result.observable_dimensions, 0);
    EXPECT_DOUBLE_EQ(result.strong_projection.norm(), 0.0);
}

TEST(LidarObservability, ZeroNonfiniteAndIndefiniteInformationAreRejected)
{
    const auto empty = evaluateLidarObservability(Eigen::Matrix3d::Zero(), 1000);
    EXPECT_FALSE(empty.observable);
    EXPECT_STREQ(empty.reason, "zero_information");
    EXPECT_DOUBLE_EQ(empty.weak_direction.norm(), 0.0);
    EXPECT_EQ(empty.observable_dimensions, 0);
    EXPECT_DOUBLE_EQ(empty.strong_projection.norm(), 0.0);

    Eigen::Matrix3d bad = Eigen::Matrix3d::Identity();
    bad(0, 0) = std::numeric_limits<double>::quiet_NaN();
    const auto nonfinite = evaluateLidarObservability(bad, 1000);
    EXPECT_STREQ(nonfinite.reason, "nonfinite_information");
    EXPECT_EQ(nonfinite.observable_dimensions, 0);
    EXPECT_DOUBLE_EQ(nonfinite.strong_projection.norm(), 0.0);
    bad(0, 0) = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(evaluateLidarObservability(bad, 1000).observable);
    bad(0, 0) = -1.0;
    EXPECT_STREQ(evaluateLidarObservability(bad, 1000).reason, "indefinite_information");
}

TEST(LidarObservability, InvalidConfigurationAndBrokenSymmetryAreExplicit)
{
    Eigen::Matrix3d asymmetric = Eigen::Matrix3d::Identity();
    asymmetric(0, 1) = 0.2;
    EXPECT_STREQ(evaluateLidarObservability(asymmetric, 1000).reason, "asymmetric_information");
    LidarObservabilityConfig config;
    config.min_eigen_ratio = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(evaluateLidarObservability(Eigen::Matrix3d::Identity(), 1000, config),
                 std::invalid_argument);
}

namespace
{
using PoseInformation = Eigen::Matrix<double, 6, 6>;

void addPoseNormal(PoseInformation &information, const Eigen::Vector3d &point,
                   const Eigen::Vector3d &normal)
{
    Eigen::Matrix<double, 6, 1> jacobian;
    jacobian.head<3>() = normal;
    jacobian.tail<3>() = point.cross(normal);
    information.noalias() += jacobian * jacobian.transpose();
}
} // namespace

TEST(LidarRotationObservability, CorridorTranslationAxisIsWeakWhileRotationRemainsFullRank)
{
    PoseInformation information = PoseInformation::Zero();
    int count = 0;
    for (double x : {-4.0, -2.0, 0.0, 2.0, 4.0})
    {
        for (double z : {-1.0, 0.0, 1.0})
            for (double side : {-1.0, 1.0})
            {
                addPoseNormal(information, Eigen::Vector3d(x, side * 2.0, z),
                               Eigen::Vector3d(0.0, side, 0.0));
                ++count;
            }
        for (double y : {-2.0, 0.0, 2.0})
        {
            addPoseNormal(information, Eigen::Vector3d(x, y, -1.0), Eigen::Vector3d::UnitZ());
            ++count;
        }
    }
    const Eigen::Matrix3d translation_information = information.block<3, 3>(0, 0);
    EXPECT_EQ(evaluateLidarObservability(translation_information, count).observable_dimensions, 2);
    const auto rotation = evaluateStrongRotationProjection(information, count);
    ASSERT_TRUE(rotation.observable) << rotation.reason;
    EXPECT_EQ(rotation.observable_dimensions, 3);
    EXPECT_TRUE(rotation.strong_projection.isApprox(Eigen::Matrix3d::Identity(), 1e-12));

    const Eigen::Matrix3d axes = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, -1.0).normalized()).toRotationMatrix();
    PoseInformation transform = PoseInformation::Zero();
    transform.block<3, 3>(0, 0) = axes;
    transform.block<3, 3>(3, 3) = axes;
    const auto rotated = evaluateStrongRotationProjection(transform * information * transform.transpose(), count);
    EXPECT_TRUE(rotated.observable);
    EXPECT_TRUE(rotated.strong_projection.isApprox(Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(LidarRotationObservability, FreeTranslationRemovesApparentRotationAndRoundoff)
{
    PoseInformation information = PoseInformation::Zero();
    const Eigen::Vector3d point(4.0, 2.0, 1.0);
    for (int repeat = 0; repeat < 20; ++repeat)
        for (int axis = 0; axis < 3; ++axis)
            addPoseNormal(information, point, Eigen::Vector3d::Unit(axis));
    // A single lever point constrains R*p+t. Every apparent angle change can
    // be absorbed into free t, even though the raw rotation block has rank two.
    const auto cancelled = evaluateStrongRotationProjection(information, 60);
    EXPECT_EQ(cancelled.observable_dimensions, 0);
    EXPECT_DOUBLE_EQ(cancelled.strong_projection.norm(), 0.0);
    EXPECT_STREQ(cancelled.reason, "zero_rotation_information");

    information(3, 3) += 5.0; // Supply one genuine independent rotation constraint.
    const auto one_axis = evaluateStrongRotationProjection(information, 60);
    EXPECT_EQ(one_axis.observable_dimensions, 1);
    const Eigen::Matrix3d expected = Eigen::Vector3d(1.0, 0.0, 0.0).asDiagonal();
    EXPECT_TRUE(one_axis.strong_projection.isApprox(expected, 1e-10));
}

TEST(LidarRotationObservability, InvalidOrInsufficientPoseInformationAuthorizesNothing)
{
    const PoseInformation identity = PoseInformation::Identity();
    const auto sparse = evaluateStrongRotationProjection(identity, 29);
    EXPECT_STREQ(sparse.reason, "insufficient_matches");
    EXPECT_DOUBLE_EQ(sparse.strong_projection.norm(), 0.0);
    PoseInformation bad = identity;
    bad(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_DOUBLE_EQ(evaluateStrongRotationProjection(bad, 100).strong_projection.norm(), 0.0);
    bad = identity;
    bad(3, 3) = -1.0;
    EXPECT_STREQ(evaluateStrongRotationProjection(bad, 100).reason, "indefinite_pose_information");
    bad = identity;
    bad(0, 4) = 0.1;
    EXPECT_STREQ(evaluateStrongRotationProjection(bad, 100).reason, "asymmetric_pose_information");
}
