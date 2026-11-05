#include "point_lio_enhance/plane_geometry.h"
#include "utils/OctVoxMap/KNNHeap.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include <vector>

namespace
{
struct Point { float x, y, z; };
struct DoublePoint { double x, y, z; };

std::vector<Point> planePatch(const Eigen::Vector3d &translation = Eigen::Vector3d::Zero())
{
    std::vector<Point> result;
    for (int row = 0; row < 4; ++row)
        for (int column = 0; column < 5; ++column)
        {
            const double x = (column - 2.0) * 0.08;
            const double y = (row - 1.5) * 0.08;
            const Eigen::Vector3d point = translation + Eigen::Vector3d(x, y, 0.12 + 0.3 * x - 0.2 * y);
            result.push_back({static_cast<float>(point.x()), static_cast<float>(point.y()),
                              static_cast<float>(point.z())});
        }
    return result;
}

TEST(PlaneGeometry, PlaneNormalIsStableAfterFiftyAndHundredMetreTranslation)
{
    const Eigen::Vector3d expected = Eigen::Vector3d(-0.3, 0.2, 1.0).normalized();
    for (const double distance : {0.0, 50.0, 100.0})
    {
        const auto points = planePatch(Eigen::Vector3d(distance, -distance, 0.5 * distance));
        Eigen::Vector4f coefficients;
        ASSERT_TRUE(g1_lio::fitPlaneGeometry(coefficients, points, 0.001));
        const Eigen::Vector3d normal = coefficients.head<3>().cast<double>().normalized();
        EXPECT_GT(std::abs(normal.dot(expected)), 0.999999);
        for (const auto &point : points)
        {
            const double residual = coefficients.head<3>().cast<double>().dot(
                Eigen::Vector3d(point.x, point.y, point.z)) + static_cast<double>(coefficients(3));
            EXPECT_LE(std::abs(residual) / coefficients.head<3>().cast<double>().norm(), 0.001);
        }
    }
}

TEST(PlaneGeometry, RejectsLineAndThickSphericalNeighborhood)
{
    std::vector<Point> line, sphere;
    for (int index = 0; index < 20; ++index)
    {
        line.push_back({static_cast<float>(index * 0.04), 0.0f, 0.0f});
        const double z = 1.0 - 2.0 * (index + 0.5) / 20.0;
        const double azimuth = index * std::acos(-1.0) * (3.0 - std::sqrt(5.0));
        const double radius = std::sqrt(1.0 - z * z);
        sphere.push_back({static_cast<float>(0.05 * radius * std::cos(azimuth)),
                           static_cast<float>(0.05 * radius * std::sin(azimuth)),
                           static_cast<float>(0.05 * z)});
    }
    Eigen::Vector4f coefficients;
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, line, 0.1));
    // Every sphere point is within 0.1 m of its PCA plane; volumetric geometry
    // still cannot supply a reliable surface normal.
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, sphere, 0.1));
}

TEST(PlaneGeometry, EightSupportedPointsPassAndInvalidInputsDoNotWriteOutput)
{
    std::vector<Point> points;
    for (int row = 0; row < 2; ++row)
        for (int column = 0; column < 4; ++column)
        {
            const float x = (column - 1.5f) * 0.08f;
            const float y = (row - 0.5f) * 0.16f;
            points.push_back({x, y, 0.12f + 0.3f * x - 0.2f * y});
        }
    Eigen::Vector4f coefficients = Eigen::Vector4f::Constant(7.0f);
    ASSERT_TRUE(g1_lio::fitPlaneGeometry(coefficients, points, 0.001));
    const Eigen::Vector4f accepted = coefficients;
    points.resize(7);
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, points, 0.001));
    EXPECT_TRUE(coefficients.isApprox(accepted, 0.0));
    points = planePatch();
    points[8].x = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, points, 0.001));
    points = planePatch();
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, points, 0.0));
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, points, 0.1, 1.1));
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, points, 0.1, 0.1, 0.0));
    std::vector<DoublePoint> precise;
    for (int row = 0; row < 4; ++row)
        for (int column = 0; column < 5; ++column)
            precise.push_back({column * 0.1, row * 0.1, 100000001.0});
    // Double fitting can represent this plane, but its float intercept cannot.
    EXPECT_FALSE(g1_lio::fitPlaneGeometry(coefficients, precise, 0.001));
    EXPECT_TRUE(coefficients.isApprox(accepted, 0.0));
}

TEST(PlaneKnnHeap, MaintainsAllTwentyClosestCandidatesAfterReplacingBeyondFirstFive)
{
    LI2Sup::KNNHeap<20, int> heap;
    for (int index = 100; index < 120; ++index) heap.try_insert(static_cast<float>(index), index);
    ASSERT_EQ(heap.count, 20);
    EXPECT_EQ(heap.worst_, 19);
    EXPECT_FLOAT_EQ(heap.max_dist2(), 119.0f);
    heap.try_insert(99.0f, 99);
    EXPECT_FLOAT_EQ(heap.max_dist2(), 118.0f);
    EXPECT_EQ(heap.worst_, 18);
    for (int index = 98; index >= 0; --index) heap.try_insert(static_cast<float>(index), index);
    EXPECT_EQ(heap.count, 20);
    EXPECT_FLOAT_EQ(heap.max_dist2(), 19.0f);
    std::vector<int> selected(heap.points_.begin(), heap.points_.end());
    std::sort(selected.begin(), selected.end());
    for (int index = 0; index < 20; ++index) EXPECT_EQ(selected[index], index);
    heap.try_insert(1000.0f, 1000);
    EXPECT_FLOAT_EQ(heap.max_dist2(), 19.0f);
}
} // namespace
