#include "point_lio_enhance/pointcloud_input.h"
#include "point_lio_enhance/output_utils.h"
#include "point_lio_enhance/IMU_Processing.h"
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace
{
sensor_msgs::msg::PointCloud2 makeCloud(bool big_endian = false)
{
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.width = 2;
    cloud.height = 2;
    cloud.point_step = 22;
    cloud.row_step = 48; // 每行保留 4 字节 padding。
    cloud.is_bigendian = big_endian;
    cloud.data.resize(cloud.row_step * cloud.height);
    const std::vector<std::string> names = {"x", "y", "z", "intensity", "time"};
    const std::vector<uint32_t> offsets = {0, 4, 8, 12, 18};
    for (size_t index = 0; index < names.size(); ++index)
    {
        sensor_msgs::msg::PointField field;
        field.name = names[index];
        field.offset = offsets[index];
        field.datatype = 7;
        field.count = 1;
        cloud.fields.push_back(field);
    }
    for (int row = 0; row < 2; ++row)
        for (int column = 0; column < 2; ++column)
        {
            const float values[] = {float(row * 2 + column + 1), 0.0f, -1.0f, 10.0f,
                                    float(10000000 * (4 - row * 2 - column))};
            for (size_t index = 0; index < names.size(); ++index)
            {
                uint8_t bytes[4];
                std::memcpy(bytes, &values[index], 4);
                if (big_endian)
                    std::reverse(bytes, bytes + 4);
                std::memcpy(cloud.data.data() + row * 48 + column * 22 + offsets[index], bytes, 4);
            }
        }
    return cloud;
}

TEST(G1PointCloud, ParsesUnalignedTimeRowPaddingAndBothByteOrders)
{
    for (const bool big_endian : {false, true})
    {
        auto message = makeCloud(big_endian);
        pcl::PointCloud<pcl::PointXYZINormal> points;
        std::string reason;
        ASSERT_TRUE(decodeG1PointCloud(message, 0.2, 1e-6, 200.0, points, reason)) << reason;
        ASSERT_EQ(points.size(), 4u);
        EXPECT_FLOAT_EQ(points.front().x, 4.0f);
        EXPECT_FLOAT_EQ(points.front().curvature, 10.0f);
        EXPECT_FLOAT_EQ(points.back().curvature, 40.0f);
    }
}

TEST(G1PointCloud, RejectsMissingTimeTruncatedLayoutAndWrongTimeUnit)
{
    auto cloud = makeCloud();
    pcl::PointCloud<pcl::PointXYZINormal> points;
    std::string reason;
    EXPECT_FALSE(decodeG1PointCloud(cloud, 0.2, 1.0, 200.0, points, reason));
    cloud.fields.pop_back();
    EXPECT_FALSE(decodeG1PointCloud(cloud, 0.2, 1e-6, 200.0, points, reason));
    cloud = makeCloud();
    cloud.data.pop_back();
    EXPECT_FALSE(decodeG1PointCloud(cloud, 0.2, 1e-6, 200.0, points, reason));
}

TEST(G1PointCloud, RejectsZeroOnlyCloud)
{
    auto cloud = makeCloud();
    std::fill(cloud.data.begin(), cloud.data.end(), 0);
    pcl::PointCloud<pcl::PointXYZINormal> points;
    std::string reason;
    EXPECT_FALSE(decodeG1PointCloud(cloud, 0.2, 1e-6, 200.0, points, reason));
}

TEST(G1PointCloud, TrimsOverlappingPointsBeforeSamplingWithoutChangingTimeOffsets)
{
    pcl::PointCloud<pcl::PointXYZINormal> points;
    for (const float offset_ms : {7.0f, 7.4f, 7.6f, 8.0f})
    {
        pcl::PointXYZINormal point{};
        point.x = offset_ms;
        point.curvature = offset_ms;
        points.push_back(point);
    }
    points.header.stamp = 1234;
    const double frame_start_s = 1800000000.0;
    EXPECT_EQ(trimPointsBeforeTime(points, frame_start_s, frame_start_s + 0.0075), 2u);
    ASSERT_EQ(points.size(), 2u);
    EXPECT_FLOAT_EQ(points.front().x, 7.6f);
    EXPECT_FLOAT_EQ(points.front().curvature, 7.6f);
    EXPECT_FLOAT_EQ(points.back().curvature, 8.0f);
    EXPECT_EQ(points.header.stamp, 1234u);
    EXPECT_EQ(points.width, 2u);
}

TEST(G1PointCloud, KeepsEqualTimeAndHandlesEntirelyOverlappingOrEmptyCloud)
{
    pcl::PointCloud<pcl::PointXYZINormal> points;
    pcl::PointXYZINormal point{};
    point.curvature = 8.0f;
    points.push_back(point);
    const double frame_start_s = 1800000000.0;
    EXPECT_EQ(trimPointsBeforeTime(points, frame_start_s, frame_start_s + 0.008), 0u);
    ASSERT_EQ(points.size(), 1u);
    EXPECT_EQ(trimPointsBeforeTime(points, frame_start_s, frame_start_s + 0.009), 1u);
    EXPECT_TRUE(points.empty());
    EXPECT_EQ(points.width, 0u);
    EXPECT_EQ(trimPointsBeforeTime(points, frame_start_s, frame_start_s + 0.009), 0u);
}

TEST(G1ImuInitialization, AcceptsStationaryStandingLyingAndInverted)
{
    for (const V3D acceleration : {V3D(0, 0, 9.7947), V3D(9.7947, 0, 0),
                                   V3D(0, -9.7947, 0), V3D(0, 0, -9.7947)})
    {
        ImuProcess imu;
        imu.gravity_ = V3D(0, 0, -9.7947);
        for (int frame = 0; frame < 12; ++frame)
        {
            MeasureGroup measure;
            measure.lidar.reset(new PointCloudXYZI());
            for (int index = 0; index < 20; ++index)
            {
                auto sample = std::make_shared<sensor_msgs::msg::Imu>();
                sample->header.stamp = get_ros_time(10.0 + (frame * 20 + index) * 0.005);
                sample->linear_acceleration.x = acceleration.x();
                sample->linear_acceleration.y = acceleration.y();
                sample->linear_acceleration.z = acceleration.z();
                measure.imu.push_back(sample);
            }
            PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
            imu.Process(measure, cloud);
        }
        EXPECT_FALSE(imu.imu_need_init_);
        M3D rotation;
        imu.Set_init(imu.mean_acc, rotation, 1.2);
        EXPECT_TRUE((rotation * acceleration).isApprox(V3D(0, 0, 9.7947), 1e-8));
        EXPECT_NEAR(rotation.determinant(), 1.0, 1e-8);
    }
}

// 参考实现不检查运动：第一个数据组的 N 从 1 起算，样本数需超过 MAX_INI_COUNT。
TEST(G1ImuInitialization, WaitsForMoreThanMaxIniCountSamplesWithoutStationarityCheck)
{
    ImuProcess imu;
    imu.gravity_ = V3D(0, 0, -9.7947);
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    const auto group = [](int count, int first_index) {
        MeasureGroup measure;
        measure.lidar.reset(new PointCloudXYZI());
        for (int index = 0; index < count; ++index)
        {
            auto sample = std::make_shared<sensor_msgs::msg::Imu>();
            sample->header.stamp = get_ros_time(10.0 + (first_index + index) * 0.005);
            sample->linear_acceleration.z = 9.7947;
            sample->angular_velocity.y = 0.4;  // 持续转动，静止判据不会参与。
            measure.imu.push_back(sample);
        }
        return measure;
    };
    imu.Process(group(MAX_INI_COUNT - 1, 0), cloud);  // N = 1 + 99 = 100，尚未超过上限。
    EXPECT_TRUE(imu.imu_need_init_);
    EXPECT_FALSE(imu.after_imu_init_);
    imu.Process(group(1, MAX_INI_COUNT - 1), cloud);  // N = 101。
    EXPECT_FALSE(imu.imu_need_init_);
    EXPECT_TRUE(imu.after_imu_init_);
    EXPECT_NEAR(imu.mean_gyr.y(), 0.4, 1e-12);
}

// 参考实现把第一个样本作为初值再并入一次，均值为 (首样本 + 全部样本之和) / (n + 1)。
TEST(G1ImuInitialization, AveragesDirectionChangeInFirstLongGroup)
{
    ImuProcess imu;
    MeasureGroup measure;
    for (int index = 0; index <= 200; ++index)
    {
        const double angle_rad = (10.0 * std::acos(-1.0) / 180.0) * index / 200.0;
        auto sample = std::make_shared<sensor_msgs::msg::Imu>();
        sample->header.stamp = get_ros_time(10.0 + index * 0.005);
        sample->linear_acceleration.x = 9.7947 * std::sin(angle_rad);
        sample->linear_acceleration.z = 9.7947 * std::cos(angle_rad);
        measure.imu.push_back(sample);
    }
    V3D expected = V3D::Zero();
    for (const auto &sample : measure.imu)
        expected += V3D(sample->linear_acceleration.x, sample->linear_acceleration.y,
                        sample->linear_acceleration.z);
    const auto &first = measure.imu.front()->linear_acceleration;
    expected = (expected + V3D(first.x, first.y, first.z)) / (measure.imu.size() + 1);
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    imu.Process(measure, cloud);
    EXPECT_FALSE(imu.imu_need_init_);
    EXPECT_TRUE(imu.after_imu_init_);
    EXPECT_TRUE(imu.mean_acc.isApprox(expected, 1e-12));
}

TEST(G1ImuInitialization, PreservesWallAndCeilingPointsAfterImuInitialization)
{
    ImuProcess imu;
    imu.gravity_ = V3D(0, 0, -9.7947);
    for (int frame = 0; frame < 12; ++frame)
    {
        MeasureGroup measure;
        measure.lidar.reset(new PointCloudXYZI());
        for (int index = 0; index < 200; ++index)
        {
            PointType point{};
            point.x = index < 100 ? 3.0 : (index - 100) * 0.01;
            point.y = (index % 100) * 0.01;
            point.z = index < 100 ? 1.0 + (index % 10) * 0.1 : 2.0;
            // 前半为 x=3 的墙面，后半为 z=2 的天花，全部位于传感器上方。
            measure.lidar->push_back(point);
        }
        for (int index = 0; index < 20; ++index)
        {
            auto sample = std::make_shared<sensor_msgs::msg::Imu>();
            sample->header.stamp = get_ros_time(10.0 + (frame * 20 + index) * 0.005);
            sample->linear_acceleration.x = 9.7947; // 侧卧起始姿态。
            measure.imu.push_back(sample);
        }
        PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
        imu.Process(measure, cloud);
        if (!imu.imu_need_init_)
        {
            ASSERT_EQ(cloud->size(), 200u);
            EXPECT_FLOAT_EQ(cloud->front().z, 1.0f);
            EXPECT_FLOAT_EQ(cloud->back().z, 2.0f);
        }
    }
    EXPECT_FALSE(imu.imu_need_init_);
    EXPECT_TRUE(imu.after_imu_init_);
}

TEST(G1Odometry, KeepsVerticalDisplacementAndVelocityForTiltedReference)
{
    const Q4D orientation(Eigen::AngleAxisd(1.4, V3D::UnitX()) *
                          Eigen::AngleAxisd(-0.6, V3D::UnitY()));
    nav_msgs::msg::Odometry initial;
    initial.pose.pose.orientation.w = orientation.w();
    initial.pose.pose.orientation.x = orientation.x();
    initial.pose.pose.orientation.y = orientation.y();
    initial.pose.pose.orientation.z = orientation.z();
    initial.twist.twist.linear.z = 0.7; // 内部载体使用 world 线速度。
    auto raised = initial;
    raised.pose.pose.position.x = 1.0;
    raised.pose.pose.position.y = -2.0;
    raised.pose.pose.position.z = 0.7;
    const V3D lever(0.1, 0.05, 0.2);
    const auto before = transform_odom_to_new_frame(initial, M3D::Identity(), lever);
    const auto after = transform_odom_to_new_frame(raised, M3D::Identity(), lever);
    EXPECT_NEAR(after.pose.pose.position.x - before.pose.pose.position.x, 1.0, 1e-9);
    EXPECT_NEAR(after.pose.pose.position.y - before.pose.pose.position.y, -2.0, 1e-9);
    EXPECT_NEAR(after.pose.pose.position.z - before.pose.pose.position.z, 0.7, 1e-9);
    const V3D child_velocity(after.twist.twist.linear.x, after.twist.twist.linear.y,
                            after.twist.twist.linear.z);
    EXPECT_TRUE((orientation * child_velocity).isApprox(V3D(0, 0, 0.7), 1e-9));
}
} // namespace
