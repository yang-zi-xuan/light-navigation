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

// 以 200 Hz、每组 20 个样本喂入 frames 组 IMU 数据，sample 按时刻 t（秒）填充每个样本。
template <typename Fill>
void feedImu(ImuProcess &imu, int frames, Fill fill)
{
    for (int frame = 0; frame < frames; ++frame)
    {
        MeasureGroup measure;
        measure.lidar.reset(new PointCloudXYZI());
        for (int index = 0; index < 20; ++index)
        {
            const double stamp_s = 10.0 + (frame * 20 + index) * 0.005;
            auto sample = std::make_shared<sensor_msgs::msg::Imu>();
            sample->header.stamp = get_ros_time(stamp_s);
            fill(*sample, stamp_s - 10.0);
            measure.imu.push_back(sample);
        }
        PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
        imu.Process(measure, cloud);
    }
}

TEST(G1ImuInitialization, AcceptsGaitJitterThatAveragesOut)
{
    // 2 Hz 步态抖动：比力幅值 1.5 m/s^2 约为 0.15 g，角速度幅值 0.6 rad/s，均值接近静止值。
    // 原逐样本判据（0.04 g 与 0.08 rad/s）会在每个批次内清零窗口。
    ImuProcess imu;
    imu.gravity_ = V3D(0, 0, -9.7947);
    const double two_pi = 2.0 * std::acos(-1.0);
    feedImu(imu, 6, [&](sensor_msgs::msg::Imu &sample, double t) {
        sample.linear_acceleration.z = 9.7947 + 1.5 * std::sin(two_pi * 2.0 * t);
        sample.angular_velocity.x = 0.6 * std::sin(two_pi * 2.0 * t);
    });
    EXPECT_FALSE(imu.imu_need_init_);
    EXPECT_TRUE(imu.after_imu_init_);
    EXPECT_NEAR(imu.mean_acc.z(), 9.7947, 0.5);
}

TEST(G1ImuInitialization, AcceptsModerateRotationAndHigherAccelerationMagnitude)
{
    // 启动时机器人仍在转向或被搬动：持续 0.9 rad/s 与偏高 30% 的比力模长也要完成初始化，
    // 否则整组会因初始化超时反复重启。
    ImuProcess imu;
    imu.gravity_ = V3D(0, 0, -9.7947);
    feedImu(imu, 6, [](sensor_msgs::msg::Imu &sample, double) {
        sample.linear_acceleration.z = 9.7947 * 1.3;
        sample.angular_velocity.z = 0.9;
    });
    EXPECT_FALSE(imu.imu_need_init_);
    EXPECT_TRUE(imu.after_imu_init_);
}

TEST(G1ImuInitialization, StaticWindowIsNotMovingStart)
{
    // 静止窗口（含小幅零偏与噪声）必须走原初始化路径，零偏初值取窗口平均值。
    ImuProcess imu;
    imu.gravity_ = V3D(0, 0, -9.7947);
    feedImu(imu, 6, [](sensor_msgs::msg::Imu &sample, double) {
        sample.linear_acceleration.z = 9.7947 + 0.03;
        sample.angular_velocity.z = 0.012;
    });
    ASSERT_FALSE(imu.imu_need_init_);
    EXPECT_FALSE(imu.movingStart());
}

TEST(G1ImuInitialization, RotationOrAccelerationInWindowIsMovingStart)
{
    // 现场失败会话的窗口：平均角速度 0.05 到 1.25 rad/s，平均比力模长 8.6 到 10.5 m/s^2。
    for (const auto &[gyro_z, acc_z] : {std::pair{0.06, 9.7947}, std::pair{1.25, 9.3}, std::pair{0.01, 8.6},
                                        std::pair{0.01, 10.2}})
    {
        ImuProcess imu;
        imu.gravity_ = V3D(0, 0, -9.7947);
        feedImu(imu, 6, [&](sensor_msgs::msg::Imu &sample, double) {
            sample.linear_acceleration.z = acc_z;
            sample.angular_velocity.z = gyro_z;
        });
        ASSERT_FALSE(imu.imu_need_init_) << gyro_z << " " << acc_z;
        EXPECT_TRUE(imu.movingStart()) << gyro_z << " " << acc_z;
    }
}

TEST(G1ImuInitialization, RejectsWholeWindowWithSustainedRotation)
{
    ImuProcess imu;
    feedImu(imu, 6, [](sensor_msgs::msg::Imu &sample, double) {
        sample.linear_acceleration.z = 9.7947;
        sample.angular_velocity.y = 2.0; // 持续转动且超过平均角速度上限，平均值不会抵消。
    });
    EXPECT_TRUE(imu.imu_need_init_);
    EXPECT_FALSE(imu.after_imu_init_);
    EXPECT_STREQ("mean_angular_rate", imu.initializationWaitReason());
}

TEST(G1ImuInitialization, RejectsWholeWindowWithWrongAccelerationMagnitude)
{
    ImuProcess imu;
    feedImu(imu, 6, [](sensor_msgs::msg::Imu &sample, double) {
        sample.linear_acceleration.z = 2.0; // 偏离重力模长超过 50%。
    });
    EXPECT_TRUE(imu.imu_need_init_);
    EXPECT_STREQ("mean_acceleration_magnitude", imu.initializationWaitReason());
}

TEST(G1ImuInitialization, RecoversAfterRejectedWindow)
{
    ImuProcess imu;
    imu.gravity_ = V3D(0, 0, -9.7947);
    feedImu(imu, 6, [](sensor_msgs::msg::Imu &sample, double) {
        sample.linear_acceleration.z = 9.7947;
        sample.angular_velocity.y = 2.0;
    });
    ASSERT_TRUE(imu.imu_need_init_);
    // 时间戳接续在被拒窗口之后，下一个窗口只含静止数据，应在同一实例内完成初始化。
    for (int frame = 6; frame < 12; ++frame)
    {
        MeasureGroup measure;
        measure.lidar.reset(new PointCloudXYZI());
        for (int index = 0; index < 20; ++index)
        {
            auto sample = std::make_shared<sensor_msgs::msg::Imu>();
            sample->header.stamp = get_ros_time(10.0 + (frame * 20 + index) * 0.005);
            sample->linear_acceleration.z = 9.7947;
            measure.imu.push_back(sample);
        }
        PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
        imu.Process(measure, cloud);
    }
    EXPECT_FALSE(imu.imu_need_init_);
    EXPECT_TRUE(imu.after_imu_init_);
}

TEST(G1ImuInitialization, PreservesWallAndCeilingPointsAfterStationaryInitialization)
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

TEST(G1ImuInitializationDiagnostics, ReportsInvalidDataAndTimeResetWithoutAcceptingThem)
{
    ImuProcess imu;
    MeasureGroup measure;
    auto sample = std::make_shared<sensor_msgs::msg::Imu>();
    sample->header.stamp = get_ros_time(10.0);
    sample->linear_acceleration.z = 9.7947;
    sample->angular_velocity.x = std::nan("");
    measure.imu.push_back(sample);
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    imu.Process(measure, cloud);
    EXPECT_TRUE(imu.imu_need_init_);
    EXPECT_STREQ("non_finite_imu", imu.initializationWaitReason());
    sample->angular_velocity.x = 0;
    imu.Process(measure, cloud);
    EXPECT_STREQ("collecting_window", imu.initializationWaitReason());
    imu.Process(measure, cloud);
    EXPECT_TRUE(imu.imu_need_init_);
    EXPECT_STREQ("imu_stamp_not_increasing", imu.initializationWaitReason());
    sample->header.stamp = get_ros_time(11.0);
    imu.Process(measure, cloud);
    sample->header.stamp = get_ros_time(11.2);
    imu.Process(measure, cloud);
    EXPECT_TRUE(imu.imu_need_init_);
    EXPECT_STREQ("imu_gap_over_0.1s", imu.initializationWaitReason());
}
