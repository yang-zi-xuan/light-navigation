// 验证初始姿态、重力及地面参考使用同一 map 坐标系，测试不创建 ROS 节点。
#include "point_lio_enhance/IMU_Processing.h"
#include "point_lio_enhance/stationary_imu.h"

#include <gtest/gtest.h>

namespace
{
constexpr double kGravity = 9.7947;
constexpr double kTolerance = 1e-10;

// 构造已知的 IMU 到重力水平参考姿态，偏航由被测接口单独输入。
Eigen::Matrix3d gravityLevelPose(double roll_rad, double pitch_rad)
{
    return (Eigen::AngleAxisd(pitch_rad, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll_rad, Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

TEST(ImuInitialization, VerticalGravityPreservesExistingRollPitchAndYaw)
{
    ImuProcess imu;
    imu.gravity_ = Eigen::Vector3d(0.0, 0.0, -kGravity);
    const Eigen::Matrix3d level_pose = gravityLevelPose(-0.17, 0.31);
    const Eigen::Vector3d measured_acc = level_pose.transpose() * -imu.gravity_;

    for (double yaw_rad : {0.0, 0.8, -2.1})
    {
        Eigen::Matrix3d initialized_pose;
        imu.Set_init(measured_acc, initialized_pose, yaw_rad);
        const Eigen::Matrix3d expected_pose =
            Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) * level_pose;
        EXPECT_TRUE(initialized_pose.isApprox(expected_pose, kTolerance));
        EXPECT_TRUE((initialized_pose * measured_acc).isApprox(-imu.gravity_, kTolerance));
    }
}

TEST(ImuInitialization, TiltedGravityAppliesYawBeforeMapReference)
{
    // 水平旋转轴给出已知最短旋转，独立于被测接口的两向量求旋转实现。
    const Eigen::Matrix3d map_reference =
        Eigen::AngleAxisd(0.12, Eigen::Vector3d(1.0, 2.0, 0.0).normalized()).toRotationMatrix();
    ImuProcess imu;
    imu.gravity_ = map_reference * Eigen::Vector3d(0.0, 0.0, -kGravity);
    const Eigen::Matrix3d level_pose = gravityLevelPose(0.09, -0.24);
    const Eigen::Vector3d measured_acc =
        level_pose.transpose() * Eigen::Vector3d(0.0, 0.0, kGravity);

    for (double yaw_rad : {0.0, 1.2, -2.4})
    {
        Eigen::Matrix3d initialized_pose;
        imu.Set_init(measured_acc, initialized_pose, yaw_rad);
        const Eigen::Matrix3d expected_pose =
            map_reference * Eigen::AngleAxisd(yaw_rad, Eigen::Vector3d::UnitZ()) * level_pose;
        EXPECT_TRUE(initialized_pose.isApprox(expected_pose, kTolerance));
        EXPECT_TRUE((initialized_pose * measured_acc).isApprox(-imu.gravity_, kTolerance));
        EXPECT_NEAR(initialized_pose.determinant(), 1.0, kTolerance);
    }
}

TEST(ImuInitialization, GroundReferencePreservesBaseOriginPlaneAndImuResidual)
{
    const Eigen::Vector3d normal(0.012404794309792896, -0.002728797415221307, 0.9999193341179069);
    constexpr double plane_offset_m = 0.15723476831213473;
    const Eigen::Vector3d axis = normal.cross(Eigen::Vector3d::UnitZ());
    const Eigen::Matrix3d map_reference =
        Eigen::AngleAxisd(std::acos(normal.z()), axis.normalized()).toRotationMatrix();
    const Eigen::Vector3d old_gravity(0.0, 0.0, -kGravity);
    const Eigen::Matrix3d old_pose = gravityLevelPose(-0.012, 0.30);
    const Eigen::Vector3d measured_acc = old_pose.transpose() * -old_gravity;
    ImuProcess imu;
    imu.gravity_ = map_reference * old_gravity;
    Eigen::Matrix3d new_pose;
    imu.Set_init(measured_acc, new_pose, 0.0);

    // 两种 map 均把机体起点放在零点，IMU 位置按同一个机体外参换算。
    const Eigen::Vector3d base_in_imu(-0.25, -0.02, -0.10);
    const Eigen::Vector3d lidar_in_imu(-0.011, -0.02329, 0.04412);
    const Eigen::Vector3d old_imu_position = -old_pose * base_in_imu;
    const Eigen::Vector3d new_imu_position = -new_pose * base_in_imu;
    EXPECT_LT((new_imu_position + new_pose * base_in_imu).norm(), kTolerance);

    // 同一平面中不同距离的点由 LiDAR 转到新 map 后应具有相同高度。
    for (double x_m : {-3.0, 0.0, 8.0})
    {
        constexpr double y_m = 1.5;
        const Eigen::Vector3d old_point(
            x_m, y_m, (-plane_offset_m - normal.x() * x_m - normal.y() * y_m) / normal.z());
        const Eigen::Vector3d lidar_point =
            old_pose.transpose() * (old_point - old_imu_position) - lidar_in_imu;
        const Eigen::Vector3d new_point =
            new_pose * (lidar_point + lidar_in_imu) + new_imu_position;
        EXPECT_TRUE(new_point.isApprox(map_reference * old_point, kTolerance));
        EXPECT_NEAR(new_point.z(), -plane_offset_m, kTolerance);
    }

    // 世界系加速度与重力同时旋转，IMU 系下的观测残差保持不变。
    const Eigen::Vector3d old_acceleration(0.2, -0.1, 0.05);
    const Eigen::Vector3d bias(0.003, 0.002, 0.001);
    const Eigen::Vector3d old_residual =
        measured_acc - old_pose.transpose() * (old_acceleration - old_gravity) - bias;
    const Eigen::Vector3d new_residual =
        measured_acc - new_pose.transpose() * (map_reference * old_acceleration - imu.gravity_) -
        bias;
    EXPECT_TRUE(new_residual.isApprox(old_residual, kTolerance));
}
TEST(StationaryImu, WindowToleratesAnIsolatedSpikeAndRejectsGait)
{
    g1_lio::StationaryImuWindow quiet, walking;
    for (int index = 0; index <= 240; ++index)
    {
        const double t = 10.0 + index * 0.005;
        quiet.append(t, V3D(index == 80 ? 0.8 : 0.0, 0.0, kGravity), V3D::Zero());
        walking.append(t, V3D(1.5 * std::sin(index * 0.1), 0.0, kGravity),
                       V3D(0.0, 0.2 * std::cos(index * 0.1), 0.0));
    }
    const auto good = quiet.summary(11.2);
    EXPECT_TRUE(good.ready);
    EXPECT_TRUE(good.quiet) << good.reason;
    const auto bad = walking.summary(11.2);
    EXPECT_TRUE(bad.ready);
    EXPECT_FALSE(bad.quiet);
}

TEST(StationaryImu, CausalQueryExcludesFutureMotionAndNewMotionRevokesQuiet)
{
    g1_lio::StationaryImuWindow window;
    for (int index = 0; index <= 240; ++index)
        window.append(10.0 + index * 0.005, V3D(0.0, 0.0, kGravity), V3D::Zero());
    window.append(11.205, V3D(0.0, 0.0, kGravity), V3D(0.0, 0.4, 0.0));
    EXPECT_TRUE(window.summary(11.2).quiet);
    EXPECT_FALSE(window.summary(11.205).quiet);
    EXPECT_LE(window.summary(11.15).stamp, 11.15 + 1e-8);
    EXPECT_TRUE(window.summary(11.15).quiet);
    EXPECT_FALSE(window.summary(11.4).ready);
}

TEST(StationaryImu, GapOrClockReversalRequiresANewWindow)
{
    g1_lio::StationaryImuWindow window;
    for (int index = 0; index <= 220; ++index)
        window.append(10.0 + index * 0.005, V3D(0.0, 0.0, kGravity), V3D::Zero());
    ASSERT_TRUE(window.summary(11.1).quiet);
    window.append(11.5, V3D(0.0, 0.0, kGravity), V3D::Zero());
    EXPECT_FALSE(window.summary(11.5).ready);
    window.append(9.0, V3D(0.0, 0.0, kGravity), V3D::Zero());
    EXPECT_FALSE(window.summary(9.0).ready);
}


TEST(ImuInitialization, ProcessCompletesAfterEnoughSamplesWithDuplicateBoundaryThenStaysInitialized)
{
    ImuProcess imu;
    imu.gravity_ = V3D(0,0,-kGravity);
    PointCloudXYZI::Ptr output(new PointCloudXYZI());
    const auto sample = [](int index) {
        auto message = std::make_shared<sensor_msgs::msg::Imu>();
        message->header.stamp = rclcpp::Time(10000000000LL + index * 5000000LL);
        message->linear_acceleration.z = kGravity;
        message->linear_acceleration.x = index == 80 ? 0.8 : 0.0;
        return message;
    };
    for (int frame=0;frame<12;++frame) {
        MeasureGroup group;
        group.lidar.reset(new PointCloudXYZI());
        group.lidar->push_back(PointType());
        // Repeated frame boundary must not reset initialization.
        for(int i=frame*20; i<=frame*20+20; ++i) group.imu.push_back(sample(i));
        imu.Process(group,output);
    }
    ASSERT_FALSE(imu.imu_need_init_);
    const auto accepted_acc=imu.mean_acc;
    MeasureGroup moving;
    moving.lidar.reset(new PointCloudXYZI());
    auto message=sample(250); message->angular_velocity.z=1.0;
    moving.imu.push_back(message);
    imu.Process(moving,output);
    EXPECT_FALSE(imu.imu_need_init_);
    EXPECT_TRUE(imu.mean_acc.isApprox(accepted_acc,0.0));
}

} // namespace
