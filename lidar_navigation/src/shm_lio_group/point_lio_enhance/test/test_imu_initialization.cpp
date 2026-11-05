// 验证初始姿态、重力及地面参考使用同一 map 坐标系，测试不创建 ROS 节点。
#include "point_lio_enhance/IMU_Processing.h"
#include "point_lio_enhance/stationary_update.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <limits>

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

TEST(StationaryUpdate, ZeroMotionPriorDoesNotInventAnAttitudeObservation)
{
    state_output state;
    constexpr double yaw = 1.2;
    state.rot = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix() *
                Eigen::AngleAxisd(3.5 * std::acos(-1.0) / 180.0, V3D::UnitY()).toRotationMatrix();
    state.pos = V3D(100.0, -50.0, 2.0);
    state.vel = V3D(8.0, 0.0, 0.0);
    state.acc = V3D(0.6, 0.0, 0.0);
    state.omg = V3D(0.02, -0.01, 0.03);
    state.gravity = V3D(0.0, 0.0, -kGravity);
    state.bg = V3D(0.01, 0.02, -0.01);
    state.ba = V3D(0.02, -0.01, 0.03);
    const state_output before = state;
    Eigen::Matrix<double, 30, 30> covariance = Eigen::Matrix<double, 30, 30>::Identity() * 0.01;
    // Position/velocity correlation would move the map anchor under a full-state gain.
    covariance(0, 12) = covariance(12, 0) = 0.003;
    covariance.block<3, 3>(27, 27) *= 0.01;
    for (int update = 0; update < 50; ++update)
    {
        ASSERT_TRUE(g1_lio::applyStationaryUpdate(state, covariance));
        const auto factorization = Eigen::LLT<Eigen::Matrix<double, 30, 30>>(covariance);
        EXPECT_EQ(factorization.info(), Eigen::Success);
        EXPECT_LT((covariance - covariance.transpose()).norm(), 1e-12);
    }
    EXPECT_LT(state.vel.norm(), 0.05);
    EXPECT_LT(state.acc.norm(), 0.02);
    EXPECT_LT(state.omg.norm(), 0.001);
    // Without IMU-induced cross-covariance this prior supplies neither tilt nor
    // yaw information. The initial 3.5 degree tilt must remain untouched.
    EXPECT_TRUE(state.rot.isApprox(before.rot, 0.0));
    EXPECT_TRUE(state.pos.isApprox(before.pos, 0.0));
    EXPECT_TRUE(state.gravity.isApprox(before.gravity, 0.0));
    EXPECT_TRUE(state.offset_R_V_to_I.isApprox(before.offset_R_V_to_I, 0.0));
    EXPECT_TRUE(state.offset_t_V_to_I.isApprox(before.offset_t_V_to_I, 0.0));
}

TEST(StationaryUpdate, ImuCrossCovarianceAllowsBiasAndTiltCorrections)
{
    state_output state;
    state.gravity = V3D(0.0, 0.0, -kGravity);
    state.rot = Eigen::AngleAxisd(3.5 * std::acos(-1.0) / 180.0, V3D::UnitY()).toRotationMatrix();
    state.vel = V3D(0.3, 0.0, 0.0);
    state.acc = V3D(0.6, 0.0, 0.0);
    state.omg = V3D(0.0, 0.0, 0.02);
    state.ba = V3D(0.02, -0.01, 0.03);
    state.bg = V3D(0.01, 0.02, -0.01);
    state.pos = V3D(100.0, -50.0, 2.0);
    const state_output before = state;
    using Matrix30 = Eigen::Matrix<double, 30, 30>;
    Matrix30 covariance = Matrix30::Identity() * 0.01;
    // These PSD factors represent the correlation signs established by the IMU
    // equations: acc/tilt correlate, while acc/ba and omg/bg anticorrelate.
    Eigen::Matrix<double, 30, 3> coupling = Eigen::Matrix<double, 30, 3>::Zero();
    coupling(4, 0) = 0.03;
    coupling(18, 0) = 0.10;
    coupling(27, 0) = -0.05;
    coupling(17, 1) = 0.03;
    coupling(26, 1) = -0.06;
    const V3D vertical_body = before.rot.transpose() * V3D::UnitZ();
    coupling.block<3, 1>(3, 2) = 0.04 * vertical_body;
    coupling(12, 2) = 0.10;
    covariance.noalias() += coupling * coupling.transpose();
    ASSERT_TRUE(g1_lio::applyStationaryUpdate(state, covariance));
    EXPECT_LT(state.acc.norm(), before.acc.norm());
    EXPECT_LT(state.omg.norm(), before.omg.norm());
    EXPECT_GT(state.ba.x(), before.ba.x());
    EXPECT_GT(state.bg.z(), before.bg.z());
    EXPECT_LT(std::acos(std::clamp((state.rot * V3D::UnitZ()).z(), -1.0, 1.0)),
              3.5 * std::acos(-1.0) / 180.0);
    EXPECT_TRUE(state.pos.isApprox(before.pos, 0.0));
    EXPECT_TRUE(state.gravity.isApprox(before.gravity, 0.0));
    Eigen::Matrix<double, 30, 1> applied;
    state.boxminus(applied, before);
    EXPECT_NEAR(vertical_body.dot(applied.segment<3>(3)), 0.0, 1e-12);
    EXPECT_LT((covariance - covariance.transpose()).norm(), 1e-12);
    EXPECT_EQ(Eigen::LLT<Matrix30>(covariance).info(), Eigen::Success);
}

TEST(StationaryUpdate, SmallPriorUncertaintyRemainsConsistentAndInvalidInputIsAtomic)
{
    state_output state;
    state.gravity = V3D(0.0, 0.0, -kGravity);
    state.vel = V3D(8.0, 0.0, 0.0);
    Eigen::Matrix<double, 30, 30> covariance = Eigen::Matrix<double, 30, 30>::Identity() * 1e-4;
    ASSERT_TRUE(g1_lio::applyStationaryUpdate(state, covariance));
    EXPECT_NEAR(state.vel.x(), 8.0 * 0.0025 / 0.0026, 1e-10);
    const auto factorization = Eigen::LLT<Eigen::Matrix<double, 30, 30>>(covariance);
    EXPECT_EQ(factorization.info(), Eigen::Success);
    const V3D before_velocity = state.vel;
    const auto before_covariance = covariance;
    EXPECT_FALSE(g1_lio::applyStationaryUpdate(state, covariance,
                  std::numeric_limits<double>::quiet_NaN()));
    EXPECT_TRUE(state.vel.isApprox(before_velocity, 0.0));
    EXPECT_TRUE(covariance.isApprox(before_covariance, 0.0));
}

TEST(ImuInitialization, InitialBiasUncertaintyPreservesTangentGravityNullspace)
{
    ImuProcess imu;
    imu.gravity_ = V3D(0.0, 0.0, -kGravity);
    imu.initial_accel_bias_std_m_s2 = 0.1;
    const M3D rotation = gravityLevelPose(0.21, -0.34);
    using Matrix30 = Eigen::Matrix<double, 30, 30>;
    const Matrix30 prior = Matrix30::Identity() * 1e-7;
    Matrix30 covariance = prior;
    imu.AddInitialBiasUncertainty(covariance, rotation);
    const Matrix30 added = covariance - prior;
    EXPECT_LT((covariance - covariance.transpose()).norm(), 1e-12);
    EXPECT_EQ(Eigen::LLT<Matrix30>(covariance).info(), Eigen::Success);
    const Eigen::SelfAdjointEigenSolver<Matrix30> spectrum(added);
    ASSERT_EQ(spectrum.info(), Eigen::Success);
    EXPECT_GE(spectrum.eigenvalues().minCoeff(), -1e-12);
    EXPECT_TRUE((added.block<3, 3>(27, 27).isApprox(M3D::Identity() * 0.01, 1e-12)));
    EXPECT_GT((added.block<3, 3>(3, 27).norm()), 1e-5);

    // Recover the actual injected factor from its ba cross-block. A reversed
    // rot/ba sign fails this physical nullspace check even though P stays PSD.
    Eigen::Matrix<double, 30, 3> factor = added.block<30, 3>(0, 27) / imu.initial_accel_bias_std_m_s2;
    const V3D gravity_body = rotation.transpose() * (-imu.gravity_);
    const V3D up = gravity_body.normalized();
    Eigen::Matrix<double, 3, 30> H = Eigen::Matrix<double, 3, 30>::Zero();
    H.block<3, 3>(0, 3) << SKEW_SYM_MATRX(gravity_body);
    H.block<3, 3>(0, 27).setIdentity();
    const M3D tangent = M3D::Identity() - up * up.transpose();
    EXPECT_LT((tangent * H * factor).norm(), 1e-12);
    EXPECT_TRUE((H * factor).isApprox(up * up.transpose() * imu.initial_accel_bias_std_m_s2, 1e-12));
}
} // namespace
