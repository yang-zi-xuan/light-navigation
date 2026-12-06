#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "point_lio_enhance/Estimator.h"
#include "point_lio_enhance/li_initialization.h"
#include "point_lio_enhance/parameters.h"

namespace {

void initFilterForVelTest()
{
    kf_output.init_dyn_share_modified_3h(
        get_f_output, df_dx_output, process_noise_cov_output,
        retract_P, h_model_output, h_model_IMU_output, h_model_Vel_output);
    state_output x0;
    x0.pos.setZero();
    x0.rot = SO3(Eigen::AngleAxisd(0.35, V3D(0.2, -0.5, 0.8).normalized()).toRotationMatrix());
    x0.offset_R_V_to_I = SO3(Eigen::AngleAxisd(-0.7, V3D(0.6, 0.3, -0.7).normalized()).toRotationMatrix());
    x0.offset_t_V_to_I = V3D(0.05, -0.04, 0.30);
    x0.vel = V3D(0.7, -0.3, 0.15);
    x0.omg = V3D(0.25, -0.4, 0.6);
    x0.acc.setZero();
    x0.gravity = V3D(0.0, 0.0, -9.7947);
    x0.bg.setZero();
    x0.ba.setZero();
    kf_output.change_x(x0);

    Eigen::Matrix<double, 30, 30> P0 = Eigen::Matrix<double, 30, 30>::Identity() * 0.05;
    kf_output.change_P(P0);

    extrinsic_est_en = false;
    vel_meas_cov = 0.04;
    vel_meas_cov_z = 0.16;
    vel_max_input_var = 0.5;
    vel_max_speed = 2.5;
    vel_chi2_gate = 11.34;
    vel_zero_z = false;
    chassis_vel_var = V3D(0.01, 0.01, 0.01);
    chassis_angvel_avr = V3D(-5.0, -5.0, -5.0); // Regression test: negative angular rate must never make R_VEL negative!
}

V3D evalPredictedVel(const state_output &s, bool in_imu_frame)
{
    const Eigen::Matrix3d R_WI_T = s.rot.transpose();
    const V3D v_imu = R_WI_T * s.vel;
    if (in_imu_frame)
        return v_imu;
    const Eigen::Matrix3d R_VI = s.offset_R_V_to_I.transpose();
    return R_VI * (v_imu + s.omg.cross(s.offset_t_V_to_I));
}

TEST(VelocityFusionTest, ImuFrameJacobianMatchesFiniteDifference)
{
    initFilterForVelTest();
    vel_in_imu_frame = true;
    state_output s = kf_output.get_x();
    chassis_vel_avr = evalPredictedVel(s, true);

    esekfom::dyn_share_modified<double> dyn;
    h_model_Vel_output(s, dyn);
    ASSERT_TRUE(dyn.valid);
    EXPECT_LT(dyn.z_VEL.norm(), 1e-12);
    // Strict positive covariance even when chassis_angvel_avr is large negative
    EXPECT_GT(dyn.R_VEL(0), 0.04);
    EXPECT_GT(dyn.R_VEL(1), 0.04);
    EXPECT_GT(dyn.R_VEL(2), 0.16);

    const double eps = 1e-6;
    for (int col : {3, 4, 5, 12, 13, 14})
    {
        Eigen::Matrix<double, 30, 1> dx = Eigen::Matrix<double, 30, 1>::Zero();
        dx(col) = eps;
        state_output sp = s;
        sp.boxplus(dx);
        state_output sm = s;
        dx(col) = -eps;
        sm.boxplus(dx);
        const V3D fd = (evalPredictedVel(sp, true) - evalPredictedVel(sm, true)) / (2.0 * eps);
        const V3D ana = dyn.h_x_VEL.col(col);
        EXPECT_NEAR(ana.x(), fd.x(), 1e-5) << "col=" << col;
        EXPECT_NEAR(ana.y(), fd.y(), 1e-5) << "col=" << col;
        EXPECT_NEAR(ana.z(), fd.z(), 1e-5) << "col=" << col;
    }
}

TEST(VelocityFusionTest, RigidVehicleFrameJacobianMatchesFiniteDifference)
{
    initFilterForVelTest();
    vel_in_imu_frame = false;
    extrinsic_est_en = true;
    state_output s = kf_output.get_x();
    chassis_vel_avr = evalPredictedVel(s, false);

    esekfom::dyn_share_modified<double> dyn;
    h_model_Vel_output(s, dyn);
    ASSERT_TRUE(dyn.valid);
    EXPECT_LT(dyn.z_VEL.norm(), 1e-12);

    const double eps = 1e-6;
    for (int col : {3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17})
    {
        Eigen::Matrix<double, 30, 1> dx = Eigen::Matrix<double, 30, 1>::Zero();
        dx(col) = eps;
        state_output sp = s;
        sp.boxplus(dx);
        state_output sm = s;
        dx(col) = -eps;
        sm.boxplus(dx);
        const V3D fd = (evalPredictedVel(sp, false) - evalPredictedVel(sm, false)) / (2.0 * eps);
        const V3D ana = dyn.h_x_VEL.col(col);
        EXPECT_NEAR(ana.x(), fd.x(), 1e-5) << "col=" << col;
        EXPECT_NEAR(ana.y(), fd.y(), 1e-5) << "col=" << col;
        EXPECT_NEAR(ana.z(), fd.z(), 1e-5) << "col=" << col;
    }
}

TEST(VelocityFusionTest, RejectsDegradedVarianceAndChiSquareOutliers)
{
    initFilterForVelTest();
    vel_in_imu_frame = true;
    state_output s = kf_output.get_x();
    const V3D orig_vel = s.vel;

    // 1. Degraded variance from g1_body_odometry (+6.25) must be rejected without mutating state.
    chassis_vel_avr = V3D(0.0, 0.0, 0.0);
    chassis_vel_var = V3D(6.25, 6.25, 6.25);
    kf_output.update_iterated_dyn_share_VEL();
    EXPECT_NEAR((kf_output.get_x().vel - orig_vel).norm(), 0.0, 1e-12);

    // 2. Sudden slip outlier (+2.2 m/s) must fail 3-DoF chi2 gate and leave state untouched.
    chassis_vel_var = V3D(0.005, 0.005, 0.005);
    chassis_vel_avr = evalPredictedVel(s, true) + V3D(2.2, 0.0, 0.0);
    kf_output.update_iterated_dyn_share_VEL();
    EXPECT_NEAR((kf_output.get_x().vel - orig_vel).norm(), 0.0, 1e-12);

    // 3. Valid stationary ZUPT measurement must pull drifted velocity smoothly toward 0.
    chassis_vel_var = V3D(0.002, 0.002, 0.002);
    chassis_vel_avr = V3D::Zero();
    const double initial_speed = kf_output.get_x().vel.norm();
    for (int i = 0; i < 20; ++i)
        kf_output.update_iterated_dyn_share_VEL();
    EXPECT_LT(kf_output.get_x().vel.norm(), 0.25 * initial_speed);
}

TEST(VelocityFusionTest, OdomVelCallbackFiltersDegradedAndNeverShutsDownOnOverflow)
{
    vel_deque.clear();
    vel_var_deque.clear();
    last_timestamp_vel = -1.0;
    vel_max_input_var = 0.5;
    vel_max_speed = 2.5;

    rclcpp::init(0, nullptr);

    // Degraded sample (var = 6.25) must be dropped cleanly
    auto bad = std::make_shared<nav_msgs::msg::Odometry>();
    bad->header.stamp = get_ros_time(100.0);
    bad->twist.covariance[0] = bad->twist.covariance[7] = bad->twist.covariance[14] = 6.25;
    odom_vel_cbk(bad);
    EXPECT_TRUE(vel_deque.empty());

    // Pushing > 4096 valid samples must drop oldest without calling rclcpp::shutdown()
    for (int i = 0; i < 4200; ++i)
    {
        auto msg = std::make_shared<nav_msgs::msg::Odometry>();
        msg->header.stamp = get_ros_time(100.0 + i * 0.01);
        msg->twist.twist.linear.x = 0.1;
        msg->twist.covariance[0] = msg->twist.covariance[7] = msg->twist.covariance[14] = 0.01;
        odom_vel_cbk(msg);
    }
    EXPECT_TRUE(rclcpp::ok());
    EXPECT_EQ(vel_deque.size(), 4096U);
    EXPECT_EQ(vel_var_deque.size(), 4096U);
    EXPECT_NEAR(get_time_sec(vel_deque.back()->header.stamp), 100.0 + 4199 * 0.01, 1e-6);

    vel_deque.clear();
    vel_var_deque.clear();
    rclcpp::shutdown();
}

}  // namespace
