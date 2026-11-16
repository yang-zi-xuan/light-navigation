#pragma once

#include <array>
#include <cstdint>
#include <limits>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace g1_body_odometry {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Quat = Eigen::Quaterniond;
using Legs = std::array<double, 12>;

enum class Mode : std::uint8_t {
  UNINIT,
  ATTITUDE_ONLY,
  STATIC_LOCK,
  STANCE_TRACKING,
  INERTIAL_BRIDGE,
  DEGRADED,
  FAULT
};

struct Sample {
  std::int64_t stamp_ns = 0;
  std::uint32_t tick = 0;
  std::uint8_t mode_pr = 0;
  Vec3 accel = Vec3::Zero();  // Specific force, in the pelvis IMU frame, m/s².
  Vec3 gyro = Vec3::Zero();   // Uncorrected angular rate in the same frame, rad/s.
  Quat orientation = Quat::Identity();  // Board attitude, wxyz on the wire.
  Legs q{};
  Legs dq{};
  Legs tau{};
  double torso_tilt_error_rad = std::numeric_limits<double>::quiet_NaN();
};

struct Config {
  Vec3 gyro_bias_prior{-0.002870, 0.003148, 0.004985};
  Vec3 gyro_noise_density{1.46e-4, 1.72e-4, 1.50e-4};
  Vec3 accel_noise_density{1.43e-3, 1.72e-3, 1.74e-3};
  double gyro_bias_prior_sigma = 3e-4;
  double gyro_bias_random_walk = 5e-6;
  double gyro_bias_limit = 0.005;
  double accel_bias_limit = 0.15;
  double gravity = 9.7947;
  double static_window_s = 0.5;
  double static_gyro_mean = 0.002;
  double static_gyro_sample = 0.03;
  double static_accel_margin = 0.3;
  double static_dq_rms = 0.05;
  double min_dt_s = 0.0002;
  double short_gap_s = 0.010;
  double bridge_gap_s = 0.050;
  double reject_gap_s = 0.200;
  double bridge_limit_s = 0.300;
  double stale_timeout_s = 0.250;
  double fault_timeout_s = 1.0;
  double speed_limit = 2.5;
  double contact_speed = 0.1;
  double contact_point_height = 0.015;
  double contact_foot_height = 0.020;
  double contact_dwell_s = 0.030;
  double contact_cooldown_s = 0.100;
  double contact_position_sigma = 0.003;
  double contact_velocity_sigma = 0.05;
  double contact_gate = 14.2;
  double upright_limit_rad = 0.80;
  double impact_accel = 18.0;
  double impact_gyro = 4.0;
  double torso_tilt_limit_rad = 0.25;
};

struct Estimate {
  Mode mode = Mode::UNINIT;
  std::int64_t stamp_ns = 0;
  bool attitude_valid = false;
  bool translation_valid = false;
  // Pose is for the pelvis origin; twist is expressed in pelvis axes.
  Vec3 position = Vec3::Zero();
  Quat orientation = Quat::Identity();
  Vec3 linear_body = Vec3::Zero();
  Vec3 angular_body = Vec3::Zero();
  Vec3 gyro_bias = Vec3::Zero();
  Vec3 accel_bias = Vec3::Zero();
  std::array<double, 36> pose_covariance{};
  std::array<double, 36> twist_covariance{};
  std::array<double, 8> contact_confidence{};
  std::uint8_t anchor_mask = 0;
  std::uint64_t gap_count = 0;
  std::uint64_t rejected_count = 0;
  std::uint64_t duplicate_imu_count = 0;
  std::uint64_t disorder_count = 0;
  std::uint64_t epoch = 0;
  double reject_fraction = 0.0;
  double degraded_time_s = 0.0;
  const char* reason = "awaiting_input";
};

inline const char* mode_name(Mode mode) {
  switch (mode) {
    case Mode::UNINIT: return "UNINIT";
    case Mode::ATTITUDE_ONLY: return "ATTITUDE_ONLY";
    case Mode::STATIC_LOCK: return "STATIC_LOCK";
    case Mode::STANCE_TRACKING: return "STANCE_TRACKING";
    case Mode::INERTIAL_BRIDGE: return "INERTIAL_BRIDGE";
    case Mode::DEGRADED: return "DEGRADED";
    case Mode::FAULT: return "FAULT";
  }
  return "FAULT";
}

}  // namespace g1_body_odometry
