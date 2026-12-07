#pragma once

#include <array>

#include "g1_body_odometry/types.hpp"

namespace g1_body_odometry {

struct ContactCorner {
  Vec3 r_i = Vec3::Zero();     // IMU origin to URDF sphere center, in IMU axes, m.
  Vec3 rdot_i = Vec3::Zero();  // Joint contribution only, in IMU axes, m/s.
  double confidence = 0.0;    // Relative evidence in [0, 1], not a calibrated probability.
  bool candidate = false;    // Instantaneous rule gate. The estimator owns dwell and anchors.
};

struct ContactFrame {
  // Left then right; each foot is heel +y, heel -y, toe +y, toe -y.
  std::array<ContactCorner, 8> corners{};
  bool support_geometry = false;  // At least one geometrically eligible corner.
};

// Waist joint order follows LowState indexes 12, 13, 14: yaw, roll, pitch.
// The torso IMU shares torso_link axes in the pinned URDF.
Mat3 torso_rotation(const std::array<double, 3>& waist);
Vec3 pelvis_to_imu();

// Rigid transform from the lidar point frame to a target fixed on the torso.
// Pass the configured lidar pose in g1_base_link for the navigation reference.
struct LidarMount {
  Mat3 rotation = Mat3::Identity();
  Vec3 translation = Vec3::Zero();
};
struct MountedFrameState {
  Vec3 position;
  Quat orientation;
  Vec3 linear;   // Velocity of the target origin, in target axes.
  Vec3 angular;
  Mat3 target_in_pelvis;
  Vec3 origin_in_pelvis;
};

MountedFrameState mounted_frame_state(const Estimate& estimate, const std::array<double, 3>& waist_q,
    const std::array<double, 3>& waist_dq, const LidarMount& lidar_in_target);

struct LioImuVelocity {
  Vec3 linear_imu = Vec3::Zero();   // Mid-360 IMU origin velocity in g1_lio_imu frame, m/s.
  Vec3 angular_imu = Vec3::Zero();  // Mid-360 IMU angular velocity in g1_lio_imu frame, rad/s.
  std::array<double, 36> twist_covariance{};
  bool valid = false;               // True iff translation_valid && finite waist kinematics.
};

// Propagate pelvis twist through the 3-DOF waist (LowState indexes 12..14) and
// pinned URDF torso->mid360->g1_lio_imu extrinsics so LIO can fuse IMU-frame velocity
// directly without a rigid-waist assumption.
LioImuVelocity compute_lio_imu_velocity(
    const Estimate& estimate,
    const std::array<double, 3>& waist_q,
    const std::array<double, 3>& waist_dq,
    const Vec3& lidar_t_wrt_imu = Vec3{-0.011, -0.02329, 0.04412});

class ContactFrontend {
 public:
  explicit ContactFrontend(const Config& config);

  // R_oi rotates IMU vectors into odom; v_oi is IMU-origin velocity in odom.
  // Before a valid velocity exists, bootstrap only from left/right consistency.
  ContactFrame evaluate(const Sample& sample, const Mat3& R_oi, const Vec3& v_oi,
                        const Vec3& b_g, bool velocity_trusted) const;

 private:
  Config config_;
};

}  // namespace g1_body_odometry
