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
