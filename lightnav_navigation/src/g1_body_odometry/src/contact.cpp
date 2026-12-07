#include "g1_body_odometry/contact.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "urdf_geometry.hpp"

namespace g1_body_odometry {
namespace {

constexpr std::size_t kJointsPerLeg = 6;
constexpr std::size_t kCornersPerFoot = 4;

struct FootGeometry {
  Vec3 up_i;
  Vec3 knee_i;
};

FootGeometry compute_foot(const Sample& sample, std::size_t foot, ContactFrame& result) {
  Mat3 rotation = Mat3::Identity();
  Vec3 position = -pelvis_to_imu();
  std::array<Vec3, kJointsPerLeg> origins;
  std::array<Vec3, kJointsPerLeg> axes;

  for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
    const auto& joint = urdf_geometry::kLegs[foot][j];
    const Eigen::Map<const Vec3> axis(joint.axis);
    position += rotation * Eigen::Map<const Vec3>(joint.origin);
    if (joint.fixed_pitch != 0.0) {
      rotation *= Eigen::AngleAxisd(joint.fixed_pitch, Vec3::UnitY()).toRotationMatrix();
    }
    origins[j] = position;
    axes[j] = rotation * axis;
    const std::size_t index = foot * kJointsPerLeg + j;
    rotation *= Eigen::AngleAxisd(sample.q[index], axis).toRotationMatrix();
  }

  for (std::size_t c = 0; c < kCornersPerFoot; ++c) {
    auto& corner = result.corners[foot * kCornersPerFoot + c];
    // Sphere centers are fixed points in the foot. The 5 mm radius is common
    // to every sphere and cancels in all relative-height comparisons.
    corner.r_i = position + rotation * Eigen::Map<const Vec3>(urdf_geometry::kSoleCenters[foot][c]);
    for (std::size_t j = 0; j < kJointsPerLeg; ++j) {
      const std::size_t index = foot * kJointsPerLeg + j;
      corner.rdot_i += sample.dq[index] * axes[j].cross(corner.r_i - origins[j]);
    }
  }
  return {rotation.col(2), origins[3]};
}

bool finite_legs(const Legs& values) {
  return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

}  // namespace

Mat3 torso_rotation(const std::array<double, 3>& waist) {
  Mat3 rotation = Mat3::Identity();
  for (std::size_t j = 0; j < waist.size(); ++j) {
    rotation *= Eigen::AngleAxisd(waist[j], Eigen::Map<const Vec3>(
      urdf_geometry::kWaistAxes[j])).toRotationMatrix();
  }
  return rotation;
}

Vec3 pelvis_to_imu() {
  return Eigen::Map<const Vec3>(urdf_geometry::kPelvisToImu);
}

MountedFrameState mounted_frame_state(const Estimate& estimate, const std::array<double, 3>& waist_q,
    const std::array<double, 3>& waist_dq, const LidarMount& lidar_in_target) {
  // Pinned g1_29dof URDF waist chain (pelvis -> waist_yaw -> waist_roll -> torso_link -> mid360_link).
  const Vec3 p0 = Vec3::Zero();
  const Vec3 a0 = Eigen::Map<const Vec3>(urdf_geometry::kWaistAxes[0]);
  const Mat3 r1 = Eigen::AngleAxisd(waist_q[0], a0).toRotationMatrix();

  const Vec3 p1 = r1 * Vec3{-0.0039635, 0.0, 0.044};
  const Vec3 a1 = r1 * Eigen::Map<const Vec3>(urdf_geometry::kWaistAxes[1]);
  const Mat3 r2 = r1 * Eigen::AngleAxisd(waist_q[1], Eigen::Map<const Vec3>(urdf_geometry::kWaistAxes[1])).toRotationMatrix();

  const Vec3 p2 = p1;
  const Vec3 a2 = r2 * Eigen::Map<const Vec3>(urdf_geometry::kWaistAxes[2]);
  const Mat3 r_torso_in_pelvis =
      r2 * Eigen::AngleAxisd(waist_q[2], Eigen::Map<const Vec3>(urdf_geometry::kWaistAxes[2])).toRotationMatrix();

  // torso_link -> mid360_link fixed URDF joint (xyz=[0.0002835, 3e-5, 0.428434], rpy=[pi, 0.05112069379091391, 0]).
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kMid360Pitch = 0.05112069379091391;
  const Mat3 r_mid360_in_torso =
      Eigen::AngleAxisd(kMid360Pitch, Vec3::UnitY()).toRotationMatrix() *
      Eigen::AngleAxisd(kPi, Vec3::UnitX()).toRotationMatrix();
  const Vec3 t_mid360_in_torso{0.0002835, 3e-5, 0.428434};

  const Mat3 target_in_torso = r_mid360_in_torso * lidar_in_target.rotation.transpose();
  MountedFrameState state;
  state.target_in_pelvis = r_torso_in_pelvis * target_in_torso;
  const Vec3 target_in_torso_position = t_mid360_in_torso - target_in_torso * lidar_in_target.translation;
  state.origin_in_pelvis = p2 + r_torso_in_pelvis * target_in_torso_position;
  state.position = estimate.position + estimate.orientation * state.origin_in_pelvis;
  state.orientation = estimate.orientation * Quat(state.target_in_pelvis);

  const Vec3& r = state.origin_in_pelvis;
  const Vec3 v_waist = waist_dq[0]*a0.cross(r-p0) + waist_dq[1]*a1.cross(r-p1) + waist_dq[2]*a2.cross(r-p2);
  const Vec3 w_waist = waist_dq[0]*a0 + waist_dq[1]*a1 + waist_dq[2]*a2;
  state.linear = state.target_in_pelvis.transpose() *
      (estimate.linear_body + estimate.angular_body.cross(r) + v_waist);
  state.angular = state.target_in_pelvis.transpose() * (estimate.angular_body + w_waist);
  return state;
}

LioImuVelocity compute_lio_imu_velocity(
    const Estimate& estimate, const std::array<double, 3>& waist_q,
    const std::array<double, 3>& waist_dq, const Vec3& lidar_t_wrt_imu) {
  LioImuVelocity out;
  using Cov6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  Eigen::Map<Cov6> cov_out(out.twist_covariance.data());
  cov_out.setZero();
  cov_out.diagonal().setConstant(100.0);
  if (!estimate.attitude_valid || !lidar_t_wrt_imu.allFinite()) return out;

  const auto frame = mounted_frame_state(estimate, waist_q, waist_dq, {Mat3::Identity(), lidar_t_wrt_imu});
  if (!frame.linear.allFinite() || !frame.angular.allFinite()) return out;
  out.linear_imu = frame.linear;
  out.angular_imu = frame.angular;
  const auto& r_imu_in_pelvis = frame.origin_in_pelvis;
  const Mat3 r_pelvis_to_imu = frame.target_in_pelvis.transpose();

  Mat3 skew_r;
  skew_r << 0.0, -r_imu_in_pelvis.z(), r_imu_in_pelvis.y(),
      r_imu_in_pelvis.z(), 0.0, -r_imu_in_pelvis.x(),
      -r_imu_in_pelvis.y(), r_imu_in_pelvis.x(), 0.0;
  Eigen::Matrix<double, 6, 6> jac = Eigen::Matrix<double, 6, 6>::Zero();
  jac.topLeftCorner<3, 3>() = r_pelvis_to_imu;
  jac.topRightCorner<3, 3>() = -r_pelvis_to_imu * skew_r;
  jac.bottomRightCorner<3, 3>() = r_pelvis_to_imu;

  Eigen::Map<const Cov6> cov_pelvis(estimate.twist_covariance.data());
  cov_out.noalias() = jac * cov_pelvis * jac.transpose();

  // Account for unmodeled waist compliance / backlash proportional to waist motion.
  const double dq_sq = waist_dq[0] * waist_dq[0] + waist_dq[1] * waist_dq[1] + waist_dq[2] * waist_dq[2];
  const double q_sq = waist_q[0] * waist_q[0] + waist_q[1] * waist_q[1] + waist_q[2] * waist_q[2];
  const double waist_var = 0.0025 * dq_sq + 0.0004 * q_sq;
  cov_out.diagonal().head<3>().array() += waist_var;

  out.valid = estimate.translation_valid && out.linear_imu.allFinite() &&
              out.angular_imu.allFinite() && cov_out.allFinite();
  if (!out.valid) {
    cov_out.diagonal().head<3>().array() = cov_out.diagonal().head<3>().array().max(10.0);
  }
  return out;
}

ContactFrontend::ContactFrontend(const Config& config) : config_(config) {}

ContactFrame ContactFrontend::evaluate(const Sample& sample, const Mat3& R_oi,
                                       const Vec3& v_oi, const Vec3& b_g,
                                       bool velocity_trusted) const {
  ContactFrame result;
  if (sample.mode_pr != 0 || !finite_legs(sample.q) || !finite_legs(sample.dq) ||
      !sample.accel.allFinite() || !sample.gyro.allFinite() || !R_oi.allFinite() ||
      !b_g.allFinite() || (velocity_trusted && !v_oi.allFinite())) {
    return result;
  }

  const std::array<FootGeometry, 2> feet{{
    compute_foot(sample, 0, result), compute_foot(sample, 1, result)
  }};
  const Vec3 up_i = R_oi.row(2).transpose();
  const Vec3 omega_i = sample.gyro - b_g;
  const double accel_norm = sample.accel.norm();
  // In free fall specific force approaches zero, even with motionless joints.
  const bool motion_valid = accel_norm >= 0.5 * config_.gravity &&
                            accel_norm <= config_.impact_accel &&
                            omega_i.norm() <= config_.impact_gyro;
  const double upright_cos = std::cos(config_.upright_limit_rad);
  const double pelvis_z = up_i.dot(-pelvis_to_imu());
  std::array<double, 2> min_z{{std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::infinity()}};
  std::array<double, 8> height{};
  std::array<Vec3, 8> velocity{};
  for (std::size_t i = 0; i < result.corners.size(); ++i) {
    const auto& corner = result.corners[i];
    height[i] = up_i.dot(corner.r_i);
    const std::size_t foot = i / kCornersPerFoot;
    min_z[foot] = std::min(min_z[foot], height[i]);
    velocity[i] = R_oi * (corner.rdot_i + omega_i.cross(corner.r_i));
    if (!std::isfinite(height[i]) || !velocity[i].allFinite()) return ContactFrame{};
  }
  std::array<bool, 8> geometry{};
  for (std::size_t i = 0; i < geometry.size(); ++i) {
    const std::size_t foot = i / kCornersPerFoot;
    // Exclude sideways/upside-down pelvis poses and feet folded up beside
    // the legs. This geometry test does not observe load-bearing contact.
    geometry[i] = up_i.z() >= upright_cos && feet[foot].up_i.dot(up_i) > 0.0 &&
                  height[i] < pelvis_z && height[i] < up_i.dot(feet[foot].knee_i) &&
                  height[i] - min_z[foot] <= config_.contact_point_height &&
                  min_z[foot] - std::min(min_z[0], min_z[1]) <= config_.contact_foot_height;
    result.support_geometry = result.support_geometry || geometry[i];
  }
  if (!motion_valid || config_.contact_speed <= 0.0) return result;

  for (std::size_t i = 0; i < geometry.size(); ++i) {
    if (!geometry[i]) continue;
    const std::size_t foot = i / kCornersPerFoot;
    double residual = std::numeric_limits<double>::infinity();
    if (velocity_trusted) {
      residual = (v_oi + velocity[i]).norm();
    } else {
      const std::size_t other = (1 - foot) * kCornersPerFoot;
      for (std::size_t j = other; j < other + kCornersPerFoot; ++j) {
        if (geometry[j]) residual = std::min(residual, (velocity[i] - velocity[j]).norm());
      }
    }
    auto& corner = result.corners[i];
    if (residual < config_.contact_speed) {
      corner.candidate = true;
      corner.confidence = 1.0 - residual / config_.contact_speed;
    }
  }
  return result;
}

}  // namespace g1_body_odometry
