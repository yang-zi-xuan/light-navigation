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
