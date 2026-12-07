#include "g1_body_odometry/estimator.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <Eigen/Cholesky>

namespace g1_body_odometry {
namespace {

constexpr int kAttitude = 0;
constexpr int kVelocity = 3;
constexpr int kPosition = 6;
constexpr int kGyroBias = 9;
constexpr int kAccelBias = 12;
constexpr int anchor_offset(int i) {return 15 + 3 * i;}
constexpr double kRadian = 0.017453292519943295;
constexpr double kContactUpdatePeriod = 0.005;  // 200 Hz maximum contact corrections.
constexpr double kStaticExportPeriod = 0.010;
const Vec3 kPelvisToImu = pelvis_to_imu();

Mat3 skew(const Vec3 & v) {
  Mat3 out;
  out << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return out;
}

Quat rotation_increment(const Vec3 & delta) {
  const double angle = delta.norm();
  if (angle < 1e-8) {
    return Quat{1.0, 0.5 * delta.x(), 0.5 * delta.y(), 0.5 * delta.z()}.normalized();
  }
  return Quat{Eigen::AngleAxisd(angle, delta / angle)};
}

bool valid_attitude(const Quat & q) {
  return q.coeffs().allFinite() && q.squaredNorm() > 0.25 && q.squaredNorm() < 4.0;
}

Quat tilt_without_yaw(const Quat & board) {
  const Mat3 rotation = board.normalized().toRotationMatrix();
  // Forward is undefined for a vertical pelvis x axis; use its lateral axis
  // to choose the odom heading in that singular configuration.
  const double heading = rotation.col(0).head<2>().norm() > 1e-6
    ? std::atan2(rotation(1, 0), rotation(0, 0))
    : std::atan2(-rotation(0, 1), rotation(1, 1));
  return Quat(Eigen::AngleAxisd(-heading, Vec3::UnitZ())) * board.normalized();
}

bool finite_leg(const Legs & values) {
  return std::all_of(values.begin(), values.end(), [](double x) {return std::isfinite(x);});
}

double max_scale(double value, double limit) {
  return value > limit ? limit / value : 1.0;
}

}  // namespace

Estimator::Estimator(Config config)
: config_(std::move(config)), contact_(config_) {
  state_.gyro_bias = config_.gyro_bias_prior;
  auto & p = state_.covariance;
  // These are errors in the chosen local gauge, not an external yaw/position fix.
  p.diagonal().segment<3>(kAttitude).setConstant(std::pow(0.5 * kRadian, 2));
  p.diagonal().segment<3>(kVelocity).setConstant(0.25);
  p.diagonal().segment<3>(kPosition).setConstant(0.01);
  p.diagonal().segment<3>(kGyroBias).setConstant(std::pow(config_.gyro_bias_prior_sigma, 2));
  p.diagonal().segment<3>(kAccelBias).setConstant(0.005);
}

void Estimator::propagate_step(
  const Vec3 & gyro, const Vec3 & accel, double dt, bool translate) {
  const Vec3 omega = gyro - state_.gyro_bias;
  const Quat mid = state_.rotation * rotation_increment(0.5 * dt * omega);
  const Mat3 r_mid = mid.toRotationMatrix();
  const Vec3 gravity{0.0, 0.0, -config_.gravity};
  const Vec3 specific = accel - state_.accel_bias;
  const Vec3 acceleration = r_mid * specific + gravity;

  // Right-invariant errors are expressed in odom. The IMU bias errors remain
  // in sensor axes. Apply the sparse transition on both sides of P.
  const Covariance & prior = state_.covariance;
  const Mat3 rotated_dt = dt * r_mid;
  const Mat3 velocity_theta = dt * skew(gravity);
  Cross gyro_map = Cross::Zero();
  gyro_map.block<3, 3>(kAttitude, 0) = -r_mid;
  gyro_map.block<3, 3>(kVelocity, 0) = -skew(state_.velocity) * r_mid;
  gyro_map.block<3, 3>(kPosition, 0) = -skew(state_.position) * r_mid;
  for (int i = 0; i < 8; ++i) {
    if (state_.anchors[i].active) {
      gyro_map.block<3, 3>(anchor_offset(i), 0) = -skew(state_.anchors[i].position) * r_mid;
    }
  }
  const auto transition_left = [&](const Covariance & in) {
    Covariance out = in;
    out.noalias() += dt * gyro_map * in.middleRows<3>(kGyroBias);
    if (translate) {
      out.middleRows<3>(kVelocity).noalias() +=
        velocity_theta * in.middleRows<3>(kAttitude)
        - rotated_dt * in.middleRows<3>(kAccelBias);
      out.middleRows<3>(kPosition).noalias() += dt * in.middleRows<3>(kVelocity);
    }
    return out;
  };
  const Covariance left = transition_left(prior);
  state_.covariance = transition_left(left.transpose()).transpose();
  const Mat3 gyro_noise = config_.gyro_noise_density.array().square().matrix().asDiagonal();
  state_.covariance.noalias() += dt * gyro_map * gyro_noise * gyro_map.transpose();
  if (translate) {
    const Mat3 accel_noise = config_.accel_noise_density.array().square().matrix().asDiagonal();
    state_.covariance.block<3, 3>(kVelocity, kVelocity).noalias() +=
      dt * r_mid * accel_noise * r_mid.transpose();
    state_.position += dt * state_.velocity + (0.5 * dt * dt) * acceleration;
    state_.velocity += dt * acceleration;
  }
  state_.covariance.diagonal().segment<3>(kGyroBias).array() +=
    dt * std::pow(config_.gyro_bias_random_walk, 2);
  for (int i = 0; i < 8; ++i) {
    if (state_.anchors[i].active) {
      state_.covariance.diagonal().segment<3>(anchor_offset(i)).array() += dt * 1e-6;
    }
  }
  state_.rotation = (state_.rotation * rotation_increment(dt * omega)).normalized();
}

bool Estimator::observe(const Cross & cross, const Mat3 & projected, const Vec3 & residual,
  const Mat3 & noise, bool gate, bool update_gyro_bias, double translation_limit) {
  Mat3 innovation = projected + noise;
  Eigen::LLT<Mat3> factor(innovation);
  if (factor.info() != Eigen::Success || !residual.allFinite()) {
    return false;
  }
  const double residual_distance = residual.dot(factor.solve(residual));
  if (!std::isfinite(residual_distance) || (gate && residual_distance > config_.contact_gate)) {
    return false;
  }
  if (gate) {
    // Do not shrink the nominal covariance for small residuals.
    innovation = projected + std::max(1.0, (5.0 + residual_distance) / 8.0) * noise;
    factor.compute(innovation);
    if (factor.info() != Eigen::Success) {
      return false;
    }
  }

  Cross gain = factor.solve(cross.transpose()).transpose();
  if (!update_gyro_bias) {
    gain.middleRows<3>(kGyroBias).setZero();
  }
  gain.middleRows<3>(kAccelBias).setZero();
  Error delta = gain * residual;
  const double correction_scale = std::min({
    max_scale(delta.segment<3>(kAttitude).norm(), 2.0 * kRadian),
    max_scale(delta.segment<3>(kVelocity).norm(), 0.2),
    max_scale(delta.segment<3>(kPosition).norm(), 0.05)});
  gain *= correction_scale;
  delta *= correction_scale;
  for (int axis = 0; axis < 3; ++axis) {
    const double offset = state_.gyro_bias[axis] - config_.gyro_bias_prior[axis];
    const double step = delta[kGyroBias + axis];
    if (step != 0.0) {
      const double bounded = std::clamp(step,
          std::max(-1e-5, -config_.gyro_bias_limit - offset),
          std::min(1e-5, config_.gyro_bias_limit - offset));
      gain.row(kGyroBias + axis) *= bounded / step;
      delta[kGyroBias + axis] = bounded;
    }
  }

  const Quat correction = rotation_increment(delta.segment<3>(kAttitude));
  const Vec3 old_pelvis = state_.position - state_.rotation * kPelvisToImu;
  const Vec3 desired_pelvis = correction * old_pelvis + delta.segment<3>(kPosition);
  const double position_scale = max_scale(
    (desired_pelvis - old_pelvis).norm(), translation_limit);
  const Vec3 limited = old_pelvis + position_scale * (desired_pelvis - old_pelvis);
  if (position_scale < 1.0) {
    // Constrain the physical pelvis correction, including its rotation term.
    gain.middleRows<3>(kPosition) *= position_scale;
    gain.middleRows<3>(kPosition).noalias() += (1.0 - position_scale) *
      skew(old_pelvis) * gain.middleRows<3>(kAttitude);
  }

  // Joseph update expanded with HP already calculated. This remains valid
  // when gain rows are frozen or limited for bias and output protection.
  const Covariance gain_cross = gain * cross.transpose();
  state_.covariance -= gain_cross + gain_cross.transpose();
  state_.covariance.noalias() += gain * innovation * gain.transpose();

  state_.position = limited + (correction * state_.rotation) * kPelvisToImu;
  state_.velocity = correction * state_.velocity + delta.segment<3>(kVelocity);
  state_.rotation = (correction * state_.rotation).normalized();
  state_.gyro_bias += delta.segment<3>(kGyroBias);
  for (int i = 0; i < 8; ++i) {
    if (state_.anchors[i].active) {
      auto & position = state_.anchors[i].position;
      position = correction * position + delta.segment<3>(anchor_offset(i));
    }
  }
  return true;
}

void Estimator::add_anchor(int index, const Vec3 & relative_position) {
  auto & anchor = state_.anchors[index];
  anchor.active = true;
  anchor.rejected = 0;
  anchor.position = state_.position + state_.rotation * relative_position;
  const int offset = anchor_offset(index);
  auto & p = state_.covariance;
  // Under the left-applied invariant error, a new point inherits delta_p,
  // including the cross-covariance with every previous foot contact.
  p.middleRows<3>(offset) = p.middleRows<3>(kPosition);
  p.middleCols<3>(offset) = p.middleCols<3>(kPosition);
  p.diagonal().segment<3>(offset).array() +=
    4.0 * std::pow(config_.contact_position_sigma, 2);
}

void Estimator::remove_anchor(int index) {
  auto & anchor = state_.anchors[index];
  if (anchor.active) {
    const int offset = anchor_offset(index);
    state_.covariance.middleRows<3>(offset).setZero();
    state_.covariance.middleCols<3>(offset).setZero();
    state_.covariance.diagonal().segment<3>(offset).setOnes();
  }
  anchor = Anchor{};
}

void Estimator::clear_contacts() {
  for (int i = 0; i < 8; ++i) {
    remove_anchor(i);
  }
  anchor_tracking_ = false;
  stable_contact_s_ = 0.0;
  contact_update_s_ = 0.0;
}

void Estimator::update_contact(const ContactFrame & frame, const Vec3 & gyro,
  double dt, double translation_limit, bool unique_imu) {
  std::array<bool, 8> create{};
  int existing[2]{};
  int new_count = 0;
  bool gyro_bias_allowed = stable_contact_s_ >= 0.100;
  for (int i = 0; i < 8; ++i) {
    auto & anchor = state_.anchors[i];
    anchor.cooldown_s = std::max(0.0, anchor.cooldown_s - dt);
    if (!frame.corners[i].candidate) {
      if (anchor.active) {
        gyro_bias_allowed = false;
        remove_anchor(i);
      }
      anchor.dwell_s = 0.0;
    } else if (anchor.active) {
      ++existing[i / 4];
      const Vec3 residual = state_.position + state_.rotation * frame.corners[i].r_i -
        anchor.position;
      gyro_bias_allowed &= residual.norm() <= 3.0 * config_.contact_position_sigma;
    } else if (anchor.cooldown_s == 0.0) {
      anchor.dwell_s += dt;
      create[i] = anchor.dwell_s >= config_.contact_dwell_s;
      new_count += create[i];
    }
  }

  if (unique_imu && new_count > 0 && existing[0] + existing[1] == 0) {
    // The contact velocity initializes v at gait re-entry. One aggregate
    // observation avoids treating multiple points on one foot as independent.
    Vec3 relative_velocity = Vec3::Zero();
    const Vec3 omega = gyro - state_.gyro_bias;
    for (int i = 0; i < 8; ++i) {
      if (create[i]) {
        const auto & point = frame.corners[i];
        relative_velocity += omega.cross(point.r_i) + point.rdot_i;
      }
    }
    const Vec3 measured = -(state_.rotation * relative_velocity) / new_count;
    if (measured.norm() <= config_.speed_limit) {
      const Cross cross = state_.covariance.middleCols<3>(kVelocity);
      const Mat3 projected = state_.covariance.block<3, 3>(kVelocity, kVelocity);
      const Mat3 noise = Mat3::Identity() * std::pow(
        config_.contact_velocity_sigma, 2);
      observe(cross, projected, measured - state_.velocity, noise, false, false, 0.0);
    }
  }

  int accepted = 0;
  bool rejected_any = false;
  for (int i = 0; i < 8; ++i) {
    const auto & point = frame.corners[i];
    auto & anchor = state_.anchors[i];
    if (!anchor.active) {
      continue;
    }
    const int offset = anchor_offset(i);
    const auto & p = state_.covariance;
    const Cross cross = p.middleCols<3>(offset) - p.middleCols<3>(kPosition);
    const Mat3 projected = cross.middleRows<3>(offset) - cross.middleRows<3>(kPosition);
    const Vec3 residual = state_.position + state_.rotation * point.r_i - anchor.position;
    // Upper bound the unknown same-foot encoder correlation by inflating the
    // per-corner diagonal block by the number of points used from that foot.
    const Mat3 noise = Mat3::Identity() * existing[i / 4] *
      std::pow(config_.contact_position_sigma, 2);
    ++observation_events_;
    const bool used = observe(cross, projected, residual, noise, true,
      gyro_bias_allowed && !rejected_any, translation_limit / 8.0);
    if (used) {
      ++accepted;
      anchor.rejected = 0;
    } else {
      ++reject_events_;
      ++estimate_.rejected_count;
      rejected_any = true;
      if (++anchor.rejected >= 5) {
        remove_anchor(i);
        anchor.cooldown_s = config_.contact_cooldown_s;
      }
    }
  }

  for (int i = 0; i < 8; ++i) {
    if (create[i]) {
      add_anchor(i, frame.corners[i].r_i);
    }
  }

  anchor_tracking_ = accepted + new_count > 0;
  int first = -1;
  int second = -1;
  bool noncollinear = false;
  for (int i = 0; i < 8 && !noncollinear; ++i) {
    const auto & anchor = state_.anchors[i];
    if (!anchor.active || anchor.rejected > 0) {
      continue;
    }
    if (first < 0) {
      first = i;
    } else {
      const Vec3 offset = anchor.position - state_.anchors[first].position;
      if (second < 0 && offset.norm() > 0.005) {
        second = i;
      } else if (second >= 0) {
        noncollinear = offset.cross(
          state_.anchors[second].position - state_.anchors[first].position).norm() > 1e-4;
      }
    }
  }
  if (!rejected_any && noncollinear) {
    stable_contact_s_ += dt;
  } else {
    stable_contact_s_ = 0.0;
  }
}

void Estimator::update_tilt(const Sample & sample, double dt, double translation_limit) {
  tilt_update_s_ += dt;
  const double deviation = std::abs(sample.accel.norm() - config_.gravity);
  if (tilt_update_s_ < 0.05 || deviation > config_.static_accel_margin) {
    return;
  }
  tilt_update_s_ = 0.0;
  const Vec3 board_up = sample.orientation.normalized().conjugate() * Vec3::UnitZ();
  const Vec3 predicted_up = state_.rotation * board_up;
  Mat3 h = -skew(Vec3::UnitZ());
  const Cross cross = state_.covariance.middleCols<3>(kAttitude) * h.transpose();
  const Mat3 projected = h * cross.middleRows<3>(kAttitude);
  Vec3 residual = Vec3::UnitZ() - predicted_up;
  residual.z() = 0.0;
  // The board also uses the raw IMU, so use its tilt as a weak low-rate
  // correction and deliberately discard its yaw.
  const double sigma = (1.0 + 5.0 * deviation) * 0.5 * kRadian;
  observe(cross, projected, residual, Mat3::Identity() * sigma * sigma, true, false,
    translation_limit);
}

void Estimator::recover_tilt(const Sample & sample, double dt) {
  if (!tilt_recovery_ || std::abs(sample.accel.norm() - config_.gravity) >
      config_.static_accel_margin) {
    return;
  }
  const Vec3 measured_up = sample.orientation.normalized().conjugate() * Vec3::UnitZ();
  const Vec3 predicted_up = state_.rotation * measured_up;
  const Vec3 cross = predicted_up.cross(Vec3::UnitZ());
  const double sine = cross.norm();
  const double angle = std::atan2(sine, predicted_up.z());
  if (angle <= kRadian) {
    tilt_recovery_ = false;
    return;
  }
  // The missing interval can invalidate the old linearization. Reconcile
  // the gravity direction gradually without claiming another IMU observation
  // or selecting a new heading or translation origin.
  const Vec3 pelvis_position = state_.position - state_.rotation * kPelvisToImu;
  const Vec3 axis = sine > 1e-8 ? Vec3(cross / sine) : Vec3::UnitX();
  state_.rotation = (Quat(Eigen::AngleAxisd(
    std::min(angle, dt * 40.0 * kRadian), axis)) *
    state_.rotation).normalized();
  lock_translation(pelvis_position);
}

void Estimator::condition_covariance() {
  auto & p = state_.covariance;
  p = (0.5 * (p + p.transpose())).eval();
  // Congruence preserves positive definiteness when bounding a diagonal;
  // clamping only a diagonal entry could make the matrix indefinite.
  Error scale;
  for (int i = 0; i < kSize; ++i) {
    scale[i] = p(i, i) > 1e4 ? std::sqrt(1e4 / p(i, i)) : 1.0;
    p(i, i) = std::max(p(i, i), 1e-12);
  }
  p = (scale.asDiagonal() * p * scale.asDiagonal()).eval();
}

void Estimator::reset_static_window() {
  static_gyro_sum_.setZero();
  static_accel_sum_.setZero();
  static_time_s_ = 0.0;
  static_measurement_s_ = 0.0;
}

void Estimator::update_static(const Sample & sample, double dt, bool unique_imu) {
  double squared_rate = 0.0;
  for (const double joint_rate : sample.dq) {
    squared_rate += joint_rate * joint_rate;
  }
  const double joint_rms = std::sqrt(squared_rate / sample.dq.size());
  const double rate = (sample.gyro - state_.gyro_bias).norm();
  const double force_error = std::abs(sample.accel.norm() - config_.gravity);
  const bool accel_jump = (sample.accel - last_accel_).norm() > 2.0 * config_.static_accel_margin;
  const bool quiet = rate < config_.static_gyro_sample &&
    force_error < config_.static_accel_margin && joint_rms < config_.static_dq_rms;
  const bool moving = rate > 2.0 * config_.static_gyro_sample ||
    force_error > 2.0 * config_.static_accel_margin || joint_rms > 2.0 * config_.static_dq_rms;

  static_exit_s_ = moving ? static_exit_s_ + dt : 0.0;
  if (accel_jump || static_exit_s_ >= 0.020) {
    static_lock_ = false;
    reset_static_window();
    return;
  }
  if (!quiet) {
    reset_static_window();
    return;
  }
  if (unique_imu) {
    static_gyro_sum_ += dt * sample.gyro;
    static_accel_sum_ += dt * sample.accel;
    static_measurement_s_ += dt;
  }
  static_time_s_ += dt;
}

void Estimator::lock_static(const ContactFrame & frame) {
  if (static_time_s_ < config_.static_window_s) {
    return;
  }
  const Vec3 mean_gyro = static_measurement_s_ > 0.0 ?
    Vec3(static_gyro_sum_ / static_measurement_s_) : last_gyro_;
  const Vec3 innovation = mean_gyro - state_.gyro_bias;
  if (innovation.norm() < config_.static_gyro_mean) {
    if (!static_lock_) {
      clear_contacts();
      static_lock_ = true;
    }
    // A constant payload establishes elapsed quiet time but does not count as
    // another independent IMU observation for covariance or bias correction.
    if (static_measurement_s_ == 0.0) {
      reset_static_window();
      return;
    }
    // Update only bias rows so calibration cannot change the held pose.
    auto & p = state_.covariance;
    const Mat3 noise = (config_.gyro_noise_density.array().square() /
      static_measurement_s_).matrix().asDiagonal();
    const Mat3 projected = p.block<3, 3>(kGyroBias, kGyroBias);
    const Cross cross = p.middleCols<3>(kGyroBias);
    const Mat3 total = projected + noise;
    Mat3 gain = total.llt().solve(projected.transpose()).transpose();
    Vec3 correction = gain * innovation;
    for (int axis = 0; axis < 3; ++axis) {
      const double offset = state_.gyro_bias[axis] - config_.gyro_bias_prior[axis];
      const double original = correction[axis];
      correction[axis] = std::clamp(original, -config_.gyro_bias_limit - offset,
          config_.gyro_bias_limit - offset);
      if (original != 0.0) {
        gain.row(axis) *= correction[axis] / original;
      }
    }
    Cross bias_gain = Cross::Zero();
    bias_gain.middleRows<3>(kGyroBias) = gain;
    const Covariance gain_cross = bias_gain * cross.transpose();
    p -= gain_cross + gain_cross.transpose();
    p.noalias() += bias_gain * total * bias_gain.transpose();
    state_.gyro_bias += correction;

    bool foot_candidate[2]{};
    bool confirmed_foot[2]{};
    for (int i = 0; i < 8; ++i) {
      foot_candidate[i / 4] |= frame.corners[i].candidate;
      confirmed_foot[i / 4] |= frame.corners[i].candidate && state_.anchors[i].active;
    }
    if (frame.support_geometry && foot_candidate[0] && foot_candidate[1] && !impact_latched_) {
      if (confirmed_foot[0] && confirmed_foot[1] &&
          static_measurement_s_ >= config_.contact_dwell_s) {
        // The stationary constraint replaces velocity with an independent zero
        // measurement. Replace its covariance and cross terms consistently;
        // repeated overlapping support evidence must not drive variance to zero.
        p.middleRows<3>(kVelocity).setZero();
        p.middleCols<3>(kVelocity).setZero();
        p.diagonal().segment<3>(kVelocity).setConstant(
          config_.contact_velocity_sigma * config_.contact_velocity_sigma);
      }
      const Vec3 expected = state_.rotation.conjugate() * (config_.gravity * Vec3::UnitZ());
      const Vec3 accel_observation = static_accel_sum_ / static_measurement_s_ - expected;
      state_.accel_bias = (0.8 * state_.accel_bias + 0.2 * accel_observation)
        .cwiseMax(Vec3::Constant(-config_.accel_bias_limit))
        .cwiseMin(Vec3::Constant(config_.accel_bias_limit));
    }
  }
  reset_static_window();
}

void Estimator::maintain_static_contacts(const ContactFrame & frame, double dt) {
  anchor_tracking_ = false;
  for (int i = 0; i < 8; ++i) {
    auto & anchor = state_.anchors[i];
    if (!frame.corners[i].candidate) {
      remove_anchor(i);
      continue;
    }
    if (!anchor.active) {
      anchor.dwell_s += dt;
      if (anchor.dwell_s >= config_.contact_dwell_s) {
        add_anchor(i, frame.corners[i].r_i);
      }
    }
    anchor_tracking_ |= anchor.active;
  }
}

void Estimator::lock_translation(const Vec3 & pelvis_position) {
  state_.position = pelvis_position + state_.rotation * kPelvisToImu;
  state_.velocity.setZero();
}

void Estimator::enter_mode(Mode mode, const char * reason) {
  estimate_.mode = mode;
  estimate_.reason = reason;
}

void Estimator::lose_translation(double elapsed_s) {
  estimate_.degraded_time_s += elapsed_s;
  auto diag = state_.covariance.diagonal().array();
  // Unobserved displacement can grow by speed_limit * elapsed.
  for (int axis = 0; axis < 3; ++axis) {
    const int i = kPosition + axis;
    const double radius = std::sqrt(std::max(0.0, diag[i])) +
      config_.speed_limit * elapsed_s;
    diag[i] = std::max(diag[i], std::min(1e4, radius * radius));
  }
  diag.segment<3>(kVelocity) += elapsed_s * config_.speed_limit * config_.speed_limit;
}

void Estimator::input_lost(double elapsed_s) {
  if (!std::isfinite(elapsed_s) || elapsed_s < config_.stale_timeout_s) {
    return;
  }
  if (!input_fault_) {
    clear_contacts();
    reset_static_window();
    static_lock_ = false;
    state_.velocity.setZero();
    bridge_time_s_ = config_.bridge_limit_s;
  }
  if (!initialized_) {
    enter_mode(Mode::FAULT, "no_input");
    return;
  }
  input_fault_ = true;
  lose_translation(std::max(0.0, elapsed_s - timeout_applied_s_));
  timeout_applied_s_ = std::max(timeout_applied_s_, elapsed_s);
  condition_covariance();
  enter_mode(elapsed_s >= config_.fault_timeout_s ? Mode::FAULT : Mode::DEGRADED,
    "input_timeout");
  estimate_.attitude_valid = false;
  estimate_.translation_valid = false;
  export_state(last_gyro_, last_stamp_ns_);
}

void Estimator::export_state(const Vec3 & gyro, std::int64_t stamp_ns) {
  estimate_.stamp_ns = stamp_ns;
  estimate_.orientation = state_.rotation;
  estimate_.position = state_.position - state_.rotation * kPelvisToImu;
  const bool locked = estimate_.mode == Mode::STATIC_LOCK;
  estimate_.angular_body = locked || !estimate_.attitude_valid
    ? Vec3::Zero() : Vec3(gyro - state_.gyro_bias);
  estimate_.linear_body = locked || !estimate_.translation_valid
    ? Vec3::Zero() : Vec3(state_.rotation.conjugate() * state_.velocity -
        estimate_.angular_body.cross(kPelvisToImu));
  estimate_.gyro_bias = state_.gyro_bias;
  estimate_.accel_bias = state_.accel_bias;

  using OutputCovariance = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  using Projection = Eigen::Matrix<double, 6, 15>;
  Projection pose = Projection::Zero();
  pose.block<3, 3>(0, kAttitude) = -skew(estimate_.position);
  pose.block<3, 3>(0, kPosition).setIdentity();
  pose.block<3, 3>(3, kAttitude).setIdentity();
  const auto base_cov = state_.covariance.topLeftCorner<15, 15>();
  Eigen::Map<OutputCovariance> pose_out(estimate_.pose_covariance.data());
  pose_out.noalias() = pose * base_cov * pose.transpose();

  Projection twist = Projection::Zero();
  twist.block<3, 3>(0, kVelocity) = state_.rotation.conjugate().toRotationMatrix();
  twist.block<3, 3>(0, kGyroBias) = -skew(kPelvisToImu);
  twist.block<3, 3>(3, kGyroBias) = -Mat3::Identity();
  Eigen::Map<OutputCovariance> twist_out(estimate_.twist_covariance.data());
  twist_out.noalias() = twist * base_cov * twist.transpose();
  Eigen::Matrix<double, 6, 3> gyro_map;
  gyro_map.topRows<3>() = skew(kPelvisToImu);
  gyro_map.bottomRows<3>().setIdentity();
  twist_out.noalias() += gyro_map *
    (config_.gyro_noise_density.array().square() / sample_period_s_).matrix().asDiagonal() *
    gyro_map.transpose();

  estimate_.anchor_mask = 0;
  for (int i = 0; i < 8; ++i) {
    if (state_.anchors[i].active) {
      estimate_.anchor_mask |= static_cast<std::uint8_t>(1u << i);
    }
  }
  if (estimate_.mode == Mode::FAULT || !estimate_.attitude_valid) {
    pose_out.diagonal().tail<3>().array() += 1.0;
    twist_out.diagonal().tail<3>().array() += 1.0;
  }
  if (!estimate_.translation_valid) {
    pose_out.diagonal().head<3>().array() += 1.0;
    twist_out.diagonal().head<3>().array() += config_.speed_limit * config_.speed_limit;
  }
  estimate_.reject_fraction = observation_events_ > 1e-9 ?
    reject_events_ / observation_events_ : 0.0;
}

bool Estimator::update(const Sample & sample) {
  if (sample.stamp_ns <= 0) {
    ++estimate_.disorder_count;
    return false;
  }
  const bool tick_wrap = last_tick_ > 0xffff0000u && sample.tick < 0x0000ffffu;
  const bool tick_restarted = initialized_ && sample.tick < last_tick_ && !tick_wrap;
  const bool source_backwards = initialized_ && sample.stamp_ns <= last_stamp_ns_;
  // An old packet cannot rebase time during healthy reception. After a
  // watchdog timeout, a rebooted tick permits the source clock to restart.
  const bool source_restarted = source_backwards && tick_restarted &&
    last_tick_ - sample.tick > config_.reject_gap_s * 1000.0 &&
    timeout_applied_s_ >= config_.stale_timeout_s;
  if (source_backwards && !source_restarted) {
    ++estimate_.disorder_count;
    return false;
  }
  const double dt = initialized_ && !source_restarted ?
    (sample.stamp_ns - last_stamp_ns_) * 1e-9 : 0.0;
  if (initialized_ && !source_restarted && dt < config_.min_dt_s) {
    ++estimate_.disorder_count;
    return false;
  }
  const bool sensor_valid = sample.gyro.allFinite() && sample.accel.allFinite() &&
    valid_attitude(sample.orientation) && finite_leg(sample.q) && finite_leg(sample.dq) &&
    finite_leg(sample.tau);
  if (!sensor_valid || sample.mode_pr != 0) {
    clear_contacts();
    reset_static_window();
    static_lock_ = false;
    state_.velocity.setZero();
    bridge_time_s_ = config_.bridge_limit_s;
    input_fault_ = true;
    enter_mode(Mode::FAULT, sensor_valid ? "unsupported_joint_mode" : "invalid_sample");
    estimate_.attitude_valid = false;
    estimate_.translation_valid = false;
    export_state(last_gyro_, last_stamp_ns_);
    return false;
  }

  if (!initialized_) {
    state_.rotation = tilt_without_yaw(sample.orientation);
    state_.position = state_.rotation * kPelvisToImu;
    last_gyro_ = sample.gyro;
    last_accel_ = sample.accel;
    initialized_ = true;
  }
  const bool recovered_input = input_fault_;
  const bool long_gap = dt > config_.reject_gap_s;
  const bool interrupted = long_gap || tick_restarted || recovered_input;
  const bool duplicate = dt > 0.0 && !interrupted &&
    sample.gyro == last_gyro_ && sample.accel == last_accel_;
  const bool gyro_impact = sample.gyro.squaredNorm() > config_.impact_gyro * config_.impact_gyro;
  const bool impact = gyro_impact || sample.accel.squaredNorm() >
    config_.impact_accel * config_.impact_accel;
  const bool torso_bad = std::isfinite(sample.torso_tilt_error_rad) &&
    sample.torso_tilt_error_rad > config_.torso_tilt_limit_rad;
  const bool upright = (sample.orientation.normalized() * Vec3::UnitZ()).z() >=
    std::cos(config_.upright_limit_rad);
  const double observation_dt = interrupted || dt >= config_.bridge_gap_s ? 0.0 : dt;
  bool static_checked = false;
  double static_contact_dt = observation_dt;
  if (static_lock_ && !interrupted && !impact && !torso_bad &&
      dt <= config_.short_gap_s) {
    update_static(sample, observation_dt, !duplicate);
    static_checked = true;
    if (static_lock_) {
      static_export_s_ += dt;
      if (static_export_s_ < kStaticExportPeriod &&
          upright == !impact_latched_) {
        // Pose and covariance are held. Check motion and timestamps on every
        // packet while leaving stationary FK and covariance export to 100 Hz.
        last_stamp_ns_ = sample.stamp_ns;
        last_tick_ = sample.tick;
        last_q_ = sample.q;
        if (duplicate) {
          ++estimate_.duplicate_imu_count;
        } else {
          last_gyro_ = sample.gyro;
          last_accel_ = sample.accel;
        }
        estimate_.stamp_ns = sample.stamp_ns;
        return true;
      }
      static_contact_dt = static_export_s_;
      static_export_s_ = 0.0;
    }
  }
  const State previous = state_;
  const Vec3 old_pelvis = state_.position - state_.rotation * kPelvisToImu;
  if (dt > config_.short_gap_s || tick_restarted) {
    ++estimate_.gap_count;
  }
  if (long_gap || tick_restarted || recovered_input) {
    clear_contacts();
    reset_static_window();
    static_lock_ = false;
    lock_translation(old_pelvis);
    bridge_time_s_ = config_.bridge_limit_s;
    tilt_recovery_ = true;
    if (tick_restarted) {
      state_.covariance.diagonal().segment<3>(kGyroBias).array() +=
        std::pow(config_.gyro_bias_prior_sigma, 2);
    }
  }
  last_stamp_ns_ = sample.stamp_ns;
  last_tick_ = sample.tick;
  const double withheld_dt = std::max(0.0, dt - timeout_applied_s_);
  timeout_applied_s_ = 0.0;
  input_fault_ = false;
  if (duplicate) {
    ++estimate_.duplicate_imu_count;
  } else if (dt >= config_.min_dt_s && dt <= config_.short_gap_s) {
    sample_period_s_ += 0.02 * (dt - sample_period_s_);
  }
  const double event_decay = std::exp(-dt);
  reject_events_ *= event_decay;
  observation_events_ *= event_decay;
  if (impact || !upright || torso_bad) {
    clear_contacts();
    if (impact || !upright) {
      impact_latched_ = true;
    }
    if (impact || torso_bad) {
      reset_static_window();
      static_lock_ = false;
      tilt_recovery_ = true;
    }
    bridge_time_s_ = config_.bridge_limit_s;
  }
  if (!static_checked && !impact && !torso_bad && !interrupted) {
    update_static(sample, observation_dt, !duplicate);
  }

  const bool contact_allowed = upright && !impact && !torso_bad && !interrupted &&
    !tilt_recovery_;
  const bool during_gap = dt >= config_.bridge_gap_s;
  if (during_gap) {
    clear_contacts();
  }
  const bool can_bridge = reached_tracking_ && bridge_time_s_ < config_.bridge_limit_s;
  const bool allow_position = contact_allowed && !impact_latched_ && !static_lock_ &&
    (anchor_tracking_ || can_bridge);
  double remaining_dt = interrupted ? 0.0 : dt;
  const double usable_dt = anchor_tracking_ ? remaining_dt :
    std::min(remaining_dt, std::max(0.0, config_.bridge_limit_s - bridge_time_s_));
  const Vec3 gyro_mid = duplicate ? last_gyro_ : Vec3(0.5 * (last_gyro_ + sample.gyro));
  const Vec3 accel_mid = duplicate ? last_accel_ : Vec3(0.5 * (last_accel_ + sample.accel));
  if (!static_lock_ && !gyro_impact) {
    double remaining_translation = allow_position ? usable_dt : 0.0;
    Vec3 bridge_endpoint = old_pelvis;
    while (remaining_dt > 1e-12) {
      const bool translate = remaining_translation > 1e-12;
      double step = dt > config_.short_gap_s ? std::min(remaining_dt, 0.005) : remaining_dt;
      if (translate) {
        step = std::min(step, remaining_translation);
        remaining_translation -= step;
      }
      propagate_step(gyro_mid, accel_mid, step, translate);
      if (translate) {
        bridge_endpoint = state_.position - state_.rotation * kPelvisToImu;
      }
      remaining_dt -= step;
    }
    if (allow_position && usable_dt < dt) {
      // Preserve the endpoint of the last translated pelvis state when only
      // the IMU attitude is propagated over the remainder.
      lock_translation(bridge_endpoint);
    }
    if (!allow_position) {
      lock_translation(old_pelvis);
    }
  }
  if (static_lock_) {
    lock_translation(old_pelvis);
  }
  if (!impact && !torso_bad && !interrupted) {
    recover_tilt(sample, observation_dt);
  }

  double position_budget = (allow_position ? usable_dt : 0.0) * config_.speed_limit;
  position_budget = std::max(0.0, position_budget -
    (state_.position - state_.rotation * kPelvisToImu - old_pelvis).norm());
  ContactFrame frame;
  contact_update_s_ += observation_dt;
  if (!contact_allowed || during_gap) {
    estimate_.contact_confidence.fill(0.0);
  }
  if (!during_gap && !interrupted &&
      (static_lock_ || static_time_s_ >= config_.static_window_s ||
       contact_update_s_ >= kContactUpdatePeriod)) {
    const double contact_dt = static_lock_ ?
      static_contact_dt : contact_update_s_;
    contact_update_s_ = 0.0;
    frame = contact_.evaluate(sample, state_.rotation.toRotationMatrix(), state_.velocity,
      state_.gyro_bias, anchor_tracking_ || (static_lock_ && estimate_.translation_valid));
    if (contact_allowed) {
      for (int i = 0; i < 8; ++i) {
        estimate_.contact_confidence[i] = frame.corners[i].confidence;
      }
    }
    if (!torso_bad && !impact && !tilt_recovery_) {
      lock_static(frame);
    }
    // Recovery after impact requires quiet time plus an upright support shape.
    if (contact_allowed && frame.support_geometry && static_lock_) {
      impact_latched_ = false;
    }

    if (contact_allowed && !impact_latched_ && static_lock_) {
      maintain_static_contacts(frame, contact_dt);
    } else if (contact_allowed && !impact_latched_) {
      if (!duplicate) {
        update_tilt(sample, contact_dt, 0.0);
      }
      if (!duplicate || sample.q != last_q_) {
        update_contact(frame, sample.gyro, contact_dt, position_budget, !duplicate);
      }
    } else {
      if (static_lock_ || !contact_allowed || impact_latched_) {
        clear_contacts();
      }
      if (!duplicate && !static_lock_ && !impact && !torso_bad && !tilt_recovery_) {
        update_tilt(sample, contact_dt, 0.0);
      }
    }
  }

  if (anchor_tracking_) {
    bridge_time_s_ = 0.0;
    reached_tracking_ = true;
  } else if (reached_tracking_) {
    bridge_time_s_ = std::min(config_.bridge_limit_s, bridge_time_s_ + dt);
  }

  const double displacement = (state_.position - state_.rotation * kPelvisToImu -
    old_pelvis).norm();
  const Vec3 body_velocity = state_.rotation.conjugate() * state_.velocity -
    (sample.gyro - state_.gyro_bias).cross(kPelvisToImu);
  const bool finite = state_.rotation.coeffs().allFinite() &&
    state_.position.allFinite() && state_.velocity.allFinite() &&
    state_.covariance.allFinite() && state_.gyro_bias.allFinite() && state_.accel_bias.allFinite();
  const bool envelope = body_velocity.norm() <= config_.speed_limit &&
    displacement <= config_.speed_limit * (allow_position ? usable_dt : 0.0) + 1e-9;
  if (!finite || !envelope) {
    state_ = previous;
    lock_translation(old_pelvis);
    clear_contacts();
    reset_static_window();
    static_lock_ = false;
    bridge_time_s_ = config_.bridge_limit_s;
    lose_translation(withheld_dt);
    ++estimate_.rejected_count;
    enter_mode(finite ? Mode::DEGRADED : Mode::FAULT,
      finite ? "output_envelope" : "numerical_fault");
    estimate_.attitude_valid = finite;
    estimate_.translation_valid = false;
  } else if (static_lock_) {
    lock_translation(old_pelvis);
    enter_mode(Mode::STATIC_LOCK, contact_allowed && anchor_tracking_ && !impact_latched_
      ? "stationary" : "stationary_without_support");
    estimate_.attitude_valid = true;
    estimate_.translation_valid = contact_allowed && anchor_tracking_ && !impact_latched_;
  } else if (interrupted || torso_bad || impact || impact_latched_ || !upright || tilt_recovery_) {
    lose_translation(withheld_dt);
    enter_mode(Mode::DEGRADED, tick_restarted ? "tick_restart" :
      long_gap ? "source_gap" : recovered_input ? "recovering_input" :
      torso_bad ? "torso_tilt_inconsistent" : impact ? "impact" :
      tilt_recovery_ ? "reconciling_tilt" : "support_unavailable");
    estimate_.attitude_valid = !tilt_recovery_ && !gyro_impact;
    estimate_.translation_valid = false;
  } else if (anchor_tracking_) {
    enter_mode(Mode::STANCE_TRACKING, "contact_tracking");
    estimate_.attitude_valid = true;
    estimate_.translation_valid = true;
  } else if (reached_tracking_ && bridge_time_s_ < config_.bridge_limit_s) {
    enter_mode(Mode::INERTIAL_BRIDGE, "contact_lost");
    estimate_.attitude_valid = true;
    estimate_.translation_valid = true;
  } else {
    if (reached_tracking_) {
      lose_translation(withheld_dt);
    }
    enter_mode(reached_tracking_ ? Mode::DEGRADED : Mode::ATTITUDE_ONLY,
      reached_tracking_ ? "bridge_expired" : "awaiting_contact");
    estimate_.attitude_valid = true;
    estimate_.translation_valid = false;
  }

  last_q_ = sample.q;
  if (!duplicate) {
    last_gyro_ = sample.gyro;
    last_accel_ = sample.accel;
  }
  condition_covariance();
  export_state(sample.gyro, sample.stamp_ns);
  return true;
}

}  // namespace g1_body_odometry
