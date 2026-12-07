#include "g1_body_odometry/contact.hpp"
#include "g1_body_odometry/estimator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <vector>

#include <Eigen/Cholesky>

namespace {
using namespace g1_body_odometry;

constexpr double kPi = 3.14159265358979323846;
constexpr double kStep = 0.002;
constexpr std::int64_t kStepNs = 2'000'000;
const Config kConfig;

void check(bool condition, std::string_view message) {
  if (!condition) {
    throw std::runtime_error(std::string(message));
  }
}

void check_covariance(const std::array<double, 36>& values) {
  using Covariance6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  const Eigen::Map<const Covariance6> covariance(values.data());
  check(covariance.allFinite(), "Covariance is not finite");
  check(covariance.isApprox(covariance.transpose(), 1e-8), "Covariance is asymmetric");
  check(covariance.llt().info() == Eigen::Success, "Covariance is not positive definite");
}

void check_estimate(const Estimate& result) {
  check(result.position.allFinite(), "Position is not finite");
  check(result.linear_body.allFinite(), "Velocity is not finite");
  check(result.angular_body.allFinite(), "Angular velocity is not finite");
  check(result.gyro_bias.allFinite() && result.accel_bias.allFinite(), "Bias is not finite");
  check((result.gyro_bias - kConfig.gyro_bias_prior).cwiseAbs().maxCoeff() <=
    kConfig.gyro_bias_limit + 1e-12, "Gyro bias escaped the prior bounds");
  check(result.orientation.coeffs().allFinite(), "Orientation is not finite");
  check(std::abs(result.orientation.norm() - 1.0) < 1e-8, "Orientation is not normalized");
  if (result.attitude_valid) {
    check_covariance(result.pose_covariance);
    check_covariance(result.twist_covariance);
  }
}

struct Feed {
  Estimator estimator;
  std::int64_t time_ns = 1'000'000'000;
  std::uint32_t tick = 1000;
  Sample last_sent;

  const Estimate& send(Sample sample, std::int64_t interval_ns = kStepNs) {
    time_ns += interval_ns;
    tick += static_cast<std::uint32_t>(interval_ns / 1'000'000);
    sample.stamp_ns = time_ns;
    sample.tick = tick;
    // Add a small deterministic sensor perturbation. Identical payloads are
    // generated explicitly in input_faults to test their own processing path.
    sample.accel.x() += 0.002 * std::sin(static_cast<double>(time_ns) * 1e-6);
    last_sent = sample;
    estimator.update(sample);
    const auto& result = estimator.estimate();
    check_estimate(result);
    return result;
  }

  void hold(const Sample& sample, double seconds) {
    const auto steps = static_cast<int>(std::ceil(seconds / kStep));
    for (int i = 0; i < steps; ++i) {
      send(sample);
    }
  }
};

Sample stationary(double roll_rad = 0.0) {
  Sample sample;
  sample.orientation = Quat(Eigen::AngleAxisd(roll_rad, Vec3::UnitX()));
  sample.gyro = kConfig.gyro_bias_prior;
  sample.accel = sample.orientation.conjugate() * (kConfig.gravity * Vec3::UnitZ());
  return sample;
}

struct Motion {
  double q;
  double dq;
  double ddq;
};

// A segment with bounded acceleration and zero velocity at both endpoints.
Motion cycloid(double time, double duration, double displacement) {
  const double fraction = std::clamp(time / duration, 0.0, 1.0);
  const double angle = 2.0 * kPi * fraction;
  return {displacement * (fraction - std::sin(angle) / (2.0 * kPi)),
    displacement / duration * (1.0 - std::cos(angle)),
    displacement / (duration * duration) * 2.0 * kPi * std::sin(angle)};
}

// Closed-form planar subchain from the pinned URDF. At q[4] = -q[0],
// everything below the left ankle pitch origin has zero net pitch.
// The positive hip rotation sweeps the foot backward, so a fixed foot
// requires positive pelvis x motion. This oracle does not call production FK.
const Vec3& hip_to_ankle() {
  static const Vec3 offset =
    Vec3(0.0, 0.052, -0.030465) +
    Eigen::AngleAxisd(-0.1749, Vec3::UnitY()) *
    Vec3(0.025001 - 0.078273, 0.0021489, -0.12412 - 0.17734) +
    Vec3(0.0, -0.000094445, -0.30001);
  return offset;
}

Vec3 ankle_sweep(double q) {
  return Eigen::AngleAxisd(q, Vec3::UnitY()) * hip_to_ankle();
}

Sample stance_motion(double time, double duration, double pitch, double right_lift) {
  auto sample = stationary();
  const auto hip = cycloid(time, duration, pitch);
  const auto knee = cycloid(time, duration, right_lift);
  sample.q[0] = sample.q[6] = hip.q;
  sample.q[4] = -hip.q;
  sample.q[9] = knee.q;
  sample.q[10] = -hip.q - 0.55 * knee.q;
  sample.dq[0] = sample.dq[6] = hip.dq;
  sample.dq[4] = -hip.dq;
  sample.dq[9] = knee.dq;
  sample.dq[10] = -hip.dq - 0.55 * knee.dq;

  const Vec3 r = ankle_sweep(hip.q);
  const Vec3 yr = Vec3::UnitY().cross(r);
  sample.accel -= hip.ddq * yr + hip.dq * hip.dq * Vec3::UnitY().cross(yr);
  return sample;
}

void kinematics() {
  ContactFrontend frontend(kConfig);
  const Vec3 imu_offset(0.04525, 0.0, -0.08339);
  const Vec3 left_hip(0.0, 0.064452, -0.1027);
  const Vec3 ankle_to_left_heel(-0.05, 0.025, -0.03 - 0.017558);
  const auto sample = stance_motion(0.75, 2.0, 0.30, 0.6);
  const auto hip = cycloid(0.75, 2.0, 0.30);
  const auto frame = frontend.evaluate(sample, Mat3::Identity(), Vec3::Zero(),
      kConfig.gyro_bias_prior, false);
  const Vec3 expected_heel = left_hip + ankle_sweep(hip.q) + ankle_to_left_heel - imu_offset;
  check((frame.corners[0].r_i - expected_heel).norm() < 1e-8,
    "Left heel offset disagrees with planar URDF solution");
  check((frame.corners[0].rdot_i -
    hip.dq * Vec3::UnitY().cross(ankle_sweep(hip.q))).norm() < 1e-8,
    "Left heel velocity disagrees with planar URDF solution");

  // Vary every joint together. A central difference independently checks that
  // the reported instantaneous velocity is the derivative of each corner.
  Sample middle = stationary();
  for (std::size_t i = 0; i < middle.q.size(); ++i) {
    middle.q[i] = 0.15 * std::sin(static_cast<double>(i));
    middle.dq[i] = 0.35 * std::cos(static_cast<double>(i));
  }
  Sample left = middle;
  Sample right = middle;
  constexpr double eps = 1e-6;
  for (std::size_t i = 0; i < middle.q.size(); ++i) {
    left.q[i] -= eps * middle.dq[i];
    right.q[i] += eps * middle.dq[i];
  }
  const auto evaluate = [&frontend](const Sample& input) {
    return frontend.evaluate(input, Mat3::Identity(), Vec3::Zero(),
      kConfig.gyro_bias_prior, false);
  };
  const auto before = evaluate(left);
  const auto after = evaluate(right);
  const auto value = evaluate(middle);
  for (std::size_t i = 0; i < value.corners.size(); ++i) {
    const Vec3 reference = (after.corners[i].r_i - before.corners[i].r_i) / (2.0 * eps);
    check((reference - value.corners[i].rdot_i).norm() < 1e-7, "Corner Jacobian finite difference failed");
  }

  // Positive foot pitch brings the toe lower than the heel. Equal foot
  // posture makes both edges eligible without assuming either foot is planted.
  Sample toe = stationary();
  toe.q[4] = toe.q[10] = 0.3;
  const auto toe_frame = evaluate(toe);
  check(toe_frame.corners[2].candidate && toe_frame.corners[3].candidate,
    "Toe edge was discarded at positive foot pitch");
  check(!toe_frame.corners[0].candidate && !toe_frame.corners[1].candidate,
    "Heel edge acquired despite its height above toe support");
}

void lying_then_standing() {
  Feed feed;
  const auto lying = stationary(kPi / 2.0);
  feed.hold(lying, 0.8);
  const auto rested = feed.estimator.estimate();
  check(rested.attitude_valid, "Lying start did not initialize attitude");
  check(!rested.translation_valid && rested.anchor_mask == 0,
    "Lying start reported the feet as supporting the body");
  check(rested.orientation.angularDistance(lying.orientation) < 0.02,
    "Roll on a lying start was not preserved");

  constexpr double rise_duration = 1.0;
  for (double t = kStep; t < rise_duration; t += kStep) {
    const auto rise = cycloid(t, rise_duration, -kPi / 2.0);
    auto sample = stationary(kPi / 2.0 + rise.q);
    sample.gyro.x() += rise.dq;
    sample.q[3] = sample.q[9] = 0.35 * std::sin(kPi * t / rise_duration);
    sample.dq[3] = sample.dq[9] = 0.35 * kPi * std::cos(kPi * t / rise_duration);
    const auto previous = feed.estimator.estimate().position;
    const auto& current = feed.send(sample);
    check(current.mode != Mode::FAULT, "Rise triggered an unrecoverable fault");
    check((current.position - previous).norm() <= kConfig.speed_limit * kStep + 1e-6,
      "Position jumped while rising");
  }
  feed.hold(stationary(), 1.1);
  const auto recovered = feed.estimator.estimate();
  check(recovered.translation_valid && recovered.anchor_mask != 0,
    "Standing after lying did not acquire a trusted support");
  check(recovered.orientation.angularDistance(Quat::Identity()) < 0.08,
    "Upright attitude was not recovered after rising");
}

void unusual_initial_attitude() {
  const Quat attitudes[] = {
    Quat(Eigen::AngleAxisd(1.1, Vec3::UnitZ()) *
      Eigen::AngleAxisd(kPi / 2.0, Vec3::UnitY())),
    Quat(Eigen::AngleAxisd(-1.4, Vec3::UnitZ()) *
      Eigen::AngleAxisd(kPi, Vec3::UnitX())),
  };
  for (const auto& attitude : attitudes) {
    Feed feed;
    auto sample = stationary();
    sample.orientation = attitude;
    const Vec3 body_up = attitude.conjugate() * Vec3::UnitZ();
    sample.accel = kConfig.gravity * body_up;
    feed.hold(sample, 0.8);
    const auto& estimate = feed.estimator.estimate();
    check(estimate.attitude_valid && !estimate.translation_valid && estimate.anchor_mask == 0,
      "Vertical or inverted start failed to separate attitude and foot support");
    check((estimate.orientation.conjugate() * Vec3::UnitZ() - body_up).norm() < 0.02,
      "Vertical or inverted start recovered the wrong gravity direction");
  }
}

void forward_support_and_fall() {
  Feed feed;
  feed.hold(stationary(), 0.9);
  check(feed.estimator.estimate().translation_valid, "Known level stance did not become valid");
  const Vec3 initial = feed.estimator.estimate().position;
  constexpr double duration = 2.0;
  constexpr double pitch = 0.30;
  double maximum_vx = 0.0;
  bool single_support_seen = false;
  for (double t = kStep; t < duration; t += kStep) {
    const auto& result = feed.send(stance_motion(t, duration, pitch, 0.65));
    maximum_vx = std::max(maximum_vx, result.linear_body.x());
    single_support_seen |= (result.anchor_mask & 0x0f) != 0 && (result.anchor_mask & 0xf0) == 0;
  }
  const Vec3 displacement = feed.estimator.estimate().position - initial;
  const Vec3 expected = ankle_sweep(0.0) - ankle_sweep(pitch);
  check(maximum_vx > 0.08, "Velocity in the forward stance sequence has the wrong sign or scale");
  check((displacement - expected).norm() < 0.045, "Fixed-foot forward displacement drifted");
  check(single_support_seen, "Lifting right foot did not release the right support anchors");

  // An abrupt acceleration is followed by a 90-degree roll and several small
  // movements on the ground. Check containment and recovery, not path accuracy
  // during the unobservable interval.
  const auto prior_impact = feed.estimator.estimate();
  auto impact = stationary();
  impact.gyro.x() += 3.0;
  impact.accel.z() += 32.0;
  const auto hit = feed.send(impact);
  check(!hit.translation_valid && hit.anchor_mask == 0, "Impact retained trusted support");
  check((hit.position - prior_impact.position).norm() < 0.006, "Impact produced a position jump");
  check((hit.gyro_bias - prior_impact.gyro_bias).norm() < 1e-9, "Impact changed the gyro bias");
  constexpr double roll_duration = 0.8;
  bool degraded_seen = false;
  for (double t = kStep; t < roll_duration; t += kStep) {
    const auto tip = cycloid(t, roll_duration, kPi / 2.0);
    auto sample = stationary(tip.q);
    sample.gyro.x() += tip.dq;
    sample.dq[3] = 0.4;
    const auto& result = feed.send(sample);
    degraded_seen |= result.mode == Mode::DEGRADED;
  }
  check(degraded_seen, "Missing support did not exhaust the finite inertial bridge");
  const auto grounded = feed.estimator.estimate();
  for (double t = kStep; t < 1.0; t += kStep) {
    const auto wiggle = 0.08 * std::sin(8.0 * kPi * t);
    auto sample = stationary(kPi / 2.0 + wiggle);
    sample.gyro.x() += 0.08 * 8.0 * kPi * std::cos(8.0 * kPi * t);
    sample.q[3] = sample.q[9] = 0.3 + 0.06 * std::sin(10.0 * kPi * t);
    sample.dq[3] = sample.dq[9] = 0.6 * kPi * std::cos(10.0 * kPi * t);
    const auto& result = feed.send(sample);
    check(!result.translation_valid && result.anchor_mask == 0, "Floor movement acquired a foot anchor");
    check((result.position - grounded.position).norm() < 0.002,
      "Position kept integrating after the robot lay on the ground");
  }
  feed.hold(stationary(kPi / 2.0), 1.0);
  const auto rested = feed.estimator.estimate();
  feed.hold(stationary(kPi / 2.0), 0.8);
  const auto final = feed.estimator.estimate();
  check(final.attitude_valid && !final.translation_valid, "Rest after fall retained invalid translation");
  check(final.mode == Mode::STATIC_LOCK, "Rest after fall did not enter static lock");
  check((final.position - rested.position).norm() < 1e-9, "Static lock moved the held position");
  check(final.orientation.angularDistance(rested.orientation) < 1e-6, "Static lock drifted in attitude");
}

void input_faults() {
  Feed feed;
  const auto good = stationary();
  feed.hold(good, 0.8);
  check(feed.estimator.estimate().translation_valid, "Fault fixture never started tracking");
  const auto initial = feed.estimator.estimate();

  Sample out_of_order = good;
  out_of_order.stamp_ns = feed.time_ns - kStepNs;
  out_of_order.tick = feed.tick - 1;
  check(!feed.estimator.update(out_of_order), "Out-of-order frame advanced the estimate");
  check(feed.estimator.estimate().disorder_count > initial.disorder_count, "Time disorder was not counted");
  check(feed.estimator.estimate().stamp_ns == initial.stamp_ns, "Estimate timestamp retreated");

  // Distinct frames may carry identical IMU measurements and a shared tick.
  Sample duplicate = feed.last_sent;
  duplicate.stamp_ns = feed.time_ns + 500'000;
  duplicate.tick = feed.tick;
  check(feed.estimator.update(duplicate), "Distinct time inside the same tick was lost");
  check(feed.estimator.estimate().duplicate_imu_count > initial.duplicate_imu_count,
    "Duplicate IMU data was not tracked");
  check(!feed.estimator.update(duplicate), "Identical source timestamp advanced twice");

  auto nan = good;
  nan.accel.x() = std::numeric_limits<double>::quiet_NaN();
  check(feed.send(nan).mode == Mode::FAULT, "Non-finite IMU data did not fault");
  check(!feed.estimator.estimate().translation_valid, "Fault retained valid translation");
  feed.hold(good, 0.9);
  check(feed.estimator.estimate().translation_valid, "Finite data did not recover from NaN fault");

  auto ab = good;
  ab.mode_pr = 1;
  check(feed.send(ab).mode == Mode::FAULT, "Unsupported ankle mode accepted valid odometry");
  feed.hold(good, 0.9);
  check(feed.estimator.estimate().translation_valid, "PR mode did not recover from AB fault");

  const auto gap_count = feed.estimator.estimate().gap_count;
  const auto held = feed.estimator.estimate().position;
  check(feed.send(good, 35'000'000).attitude_valid, "Short gap lost attitude");
  const auto gap = feed.send(good, 260'000'000);
  check(gap.gap_count > gap_count && !gap.translation_valid, "Long gap did not degrade translation");
  check((gap.position - held).norm() < 1e-6, "Unobserved gap produced a position change");
  feed.estimator.input_lost(kConfig.fault_timeout_s * 1.2);
  check(feed.estimator.estimate().mode == Mode::FAULT, "Long disconnect did not fault");
  check_estimate(feed.estimator.estimate());
  feed.hold(good, 0.9);
  check(feed.estimator.estimate().translation_valid, "Fresh input did not recover from disconnect");
  check((feed.estimator.estimate().position - held).norm() < 0.002,
    "Recovered input changed the static position");

  // The source clock can stay monotonic across a device tick restart.
  const auto before_restart = feed.estimator.estimate();
  feed.tick = 0;
  const auto restart = feed.send(good);
  check(!restart.translation_valid && restart.gap_count > before_restart.gap_count,
    "Device tick restart retained old support");
  check((restart.position - before_restart.position).norm() < 1e-9,
    "Device tick restart moved the odom origin");
  feed.hold(good, 0.9);
  check(feed.estimator.estimate().translation_valid, "Device tick restart did not recover");
}

void stationary_velocity_aid_after_input_loss() {
  Feed feed;
  const Sample upright = stationary();
  feed.hold(upright, 1.5);
  feed.estimator.input_lost(3.0);
  const auto lost = feed.estimator.estimate();
  const auto aid = [](const Estimate& estimate) {
    return compute_lio_imu_velocity(estimate, {}, {});
  };
  check(!aid(lost).valid && aid(lost).twist_covariance[0] > 0.5,
    "Missing inputs were still usable as a velocity observation");

  // A repeated IMU payload can enter static lock but carries no fresh
  // velocity information. Keep the covariance from the outage until measured.
  Sample repeated = feed.last_sent;
  for (int i = 0; i < 1000; ++i) {
    repeated.stamp_ns = (feed.time_ns += kStepNs);
    repeated.tick = (feed.tick += 2);
    feed.estimator.update(repeated);
  }
  check(aid(feed.estimator.estimate()).twist_covariance[0] > 0.5,
    "Duplicated IMU samples restored velocity confidence");

  feed.hold(upright, 1.2);
  const auto recovered = feed.estimator.estimate();
  const auto velocity = aid(recovered);
  check(recovered.mode == Mode::STATIC_LOCK && velocity.valid,
    "Two supported stationary feet did not restore the velocity observation");
  for (const int axis : {0, 7, 14}) {
    check(velocity.twist_covariance[axis] >= 0.99 * std::pow(kConfig.contact_velocity_sigma, 2) &&
      velocity.twist_covariance[axis] < 0.5, "Stationary aid retained the outage variance");
  }
  check((recovered.position - lost.position).norm() < 0.002,
    "Restoring velocity confidence moved the stationary pelvis");
}

void bridge_expiration() {
  Feed feed;
  feed.hold(stationary(), 0.9);
  check(feed.estimator.estimate().translation_valid, "Bridge fixture never acquired support");
  auto undersupported = stationary();
  undersupported.accel.z() *= 0.45;
  int bridge_samples = 0;
  bool expired = false;
  Vec3 held = Vec3::Zero();
  for (int i = 0; i < 300; ++i) {
    const auto& state = feed.send(undersupported);
    if (state.mode == Mode::INERTIAL_BRIDGE) {
      check(!expired, "Inertial bridge re-entered without contact");
      ++bridge_samples;
    } else if (state.mode == Mode::DEGRADED) {
      if (!expired) held = state.position;
      expired = true;
      check(!state.translation_valid && state.anchor_mask == 0, "Expired bridge retained support");
      check((state.position - held).norm() < 1e-9, "Expired bridge continued integrating");
    }
  }
  check(bridge_samples > 0 && expired, "Upright support loss did not bridge then degrade");
  check(bridge_samples * kStep <= kConfig.bridge_limit_s + 2.0 * kStep,
    "Inertial bridge exceeded its time budget");
  feed.hold(stationary(), 0.9);
  check(feed.estimator.estimate().translation_valid, "Returning support did not recover");
  check((feed.estimator.estimate().position - held).norm() < 0.002,
    "Returning support jumped the held pose");
}

void constant_imu_input() {
  Estimator estimator;
  auto sample = stationary();
  for (int i = 0; i < 400; ++i) {
    sample.stamp_ns = 1'000'000'000 + i * kStepNs;
    sample.tick = 1000 + 2 * i;
    check(estimator.update(sample), "Constant IMU payload discarded its new source time");
  }
  const auto& result = estimator.estimate();
  check_estimate(result);
  check(result.duplicate_imu_count == 399, "Repeated payloads were not recognized");
  check(result.mode == Mode::STATIC_LOCK && result.translation_valid && result.anchor_mask != 0,
    "Repeated payloads blocked a static start with increasing source time");
  check(result.position.norm() < 1e-9, "Constant IMU payload created displacement");
}

void navigation_base_kinematics() {
  Estimate pelvis;
  pelvis.position = Vec3{1., 2., 3.};
  pelvis.orientation = Eigen::AngleAxisd(0.5, Vec3::UnitZ());
  const LidarMount mount{Eigen::AngleAxisd(kPi, Vec3::UnitX()).toRotationMatrix(), {0., 0., 0.30}};
  const std::array<double, 3> joints{0.4, -0.12, 0.18};
  const std::array<double, 3> rates{0.7, -0.2, 0.3};
  const auto base = mounted_frame_state(pelvis, joints, rates, mount);
  auto displaced = joints;
  const double dt = 1e-6;
  for (std::size_t i = 0; i < 3; ++i) displaced[i] += dt * rates[i];
  const auto next = mounted_frame_state(pelvis, displaced, rates, mount);
  const Vec3 derivative = (next.position - base.position) / dt;
  check((derivative - base.orientation * base.linear).norm() < 1e-6,
        "Base twist must include the moving waist and its lever arm");
  const Eigen::AngleAxisd rotation_difference(base.orientation.conjugate() * next.orientation);
  check((rotation_difference.axis() * (rotation_difference.angle()/dt) - base.angular).norm() < 1e-6,
        "Base yaw/rotation must follow all three waist joints");
  const auto lidar = mounted_frame_state(pelvis, joints, rates, {Mat3::Identity(), Vec3::Zero()});
  check((base.position + base.orientation * mount.translation - lidar.position).norm() < 1e-10 &&
        (base.orientation * Quat(mount.rotation)).angularDistance(lidar.orientation) < 1e-10,
        "Body tracking must express the same base_link as lidar tracking");
}

void lio_imu_velocity_kinematics() {
  Estimate est;
  est.attitude_valid = true;
  est.translation_valid = true;
  est.mode = Mode::STANCE_TRACKING;
  est.twist_covariance.fill(0.0);
  est.twist_covariance[0] = est.twist_covariance[7] = est.twist_covariance[14] = 0.01;
  est.twist_covariance[21] = est.twist_covariance[28] = est.twist_covariance[35] = 0.001;

  // 1. Stationary pelvis and stationary waist => zero velocity, valid, small covariance.
  auto v0 = compute_lio_imu_velocity(est, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
  check(v0.valid, "Stationary LIO velocity should be valid");
  check(v0.linear_imu.norm() < 1e-12, "Stationary LIO velocity should be zero");
  check(v0.twist_covariance[0] > 0.0 && v0.twist_covariance[0] < 0.05,
        "Stationary LIO velocity covariance out of range");

  // 2. Pure pelvis forward motion (+1.0 m/s in pelvis X) with zero waist angles.
  // Mid-360 is pitched by +0.05112 rad about Y and flipped by pi about X.
  est.linear_body = Vec3{1.0, 0.0, 0.0};
  auto v_fwd = compute_lio_imu_velocity(est, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
  check(v_fwd.valid, "Forward LIO velocity should be valid");
  check(std::abs(v_fwd.linear_imu.norm() - 1.0) < 1e-9, "Forward speed norm changed under rotation");
  check(v_fwd.linear_imu.x() > 0.99, "Forward speed did not map primarily to IMU +X");

  // 3. Stationary pelvis + positive waist pitch velocity (bowing forward, +1.0 rad/s about Y).
  // Mid-360 IMU is ~0.472 m above waist pitch axis -> forward velocity in pelvis +X ~ +0.47 m/s.
  est.linear_body = Vec3::Zero();
  auto v_bow = compute_lio_imu_velocity(est, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0});
  check(v_bow.valid, "Waist pitch LIO velocity should be valid");
  check(v_bow.linear_imu.x() > 0.40 && v_bow.linear_imu.x() < 0.55,
        "Waist pitch lever-arm velocity magnitude unexpected");

  // 4. Invalid translation must mark invalid and inflate covariance >= 10.0 so LIO rejects it.
  est.translation_valid = false;
  auto v_bad = compute_lio_imu_velocity(est, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
  check(!v_bad.valid, "Degraded estimate must produce invalid LIO velocity");
  check(v_bad.twist_covariance[0] >= 10.0 && v_bad.twist_covariance[7] >= 10.0 &&
            v_bad.twist_covariance[14] >= 10.0,
        "Degraded LIO velocity must inflate covariance");
}

void measure_core() {
  Feed feed;
  feed.hold(stationary(), 0.8);
  constexpr std::size_t samples = 3000;
  std::vector<double> elapsed_us;
  std::vector<double> stance_us;
  elapsed_us.reserve(samples);
  stance_us.reserve(samples);
  for (std::size_t i = 0; i < samples; ++i) {
    // Reuse the same physical fixture. Exercise propagation and anchor updates
    // with nonconstant IMU inputs, without timing allocator or test checks.
    const double phase = std::fmod(static_cast<double>(i) * kStep, 4.0);
    const double t = phase < 2.0 ? phase : 4.0 - phase;
    auto sample = stance_motion(t, 2.0, 0.32, 0.0);
    if (phase >= 2.0) {
      for (auto& rate : sample.dq) rate = -rate;
    }
    sample.stamp_ns = feed.time_ns += kStepNs;
    sample.tick = feed.tick += 2;
    const auto start = std::chrono::steady_clock::now();
    feed.estimator.update(sample);
    const auto now = std::chrono::steady_clock::now();
    const double step_us = std::chrono::duration<double, std::micro>(now - start).count();
    elapsed_us.push_back(step_us);
    if (feed.estimator.estimate().mode == Mode::STANCE_TRACKING) {
      stance_us.push_back(step_us);
    }
  }
  check(stance_us.size() > samples / 5, "Timing fixture did not exercise enough stance updates");
  std::sort(elapsed_us.begin(), elapsed_us.end());
  std::sort(stance_us.begin(), stance_us.end());
  std::cout << "core step timing over " << samples << " samples: median "
            << elapsed_us[samples / 2] << " us, p99 "
            << elapsed_us[samples * 99 / 100] << " us, max " << elapsed_us.back() << " us\n";
  std::cout << "stance tracking subset " << stance_us.size() << ": median "
            << stance_us[stance_us.size() / 2] << " us, p99 "
            << stance_us[stance_us.size() * 99 / 100] << " us\n";
}
}  // namespace

int main() {
  using Test = void (*)();
  const std::pair<std::string_view, Test> cases[] = {
    {"kinematics and toe edge", kinematics},
    {"lying start and rising", lying_then_standing},
    {"vertical pelvis and inverted initialization", unusual_initial_attitude},
    {"forward support, trip and rest", forward_support_and_fall},
    {"source time and input faults", input_faults},
    {"stationary velocity aid after lost inputs", stationary_velocity_aid_after_input_loss},
    {"inertial bridge expiration", bridge_expiration},
    {"constant IMU payload with fresh timestamps", constant_imu_input},
    {"waist-compensated LIO IMU velocity kinematics", lio_imu_velocity_kinematics},
    {"navigation base pose and twist through moving waist", navigation_base_kinematics},
    {"core CPU timing", measure_core},
  };
  int failures = 0;
  for (const auto& [name, test] : cases) {
    try {
      test();
      std::cout << "PASS " << name << '\n';
    } catch (const std::exception& error) {
      std::cerr << "FAIL " << name << ": " << error.what() << '\n';
      ++failures;
    }
  }
  return failures == 0 ? 0 : 1;
}
