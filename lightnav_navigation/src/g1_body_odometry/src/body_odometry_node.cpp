#include "g1_body_odometry/contact.hpp"
#include "g1_body_odometry/estimator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <atomic>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <plan_interfaces/msg/body_tracking_sample.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <unitree_hg/msg/imu_state.hpp>
#include <unitree_hg/msg/low_state.hpp>

namespace g1_body_odometry {
namespace {
using Clock = std::chrono::steady_clock;
using SensorImu = unitree_hg::msg::IMUState;
using LowState = unitree_hg::msg::LowState;
using Odometry = nav_msgs::msg::Odometry;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
using TrackingSample = plan_interfaces::msg::BodyTrackingSample;

double seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }

Quat attitude(const SensorImu& imu) {
  return {imu.quaternion[0], imu.quaternion[1], imu.quaternion[2], imu.quaternion[3]};
}

template <typename RosVector>
void fill_vector(RosVector& msg, const Vec3& v) {
  msg.x = v.x();
  msg.y = v.y();
  msg.z = v.z();
}

void fill_quaternion(geometry_msgs::msg::Quaternion& msg, const Quat& q) {
  msg.w = q.w();
  msg.x = q.x();
  msg.y = q.y();
  msg.z = q.z();
}

LidarMount read_navigation_mount(rclcpp::Node& node) {
  const auto t = node.declare_parameter<std::vector<double>>(
      "mapping.extrinsic_T_pl_wrt_base_link", {0.0, 0.0, 0.30});
  const auto r = node.declare_parameter<std::vector<double>>(
      "mapping.extrinsic_R_pl_wrt_base_link", {1., 0., 0., 0., -1., 0., 0., 0., -1.});
  if (t.size() != 3 || r.size() != 9) throw std::invalid_argument("invalid lidar-to-base extrinsic dimensions");
  LidarMount mount{Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(r.data()),
                   Eigen::Map<const Vec3>(t.data())};
  if (!mount.translation.allFinite() || !mount.rotation.allFinite() ||
      !(mount.rotation.transpose() * mount.rotation).isIdentity(1e-6) ||
      std::abs(mount.rotation.determinant() - 1.) > 1e-6) {
    throw std::invalid_argument("invalid lidar-to-base extrinsics");
  }
  return mount;
}

Config read_config(rclcpp::Node& node) {
  Config c;
  auto positive = [&](const char* name, double& field) {
    field = node.declare_parameter<double>(name, field);
    if (!std::isfinite(field) || field <= 0.0) throw std::invalid_argument(name);
  };
  auto vector = [&](const char* name, Vec3& field, bool needs_positive) {
    auto v = node.declare_parameter<std::vector<double>>(name, {field.x(), field.y(), field.z()});
    if (v.size() != 3 ||
        std::any_of(v.begin(), v.end(), [&](double x) { return !std::isfinite(x) || (needs_positive && x <= 0); })) {
      throw std::invalid_argument(name);
    }
    field = Vec3{v[0], v[1], v[2]};
  };
  vector("gyro_bias_prior", c.gyro_bias_prior, false);
  vector("gyro_noise_density", c.gyro_noise_density, true);
  vector("accel_noise_density", c.accel_noise_density, true);
  positive("gyro_bias_prior_sigma", c.gyro_bias_prior_sigma);
  positive("gyro_bias_random_walk", c.gyro_bias_random_walk);
  positive("gyro_bias_limit", c.gyro_bias_limit);
  positive("accel_bias_limit", c.accel_bias_limit);
  positive("gravity", c.gravity);
  positive("static_window_s", c.static_window_s);
  positive("static_gyro_mean", c.static_gyro_mean);
  positive("static_gyro_sample", c.static_gyro_sample);
  positive("static_accel_margin", c.static_accel_margin);
  positive("static_dq_rms", c.static_dq_rms);
  positive("min_dt_s", c.min_dt_s);
  positive("short_gap_s", c.short_gap_s);
  positive("bridge_gap_s", c.bridge_gap_s);
  positive("reject_gap_s", c.reject_gap_s);
  positive("bridge_limit_s", c.bridge_limit_s);
  positive("stale_timeout_s", c.stale_timeout_s);
  positive("fault_timeout_s", c.fault_timeout_s);
  positive("speed_limit", c.speed_limit);
  positive("contact_speed", c.contact_speed);
  positive("contact_point_height", c.contact_point_height);
  positive("contact_foot_height", c.contact_foot_height);
  positive("contact_dwell_s", c.contact_dwell_s);
  positive("contact_cooldown_s", c.contact_cooldown_s);
  positive("contact_position_sigma", c.contact_position_sigma);
  positive("contact_velocity_sigma", c.contact_velocity_sigma);
  positive("contact_gate", c.contact_gate);
  positive("upright_limit_rad", c.upright_limit_rad);
  positive("impact_accel", c.impact_accel);
  positive("impact_gyro", c.impact_gyro);
  positive("torso_tilt_limit_rad", c.torso_tilt_limit_rad);
  if (!(c.min_dt_s < c.short_gap_s && c.short_gap_s < c.bridge_gap_s &&
        c.bridge_gap_s < c.reject_gap_s && c.reject_gap_s < c.stale_timeout_s &&
        c.stale_timeout_s < c.fault_timeout_s && c.bridge_gap_s < c.bridge_limit_s &&
        c.static_gyro_mean < c.static_gyro_sample && c.impact_accel > c.gravity &&
        c.upright_limit_rad < 1.571)) {
    throw std::invalid_argument("inconsistent estimator thresholds");
  }
  return c;
}

std::chrono::nanoseconds period(double rate, double maximum) {
  if (!std::isfinite(rate) || rate < 1 || rate > maximum) {
    throw std::invalid_argument("invalid output or status rate");
  }
  return std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / rate));
}

struct ReceivedSample {
  Sample sample;
  std::array<double, 3> waist_q{};
  std::array<double, 3> waist_dq{};
  std::int64_t receive_ros_ns = 0;
  Clock::time_point arrived;
};

// Keep one minimum per second. This bounds memory and approximates a 10 s
// sliding minimum of (host receive time - DDS send time) without an O(rate) scan.
class TimeMapping {
public:
  std::int64_t map(const ReceivedSample& sample) {
    const auto second = std::chrono::duration_cast<std::chrono::seconds>(
        sample.arrived.time_since_epoch()).count();
    const auto offset = sample.receive_ros_ns - sample.sample.stamp_ns;
    if (last_steady_ != Clock::time_point{}) {
      const double elapsed = seconds(sample.arrived - last_steady_);
      if (std::abs((sample.receive_ros_ns - last_ros_) * 1e-9 - elapsed) > 0.25 ||
          std::abs((sample.sample.stamp_ns - last_source_) * 1e-9 - elapsed) > 0.25) {
        bins_ = {};
        ++epoch_;
      }
    }
    last_steady_ = sample.arrived;
    last_ros_ = sample.receive_ros_ns;
    last_source_ = sample.sample.stamp_ns;
    auto& bin = bins_[static_cast<std::size_t>(second) % bins_.size()];
    if (bin.second != second) bin = {second, offset};
    bin.offset = std::min(bin.offset, offset);
    auto minimum = offset;
    for (const auto& b : bins_) {
      if (b.second >= 0 && second - b.second < static_cast<long>(bins_.size())) {
        minimum = std::min(minimum, b.offset);
      }
    }
    return sample.sample.stamp_ns + minimum;
  }
  std::uint64_t epoch() const { return epoch_; }

private:
  struct Bin { std::int64_t second = -1; std::int64_t offset = 0; };
  std::array<Bin, 10> bins_{};
  Clock::time_point last_steady_{};
  std::int64_t last_ros_ = 0, last_source_ = 0;
  std::uint64_t epoch_ = 0;
};
}  // namespace

class BodyOdometryNode final : public rclcpp::Node {
public:
  BodyOdometryNode()
      : Node("body_odometry"), config_(read_config(*this)), estimator_(config_),
        navigation_mount_(read_navigation_mount(*this)) {
    const auto output_period = period(declare_parameter<double>("output_hz", 100.0), 200);
    const auto status_period = period(declare_parameter<double>("status_hz", 10.0), 100);
    const auto depth = declare_parameter<int>("input_history_depth", 32);
    if (depth < 8 || depth > 128) throw std::invalid_argument("input_history_depth");
    input_depth_ = static_cast<std::size_t>(depth);
    poll_period_ = period(declare_parameter<double>("input_poll_hz", 250.0), 500);
    odom_ = create_publisher<Odometry>("/g1/body_odom", rclcpp::SensorDataQoS());
    tracking_ = create_publisher<TrackingSample>("/g1/body_odom/tracking", rclcpp::SensorDataQoS());
    const auto lio_vel_topic =
        declare_parameter<std::string>("lio_velocity_topic", "/g1/body_odom/lio_velocity");
    if (!lio_vel_topic.empty()) {
      lio_vel_ = create_publisher<Odometry>(lio_vel_topic, rclcpp::SensorDataQoS());
    }
    status_ = create_publisher<Diagnostics>("/g1/body_odom/status", rclcpp::QoS(5));
    if (declare_parameter<bool>("publish_tf", false)) {
      tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }
    // Foxy does not support excluding a callback group from the node executor.
    // Only the worker takes messages from this node, in bounded batches.
    input_node_ = std::make_shared<rclcpp::Node>("body_odometry_input");
    auto torso_topic = declare_parameter<std::string>("torso_topic", "/lf/secondary_imu");
    if (!torso_topic.empty()) {
      torso_sub_ = input_node_->create_subscription<SensorImu>(
          torso_topic, rclcpp::SensorDataQoS().keep_last(2),
          [](const SensorImu::ConstSharedPtr) {});
    }
    low_sub_ = input_node_->create_subscription<LowState>(
        declare_parameter<std::string>("lowstate_topic", "/lowstate"),
        rclcpp::SensorDataQoS().keep_last(input_depth_),
        [](const LowState::ConstSharedPtr) {});
    odom_timer_ = create_wall_timer(output_period, [this] { publish_odometry(); });
    status_timer_ = create_wall_timer(status_period, [this] { publish_status(); });
    worker_ = std::thread([this] { process(); });
  }

  ~BodyOdometryNode() override {
    stopping_.store(true, std::memory_order_relaxed);
    if (worker_.joinable()) worker_.join();
  }

private:
  struct Output {
    Estimate estimate;
    std::array<double, 3> waist_q{};
    std::array<double, 3> waist_dq{};
    std::int64_t mapped_ns = 0;
    Clock::time_point arrived{};
    std::uint64_t clock_epoch = 0;
    std::uint64_t received = 0;
    std::uint64_t missing_source = 0;
    std::uint64_t saturated_polls = 0;
    std::uint64_t take_errors = 0;
  };

  ReceivedSample decode(const LowState& msg, std::int64_t source_ns,
                        Clock::time_point arrival, std::int64_t receive_ros_ns) {
    ReceivedSample input;
    input.arrived = arrival;
    input.receive_ros_ns = receive_ros_ns;
    auto& s = input.sample;
    s.stamp_ns = source_ns;
    s.tick = msg.tick;
    s.mode_pr = msg.mode_pr;
    s.orientation = attitude(msg.imu_state);
    s.gyro = Eigen::Map<const Eigen::Vector3f>(msg.imu_state.gyroscope.data()).cast<double>();
    s.accel = Eigen::Map<const Eigen::Vector3f>(msg.imu_state.accelerometer.data()).cast<double>();
    for (std::size_t i = 0; i < s.q.size(); ++i) {
      s.q[i] = msg.motor_state[i].q;
      s.dq[i] = msg.motor_state[i].dq;
      s.tau[i] = msg.motor_state[i].tau_est;
    }
    for (std::size_t j = 0; j < 3; ++j) {
      input.waist_q[j] = msg.motor_state[12 + j].q;
      input.waist_dq[j] = msg.motor_state[12 + j].dq;
    }
    // Compare tilt only, on paired source times. Unpaired torso data never
    // stalls propagation or supplies a replacement sample.
    if (torso_source_ns_ > 0 && std::abs(source_ns - torso_source_ns_) <= 5'000'000 &&
        s.mode_pr == 0 && s.orientation.coeffs().allFinite() &&
        torso_orientation_.coeffs().allFinite() &&
        std::abs(s.orientation.norm() - 1) < 0.1 &&
        std::abs(torso_orientation_.norm() - 1) < 0.1) {
      std::array<double, 3> waist{msg.motor_state[12].q, msg.motor_state[13].q, msg.motor_state[14].q};
      if (std::all_of(waist.begin(), waist.end(), [](double x) { return std::isfinite(x); })) {
        const Vec3 torso_up = torso_orientation_.normalized().conjugate() * Vec3::UnitZ();
        const Vec3 pelvis_up = s.orientation.normalized().conjugate() * Vec3::UnitZ();
        s.torso_tilt_error_rad = std::acos(std::clamp(
            pelvis_up.dot(torso_rotation(waist) * torso_up), -1.0, 1.0));
        torso_source_ns_ = 0;  // Use each paired observation once.
      }
    }
    return input;
  }

  void process() {
    const auto start = Clock::now();
    auto last_accepted = start;
    auto next_poll = start;
    TimeMapping time_mapping;
    std::int64_t mapped = 0;
    std::array<double, 3> last_waist_q{};
    std::array<double, 3> last_waist_dq{};
    std::uint64_t received = 0, missing_source = 0, saturated = 0, take_errors = 0;
    LowState low;
    SensorImu torso;
    rclcpp::MessageInfo info;
    while (!stopping_.load(std::memory_order_relaxed) && rclcpp::ok()) {
      const auto arrival = Clock::now();
      const auto receive_ros_ns = now().nanoseconds();
      try {
        for (int i = 0; torso_sub_ && i < 2 && torso_sub_->take(torso, info); ++i) {
          torso_orientation_ = attitude(torso);
          torso_source_ns_ = info.get_rmw_message_info().source_timestamp;
        }
        std::size_t count = 0;
        while (count < input_depth_ && low_sub_->take(low, info)) {
          ++count;
          ++received;
          const auto source_ns = info.get_rmw_message_info().source_timestamp;
          if (source_ns <= 0) {
            ++missing_source;
            continue;
          }
          auto sample = decode(low, source_ns, arrival, receive_ros_ns);
          if (estimator_.update(sample.sample)) {
            last_accepted = arrival;
            mapped = time_mapping.map(sample);
            last_waist_q = sample.waist_q;
            last_waist_dq = sample.waist_dq;
          }
        }
        if (count == input_depth_) ++saturated;
      } catch (const std::exception&) {
        ++take_errors;
      }
      if (seconds(Clock::now() - last_accepted) > config_.stale_timeout_s) {
        estimator_.input_lost(seconds(Clock::now() - last_accepted));
      }
      {
        std::lock_guard<std::mutex> lock(output_mutex_);
        output_ = {estimator_.estimate(), last_waist_q, last_waist_dq, mapped, last_accepted,
                   time_mapping.epoch(), received, missing_source, saturated, take_errors};
      }
      next_poll += poll_period_;
      next_poll = std::max(next_poll, Clock::now());
      std::this_thread::sleep_until(next_poll);
    }
  }

  Output snapshot() {
    std::lock_guard<std::mutex> lock(output_mutex_);
    return output_;
  }

  bool fresh(const Output& o) const {
    return o.mapped_ns > 0 && seconds(Clock::now() - o.arrived) <= config_.stale_timeout_s;
  }

  void publish_odometry() {
    const auto o = snapshot();
    publish_tracking(o);
    if (o.clock_epoch != published_clock_epoch_) {
      last_published_ns_ = 0;
      published_clock_epoch_ = o.clock_epoch;
    }
    if (!fresh(o) || !o.estimate.attitude_valid || o.mapped_ns <= last_published_ns_) return;

    Odometry m;
    m.header.stamp = rclcpp::Time(o.mapped_ns);
    m.header.frame_id = "body_odom";
    m.child_frame_id = "pelvis";
    fill_vector(m.pose.pose.position, o.estimate.position);
    fill_quaternion(m.pose.pose.orientation, o.estimate.orientation);
    fill_vector(m.twist.twist.linear, o.estimate.linear_body);
    fill_vector(m.twist.twist.angular, o.estimate.angular_body);
    m.pose.covariance = o.estimate.pose_covariance;
    m.twist.covariance = o.estimate.twist_covariance;
    odom_->publish(m);
    if (lio_vel_) {
      const auto lv = compute_lio_imu_velocity(o.estimate, o.waist_q, o.waist_dq);
      Odometry vm;
      vm.header = m.header;
      vm.child_frame_id = "g1_lio_imu";
      vm.pose = m.pose;
      fill_vector(vm.twist.twist.linear, lv.linear_imu);
      fill_vector(vm.twist.twist.angular, lv.angular_imu);
      vm.twist.covariance = lv.twist_covariance;
      lio_vel_->publish(vm);
    }
    last_published_ns_ = o.mapped_ns;

    if (tf_ && o.estimate.translation_valid) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = m.header;
      transform.child_frame_id = m.child_frame_id;
      fill_vector(transform.transform.translation, o.estimate.position);
      transform.transform.rotation = m.pose.pose.orientation;
      tf_->sendTransform(transform);
    }
  }

  void publish_tracking(const Output& o) {
    if (!tracking_->get_subscription_count()) return;
    const auto& e = o.estimate;
    const bool fresh_pose = fresh(o) && e.attitude_valid && e.translation_valid;
    TrackingSample sample;
    sample.header.frame_id = "body_odom";
    sample.header.stamp = rclcpp::Time(o.mapped_ns);
    if (fresh_pose) {
      const auto frame = mounted_frame_state(e, o.waist_q, o.waist_dq, navigation_mount_);
      sample.valid = frame.position.allFinite() && frame.orientation.coeffs().allFinite() &&
                     frame.linear.allFinite() && frame.angular.allFinite();
      if (sample.valid) {
        fill_vector(sample.pose.position, frame.position);
        fill_quaternion(sample.pose.orientation, frame.orientation);
        fill_vector(sample.twist.linear, frame.linear);
        fill_vector(sample.twist.angular, frame.angular);
      }
    }
    if (o.clock_epoch != tracking_clock_epoch_ || e.epoch != tracking_estimator_epoch_ ||
        (tracking_valid_ && !sample.valid)) {
      tracking_epoch_ns_ = std::max(tracking_epoch_ns_ + 1, segmentTime());
      tracking_stamp_ = 0;
    }
    tracking_clock_epoch_ = o.clock_epoch;
    tracking_estimator_epoch_ = e.epoch;
    tracking_valid_ = sample.valid;
    if (sample.valid && o.mapped_ns <= tracking_stamp_) return;
    tracking_stamp_ = o.mapped_ns;
    sample.epoch_ns = tracking_epoch_ns_;
    tracking_->publish(sample);
  }

  static std::uint64_t segmentTime() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
  }

  void publish_status() {
    const auto o = snapshot();
    const auto& e = o.estimate;
    const bool valid = fresh(o);
    Diagnostics message;
    message.header.stamp = now();
    auto& d = message.status.emplace_back();
    d.name = "g1/body_odom";
    d.hardware_id = "g1_pelvis_imu";
    const bool trusted = valid && e.translation_valid && e.mode != Mode::INERTIAL_BRIDGE;
    d.level = e.mode == Mode::FAULT ? Diagnostic::ERROR :
        trusted ? Diagnostic::OK : Diagnostic::WARN;
    d.message = e.reason;
    auto field = [&](std::string k, std::string v) {
      auto& x = d.values.emplace_back();
      x.key = std::move(k);
      x.value = std::move(v);
    };
    field("mode", mode_name(e.mode));
    field("attitude_valid", valid && e.attitude_valid ? "true" : "false");
    field("translation_valid", valid && e.translation_valid ? "true" : "false");
    field("translation_confidence", trusted ? "high" :
        valid && e.translation_valid ? "medium" : valid && e.attitude_valid ? "low" : "none");
    field("source_stamp_ns", std::to_string(e.stamp_ns));
    field("mapped_stamp_ns", std::to_string(o.mapped_ns));
    field("anchor_mask", std::to_string(e.anchor_mask));
    field("epoch", std::to_string(e.epoch));
    field("clock_epoch", std::to_string(o.clock_epoch));
    field("saturated_polls", std::to_string(o.saturated_polls));
    field("input_take_errors", std::to_string(o.take_errors));
    field("missing_source_timestamp", std::to_string(o.missing_source));
    field("received_frames", std::to_string(o.received));
    field("time_gaps", std::to_string(e.gap_count));
    field("duplicate_imu", std::to_string(e.duplicate_imu_count));
    field("disorder", std::to_string(e.disorder_count));
    field("rejected", std::to_string(e.rejected_count));
    field("reject_fraction", std::to_string(e.reject_fraction));
    field("degraded_time_s", std::to_string(e.degraded_time_s));
    for (std::size_t i = 0; i < e.contact_confidence.size(); ++i)
      field("contact_" + std::to_string(i), std::to_string(e.contact_confidence[i]));
    for (Eigen::Index i = 0; i < 3; ++i) {
      field("gyro_bias_rad_s_" + std::to_string(i), std::to_string(e.gyro_bias[i]));
      field("accel_bias_m_s2_" + std::to_string(i), std::to_string(e.accel_bias[i]));
    }
    status_->publish(message);
  }

  const Config config_;
  Estimator estimator_;
  const LidarMount navigation_mount_;
  std::uint64_t tracking_epoch_ns_ = segmentTime();
  std::uint64_t tracking_clock_epoch_ = 0, tracking_estimator_epoch_ = 0;
  std::int64_t tracking_stamp_ = 0;
  bool tracking_valid_ = false;
  std::mutex output_mutex_;
  std::size_t input_depth_ = 32;
  std::chrono::nanoseconds poll_period_{};
  std::atomic<bool> stopping_{false};
  Output output_;
  std::thread worker_;
  Quat torso_orientation_ = Quat::Identity();
  std::int64_t torso_source_ns_ = 0, last_published_ns_ = 0;
  std::uint64_t published_clock_epoch_ = 0;
  rclcpp::Node::SharedPtr input_node_;
  rclcpp::Subscription<LowState>::SharedPtr low_sub_;
  rclcpp::Subscription<SensorImu>::SharedPtr torso_sub_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_;
  rclcpp::Publisher<TrackingSample>::SharedPtr tracking_;
  rclcpp::Publisher<Odometry>::SharedPtr lio_vel_;
  rclcpp::Publisher<Diagnostics>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr odom_timer_, status_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};
}  // namespace g1_body_odometry

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<g1_body_odometry::BodyOdometryNode>());
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("body_odometry"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
