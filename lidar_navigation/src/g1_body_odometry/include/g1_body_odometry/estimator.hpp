#pragma once

#include "g1_body_odometry/contact.hpp"
#include "g1_body_odometry/types.hpp"

namespace g1_body_odometry {

class Estimator {
 public:
  explicit Estimator(Config config = Config{});

  // True when a frame advances the source-time cursor. Check attitude_valid and
  // translation_valid independently before consuming the resulting estimate.
  bool update(const Sample & sample);
  void input_lost(double elapsed_s);
  const Estimate & estimate() const {return estimate_;}

 private:
  static constexpr int kSize = 39;
  using Covariance = Eigen::Matrix<double, kSize, kSize>;
  using Error = Eigen::Matrix<double, kSize, 1>;
  using Cross = Eigen::Matrix<double, kSize, 3>;

  struct Anchor {
    Vec3 position = Vec3::Zero();
    double dwell_s = 0.0;
    double cooldown_s = 0.0;
    unsigned rejected = 0;
    bool active = false;
  };

  struct State {
    Quat rotation = Quat::Identity();
    Vec3 velocity = Vec3::Zero();
    Vec3 position = Vec3::Zero();
    Vec3 gyro_bias = Vec3::Zero();
    Vec3 accel_bias = Vec3::Zero();
    std::array<Anchor, 8> anchors{};
    Covariance covariance = Covariance::Identity();
  };

  void propagate_step(const Vec3 & gyro, const Vec3 & accel, double dt, bool translate);
  bool observe(const Cross & cross, const Mat3 & projected, const Vec3 & residual,
    const Mat3 & noise, bool gate, bool update_gyro_bias, double translation_limit);
  void update_contact(const ContactFrame & frame, const Vec3 & gyro, double dt,
    double translation_limit, bool unique_imu);
  void update_tilt(const Sample & sample, double dt, double translation_limit);
  void recover_tilt(const Sample & sample, double dt);
  void add_anchor(int index, const Vec3 & relative_position);
  void remove_anchor(int index);
  void clear_contacts();
  void condition_covariance();
  void reset_static_window();
  void update_static(const Sample & sample, double dt, bool unique_imu);
  void lock_static(const ContactFrame & frame);
  void maintain_static_contacts(const ContactFrame & frame, double dt);
  void lock_translation(const Vec3 & pelvis_position);
  void lose_translation(double elapsed_s);
  void enter_mode(Mode mode, const char * reason);
  void export_state(const Vec3 & gyro, std::int64_t stamp_ns);

  Config config_;
  ContactFrontend contact_;
  State state_;
  Estimate estimate_;
  Vec3 last_accel_ = Vec3::Zero();
  Vec3 last_gyro_ = Vec3::Zero();
  Legs last_q_{};
  Vec3 static_gyro_sum_ = Vec3::Zero();
  Vec3 static_accel_sum_ = Vec3::Zero();
  double static_time_s_ = 0.0;
  double static_measurement_s_ = 0.0;
  double static_exit_s_ = 0.0;
  double bridge_time_s_ = 0.0;
  double stable_contact_s_ = 0.0;
  double tilt_update_s_ = 0.0;
  double contact_update_s_ = 0.0;
  double static_export_s_ = 0.0;
  double timeout_applied_s_ = 0.0;
  double reject_events_ = 0.0;
  double observation_events_ = 0.0;
  double sample_period_s_ = 1.0 / 650.0;
  std::uint32_t last_tick_ = 0;
  std::int64_t last_stamp_ns_ = 0;
  bool static_lock_ = false;
  bool initialized_ = false;
  bool anchor_tracking_ = false;
  bool reached_tracking_ = false;
  bool impact_latched_ = false;
  bool tilt_recovery_ = false;
  bool input_fault_ = false;
};

}  // namespace g1_body_odometry
