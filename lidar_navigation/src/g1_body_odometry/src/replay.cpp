#include "g1_body_odometry/estimator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

int main() {
  using namespace g1_body_odometry;
  using Clock = std::chrono::steady_clock;
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);

  Estimator estimator;
  Sample s;
  unsigned mode_pr;
  std::array<std::size_t, 7> mode_counts{};
  std::vector<double> timing_us;
  std::size_t accepted = 0, locked = 0, invalid = 0, lock_segments = 0;
  Vec3 lock_position = Vec3::Zero();
  Vec3 first_position = Vec3::Zero();
  bool have_position = false;
  Quat lock_orientation = Quat::Identity();
  bool was_locked = false;
  double max_locked_orientation = 0, max_locked_position = 0, max_position = 0;

  while (std::cin >> s.stamp_ns) {
    auto input = [&] {
      if (!(std::cin >> s.tick >> mode_pr >> s.orientation.w() >> s.orientation.x() >>
            s.orientation.y() >> s.orientation.z() >> s.gyro.x() >> s.gyro.y() >>
            s.gyro.z() >> s.accel.x() >> s.accel.y() >> s.accel.z()) || mode_pr > 255) {
        return false;
      }
      s.mode_pr = static_cast<std::uint8_t>(mode_pr);
      for (auto* axis : {&s.q, &s.dq, &s.tau}) {
        for (auto& x : *axis) if (!(std::cin >> x)) return false;
      }
      return true;
    };
    if (!input()) {
      std::cerr << "Invalid replay row " << timing_us.size() + 1 << '\n';
      return 2;
    }
    const auto start = Clock::now();
    if (estimator.update(s)) ++accepted;
    timing_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - start).count());

    const auto& e = estimator.estimate();
    ++mode_counts[static_cast<std::size_t>(e.mode)];
    if (e.attitude_valid) {
      if (!have_position) {
        first_position = e.position;
        have_position = true;
      }
      max_position = std::max(max_position, (e.position - first_position).norm());
    }
    if (!e.position.allFinite() || !e.orientation.coeffs().allFinite() ||
        !e.linear_body.allFinite() || !e.angular_body.allFinite()) ++invalid;
    if (e.mode == Mode::STATIC_LOCK) {
      ++locked;
      if (!was_locked) {
        lock_position = e.position;
        lock_orientation = e.orientation;
        ++lock_segments;
      }
      max_locked_position = std::max(max_locked_position, (e.position - lock_position).norm());
      max_locked_orientation = std::max(max_locked_orientation, e.orientation.angularDistance(lock_orientation));
    }
    was_locked = e.mode == Mode::STATIC_LOCK;
  }
  if (!std::cin.eof() || timing_us.empty()) return 2;

  const double mean = std::accumulate(timing_us.begin(), timing_us.end(), 0.0) / timing_us.size();
  std::sort(timing_us.begin(), timing_us.end());
  const auto& e = estimator.estimate();
  std::cout << std::setprecision(10)
      << "{\"summary\":true,\"sample_count\":" << timing_us.size()
      << ",\"accepted_count\":" << accepted << ",\"locked_count\":" << locked
      << ",\"locked_segments\":" << lock_segments
      << ",\"max_position_excursion_m\":" << max_position
      << ",\"max_locked_position_excursion_m\":" << max_locked_position
      << ",\"max_locked_attitude_excursion_rad\":" << max_locked_orientation
      << ",\"invalid_count\":" << invalid
      << ",\"final_mode\":\"" << mode_name(e.mode) << '"'
      << ",\"mean_update_us\":" << mean << ",\"max_update_us\":" << timing_us.back()
      << ",\"update_p99_us\":" << timing_us[(timing_us.size() - 1) * 99 / 100]
      << ",\"gap_count\":" << e.gap_count << ",\"disorder_count\":" << e.disorder_count
      << ",\"duplicate_imu_count\":" << e.duplicate_imu_count << ",\"mode_counts\":{";
  for (std::size_t i = 0; i < mode_counts.size(); ++i) {
    if (i) std::cout << ',';
    std::cout << '"' << mode_name(static_cast<Mode>(i)) << "\":" << mode_counts[i];
  }
  std::cout << "}}\n";
  return invalid == 0 ? 0 : 3;
}
