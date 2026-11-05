#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <deque>
#include <string>

namespace g1_lio
{
struct StationaryImuSummary
{
    bool ready = false;
    bool quiet = false;
    int samples = 0;
    double duration = 0.0;
    double stamp = -1.0;
    double gyro_rms = 0.0;
    double accel_rms = 0.0;
    double accel_norm_error = 0.0;
    double outlier_fraction = 0.0;
    double recent_gyro_rms = 0.0;
    double recent_accel_rms = 0.0;
    Eigen::Vector3d mean_acc = Eigen::Vector3d::Zero(); // SI specific force, IMU frame.
    Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero(); // rad/s, including bias.
    std::string reason = "waiting_for_imu";
};

// A quiet IMU is only evidence of low excitation. Constant translation has the
// same readings. Runtime zero velocity needs an explicitly selected operating
// prior or independent motion/contact evidence; a command supplies neither.
class StationaryImuWindow
{
  public:
    void clear() { samples_.clear(); invalid_reason_.clear(); }
    void append(double stamp, const Eigen::Vector3d &acc_si, const Eigen::Vector3d &gyro,
                double duration = 1.0)
    {
        if (!std::isfinite(stamp) || !acc_si.allFinite() || !gyro.allFinite())
        {
            clear(); invalid_reason_ = "nonfinite_imu"; return;
        }
        if (!samples_.empty() && stamp <= samples_.back().stamp)
        {
            if (stamp == samples_.back().stamp) return; // A retained boundary sample is not new data.
            clear(); invalid_reason_ = "imu_time_reversal";
        }
        if (!samples_.empty() && stamp - samples_.back().stamp > 0.1)
        {
            clear(); invalid_reason_ = "imu_time_gap";
        }
        samples_.push_back({stamp, acc_si, gyro});
        // Frame processing can stop at a downsampled point slightly before the
        // last buffered IMU. Keep a 0.1 s margin for causal end-time queries.
        while (samples_.size() > 2 && samples_[1].stamp <= stamp - duration - 0.1) samples_.pop_front();
        while (samples_.size() > 4096) samples_.pop_front();
    }

    StationaryImuSummary summary(double end_stamp, double gravity = 9.7947,
                                 double duration = 1.0, double gyro_limit = 0.08,
                                 double accel_ratio = 0.04, int min_samples = 100) const
    {
        StationaryImuSummary result;
        if (samples_.empty())
        {
            if (!invalid_reason_.empty()) result.reason = invalid_reason_;
            return result;
        }
        size_t last_index = samples_.size();
        while (last_index > 0 && samples_[last_index - 1].stamp > end_stamp + 1e-8) --last_index;
        if (last_index == 0) { result.reason = "waiting_for_causal_imu"; return result; }
        --last_index;
        const auto &last = samples_[last_index];
        size_t first_index = 0;
        while (first_index < last_index && samples_[first_index + 1].stamp <= last.stamp - duration)
            ++first_index;
        result.stamp = last.stamp;
        result.duration = last.stamp - samples_[first_index].stamp;
        result.samples = static_cast<int>(last_index - first_index + 1);
        for (size_t index = first_index; index <= last_index; ++index)
        {
            const auto &sample = samples_[index];
            result.mean_acc += sample.acc;
            result.mean_gyro += sample.gyro;
            result.gyro_rms += sample.gyro.squaredNorm();
        }
        result.mean_acc /= result.samples;
        result.mean_gyro /= result.samples;
        result.gyro_rms = std::sqrt(result.gyro_rms / result.samples);
        int outliers = 0;
        const double accel_limit = gravity * accel_ratio;
        int recent_samples = 0;
        for (size_t index = first_index; index <= last_index; ++index)
        {
            const auto &sample = samples_[index];
            const double deviation = (sample.acc - result.mean_acc).norm();
            result.accel_rms += deviation * deviation;
            if (sample.gyro.norm() > 2.0 * gyro_limit || deviation > 3.0 * accel_limit) ++outliers;
            if (last.stamp - sample.stamp <= 0.1)
            {
                ++recent_samples;
                result.recent_gyro_rms += sample.gyro.squaredNorm();
                result.recent_accel_rms += deviation * deviation;
            }
        }
        result.accel_rms = std::sqrt(result.accel_rms / result.samples);
        result.accel_norm_error = std::abs(result.mean_acc.norm() - gravity);
        result.outlier_fraction = static_cast<double>(outliers) / result.samples;
        result.recent_gyro_rms = std::sqrt(result.recent_gyro_rms / std::max(1, recent_samples));
        result.recent_accel_rms = std::sqrt(result.recent_accel_rms / std::max(1, recent_samples));
        result.ready = result.samples >= min_samples && result.duration + 1e-8 >= duration &&
                       std::isfinite(end_stamp) && end_stamp >= last.stamp - 1e-8 &&
                       end_stamp - last.stamp <= 0.1;
        if (!result.ready) result.reason = end_stamp - last.stamp > 0.1 ? "stale_imu" :
            (invalid_reason_.empty() ? "accumulating_imu_window" : invalid_reason_);
        else if (result.gyro_rms > gyro_limit) result.reason = "gyro_rms";
        else if (result.accel_rms > accel_limit) result.reason = "accel_rms";
        else if (result.accel_norm_error > 0.15 * gravity) result.reason = "accel_norm";
        else if (result.outlier_fraction > 0.02) result.reason = "imu_outlier_fraction";
        else if (result.recent_gyro_rms > gyro_limit || last.gyro.norm() > 2.0 * gyro_limit)
            result.reason = "recent_gyro_motion";
        else if (result.recent_accel_rms > accel_limit ||
                 (last.acc - result.mean_acc).norm() > 3.0 * accel_limit)
            result.reason = "recent_accel_motion";
        else { result.quiet = true; result.reason = "quiet_imu_window"; }
        return result;
    }
  private:
    struct Sample { double stamp; Eigen::Vector3d acc, gyro; };
    std::deque<Sample> samples_;
    std::string invalid_reason_;
};
} // namespace g1_lio
