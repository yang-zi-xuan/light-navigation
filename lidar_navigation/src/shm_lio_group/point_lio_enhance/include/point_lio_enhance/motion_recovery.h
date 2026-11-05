#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>

namespace g1_lio
{
struct MotionSample
{
    double stamp = 0.0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    bool finite = true;
};

// All times are mapped sensor sample times, never callback arrival or console times.
struct MotionRecoveryConfig
{
    double max_speed = 6.0;
    double recovery_speed = 8.0;
    double recovery_persistence = 0.3;
    int confirmation_frames = 3;
    int min_matched_points = 30;
    double min_match_ratio = 0.1;
    double trusted_seed_max_speed = 1.5;
    double window_seconds = 1.0;
    double retry_seconds = 1.0;
    double seed_extrapolation_seconds = 0.5;
    double history_seconds = 5.0;
    double max_gyro_gap = 0.1;
    // Sensor-time grace windows: brief match gaps keep the candidate; a stalled
    // Suspect state must eventually retry from history even below the extreme limit.
    double match_loss_persistence = 0.5;
    double suspect_persistence = 1.0;

    void validate() const
    {
        for (double value : {max_speed, recovery_speed, recovery_persistence,
                             trusted_seed_max_speed, window_seconds, retry_seconds, seed_extrapolation_seconds,
                             history_seconds, max_gyro_gap, match_loss_persistence, suspect_persistence})
            if (!std::isfinite(value) || value <= 0.0)
                throw std::invalid_argument("tracking limits must be finite positive numbers");
        if (recovery_speed <= max_speed || trusted_seed_max_speed > max_speed ||
            history_seconds < window_seconds || confirmation_frames < 1 || min_matched_points < 1 ||
            !std::isfinite(min_match_ratio) || min_match_ratio <= 0 || min_match_ratio > 1)
            throw std::invalid_argument("inconsistent tracking recovery configuration");
    }
};

enum class TrackingState { Healthy, Suspect, Recovering };

// A recent continuity prior can retain a locally tracked 2D tunnel position. It
// carries the old weak-axis uncertainty and is never a trusted 3D checkpoint.
// The caller freezes the returned snapshot once per recovery episode.
template <typename Checkpoint>
std::optional<size_t> recentContinuityCheckpointIndex(const std::deque<Checkpoint> &history,
                                                     double accepted_stamp, double now,
                                                     double history_seconds)
{
    if (!std::isfinite(accepted_stamp) || !std::isfinite(now) ||
        !std::isfinite(history_seconds) || history_seconds <= 0) return std::nullopt;
    constexpr double fault_margin_seconds = 0.5;
    for (size_t i = history.size(); i > 0; --i)
    {
        const auto &checkpoint = history[i - 1];
        const double stamp = checkpoint.motion.stamp;
        const double age = now - stamp;
        if (checkpoint.continuity_qualified && std::isfinite(stamp) && age > 0 &&
            age <= history_seconds + 1e-8 && stamp <= accepted_stamp - fault_margin_seconds + 1e-8)
            return i - 1;
    }
    return std::nullopt;
}

enum class RecoverySeedSource { RecentContinuity, Trusted, History, Initial };
struct RecoverySeedChoice
{
    RecoverySeedSource source;
    size_t history_index = 0;
};

// Try the frozen continuity prior once, then cycle the existing trusted/history/
// initial fallbacks. Retrying never refreshes the frozen prior or accepted world anchor.
inline RecoverySeedChoice recoverySeedChoice(size_t attempt, bool has_recent,
                                             size_t history_size, bool has_initial)
{
    if (has_recent && attempt == 0) return {RecoverySeedSource::RecentContinuity, 0};
    const size_t history_choices = history_size > 1 ? std::min<size_t>(3, history_size - 1) : 0;
    const size_t choice = (attempt - (has_recent ? 1 : 0)) %
        (1 + history_choices + (has_initial ? 1 : 0));
    if (choice == 0) return {RecoverySeedSource::Trusted, 0};
    if (choice > history_choices) return {RecoverySeedSource::Initial, 0};
    const size_t offset = (history_size - 1) * choice / history_choices;
    return {RecoverySeedSource::History, history_size - 1 - offset};
}

// Piecewise-linear speed magnitude and position path, clipped at the exact window boundary.
class MotionWindow
{
  public:
    void clear() { samples_.clear(); duration_ = mean_speed_ = path_speed_ = 0; }
    void append(const MotionSample &sample, double seconds)
    {
        samples_.push_back(sample);
        const double begin = sample.stamp - seconds;
        while (samples_.size() > 2 && samples_[1].stamp <= begin) samples_.pop_front();
        double integral = 0, path = 0;
        const double first = std::max(begin, samples_.front().stamp);
        duration_ = sample.stamp - first;
        for (size_t i = 1; i < samples_.size(); ++i)
        {
            const auto &a = samples_[i-1]; const auto &b = samples_[i];
            const double dt = b.stamp - a.stamp;
            const double left = std::max(first, a.stamp);
            if (dt <= 0 || left >= b.stamp) continue;
            const double fraction = (left - a.stamp) / dt;
            const double left_speed = a.velocity.norm() + fraction * (b.velocity.norm() - a.velocity.norm());
            integral += 0.5 * (left_speed + b.velocity.norm()) * (b.stamp - left);
            path += (b.position - a.position).norm() * (1.0 - fraction);
        }
        mean_speed_ = duration_ > 0 ? integral / duration_ : 0;
        path_speed_ = duration_ > 0 ? path / duration_ : 0;
    }
    double duration() const { return duration_; }
    double speed() const { return mean_speed_; }
    double pathSpeed() const { return path_speed_; }
  private:
    std::deque<MotionSample> samples_;
    double duration_ = 0, mean_speed_ = 0, path_speed_ = 0;
};

class MotionRecovery
{
  public:
    explicit MotionRecovery(MotionRecoveryConfig config = {}) : config_(config) { config_.validate(); }
    const MotionRecoveryConfig &config() const { return config_; }
    TrackingState state() const { return state_; }
    const char *stateName() const
    {
        return state_ == TrackingState::Healthy ? "Healthy" :
               state_ == TrackingState::Suspect ? "Suspect" : "Recovering";
    }
    const std::string &reason() const { return reason_; }
    double speed() const { return window_.speed(); }
    double displacementSpeed() const { return window_.pathSpeed(); }
    double windowDuration() const { return window_.duration(); }
    int acceptedFrames() const { return confirmation_; }
    int recoveryCount() const { return recovery_count_; }
    bool needsSeed() const { return needs_seed_; }
    bool retryReady(double stamp) const { return needs_seed_ && stamp >= retry_after_; }
    bool quality(int points, int total) const
    {
        return points >= config_.min_matched_points && total > 0 &&
               static_cast<double>(points) / total >= config_.min_match_ratio;
    }
    void initialize(const MotionSample &sample)
    {
        accepted_ = sample; have_accepted_ = true;
        window_.clear(); window_.append(sample, config_.window_seconds);
    }
    void seedPrepared(const MotionSample &anchor)
    {
        recovery_anchor_ = anchor; have_recovery_anchor_ = true;
        needs_seed_ = false; confirmation_ = 0; ++recovery_count_;
        match_loss_since_ = suspect_since_ = high_speed_since_ = -1;
        window_.clear(); reason_ = "candidate_seeded";
    }
    void seedUnavailable(const std::string &reason, double stamp)
    {
        reason_ = reason; needs_seed_ = true; retry_after_ = stamp + config_.retry_seconds;
    }
    void forceRecovery(const std::string &reason, double stamp)
    {
        const bool entering = state_ != TrackingState::Recovering;
        // The first historical seed is ready on the next scan. Only a failed
        // seeded candidate waits; repeated failure reports cannot postpone it.
        if (entering) retry_after_ = stamp;
        else if (!needs_seed_) retry_after_ = stamp + config_.retry_seconds;
        state_ = TrackingState::Recovering; reason_ = reason;
        needs_seed_ = true; confirmation_ = 0;
        match_loss_since_ = suspect_since_ = high_speed_since_ = -1;
    }
    // False forbids all localization outputs and map insertion for this scan.
    bool observe(const MotionSample &sample, int matched_points, int total, bool lidar_valid)
    {
        if (!sample.finite || !sample.position.allFinite() || !sample.velocity.allFinite() ||
            !std::isfinite(sample.stamp) || sample.stamp <= 0)
        {
            forceRecovery("nonfinite_state_or_stamp", std::isfinite(sample.stamp) ? sample.stamp : seen_stamp_);
            return false;
        }
        if ((have_seen_ && sample.stamp <= seen_stamp_) ||
            (have_accepted_ && sample.stamp <= accepted_.stamp))
        {
            forceRecovery("nonincreasing_sample_stamp", std::max(sample.stamp, seen_stamp_));
            return false;
        }
        seen_stamp_ = sample.stamp; have_seen_ = true;
        window_.append(sample, config_.window_seconds);
        const bool full = window_.duration() + 1e-8 >= config_.window_seconds;
        const double observed_speed = std::max(window_.speed(), window_.pathSpeed());
        const bool motion_ok = !full || observed_speed <= config_.max_speed + 1e-8;
        if (!motion_ok)
        {
            confirmation_ = 0; reason_ = window_.speed() > config_.max_speed ?
                "mean_body_speed_limit" : "mean_path_speed_limit";
            if (state_ == TrackingState::Healthy) state_ = TrackingState::Suspect;
            if (suspect_since_ < 0) suspect_since_ = sample.stamp;
            if (observed_speed > config_.recovery_speed)
            {
                if (high_speed_since_ < 0) high_speed_since_ = sample.stamp;
                if (sample.stamp - high_speed_since_ + 1e-8 >= config_.recovery_persistence)
                    forceRecovery("persistent_extreme_mean_speed", sample.stamp);
            }
            else high_speed_since_ = -1;
            if (state_ == TrackingState::Suspect &&
                sample.stamp - suspect_since_ + 1e-8 >= config_.suspect_persistence)
                forceRecovery("persistent_suspect_mean_speed", sample.stamp);
            if (state_ == TrackingState::Recovering && !needs_seed_)
                forceRecovery(reason_, sample.stamp);
            return false;
        }
        high_speed_since_ = suspect_since_ = -1;
        const bool has_lidar_constraints = lidar_valid && matched_points > 0 && total > 0;
        if (!has_lidar_constraints || (state_ != TrackingState::Healthy && !quality(matched_points, total)))
        {
            confirmation_ = 0;
            reason_ = has_lidar_constraints ? "insufficient_recovery_matches" : "no_lidar_constraints";
            if (match_loss_since_ < 0) match_loss_since_ = sample.stamp;
            if (sample.stamp - match_loss_since_ + 1e-8 >= config_.match_loss_persistence)
                forceRecovery(reason_, sample.stamp);
            return false;
        }
        match_loss_since_ = -1;
        if (state_ != TrackingState::Healthy)
        {
            // Keep both original-world anchors. A self-consistent remote candidate cannot reset them.
            for (const auto *anchor : {have_accepted_ ? &accepted_ : nullptr,
                                       have_recovery_anchor_ ? &recovery_anchor_ : nullptr})
                if (anchor && (sample.stamp <= anchor->stamp ||
                    (sample.position - anchor->position).norm() /
                    (sample.stamp - anchor->stamp) > config_.max_speed + 1e-8))
                {
                    confirmation_ = 0; reason_ = "world_anchor_mean_speed_limit";
                    if (state_ == TrackingState::Recovering) forceRecovery(reason_, sample.stamp);
                    return false;
                }
            ++confirmation_;
            if (!full || confirmation_ < config_.confirmation_frames)
            {
                reason_ = "confirming_candidate"; return false;
            }
            state_ = TrackingState::Healthy; have_recovery_anchor_ = false;
            reason_ = "recovery_accepted";
        }
        else reason_ = "healthy";
        accepted_ = sample; have_accepted_ = true; return true;
    }
  private:
    MotionRecoveryConfig config_;
    TrackingState state_ = TrackingState::Healthy;
    std::string reason_ = "initializing";
    MotionWindow window_;
    MotionSample accepted_, recovery_anchor_;
    bool have_accepted_ = false, have_recovery_anchor_ = false, needs_seed_ = false, have_seen_ = false;
    double seen_stamp_ = 0, high_speed_since_ = -1, retry_after_ = 0;
    double match_loss_since_ = -1, suspect_since_ = -1;
    int confirmation_ = 0, recovery_count_ = 0;
};

struct GyroSample { double stamp; Eigen::Vector3d rate; };

// Bounded raw gyro history enables actual replay from checkpoint time to seed time.
class GyroHistory
{
  public:
    void append(double stamp, const Eigen::Vector3d &rate, double retention)
    {
        if (!std::isfinite(stamp) || (!samples_.empty() && stamp <= samples_.back().stamp)) return;
        samples_.push_back({stamp, rate});
        while (samples_.size() > 1 && samples_[1].stamp < stamp - retention) samples_.pop_front();
    }
    bool integrate(double start, double end, const Eigen::Vector3d &bias,
                   double max_gap, double saturation, Eigen::Matrix3d &rotation) const
    {
        if (!std::isfinite(start) || !std::isfinite(end) || end < start || !bias.allFinite() ||
            !rotation.allFinite() || samples_.empty()) return false;
        if (end == start) return true;
        size_t index = 0;
        while (index + 1 < samples_.size() && samples_[index + 1].stamp <= start) ++index;
        if (samples_[index].stamp > start || start - samples_[index].stamp > max_gap) return false;
        double current = start;
        while (current < end)
        {
            const auto &sample = samples_[index];
            const double next = index + 1 < samples_.size() ? std::min(end, samples_[index + 1].stamp) : end;
            if (!sample.rate.allFinite() || (sample.rate.array().abs() >= saturation).any() ||
                next - sample.stamp > max_gap || next <= current) return false;
            const Eigen::Vector3d delta = (sample.rate - bias) * (next - current);
            const double angle = delta.norm();
            if (angle > 0) rotation *= Eigen::AngleAxisd(angle, delta / angle).toRotationMatrix();
            current = next;
            if (index + 1 < samples_.size()) ++index;
        }
        return rotation.allFinite();
    }
  private:
    std::deque<GyroSample> samples_;
};
} // namespace g1_lio
