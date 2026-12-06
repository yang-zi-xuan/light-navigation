#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <stdexcept>

namespace g1_lio
{
// Independent restart observer. It never changes filter state, map or matching
// acceptance. A fault remains latched until a complete process/session restart.
class LifecycleWatchdog
{
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;
    struct Config
    {
        double startup_timeout_s = 20.0; // Initialization deadline, seconds.
        double scan_timeout_s = 2.0; // Complete measurement progress deadline, seconds.
        double tracking_timeout_s = 2.0; // Time since any baseline valid match, seconds.
        double scan_freshness_s = 1.0; // Retained configuration compatibility, seconds.
        double speed_window_s = 1.0; // Full source-time averaging window, seconds.
        double max_mean_speed_m_s = 3.0; // Mean speed/path speed restart threshold, m/s.
        double max_state_gap_s = 0.5; // Largest interpolated source interval, seconds.
        double state_timeout_s = 2.0; // No new state source stamp, monotonic seconds.
        double window_timeout_s = 3.0; // No complete averaging window, monotonic seconds.
        double max_position_jump_m = 2.0; // Single state displacement threshold, metres.
        double position_jump_max_dt_s = 0.25; // Apply jump threshold within this source interval.
    };
    struct Evidence
    {
        double source_stamp_s = 0;
        double mean_speed_m_s = 0;
        double path_speed_m_s = 0;
        bool window_covered = false;
    };

    explicit LifecycleWatchdog(TimePoint now = Clock::now())
        : LifecycleWatchdog(Config{}, now) {}
    LifecycleWatchdog(const Config &config, TimePoint now) : config_(config)
    {
        validate(config);
        resetLocked(now);
    }
    // Configure once before starting worker/observer threads.
    void configure(const Config &config, TimePoint now = Clock::now())
    {
        validate(config);
        std::lock_guard<std::mutex> lock(mutex_);
        config_ = config;
        resetLocked(now);
    }
    void reset(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        resetLocked(now);
    }
    void onScan(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (checkLocked(now)) return;
        if (now > last_scan_) last_scan_ = now;
        // An input gap cannot forgive an older matching failure.
    }
    void onInitialized(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (checkLocked(now) || initialized_) return;
        last_scan_ = last_tracking_ = now;
        initialized_ = true;
    }
    void onTracking(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (checkLocked(now) || !initialized_) return;
        if (now > last_tracking_) last_tracking_ = now;
    }
    // Source time defines geometry/integration. Monotonic time defines liveness.
    // Position and velocity are the IMU reference state in map, in m and m/s.
    // Supply every processed scan, including baseline tracking_valid=false.
    void onState(double source_stamp_s, const std::array<double, 3> &position,
                 const std::array<double, 3> &velocity, bool state_finite = true,
                 TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (checkLocked(now) || !initialized_) return;
        if (!state_finite || !std::isfinite(source_stamp_s) || source_stamp_s <= 0 ||
            !finite(position) || !finite(velocity))
        {
            reason_ = "non_finite_state";
            return;
        }
        const double speed = magnitude(velocity);
        if (!std::isfinite(speed)) { reason_ = "non_finite_state"; return; }
        if (state_received_)
        {
            if (source_stamp_s < evidence_.source_stamp_s)
            { reason_ = "source_time_regressed"; return; }
            if (source_stamp_s == evidence_.source_stamp_s) return;
            const auto &previous = samples_.back();
            const double dt = source_stamp_s - previous.stamp;
            const double distance = separation(position, previous.position);
            if (!std::isfinite(distance)) { reason_ = "non_finite_state"; return; }
            // Retain a displacement bound across gaps before discarding the old window.
            const double jump_limit = config_.max_position_jump_m +
                (dt > config_.position_jump_max_dt_s ? config_.max_mean_speed_m_s * dt : 0.0);
            if (distance >= jump_limit)
            { reason_ = "position_jump"; return; }
            if (dt > config_.max_state_gap_s)
            {
                samples_.clear();
                evidence_.window_covered = false;
                // Preserve last_window_: recurring short gaps must not hide faults.
            }
        }
        else
        {
            state_received_ = true;
            last_window_ = now;
        }
        last_state_ = now;
        evidence_.source_stamp_s = source_stamp_s;
        samples_.push_back({source_stamp_s, position, speed});
        // A bounded observer cannot accumulate unbounded high-rate/invalid input.
        if (samples_.size() > 4096) { reason_ = "state_window_capacity"; return; }
        const double cutoff = source_stamp_s - config_.speed_window_s;
        while (samples_.size() > 2 && samples_[1].stamp <= cutoff) samples_.pop_front();
        if (samples_.size() >= 2 && samples_.front().stamp <= cutoff)
        {
            double speed_integral = 0, path_length = 0;
            for (std::size_t i = 1; i < samples_.size(); ++i)
            {
                const auto &a = samples_[i-1]; const auto &b = samples_[i];
                const double begin = std::max(cutoff, a.stamp);
                if (begin >= b.stamp) continue;
                const double dt = b.stamp-a.stamp;
                const double covered = b.stamp-begin;
                const double boundary_speed = a.speed + (b.speed-a.speed)*(begin-a.stamp)/dt;
                speed_integral += (boundary_speed+b.speed)*0.5*covered;
                path_length += separation(a.position,b.position)*covered/dt;
            }
            evidence_.mean_speed_m_s = speed_integral/config_.speed_window_s;
            evidence_.path_speed_m_s = path_length/config_.speed_window_s;
            evidence_.window_covered = true;
            last_window_ = now;
            if (!std::isfinite(evidence_.mean_speed_m_s) || !std::isfinite(evidence_.path_speed_m_s))
                reason_ = "non_finite_state";
            else if (evidence_.mean_speed_m_s >= config_.max_mean_speed_m_s)
                reason_ = "mean_speed_exceeded";
            else if (evidence_.path_speed_m_s >= config_.max_mean_speed_m_s)
                reason_ = "path_speed_exceeded";
        }
        checkLocked(now);
    }
    const char *poll(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return checkLocked(now);
    }
    Evidence evidence() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return evidence_;
    }
private:
    struct Sample { double stamp; std::array<double,3> position; double speed; };
    static bool finite(const std::array<double,3> &v)
    { return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]); }
    static double magnitude(const std::array<double,3> &v)
    { return std::hypot(std::hypot(v[0],v[1]),v[2]); }
    static double separation(const std::array<double,3> &a, const std::array<double,3> &b)
    { return magnitude({a[0]-b[0],a[1]-b[1],a[2]-b[2]}); }
    static double elapsed(TimePoint from, TimePoint to)
    { return std::chrono::duration<double>(to-from).count(); }
    static void validate(const Config &c)
    {
        for (double value : {c.startup_timeout_s,c.scan_timeout_s,c.tracking_timeout_s,
             c.scan_freshness_s,c.speed_window_s,c.max_mean_speed_m_s,c.max_state_gap_s,
             c.state_timeout_s,c.window_timeout_s,c.max_position_jump_m,c.position_jump_max_dt_s})
            if (!std::isfinite(value) || value<=0)
                throw std::invalid_argument("restart thresholds must be finite positive values");
        if (c.scan_freshness_s>=c.scan_timeout_s || c.max_state_gap_s>=c.speed_window_s ||
            c.max_state_gap_s>=c.state_timeout_s || c.window_timeout_s<=c.speed_window_s ||
            c.position_jump_max_dt_s>c.max_state_gap_s)
            throw std::invalid_argument("inconsistent restart window/deadline configuration");
    }
    void resetLocked(TimePoint now)
    {
        started_=last_scan_=last_tracking_=last_state_=last_window_=now;
        initialized_=state_received_=false; reason_=nullptr;
        samples_.clear(); evidence_=Evidence{};
    }
    const char *checkLocked(TimePoint now)
    {
        if (reason_) return reason_;
        if (!initialized_)
        {
            if (elapsed(started_,now)>=config_.startup_timeout_s) reason_="initialization_timeout";
        }
        else if (elapsed(last_scan_,now)>=config_.scan_timeout_s)
            reason_="complete_scan_or_processing_timeout";
        else if (elapsed(last_tracking_,now)>=config_.tracking_timeout_s)
            reason_="valid_lidar_constraints_timeout";
        else if (state_received_ && elapsed(last_state_,now)>=config_.state_timeout_s)
            reason_="state_output_timeout";
        else if (state_received_ && elapsed(last_window_,now)>=config_.window_timeout_s)
            reason_="state_window_timeout";
        return reason_;
    }
    Config config_;
    mutable std::mutex mutex_;
    TimePoint started_,last_scan_,last_tracking_,last_state_,last_window_;
    bool initialized_=false,state_received_=false;
    const char *reason_=nullptr;
    std::deque<Sample> samples_;
    Evidence evidence_;
};
} // namespace g1_lio
