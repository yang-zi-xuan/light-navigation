#pragma once

#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>

namespace g1_lio
{
// Observe lifecycle progress only. No filter state, covariance, or map is owned
// here. Call onScan when the worker takes a complete measurement group, and
// onTracking only when that scan has the baseline valid_lidar_batches > 0.
class LifecycleWatchdog
{
public:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    struct Config
    {
        double startup_timeout_s = 60.0; // IMU and initial map completion deadline.
        double scan_timeout_s = 5.0; // No complete scan or stalled processing.
        double tracking_timeout_s = 10.0; // No valid constraints with arriving scans.
        double scan_freshness_s = 1.0; // Distinguish input silence from matching failure.
    };

    explicit LifecycleWatchdog(TimePoint now = Clock::now())
        : LifecycleWatchdog(Config{}, now) {}

    LifecycleWatchdog(const Config &config, TimePoint now)
        : config_(config), started_(now), last_scan_(now), tracking_window_start_(now)
    {
        for (double seconds : {config.startup_timeout_s, config.scan_timeout_s,
                               config.tracking_timeout_s, config.scan_freshness_s})
            if (!std::isfinite(seconds) || seconds <= 0.0)
                throw std::invalid_argument("lifecycle deadlines must be finite positive seconds");
        if (config.scan_freshness_s >= config.scan_timeout_s)
            throw std::invalid_argument("scan freshness must be shorter than scan timeout");
    }

    // Explicit reset starts a new lifecycle. Ordinary progress cannot clear a
    // latched deadline, including a late scan arriving between watchdog polls.
    void reset(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        started_ = last_scan_ = tracking_window_start_ = now;
        initialized_ = false;
        reason_ = nullptr;
    }

    void onScan(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (checkLocked(now)) return;
        // Input silence has its own deadline. A resumed stream gets a fresh
        // matching window, rather than counting its silence as failed matches.
        if (initialized_ && elapsed(last_scan_, now) > config_.scan_freshness_s)
            tracking_window_start_ = now;
        if (now > last_scan_) last_scan_ = now;
        checkLocked(now);
    }

    void onInitialized(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (checkLocked(now) || initialized_) return;
        last_scan_ = tracking_window_start_ = now;
        initialized_ = true;
    }

    void onTracking(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (checkLocked(now) || !initialized_) return;
        if (now > tracking_window_start_) tracking_window_start_ = now;
    }

    // Thread-safe with the worker's progress calls. Returned strings have static
    // lifetime. Polling never needs the LIO mutex, so a blocked worker is visible.
    const char *poll(TimePoint now = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return checkLocked(now);
    }

private:
    static double elapsed(TimePoint from, TimePoint to)
    {
        return std::chrono::duration<double>(to - from).count();
    }

    const char *checkLocked(TimePoint now)
    {
        if (reason_) return reason_;
        if (!initialized_)
        {
            if (elapsed(started_, now) >= config_.startup_timeout_s)
                reason_ = "initialization_timeout";
        }
        else if (elapsed(last_scan_, now) >= config_.scan_timeout_s)
            reason_ = "complete_scan_or_processing_timeout";
        else if (last_scan_ > tracking_window_start_ &&
                 elapsed(last_scan_, now) <= config_.scan_freshness_s &&
                 elapsed(tracking_window_start_, now) >= config_.tracking_timeout_s)
            reason_ = "valid_lidar_constraints_timeout";
        return reason_;
    }

    const Config config_;
    std::mutex mutex_;
    TimePoint started_;
    TimePoint last_scan_;
    TimePoint tracking_window_start_;
    bool initialized_ = false;
    const char *reason_ = nullptr;
};
} // namespace g1_lio
