#include "point_lio_enhance/lifecycle_watchdog.h"

#include <gtest/gtest.h>
#include <limits>
#include <thread>

namespace
{
using Watchdog = g1_lio::LifecycleWatchdog;
using namespace std::chrono_literals;
const auto origin = Watchdog::TimePoint{};
const Watchdog::Config legacy_deadlines{60.0, 35.0, 30.0, 5.0};

TEST(LifecycleWatchdog, StartupDeadlineDoesNotDependOnIncomingScans)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onScan(origin + 59s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 59999ms));
    EXPECT_STREQ("initialization_timeout", watchdog.poll(origin + 60s));
    watchdog.onInitialized(origin + 61s);
    EXPECT_STREQ("initialization_timeout", watchdog.poll(origin + 61s));
}

TEST(LifecycleWatchdog, LateInitializationCannotBypassAnUnpolledDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin + 60s);
    EXPECT_STREQ("initialization_timeout", watchdog.poll(origin + 60s));
}

TEST(LifecycleWatchdog, InitializationStartsRuntimeDeadlines)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin + 50s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 84s));
    EXPECT_STREQ("complete_scan_or_processing_timeout", watchdog.poll(origin + 85s));
}

TEST(LifecycleWatchdog, MissingInputUsesScanDeadlineInsteadOfMatchingDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    watchdog.onScan(origin + 1s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 30s));
    EXPECT_EQ(nullptr, watchdog.poll(origin + 35999ms));
    EXPECT_STREQ("complete_scan_or_processing_timeout", watchdog.poll(origin + 36s));
}

TEST(LifecycleWatchdog, ContinuingUnmatchedScansReachMatchingDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    for (int seconds = 1; seconds < 30; ++seconds)
    {
        watchdog.onScan(origin + std::chrono::seconds(seconds));
        EXPECT_EQ(nullptr, watchdog.poll(origin + std::chrono::seconds(seconds)));
    }
    watchdog.onScan(origin + 30s);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 30s));
}

TEST(LifecycleWatchdog, HealthyTrackingClearsTheInvalidWindow)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    watchdog.onScan(origin + 29s);
    watchdog.onTracking(origin + 29s);
    watchdog.onScan(origin + 58s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 58s));
    watchdog.onTracking(origin + 58s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 60s));
}

TEST(LifecycleWatchdog, LateScanCannotBypassAnUnpolledStallDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    watchdog.onScan(origin + 35s);
    watchdog.onTracking(origin + 35s);
    EXPECT_STREQ("complete_scan_or_processing_timeout", watchdog.poll(origin + 35s));
}

TEST(LifecycleWatchdog, LateMatchCannotBypassAnUnpolledMatchingDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    for (int seconds = 1; seconds < 30; ++seconds)
        watchdog.onScan(origin + std::chrono::seconds(seconds));
    watchdog.onTracking(origin + 30s);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 30s));
}

TEST(LifecycleWatchdog, ResumedInputCanProduceAHealthyFirstFrameBeforeScanDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    watchdog.onScan(origin + 31s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 31s));
    watchdog.onTracking(origin + 31001ms);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 32s));
}

TEST(LifecycleWatchdog, ResumedUnmatchedInputHasOneCompleteMatchingWindow)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    for (int seconds = 31; seconds < 61; ++seconds)
    {
        watchdog.onScan(origin + std::chrono::seconds(seconds));
        EXPECT_EQ(nullptr, watchdog.poll(origin + std::chrono::seconds(seconds)));
    }
    watchdog.onScan(origin + 61s);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 61s));
}

TEST(LifecycleWatchdog, FreshnessBoundaryDoesNotExtendContinuousMatchingFailure)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    for (int seconds = 5; seconds < 30; seconds += 5)
        watchdog.onScan(origin + std::chrono::seconds(seconds));
    watchdog.onScan(origin + 30s);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 30s));
}

TEST(LifecycleWatchdog, RepeatedInitializationDoesNotExtendRuntimeDeadlines)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    watchdog.onInitialized(origin + 20s);
    EXPECT_STREQ("complete_scan_or_processing_timeout", watchdog.poll(origin + 35s));
}

TEST(LifecycleWatchdog, ExplicitResetBeginsANewStartupWindow)
{
    Watchdog watchdog(legacy_deadlines, origin);
    EXPECT_STREQ("initialization_timeout", watchdog.poll(origin + 60s));
    watchdog.reset(origin + 100s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 159s));
    watchdog.onInitialized(origin + 159s);
    watchdog.onScan(origin + 160s);
    watchdog.onTracking(origin + 160s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 161s));
}

TEST(LifecycleWatchdog, ConfigurationsRequireFinitePositiveDurations)
{
    Watchdog::Config config;
    config.startup_timeout_s = 0;
    EXPECT_THROW(Watchdog watchdog(config, origin), std::invalid_argument);
    config.startup_timeout_s = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(Watchdog watchdog(config, origin), std::invalid_argument);
    config.startup_timeout_s = 0.5;
    config.scan_freshness_s = config.scan_timeout_s;
    EXPECT_THROW(Watchdog watchdog(config, origin), std::invalid_argument);
}

TEST(LifecycleWatchdog, ConcurrentPollingAndHealthyProgressRemainConsistent)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    std::thread observer([&watchdog]() {
        for (int count = 0; count < 10000; ++count)
            EXPECT_EQ(nullptr, watchdog.poll(origin + 1s));
    });
    for (int count = 0; count < 10000; ++count)
    {
        watchdog.onScan(origin + 1s);
        watchdog.onTracking(origin + 1s);
    }
    observer.join();
    EXPECT_EQ(nullptr, watchdog.poll(origin + 1s));
}

TEST(LifecycleWatchdog, DefaultScanDeadlineIsFiveSeconds)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 4999ms));
    EXPECT_STREQ("complete_scan_or_processing_timeout", watchdog.poll(origin + 5s));
}

TEST(LifecycleWatchdog, DefaultMatchingDeadlineIsTenSeconds)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int tick = 1; tick < 100; ++tick)
    {
        watchdog.onScan(origin + tick * 100ms);
        EXPECT_EQ(nullptr, watchdog.poll(origin + tick * 100ms));
    }
    watchdog.onScan(origin + 10s);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 10s));
}

TEST(LifecycleWatchdog, DefaultDeadlinesAcceptNormalShortInputGaps)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int seconds = 1; seconds < 20; ++seconds)
    {
        watchdog.onScan(origin + std::chrono::seconds(seconds));
        watchdog.onTracking(origin + std::chrono::seconds(seconds) + 1ms);
        EXPECT_EQ(nullptr, watchdog.poll(origin + std::chrono::seconds(seconds) + 900ms));
    }
}

TEST(LifecycleWatchdog, DefaultFreshnessRestartsMatchingWindowAfterInputPause)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int seconds = 1; seconds <= 9; ++seconds)
        watchdog.onScan(origin + std::chrono::seconds(seconds));
    // No scan for two seconds, shorter than the five-second silence deadline.
    EXPECT_EQ(nullptr, watchdog.poll(origin + 11s));
    watchdog.onScan(origin + 11s);
    watchdog.onTracking(origin + 11001ms);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 12s));
}
} // namespace
