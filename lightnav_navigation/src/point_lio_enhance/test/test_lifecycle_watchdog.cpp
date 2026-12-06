#include "point_lio_enhance/lifecycle_watchdog.h"

#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <limits>
#include <thread>

namespace
{
using Watchdog = g1_lio::LifecycleWatchdog;
using namespace std::chrono_literals;
const auto origin = Watchdog::TimePoint{};
const Watchdog::Config legacy_deadlines{60.0, 35.0, 30.0, 5.0};
const std::array<double, 3> zero{{0, 0, 0}};

Watchdog::TimePoint at(double seconds)
{
    return origin + std::chrono::duration_cast<Watchdog::Clock::duration>(
        std::chrono::duration<double>(seconds));
}

void progress(Watchdog &watchdog, double seconds)
{
    watchdog.onScan(at(seconds));
    watchdog.onTracking(at(seconds));
}

// Keep input/matching healthy so a state failure cannot be confused with a
// missing-input or matching deadline. Source and monotonic time stay separate.
void state(Watchdog &watchdog, double seconds, const std::array<double, 3> &position = zero,
           const std::array<double, 3> &velocity = zero)
{
    progress(watchdog, seconds);
    watchdog.onState(100.0 + seconds, position, velocity, true, at(seconds));
}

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
    EXPECT_EQ(nullptr, watchdog.poll(origin + 79999ms));
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 80s));
}

TEST(LifecycleWatchdog, MissingInputDoesNotSuspendTheIndependentMatchingDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    watchdog.onScan(origin + 1s);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 29999ms));
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 30s));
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
    watchdog.onTracking(origin + 29s);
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

TEST(LifecycleWatchdog, ResumedInputCannotForgiveAnUnpolledMatchingDeadline)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    watchdog.onScan(origin + 31s);
    watchdog.onTracking(origin + 31001ms);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 32s));
}

TEST(LifecycleWatchdog, RepeatedInputGapsCannotExtendTheMatchingWindow)
{
    Watchdog watchdog(legacy_deadlines, origin);
    watchdog.onInitialized(origin);
    for (int seconds = 6; seconds < 30; seconds += 6)
    {
        watchdog.onScan(origin + std::chrono::seconds(seconds));
        EXPECT_EQ(nullptr, watchdog.poll(origin + std::chrono::seconds(seconds)));
    }
    watchdog.onScan(origin + 30s);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 30s));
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
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 30s));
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

TEST(LifecycleWatchdog, DefaultScanDeadlineIsTwoSeconds)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    EXPECT_EQ(nullptr, watchdog.poll(origin + 1999ms));
    EXPECT_STREQ("complete_scan_or_processing_timeout", watchdog.poll(origin + 2s));
}

TEST(LifecycleWatchdog, DefaultMatchingDeadlineIsTwoSeconds)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int tick = 1; tick < 20; ++tick)
    {
        watchdog.onScan(origin + tick * 100ms);
        EXPECT_EQ(nullptr, watchdog.poll(origin + tick * 100ms));
    }
    watchdog.onScan(origin + 2s);
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(origin + 2s));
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

TEST(LifecycleWatchdog, DefaultFreshnessCannotRestartMatchingWindowAfterInputPause)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    watchdog.onScan(at(1.1));
    EXPECT_EQ(nullptr, watchdog.poll(at(1.999)));
    watchdog.onScan(at(2.1));
    watchdog.onTracking(at(2.101));
    EXPECT_STREQ("valid_lidar_constraints_timeout", watchdog.poll(at(2.2)));
}

TEST(LifecycleWatchdog, StateMonitoringStartsOnlyAfterTheFirstState)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int second = 0; second < 20; ++second)
    {
        progress(watchdog, second);
        EXPECT_EQ(nullptr, watchdog.poll(at(second + 0.9)));
    }
}

TEST(LifecycleWatchdog, MeanSpeedBelowThreePassesAndExactlyThreeTriggers)
{
    for (double speed : {2.999, 3.0})
    {
        Watchdog watchdog(origin);
        watchdog.onInitialized(origin);
        for (int i = 0; i <= 8; ++i)
            state(watchdog, i * 0.125, zero, {{speed, 0, 0}});
        EXPECT_NEAR(speed, watchdog.evidence().mean_speed_m_s, 1e-9);
        if (speed < 3.0) EXPECT_EQ(nullptr, watchdog.poll(at(1.0)));
        else EXPECT_STREQ("mean_speed_exceeded", watchdog.poll(at(1.0)));
    }
}

TEST(LifecycleWatchdog, ShortSpeedSpikeDoesNotReplaceTheOneSecondMean)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.25, zero, {{10, 0, 0}});
    state(watchdog, 0.5);
    state(watchdog, 0.75);
    state(watchdog, 1);
    EXPECT_EQ(nullptr, watchdog.poll(at(1)));
    EXPECT_NEAR(2.5, watchdog.evidence().mean_speed_m_s, 1e-9);
}

TEST(LifecycleWatchdog, IncompleteWindowDoesNotTriggerMeanSpeed)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int i = 0; i <= 7; ++i)
        state(watchdog, i * 0.125, zero, {{7, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(0.999)));
    EXPECT_FALSE(watchdog.evidence().window_covered);
    state(watchdog, 1, zero, {{7, 0, 0}});
    EXPECT_STREQ("mean_speed_exceeded", watchdog.poll(at(1)));
}

TEST(LifecycleWatchdog, IrregularSamplingInterpolatesTheSlidingWindowBoundary)
{
    Watchdog::Config config;
    config.max_mean_speed_m_s = 6.0; // Isolate interpolation from the new 3 m/s production limit.
    Watchdog watchdog(config, origin);
    watchdog.onInitialized(origin);
    for (double t : {0.0, 0.25, 0.625, 1.0, 1.375})
        state(watchdog, t, {{2*t + t*t, 0, 0}}, {{2 + 2*t, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(1.375)));
    EXPECT_TRUE(watchdog.evidence().window_covered);
    EXPECT_NEAR(3.75, watchdog.evidence().mean_speed_m_s, 1e-9);
    // Position is interpolated on the observed chord crossing t=0.375.
    EXPECT_NEAR(3.71875, watchdog.evidence().path_speed_m_s, 1e-9);
    EXPECT_NEAR(101.375, watchdog.evidence().source_stamp_s, 1e-12);
}

TEST(LifecycleWatchdog, TurningCannotCancelSpeedMagnitude)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int i = 0; i <= 8; ++i)
        state(watchdog, i * 0.125, zero, {{i % 2 ? -7.0 : 7.0, 0, 0}});
    EXPECT_STREQ("mean_speed_exceeded", watchdog.poll(at(1)));
    EXPECT_NEAR(7, watchdog.evidence().mean_speed_m_s, 1e-9);
}

TEST(LifecycleWatchdog, PositionJumpAtThresholdTriggersWithoutAFullWindow)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.25, {{2, 0, 0}});
    EXPECT_STREQ("position_jump", watchdog.poll(at(0.25)));
}

TEST(LifecycleWatchdog, PositionJumpBelowThresholdPasses)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.125, {{1.999, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(0.125)));
}

TEST(LifecycleWatchdog, PositionJumpUsesAllThreeAxes)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.125, {{0, 0, 2.1}});
    EXPECT_STREQ("position_jump", watchdog.poll(at(0.125)));
}

TEST(LifecycleWatchdog, LongerPositionIntervalUsesWindowInsteadOfJumpGate)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.375, {{3, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(0.375)));
}

TEST(LifecycleWatchdog, PositionPathAtSixTriggersEvenWhenVelocityIsZero)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (int i = 0; i <= 8; ++i)
        state(watchdog, i * 0.125, {{6 * i * 0.125, 0, 0}});
    EXPECT_STREQ("path_speed_exceeded", watchdog.poll(at(1)));
    EXPECT_NEAR(0, watchdog.evidence().mean_speed_m_s, 1e-12);
    EXPECT_NEAR(6, watchdog.evidence().path_speed_m_s, 1e-9);
}

TEST(LifecycleWatchdog, OppositePositionStepsStillAccumulatePathLength)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    for (int i = 1; i <= 8; ++i)
        state(watchdog, i * 0.125, {{i % 2 ? 0.5 : -0.5, 0, 0}});
    EXPECT_STREQ("path_speed_exceeded", watchdog.poll(at(1)));
    EXPECT_NEAR(7.5, watchdog.evidence().path_speed_m_s, 1e-9);
}

TEST(LifecycleWatchdog, StateOutputDeadlineUsesMonotonicTime)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    progress(watchdog, 1.9);
    EXPECT_EQ(nullptr, watchdog.poll(at(1.999)));
    EXPECT_STREQ("state_output_timeout", watchdog.poll(at(2)));
}

TEST(LifecycleWatchdog, DuplicateSourceStampsCannotRefreshStateHeartbeat)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    for (double t : {0.5, 1.0, 1.5})
    {
        progress(watchdog, t);
        watchdog.onState(100, zero, zero, true, at(t));
    }
    EXPECT_EQ(nullptr, watchdog.poll(at(1.999)));
    EXPECT_STREQ("state_output_timeout", watchdog.poll(at(2)));
}

TEST(LifecycleWatchdog, RegressedSourceStampTriggersImmediately)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    watchdog.onState(99, zero, zero, true, at(0.125));
    EXPECT_STREQ("source_time_regressed", watchdog.poll(at(0.125)));
}

TEST(LifecycleWatchdog, GapsInvalidateTheWindowWithoutForgivingItsDeadline)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    for (double t : {0.75, 1.5, 2.25}) state(watchdog, t);
    EXPECT_FALSE(watchdog.evidence().window_covered);
    EXPECT_EQ(nullptr, watchdog.poll(at(2.999)));
    EXPECT_STREQ("state_window_timeout", watchdog.poll(at(3)));
}

TEST(LifecycleWatchdog, LastCompleteWindowDeadlineSurvivesLaterGaps)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (double t : {0.0, 0.25, 0.5, 0.75, 1.0}) state(watchdog, t);
    ASSERT_TRUE(watchdog.evidence().window_covered);
    for (double t : {1.75, 2.5, 3.25}) state(watchdog, t);
    EXPECT_FALSE(watchdog.evidence().window_covered);
    EXPECT_EQ(nullptr, watchdog.poll(at(3.999)));
    EXPECT_STREQ("state_window_timeout", watchdog.poll(at(4)));
}

TEST(LifecycleWatchdog, AGapRequiresANewFullWindowBeforeSpeedChecks)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.25);
    for (double t : {1.0, 1.25, 1.5, 1.75}) state(watchdog, t);
    EXPECT_FALSE(watchdog.evidence().window_covered);
    state(watchdog, 2.0);
    EXPECT_TRUE(watchdog.evidence().window_covered);
    EXPECT_EQ(nullptr, watchdog.poll(at(2)));
}

TEST(LifecycleWatchdog, MaximumAllowedSampleGapStillCoversAWindow)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    for (double t : {0.0, 0.5, 1.0}) state(watchdog, t, zero, {{1, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(1)));
    EXPECT_TRUE(watchdog.evidence().window_covered);
    EXPECT_NEAR(1, watchdog.evidence().mean_speed_m_s, 1e-12);
}

TEST(LifecycleWatchdog, InvalidStateComponentsTriggerWithoutWaitingForAWindow)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (double invalid : {nan, inf, -inf})
    {
        for (int axis = 0; axis < 3; ++axis)
        {
            Watchdog position_watchdog(origin);
            position_watchdog.onInitialized(origin);
            auto position = zero;
            position[axis] = invalid;
            position_watchdog.onState(100, position, zero, true, origin);
            EXPECT_STREQ("non_finite_state", position_watchdog.poll(origin));
            Watchdog velocity_watchdog(origin);
            velocity_watchdog.onInitialized(origin);
            auto velocity = zero;
            velocity[axis] = invalid;
            velocity_watchdog.onState(100, zero, velocity, true, origin);
            EXPECT_STREQ("non_finite_state", velocity_watchdog.poll(origin));
        }
        Watchdog stamp_watchdog(origin);
        stamp_watchdog.onInitialized(origin);
        stamp_watchdog.onState(invalid, zero, zero, true, origin);
        EXPECT_STREQ("non_finite_state", stamp_watchdog.poll(origin));
    }
}

TEST(LifecycleWatchdog, CallerCanReportAnInvalidOrientationOrOtherState)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    watchdog.onState(100, zero, zero, false, origin);
    EXPECT_STREQ("non_finite_state", watchdog.poll(origin));
}

TEST(LifecycleWatchdog, FaultRemainsLatchedUntilExplicitReset)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.125, {{3, 0, 0}});
    ASSERT_STREQ("position_jump", watchdog.poll(at(0.125)));
    state(watchdog, 0.25);
    watchdog.onInitialized(at(0.25));
    EXPECT_STREQ("position_jump", watchdog.poll(at(0.25)));
    watchdog.reset(at(0.5));
    EXPECT_FALSE(watchdog.evidence().window_covered);
    EXPECT_DOUBLE_EQ(0, watchdog.evidence().source_stamp_s);
    watchdog.onInitialized(at(0.5));
    // A smaller source epoch is valid after reset because old samples are gone.
    for (int i = 0; i <= 8; ++i)
    {
        const double t = 0.5 + i * 0.125;
        progress(watchdog, t);
        watchdog.onState(10 + i * 0.125, zero, {{1, 0, 0}}, true, at(t));
    }
    EXPECT_EQ(nullptr, watchdog.poll(at(1.5)));
    EXPECT_TRUE(watchdog.evidence().window_covered);
    EXPECT_NEAR(1, watchdog.evidence().mean_speed_m_s, 1e-12);
}

TEST(LifecycleWatchdog, StateThresholdConfigurationRejectsInvalidValuesAndRelations)
{
    const std::array<double Watchdog::Config::*, 7> members{{
        &Watchdog::Config::speed_window_s, &Watchdog::Config::max_mean_speed_m_s,
        &Watchdog::Config::max_state_gap_s, &Watchdog::Config::state_timeout_s,
        &Watchdog::Config::window_timeout_s, &Watchdog::Config::max_position_jump_m,
        &Watchdog::Config::position_jump_max_dt_s}};
    for (auto member : members)
        for (double value : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                             std::numeric_limits<double>::quiet_NaN()})
        {
            Watchdog::Config config;
            config.*member = value;
            EXPECT_THROW(Watchdog watchdog(config, origin), std::invalid_argument);
        }
    Watchdog::Config config;
    config.max_state_gap_s = config.speed_window_s;
    EXPECT_THROW(Watchdog watchdog(config, origin), std::invalid_argument);
    config = Watchdog::Config{};
    config.window_timeout_s = config.speed_window_s;
    EXPECT_THROW(Watchdog watchdog(config, origin), std::invalid_argument);
}

TEST(LifecycleWatchdog, PositionJumpAcrossASampleGapCannotDisappearWithTheOldWindow)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.75, {{100, 0, 0}});
    EXPECT_STREQ("position_jump", watchdog.poll(at(0.75)));
    // Later healthy samples must not clear the already detected jump.
    state(watchdog, 1.0, {{100, 0, 0}});
    EXPECT_STREQ("position_jump", watchdog.poll(at(1.0)));
}

TEST(LifecycleWatchdog, PlausibleDisplacementAcrossASampleGapStartsANewWindow)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    state(watchdog, 0.75, {{4, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(0.75)));
    EXPECT_FALSE(watchdog.evidence().window_covered);
    for (double t : {1.0, 1.25, 1.5, 1.75}) state(watchdog, t, {{4, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(1.75)));
    EXPECT_TRUE(watchdog.evidence().window_covered);
    EXPECT_NEAR(0, watchdog.evidence().path_speed_m_s, 1e-12);
}

TEST(LifecycleWatchdog, ConcurrentStateUpdatesPollingAndEvidenceRemainConsistent)
{
    Watchdog watchdog(origin);
    watchdog.onInitialized(origin);
    state(watchdog, 0);
    std::thread observer([&watchdog]() {
        for (int count = 0; count < 10000; ++count)
        {
            EXPECT_EQ(nullptr, watchdog.poll(at(0.5)));
            const auto evidence = watchdog.evidence();
            EXPECT_TRUE(std::isfinite(evidence.mean_speed_m_s));
            EXPECT_TRUE(std::isfinite(evidence.path_speed_m_s));
        }
    });
    for (int i = 1; i <= 1000; ++i)
        state(watchdog, i * 0.0004, zero, {{1, 0, 0}});
    observer.join();
    EXPECT_EQ(nullptr, watchdog.poll(at(0.5)));
}
} // namespace

TEST(LifecycleWatchdog, DefaultStartupDeadlineIsTwentySeconds)
{
    Watchdog watchdog(origin);
    for (int second = 1; second < 20; ++second) watchdog.onScan(at(second));
    EXPECT_EQ(nullptr, watchdog.poll(at(19.999)));
    EXPECT_STREQ("initialization_timeout", watchdog.poll(at(20.0)));
}

TEST(LifecycleWatchdog, PositionPathBelowThreePassesAndExactlyThreeTriggers)
{
    for (double speed : {2.999, 3.0})
    {
        Watchdog watchdog(origin);
        watchdog.onInitialized(origin);
        for (int i = 0; i <= 8; ++i) state(watchdog, i * .125, {{speed * i * .125, 0, 0}});
        if (speed < 3.0) EXPECT_EQ(nullptr, watchdog.poll(at(1.0)));
        else EXPECT_STREQ("path_speed_exceeded", watchdog.poll(at(1.0)));
    }
}

TEST(LifecycleWatchdog, ConfiguredWindowDeadlineToleratesSlowStartupStates)
{
    // lifecycle_restart.yaml uses 10 s so startup congestion does not restart the stack.
    Watchdog::Config config;
    config.window_timeout_s = 10.0;
    Watchdog watchdog(config, origin);
    watchdog.onInitialized(origin);
    // States 0.75 s apart exceed the 0.5 s interpolation gap, so no window ever forms.
    for (double t = 0; t <= 9.0; t += 0.75) state(watchdog, t);
    EXPECT_FALSE(watchdog.evidence().window_covered);
    EXPECT_EQ(nullptr, watchdog.poll(at(9.999)));
    EXPECT_STREQ("state_window_timeout", watchdog.poll(at(10)));
}

TEST(LifecycleWatchdog, SlowStartupRecoversOnceAFullWindowForms)
{
    Watchdog::Config config;
    config.window_timeout_s = 10.0;
    Watchdog watchdog(config, origin);
    watchdog.onInitialized(origin);
    for (double t = 0; t < 4.5; t += 0.75) state(watchdog, t);
    for (double t = 4.5; t <= 6.0; t += 0.125) state(watchdog, t);
    ASSERT_TRUE(watchdog.evidence().window_covered);
    EXPECT_EQ(nullptr, watchdog.poll(at(7.5)));
}

TEST(LifecycleWatchdog, GenuineFaultsStillTriggerWithTheRelaxedWindowDeadline)
{
    Watchdog::Config config;
    config.window_timeout_s = 10.0;
    Watchdog watchdog(config, origin);
    watchdog.onInitialized(origin);
    for (int i = 0; i <= 8; ++i) state(watchdog, i * .125, zero, {{3.5, 0, 0}});
    EXPECT_STREQ("mean_speed_exceeded", watchdog.poll(at(1.0)));
}

TEST(LifecycleWatchdog, RelaxedProductionProfileToleratesTransientCongestionAndKeepsDivergenceGuards)
{
    Watchdog::Config config;
    config.startup_timeout_s = 30.0;
    config.scan_timeout_s = 8.0;
    config.tracking_timeout_s = 8.0;
    config.scan_freshness_s = 2.0;
    config.speed_window_s = 3.0;
    config.max_mean_speed_m_s = 3.0;
    config.max_state_gap_s = 2.0;
    config.state_timeout_s = 8.0;
    config.window_timeout_s = 20.0;
    config.max_position_jump_m = 2.0;
    config.position_jump_max_dt_s = 0.25;

    Watchdog watchdog(config, origin);
    watchdog.onInitialized(origin);

    // 1.5 s slow scans (< max_state_gap_s=2.0) still form a valid 3.0 s window without false restart.
    for (double t : {0.0, 1.5, 3.0, 4.5})
        state(watchdog, t, zero, {{0.5, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(4.5)));
    EXPECT_TRUE(watchdog.evidence().window_covered);

    // A 5 s CPU/sensor stall (< 8 s timeout) does not falsely restart localization.
    EXPECT_EQ(nullptr, watchdog.poll(at(9.5)));
    state(watchdog, 10.0, zero, {{0.2, 0, 0}});
    EXPECT_EQ(nullptr, watchdog.poll(at(10.0)));

    // Genuine 3.5 m/s velocity divergence over the 3 s window still triggers promptly.
    for (int i = 1; i <= 12; ++i)
        state(watchdog, 10.0 + i * 0.25, zero, {{3.5, 0, 0}});
    EXPECT_STREQ("mean_speed_exceeded", watchdog.poll(at(13.0)));
}
