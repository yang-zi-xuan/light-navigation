#include "point_lio_enhance/motion_recovery.h"
#include <gtest/gtest.h>
#include <limits>

using namespace g1_lio;
namespace
{
MotionSample sample(double time, double position = 0, double velocity = 0)
{
    MotionSample result;
    result.stamp = time;
    result.position.z() = position; // Include vertical motion in both independent checks.
    result.velocity.z() = velocity;
    return result;
}

TEST(MotionRecovery, InstantPeakAboveFourWithHealthyOneSecondMeanIsAccepted)
{
    MotionRecovery recovery;
    recovery.initialize(sample(10));
    for (int i = 1; i <= 20; ++i)
    {
        const double peak = i == 5 ? 9.0 : 0.5;
        EXPECT_TRUE(recovery.observe(sample(10 + i * 0.1, i * 0.05, peak), 100, 500, true));
    }
    EXPECT_STREQ(recovery.stateName(), "Healthy");
    EXPECT_LT(recovery.speed(), 4.0);
}

TEST(MotionRecovery, ConstantHighMeanAndOutAndBackPathAreDetected)
{
    MotionRecovery velocity;
    velocity.initialize(sample(10, 0, 9));
    for (int i = 1; i <= 9; ++i)
        EXPECT_TRUE(velocity.observe(sample(10 + i * 0.1, 0, 9), 100, 500, true));
    EXPECT_FALSE(velocity.observe(sample(11, 0, 9), 100, 500, true));
    for (int i = 1; i <= 3; ++i)
        EXPECT_FALSE(velocity.observe(sample(11 + i * 0.1, 0, 9), 100, 500, true));
    EXPECT_STREQ(velocity.stateName(), "Recovering");

    MotionRecovery path;
    path.initialize(sample(20));
    for (int i = 1; i <= 10; ++i)
    {
        const double position = i <= 5 ? i * 0.7 : (10 - i) * 0.7;
        const bool accepted = path.observe(sample(20 + i * 0.1, position), 100, 500, true);
        EXPECT_EQ(accepted, i < 10);
    }
    EXPECT_NEAR(path.displacementSpeed(), 7.0, 1e-10);
    EXPECT_DOUBLE_EQ(path.speed(), 0.0);
}

TEST(MotionRecovery, FirstSeedIsImmediateAndFailedCandidateWaitsThenCanSucceed)
{
    MotionRecovery recovery;
    const auto anchor = sample(10);
    recovery.initialize(anchor);
    auto invalid = sample(11);
    invalid.velocity.x() = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(recovery.observe(invalid, 100, 500, true));
    ASSERT_TRUE(recovery.retryReady(11));
    recovery.seedPrepared(anchor);
    EXPECT_FALSE(recovery.observe(sample(12.1), 0, 500, false));
    EXPECT_FALSE(recovery.needsSeed());
    EXPECT_FALSE(recovery.observe(sample(12.6), 0, 500, false));
    EXPECT_FALSE(recovery.retryReady(13.59));
    recovery.forceRecovery("repeated_failure_report", 12.9);
    ASSERT_TRUE(recovery.retryReady(13.6));
    recovery.seedPrepared(anchor);
    for (int i = 0; i < 10; ++i)
        EXPECT_FALSE(recovery.observe(sample(13.7 + i * 0.1), 100, 500, true));
    EXPECT_TRUE(recovery.observe(sample(14.7), 100, 500, true));
    EXPECT_STREQ(recovery.stateName(), "Healthy");
    EXPECT_EQ(recovery.recoveryCount(), 2);
}

TEST(MotionRecovery, BriefMatchGapKeepsHistoricalCandidateUntilItCanBeAccepted)
{
    MotionRecovery recovery;
    const auto anchor = sample(10);
    recovery.initialize(anchor);
    recovery.forceRecovery("test_recovery", 11);
    ASSERT_TRUE(recovery.retryReady(11));
    recovery.seedPrepared(anchor);
    for (int i = 1; i <= 10; ++i)
    {
        const bool matched = i != 5;
        EXPECT_FALSE(recovery.observe(sample(11 + i * 0.1), matched ? 100 : 0, 500, matched));
        EXPECT_FALSE(recovery.needsSeed());
    }
    EXPECT_TRUE(recovery.observe(sample(12.1), 100, 500, true));
    EXPECT_STREQ(recovery.stateName(), "Healthy");
    EXPECT_EQ(recovery.recoveryCount(), 1);
}

TEST(MotionRecovery, SustainedMatchLossOrModerateMeanSpeedCannotStaySuspended)
{
    MotionRecovery lost;
    lost.initialize(sample(10));
    for (int i = 1; i <= 5; ++i)
    {
        EXPECT_FALSE(lost.observe(sample(10 + i * 0.1), 0, 500, false));
        EXPECT_FALSE(lost.needsSeed());
    }
    EXPECT_FALSE(lost.observe(sample(10.6), 0, 500, false));
    EXPECT_STREQ(lost.stateName(), "Recovering");
    EXPECT_TRUE(lost.retryReady(10.6));

    MotionRecovery suspect;
    suspect.initialize(sample(20, 0, 7));
    for (int i = 1; i <= 19; ++i)
    {
        EXPECT_EQ(suspect.observe(sample(20 + i * 0.1, 0, 7), 100, 500, true), i < 10);
        EXPECT_FALSE(suspect.needsSeed());
    }
    EXPECT_FALSE(suspect.observe(sample(22, 0, 7), 100, 500, true));
    EXPECT_STREQ(suspect.reason().c_str(), "persistent_suspect_mean_speed");
    EXPECT_TRUE(suspect.retryReady(22));
}

TEST(MotionRecovery, IrregularIntervalsClipWindowAndOppositeVelocitiesDoNotCancel)
{
    MotionWindow window;
    window.append(sample(1, 0, 6), 1);
    window.append(sample(1.3, 1.8, -6), 1);
    window.append(sample(2.2, 7.2, 6), 1);
    EXPECT_NEAR(window.duration(), 1, 1e-12);
    EXPECT_NEAR(window.speed(), 6, 1e-12);
    EXPECT_NEAR(window.pathSpeed(), 6, 1e-12);
}

TEST(MotionRecovery, DuplicateStampAndRemoteCandidateRemainSuppressed)
{
    MotionRecovery recovery;
    recovery.initialize(sample(10));
    ASSERT_TRUE(recovery.observe(sample(10.1), 100, 500, true));
    EXPECT_FALSE(recovery.observe(sample(10.1), 100, 500, true));
    recovery.seedPrepared(sample(10));
    EXPECT_FALSE(recovery.observe(sample(11.2, 100), 100, 500, true));
    EXPECT_NE(recovery.state(), TrackingState::Healthy);
}

TEST(MotionRecovery, SixtySecondTwoDimensionalTrackKeepsRecentContinuityBeforeInitialFallback)
{
    struct Checkpoint
    {
        MotionSample motion;
        bool continuity_qualified;
    };
    MotionRecovery recovery;
    const auto initial = sample(10);
    recovery.initialize(initial);
    std::deque<Checkpoint> history{{initial, false}};
    size_t trusted_count = 1;
    for (int i = 1; i <= 600; ++i)
    {
        const auto walking = sample(10 + i * 0.1, i * 0.1, 1.0);
        ASSERT_TRUE(recovery.observe(walking, 100, 500, true));
        // Sufficient matches, independent tilt and low speed qualify continuity.
        // A persistent 2D translation spectrum never promotes a trusted checkpoint.
        const bool translation_observable = false;
        if (translation_observable) ++trusted_count;
        history.push_back({walking, true});
        while (history.size() > 1 && history.front().motion.stamp < walking.stamp - 5.0)
            history.pop_front();
    }
    ASSERT_EQ(trusted_count, 1u);
    recovery.forceRecovery("fault_after_sixty_seconds", 70.1);
    const auto index = recentContinuityCheckpointIndex(history, 70.0, 70.1, 5.0);
    ASSERT_TRUE(index.has_value());
    const auto frozen = history[*index];
    EXPECT_NEAR(frozen.motion.stamp, 69.5, 1e-10);
    EXPECT_NEAR(frozen.motion.position.z(), 59.5, 1e-10);
    EXPECT_EQ(recoverySeedChoice(0, true, trusted_count, true).source,
              RecoverySeedSource::RecentContinuity);
    EXPECT_EQ(recoverySeedChoice(1, true, trusted_count, true).source, RecoverySeedSource::Trusted);
    EXPECT_EQ(recoverySeedChoice(2, true, trusted_count, true).source, RecoverySeedSource::Initial);
    EXPECT_EQ(recoverySeedChoice(3, true, trusted_count, true).source, RecoverySeedSource::Trusted);

    recovery.seedPrepared(frozen.motion);
    EXPECT_FALSE(recovery.observe(sample(70.2, 160), 100, 500, true));
    EXPECT_EQ(recovery.reason(), "world_anchor_mean_speed_limit");
    // Replacing a failed candidate with initial cannot replace the accepted
    // position at z=60 with the old initial anchor at z=0.
    recovery.seedPrepared(initial);
    EXPECT_FALSE(recovery.observe(sample(71.3, 0), 100, 500, true));
    EXPECT_EQ(recovery.reason(), "world_anchor_mean_speed_limit");
}

TEST(MotionRecovery, ContinuitySelectionRejectsUnqualifiedTooRecentAndExpiredHistory)
{
    struct Checkpoint { MotionSample motion; bool continuity_qualified; };
    const std::deque<Checkpoint> history{{sample(65.0), true}, {sample(67.0), false},
        {sample(69.4), true}, {sample(69.8), true}};
    const auto index = recentContinuityCheckpointIndex(history, 70.0, 70.1, 5.0);
    ASSERT_TRUE(index.has_value());
    EXPECT_EQ(*index, 2u);
    EXPECT_FALSE(recentContinuityCheckpointIndex(history, 70.0, 75.0, 5.0));
    EXPECT_FALSE(recentContinuityCheckpointIndex(history, 70.0,
        std::numeric_limits<double>::quiet_NaN(), 5.0));
    EXPECT_EQ(recoverySeedChoice(0, false, 32, true).source, RecoverySeedSource::Trusted);
    for (size_t attempt = 1; attempt <= 3; ++attempt)
    {
        const auto choice = recoverySeedChoice(attempt, false, 32, true);
        EXPECT_EQ(choice.source, RecoverySeedSource::History);
        EXPECT_LT(choice.history_index, 32u);
    }
    EXPECT_EQ(recoverySeedChoice(4, false, 32, true).source, RecoverySeedSource::Initial);
    EXPECT_EQ(recoverySeedChoice(5, false, 32, true).source, RecoverySeedSource::Trusted);
}
} // namespace
