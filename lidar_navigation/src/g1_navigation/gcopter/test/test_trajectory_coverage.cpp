#include <gtest/gtest.h>
#include "gcopter/trajectory_coverage.hpp"
#include "gcopter/gcopter.hpp"

namespace
{
sdf_map::SDFMap map()
{
    sdf_map::SDFMap grid(Eigen::Vector2i(100, 100), Eigen::Vector2d::Zero(), 0.1);
    std::fill(grid.sdf.begin(), grid.sdf.end(), 10.0);
    return grid;
}

Trajectory<5, 2> line(double start, double end)
{
    Piece<5, 2>::CoefficientMat coefficients = Piece<5, 2>::CoefficientMat::Zero();
    coefficients(0, 4) = end - start;
    coefficients(0, 5) = start;
    coefficients(1, 5) = 2.0;
    return Trajectory<5, 2>({1.0}, {coefficients});
}
}

TEST(TrajectoryCoverage, RollingWindowRetainsCoveredWorldCurve)
{
    auto grid = map();
    const auto trajectory = line(2.0, 8.0);
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage(trajectory, 0.25, grid, 0.05),
              gcopter::TrajectoryCoverage::COVERED);
    grid.origin.x() = 1.0;
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage(trajectory, 0.25, grid, 0.05),
              gcopter::TrajectoryCoverage::COVERED);
}

TEST(TrajectoryCoverage, TraversedOutsidePrefixDoesNotInvalidateRemainingCurve)
{
    const auto trajectory = line(-2.0, 4.0);
    auto grid = map();
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage(trajectory, 0.0, grid),
              gcopter::TrajectoryCoverage::OUTSIDE);
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage(trajectory, 0.5, grid),
              gcopter::TrajectoryCoverage::COVERED);
    const double projection = gcopter::closestTrajectoryTime(trajectory, Eigen::Vector2d(1, 2));
    EXPECT_NEAR(projection, 0.5, 0.011);
}

TEST(TrajectoryCoverage, DetectsBetweenEndpointExcursionAndInterpolationBoundary)
{
    auto grid = map();
    Piece<5, 2>::CoefficientMat coefficients = Piece<5, 2>::CoefficientMat::Zero();
    // x=2+40*t*(1-t): endpoints are inside, midpoint is outside.
    coefficients(0, 3) = -40; coefficients(0, 4) = 40;
    coefficients(0, 5) = 2; coefficients(1, 5) = 2;
    const Trajectory<5, 2> curve({1.0}, {coefficients});
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage(curve, 0, grid),
              gcopter::TrajectoryCoverage::OUTSIDE);
    EXPECT_NE(gcopter::remainingTrajectoryCoverage(line(2, 9.9), 0, grid),
              gcopter::TrajectoryCoverage::COVERED);
    EXPECT_NE(gcopter::remainingTrajectoryCoverage(line(2, 9.86), 0, grid, 0.05),
              gcopter::TrajectoryCoverage::COVERED);
}

TEST(TrajectoryCoverage, EmptyNonfiniteAndInvalidTimesAreRejected)
{
    auto grid = map();
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage({}, 0, grid), gcopter::TrajectoryCoverage::INVALID);
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage(line(2, 3), -1, grid), gcopter::TrajectoryCoverage::INVALID);
    EXPECT_EQ(gcopter::remainingTrajectoryCoverage(line(2, 3), 2, grid), gcopter::TrajectoryCoverage::INVALID);
    auto invalid = line(2, std::numeric_limits<double>::quiet_NaN());
    EXPECT_FALSE(gcopter::validTrajectory(invalid));
}

TEST(TrajectoryCandidate, SolverFailureDoesNotWriteAcceptedTrajectory)
{
    gcopter::GCOPTER_PolytopeSFC optimizer;
    FlatTrajData seed;
    seed.start_state.setZero(); seed.final_state.setZero();
    seed.start_state.col(0) = Eigen::Vector2d(2, 2);
    seed.final_state.col(0) = Eigen::Vector2d(4, 2);
    seed.UnOccupied_traj_pts.emplace_back(3, 2, 0, 1);
    seed.UnOccupied_times = Eigen::Vector2d(1, 1);
    Eigen::Vector3d bounds(1, 2, 0.3);
    Eigen::Matrix<double, 5, 1> weights; weights << 1, 1, 1, 1, 0;
    ASSERT_TRUE(optimizer.setup(1, seed, std::make_shared<sdf_map::SDFMap>(map()),
                               0.05, 4, bounds, weights));
    auto accepted = line(2, 4), pre = line(2, 4);
    const auto before = accepted.getPos(0.5);
    lbfgs::lbfgs_parameter_t parameters; parameters.mem_size = 0;
    bool succeeded = true;
    optimizer.optimize(pre, accepted, parameters, true, &succeeded);
    EXPECT_FALSE(succeeded);
    ASSERT_EQ(accepted.getPieceNum(), 1);
    EXPECT_TRUE(accepted.getPos(0.5).isApprox(before));
    // A post-stage error also preserves the supplied accepted output.
    succeeded = true;
    optimizer.optimize(pre, accepted, parameters, false, &succeeded);
    EXPECT_FALSE(succeeded);
    EXPECT_TRUE(accepted.getPos(0.5).isApprox(before));
    parameters.mem_size = 8;
    parameters.g_epsilon = 1e9; // Exercise the solver's normal convergence exit.
    Trajectory<5, 2> candidate_pre, candidate;
    optimizer.optimize(candidate_pre, candidate, parameters, true, &succeeded);
    ASSERT_TRUE(succeeded);
    EXPECT_TRUE(gcopter::validTrajectory(candidate));
    EXPECT_TRUE(gcopter::validTrajectory(candidate_pre));
    seed.UnOccupied_times(0) = 0.0;
    EXPECT_FALSE(optimizer.setup(1, seed, std::make_shared<sdf_map::SDFMap>(map()),
                                0.05, 4, bounds, weights));
    EXPECT_TRUE(accepted.getPos(0.5).isApprox(before));
}
