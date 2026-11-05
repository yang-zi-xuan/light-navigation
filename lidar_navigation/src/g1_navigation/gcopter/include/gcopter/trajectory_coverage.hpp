#ifndef GCOPTER_TRAJECTORY_COVERAGE_HPP
#define GCOPTER_TRAJECTORY_COVERAGE_HPP

#include "gcopter/trajectory.hpp"
#include "gcopter/sdf_map.hpp"

#include <array>
#include <algorithm>

namespace gcopter
{
enum class TrajectoryCoverage { COVERED, OUTSIDE, INVALID, UNRESOLVED };

inline bool validTrajectory(const Trajectory<5, 2> &trajectory)
{
    if (trajectory.getPieceNum() == 0) return false;
    for (const auto &piece : trajectory)
        if (!std::isfinite(piece.getDuration()) || piece.getDuration() <= 0.0 ||
            !piece.getCoeffMat().allFinite()) return false;
    return std::isfinite(trajectory.getTotalDuration());
}

// The same 10 ms geometric projection used by the planner, independent of ROS time.
inline double closestTrajectoryTime(const Trajectory<5, 2> &trajectory,
                                    const Eigen::Vector2d &position)
{
    const double duration = trajectory.getTotalDuration();
    double best_time = duration;
    double best_distance = (trajectory.getPos(duration) - position).squaredNorm();
    for (double time = 0.0; time < duration; time += 0.01)
    {
        const double distance = (trajectory.getPos(time) - position).squaredNorm();
        if (distance < best_distance) { best_distance = distance; best_time = time; }
    }
    return best_time;
}

namespace coverage_detail
{
using Controls = std::array<Eigen::Vector2d, 6>;
inline double binomial(int n, int k)
{
    double value = 1.0;
    for (int i = 1; i <= k; ++i) value *= static_cast<double>(n - i + 1) / i;
    return value;
}

// A quintic lies in its Bernstein control polygon. Subdivision proves coverage
// continuously, including excursions between time samples. Ambiguous near-edge
// polygons fail closed after a bounded number of subdivisions.
inline TrajectoryCoverage coverPolygon(const Controls &controls,
                                        const Eigen::Vector2d &lower,
                                        const Eigen::Vector2d &upper, int depth)
{
    const auto inside = [&](const Eigen::Vector2d &point) {
        return (point.array() >= lower.array()).all() &&
               (point.array() < upper.array()).all();
    };
    bool all_inside = true;
    for (const auto &point : controls)
    {
        if (!point.allFinite()) return TrajectoryCoverage::INVALID;
        all_inside = all_inside && inside(point);
    }
    if (all_inside) return TrajectoryCoverage::COVERED;
    if (!inside(controls.front()) || !inside(controls.back()))
        return TrajectoryCoverage::OUTSIDE;
    if (depth == 0) return TrajectoryCoverage::UNRESOLVED;
    Controls work = controls, left, right;
    left[0] = work[0]; right[5] = work[5];
    for (int level = 1; level <= 5; ++level)
    {
        for (int i = 0; i <= 5 - level; ++i) work[i] = (work[i] + work[i + 1]) * 0.5;
        left[level] = work[0]; right[5 - level] = work[5 - level];
    }
    const auto first = coverPolygon(left, lower, upper, depth - 1);
    return first == TrajectoryCoverage::COVERED ?
        coverPolygon(right, lower, upper, depth - 1) : first;
}
}

// Check only the untraversed curve. Both the optimizer coordinates and the
// published half-cell-shifted world trajectory must lie in the interpolation
// domain. The final row/column is excluded because SDF queries there return 1e10.
inline TrajectoryCoverage remainingTrajectoryCoverage(
    const Trajectory<5, 2> &trajectory, double from_time, const sdf_map::SDFMap &map,
    double world_offset = 0.0)
{
    if (!validTrajectory(trajectory) || !std::isfinite(from_time) ||
        from_time < 0.0 || from_time > trajectory.getTotalDuration() ||
        !map.origin.allFinite() || !std::isfinite(map.scale) || map.scale <= 0.0 ||
        (map.mapSize.array() < 2).any() || !std::isfinite(world_offset))
        return TrajectoryCoverage::INVALID;
    const Eigen::Vector2d lower = map.origin.array() + std::max(0.0, -world_offset) + 1e-9;
    const Eigen::Vector2d upper = map.origin + (map.mapSize.cast<double>().array() - 1.0).matrix() * map.scale -
        Eigen::Vector2d::Constant(std::max(0.0, world_offset) + 1e-9);
    double elapsed = 0.0;
    for (const auto &piece : trajectory)
    {
        const double duration = piece.getDuration();
        if (elapsed + duration < from_time) { elapsed += duration; continue; }
        const double start = std::max(0.0, from_time - elapsed);
        const double span = duration - start;
        coverage_detail::Controls powers, controls;
        for (int k = 0; k <= 5; ++k)
        {
            powers[k].setZero();
            for (int j = k; j <= 5; ++j)
                powers[k] += piece.getCoeffMat().col(5 - j) *
                    coverage_detail::binomial(j, k) * std::pow(start, j - k) * std::pow(span, k);
        }
        for (int i = 0; i <= 5; ++i)
        {
            controls[i].setZero();
            for (int k = 0; k <= i; ++k)
                controls[i] += powers[k] * coverage_detail::binomial(i, k) /
                    coverage_detail::binomial(5, k);
        }
        const auto coverage = coverage_detail::coverPolygon(controls, lower, upper, 12);
        if (coverage != TrajectoryCoverage::COVERED) return coverage;
        elapsed += duration;
    }
    return TrajectoryCoverage::COVERED;
}
} // namespace gcopter
#endif
