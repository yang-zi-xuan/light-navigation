#pragma once

#include <cmath>
#include <cstddef>

namespace g1_navigation
{
// 高度带相对选定的参考 z 表达。参考可为当前雷达位置或显式配置的地面高度。
struct ObstacleHeightBand
{
    double minimum_m;
    double maximum_m;
    int minimum_points;

    bool valid() const
    {
        return std::isfinite(minimum_m) && std::isfinite(maximum_m) &&
               maximum_m > minimum_m && minimum_points >= 1;
    }

    bool contains(double z, double reference_z_m = 0.0) const
    {
        const double height_m = z - reference_z_m;
        return std::isfinite(height_m) && height_m >= minimum_m && height_m <= maximum_m;
    }
};

// 累计一个 XY 栅格内高度带中的占据体素，水平顶面无需同格同时出现地面回波。
class ColumnObstacleEvidence
{
  public:
    explicit ColumnObstacleEvidence(const ObstacleHeightBand &band, double reference_z_m = 0.0)
        : band_(band), reference_z_m_(reference_z_m) {}

    void add(double z)
    {
        if (band_.contains(z, reference_z_m_))
        {
            ++count_;
        }
    }

    bool occupied() const
    {
        return count_ >= static_cast<std::size_t>(band_.minimum_points);
    }

  private:
    const ObstacleHeightBand &band_;
    double reference_z_m_;
    std::size_t count_{0};
};
}  // namespace g1_navigation
