#include "height_projection.hpp"
#include <iostream>
#include <limits>

int main()
{
    const g1_navigation::ObstacleHeightBand band{0.10, 1.8, 1};
    if (!band.valid()) return 1;
    g1_navigation::ColumnObstacleEvidence floor(band);
    for (const double height : {-0.02, 0.0, 0.02, 0.07}) floor.add(height);
    if (floor.occupied()) return 2;
    g1_navigation::ColumnObstacleEvidence table(band);
    table.add(0.75);
    if (!table.occupied()) return 3;
    g1_navigation::ColumnObstacleEvidence room(band);
    for (const double height : {0.0, 0.025, 2.3, 2.5}) room.add(height);
    if (room.occupied()) return 4;
    room.add(1.0);
    if (!room.occupied()) return 5;
    g1_navigation::ColumnObstacleEvidence invalid(band);
    invalid.add(std::numeric_limits<double>::quiet_NaN());
    invalid.add(std::numeric_limits<double>::infinity());
    if (invalid.occupied()) return 6;
    const g1_navigation::ObstacleHeightBand two_points{0.10, 1.8, 2};
    g1_navigation::ColumnObstacleEvidence sparse(two_points);
    sparse.add(0.8);
    if (sparse.occupied()) return 7;
    sparse.add(0.9);
    if (!sparse.occupied()) return 8;
    if (g1_navigation::ObstacleHeightBand{1.8, 0.1, 1}.valid()) return 9;
    if (g1_navigation::ObstacleHeightBand{0.1, 1.8, 0}.valid()) return 10;

    // 重力启动时 map z=0 是雷达原点，窗口随雷达升降，不把原点当作地面。
    const g1_navigation::ObstacleHeightBand relative{-0.5, 0.5, 1};
    if (!relative.valid()) return 11;
    g1_navigation::ColumnObstacleEvidence near_lying_sensor(relative, 0.0);
    near_lying_sensor.add(0.2);
    if (!near_lying_sensor.occupied()) return 12;
    g1_navigation::ColumnObstacleEvidence above_lying_sensor(relative, 0.0);
    above_lying_sensor.add(2.3);
    if (above_lying_sensor.occupied()) return 13;
    g1_navigation::ColumnObstacleEvidence near_raised_sensor(relative, 1.0);
    near_raised_sensor.add(1.2);
    if (!near_raised_sensor.occupied()) return 14;
    if (relative.contains(0.2, 1.0)) return 15;
    // 近距离地面若处在窗口内，同样被投影为占据；此投影不承担地面分类。
    if (!relative.contains(-0.1, 0.0)) return 16;
    // 显式地面坐标可为负，不改变窗口自身以米表达的高度契约。
    if (!band.contains(-0.45, -1.2)) return 17;
    if (band.contains(-1.2, -1.2)) return 18;
    if (band.contains(2.3, -1.2)) return 19;
    if (relative.contains(0.0, std::numeric_limits<double>::quiet_NaN())) return 20;
    std::cout << "Relative height window, configured ground and support threshold checks passed" << std::endl;
    return 0;
}
