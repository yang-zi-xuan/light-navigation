#include "mpc_tracking/planar_velocity.hpp"
#include <cmath>
#include <iostream>
#include <limits>

// 直接验证被节点调用的坐标转换，覆盖站立、躺卧、组合姿态和非法输入。
int main()
{
    using g1_navigation::planarVelocityInWorld;
    using g1_navigation::bodyVelocityInWorld;
    const double half_pi = std::acos(-1.0) / 2.0;
    auto near = [](const Eigen::Vector3d &actual, const Eigen::Vector3d &expected) {
        if ((actual - expected).norm() > 1e-10)
        {
            std::cerr << "Expected " << expected.transpose() << ", got " << actual.transpose()
                      << std::endl;
            std::exit(1);
        }
    };
    near(planarVelocityInWorld(Eigen::Quaterniond::Identity(), {1, 2, 3}, {0, 0, 4}),
         {1, 2, 4});
    const Eigen::Quaterniond lying(Eigen::AngleAxisd(half_pi, Eigen::Vector3d::UnitY()));
    near(planarVelocityInWorld(lying, {1, 2, 0}, {1, 0, 0}), {0, 2, -1});
    const Eigen::Quaterniond turned =
        Eigen::AngleAxisd(half_pi, Eigen::Vector3d::UnitZ()) * lying;
    near(planarVelocityInWorld(turned, {1, 2, 0}, {1, 0, 0}), {-2, 0, -1});
    near(bodyVelocityInWorld({1, 0, 0.4}, half_pi), {0, 1, 0.4});
    try
    {
        planarVelocityInWorld(Eigen::Quaterniond(0, 0, 0, 0), {0, 0, 0}, {0, 0, 0});
        return 2;
    }
    catch (const std::invalid_argument &) {}
    try
    {
        planarVelocityInWorld(Eigen::Quaterniond::Identity(),
                              {std::numeric_limits<double>::quiet_NaN(), 0, 0}, {0, 0, 0});
        return 3;
    }
    catch (const std::invalid_argument &) {}
    std::cout << "G1 planar velocity projection checks passed" << std::endl;
    return 0;
}
