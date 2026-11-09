// 地面分割单元测试：解析射线投射生成坡面、墙、径向墙、汽车，断言地面与障碍的分类。
// 没有 ROS 依赖。阈值取自 .validation/slope_20261110 的仿真结果并留出余量。
#include <cmath>
#include <cstdio>
#include <vector>

#include "ground_segmentation.hpp"

using g1_navigation::GroundSegmenter;

namespace
{
constexpr double kDrop = 1.27;  // 雷达到平地地面
const double kPi = g1_navigation::kPi;

struct Box
{
    double lo[3], hi[3];
};

// 雷达在原点，地面 z = -kDrop + tan(theta) * max(0, x - x0)，加若干长方体。返回点和每点是否来自长方体。
void scan(double theta_deg, double x0, const std::vector<Box> &boxes, std::vector<float> &pts, std::vector<char> &is_box)
{
    const double slope = std::tan(theta_deg * kPi / 180.0);
    for (double az = -180.0; az < 180.0; az += 0.7)
    {
        for (double el = -52.0; el <= 7.0; el += 0.35)
        {
            const double ca = std::cos(az * kPi / 180), sa = std::sin(az * kPi / 180);
            const double ce = std::cos(el * kPi / 180), se = std::sin(el * kPi / 180);
            const double d[3] = {ce * ca, ce * sa, se};
            double best = 1e9;
            bool box_hit = false;
            // 平地段与坡段，各自取交点并检查是否落在自己的区间
            if (d[2] < 0)
            {
                const double t = -kDrop / d[2];
                if (t * d[0] <= x0 && t < best)
                    best = t;
            }
            if (slope > 0 || d[2] < 0)
            {
                // -kDrop + slope*(x - x0) = t*dz，x = t*dx
                const double den = d[2] - slope * d[0];
                if (std::fabs(den) > 1e-9)
                {
                    const double t = (-kDrop - slope * x0) / den;
                    if (t > 0.3 && t * d[0] > x0 && t < best)
                        best = t;
                }
            }
            for (const Box &b : boxes)
            {
                double tn = -1e9, tf = 1e9;
                bool ok = true;
                for (int k = 0; k < 3 && ok; ++k)
                {
                    if (std::fabs(d[k]) < 1e-12)
                    {
                        ok = (0 >= b.lo[k] && 0 <= b.hi[k]);
                        continue;
                    }
                    double t1 = b.lo[k] / d[k], t2 = b.hi[k] / d[k];
                    if (t1 > t2)
                        std::swap(t1, t2);
                    tn = std::max(tn, t1);
                    tf = std::min(tf, t2);
                }
                if (ok && tf >= tn && tn > 0.3 && tn < best)
                {
                    best = tn;
                    box_hit = true;
                }
            }
            if (best < 25.0 && best > 0.3)
            {
                pts.push_back(static_cast<float>(best * d[0]));
                pts.push_back(static_cast<float>(best * d[1]));
                pts.push_back(static_cast<float>(best * d[2]));
                is_box.push_back(box_hit);
            }
        }
    }
}

int failures = 0;
void check(bool ok, const char *what)
{
    std::printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
    failures += ok ? 0 : 1;
}

double groundFraction(const std::vector<float> &p, const std::vector<std::uint8_t> &g, const std::vector<char> &box, bool want_box,
                      double min_h_above_ground, double theta_deg, double x0)
{
    const double slope = std::tan(theta_deg * kPi / 180.0);
    std::size_t n = 0, hit = 0;
    for (std::size_t i = 0; i < g.size(); ++i)
    {
        if (static_cast<bool>(box[i]) != want_box)
            continue;
        const double x = p[3 * i], y = p[3 * i + 1], z = p[3 * i + 2];
        if (std::hypot(x, y) < 1.0)
            continue;
        const double ground_z = -kDrop + slope * std::max(0.0, x - x0);
        if (z - ground_z < min_h_above_ground)
            continue;
        ++n;
        hit += g[i];
    }
    return n ? static_cast<double>(hit) / n : -1.0;
}
}  // namespace

int main()
{
    const double o[3] = {0, 0, 0};
    GroundSegmenter seg;
    std::vector<std::uint8_t> g;

    for (double theta : {0.0, 10.0, 15.0})
    {
        std::vector<float> p;
        std::vector<char> box;
        scan(theta, 3.0, {}, p, box);
        seg.segment(p.data(), p.size() / 3, 3, o, g);
        const double frac = groundFraction(p, g, box, false, -1.0, theta, 3.0);
        char msg[96];
        std::snprintf(msg, sizeof msg, "ground %2.0f deg: %.3f of ground points are ground", theta, frac);
        check(frac > 0.95, msg);
    }

    // 竖直墙 6 m 处，3 m 宽、1.2 m 高，在平地与 15 度坡上
    for (double theta : {0.0, 15.0})
    {
        const double zg = -kDrop + std::tan(theta * kPi / 180.0) * (6.0 - 3.0);
        std::vector<float> p;
        std::vector<char> box;
        scan(theta, 3.0, {{{6.0, -1.5, zg}, {6.15, 1.5, zg + 1.2}}}, p, box);
        seg.segment(p.data(), p.size() / 3, 3, o, g);
        const double wall_ground = groundFraction(p, g, box, true, 0.30, theta, 3.0);
        const double gnd_ground = groundFraction(p, g, box, false, -1.0, theta, 3.0);
        char msg[120];
        std::snprintf(msg, sizeof msg, "wall at %2.0f deg: %.3f of wall points above 0.3 m are ground (want 0), ground %.3f", theta, wall_ground, gnd_ground);
        check(wall_ground >= 0.0 && wall_ground < 0.01 && gnd_ground > 0.93, msg);
    }

    // 沿行进方向的 8 m 径向墙，y = 1.2 m，在 10 度坡上
    {
        const double theta = 10.0;
        std::vector<float> p;
        std::vector<char> box;
        const double zg = -kDrop + std::tan(theta * kPi / 180.0) * 3.0;
        scan(theta, 3.0, {{{6.0, 1.2, zg - 0.5}, {14.0, 1.35, zg + 2.0}}}, p, box);
        seg.segment(p.data(), p.size() / 3, 3, o, g);
        const double f = groundFraction(p, g, box, true, 0.35, theta, 3.0);
        char msg[96];
        std::snprintf(msg, sizeof msg, "edge-on wall: %.3f of wall points above 0.35 m are ground (want 0)", f);
        check(f >= 0.0 && f < 0.02, msg);
    }

    // 汽车：离地 0.3 m 的车身，1.8 m 宽，4.4 m 长，侧向看
    {
        std::vector<float> p;
        std::vector<char> box;
        scan(0.0, 3.0, {{{6.0, -2.2, -kDrop + 0.3}, {7.8, 2.2, -kDrop + 1.15}}, {{6.3, -1.2, -kDrop + 1.15}, {7.5, 1.2, -kDrop + 1.6}}}, p, box);
        seg.segment(p.data(), p.size() / 3, 3, o, g);
        const double f = groundFraction(p, g, box, true, 0.45, 0.0, 3.0);
        char msg[96];
        std::snprintf(msg, sizeof msg, "car: %.3f of body points above 0.45 m are ground (want 0)", f);
        check(f >= 0.0 && f < 0.01, msg);
    }

    // 退化输入：点太少、全是 NaN 都不崩溃且不判地面
    {
        std::vector<float> few(30, 0.0f);
        check(!seg.segment(few.data(), 10, 3, o, g) && g.size() == 10 && g[0] == 0, "too few points: no seed plane, nothing is ground");
        std::vector<float> p;
        std::vector<char> box;
        scan(0.0, 3.0, {}, p, box);
        for (std::size_t i = 0; i < 20; ++i)
            p[3 * i + 2] = std::nanf("");
        seg.segment(p.data(), p.size() / 3, 3, o, g);
        bool nan_ground = false;
        for (std::size_t i = 0; i < 20; ++i)
            nan_ground |= g[i] != 0;
        check(!nan_ground, "NaN points are never ground");
    }
    return failures ? 1 : 0;
}
