#pragma once
// 逐帧射线地面分割，参考实现为 .validation/slope_20261110/scripts/ray_ground.py，两者须保持一致
// （.validation/slope_20261110/scripts/cpp_parity.py 逐点比对）。
//
// 作用：一帧 map 系配准点云进，一帧地面掩码出。不跨帧累积，所以帧内整体的配准误差（俯仰、横滚、z）
// 只平移或倾斜这一帧，不会把地面累积成厚层再进入 ROG-Map 的障碍窗口。
//
// 方法：
//  1. 种子面：雷达 seed_r_m 内、名义地面（雷达 z 减 nominal_drop_m）上下 seed_gate_m 内的点，稳健拟合 z = a + b*dx + c*dy。
//  2. 每个方位格内点按水平距离排序，地面轨迹从种子面出发向外跟踪。预测高度容差内为地面，高于容差为非地面，
//     比轨迹低 below_m 以上的点也不当地面。轨迹只随距离前进，单次前进的爬升不超过 tan(max_slope)，
//     斜率外推不超过 max_extrap_m，缺口容差上限 gap_cap_m，所以竖直面和车辆不会被逐点爬成地面。
//  3. 第二遍：本格拒绝的点，若至少 nbr_min 个相邻方位格各自的地面剖面认定它是地面，则判为地面。
//
// 输入坐标系为 map（z 向上，单位 m）。种子面拟合失败时没有任何点被判为地面，调用方应整帧放行。
// 实例不是线程安全的，内部缓冲区在帧间复用。
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace g1_navigation
{

constexpr double kPi = 3.14159265358979323846;

struct GroundSegmentationConfig
{
    double nominal_drop_m = 1.27;  // 雷达到平地地面的名义距离，等于站高 0.97 加雷达高 0.30，单位 m
    double bin_deg = 3.0;          // 方位格宽度，单位 deg
    double seed_r_m = 3.5;         // 种子面半径，单位 m
    double seed_min_r_m = 0.6;     // 种子面最小半径，排除机体自身回波，单位 m
    double seed_gate_m = 0.45;     // 种子点离名义地面的最大偏差，单位 m
    int seed_min_points = 30;      // 种子点少于此数则不分割
    double tol0_m = 0.07;          // 距离 0 处的地面高度容差，单位 m
    double tol_per_m = 0.012;      // 容差随距离的增长，单位 m/m
    double max_slope_deg = 20.0;   // 仍算地面的最大坡度，单位 deg
    double gap_gain_m_per_m = 0.12;  // 无地面点缺口内容差增长，单位 m/m
    double gap_cap_m = 0.10;       // 缺口容差增长上限，单位 m
    double max_extrap_m = 1.0;     // 斜率外推的最大距离，单位 m
    double below_m = 0.30;         // 比轨迹低于此值的点不被当作地面，单位 m
    double track_gain = 0.5;       // 轨迹高度更新平滑
    double slope_gain = 0.3;       // 轨迹斜率更新平滑
    double min_dr_m = 0.25;        // 轨迹前进的最小距离步长，单位 m
    int nbr_bins = 3;              // 第二遍：每侧参与的相邻方位格数，0 关闭第二遍
    int nbr_min = 2;               // 第二遍：需要同意的相邻剖面数
    double nbr_gap_m = 0.8;        // 第二遍：剖面在最后一次前进之外仍有效的距离，单位 m
    double nbr_extra_m = 0.05;     // 第二遍：方位偏移带来的额外容差，单位 m
    double max_range_m = 40.0;     // 超过此水平距离的点不参与分割，保持非地面，单位 m
};

class GroundSegmenter
{
public:
    explicit GroundSegmenter(const GroundSegmentationConfig &cfg = GroundSegmentationConfig()) : cfg_(cfg) { rebuild(); }

    const GroundSegmentationConfig &config() const { return cfg_; }
    void setConfig(const GroundSegmentationConfig &cfg)
    {
        cfg_ = cfg;
        rebuild();
    }

    // xyz 为 n 个点，每点 stride_floats 个 float，前三个是 x y z。origin 是该帧雷达位置。
    // ground 被改写为长度 n 的掩码（1 为地面）。返回 false 表示没有可用种子面，此时 ground 全 0。
    bool segment(const float *xyz, std::size_t n, std::size_t stride_floats, const double origin[3],
                 std::vector<std::uint8_t> &ground)
    {
        ground.assign(n, 0);
        if (n == 0)
            return false;
        r_.resize(n);
        z_.resize(n);
        order_.clear();
        order_.reserve(n);
        const double two_pi = 2.0 * kPi;
        for (std::size_t i = 0; i < n; ++i)
        {
            const float *p = xyz + i * stride_floats;
            const double dx = p[0] - origin[0];
            const double dy = p[1] - origin[1];
            const double r = std::sqrt(dx * dx + dy * dy);
            r_[i] = static_cast<float>(r);
            z_[i] = p[2];
            if (!std::isfinite(r) || !std::isfinite(p[2]) || r > cfg_.max_range_m)
                continue;
            int b = static_cast<int>((std::atan2(dy, dx) + kPi) / two_pi * nb_);
            b = ((b % nb_) + nb_) % nb_;
            std::uint32_t rbits;
            const float rf = r_[i];
            std::memcpy(&rbits, &rf, sizeof(rbits));
            order_.push_back({(static_cast<std::uint64_t>(b) << 32) | rbits, static_cast<std::uint32_t>(i)});
        }
        double plane[3];
        if (!fitSeedPlane(xyz, stride_floats, origin, plane))
            return false;
        std::sort(order_.begin(), order_.end(), [](const Item &a, const Item &b) { return a.key < b.key; });
        // 方位格边界
        bounds_.assign(nb_ + 1, static_cast<std::uint32_t>(order_.size()));
        {
            int cur = -1;
            for (std::size_t k = 0; k < order_.size(); ++k)
            {
                const int b = static_cast<int>(order_[k].key >> 32);
                while (cur < b)
                {
                    ++cur;
                    bounds_[cur] = static_cast<std::uint32_t>(k);
                }
            }
            for (int b = cur + 1; b <= nb_; ++b)
                bounds_[b] = static_cast<std::uint32_t>(order_.size());
        }
        track(plane, ground);
        if (cfg_.nbr_bins > 0)
            rescue(ground);
        return true;
    }

private:
    struct Item
    {
        std::uint64_t key;  // 高 32 位方位格，低 32 位水平距离的 float 位型（正数位型单调）
        std::uint32_t idx;
    };

    void rebuild()
    {
        nb_ = std::max(1, static_cast<int>(std::lround(360.0 / cfg_.bin_deg)));
        tan_max_ = std::tan(cfg_.max_slope_deg * kPi / 180.0);
        prof_r_.assign(nb_, {});
        prof_z_.assign(nb_, {});
    }

    bool fitSeedPlane(const float *xyz, std::size_t stride, const double origin[3], double plane[3])
    {
        const double nominal = origin[2] - cfg_.nominal_drop_m;
        seed_.clear();
        for (const Item &it : order_)
        {
            const float rf = r_[it.idx];
            if (rf >= cfg_.seed_r_m || rf <= cfg_.seed_min_r_m)
                continue;
            if (std::fabs(z_[it.idx] - nominal) >= cfg_.seed_gate_m)
                continue;
            seed_.push_back(it.idx);
        }
        if (static_cast<int>(seed_.size()) < cfg_.seed_min_points)
            return false;
        std::vector<char> keep(seed_.size(), 1);
        double coef[3] = {0, 0, 0};
        for (int iter = 0; iter < 4; ++iter)
        {
            double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
            double y[3] = {0, 0, 0};
            std::size_t used = 0;
            for (std::size_t k = 0; k < seed_.size(); ++k)
            {
                if (!keep[k])
                    continue;
                const float *p = xyz + seed_[k] * stride;
                const double v[3] = {1.0, p[0] - origin[0], p[1] - origin[1]};
                for (int a = 0; a < 3; ++a)
                {
                    for (int b = 0; b < 3; ++b)
                        A[a][b] += v[a] * v[b];
                    y[a] += v[a] * p[2];
                }
                ++used;
            }
            if (used < 3 || !solve3(A, y, coef))
                return false;
            double sum2 = 0;
            std::size_t cnt = 0;
            std::vector<double> res(seed_.size());
            for (std::size_t k = 0; k < seed_.size(); ++k)
            {
                const float *p = xyz + seed_[k] * stride;
                res[k] = p[2] - (coef[0] + coef[1] * (p[0] - origin[0]) + coef[2] * (p[1] - origin[1]));
                if (keep[k])
                {
                    sum2 += res[k] * res[k];
                    ++cnt;
                }
            }
            const double sd = std::max(0.03, 1.5 * std::sqrt(sum2 / static_cast<double>(cnt)));
            std::size_t n_new = 0;
            bool same = true;
            std::vector<char> next(seed_.size());
            for (std::size_t k = 0; k < seed_.size(); ++k)
            {
                next[k] = std::fabs(res[k]) < sd;
                n_new += next[k];
                same &= (next[k] == keep[k]);
            }
            if (n_new < 20 || same)
                break;
            keep.swap(next);
        }
        plane[0] = coef[0];
        plane[1] = coef[1];
        plane[2] = coef[2];
        return true;
    }

    static bool solve3(double A[3][3], const double y[3], double x[3])
    {
        double M[3][4];
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
                M[i][j] = A[i][j];
            M[i][3] = y[i];
        }
        for (int c = 0; c < 3; ++c)
        {
            int piv = c;
            for (int i = c + 1; i < 3; ++i)
                if (std::fabs(M[i][c]) > std::fabs(M[piv][c]))
                    piv = i;
            if (std::fabs(M[piv][c]) < 1e-12)
                return false;
            if (piv != c)
                for (int j = 0; j < 4; ++j)
                    std::swap(M[c][j], M[piv][j]);
            for (int i = c + 1; i < 3; ++i)
            {
                const double f = M[i][c] / M[c][c];
                for (int j = c; j < 4; ++j)
                    M[i][j] -= f * M[c][j];
            }
        }
        for (int i = 2; i >= 0; --i)
        {
            double s = M[i][3];
            for (int j = i + 1; j < 3; ++j)
                s -= M[i][j] * x[j];
            x[i] = s / M[i][i];
        }
        return true;
    }

    void track(const double plane[3], std::vector<std::uint8_t> &ground)
    {
        for (int k = 0; k < nb_; ++k)
        {
            prof_r_[k].clear();
            prof_z_[k].clear();
            const std::uint32_t a = bounds_[k], e = bounds_[k + 1];
            if (a == e)
                continue;
            const double ang = (k + 0.5) / nb_ * 2.0 * kPi - kPi;
            double s = plane[1] * std::cos(ang) + plane[2] * std::sin(ang);
            s = std::min(std::max(s, -tan_max_), tan_max_);
            double zg = plane[0], rg = 0.0;
            prof_r_[k].push_back(0.0f);
            prof_z_[k].push_back(static_cast<float>(zg));
            for (std::uint32_t j = a; j < e; ++j)
            {
                const std::uint32_t id = order_[j].idx;
                const double ri = r_[id], zi = z_[id];
                const double pred = zg + s * std::min(ri - rg, cfg_.max_extrap_m);
                const double tol = cfg_.tol0_m + cfg_.tol_per_m * ri +
                                   std::min(cfg_.gap_cap_m, cfg_.gap_gain_m_per_m * std::max(0.0, ri - rg));
                const double dz = zi - pred;
                if (dz > tol || dz < -cfg_.below_m)
                    continue;
                ground[id] = 1;
                if (dz < -tol)
                    continue;
                const double dr = ri - rg;
                if (dr >= cfg_.min_dr_m)
                {
                    const double s_new = (zi - zg) / dr;
                    s = std::min(std::max(s + cfg_.slope_gain * (s_new - s), -tan_max_), tan_max_);
                    zg = std::min(std::max(pred + cfg_.track_gain * dz, zg - tan_max_ * dr), zg + tan_max_ * dr);
                    rg = ri;
                    prof_r_[k].push_back(static_cast<float>(ri));
                    prof_z_[k].push_back(static_cast<float>(zg));
                }
            }
        }
    }

    // 线性插值，范围外取端点，与 numpy.interp 一致。返回 false 表示剖面在该距离无效。
    bool profileAt(int k, double r, double &z) const
    {
        const std::vector<float> &pr = prof_r_[k];
        if (pr.empty())
            return false;
        const std::vector<float> &pz = prof_z_[k];
        if (r > pr.back() + cfg_.nbr_gap_m)
            return false;
        if (pr.size() > 1 && r < pr[1] - cfg_.nbr_gap_m)
            return false;
        if (r <= pr.front())
        {
            z = pz.front();
            return true;
        }
        if (r >= pr.back())
        {
            z = pz.back();
            return true;
        }
        const std::size_t hi = std::upper_bound(pr.begin(), pr.end(), static_cast<float>(r)) - pr.begin();
        const double r0 = pr[hi - 1], r1 = pr[hi];
        const double t = (r1 > r0) ? (r - r0) / (r1 - r0) : 0.0;
        z = pz[hi - 1] + t * (pz[hi] - pz[hi - 1]);
        return true;
    }

    void rescue(std::vector<std::uint8_t> &ground)
    {
        for (int k = 0; k < nb_; ++k)
        {
            for (std::uint32_t j = bounds_[k]; j < bounds_[k + 1]; ++j)
            {
                const std::uint32_t id = order_[j].idx;
                if (ground[id])
                    continue;
                const double ri = r_[id], zi = z_[id];
                const double band = cfg_.tol0_m + cfg_.tol_per_m * ri + cfg_.nbr_extra_m;
                int agree = 0;
                for (int off = -cfg_.nbr_bins; off <= cfg_.nbr_bins; ++off)
                {
                    if (off == 0)
                        continue;
                    double zp;
                    if (profileAt(((k + off) % nb_ + nb_) % nb_, ri, zp) && std::fabs(zi - zp) <= band)
                        ++agree;
                }
                // 参考实现要求至少 nbr_min 个有效邻格才进入判定，同意数本身已蕴含有效
                if (agree >= cfg_.nbr_min)
                    ground[id] = 1;
            }
        }
    }

    GroundSegmentationConfig cfg_;
    int nb_ = 120;
    double tan_max_ = 0.36;
    std::vector<float> r_, z_;
    std::vector<Item> order_;
    std::vector<std::uint32_t> bounds_, seed_;
    std::vector<std::vector<float>> prof_r_, prof_z_;
};

}  // namespace g1_navigation
