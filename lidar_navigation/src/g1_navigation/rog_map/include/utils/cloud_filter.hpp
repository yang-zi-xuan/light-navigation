#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

#include <utils/common_lib.hpp>

namespace rog_map
{

/**
 * CloudFilter: 2D 球面角度网格降采样
 *
 * 以 LiDAR 在世界坐标系中的位置为原点，在世界坐标系方向下
 * 将每个点按 (方位角 azimuth, 俯仰角 elevation) 映射到二维桶，
 * 每个桶只保留最近的点。
 */
class CloudFilter
{
  public:
    CloudFilter() = default;
    ~CloudFilter() = default;

    /**
     * @param n_h          水平方向桶数（方位角 0~360°）
     * @param n_v          垂直方向桶数（俯仰角范围内）
     * @param elev_min_deg 俯仰角下界（度），如 -30.0
     * @param elev_max_deg 俯仰角上界（度），如  30.0
     */
    void initFilter(const int n_h, const int n_v, const float elev_min_deg,
                    const float elev_max_deg)
    {
        if (n_h <= 0 || n_v <= 0)
            return;
        if (initialized_)
            return;

        n_h_ = n_h;
        n_v_ = n_v;
        elev_min_rad_ = elev_min_deg * static_cast<float>(M_PI) / 180.0f;
        elev_max_rad_ = elev_max_deg * static_cast<float>(M_PI) / 180.0f;
        inv_h_ = static_cast<float>(n_h_) / (2.0f * static_cast<float>(M_PI));
        inv_v_ = static_cast<float>(n_v_) / (elev_max_rad_ - elev_min_rad_);

        const int total = n_h_ * n_v_;
        radius_.assign(total, INF_);
        nearest_pt_.resize(total);
        dirty_indices_.reserve(std::min(total, 8192));
        initialized_ = true;
    }

    /**
     * @brief 每帧开始时设置 LiDAR 在世界坐标系中的位置（每帧调用一次）
     * @param origin  LiDAR 在世界坐标系中的位置
     */
    void setFrame(const Vec3f &origin)
    {
        origin_ = origin;
        filtered_out_cnt_ = 0;
    }

    int getFilteredOutCount() const
    {
        return filtered_out_cnt_;
    }

    /**
     * @brief 向过滤器插入一个点，方向在世界坐标系下计算
     * @param end_  点在世界坐标系中的坐标
     */
    void setPoint(const Vec3f &end_)
    {
        if (!initialized_)
            return;

        // 世界系方向向量（不旋转到 lidar 系）
        const Vec3f diff = end_ - origin_;
        const double r = diff.norm();
        if (r < 1e-9)
            return;

        // 方位角: atan2(dy, dx) ∈ [-π, π] → [0, n_h_)
        const float az = atan2f(static_cast<float>(diff.y()), static_cast<float>(diff.x()));
        int azi = static_cast<int>((az + static_cast<float>(M_PI)) * inv_h_);
        if (azi < 0 || azi >= n_h_)
        {
            ++filtered_out_cnt_;
            return;
        }

        // 俯仰角: asin(dz/r) ∈ [-π/2, π/2] → [0, n_v_)
        float dz_r = static_cast<float>(diff.z() / r);
        if (dz_r > 1.0f)
            dz_r = 1.0f;
        if (dz_r < -1.0f)
            dz_r = -1.0f;
        const float elev = asinf(dz_r);
        int elvi = static_cast<int>((elev - elev_min_rad_) * inv_v_);
        if (elvi < 0 || elvi >= n_v_)
        {
            ++filtered_out_cnt_;
            return;
        }

        const int hash = azi * n_v_ + elvi;
        if (r < static_cast<double>(radius_[hash]))
        {
            if (radius_[hash] == INF_)
            {
                dirty_indices_.push_back(hash);
            }
            radius_[hash] = static_cast<float>(r);
            nearest_pt_[hash] = end_;
        }
    }

    const vec_Vec3f *getFilteredCloud()
    {
        filtered_cloud_.clear();
        filtered_cloud_.reserve(dirty_indices_.size());
        for (const int i : dirty_indices_)
        {
            filtered_cloud_.push_back(nearest_pt_[i]);
            radius_[i] = INF_;
        }
        dirty_indices_.clear();
        return &filtered_cloud_;
    }

  private:
    static constexpr float INF_ = std::numeric_limits<float>::max();

    bool initialized_ = false;
    Vec3f origin_ = Vec3f::Zero();
    int n_h_{0}, n_v_{0};
    float elev_min_rad_{0.0f};
    float elev_max_rad_{0.0f};
    float inv_h_{0.0f};
    float inv_v_{0.0f};

    int filtered_out_cnt_{0};
    std::vector<float> radius_;
    vec_Vec3f nearest_pt_;
    vec_Vec3f filtered_cloud_;
    std::vector<int> dirty_indices_;
};

} // namespace rog_map