/**
 * This file is part of ROG-Map
 *
 * Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
 * Developed by Yunfan REN <renyf at connect dot hku dot hk>
 * for more information see <https://github.com/hku-mars/ROG-Map>.
 * If you use this code, please cite the respective publications as
 * listed on the above website.
 *
 * ROG-Map is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Lesser General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ROG-Map is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public License
 * along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <atomic>
#include <rog_map/inf_map.h>
#include <rog_map/free_cnt_map.h>
#include <rog_map/esdf_map.h>
#include <utils/raycaster.h>
#include <utils/cloud_filter.hpp>
namespace rog_map
{

class ProbMap : public SlidingMap
{
  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    typedef std::shared_ptr<ProbMap> Ptr;

    ProbMap() = default;
    ~ProbMap() = default;

    void initProbMap();

    bool isOccupied(const Vec3f &pos) const;

    bool isUnknown(const Vec3f &pos) const;

    bool isKnownFree(const Vec3f &pos) const;

    bool isFrontier(const Vec3f &pos) const;

    bool isFrontier(const Vec3i &id_g) const;

    // Query result
    GridType getGridType(Vec3i &id_g) const;

    GridType getGridType(const Vec3f &pos) const;

    double getMapValue(const Vec3f &pos) const;

    void boxSearch(const Vec3f &_box_min, const Vec3f &_box_max, const GridType &gt,
                   vec_E<Vec3f> &out_points) const;

    void boundBoxByLocalMap(Vec3f &box_min, Vec3f &box_max) const;

    Vec3f getLocalMapOrigin() const;

    Vec3f getLocalMapSize() const;

    double getResolution() const
    {
        return sc_.resolution;
    }

    void updateOccPointCloud(const PointCloud &input_cloud);

    void writeTimeConsumingToLog(std::ofstream &log_file);

    void writeMapInfoToLog(std::ofstream &log_file);

    bool updateProbMap(const PointCloud &cloud, const Pose &pose, const Pose &lidar_pose);

  protected:
    rog_map::Config cfg_;
    FreeCntMap::Ptr fcnt_map_;
    ESDFMap::Ptr esdf_map_;
    /// Spherical neighborhood lookup table
    std::vector<float> occupancy_buffer_;
    std::vector<uint32_t> last_update_time_cnt_buffer_;

    uint32_t time_cnt_;

    bool map_empty_{true};
    // Evidence is collected only for a subscribed, rate-limited real scan.
    // All current hit hashes are retained even when output hits are capped.
    bool collect_ray_evidence_{false};
    std::vector<uint8_t> frame_hit_mask_;
    std::vector<Vec3f> frame_hit_centers_;
    std::vector<int> frame_ray_hashes_;
    struct RaycastData
    {
        raycaster::RayCaster raycaster;

        std::vector<Vec3i> update_cache_id_g;

        std::vector<uint16_t> operation_cnt;
        std::vector<uint16_t> hit_cnt;

        // raycast miss 计数 buffer
        std::vector<uint32_t> ray_cnt_buf;
        Vec3f cache_box_max, cache_box_min, local_update_box_max, local_update_box_min;
        int batch_update_counter{0};
        std::mutex raycast_range_mtx;

        vec_Vec3f raycasting_cloud;
    } raycast_data_;

    std::vector<double> time_consuming_;
    std::vector<std::string> time_consuming_name_{
        "Total",           "Preprocess",       "TBB_Raycast",
        "Global_Scan",     "RawPointCloudNum", "RaycastPointCloudNum",
        "UpdatedVoxelNum", "FilterTime",       "FilteredOutNum",
        "FilteredPointNum"};

    // standardization query
    // Known free < l_free
    // occupied >= l_occ
    bool isKnownFree(const double &prob) const
    {
        return prob < cfg_.l_free;
    }

    bool isOccupied(const double &prob) const
    {
        return prob >= cfg_.l_occ;
    }

    bool isUnknown(const double &prob) const
    {
        return prob >= cfg_.l_free && prob < cfg_.l_occ;
    }

    void slideAllMap(const Vec3f &pos);

    // warning using this function will cause memory leak if the id_g is not in the map
    bool isOccupied(const Vec3i &id_g) const;

    bool isUnknown(const Vec3i &id_g) const;

    bool isKnownFree(const Vec3i &id_g) const;

    //====================================================================
    void resetCell(const int &hash_id) override;

    void fading_Cells_OutOfTime();

    void probabilisticMapFromCache();

    void hitPointUpdate(const Vec3f &pos, const int &hash_id, const int &hit_num);

    void missPointUpdate(const Vec3f &pos, const int &hash_id, const int &hit_num);

    void raycastProcess(const PointCloud &input_cloud, const Vec3f &cur_odom,
                        const Vec3f &cur_odom_lidar);

    void insertUpdateCandidate(const Vec3i &id_g, bool is_hit);

    CloudFilter cloud_filter_;

    void updateLocalBox(const Vec3f &cur_odom);

    void resetLocalMap() override;
};
}
