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

#include <rog_map/prob_map.h>
#include <tbb/tbb.h>
#include <tbb/spin_mutex.h>
#include <tbb/global_control.h>
#include <tbb/task_group.h>
#include <cstring>
// [REPLACED] PCL octree downsampling — replaced by frame_hit_cnt voxel dedup
// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>
// #include <pcl/octree/octree_pointcloud_voxelcentroid.h>
using namespace rog_map;
namespace {
// Bit-level validation remains active under this target's -ffast-math option.
bool finiteCoordinate(double value) {
    uint64_t bits; std::memcpy(&bits,&value,sizeof(bits));
    return (bits & UINT64_C(0x7ff0000000000000)) != UINT64_C(0x7ff0000000000000);
}
}

void ProbMap::initProbMap()
{
    static bool init_once{false};
    if (init_once)
    {
        throw std::runtime_error(" -- [ROGMap] ProbMap can only init once.");
    }
    init_once = true;
    initSlidingMap(cfg_.half_map_size_i, cfg_.resolution, cfg_.map_sliding_en,
                   cfg_.map_sliding_thresh, cfg_.fix_map_origin);
    time_consuming_.resize(10); // 扩展为10个位置: [0-9]

    if (cfg_.frontier_extraction_en)
    {
        fcnt_map_ = std::make_shared<FreeCntMap>(cfg_.half_map_size_i + Vec3i::Constant(2),
                                                 cfg_.resolution, cfg_.map_sliding_en,
                                                 cfg_.map_sliding_thresh, cfg_.fix_map_origin);
    }

    if (cfg_.esdf_en)
    {
        esdf_map_ = std::make_shared<ESDFMap>();
        esdf_map_->initESDFMap(cfg_.half_map_size_i, cfg_.resolution, cfg_.esdf_resolution,
                               cfg_.esdf_local_update_box, cfg_.map_sliding_en,
                               cfg_.map_sliding_thresh, cfg_.fix_map_origin, cfg_.unk_thresh);
    }

    posToGlobalIndex(cfg_.visualization_range, sc_.visualization_range_i);
    posToGlobalIndex(cfg_.virtual_ceil_height, sc_.virtual_ceil_height_id_g);
    posToGlobalIndex(cfg_.virtual_ground_height, sc_.virtual_ground_height_id_g);

    cfg_.virtual_ceil_height = sc_.virtual_ceil_height_id_g * cfg_.resolution;
    cfg_.virtual_ground_height = sc_.virtual_ground_height_id_g * cfg_.resolution;

    if (!cfg_.map_sliding_en)
    {
        cout << YELLOW << " -- [ProbMap] Map sliding disabled, set origin to ["
             << cfg_.fix_map_origin.transpose() << "] -- " << RESET << endl;
        slideAllMap(cfg_.fix_map_origin);
    }

    int map_size = sc_.map_size_i.prod();

    time_cnt_ = 0;
    occupancy_buffer_.resize(map_size, 0);
    last_update_time_cnt_buffer_.resize(map_size, 0);
    raycast_data_.raycaster.setResolution(cfg_.resolution);
    raycast_data_.operation_cnt.resize(map_size, 0);
    raycast_data_.hit_cnt.resize(map_size, 0);
    raycast_data_.ray_cnt_buf.resize(map_size, 0);
    frame_hit_mask_.resize(map_size, 0);
    frame_hit_centers_.reserve(cfg_.ray_evidence_max_hit);
    frame_ray_hashes_.reserve(cfg_.ray_evidence_max_free);
    // 预分配 raycastProcess 复用缓冲
    raycast_data_.raycasting_cloud.reserve(200000);

    raycast_data_.update_cache_id_g.reserve(map_size / 2);

    resetLocalMap();

    // 保留降采样选项
    if (cfg_.cloud_filter_h_num > 0 && cfg_.cloud_filter_v_num > 0)
    {
        cloud_filter_.initFilter(cfg_.cloud_filter_h_num, cfg_.cloud_filter_v_num,
                                 cfg_.cloud_filter_elev_min, cfg_.cloud_filter_elev_max);
        cout << GREEN << " -- [ProbMap] CloudFilter: " << cfg_.cloud_filter_h_num << "(H) x "
             << cfg_.cloud_filter_v_num << "(V), elev=[" << cfg_.cloud_filter_elev_min << "°, "
             << cfg_.cloud_filter_elev_max
             << "°], total buckets=" << cfg_.cloud_filter_h_num * cfg_.cloud_filter_v_num << RESET
             << endl;
    }

    if (cfg_.use_dirty_indices)
    {
        cout << GREEN
             << " -- [ProbMap] raycast miss 使用 dirty indices (update_cache_id_g) 增量更新方案"
             << RESET << endl;
    }
    else
    {
        cout << GREEN << " -- [ProbMap] raycast miss 使用 ray_cnt_buf 全局扫描方案" << RESET
             << endl;
    }

    cout << GREEN << " -- [ProbMap] Init successfully -- ." << RESET << endl;
    printMapInformation();
}

Vec3f ProbMap::getLocalMapOrigin() const
{
    return local_map_origin_d_;
}

Vec3f ProbMap::getLocalMapSize() const
{
    return cfg_.map_size_d;
}

// Query====================================================
bool ProbMap::isOccupied(const Vec3f &pos) const
{
    if (!insideLocalMap(pos))
    {
        return false;
    }
    if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height)
    {
        return true;
    }
    return isOccupied(occupancy_buffer_[getHashIndexFromPos(pos)]);
}

bool ProbMap::isUnknown(const Vec3f &pos) const
{
    if (!insideLocalMap(pos))
    {
        return true;
    }
    if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height)
    {
        return false;
    }

    return isUnknown(occupancy_buffer_[getHashIndexFromPos(pos)]);
}

bool ProbMap::isKnownFree(const Vec3f &pos) const
{
    if (!insideLocalMap(pos))
    {
        return false;
    }
    if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height)
    {
        return false;
    }
    return isKnownFree(occupancy_buffer_[getHashIndexFromPos(pos)]);
}

bool ProbMap::isFrontier(const Vec3f &pos) const
{
    // 1) Check local map
    if (!insideLocalMap(pos))
    {
        return false;
    }

    // 2) Check virtual ceil and ground
    if (pos.z() > cfg_.virtual_ceil_height || pos.z() < cfg_.virtual_ground_height)
    {
        return false;
    }

    // 3) Check frontier
    if (isUnknown(occupancy_buffer_[getHashIndexFromPos(pos)]))
    {
        if (fcnt_map_->getFreeCnt(pos))
        {
            return true;
        }
    }
    return false;
}

// ======================================================
bool ProbMap::isOccupied(const Vec3i &id_g) const
{
    if (!insideLocalMap(id_g))
    {
        return false;
    }
    if (id_g.z() > sc_.virtual_ceil_height_id_g ||
        id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i)
    {
        return true;
    }
    return isOccupied(occupancy_buffer_[getHashIndexFromGlobalIndex(id_g)]);
}

bool ProbMap::isUnknown(const Vec3i &id_g) const
{
    if (!insideLocalMap(id_g))
    {
        return true;
    }
    if (id_g.z() > sc_.virtual_ceil_height_id_g ||
        id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i)
    {
        return false;
    }
    return isUnknown(occupancy_buffer_[getHashIndexFromGlobalIndex(id_g)]);
}

bool ProbMap::isKnownFree(const Vec3i &id_g) const
{
    if (!insideLocalMap(id_g))
    {
        return false;
    }
    if (id_g.z() > sc_.virtual_ceil_height_id_g ||
        id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i)
    {
        return true;
    }
    return isKnownFree(occupancy_buffer_[getHashIndexFromGlobalIndex(id_g)]);
}

bool ProbMap::isFrontier(const Vec3i &id_g) const
{
    // 1) Check local map
    if (!insideLocalMap(id_g))
    {
        return false;
    }
    if (id_g.z() > sc_.virtual_ceil_height_id_g ||
        id_g.z() < sc_.virtual_ground_height_id_g + sc_.safe_margin_i)
    {
        return false;
    }

    if (isUnknown(occupancy_buffer_[getHashIndexFromGlobalIndex(id_g)]))
    {
        if (fcnt_map_->getFreeCnt(id_g) > 0)
        {
            return true;
        }
    }
    return false;
}

// Query====================================================

void ProbMap::writeTimeConsumingToLog(std::ofstream &log_file)
{
    for (long unsigned int i = 0; i < time_consuming_.size(); i++)
    {
        log_file << time_consuming_[i];
        if (i != time_consuming_.size() - 1)
            log_file << ", ";
    }
    log_file << endl;
}

void ProbMap::writeMapInfoToLog(std::ofstream &log_file)
{
    log_file << "[ProbMap]" << endl;
    log_file << "\tmap_size_d: " << cfg_.map_size_d.transpose() << endl;
    log_file << "\tresolution: " << cfg_.resolution << endl;
    log_file << "\tmap_size_i: " << sc_.map_size_i.transpose() << endl;
    log_file << "\tlocal_update_box_size: " << cfg_.local_update_box_d.transpose() << endl;
    log_file << "\tp_min: " << cfg_.p_min << endl;
    log_file << "\tp_max: " << cfg_.p_max << endl;
    log_file << "\tp_hit: " << cfg_.p_hit << endl;
    log_file << "\tp_miss: " << cfg_.p_miss << endl;
    log_file << "\tp_occ: " << cfg_.p_occ << endl;
    log_file << "\tp_free: " << cfg_.p_free << endl;
    log_file << "\tunk_thresh: " << cfg_.unk_thresh << endl;
    log_file << "\tmap_sliding_thresh: " << cfg_.map_sliding_thresh << endl;
    log_file << "\tmap_sliding_en: " << cfg_.map_sliding_en << endl;
    log_file << "\tfix_map_origin: " << cfg_.fix_map_origin.transpose() << endl;
    log_file << "\tvisualization_range: " << cfg_.visualization_range.transpose() << endl;
    log_file << "\tvirtual_ceil_height: " << cfg_.virtual_ceil_height << endl;
    log_file << "\tvirtual_ground_height: " << cfg_.virtual_ground_height << endl;
    log_file << "\tbatch_update_size: " << cfg_.batch_update_size << endl;
    log_file << "\tfrontier_extraction_en: " << cfg_.frontier_extraction_en << endl;
}

void ProbMap::updateOccPointCloud(const PointCloud &input_cloud)
{
    /// Step 1; Raycast and add to update cache.
    const int cloud_in_size = input_cloud.size();
    Vec3f localmap_min = local_map_bound_min_d_;
    Vec3f localmap_max = local_map_bound_max_d_;
    for (int i = 0; i < cloud_in_size; i++)
    {
        static Vec3f p, ray_pt;
        static Vec3i pt_id_g, pt_id_l;
        if (cfg_.intensity_thresh > 0 && input_cloud[i].intensity < cfg_.intensity_thresh)
        {
            continue;
        }

        p.x() = input_cloud[i].x;
        p.y() = input_cloud[i].y;
        p.z() = input_cloud[i].z;

        posToGlobalIndex(p, pt_id_g);

        if (p.z() > cfg_.virtual_ceil_height || p.z() < cfg_.virtual_ground_height)
        {
            continue;
        }
        if (insideLocalMap(pt_id_g))
        {
            const int occ_hit_num = ceil(cfg_.l_occ / cfg_.l_hit);
            for (int j = 0; j < occ_hit_num; j++)
            {
                insertUpdateCandidate(pt_id_g, true);
            }
            localmap_max = localmap_max.cwiseMax(p);
            localmap_min = localmap_min.cwiseMin(p);
        }
    }
    local_map_bound_min_d_ = localmap_min;
    local_map_bound_max_d_ = localmap_max;
    probabilisticMapFromCache();
    map_empty_ = false;
}

void ProbMap::slideAllMap(const rog_map::Vec3f &pos)
{
    mapSliding(pos);
    if (cfg_.frontier_extraction_en)
    {
        fcnt_map_->mapSliding(pos);
    }
    if (cfg_.esdf_en)
    {
        esdf_map_->mapSliding(pos);
    }
}

void ProbMap::fading_Cells_OutOfTime()
{
    // use tbb to accelerate
    const int buf_size = static_cast<int>(last_update_time_cnt_buffer_.size());
    tbb::parallel_for(tbb::blocked_range<int>(0, buf_size),
                      [&](const tbb::blocked_range<int> &r)
                      {
                          for (int i = r.begin(); i < r.end(); ++i)
                          {
                              // 先判断 != 0
                              if (last_update_time_cnt_buffer_[i] != 0 &&
                                  time_cnt_ - last_update_time_cnt_buffer_[i] >
                                      cfg_.fading_time_cnt)
                              {
                                  resetCell(i);
                              }
                          }
                      });
}

bool ProbMap::updateProbMap(const PointCloud &cloud, const Pose &pose, const Pose &lidar_pose)
{
    TimeConsuming tc("updateMap", false);
    time_cnt_ += 1;
    const Vec3f &pos = pose.first;
    const Vec3f &lidar_pos = lidar_pose.first;
    time_consuming_[4] = cloud.size();
    if (cfg_.map_sliding_en && !insideLocalMap(pos) && raycast_data_.batch_update_counter == 0)
    {
        cout << YELLOW << " -- [ROGMapCore] cur_pose out of map range, reset the map." << RESET
             << endl;
        cout << YELLOW << " -- [ROGMapCore] Sliding to map center at: " << pos.transpose() << RESET
             << endl;
        slideAllMap(pos);
        return false;
    }

    if (pos.z() > cfg_.virtual_ceil_height)
    {
        cout << RED << " -- [ROGMapCore] Odom above virtual ceil, please check map parameter -- ."
             << RESET << endl;
        return false;
    }
    else if (pos.z() < cfg_.virtual_ground_height)
    {
        cout << RED << " -- [ROGMapCore] Odom below virtual ground, please check map parameter -- ."
             << RESET << endl;
        return false;
    }

    if (raycast_data_.batch_update_counter == 0 &&
        (map_empty_ ||
         (cfg_.map_sliding_en && (pos - local_map_origin_d_).norm() > cfg_.map_sliding_thresh)))
    {
        slideAllMap(pos);
    }

    updateLocalBox(pos);

    raycastProcess(cloud, pos, lidar_pos);

    raycast_data_.batch_update_counter++;
    if (raycast_data_.batch_update_counter >= cfg_.batch_update_size)
    {
        raycast_data_.batch_update_counter = 0;
        probabilisticMapFromCache();
        map_empty_ = false;
    }
    time_consuming_[0] = tc.stop();

    /* Update ESDF map */
    if (cfg_.esdf_en)
    {
        esdf_map_->updateESDF3D(pos);
    }

    /* For the first frame, clear all unknown around the robot */
    static bool first = true;
    if (first)
    {
        first = false;
        for (double dx = -cfg_.raycast_range_min; dx <= cfg_.raycast_range_min;
             dx += cfg_.resolution)
        {
            for (double dy = -cfg_.raycast_range_min; dy <= cfg_.raycast_range_min;
                 dy += cfg_.resolution)
            {
                for (double dz = -cfg_.raycast_range_min; dz <= cfg_.raycast_range_min;
                     dz += cfg_.resolution)
                {
                    Vec3f p(dx, dy, dz);
                    if (p.norm() <= cfg_.raycast_range_min)
                    {
                        Vec3f pp = pos + p;
                        int hash_id = getHashIndexFromPos(pp);
                        missPointUpdate(pp, hash_id, 999);
                    }
                }
            }
        }
    }

    // Use Fading to forget the old information
    // add fading gap, which equals to the batch size
    if (raycast_data_.batch_update_counter == 0)
    {
        fading_Cells_OutOfTime();
    }
    return raycast_data_.batch_update_counter == 0;
}

GridType ProbMap::getGridType(Vec3i &id_g) const
{
    if (id_g.z() <= sc_.virtual_ground_height_id_g ||
        id_g.z() >= sc_.virtual_ceil_height_id_g - sc_.safe_margin_i)
    {
        return OCCUPIED;
    }
    if (!insideLocalMap(id_g))
    {
        return OUT_OF_MAP;
    }
    Vec3i id_l;
    globalIndexToLocalIndex(id_g, id_l);
    int hash_id = getLocalIndexHash(id_l);
    double ret = occupancy_buffer_[hash_id];
    if (isKnownFree(ret))
    {
        return GridType::KNOWN_FREE;
    }
    else if (isOccupied(ret))
    {
        return GridType::OCCUPIED;
    }
    else
    {
        return GridType::UNKNOWN;
    }
}

GridType ProbMap::getGridType(const Vec3f &pos) const
{
    if (pos.z() <= cfg_.virtual_ground_height || pos.z() >= cfg_.virtual_ceil_height)
    {
        return OCCUPIED;
    }
    if (!insideLocalMap(pos))
    {
        return OUT_OF_MAP;
    }
    Vec3i id_g, id_l;
    posToGlobalIndex(pos, id_g);
    return getGridType(id_g);
}

double ProbMap::getMapValue(const Vec3f &pos) const
{
    if (!insideLocalMap(pos))
    {
        return 0;
    }
    return occupancy_buffer_[getHashIndexFromPos(pos)];
}

void ProbMap::boxSearch(const Vec3f &_box_min, const Vec3f &_box_max, const GridType &gt,
                        vec_E<Vec3f> &out_points) const
{
    out_points.clear();
    if (map_empty_)
    {
        cout << YELLOW << " -- [ROG] Map is empty, cannot perform box search." << RESET << endl;
        return;
    }
    if ((_box_max - _box_min).minCoeff() <= 0)
    {
        cout << YELLOW << " -- [ROG] Box search failed, box size is zero." << RESET << endl;
        return;
    }
    Vec3f box_min_d = _box_min, box_max_d = _box_max;
    boundBoxByLocalMap(box_min_d, box_max_d);
    if ((box_max_d - box_min_d).minCoeff() <= 0)
    {
        cout << YELLOW << " -- [ROG] Box search failed, box size is zero." << RESET << endl;
        return;
    }
    Vec3i box_min_id_g, box_max_id_g;
    posToGlobalIndex(box_min_d, box_min_id_g);
    posToGlobalIndex(box_max_d, box_max_id_g);
    Vec3i box_size = box_max_id_g - box_min_id_g;
    if (gt == UNKNOWN)
    {
        out_points.reserve(box_size.prod());
        for (int i = box_min_id_g.x() + 1; i < box_max_id_g.x(); i++)
        {
            for (int j = box_min_id_g.y() + 1; j < box_max_id_g.y(); j++)
            {
                for (int k = box_min_id_g.z() + 1; k < box_max_id_g.z(); k++)
                {
                    Vec3i id_g(i, j, k);
                    if (isUnknown(id_g))
                    {
                        Vec3f pos;
                        globalIndexToPos(id_g, pos);
                        out_points.push_back(pos);
                    }
                }
            }
        }
    }
    else if (gt == OCCUPIED)
    {
        out_points.reserve(box_size.prod() / 3);
        for (int i = box_min_id_g.x() + 1; i < box_max_id_g.x(); i++)
        {
            for (int j = box_min_id_g.y() + 1; j < box_max_id_g.y(); j++)
            {
                for (int k = box_min_id_g.z() + 1; k < box_max_id_g.z(); k++)
                {
                    Vec3i id_g(i, j, k);
                    if (isOccupied(id_g))
                    {
                        Vec3f pos;
                        globalIndexToPos(id_g, pos);
                        out_points.push_back(pos);
                    }
                }
            }
        }
    }
    else if (gt == FRONTIER)
    {
        out_points.reserve(box_size.prod() / 3);
        for (int i = box_min_id_g.x() + 1; i < box_max_id_g.x(); i++)
        {
            for (int j = box_min_id_g.y() + 1; j < box_max_id_g.y(); j++)
            {
                for (int k = box_min_id_g.z() + 1; k < box_max_id_g.z(); k++)
                {
                    Vec3i id_g(i, j, k);
                    if (isFrontier(id_g))
                    {
                        Vec3f pos;
                        globalIndexToPos(id_g, pos);
                        out_points.push_back(pos);
                    }
                }
            }
        }
    }
    else
    {
        throw std::runtime_error(" -- [ROG-Map] Box search does not support KNOWN_FREE.");
    }
}

void ProbMap::boundBoxByLocalMap(Vec3f &box_min, Vec3f &box_max) const
{
    if ((box_max - box_min).minCoeff() <= 0)
    {
        box_min = box_max;
        cout << RED << "-- [ROG] Bound box is invalid." << RESET << endl;
        return;
    }

    box_min = box_min.cwiseMax(local_map_bound_min_d_);
    box_max = box_max.cwiseMin(local_map_bound_max_d_);
    box_max.z() = std::min(box_max.z(), cfg_.virtual_ceil_height);
    box_min.z() = std::max(box_min.z(), cfg_.virtual_ground_height);
}

void ProbMap::resetCell(const int &hash_id)
{
    float &ret = occupancy_buffer_[hash_id];
    if (isOccupied(ret))
    {
        /// if current state is occupied
        Vec3f pos;
        hashIdToPos(hash_id, pos);
        if (cfg_.esdf_en)
        {
            esdf_map_->updateGridCounter(pos, OCCUPIED, UNKNOWN);
        }
    }
    else if (isKnownFree(ret))
    {
        /// if current state is free
        Vec3f pos;
        hashIdToPos(hash_id, pos);
        if (cfg_.esdf_en)
        {
            esdf_map_->updateGridCounter(pos, KNOWN_FREE, UNKNOWN);
        }
        if (cfg_.frontier_extraction_en)
        {
            Vec3i id_g;
            posToGlobalIndex(pos, id_g);
            if (cfg_.frontier_extraction_en)
            {
                fcnt_map_->updateFrontierCounter(id_g, false);
            }
        }
    }
    else
    {
        // nothing need to do
    }
    ret = 0;
    last_update_time_cnt_buffer_[hash_id] = 0;
}

void ProbMap::probabilisticMapFromCache()
{
    auto &cache_vec = raycast_data_.update_cache_id_g;

    for (size_t i = 0; i < cache_vec.size(); ++i)
    {
        const Vec3i &cur_id_g = cache_vec[i];
        Vec3i id_l;
        globalIndexToLocalIndex(cur_id_g, id_l);
        const int hash_id = getLocalIndexHash(id_l);
        Vec3f pos;
        globalIndexToPos(cur_id_g, pos);

        const int hit = raycast_data_.hit_cnt[hash_id];
        const int total = raycast_data_.operation_cnt[hash_id];
        raycast_data_.hit_cnt[hash_id] = 0;
        raycast_data_.operation_cnt[hash_id] = 0;

        if (hit > 0)
        {
            hitPointUpdate(pos, hash_id, hit);
        }
        else
        {
            missPointUpdate(pos, hash_id, total - hit);
        }
    }
    cache_vec.clear();
}

void ProbMap::hitPointUpdate(const Vec3f &pos, const int &hash_id, const int &hit_num)
{
    float &ret = occupancy_buffer_[hash_id];
    last_update_time_cnt_buffer_[hash_id] = time_cnt_;
    GridType from_type = UNDEFINED;

    if (isOccupied(ret))
    {
        from_type = GridType::OCCUPIED;
    }
    else if (isKnownFree(ret))
    {
        from_type = GridType::KNOWN_FREE;
    }
    else
    {
        from_type = GridType::UNKNOWN;
    }

    ret += cfg_.l_hit * hit_num;
    if (ret > cfg_.l_max)
    {
        ret = cfg_.l_max;
    }

    GridType to_type;
    if (isOccupied(ret))
    {
        to_type = GridType::OCCUPIED;
    }
    else if (isKnownFree(ret))
    {
        to_type = GridType::KNOWN_FREE;
    }
    else
    {
        to_type = GridType::UNKNOWN;
    }

    if (from_type != to_type)
    {
        Vec3f center_pos;
        Vec3i id_g;
        posToGlobalIndex(pos, id_g);
        globalIndexToPos(id_g, center_pos);
        if (cfg_.esdf_en)
        {
            esdf_map_->updateGridCounter(center_pos, from_type, to_type);
        }
        if (cfg_.frontier_extraction_en && from_type == KNOWN_FREE)
        {
            Vec3i id_g;
            posToGlobalIndex(pos, id_g);
            fcnt_map_->updateFrontierCounter(id_g, false);
        }
    }
}

void ProbMap::missPointUpdate(const Vec3f &pos, const int &hash_id, const int &hit_num)
{
    float &ret = occupancy_buffer_[hash_id];
    // last_update_time_cnt_buffer_[hash_id] = time_cnt_;
    GridType from_type;
    if (isOccupied(ret))
    {
        from_type = GridType::OCCUPIED;
    }
    else if (isKnownFree(ret))
    {
        from_type = GridType::KNOWN_FREE;
    }
    else
    {
        from_type = GridType::UNKNOWN;
    }
    ret += cfg_.l_miss * hit_num;
    if (ret < cfg_.l_min)
    {
        ret = cfg_.l_min;
    }

    GridType to_type;
    if (isOccupied(ret))
    {
        to_type = GridType::OCCUPIED;
    }
    else if (isKnownFree(ret))
    {
        to_type = GridType::KNOWN_FREE;
    }
    else
    {
        to_type = GridType::UNKNOWN;
    }
    // Catch the jump edge
    if (from_type != to_type)
    {
        Vec3f center_pos;
        Vec3i id_g;
        posToGlobalIndex(pos, id_g);
        globalIndexToPos(id_g, center_pos);
        // Update inf map
        if (cfg_.esdf_en)
        {
            esdf_map_->updateGridCounter(center_pos, from_type, to_type);
        }

        if (cfg_.frontier_extraction_en && to_type == KNOWN_FREE)
        {
            Vec3i id_g;
            posToGlobalIndex(pos, id_g);
            fcnt_map_->updateFrontierCounter(id_g, true);
        }
    }
}

void ProbMap::raycastProcess(const PointCloud &input_cloud, const Vec3f &cur_odom,
                             const Vec3f &cur_odom_lidar)
{
    std::fill(frame_hit_mask_.begin(),frame_hit_mask_.end(),0);
    frame_hit_centers_.clear();
    frame_ray_hashes_.clear();
    // bounding box of updated region
    raycast_data_.cache_box_min = cur_odom;
    raycast_data_.cache_box_max = cur_odom;
    Vec3f raycast_box_min, raycast_box_max;

    {
        std::lock_guard<std::mutex> lck{raycast_data_.raycast_range_mtx};
        raycast_box_max = raycast_data_.local_update_box_max;
        raycast_box_min = raycast_data_.local_update_box_min;
    }

    /// Step 1; Raycast and add to update cache.
    const int &cloud_in_size = input_cloud.size();
    // 复用成员变量，避免每帧 heap 分配
    auto &raycasting_cloud = raycast_data_.raycasting_cloud;
    raycasting_cloud.clear();
    if (static_cast<int>(raycasting_cloud.capacity()) < cloud_in_size)
        raycasting_cloud.reserve(cloud_in_size);

    // 1) process all non-inf points, update occupied probability
    int temperol_cnt{0};
    TimeConsuming t_preprocess("preprocess_loop", false);
    for (const auto &pcl_p : input_cloud)
    {
        // 1.1) intensity filter
        if (cfg_.intensity_thresh > 0 && pcl_p.intensity < cfg_.intensity_thresh)
        {
            continue;
        }

        // 1.2) temporal filter
        if (temperol_cnt++ % cfg_.point_filt_num)
        {
            continue;
        }

        Vec3f p(pcl_p.x, pcl_p.y, pcl_p.z);
        if (!finiteCoordinate(p.x()) || !finiteCoordinate(p.y()) || !finiteCoordinate(p.z())) continue;
        Vec3i pt_id_g;

        // no raycasting, purely add occ pints
        if (!cfg_.raycasting_en)
        {
            if (insideLocalMap(p))
            {
                posToGlobalIndex(p, pt_id_g);
                insertUpdateCandidate(pt_id_g, true);
                const int hash=getHashIndexFromGlobalIndex(pt_id_g);
                if (!frame_hit_mask_[hash] && collect_ray_evidence_ &&
                    frame_hit_centers_.size() < static_cast<size_t>(cfg_.ray_evidence_max_hit))
                {
                    Vec3f center; globalIndexToPos(pt_id_g,center); frame_hit_centers_.push_back(center);
                }
                frame_hit_mask_[hash]=1;
                // record cache box size;
                raycast_data_.cache_box_min = raycast_data_.cache_box_min.cwiseMin(p);
                raycast_data_.cache_box_max = raycast_data_.cache_box_max.cwiseMax(p);
            }
            continue;
        }

        bool update_hit{true};
        // 1.3) filter for virtual ceil and ground
        if (p.z() > cfg_.virtual_ceil_height)
        {
            update_hit = false;
            // find the intersect point with the ceil
            const double dz = p.z() - cur_odom_lidar.z();
            const double scale = (cfg_.virtual_ceil_height-cur_odom_lidar.z()) / dz;
            if (scale <= 0.0 || scale > 1.0) continue;
            p = cur_odom_lidar + (p-cur_odom_lidar)*scale;
        }
        else if (p.z() < cfg_.virtual_ground_height)
        {
            update_hit = false;
            // find the intersect point with the ground
            const double dz = p.z() - cur_odom_lidar.z();
            const double scale = (cfg_.virtual_ground_height-cur_odom_lidar.z()) / dz;
            if (scale <= 0.0 || scale > 1.0) continue;
            p = cur_odom_lidar + (p-cur_odom_lidar)*scale;
        }

        // 1.4) bounding box filter
        // raycasting max
        const double sqr_dis = (p - cur_odom_lidar).squaredNorm();
        if (sqr_dis < cfg_.sqr_raycast_range_min) continue;
        if (sqr_dis > cfg_.sqr_raycast_range_max)
        {
            double k = cfg_.raycast_range_max / sqrt(sqr_dis);
            p = k * (p - cur_odom_lidar) + cur_odom_lidar;
            update_hit = false;
        }

        // local map bound
        if (((p - raycast_box_min).minCoeff() < 0) || ((p - raycast_box_max).maxCoeff() > 0))
        {
            // p = lineBoxIntersectPoint(p,
            //                           cur_odom,
            //                           raycast_box_min,
            //                           raycast_box_max);
            update_hit = false;
        }

        // record cache box size;
        raycast_data_.cache_box_min = raycast_data_.cache_box_min.cwiseMin(p);
        raycast_data_.cache_box_max = raycast_data_.cache_box_max.cwiseMax(p);

        // 1.5) 直接推入 raycasting_cloud，hit 端点记录
        posToGlobalIndex(p, pt_id_g);
        if (update_hit)
        {
            insertUpdateCandidate(pt_id_g, true);
            const int hash=getHashIndexFromGlobalIndex(pt_id_g);
            if (!frame_hit_mask_[hash] && collect_ray_evidence_ &&
                frame_hit_centers_.size() < static_cast<size_t>(cfg_.ray_evidence_max_hit))
            {
                Vec3f center; globalIndexToPos(pt_id_g,center); frame_hit_centers_.push_back(center);
            }
            frame_hit_mask_[hash]=1;
        }
        raycasting_cloud.push_back(p);
    }

    time_consuming_[5] = raycasting_cloud.size();
    time_consuming_[1] = t_preprocess.stop();

    const vec_Vec3f *raycasting_cloud_filtered_ptr = nullptr;

    if (cfg_.cloud_filter_en)
    {
        TimeConsuming t_filter("down_filter", false);
        cloud_filter_.setFrame(cur_odom_lidar);
        for (const auto &p_ : raycasting_cloud)
        {
            cloud_filter_.setPoint(p_);
        }
        raycasting_cloud_filtered_ptr = cloud_filter_.getFilteredCloud();
        time_consuming_[8] = cloud_filter_.getFilteredOutCount();
        time_consuming_[9] = raycasting_cloud_filtered_ptr->size();
        time_consuming_[7] = t_filter.stop();
    }
    else
    {
        raycasting_cloud_filtered_ptr = &raycasting_cloud;
    }

    const auto &raycasting_cloud_filtered = *raycasting_cloud_filtered_ptr;

    if (cfg_.raycasting_en)
    {
        TimeConsuming t_tbb("tbb_raycast", false);

        const size_t total_pts = raycasting_cloud_filtered.size();

        // 使用 thread_local raycaster，避免每线程分配
        tbb::enumerable_thread_specific<raycaster::RayCaster> thread_raycasters;

        // 并行 raycast 使用原子计数，首次触及列表在线程完成后合并。
        const size_t grain = std::max<size_t>(1, total_pts / (cfg_.tbb_max_thread_global * 2));

        // A ray counter may be touched by several workers. Atomic increments
        // preserve every miss; first-touch lists remain thread-local until join.
        tbb::enumerable_thread_specific<std::vector<Vec3i>> thread_touched;
        tbb::parallel_for(tbb::blocked_range<size_t>(0, total_pts, grain),
            [&](const tbb::blocked_range<size_t> &r)
            {
                auto &local_raycaster = thread_raycasters.local();
                auto &touched = thread_touched.local();
                local_raycaster.setResolution(cfg_.resolution);
                for (size_t i = r.begin(); i < r.end(); ++i)
                {
                    const Vec3f &p = raycasting_cloud_filtered[i];
                    if ((p-cur_odom_lidar).squaredNorm() <= 1e-16) continue;
                    Vec3f raycast_start = (p-cur_odom_lidar).normalized() *
                        cfg_.raycast_range_min + cur_odom_lidar;
                    if (!local_raycaster.setInput(raycast_start,p)) continue;
                    Vec3f ray_pt;
                    while (local_raycaster.step(ray_pt))
                    {
                        Vec3i id;
                        posToGlobalIndex(ray_pt,id);
                        if (!insideLocalMap(id)) break;
                        const int hash=getHashIndexFromGlobalIndex(id);
                        // A nearer return in the same scan occludes everything behind it.
                        if (frame_hit_mask_[hash]) break;
                        const auto previous=__atomic_fetch_add(
                            &raycast_data_.ray_cnt_buf[hash],uint32_t(1),__ATOMIC_RELAXED);
                        if (previous==0) touched.push_back(id);
                    }
                }
            });
        if (cfg_.use_dirty_indices)
            for (const auto &touched : thread_touched)
                for (const auto &id : touched)
                {
                    const int hash=getHashIndexFromGlobalIndex(id);
                    // Hit candidates already own a dirty-list entry.
                    if (raycast_data_.operation_cnt[hash]==0)
                        raycast_data_.update_cache_id_g.push_back(id);
                }

        time_consuming_[2] = t_tbb.stop();

        TimeConsuming t_global_scan("global_scan", false);
        const int buf_size = static_cast<int>(raycast_data_.ray_cnt_buf.size());
        int updated_voxel_cnt = 0; // 更新的voxel数量

        if (cfg_.use_dirty_indices)
        {
            // dirty indices
            for (const auto &id_g : raycast_data_.update_cache_id_g)
            {
                Vec3i id_l;
                globalIndexToLocalIndex(id_g, id_l);
                const int hash_id = getLocalIndexHash(id_l);
                Vec3f pos_g;
                hashIdToPos(hash_id, pos_g);
                missPointUpdate(pos_g, hash_id, raycast_data_.ray_cnt_buf[hash_id]);
                if (collect_ray_evidence_ && raycast_data_.ray_cnt_buf[hash_id] > 0 &&
                    !frame_hit_mask_[hash_id] && isKnownFree(occupancy_buffer_[hash_id]) &&
                    frame_ray_hashes_.size()<static_cast<size_t>(cfg_.ray_evidence_max_free))
                    frame_ray_hashes_.push_back(hash_id);
                raycast_data_.ray_cnt_buf[hash_id] = 0;
                ++updated_voxel_cnt;
            }
        }
        else
        {
            // for
            for (size_t i = 0; i < buf_size; ++i)
            {
                if (raycast_data_.ray_cnt_buf[i] == 0)
                    continue;

                ++updated_voxel_cnt;
                Vec3f pos_g;
                hashIdToPos(i, pos_g);
                missPointUpdate(pos_g, i, raycast_data_.ray_cnt_buf[i]);
                if (collect_ray_evidence_ && !frame_hit_mask_[i] && isKnownFree(occupancy_buffer_[i]) &&
                    frame_ray_hashes_.size()<static_cast<size_t>(cfg_.ray_evidence_max_free))
                    frame_ray_hashes_.push_back(i);

                raycast_data_.ray_cnt_buf[i] = 0;
            }
        }

        time_consuming_[3] = t_global_scan.stop();
        time_consuming_[6] = updated_voxel_cnt; // 记录更新的voxel数量
    }
}

void ProbMap::insertUpdateCandidate(const Vec3i &id_g, bool is_hit)
{
    const auto &hash_id = getHashIndexFromGlobalIndex(id_g);
    if (raycast_data_.operation_cnt[hash_id]++ == 0)
    {
        raycast_data_.update_cache_id_g.push_back(id_g);
    }
    if (is_hit)
    {
        ++raycast_data_.hit_cnt[hash_id];
    }
}

void ProbMap::updateLocalBox(const Vec3f &cur_odom)
{
    /* This function is only used for decide the local update range
     * and do not related to the map origin and map bound
     * the map origin and map bound is only update in [SlidingMap::mapSliding(const Vec3f &odom)]
     * */
    // The local map should be inside in index wise
    // update: the virtual floor and ceil should not influence the raycasting.
    // 2) local map size
    // The update box should follow odom.
    // The local map should follow current map center.
    std::lock_guard<std::mutex> lck(raycast_data_.raycast_range_mtx);

    Vec3i cur_odom_i;
    posToGlobalIndex(cur_odom, cur_odom_i);
    Vec3i local_updatebox_min_i, local_updatebox_max_i;

    if (cfg_.raycasting_en)
    {
        local_updatebox_max_i = cur_odom_i + cfg_.half_local_update_box_i;
        local_updatebox_min_i = cur_odom_i - cfg_.half_local_update_box_i;
    }

    globalIndexToPos(local_updatebox_min_i, raycast_data_.local_update_box_min);
    globalIndexToPos(local_updatebox_max_i, raycast_data_.local_update_box_max);

    // the local update box must inside the local map
    raycast_data_.local_update_box_max =
        raycast_data_.local_update_box_max.cwiseMin(local_map_bound_max_d_);
    raycast_data_.local_update_box_min =
        raycast_data_.local_update_box_min.cwiseMax(local_map_bound_min_d_);
}

void ProbMap::resetLocalMap()
{
    std::cout << BLUE << " -- [Prob-Map] Clear all local map." << RESET << std::endl;
    // Clear local map
    std::fill(occupancy_buffer_.begin(), occupancy_buffer_.end(), 0);
    std::fill(last_update_time_cnt_buffer_.begin(), last_update_time_cnt_buffer_.end(), 0);

    raycast_data_.update_cache_id_g.clear();
    raycast_data_.batch_update_counter = 0;
    std::fill(raycast_data_.operation_cnt.begin(), raycast_data_.operation_cnt.end(), 0);
    std::fill(raycast_data_.hit_cnt.begin(), raycast_data_.hit_cnt.end(), 0);
    std::fill(raycast_data_.ray_cnt_buf.begin(), raycast_data_.ray_cnt_buf.end(), 0);
}
