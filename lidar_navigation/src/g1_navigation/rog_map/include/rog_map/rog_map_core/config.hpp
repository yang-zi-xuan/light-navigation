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

// ROG-Map 参数读取与派生量计算。
// Config 在 ROGMap 构造时从 ROS 2 节点参数读取全部 rog_map.* 参数，参数名前缀默认为 rog_map。
// 读取完成后换算出建图用的派生量：对数几率阈值、各层地图的半尺寸（栅格数）、
// 射线投射局部更新盒的栅格数，以及膨胀用的球形邻域偏移表。
// 参数取值见 navigation_bringup/config/rog_map_param.yaml，坐标均为 map 系，长度单位 m。

#pragma once

#include <utils/common_lib.hpp>
#include <cstring>

namespace rog_map
{
using std::string;
using std::vector;
#define RM_UNKNOWN_FLAG (-99999)
typedef pcl::PointXYZI PclPoint;
typedef pcl::PointCloud<PclPoint> PointCloud;

class Config
{
  private:
    // 读取标量参数 param_name 到 param_value。参数尚未声明时先以 default_value 声明，
    // 读取后在终端打印参数全名与取值。
    // 读取失败时回退为 default_value，required 为 true 的参数缺失时抛出 std::invalid_argument。
    template <class T>
    bool LoadParam(const std::string &param_name, T &param_value, T default_value,
                   bool required = false)
    {
        bool has_param = nh_->has_parameter(param_name);
        if (!has_param)
        {
            nh_->declare_parameter(param_name, default_value);
        }
        if (nh_->get_parameter(param_name, param_value))
        {
            printf("\033[0;32m Load param %s succes: \033[0;0m",
                   (nh_->get_namespace() + std::string("/") + param_name).c_str());
            std::cout << param_value << std::endl;
            return true;
        }
        else
        {
            printf("\033[0;33m Load param %s failed, use default value: \033[0;0m",
                   (nh_->get_namespace() + std::string("/") + param_name).c_str());
            param_value = default_value;
            std::cout << param_value << std::endl;
            if (required)
            {
                throw std::invalid_argument(
                    string("Required param " +
                           (nh_->get_namespace() + std::string("/") + param_name) + " not found"));
            }
            return false;
        }
    }

    // 数组参数的重载，处理流程与标量版本相同，打印时逐项输出数组元素。
    template <class T>
    bool LoadParam(const std::string &param_name, std::vector<T> &param_value,
                   std::vector<T> default_value, bool required = false)
    {
        if (!nh_->has_parameter(param_name))
        {
            nh_->declare_parameter(param_name, default_value);
        }
        if (nh_->get_parameter(param_name, param_value))
        {
            printf("\033[0;32m Load param %s succes: \033[0;0m",
                   (nh_->get_namespace() + std::string("/") + param_name).c_str());
            for (const auto &val : param_value)
            {
                std::cout << val << " ";
            }
            std::cout << std::endl;
            return true;
        }
        else
        {
            printf("\033[0;33m Load param %s failed, use default value: \033[0;0m",
                   (nh_->get_namespace() + std::string("/") + param_name).c_str());
            param_value = default_value;
            for (const auto &val : param_value)
            {
                std::cout << val << " ";
            }
            std::cout << std::endl;
            if (required)
            {
                throw std::invalid_argument(
                    string("Required param " +
                           (nh_->get_namespace() + std::string("/") + param_name) + " not found"));
            }
            return false;
        }
    }

  public:
    // 默认构造不读取参数，供成员变量先声明、后用 Config(nh) 赋值的场景使用。
    Config(){};

    // 从节点参数读取全部配置，name_space 为参数名前缀，参数全名形如 rog_map.resolution。
    // 处理顺序：ESDF，PCD 预载，地图滑动，点云滤波，ROS 回调话题，可视化，分辨率与膨胀，
    // 点云降采样，射线投射，虚拟地面与天花板。
    // 随后调用 resetMapSize 换算栅格尺寸，最后计算对数几率阈值和球形邻域表。
    // 三维数组参数长度非法时记录错误并直接退出进程。
    Config(const std::shared_ptr<rclcpp::Node> &nh, const string &name_space = "rog_map") : nh_(nh)
    {
        std::cout << " -- [ROG Config] Current namespace: " << nh->get_namespace() << std::endl;
        // ESDF 参数。esdf.enable 为 true 时 esdf.local_update_box 必须有 3 个元素 [x, y, z]，表示
        // ESDF 更新盒边长，单位 m。
        LoadParam(name_space + ".esdf.resolution", esdf_resolution, 0.2, false);
        LoadParam(name_space + ".esdf.enable", esdf_en, false, false);
        vector<double> temp_esdf_update_box;
        LoadParam(name_space + ".esdf.local_update_box", temp_esdf_update_box, temp_esdf_update_box,
                  false);

        if (esdf_en)
        {
            if (temp_esdf_update_box.size() != 3)
            {
                RCLCPP_ERROR(nh_->get_logger(), "Fix map origin size is not 3!");
                exit(-1);
            }
            else
            {
                esdf_local_update_box = Vec3f(temp_esdf_update_box[0], temp_esdf_update_box[1],
                                              temp_esdf_update_box[2]);
            }
        }

        // load_pcd_en 为 true 时读取 pcd_name 指定的点云文件，在 ROGMap
        // 构造末尾一次性写入占据信息。
        LoadParam(name_space + ".load_pcd_en", load_pcd_en, false, false);
        if (load_pcd_en)
        {
            LoadParam(name_space + ".pcd_name", pcd_name, string("map.pcd"), false);
        }

        // 地图滑动。map_sliding.threshold 为触发滑动的位移阈值，单位 m。
        LoadParam(name_space + ".map_sliding.enable", map_sliding_en, true, false);
        LoadParam(name_space + ".map_sliding.threshold", map_sliding_thresh, -1.0, false);

        // fix_map_origin 为关闭地图滑动时的固定地图原点 [x, y, z]，单位 m。
        vector<double> temp_fix_origin;
        LoadParam(name_space + ".fix_map_origin", temp_fix_origin, vector<double>{0, 0, 0}, false);
        if (temp_fix_origin.size() != 3)
        {
            RCLCPP_ERROR(nh_->get_logger(), "Fix map origin size is not 3!");
            exit(-1);
        }
        else
        {
            fix_map_origin = Vec3f(temp_fix_origin[0], temp_fix_origin[1], temp_fix_origin[2]);
        }

        // 前沿提取开关；fading_time_cnt 为栅格距上次命中超过该帧数后被遗忘；tbb_max_thread_global
        // 为 TBB 最大并行线程数。
        LoadParam(name_space + ".frontier_extraction_en", frontier_extraction_en, false, false);
        LoadParam(name_space + ".fading_time_cnt", fading_time_cnt, 1000000, false);
        LoadParam(name_space + ".tbb_max_thread_global", tbb_max_thread_global, 4, false);
        LoadParam(name_space + ".ray_evidence.max_rate_hz", ray_evidence_max_rate_hz, 10.0, false);
        LoadParam(name_space + ".ray_evidence.max_free_voxels", ray_evidence_max_free, 20000, false);
        LoadParam(name_space + ".ray_evidence.max_hit_voxels", ray_evidence_max_hit, 40000, false);
        uint64_t rate_bits;std::memcpy(&rate_bits,&ray_evidence_max_rate_hz,sizeof(rate_bits));
        if ((rate_bits & UINT64_C(0x7ff0000000000000))==UINT64_C(0x7ff0000000000000) ||
            ray_evidence_max_rate_hz <= 0.0 || ray_evidence_max_free < 0 || ray_evidence_max_free > 60000 ||
            ray_evidence_max_hit < 0 || ray_evidence_max_hit > 60000 ||
            ray_evidence_max_free + ray_evidence_max_hit > 60000)
            throw std::invalid_argument("Invalid ray_evidence rate or voxel limits");
        // 点云球面角度降采样滤波器参数，对应 CloudFilter。
        LoadParam(name_space + ".cloud_filter.cloud_filter_en", cloud_filter_en, false, false);
        LoadParam(name_space + ".cloud_filter.cloud_filter_h_num", cloud_filter_h_num, 360, false);
        LoadParam(name_space + ".cloud_filter.cloud_filter_v_num", cloud_filter_v_num, 60, false);
        LoadParam(name_space + ".cloud_filter.cloud_filter_elev_min", cloud_filter_elev_min, -30.0f,
                  false);
        LoadParam(name_space + ".cloud_filter.cloud_filter_elev_max", cloud_filter_elev_max, 30.0f,
                  false);

        // ROS 回调参数。启用后 ROGMap 自行订阅点云与两路里程计；odom_timeout 为里程计过期时间，
        // 单位 s，点云到达时里程计超过该时间未更新则丢弃该帧。
        LoadParam(name_space + ".ros_callback.enable", ros_callback_en, false, false);
        LoadParam(name_space + ".ros_callback.cloud_topic", cloud_topic,
                  string("/cloud_registered"), false);
        LoadParam(name_space + ".ros_callback.odom_topic", odom_topic,
                  string("/Odometry_base_link"), false);
        LoadParam(name_space + ".ros_callback.odom_lidar_topic", odom_lidar_topic,
                  string("/Odometry_Lidar_base_link"), false);
        LoadParam(name_space + ".ros_callback.odom_timeout", odom_timeout, 0.05, false);

        // 可视化参数。range 为以机器人为中心的可视化盒边长 [x, y, z]，单位 m，任一分量不大于 0
        // 时关闭可视化；time_rate 为发布频率，单位 Hz。
        // frame_id 与 frame_rate 在读入后没有被其它代码引用。
        LoadParam(name_space + ".visualization.enable", visualization_en, false, false);
        LoadParam(name_space + ".visualization.use_dynamic_reconfigure", use_dynamic_reconfigure,
                  false, false);
        LoadParam(name_space + ".visualization.pub_unknown_map_en", pub_unknown_map_en, false,
                  false);
        LoadParam(name_space + ".visualization.frame_id", frame_id, string("world"), false);
        LoadParam(name_space + ".visualization.time_rate", viz_time_rate, 0.0, false);
        LoadParam(name_space + ".visualization.frame_rate", viz_frame_rate, 0, false);
        vector<double> temp_vis_range;
        LoadParam(name_space + ".visualization.range", temp_vis_range, vector<double>{0, 0, 0},
                  false);
        if (temp_vis_range.size() != 3)
        {
            RCLCPP_ERROR(nh_->get_logger(), "Visualization range size is not 3!");
            exit(-1);
        }
        else
        {
            visualization_range = Vec3f(temp_vis_range[0], temp_vis_range[1], temp_vis_range[2]);
            if (visualization_range.minCoeff() <= 0)
            {
                std::cout << " -- [ROG] Visualization range is not set, visualization is disabled"
                          << std::endl;
                visualization_en = false;
            }
        }

        // resolution 为概率地图栅格边长，inflation_resolution 为膨胀地图栅格边长，单位 m。
        LoadParam(name_space + ".resolution", resolution, 0.1, false);
        LoadParam(name_space + ".inflation_resolution", inflation_resolution, 0.1, false);
        // 膨胀分辨率不得小于栅格分辨率，否则无法按整数倍划分。
        if (resolution > inflation_resolution)
        {
            RCLCPP_ERROR(nh_->get_logger(),
                         "The inflation resolution should be equal or larger than the resolution!");
            exit(-1);
        }
        //    int scale = floor(inflation_resolution / resolution / 2);
        //    inflation_resolution = resolution * (scale * 2 + 1);
        //    ROS_ERROR("The inflation resolution is set to %f", inflation_resolution);

        // 未知区域膨胀参数。
        LoadParam(name_space + ".unk_inflation_en", unk_inflation_en, false, false);
        LoadParam(name_space + ".unk_inflation_step", unk_inflation_step, 1, false);

        // inflation_step 为占据膨胀半径，单位为膨胀栅格数；intensity_thresh 大于 0
        // 时丢弃强度低于该值的点。
        LoadParam(name_space + ".inflation_step", inflation_step, 1, false);
        LoadParam(name_space + ".intensity_thresh", intensity_thresh, -1, false);

        // map_size 为局部滑动地图的边长 [x, y, z]，单位 m，resetMapSize 会将其取整到栅格数。
        vector<double> temp_map_size;
        LoadParam(name_space + ".map_size", temp_map_size, vector<double>{10, 10, 0}, false);
        if (temp_map_size.size() != 3)
        {
            RCLCPP_ERROR(nh_->get_logger(), "Map size dimension is not 3!");
            exit(-1);
        }
        map_size_d = Vec3f(temp_map_size[0], temp_map_size[1], temp_map_size[2]);

        // 时间降采样：每 point_filt_num 个点保留 1 个，小于 1 时按 1 处理。
        LoadParam(name_space + ".point_filt_num", point_filt_num, 2, false);
        if (point_filt_num <= 0)
        {
            std::cout
                << " -- [ROG] point_filt_num should be larger or equal than 1, it is set to 1 now."
                << std::endl;
            point_filt_num = 1;
        }

        // 去重体素边长，单位 m，不大于 0 时取 resolution。读入后仅换算出倒数 inv_dedup_voxel_size，
        // rog_map 其余源码没有使用这两个值。
        LoadParam(name_space + ".dedup_voxel_size", dedup_voxel_size, 0.0, false);
        if (dedup_voxel_size <= 0.0)
        {
            dedup_voxel_size = resolution;
        }
        inv_dedup_voxel_size = 1.0 / dedup_voxel_size;

        // 射线投射参数。raycasting.enable 为 false 时只写入命中点，不更新空闲区域。
        // batch_update_size 为每累计多少帧点云合并更新一次概率；unk_thresh 仅在 ESDF
        // 计数地图中使用。
        LoadParam(name_space + ".raycasting.enable", raycasting_en, true, false);
        LoadParam(name_space + ".raycasting.use_dirty_indices", use_dirty_indices, false, false);
        LoadParam(name_space + ".raycasting.batch_update_size", batch_update_size, 1, false);
        if (batch_update_size <= 0)
        {
            std::cout
                << " -- [ROG] batch_update_size should be larger or equal than 1, it is set to 1 now."
                << std::endl;
            batch_update_size = 1;
        }
        // p_hit、p_miss、p_min、p_max、p_occ、p_free 均为概率，取值 (0, 1)，下面换算为对数几率。
        LoadParam(name_space + ".raycasting.unk_thresh", unk_thresh, 0.70, false);
        LoadParam(name_space + ".raycasting.p_hit", p_hit, 0.70f, false);
        LoadParam(name_space + ".raycasting.p_miss", p_miss, 0.70f, false);
        LoadParam(name_space + ".raycasting.p_min", p_min, 0.12f, false);
        LoadParam(name_space + ".raycasting.p_max", p_max, 0.97f, false);
        LoadParam(name_space + ".raycasting.p_occ", p_occ, 0.80f, false);
        LoadParam(name_space + ".raycasting.p_free", p_free, 0.30f, false);

        // ray_range 为 [最小, 最大] 射线距离，单位 m：近处盲区不更新，
        // 超过最大距离的点被截断到最大距离且不作为命中。
        vector<double> temp_ray_range;
        LoadParam(name_space + ".raycasting.ray_range", temp_ray_range, vector<double>{0.3, 10},
                  false);
        if (temp_ray_range.size() != 2)
        {
            RCLCPP_ERROR(nh_->get_logger(), "Ray range size is not 2!");
            exit(-1);
        }
        raycast_range_min = temp_ray_range[0];
        raycast_range_max = temp_ray_range[1];
        sqr_raycast_range_max = raycast_range_max * raycast_range_max;
        sqr_raycast_range_min = raycast_range_min * raycast_range_min;
        // local_update_box 为以里程计位置为中心的射线更新盒边长 [x, y, z]，单位 m，
        // 盒外的点只截断射线，不写入命中。
        vector<double> update_box;
        LoadParam(name_space + ".raycasting.local_update_box", update_box,
                  vector<double>{999, 999, 999}, false);
        if (update_box.size() != 3)
        {
            RCLCPP_ERROR(nh_->get_logger(), "Update box size is not 3!");
            exit(-1);
        }
        local_update_box_d = Vec3f(update_box[0], update_box[1], update_box[2]);

        // 虚拟地面与天花板的 z 坐标，单位 m。位置超出该范围时概率地图按占据处理，
        // 超出范围的点云不写入命中。
        LoadParam(name_space + ".virtual_ground_height", virtual_ground_height, -0.1, false);
        LoadParam(name_space + ".virtual_ceil_height", virtual_ceil_height, -0.1, false);

        // 按分辨率、膨胀步长与 map_size 换算并对齐各层地图的栅格尺寸。
        resetMapSize();

        // 概率转对数几率，l = ln(p / (1 - p))。栅格存储对数几率，命中时加 l_hit，未命中时加
        // l_miss，并截断在 [l_min, l_max]。
        // 栅格低于 l_free 判为空闲，不低于 l_occ 判为占据，其余为未知。
#define logit(x) (log((x) / (1 - (x))))
        l_hit = logit(p_hit);
        l_miss = logit(p_miss);
        l_min = logit(p_min);
        l_max = logit(p_max);
        l_occ = logit(p_occ);
        l_free = logit(p_free);

        // 达到空闲阈值所需的连续未命中次数 n_free 与达到占据阈值所需的连续命中次数 n_occ，
        // 只用于打印。
        int n_free = ceil(l_free / l_miss);
        int n_occ = ceil(l_occ / l_hit);

        std::cout << "\t[ROG] n_free: " << n_free << std::endl;
        std::cout << "\t[ROG] n_occ: " << n_occ << std::endl;

        std::cout << "\t[ROG] l_hit: " << l_hit << std::endl;
        std::cout << "\t[ROG] l_miss: " << l_miss << std::endl;
        std::cout << "\t[ROG] l_min: " << l_min << std::endl;
        std::cout << "\t[ROG] l_max: " << l_max << std::endl;
        std::cout << "\t[ROG] l_occ: " << l_occ << std::endl;
        std::cout << "\t[ROG] l_free: " << l_free << std::endl;

        // 膨胀用球形邻域偏移表，范围为 inflation_step 个栅格，按到中心的距离升序排列。
        // inflation_step 为 1 时取完整的 3x3x3 立方体。
        // 该表由 InfMap 使用。
        for (int dx = -inflation_step; dx <= inflation_step; dx++)
        {
            for (int dy = -inflation_step; dy <= inflation_step; dy++)
            {
                for (int dz = -inflation_step; dz <= inflation_step; dz++)
                {
                    if (inflation_step == 1 ||
                        dx * dx + dy * dy + dz * dz <= inflation_step * inflation_step)
                    {
                        spherical_neighbor.emplace_back(dx, dy, dz);
                    }
                }
            }
        }
        std::sort(spherical_neighbor.begin(), spherical_neighbor.end(),
                  [](const Vec3i &a, const Vec3i &b)
                  {
                      return a.norm() < b.norm();
                  });

        if (unk_inflation_en)
        {
            unk_spherical_neighbor.clear();
            // 未知区域膨胀以同样方式生成 unk_spherical_neighbor。
            for (int dx = -unk_inflation_step; dx <= unk_inflation_step; dx++)
            {
                for (int dy = -unk_inflation_step; dy <= unk_inflation_step; dy++)
                {
                    for (int dz = -unk_inflation_step; dz <= unk_inflation_step; dz++)
                    {
                        if (unk_inflation_step == 1 ||
                            dx * dx + dy * dy + dz * dz <= unk_inflation_step * unk_inflation_step)
                        {
                            unk_spherical_neighbor.emplace_back(dx, dy, dz);
                        }
                    }
                }
            }
            std::sort(unk_spherical_neighbor.begin(), unk_spherical_neighbor.end(),
                      [](const Vec3i &a, const Vec3i &b)
                      {
                          return a.norm() < b.norm();
                      });
        }
    }

    // ESDF 开关、局部更新盒边长（m）与 ESDF 分辨率（m）。
    bool esdf_en{false};
    Vec3f esdf_local_update_box;
    double esdf_resolution;

    // 预载 PCD 开关、可视化是否使用动态参数盒、PCD 文件路径。
    bool load_pcd_en{false};
    bool use_dynamic_reconfigure{false};
    string pcd_name{"map.pcd"};

    // 概率地图与膨胀地图的栅格边长，单位 m。resetMapSize 之后 inflation_resolution 被调整为
    // resolution 的奇数倍。
    double resolution, inflation_resolution;
    int inflation_step;
    // 射线更新盒的边长与半边长，单位 m，以及对应的栅格数。resetMapSize 之后边长被取整为奇数个栅格。
    Vec3f local_update_box_d, half_local_update_box_d;
    Vec3i local_update_box_i, half_local_update_box_i;
    // 局部地图边长与半边长，单位 m；其后是膨胀地图、概率地图、前沿计数地图的半尺寸，
    // 单位为各自的栅格数。
    Vec3f map_size_d, half_map_size_d;
    Vec3i inf_half_map_size_i, half_map_size_i, fro_half_map_size_i;
    // 虚拟天花板与地面的 z 坐标，单位 m；virtual_*_id_g 是对应的全局栅格索引，仅在 InfMap
    // 构造时写入。
    double virtual_ceil_height, virtual_ground_height;
    int virtual_ceil_height_id_g, virtual_ground_height_id_g;

    // 可视化、前沿提取、射线投射、ROS 回调、未知区域发布的开关。
    bool visualization_en{false}, frontier_extraction_en{false}, raycasting_en{true},
        ros_callback_en{false}, pub_unknown_map_en{false};

    // 膨胀邻域偏移表，单位为膨胀栅格数。
    std::vector<Vec3i> spherical_neighbor;
    std::vector<Vec3i> unk_spherical_neighbor;

    /* global settings */
    int tbb_max_thread_global;
    double ray_evidence_max_rate_hz;
    int ray_evidence_max_free, ray_evidence_max_hit;
    // 2D 球面角度降采样滤波器参数
    bool cloud_filter_en;        ///< 是否启用点云过滤器
    int cloud_filter_h_num;      ///< 水平方向桶数（方位角 0~360°）
    int cloud_filter_v_num;      ///< 垂直方向桶数（俯仰角 FOV 内）
    float cloud_filter_elev_min; ///< 俯仰角下界（度），如 -30.0
    float cloud_filter_elev_max; ///< 俯仰角上界（度），如  30.0
    /* intensity noise filter */
    // 点云强度阈值，大于 0 时过滤强度低于该值的点。
    int intensity_thresh;
    // 可视化参数 visualization.frame_id，读入后没有被引用，输出消息的 frame 固定为 map。
    string frame_id;
    // 地图滑动开关与关闭滑动时的固定原点；点云、里程计、雷达里程计的话题名；遗忘帧数。
    bool map_sliding_en{true};
    Vec3f fix_map_origin;
    string odom_topic, cloud_topic, odom_lidar_topic;
    int fading_time_cnt;
    // 概率更新参数：射线距离范围（m）及其平方，时间降采样倍数，批量更新帧数，命中概率与对数几率。
    double raycast_range_min, raycast_range_max;
    double sqr_raycast_range_min, sqr_raycast_range_max;
    int point_filt_num, batch_update_size;
    bool use_dirty_indices;  ///< 是否使用 dirty indices (update_cache_id_g) 进行增量更新
    double dedup_voxel_size; ///< voxel 级去重体素大小（m），默认等于地图分辨率
    double inv_dedup_voxel_size; ///< 1.0 / dedup_voxel_size，预计算
    float p_hit, p_miss, p_min, p_max, p_occ, p_free;
    float l_hit, l_miss, l_min, l_max, l_occ, l_free;

    /* for unknown inflation */
    bool unk_inflation_en{false};
    int unk_inflation_step{0};

    // 里程计超时，单位 s。可视化范围 [x, y, z]，单位 m。可视化发布频率，单位 Hz。
    double odom_timeout;
    Vec3f visualization_range;
    double viz_time_rate;
    int viz_frame_rate;

    // ESDF 计数地图的未知判定比例，取值 [0, 1]；地图滑动阈值，单位 m。
    double unk_thresh;
    double map_sliding_thresh;

    void resetMapSize()
    {

        int inflation_ratio = ceil(inflation_resolution / resolution);

#ifdef ORIGIN_AT_CENTER
        // ORIGIN_AT_CENTER 下原点位于栅格中心，膨胀倍率必须是奇数才能让膨胀栅格以原点栅格为中心对
        // 称。
        if (inflation_ratio % 2 == 0)
        {
            inflation_ratio += 1;
        }
        std::cout << BLUE << "  [RM-Config] inflation_ratio: " << inflation_ratio << std::endl;
#endif

        // 膨胀分辨率对齐为 resolution 的整数倍。
        inflation_resolution = resolution * inflation_ratio;
        std::cout << GREEN << "  [RM-Config] inflation_resolution: " << inflation_resolution
                  << std::endl;

        half_map_size_d = map_size_d / 2;

        // 1) 膨胀地图半尺寸（栅格数）：map_size 的一半除以膨胀分辨率取整，再加 max_step + 1
        //    个栅格作为膨胀余量，max_step 取 inflation_step 与未知膨胀步长中较大者。
        int max_step = 0;
        if (!unk_inflation_en)
        {
            max_step = inflation_step;
        }
        else
        {
            max_step = std::max(inflation_step, unk_inflation_step);
        }
        inf_half_map_size_i =
            (half_map_size_d / inflation_resolution).cast<int>() + (max_step + 1) * Vec3i::Ones();

        // 2) 概率地图半尺寸：膨胀地图半尺寸去掉余量后乘以膨胀倍率，
        //    因此概率地图总比膨胀地图小一圈。
        half_map_size_i = (inf_half_map_size_i - (max_step + 1) * Vec3i::Ones()) * inflation_ratio;

        // 3) 前沿计数地图半尺寸比概率地图大 1 个栅格。
        if (frontier_extraction_en)
        {
            fro_half_map_size_i = half_map_size_i + Vec3i::Constant(1);
        }

        // 4) 按取整后的栅格数反算 map_size_d 与 half_map_size_d。
        map_size_d = (half_map_size_i * 2 + Vec3i::Constant(1)).cast<double>() * resolution;
        half_map_size_d = map_size_d / 2;

        // 5) 射线更新盒：半边长取整为栅格数，全边长取 2 倍加 1，保证为奇数，再反算
        //    local_update_box_d。
        // 
        half_local_update_box_d = local_update_box_d / 2;
        half_local_update_box_i = (half_local_update_box_d / resolution).cast<int>();
        local_update_box_i = half_local_update_box_i * 2 + Vec3i::Constant(1);
        local_update_box_d = local_update_box_i.cast<double>() * resolution;
    }

    std::shared_ptr<rclcpp::Node> nh_;
};

}
