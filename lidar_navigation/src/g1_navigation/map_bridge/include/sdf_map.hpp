#ifndef SDF_MAP_HPP
#define SDF_MAP_HPP

#include "fiesta.hpp"

#include <vector>
#include <limits>
#include <cmath>
#include <algorithm>
#include <atomic>

#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/blocked_range2d.h>

namespace sdf_map
{
inline constexpr double infinity_ = std::numeric_limits<double>::infinity();

class SDFMap
{
  public:
    SDFMap() = default;

    SDFMap(const Eigen::Vector2i &size, const Eigen::Vector2d &origin, const double &cellScale,
           const double &esdf_eps_, const int &parallel_thereshold_)
        : mapSize(size), origin(origin), scale(cellScale), cellNum(size.prod()),
          sdf(cellNum, infinity_), closest_obstacle_(cellNum, Eigen::Vector2i(-1, -1)),
          closest_obstacle_inv_(cellNum, Eigen::Vector2i(-1, -1)), obstacles(cellNum, 0),
          esdf_(mapSize, scale), inv_esdf_(mapSize, scale), esdf_eps(esdf_eps_), fix_count(0),
          parallel_thereshold(parallel_thereshold_)
    {
        global_x_lower = origin.x();
        global_x_upper = origin.x() + size.x() * scale;
        global_y_lower = origin.y();
        global_y_upper = origin.y() + size.y() * scale;
    }
    Eigen::Vector2i mapSize; /**< 地图尺寸，以网格数计 */
    Eigen::Vector2d origin;  /**< 地图原点 */
    double scale;            /**< 每个格子的实际尺寸 */
    int cellNum;             /**< 总格子数 */
    std::vector<double> sdf; /**< 每个格子的 SDF 值 */
  public:
    std::vector<Eigen::Vector2i> closest_obstacle_;
    std::vector<Eigen::Vector2i> closest_obstacle_inv_;
    std::vector<uint8_t> obstacles; /**< 障碍物息, true 表示存在障碍 */
  private:
    FIESTA esdf_, inv_esdf_;
    double esdf_eps;
    int fix_count;
    int parallel_thereshold;

    double global_x_lower; /**< 全局 X 下界 */
    double global_x_upper;
    double global_y_lower;
    double global_y_upper;

  public:
    inline Eigen::Vector2i getSize(void) const
    {
        return mapSize;
    }
    inline double getScale(void) const
    {
        return scale;
    }
    inline Eigen::Vector2d getOrigin(void) const
    {
        return origin;
    }
    inline Eigen::Vector2d getCorner(void) const
    {
        return origin + mapSize.cast<double>() * scale;
    }
    inline const std::vector<double> &getSDFGrid(void) const
    {
        return sdf;
    }
    inline int getFixCount() const
    {
        return fix_count;
    }
    inline int updateCount() const
    {
        return esdf_.insertCount() + esdf_.deleteCount();
    }
    inline bool isObstacle(const Eigen::Vector2i &id) const
    {
        if (isInMap(id))
            return obstacles[gridToIndex(id)];
        else
            return true;
    }
    inline void resetMem(size_t reserve_size)
    {
        esdf_.resetQueueMemory(reserve_size);
        inv_esdf_.resetQueueMemory(reserve_size);
    }
    /**
         * @brief 根据世界坐标将障碍物设置到地图中
         */
    inline int gridToIndex(const Eigen::Vector2i &id) const
    {
        return id.x() + id.y() * mapSize(0);
    }
    inline int gridToIndex(const int &idx, const int &idy) const
    {
        return idx + idy * mapSize(0);
    }
    inline void setObstacle(const Eigen::Vector2d &pos, const bool cell_status)
    {
        // Eigen::Vector2i id = ((pos - origin) / scale).cast<int>();
        int idx = (int)floor((pos.x() - origin.x()) / scale);
        int idy = (int)floor((pos.y() - origin.y()) / scale);
        setObstacle(Eigen::Vector2i(idx, idy), cell_status);
    }

    /**
         * @brief 根据离散网格索引将障碍物置为 true，同时 SDF 值置为 0
         */
    inline void setObstacle(const Eigen::Vector2i &id, const bool cell_status)
    {
        esdf_.setObstacle(id, cell_status);
        inv_esdf_.setObstacle(id, !cell_status);
        int id_ = id.x() + id.y() * mapSize(0);
        obstacles[id_] = esdf_.obstacles[id_];
    }

    inline void setObstacleF(const Eigen::Vector2i &id, const bool cell_status)
    {
        esdf_.setObstacleF(id, cell_status);
        inv_esdf_.setObstacleF(id, !cell_status);
        int id_ = id.x() + id.y() * mapSize(0);
        obstacles[id_] = esdf_.obstacles[id_];
    }

    inline bool isInMap(const Eigen::Vector2i &point) const
    {
        return point.x() >= 0 && point.y() >= 0 && point.x() < mapSize(0) && point.y() < mapSize(1);
    }

    bool isOccWithSafeDis(const int &idx, const int &idy, const double &safe_dis)
    {
        return sdf[gridToIndex(idx, idy)] <= safe_dis;
    }

    inline double getDistance(const Eigen::Vector2i &idx) const
    {
        if (isInMap(idx))
        {
            return sdf[gridToIndex(idx)];
        }
        return 0.0;
    }

    inline void updateSDF()
    {
        // RCLCPP_INFO(rclcpp::get_logger("sdf_map"), "Update count: %d", updateCount());
        if (updateCount() > parallel_thereshold)
        {
            // 并行计算sdf，并更新 closest_obstacle_ closest_obstacle_inv_，返回是否一致
            computeSDF();
            // 更新内部的 esdf 值，并更新 closets_obstacle 链表
            fixSDF();
            RCLCPP_INFO(rclcpp::get_logger("sdf_map"),
                        "[SDFMap] SDF updated with parallel computation.");
            return;
        }
        esdf_.updateESDF();
        inv_esdf_.updateESDF();

        tbb::parallel_for(tbb::blocked_range<int>(0, cellNum),
                          [&](const tbb::blocked_range<int> &r)
                          {
                              for (int id_ = r.begin(); id_ != r.end(); id_++)
                              {
                                  sdf[id_] = esdf_.esdf[id_] - inv_esdf_.esdf[id_];
                              }
                          });
    }

    void fixSDF()
    {
        fix_count++;
        tbb::parallel_for(tbb::blocked_range<int>(0, cellNum),
                          [&](const tbb::blocked_range<int> &r)
                          {
                              for (int id_ = r.begin(); id_ != r.end(); id_++)
                              {
                                  if (sdf[id_] > 0)
                                  {
                                      esdf_.esdf[id_] = sdf[id_];
                                      inv_esdf_.esdf[id_] = 0.0;
                                  }
                                  else
                                  {
                                      esdf_.esdf[id_] = 0.0;
                                      inv_esdf_.esdf[id_] = -sdf[id_];
                                  }
                                  esdf_.status_cnt[id_] = 1;
                                  inv_esdf_.status_cnt[id_] = 1;
                              }
                          });
        esdf_.fixESDF(closest_obstacle_);
        inv_esdf_.fixESDF(closest_obstacle_inv_);
    }
    bool checkAndFixSDF()
    {
        bool inconsistent = computeSDF();
        if (inconsistent)
        {
            fixSDF();
        }
        return inconsistent;
    }

    /**
         * @brief 计算 SDF 值（采用 ESDF 算法）
         *
         * 对给定区域内障碍物外部的正 DT 与内部的负 DT 进行计算后，
         * 合并结果更新 sdf 数组。
         *
         * @param pub 传入的 ROS 发布器指针（可选），若非空则不在本函数中发布点云，
         *        发布功能已提取到 publishESDF() 中。
         */
    inline bool computeSDF()
    {
        // 全局边界
        Eigen::Vector2i min_esdf(0, 0);
        Eigen::Vector2i max_esdf(mapSize(0) - 1, mapSize(1) - 1);

        int update_X_SIZE = max_esdf.x() - min_esdf.x() + 1;
        int update_Y_SIZE = max_esdf.y() - min_esdf.y() + 1;
        int update_XY_SIZE = update_X_SIZE * update_Y_SIZE;

        std::vector<double> tmp_buffer1(update_XY_SIZE, 0.0);
        std::vector<double> distance_buffer(update_XY_SIZE, 0.0);
        std::vector<double> sdf_neg(update_XY_SIZE, 0.0);

        std::vector<int> coc_buffer_x1(update_XY_SIZE, 0), coc_buffer_y1(update_XY_SIZE, 0);
        std::vector<int> coc_buffer_x2(update_XY_SIZE, 0), coc_buffer_y2(update_XY_SIZE, 0);

        int GLX_SIZE = mapSize(0);

        // ========== 计算正距离变换（障碍之外） ==========
        // 并行计算 X 方向
        tbb::parallel_for(tbb::blocked_range<int>(0, update_X_SIZE),
                          [&](const tbb::blocked_range<int> &r)
                          {
                              for (int x = r.begin(); x != r.end(); x++)
                              {
                                  fillESDF(
                                      [&](int y)
                                      {
                                          return (obstacles[x + y * GLX_SIZE]
                                                      ? 0.0
                                                      : std::numeric_limits<double>::max());
                                      },
                                      [&](int y, double val, int coc)
                                      {
                                          tmp_buffer1[x + y * GLX_SIZE] = val;
                                          coc_buffer_y1[x + y * GLX_SIZE] = coc;
                                      },
                                      0, update_Y_SIZE - 1, update_Y_SIZE);
                              }
                          });

        // 并行计算 Y 方向
        tbb::parallel_for(tbb::blocked_range<int>(0, update_Y_SIZE),
                          [&](const tbb::blocked_range<int> &r)
                          {
                              for (int y = r.begin(); y != r.end(); y++)
                              {
                                  fillESDF(
                                      [&](int x)
                                      {
                                          return tmp_buffer1[x + y * GLX_SIZE];
                                      },
                                      [&](int x, double val, int coc)
                                      {
                                          distance_buffer[x + y * GLX_SIZE] =
                                              scale * std::sqrt(val);
                                          coc_buffer_x1[x + y * GLX_SIZE] = coc;
                                      },
                                      0, update_X_SIZE - 1, update_X_SIZE);
                              }
                          });

        // ========== 计算负距离变换（障碍内部） ==========
        // 并行计算 X 方向
        tbb::parallel_for(tbb::blocked_range<int>(0, update_X_SIZE),
                          [&](const tbb::blocked_range<int> &r)
                          {
                              for (int x = r.begin(); x != r.end(); x++)
                              {
                                  fillESDF(
                                      [&](int y)
                                      {
                                          return (!obstacles[x + y * GLX_SIZE]
                                                      ? 0.0
                                                      : std::numeric_limits<double>::max());
                                      },
                                      [&](int y, double val, int coc)
                                      {
                                          tmp_buffer1[x + y * GLX_SIZE] = val;
                                          coc_buffer_y2[x + y * GLX_SIZE] = coc;
                                      },
                                      0, update_Y_SIZE - 1, update_Y_SIZE);
                              }
                          });

        // 并行计算 Y 方向
        tbb::parallel_for(tbb::blocked_range<int>(0, update_Y_SIZE),
                          [&](const tbb::blocked_range<int> &r)
                          {
                              for (int y = r.begin(); y != r.end(); y++)
                              {
                                  fillESDF(
                                      [&](int x)
                                      {
                                          return tmp_buffer1[x + y * GLX_SIZE];
                                      },
                                      [&](int x, double val, int coc)
                                      {
                                          sdf_neg[x + y * GLX_SIZE] = scale * std::sqrt(val);
                                          coc_buffer_x2[x + y * GLX_SIZE] = coc;
                                      },
                                      0, update_X_SIZE - 1, update_X_SIZE);
                              }
                          });

        // ========== 合并正负距离变换得到最终 SDF ==========
        // 使用原子变量来记录是否有差异
        std::atomic<bool> has_diff(false);

        // 使用二维并行迭代进行合并
        tbb::parallel_for(tbb::blocked_range2d<int>(0, update_X_SIZE, 0, update_Y_SIZE),
                          [&](const tbb::blocked_range2d<int> &r)
                          {
                              for (int x = r.rows().begin(); x != r.rows().end(); x++)
                              {
                                  for (int y = r.cols().begin(); y != r.cols().end(); y++)
                                  {
                                      int idx = x + y * GLX_SIZE;
                                      double temp = sdf[idx];
                                      sdf[idx] = distance_buffer[idx] - sdf_neg[idx];
                                      if (sdf[idx] > 0)
                                      {
                                          closest_obstacle_[idx] = Eigen::Vector2i(
                                              coc_buffer_x1[idx],
                                              coc_buffer_y1[coc_buffer_x1[idx] + y * GLX_SIZE]);
                                          closest_obstacle_inv_[idx] = Eigen::Vector2i(x, y);
                                      }
                                      else
                                      {
                                          closest_obstacle_[idx] = Eigen::Vector2i(x, y);
                                          closest_obstacle_inv_[idx] = Eigen::Vector2i(
                                              coc_buffer_x2[idx],
                                              coc_buffer_y2[coc_buffer_x2[idx] + y * GLX_SIZE]);
                                      }
                                      if (std::abs(sdf[idx] - temp) > esdf_eps)
                                      {
                                          has_diff.store(true, std::memory_order_relaxed);
                                          //   std::cout << "[checkSDF] SDF inconsistent at (" << x << "," << y << "): " << sdf[idx] << " vs " << sdf_[idx] << std::endl;
                                      }
                                  }
                              }
                          });
        return has_diff.load();
    }

  private:
    /**
         * @brief 一维距离变换模板函数
         *
         * f_get_val 函数用于获取某个位置的初始值，
         * f_set_val 用于保存计算结果。该函数实现了经典的距离变换算法。
         */
    template <typename F_get_val, typename F_set_val>
    void fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim_size)
    {
        int v[dim_size];
        double z[dim_size + 1];

        int k = start;
        v[start] = start;
        z[start] = -std::numeric_limits<double>::max();
        z[start + 1] = std::numeric_limits<double>::max();

        for (int q = start + 1; q <= end; q++)
        {
            k++;
            double s;

            do
            {
                k--;
                s = ((f_get_val(q) + q * q) - (f_get_val(v[k]) + v[k] * v[k])) / (2 * q - 2 * v[k]);
            } while (s <= z[k]);

            k++;

            v[k] = q;
            z[k] = s;
            z[k + 1] = std::numeric_limits<double>::max();
        }

        k = start;

        for (int q = start; q <= end; q++)
        {
            while (z[k + 1] < q)
                k++;
            double val = (q - v[k]) * (q - v[k]) + f_get_val(v[k]);
            f_set_val(q, val, v[k]);
        }
    }
};
}
#endif // SDF_MAP_HPP