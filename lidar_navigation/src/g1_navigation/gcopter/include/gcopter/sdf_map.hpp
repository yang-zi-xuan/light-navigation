// 规划端使用的二维 SDF 栅格地图。
// 保存从 sdf_interfaces/SdfMap 消息接收的有符号距离场，并提供栅格查询、
// 双线性与二次插值距离及梯度，供 JPS 搜索、端点优化和 GCOPTER 障碍惩罚使用。
// 栅格 (ix, iy) 的线性下标为 ix + iy * mapSize.x()，SDF 单位为 m，
// map_bridge 生成时障碍外为正，障碍内为负。
#ifndef SDF_MAP_HPP
#define SDF_MAP_HPP

#include <vector>
#include <limits>
#include <cmath>
#include <algorithm>
#include <cstdint>

#include <Eigen/Eigen>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>

#include <rclcpp/rclcpp.hpp>
#include <sdf_interfaces/msg/sdf_map.hpp>

namespace sdf_map
{
// 本地构造空地图时使用的初始 SDF 值；消息输入会将正无穷转换为有限大净空。
inline constexpr double infinity_ = std::numeric_limits<double>::infinity();

// 二维 SDF 栅格地图。世界坐标 pos 与栅格索引的关系为 idx = (pos - origin) / scale，
// 原点 origin 是栅格 (0, 0) 在世界坐标系中的最小坐标角点。
class SDFMap
{
  public:
    Eigen::Vector2i mapSize; /**< 地图尺寸，以网格数计 */
    Eigen::Vector2d origin;  /**< 地图原点 */
    double scale;            /**< 每个格子的实际尺寸 */
    int cellNum = 0;         /**< 总格子数 */
    std::vector<float> sdf; /**< 每个格子的 SDF 值，单位 m */
  private:
    // 地图在世界坐标系下的范围，由 origin 与 mapSize * scale 得到，用于插值前的范围检查。
    double global_x_lower; /**< 全局 X 下界 */
    double global_x_upper;
    double global_y_lower;
    double global_y_upper;

  public:
    // 默认构造后须通过 initFromMsg 设置地图几何与数据。
    SDFMap() = default;

    // 按尺寸、原点和栅格边长建立地图，所有栅格的 SDF 初值为 infinity_。
    // size 为 x、y 方向的栅格数，origin 单位 m，cellScale 为栅格边长，单位 m。
    SDFMap(const Eigen::Vector2i &size, const Eigen::Vector2d &origin, const double &cellScale)
        : mapSize(size), origin(origin), scale(cellScale), cellNum(size.prod()),
          sdf(cellNum, infinity_)
    {
        global_x_lower = origin.x();
        global_x_upper = origin.x() + size.x() * scale;
        global_y_lower = origin.y();
        global_y_upper = origin.y() + size.y() * scale;
    }

  public:
    // 以下为地图几何与数据的只读访问接口。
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
    // 地图最大坐标一侧的角点，世界坐标，单位 m。
    inline Eigen::Vector2d getCorner(void) const
    {
        return origin + mapSize.cast<double>() * scale;
    }
    // SDF 数组，长度为 mapSize.x() * mapSize.y()，单位 m。
    inline const std::vector<float> &getSDFGrid(void) const
    {
        return sdf;
    }

    // 把全部栅格的 SDF 重置为 infinity_。
    void clear()
    {
        std::fill(sdf.begin(), sdf.end(), infinity_);
    }

    /**
     * @brief 从 ROS 2 消息更新 SDF 地图（用于 Zero Copy 接收）
     *
     * 每条完整消息均携带地图几何。首次接收或几何变化时重建栅格；
     * 数据长度或数值无效时拒绝整条消息，保留上一张地图。
     * 正无穷表示空白区域，转换为远大于地图直径的有限净空，避免插值时出现 Inf*0。
     *
     * @param msg shared_ptr 指向 SdfMap 消息
     * @return true 初始化成功
     * @return false 消息为空、缓冲区大小不一致或拷贝异常
     */
    bool initFromMsg(const sdf_interfaces::msg::SdfMap::SharedPtr msg)
    {
        RCLCPP_DEBUG(rclcpp::get_logger("SDFMapR"), "Initializing SDF Map from message...");
        if (!msg)
        {
            RCLCPP_ERROR(rclcpp::get_logger("SDFMapR"), "Received null message pointer");
            return false;
        }
        const int64_t width = msg->map_size.x;
        const int64_t height = msg->map_size.y;
        const int64_t count = width * height;
        if (width <= 0 || height <= 0 || count > std::numeric_limits<int>::max() ||
            !std::isfinite(msg->origin.x) || !std::isfinite(msg->origin.y) ||
            !std::isfinite(msg->scale) || msg->scale <= 0.0 ||
            msg->sdf.size() != static_cast<size_t>(count))
        {
            RCLCPP_ERROR(rclcpp::get_logger("SDFMapR"), "Invalid SDF geometry or data length");
            return false;
        }
        for (const float value : msg->sdf)
        {
            if (std::isnan(value) || value == -std::numeric_limits<float>::infinity())
            {
                RCLCPP_ERROR(rclcpp::get_logger("SDFMapR"), "Invalid SDF cell value");
                return false;
            }
        }
        const double upper_x = msg->origin.x + width * msg->scale;
        const double upper_y = msg->origin.y + height * msg->scale;
        if (!std::isfinite(upper_x) || !std::isfinite(upper_y))
        {
            RCLCPP_ERROR(rclcpp::get_logger("SDFMapR"), "Invalid SDF map bounds");
            return false;
        }

        const float empty_clearance = static_cast<float>(
            std::min(1.0e6, std::max(1.0, std::hypot(width * msg->scale, height * msg->scale) + 1.0)));
        std::vector<float> next_sdf(static_cast<size_t>(count));

        try
        {
            // 并行拷贝
            tbb::parallel_for(
                tbb::blocked_range<int>(0, static_cast<int>(count)),
                [&](const tbb::blocked_range<int> &r)
                {
                    for (int i = r.begin(); i != r.end(); ++i)
                    {
                        const float value = msg->sdf[i];
                        next_sdf[i] = std::isinf(value) ? empty_clearance : value;
                    }
                });
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(rclcpp::get_logger("SDFMapR"), "Exception during SDF data copy: %s",
                         e.what());
            return false;
        }
        mapSize = Eigen::Vector2i(static_cast<int>(width), static_cast<int>(height));
        origin = Eigen::Vector2d(msg->origin.x, msg->origin.y);
        scale = msg->scale;
        cellNum = static_cast<int>(count);
        global_x_lower = origin.x();
        global_x_upper = upper_x;
        global_y_lower = origin.y();
        global_y_upper = upper_y;
        sdf.swap(next_sdf);
        return true;
    }

    // 栅格索引 point 是否落在地图范围内。
    bool isInMap(const Eigen::Vector2i &point) const
    {
        return point.x() >= 0 && point.y() >= 0 && point.x() < mapSize(0) && point.y() < mapSize(1);
    }

    // 栅格 (idx, idy) 的 SDF 不大于 safe_dis 时视为被占据。不检查索引范围，调用者须保证在图内。
    bool isOccWithSafeDis(const int &idx, const int &idy, const double &safe_dis)
    {
        return sdf[idx + idy * mapSize(0)] <= safe_dis;
    }

    // 返回栅格 idx 的 SDF 值，单位 m。索引超出地图时返回 0.0，即按障碍表面处理。
    inline double getDistance(const Eigen::Vector2i &idx) const
    {
        if (idx.x() >= 0 && idx.y() >= 0 && idx.x() < mapSize(0) && idx.y() < mapSize(1))
        {
            return sdf[idx.x() + idx.y() * mapSize(0)];
        }
        return 0.0;
    }

    /**
     * @brief 根据世界坐标查询 SDF 值，返回 pos 所在栅格的值，不做插值
     *
     * 栅格索引按 (pos - origin) / scale 向零截断得到，超出地图时由 getDistance 返回 0.0。
     */
    inline double query(const Eigen::Vector2d &pos) const
    {
        Eigen::Vector2i id = ((pos - origin) / scale).cast<int>();
        return getDistance(id);
    }

    // 双线性插值查询 pos 处的距离，单位 m，不计算梯度。
    // 范围检查与失败返回值同带梯度的重载：pos 超出地图或位于最后一行、最后一列时返回 1e10。
    double getDistWithGradBilinear(const Eigen::Vector2d &pos)
    {
        if (pos.x() < global_x_lower || pos.y() < global_y_lower || pos.x() > global_x_upper ||
            pos.y() > global_y_upper)
        {
            return 1e10;
        }
        Eigen::Vector2i idx = ((pos - origin) / scale).cast<int>();
        if (idx.x() >= mapSize(0) - 1 || idx.y() >= mapSize(1) - 1 || idx.x() < 0 || idx.y() < 0)
        {
            return 1e10;
        }

        Eigen::Vector2d idx_pos = origin + idx.cast<double>() * scale;
        Eigen::Vector2d diff = (pos - idx_pos) / scale;

        // 2 x 2 插值邻域取 diff 为正的一侧，diff 为 0 时取负侧，此时该侧权重为 0
        int x_add = diff[0] > 0 ? 1 : -1;
        int y_add = diff[1] > 0 ? 1 : -1;
        double values[2][2];
        for (int x = 0; x < 2; x++)
        {
            for (int y = 0; y < 2; y++)
            {
                Eigen::Vector2i current_idx = idx + Eigen::Vector2i(x_add * x, y_add * y);
                values[x][y] = getDistance(current_idx);
            }
        }

        diff[0] = fabs(diff[0]);
        diff[1] = fabs(diff[1]);

        // 先沿 x 方向插值得到 y 较小和较大两侧的 v0、v1，再沿 y 方向插值
        double v0 = (1 - diff[0]) * values[0][0] + diff[0] * values[1][0];
        double v1 = (1 - diff[0]) * values[0][1] + diff[0] * values[1][1];
        return (1 - diff[1]) * v0 + diff[1] * v1;
    }

    /**
     * @brief 双线性插值查询距离以及计算梯度
     *
     * 栅格 idx 的 SDF 值视为位于 origin + idx * scale 处，即栅格的最小坐标角点。
     * pos 超出地图范围，或所在栅格索引到达最后一行、最后一列时，grad 置零并返回 1e10。
     * 插值距离大于 mindis 时直接返回距离，不写入 grad，调用者应事先将 grad 清零。
     * 否则用 2 x 2 邻域的差分计算插值函数的梯度，写入 grad。
     *
     * @param pos 查询的二维坐标，单位 m
     * @param grad 输出计算得到的梯度，对 pos 的偏导，单位 m/m
     * @param mindis 只在插值距离不大于该值时计算梯度，单位 m
     * @return double 根据双线性插值获得的距离值，单位 m
     */
    double getDistWithGradBilinear(const Eigen::Vector2d &pos, Eigen::Vector2d &grad,
                                   const double &mindis)
    {
        if (pos.x() < global_x_lower || pos.y() < global_y_lower || pos.x() > global_x_upper ||
            pos.y() > global_y_upper)
        {
            grad.setZero();
            return 1e10;
        }
        Eigen::Vector2i idx = ((pos - origin) / scale).cast<int>();
        if (idx.x() >= mapSize(0) - 1 || idx.y() >= mapSize(1) - 1 || idx.x() < 0 || idx.y() < 0)
        {
            grad.setZero();
            return 1e10;
        }

        double inv_grid_interval_ = 1.0 / scale;
        Eigen::Vector2d idx_pos = origin + idx.cast<double>() * scale;
        Eigen::Vector2d diff = (pos - idx_pos) * inv_grid_interval_;

        // 2 x 2 插值邻域取 diff 为正的一侧，diff 为 0 时取负侧，此时该侧权重为 0
        int x_add = diff[0] > 0 ? 1 : -1;
        int y_add = diff[1] > 0 ? 1 : -1;
        double values[2][2];
        for (int x = 0; x < 2; x++)
        {
            for (int y = 0; y < 2; y++)
            {
                Eigen::Vector2i current_idx = idx + Eigen::Vector2i(x_add * x, y_add * y);
                values[x][y] = getDistance(current_idx);
            }
        }

        diff[0] = fabs(diff[0]);
        diff[1] = fabs(diff[1]);

        // 先沿 x 方向插值得到 y 较小和较大两侧的 v0、v1，再沿 y 方向插值
        double v0 = (1 - diff[0]) * values[0][0] + diff[0] * values[1][0];
        double v1 = (1 - diff[0]) * values[0][1] + diff[0] * values[1][1];
        double dist = (1 - diff[1]) * v0 + diff[1] * v1;

        if (dist > mindis)
        {
            return dist;
        }

        // 插值函数的偏导：y 方向为 v1 - v0，x 方向为两侧差分按 y 权重混合
        grad[1] = (v1 - v0) * inv_grid_interval_ * y_add;
        grad[0] = ((1 - diff[1]) * (values[1][0] - values[0][0]) +
                   diff[1] * (values[1][1] - values[0][1])) *
                  inv_grid_interval_ * x_add;

        return dist;
    }

    /**
     * @brief 二次函数插值查询梯度，距离值仍由双线性插值给出
     *
     * 距离值取 pos 所在栅格与其靠近一侧邻居构成的 2 x 2 邻域做双线性插值。
     * 只有距离不大于 mindis 时才计算梯度：沿 x、y 两个方向分别用相邻三个栅格拟合
     * 二次函数求导，再在另一方向上线性加权。范围检查与失败返回值同双线性版本。
     *
     * @param pos 查询的二维坐标，单位 m
     * @param grad 输出计算得到的梯度，对 pos 的偏导，单位 m/m
     * @param mindis 只在插值距离不大于该值时计算梯度，单位 m
     * @return double 插值得到的距离值，单位 m
     */
    double getDistWithGradQuadratic(const Eigen::Vector2d &pos, Eigen::Vector2d &grad,
                                    const double &mindis)
    {
        if (pos.x() < global_x_lower || pos.y() < global_y_lower || pos.x() > global_x_upper ||
            pos.y() > global_y_upper)
        {
            grad.setZero();
            return 1e10;
        }
        Eigen::Vector2i idx = ((pos - origin) / scale).cast<int>();
        if (idx.x() >= mapSize(0) - 1 || idx.y() >= mapSize(1) - 1 || idx.x() < 0 || idx.y() < 0)
        {
            grad.setZero();
            return 1e10;
        }

        // 根据位置取出x和y方向各两个3*1的向量
        Eigen::Vector2d idx_pos = origin + idx.cast<double>() * scale;
        Eigen::Vector2d diff = (pos - idx_pos) / scale;
        double values[3][3];
        for (int x = 0; x < 3; x++)
        {
            for (int y = 0; y < 3; y++)
            {
                Eigen::Vector2i current_idx = idx + Eigen::Vector2i(x - 1, y - 1);
                values[x][y] = getDistance(current_idx);
            }
        }

        int x_sign = diff[0] > 0 ? 1 : -1;
        int y_sign = diff[1] > 0 ? 1 : -1;

        // 通过双线性插值计算出dist
        double dist = 0.0;
        diff = diff.cwiseAbs();
        double v0 = (1 - diff[0]) * values[1][1] + diff[0] * values[1 + x_sign][1];
        double v1 =
            (1 - diff[0]) * values[1][1 + y_sign] + diff[0] * values[1 + x_sign][1 + y_sign];
        dist = (1 - diff[1]) * v0 + diff[1] * v1;

        if (dist > mindis)
        {
            return dist;
        }

        // 拟合二次函数计算梯度
        // 二次项系数(对于x1=0, x2=1, x3=2)
        // a = (y1 + y3 - 2*y2) / 2 / scale^2
        // 一次项系数
        // b = (3*y1 - 4*y2 + y3) / -2 / scale
        // 对于点 x = (1 + diff[0]*x_sign)*scale，梯度为
        // grad = 2*a*x + b = (y1 - 2*y2 + y3) / scale * (1 + diff[0] * x_sign) + (3*y1 - 4*y2 + y3) / -2 / scale
        double grad_x_1 =
            (values[0][1] - 2 * values[1][1] + values[2][1]) / scale * (1 + diff[0] * x_sign) +
            (3 * values[0][1] - 4 * values[1][1] + values[2][1]) / -2 / scale;
        double grad_x_2 =
            (values[0][1 + y_sign] - 2 * values[1][1 + y_sign] + values[2][1 + y_sign]) / scale *
                (1 + diff[0] * x_sign) +
            (3 * values[0][1 + y_sign] - 4 * values[1][1 + y_sign] + values[2][1 + y_sign]) / -2 /
                scale;
        grad[0] = (1 - diff[1]) * grad_x_1 + diff[1] * grad_x_2;

        double grad_y_1 =
            (values[1][0] - 2 * values[1][1] + values[1][2]) / scale * (1 + diff[1] * y_sign) +
            (3 * values[1][0] - 4 * values[1][1] + values[1][2]) / -2 / scale;
        double grad_y_2 =
            (values[1 + x_sign][0] - 2 * values[1 + x_sign][1] + values[1 + x_sign][2]) / scale *
                (1 + diff[1] * y_sign) +
            (3 * values[1 + x_sign][0] - 4 * values[1 + x_sign][1] + values[1 + x_sign][2]) / -2 /
                scale;
        grad[1] = (1 - diff[0]) * grad_y_1 + diff[0] * grad_y_2;

        return dist;
    }

  private:
    /**
     * @brief 一维距离变换模板函数
     *
     * 对 [start, end] 内的每个位置 q 求 min_p ((q - p)^2 + f(p))，f(p) 由 f_get_val 给出。
     * 做法是维护各抛物线 (q - p)^2 + f(p) 的下包络：v 保存包络上的抛物线顶点位置，
     * z 保存相邻抛物线的交点，再扫描一遍取每个 q 所在区间的抛物线。
     * f_set_val(q, val, p) 保存位置 q 的结果 val 及取得最小值的位置 p。
     * dim_size 是一维数组长度，用于分配临时数组 v 和 z。
     * 本头文件中没有调用该函数，map_bridge 中有同样的实现用于生成 SDF。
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
#endif // SDF_MAP_RECEIVER_HPP
