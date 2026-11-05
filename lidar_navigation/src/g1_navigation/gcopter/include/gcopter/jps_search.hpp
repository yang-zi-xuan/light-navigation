#ifndef JPS_SEARCH_HPP
#define JPS_SEARCH_HPP

#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <boost/heap/d_ary_heap.hpp>
#include "sdf_map.hpp"
#include "gcopter/directional_access_map.hpp"
#include "gcopter/traj_representation.hpp"
#include "gcopter/trajectory.hpp"

namespace JPS
{

struct State; // forward declaration

template <class T> struct compare_state
{
    bool operator()(T a1, T a2) const
    {
        double f1 = a1->g + a1->h;
        double f2 = a2->g + a2->h;
        if ((f1 >= f2 - 0.000001) && (f1 <= f2 + 0.000001))
            return a1->g < a2->g; // if equal compare gvals
        return f1 > f2;
    }
};

// 定义优先队列类型
using StatePtr = std::shared_ptr<State>;
// clang-format off
using PriorityQueue =
    boost::heap::d_ary_heap<StatePtr, boost::heap::mutable_<true>, boost::heap::arity<2>,
                            boost::heap::compare<compare_state<StatePtr> >>;
// clang-format on

// 状态节点定义（只适用于二维）
struct State
{
    int id;
    int x, y;
    int dx, dy; // 来自父节点的运动方向（若无则为0）
    int parentId = -1;
    double g = std::numeric_limits<double>::infinity();
    double h = 0.0;
    bool opened = false;
    bool closed = false;
    // 指向优先队列中当前位置的句柄
    PriorityQueue::handle_type heapkey;

    State(int id, int x, int y, int dx, int dy) : id(id), x(x), y(y), dx(dx), dy(dy) {}
};

// 定义KinoPath的结构体（完全按照拓扑搜索规划器重构）
struct KinoPathStates
{
    std::vector<Eigen::Vector2d> geometric_path; // 几何路径点

    Eigen::Vector3d start_state_pos_yaw; // 起始状态：x, y, yaw
    Eigen::Vector3d end_state_pos_yaw;   // 结束状态：x, y, yaw

    double traj_cut_length; // 轨迹切割长度
    double sample_time;     // 采样时间
    double yaw_weight;      // 偏航角权重
    double distance_weight; // 距离权重
    double max_vel;         // 最大速度
    double max_acc;         // 最大加速度

    Eigen::Vector3d current_state_VAJ; // 当前状态：速度大小，加速度大小，加加速度
    Eigen::Vector2d initial_velocity;     // 初始速度向量
    Eigen::Vector2d initial_acceleration; // 初始加速度向量
    double transition_distance;           // 过渡距离

    sdf_map::SDFMap *sdf_map_ptr; // SDF地图指针
    double safe_dist;             // 安全距离

    std::vector<Eigen::VectorXd> sample_trajs;     // 采样轨迹：x, y, theta, dtheta, ds
    std::vector<Eigen::VectorXd> cut_sample_trajs; // 切割后的采样轨迹
};

// 2D邻域信息
struct JPS2DNeib
{
    int ns[9][2][8];
    int f1[9][2][2];
    int f2[9][2][2];
    static constexpr int nsz[3][2] = {{8, 0}, {1, 2}, {3, 2}};

    JPS2DNeib();

  private:
    void Neib(int dx, int dy, int norm1, int dev, int &tx, int &ty);
    void FNeib(int dx, int dy, int norm1, int dev, int &fx, int &fy, int &nx, int &ny);
};

// 2D JPS 搜索类
class JPS2DSearch
{
  public:
    KinoPathStates kino_states_; // 用于存储运动学路径的状态和相关条件
    // 可选：上次的 minco 表示轨迹指针（用于最终回退重用）
    const Trajectory<5, 2> *prev_minco_traj = nullptr;

    // 如果有上一次的minco轨迹，调用该函数将其设置进搜索器
    inline void setPreviousMincoTrajectory(const Trajectory<5, 2> *traj)
    {
        prev_minco_traj = traj;
    }
    // 全向模式开关：若为 true，则在轨迹采样与重采样时不强制 yaw 与速度方向对齐
    bool is_omni_mode = false;
    inline void setOmniMode(bool v)
    {
        is_omni_mode = v;
    }
    inline void setDirectionalAccessMap(const DirectionalAccessMap *map)
    {
        directional_access_map_ = map;
    }

    /**
     * @brief 构造函数
     * @param map 指向 SDFMap（或其派生类）的智能指针
     * @param safe_dis 安全距离
     */
    JPS2DSearch(std::shared_ptr<sdf_map::SDFMap> map, double safe_dis,
                size_t jump_cache_limit = 1000000);

    // 获取找到的路径（由离散网格节点构成）
    std::vector<std::shared_ptr<State>> getPath() const
    {
        return path_;
    }

    /**
     * @brief 利用 JPS 搜索规划二维路径并转换为世界坐标
     * @param s 起点的世界坐标（Eigen::Vector2d）
     * @param g 目标的世界坐标（Eigen::Vector2d）
     * @param p 输出路径（由世界坐标组成）
     * @return 路径代价，若找不到路径则返回 INFINITY
     */
    double planPath(const Eigen::Vector2d &s, const Eigen::Vector2d &g,
                    std::vector<Eigen::Vector2d> &p);

    /**
     * @brief 通过运动学分配路径时长
     * @param start_state 起始状态（2x3矩阵：位置、速度、加速度）
     * @param goal_state 目标状态（2x3矩阵：位置、速度、加速度）
     */
    void getKinoNodes(const Eigen::Matrix<double, 2, 3> &start_state,
                      const Eigen::Matrix<double, 2, 3> &goal_state, double _cut_traj_length,
                      double _sample_time, double _yaw_weight, double _distance_weight,
                      double _max_vel, double _max_acc, std::vector<Eigen::Vector2d> &path,
                      FlatTrajData &flat_traj_);

    // 优化路径
    void optimizePath()
    {
        removeRedundantPts();
    }

  private:
    enum
    {
        kDirectionStateCount = 9,
        kJumpNoResult = -2,
        kJumpUnknown = -1
    };
    std::shared_ptr<sdf_map::SDFMap> map_;
    int xDim_, yDim_;
    double safe_dis_;
    double eps_;
    int xGoal_, yGoal_;
    PriorityQueue pq_;
    // Only reached direction states own nodes. A 6000x6000 map must not
    // allocate 324 million shared_ptr slots before a search begins.
    std::unordered_map<int, StatePtr> hm_;
    // Deterministic jump results are optional memoization, scoped to one
    // query and bounded independently of the global map area. At capacity,
    // uncached jumps keep using the same search without storing their result.
    std::unordered_map<int, int> jump_cache_;
    size_t jump_cache_limit_;
    std::vector<std::vector<int>> ns_; // 每个邻域偏移 {dx, dy}
    std::shared_ptr<JPS2DNeib> jn2d_;
    std::vector<std::shared_ptr<State>> path_;
    const DirectionalAccessMap *directional_access_map_ = nullptr;

    /**
     * @brief 执行 2D JPS 搜索
     * @param xStart 起点 x 坐标（离散网格索引）
     * @param yStart 起点 y 坐标
     * @param xGoal 目标 x 坐标
     * @param yGoal 目标 y 坐标
     * @param maxExpand 最大扩展节点数，默认 -1 表示无限制
     * @return true 表示找到路径，否则返回 false
     */
    bool plan(int xStart, int yStart, int xGoal, int yGoal, int maxExpand = -1);

    // 核心采样函数
    void getSampleTraj();
    void getTrajsWithTime(std::vector<Eigen::Vector2d> &path, FlatTrajData &flat_traj_);

    // 辅助函数
    void normalizeAngle(double ref, double &theta);
    std::pair<int, Eigen::Vector2d> getProjectionOnPath(const std::vector<Eigen::Vector2d> &path,
                                                        const Eigen::Vector2d &query_point,
                                                        size_t start_search_idx = 0);
    std::vector<Eigen::Vector2d> densifyPath(const std::vector<Eigen::Vector2d> &coarse_path,
                                             double max_segment_length);
    void appendRigidSamples(std::vector<Eigen::VectorXd> &traj,
                            const std::vector<Eigen::Vector2d> &path_segment,
                            bool insert_turn_stub);
    bool isSegmentUnsafe(const Eigen::Vector2d &start_pt, const Eigen::Vector2d &end_pt,
                         double emergency_stop_dist) const;
    void resampleWithInitialVelocity(std::vector<Eigen::VectorXd> &traj, double dt,
                                     double min_step);
    void alignTrajectoryEndpoint();
    double estimateLocalCurvature(const std::vector<Eigen::Vector2d> &path, size_t idx) const;
    void densifyForTiming(std::vector<Eigen::VectorXd> &traj, double max_seg_len);
    void finalizeTrajectory();
    void generateStopAndGoSamples(std::vector<Eigen::VectorXd> &traj,
                                  Eigen::Vector2d &final_brake_pos);
    // 尝试使用上一次生成的 MINCO 轨迹作为回退策略：
    // 在上次轨迹上找到当前位置的投影点，沿上次轨迹减速到零，
    // （可选）沿减速路径反向回溯到本次 JPS 采样的起点，随后接回当前几何路径并继续刚性采样。
    // 返回 true 表示成功使用了回退策略并已将采样点追加到 kino_states_.sample_trajs。
    bool tryUsePreviousMincoFallback(const std::vector<Eigen::Vector2d> &dense_geometric_path,
                                     const Eigen::VectorXd &start_state5d);
    bool tryPredictiveWithWeight(double turn_weight,
                                 const std::vector<Eigen::Vector2d> &dense_geometric_path,
                                 const Eigen::VectorXd &start_state5d,
                                 std::vector<Eigen::VectorXd> &traj_out, bool &violated_safety);

    // 运动学计算函数
    double evaluateDuration(const double &length, const double &startV, const double &endV,
                            const double &maxV, const double &maxA);
    double evaluateLength(const double &curt, const double &locallength, const double &localtime,
                          const double &startV, const double &endV, const double &maxV,
                          const double &maxA);

    inline int coordToCellId(int x, int y) const
    {
        return x + y * xDim_;
    }

    inline int directionToIndex(int dx, int dy) const
    {
        if (dx == 1 && dy == 0)
            return 0;
        if (dx == -1 && dy == 0)
            return 1;
        if (dx == 0 && dy == 1)
            return 2;
        if (dx == 0 && dy == -1)
            return 3;
        if (dx == 1 && dy == 1)
            return 4;
        if (dx == -1 && dy == 1)
            return 5;
        if (dx == 1 && dy == -1)
            return 6;
        if (dx == -1 && dy == -1)
            return 7;
        return 8;
    }

    inline int stateToId(int x, int y, int dx, int dy) const
    {
        return coordToCellId(x, y) * kDirectionStateCount + directionToIndex(dx, dy);
    }

    inline double getHeur(int x, int y) const
    {
        return eps_ * std::sqrt((x - xGoal_) * (x - xGoal_) + (y - yGoal_) * (y - yGoal_));
    }

    // 清空搜索数据
    void clearSearch()
    {
        pq_.clear();
        path_.clear();
        hm_.clear();
        jump_cache_.clear();
    }

    // 获取 JPS 后继节点
    void getJpsSucc(const StatePtr &curr, std::vector<int> &succ_ids,
                    std::vector<double> &succ_costs)
    {
        if (isDirectionalEvent(curr->x, curr->y))
        {
            getDirectionalEventSucc(curr, succ_ids, succ_costs);
            return;
        }

        const int norm1 = std::abs(curr->dx) + std::abs(curr->dy);
        int num_neib = jn2d_->nsz[norm1][0];
        int num_fneib = jn2d_->nsz[norm1][1];
        int id = (curr->dx + 1) + 3 * (curr->dy + 1);

        for (int dev = 0; dev < num_neib + num_fneib; ++dev)
        {
            int new_x, new_y;
            int dx, dy;
            if (dev < num_neib)
            {
                dx = jn2d_->ns[id][0][dev];
                dy = jn2d_->ns[id][1][dev];
                if (!jump(curr->x, curr->y, dx, dy, new_x, new_y))
                    continue;
            }
            else
            {
                const int fdx = jn2d_->f1[id][0][dev - num_neib];
                const int fdy = jn2d_->f1[id][1][dev - num_neib];
                if (!canMove(curr->x, curr->y, fdx, fdy))
                {
                    dx = jn2d_->f2[id][0][dev - num_neib];
                    dy = jn2d_->f2[id][1][dev - num_neib];
                    if (!canMove(curr->x, curr->y, dx, dy))
                        continue;
                    if (!jump(curr->x, curr->y, dx, dy, new_x, new_y))
                        continue;
                }
                else
                    continue;
            }

            addSuccessor(curr, new_x, new_y, dx, dy, succ_ids, succ_costs);
        }
    }

    void addSuccessor(const StatePtr &curr, int new_x, int new_y, int dx, int dy,
                      std::vector<int> &succ_ids, std::vector<double> &succ_costs)
    {
        // Event cells enumerate every legal outgoing edge, so their future
        // successors do not depend on the incoming direction.  Merge all
        // arrivals into the direction-neutral state.  The lowest g-value at
        // that cell dominates every more expensive arrival and avoids up to
        // eight equivalent heap states per topology event.
        const bool event_state = isDirectionalEvent(new_x, new_y);
        const int state_dx = event_state ? 0 : dx;
        const int state_dy = event_state ? 0 : dy;
        const int new_id = stateToId(new_x, new_y, state_dx, state_dy);
        if (hm_.find(new_id) == hm_.end())
        {
            hm_[new_id] = std::make_shared<State>(new_id, new_x, new_y, state_dx, state_dy);
            hm_[new_id]->h = getHeur(new_x, new_y);
        }
        succ_ids.push_back(new_id);
        succ_costs.push_back(std::sqrt((new_x - curr->x) * (new_x - curr->x) +
                                       (new_y - curr->y) * (new_y - curr->y)));
    }

    void getDirectionalEventSucc(const StatePtr &curr, std::vector<int> &succ_ids,
                                 std::vector<double> &succ_costs)
    {
        const bool vertical_only =
            directional_access_map_ && directional_access_map_->isVerticalOnly(curr->x, curr->y);
        for (const auto &direction : ns_)
        {
            const int dx = direction[0];
            const int dy = direction[1];
            int new_x = curr->x + dx;
            int new_y = curr->y + dy;
            if (!canMove(curr->x, curr->y, dx, dy))
            {
                continue;
            }
            if (vertical_only && dx == 0 && dy != 0)
            {
                if (!jumpVerticalRun(curr->x, curr->y, dy, new_x, new_y))
                {
                    continue;
                }
            }
            addSuccessor(curr, new_x, new_y, dx, dy, succ_ids, succ_costs);
        }
    }

    // 递归 jump 函数（沿着方向 (dx, dy) 跳跃）
    bool jump(int x, int y, int dx, int dy, int &new_x, int &new_y)
    {
        const int cache_index = stateToId(x, y, dx, dy);
        const auto cached = jump_cache_.find(cache_index);
        const int cached_result = cached == jump_cache_.end() ? kJumpUnknown : cached->second;
        if (cached_result == kJumpNoResult)
        {
            return false;
        }
        if (cached_result >= 0)
        {
            new_x = cached_result % xDim_;
            new_y = cached_result / xDim_;
            return true;
        }

        new_x = x + dx;
        new_y = y + dy;
        if (!canMove(x, y, dx, dy))
        {
            rememberJump(cache_index, kJumpNoResult);
            return false;
        }
        if (new_x == xGoal_ && new_y == yGoal_)
        {
            rememberJump(cache_index, coordToCellId(new_x, new_y));
            return true;
        }

        if (isDirectionalEvent(new_x, new_y))
        {
            rememberJump(cache_index, coordToCellId(new_x, new_y));
            return true;
        }

        if (hasForced(new_x, new_y, dx, dy))
        {
            rememberJump(cache_index, coordToCellId(new_x, new_y));
            return true;
        }
        const int id = (dx + 1) + 3 * (dy + 1);
        const int norm1 = std::abs(dx) + std::abs(dy);
        int num_neib = jn2d_->nsz[norm1][0];
        for (int k = 0; k < num_neib - 1; ++k)
        {
            int branch_x, branch_y;
            if (jump(new_x, new_y, jn2d_->ns[id][0][k], jn2d_->ns[id][1][k], branch_x, branch_y))
            {
                rememberJump(cache_index, coordToCellId(new_x, new_y));
                return true;
            }
        }

        int continuation_x, continuation_y;
        if (jump(new_x, new_y, dx, dy, continuation_x, continuation_y))
        {
            new_x = continuation_x;
            new_y = continuation_y;
            rememberJump(cache_index, coordToCellId(new_x, new_y));
            return true;
        }
        rememberJump(cache_index, kJumpNoResult);
        return false;
    }

    void rememberJump(int index, int result)
    {
        if (jump_cache_.size() < jump_cache_limit_)
        {
            jump_cache_.emplace(index, result);
        }
    }

    bool jumpVerticalRun(int x, int y, int dy, int &new_x, int &new_y)
    {
        int current_x = x;
        int current_y = y;
        while (true)
        {
            new_x = current_x;
            new_y = current_y + dy;
            if (!canMove(current_x, current_y, 0, dy))
            {
                return false;
            }
            if (new_x == xGoal_ && new_y == yGoal_)
            {
                return true;
            }
            if (!directional_access_map_ || !directional_access_map_->isVerticalOnly(new_x, new_y))
            {
                return true;
            }
            current_x = new_x;
            current_y = new_y;
        }
    }

    inline bool isDirectionalEvent(int x, int y) const
    {
        return directional_access_map_ && directional_access_map_->isDirectionalEvent(x, y);
    }

    // 调用 SDFMap 接口检查网格是否空闲
    inline bool isFree(int x, int y) const
    {
        if (x < 0 || x >= xDim_ || y < 0 || y >= yDim_)
            return false;
        return !map_->isOccWithSafeDis(x, y, safe_dis_);
    }

    inline bool canMove(int x, int y, int dx, int dy) const
    {
        const int nx = x + dx;
        const int ny = y + dy;
        if (!isFree(x, y) || !isFree(nx, ny))
            return false;
        if (directional_access_map_ && !directional_access_map_->canMove(x, y, dx, dy))
            return false;
        return true;
    }

    // 简单实现 forced neighbor 检查
    bool hasForced(int x, int y, int dx, int dy)
    {
        const int id = (dx + 1) + 3 * (dy + 1);
        for (int fn = 0; fn < 2; ++fn)
        {
            const int fdx = jn2d_->f1[id][0][fn];
            const int fdy = jn2d_->f1[id][1][fn];
            const int ndx = jn2d_->f2[id][0][fn];
            const int ndy = jn2d_->f2[id][1][fn];
            if (!canMove(x, y, fdx, fdy) && canMove(x, y, ndx, ndy))
                return true;
        }
        return false;
    }

    // 从目标状态依次返回父节点构造路径
    std::vector<StatePtr> recoverPath(StatePtr node, int start_id)
    {
        std::vector<StatePtr> path;
        path.push_back(node);
        while (node && node->id != start_id)
        {
            node = hm_[node->parentId];
            path.push_back(node);
        }
        std::reverse(path.begin(), path.end());
        return path;
    }

    // 利用Bresenham算法获取两网格点间的直线路径
    std::vector<Eigen::Vector2i> getGridsBetweenPoints2D(const Eigen::Vector2i &start,
                                                         const Eigen::Vector2i &end)
    {
        std::vector<Eigen::Vector2i> line;

        int dx = abs(end.x() - start.x());
        int dy = abs(end.y() - start.y());
        int sx = (start.x() < end.x()) ? 1 : -1;
        int sy = (start.y() < end.y()) ? 1 : -1;
        int err = dx - dy;

        double x0 = start.x();
        double y0 = start.y();

        while (true)
        {
            line.emplace_back(x0, y0);
            if (x0 == end.x() && y0 == end.y())
                break;
            int e2 = 2 * err;
            if (e2 > -dy)
            {
                err -= dy;
                x0 += sx;
            }
            if (e2 < dx)
            {
                err += dx;
                y0 += sy;
            }
        }
        return line;
    }

    // 检测两点之间的直线路径是否与障碍物冲突
    bool checkLineCollision(const Eigen::Vector2d &start, const Eigen::Vector2d &end)
    {
        // 将世界坐标转换为网格索引
        Eigen::Vector2d origin = map_->getOrigin();
        double scale = map_->getScale();
        Eigen::Vector2i gridStart(static_cast<int>(std::floor((start.x() - origin.x()) / scale)),
                                  static_cast<int>(std::floor((start.y() - origin.y()) / scale)));
        Eigen::Vector2i gridEnd(static_cast<int>(std::floor((end.x() - origin.x()) / scale)),
                                static_cast<int>(std::floor((end.y() - origin.y()) / scale)));
        // 获取两点间的网格路径
        std::vector<Eigen::Vector2i> line = getGridsBetweenPoints2D(gridStart, gridEnd);
        if (line.empty())
        {
            return false;
        }
        if (!isFree(line.front().x(), line.front().y()))
        {
            return true;
        }
        for (size_t i = 1; i < line.size(); ++i)
        {
            const int dx = line[i].x() - line[i - 1].x();
            const int dy = line[i].y() - line[i - 1].y();
            if (!canMove(line[i - 1].x(), line[i - 1].y(), dx, dy))
            {
                return true;
            }
        }
        return false;
    }

    void removeRedundantPts();
};

} // namespace JPS

#endif // JPS_SEARCH_HPP
