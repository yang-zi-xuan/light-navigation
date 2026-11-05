// 二维 JPS 路径搜索与基于路径的时间采样实现，接口见 gcopter/jps_search.hpp。
// 1. JPS2DNeib 生成 JPS 使用的自然邻居与强制邻居查找表。
// 2. plan 与 planPath 在 SDFMap 栅格上做 JPS 搜索，简化栅格路径并转为世界坐标。
// 3. getKinoNodes 结合初速度、加速度和速度上限，把几何路径整理为带时间的采样点
//    FlatTrajData，作为 GCOPTER 轨迹优化的初值。
// 4. 文件末尾的 evaluateDuration、evaluateLength 提供路程与时间的梯形速度曲线换算。
#include "gcopter/jps_search.hpp"

using namespace JPS;

// nsz 在类内声明，C++14 下 constexpr 静态数组成员需要在类外提供定义。
constexpr int JPS2DNeib::nsz[3][2];

// 填充邻居查找表。方向编号为 (dx + 1) + 3 * (dy + 1)，dx、dy 取 -1、0、1，
// 编号 4 对应无方向 (0, 0)，用于起点。
// ns 保存自然邻居的移动方向。f1 保存会产生强制邻居的被阻挡方向，f2 保存此时变为强制邻居的
// 移动方向。各表项个数由 norm1 = |dx| + |dy| 决定，见 nsz。
JPS2DNeib::JPS2DNeib()
{
    int id = 0;
    for (int dy = -1; dy <= 1; ++dy)
    {
        for (int dx = -1; dx <= 1; ++dx)
        {
            int norm1 = std::abs(dx) + std::abs(dy);
            for (int dev = 0; dev < nsz[norm1][0]; ++dev)
                Neib(dx, dy, norm1, dev, ns[id][0][dev], ns[id][1][dev]);
            for (int dev = 0; dev < nsz[norm1][1]; ++dev)
            {
                FNeib(dx, dy, norm1, dev, f1[id][0][dev], f1[id][1][dev], f2[id][0][dev],
                      f2[id][1][dev]);
            }
            id++;
        }
    }
}

// 方向 (dx, dy) 下第 dev 个自然邻居的移动方向，写入 (tx, ty)。
// norm1 为 0 时枚举 8 个方向，为 1 时只有原方向，为 2 时依次是 (dx, 0)、(0, dy)、(dx, dy)。
void JPS2DNeib::Neib(int dx, int dy, int norm1, int dev, int &tx, int &ty)
{
    switch (norm1)
    {
    case 0:
        switch (dev)
        {
        case 0:
            tx = 1;
            ty = 0;
            return;
        case 1:
            tx = -1;
            ty = 0;
            return;
        case 2:
            tx = 0;
            ty = 1;
            return;
        case 3:
            tx = 1;
            ty = 1;
            return;
        case 4:
            tx = -1;
            ty = 1;
            return;
        case 5:
            tx = 0;
            ty = -1;
            return;
        case 6:
            tx = 1;
            ty = -1;
            return;
        case 7:
            tx = -1;
            ty = -1;
            return;
        }
    case 1:
        tx = dx;
        ty = dy;
        return;
    case 2:
        switch (dev)
        {
        case 0:
            tx = dx;
            ty = 0;
            return;
        case 1:
            tx = 0;
            ty = dy;
            return;
        case 2:
            tx = dx;
            ty = dy;
            return;
        }
    }
}

// 方向 (dx, dy) 下第 dev 个强制邻居条件。(fx, fy) 是被阻挡时会产生强制邻居的偏移，
// (nx, ny) 是此时变为强制邻居的移动方向。
// 直行时 (fx, fy) 取垂直于前进方向的两侧，强制邻居是前进方向与该侧向的合成斜向。
// 斜行时 (fx, fy) 取反向的 x 或 y 分量，强制邻居是 (-dx, dy) 或 (dx, -dy)。
void JPS2DNeib::FNeib(int dx, int dy, int norm1, int dev, int &fx, int &fy, int &nx, int &ny)
{
    switch (norm1)
    {
    case 1:
        switch (dev)
        {
        case 0:
            fx = 0;
            fy = 1;
            break;
        case 1:
            fx = 0;
            fy = -1;
            break;
        }

        // 竖直前进时侧向偏移在 x 方向，交换 fx 与 fy
        if (dx == 0)
            fx = fy, fy = 0;

        nx = dx + fx;
        ny = dy + fy;
        return;
    case 2:
        switch (dev)
        {
        case 0:
            fx = -dx;
            fy = 0;
            nx = -dx;
            ny = dy;
            return;
        case 1:
            fx = 0;
            fy = -dy;
            nx = dx;
            ny = -dy;
            return;
        }
    }
}

// 将 angle 归一化到 [-pi, pi)，单位 rad。
double NormalizeAngle(double angle)
{
    double a = fmod(angle + M_PI, 2.0 * M_PI);
    if (a < 0.0)
    {
        a += (2.0 * M_PI);
    }
    return a - M_PI;
}

// 以 ref 为参考展开 theta，加减 2 pi 的整数倍使 theta 落在 [ref - pi, ref + pi] 内，
// 保证相邻采样点的 yaw 连续，单位 rad。
void JPS2DSearch::normalizeAngle(double ref, double &theta)
{
    while (theta - ref > M_PI)
        theta -= 2.0 * M_PI;
    while (theta - ref < -M_PI)
        theta += 2.0 * M_PI;
}

// map 提供栅格尺寸和 SDF 值，SDF 值不大于 safe_dis 的栅格视为占用，safe_dis 单位 m。
// 节点按访问分配，jump 缓存有界，准备 8 邻域方向表和 JPS 邻居查找表。
JPS2DSearch::JPS2DSearch(std::shared_ptr<sdf_map::SDFMap> map, double safe_dis,
                         size_t jump_cache_limit)
    : map_(map), safe_dis_(safe_dis), jump_cache_limit_(jump_cache_limit)
{
    auto size = map_->getSize();
    xDim_ = size.x();
    yDim_ = size.y();
    // 启发函数权重，1.0 即栅格坐标下的欧氏距离
    eps_ = 1.0;

    for (int dx = -1; dx <= 1; ++dx)
    {
        for (int dy = -1; dy <= 1; ++dy)
        {
            if (dx == 0 && dy == 0)
                continue;
            ns_.push_back(std::vector<int>{dx, dy});
        }
    }
    jn2d_ = std::make_shared<JPS2DNeib>();
}

// 在栅格上做 JPS 搜索，起点或终点栅格不空闲时直接失败。
// xStart、yStart、xGoal、yGoal 为栅格索引，maxExpand 为最大扩展次数，不大于 0 表示不限制。
// 每次取出 f = g + h 最小的节点，用 getJpsSucc 得到跳点后继，按 g 值松弛后加入队列。
// 取出终点后沿父节点还原 path_ 并返回 true，队列耗尽或达到扩展上限时返回 false。
// 代价 g 以栅格边长为单位，斜向一步为 sqrt(2)。
bool JPS2DSearch::plan(int xStart, int yStart, int xGoal, int yGoal, int maxExpand)
{
    clearSearch();

    xGoal_ = xGoal;
    yGoal_ = yGoal;
    if (!isFree(xStart, yStart) || !isFree(xGoal, yGoal))
    {
        return false;
    }
    int start_id = stateToId(xStart, yStart, 0, 0);

    auto startNode = std::make_shared<State>(start_id, xStart, yStart, 0, 0);
    startNode->g = 0.0;
    startNode->h = getHeur(xStart, yStart);

    startNode->opened = true;
    startNode->heapkey = pq_.push(startNode);
    hm_[start_id] = startNode;

    int expand_iteration = 0;
    while (!pq_.empty())
    {
        expand_iteration++;

        auto curr = pq_.top();
        pq_.pop();
        curr->closed = true;

        if (curr->x == xGoal_ && curr->y == yGoal_)
        {
            path_ = recoverPath(curr, start_id);
            return true;
        }
        std::vector<int> succ_ids;
        std::vector<double> succ_costs;

        getJpsSucc(curr, succ_ids, succ_costs);

        for (size_t i = 0; i < succ_ids.size(); ++i)
        {
            int sid = succ_ids[i];
            double tentative_g = curr->g + succ_costs[i];
            auto neighbor = hm_[sid];

            if (tentative_g < neighbor->g)
            {
                neighbor->parentId = curr->id;
                neighbor->g = tentative_g;

                if (neighbor->opened && !neighbor->closed)
                {
                    pq_.update(neighbor->heapkey);
                }
                else if (neighbor->opened && neighbor->closed)
                {
                    // 按方向展开的宏状态可以经由不同的跳跃分解到达。
                    // g 值严格变小时重新打开已关闭的节点，使搜索的完备性
                    // 不依赖这些宏边上启发函数的一致性。
                    neighbor->closed = false;
                    neighbor->heapkey = pq_.push(neighbor);
                }
                else
                {
                    neighbor->opened = true;
                    neighbor->heapkey = pq_.push(neighbor);
                }
            }
        }
        if (maxExpand > 0 && expand_iteration >= maxExpand)
            return false;
    }
    return false;
}

// 在 map 坐标系的 s 与 g 之间规划路径，单位 m。
// 世界坐标按 floor((x - origin) / scale) 换算为栅格索引，s 与 g 同时记入 kino_states_。
// 搜索成功后用 optimizePath 去除冗余路径点，再把栅格路径转回世界坐标写入 p。
// 路径点取栅格左下角坐标 origin + 索引 * scale，不含半个栅格的偏移。
// 返回终点节点的 g 值，即 JPS 搜索得到的代价，单位为栅格边长。
// 无路径时清空 p 并返回 INFINITY。
double JPS2DSearch::planPath(const Eigen::Vector2d &s, const Eigen::Vector2d &g,
                             std::vector<Eigen::Vector2d> &p)
{
    double scale = map_->getScale();
    Eigen::Vector2d origin = map_->getOrigin();

    int xStart = static_cast<int>(std::floor((s.x() - origin.x()) / scale));
    int yStart = static_cast<int>(std::floor((s.y() - origin.y()) / scale));
    int xGoal = static_cast<int>(std::floor((g.x() - origin.x()) / scale));
    int yGoal = static_cast<int>(std::floor((g.y() - origin.y()) / scale));

    this->kino_states_.start_state_pos_yaw.head(2) = s;
    this->kino_states_.end_state_pos_yaw.head(2) = g;

    bool success = plan(xStart, yStart, xGoal, yGoal);
    if (!success)
    {
        p.clear();
        return std::numeric_limits<double>::infinity();
    }

    optimizePath();

    auto gridPath = getPath();
    p.clear();
    for (const auto &state : gridPath)
    {
        int gridX = state->x, gridY = state->y;
        Eigen::Vector2d wp;
        wp.x() = origin.x() + (gridX)*scale;
        wp.y() = origin.y() + (gridY)*scale;
        p.push_back(wp);
    }

    double cost = gridPath.back()->g;
    return cost;
}

// 把几何路径 path 整理为带时间的采样点，结果写入 flat_traj_，并用采样点位置覆盖 path。
// start_state 与 goal_state 为 2x3 矩阵，三列依次是 map 坐标系下的位置 m、速度 m/s、
// 加速度 m/s^2。_cut_traj_length 为轨迹截断长度，路程与 yaw 变化按权重折算后与它比较。
// _sample_time 为时间采样间隔 s，_yaw_weight 与 _distance_weight 为 yaw 变化与路程的权重，
// _max_vel 与 _max_acc 为速度 m/s 与加速度 m/s^2 的上限。
// 主要步骤：保存规划条件，getSampleTraj 生成考虑初速度的位置序列，
// getTrajsWithTime 截断序列并按速度曲线重采样出带时间的点。
void JPS2DSearch::getKinoNodes(const Eigen::Matrix<double, 2, 3> &start_state,
                               const Eigen::Matrix<double, 2, 3> &goal_state,
                               double _cut_traj_length, double _sample_time, double _yaw_weight,
                               double _distance_weight, double _max_vel, double _max_acc,
                               std::vector<Eigen::Vector2d> &path, FlatTrajData &flat_traj_)
{
    // 存储规划状态参数
    kino_states_.start_state_pos_yaw.head(2) = start_state.col(0);
    kino_states_.start_state_pos_yaw.z() = 0.0; // 初始yaw设为0

    kino_states_.end_state_pos_yaw.head(2) = goal_state.col(0);
    kino_states_.end_state_pos_yaw.z() = 0.0; // 目标yaw设为0

    kino_states_.initial_velocity = start_state.col(1);
    kino_states_.initial_acceleration = start_state.col(2);
    kino_states_.current_state_VAJ << start_state.col(1).norm(), start_state.col(2).norm(), 0.0;

    // 过渡距离：预测引导结束后平滑接回几何路径所用的弧长参考，单位 m。
    // 取 1.5 m 与 1.5 倍制动距离中的较大者，并不超过截断长度的 0.8 倍
    double brake_dist =
        (kino_states_.initial_velocity.squaredNorm()) / (2.0 * std::max(_max_acc, 1.0));
    kino_states_.transition_distance =
        std::min(std::max(1.5, 1.5 * brake_dist), _cut_traj_length * 0.8);

    kino_states_.traj_cut_length = _cut_traj_length;
    kino_states_.sample_time = _sample_time;
    kino_states_.yaw_weight = _yaw_weight;
    kino_states_.distance_weight = _distance_weight;
    kino_states_.max_vel = _max_vel;
    kino_states_.max_acc = _max_acc;
    kino_states_.sdf_map_ptr = map_.get();
    kino_states_.safe_dist = safe_dis_;

    std::cout << "[JPS Kino] Initial vel: (" << kino_states_.initial_velocity.x() << ", "
              << kino_states_.initial_velocity.y() << "), " << "acc: ("
              << kino_states_.initial_acceleration.x() << ", "
              << kino_states_.initial_acceleration.y() << "). "
              << "Transition dist: " << kino_states_.transition_distance << " m." << std::endl;

    // 存储几何路径
    kino_states_.geometric_path = path;

    // 执行采样和时间分配
    getSampleTraj();
    getTrajsWithTime(path, flat_traj_);

    // 起点状态沿用输入。终点位置取截断后采样序列的末点，无采样时取几何路径末点，
    // 终点速度与加速度为 0
    flat_traj_.start_state = start_state;
    flat_traj_.final_state.setZero();

    if (!kino_states_.cut_sample_trajs.empty())
    {
        flat_traj_.final_state.col(0) = kino_states_.cut_sample_trajs.back().head<2>();
    }
    else if (!kino_states_.geometric_path.empty())
    {
        flat_traj_.final_state.col(0) = kino_states_.geometric_path.back();
    }
}

// 以下函数为采样轨迹生成的辅助函数。采样点 sample_trajs 的每个元素是 5 维向量
// [x, y, yaw, dyaw, ds]：位置 m、航向 rad、相对上一采样点的航向变化 rad、
// 相对上一采样点的路程 m。

// 把 query_point 投影到折线 path 上，从第 start_search_idx 段开始向后搜索。
// 返回距离最近的线段下标及投影点，path 为空时返回下标 -1。
// start_search_idx 不小于线段数时改为最后一段。
std::pair<int, Eigen::Vector2d>
JPS2DSearch::getProjectionOnPath(const std::vector<Eigen::Vector2d> &path,
                                 const Eigen::Vector2d &query_point, size_t start_search_idx)
{
    double min_dist_sq = std::numeric_limits<double>::infinity();
    int best_segment_idx = static_cast<int>(start_search_idx);
    Eigen::Vector2d final_projection;

    if (path.empty())
        return {-1, {}};
    if (start_search_idx >= path.size() - 1)
    {
        start_search_idx = (path.size() > 1) ? path.size() - 2 : 0;
    }
    final_projection = path[start_search_idx];

    for (size_t i = start_search_idx; i < path.size() - 1; ++i)
    {
        const Eigen::Vector2d &p1 = path[i];
        const Eigen::Vector2d &p2 = path[i + 1];
        const Eigen::Vector2d segment_vec = p2 - p1;
        const double segment_len_sq = segment_vec.squaredNorm();

        // 点到线段的最近点：投影参数 t 限制在 [0, 1]，退化线段直接取 p1
        Eigen::Vector2d current_projection;
        if (segment_len_sq < 1e-12)
        {
            current_projection = p1;
        }
        else
        {
            double t = (query_point - p1).dot(segment_vec) / segment_len_sq;
            t = std::max(0.0, std::min(1.0, t));
            current_projection = p1 + t * segment_vec;
        }

        const double dist_sq = (query_point - current_projection).squaredNorm();
        if (dist_sq < min_dist_sq)
        {
            min_dist_sq = dist_sq;
            best_segment_idx = i;
            final_projection = current_projection;
        }
    }
    return {best_segment_idx, final_projection};
}

// 用 path[idx - 1]、path[idx]、path[idx + 1] 三点的外接圆估算 idx 处的曲率，单位 1/m。
// 首尾点、点数不足 3 个或三点重合时返回 0。
double JPS2DSearch::estimateLocalCurvature(const std::vector<Eigen::Vector2d> &path,
                                           size_t idx) const
{
    // 边界检查：需要至少3个点
    if (path.size() < 3 || idx == 0 || idx >= path.size() - 1)
        return 0.0;

    const Eigen::Vector2d &p0 = path[idx - 1];
    const Eigen::Vector2d &p1 = path[idx];
    const Eigen::Vector2d &p2 = path[idx + 1];

    // 使用外接圆公式估算曲率: curvature = 4*Area / (|a|*|b|*|c|)
    // Area = 0.5 * |cross(v1, v2)|
    Eigen::Vector2d v1 = p1 - p0, v2 = p2 - p1;
    double cross = std::abs(v1.x() * v2.y() - v1.y() * v2.x());
    double a = v1.norm(), b = v2.norm(), c = (p2 - p0).norm();

    if (a < 1e-6 || b < 1e-6 || c < 1e-6)
        return 0.0;
    return 2.0 * cross / (a * b * c);
}

// 对折线 coarse_path 加密，超过 max_segment_length 的线段等分为 ceil(长度 / 上限) 段，
// 保留全部原有顶点，单位 m。
std::vector<Eigen::Vector2d>
JPS2DSearch::densifyPath(const std::vector<Eigen::Vector2d> &coarse_path, double max_segment_length)
{
    if (coarse_path.size() < 2)
    {
        return coarse_path;
    }

    std::vector<Eigen::Vector2d> dense_path;
    dense_path.push_back(coarse_path.front());

    for (size_t i = 0; i < coarse_path.size() - 1; ++i)
    {
        const Eigen::Vector2d &p1 = coarse_path[i];
        const Eigen::Vector2d &p2 = coarse_path[i + 1];
        Eigen::Vector2d segment_vec = p2 - p1;
        double segment_len = segment_vec.norm();

        if (segment_len > max_segment_length)
        {
            int num_new_points = static_cast<int>(std::ceil(segment_len / max_segment_length));
            for (int j = 1; j <= num_new_points; ++j)
            {
                double ratio = static_cast<double>(j) / num_new_points;
                dense_path.push_back(p1 + ratio * segment_vec);
            }
        }
        else
        {
            dense_path.push_back(p2);
        }
    }
    return dense_path;
}

// 把折线 path_segment 按顺序转换为采样点，追加到 traj 末尾，不改变路径形状。
// 每个顶点生成一个采样点，yaw 取所在线段的方向，ds 为线段长度。
// traj 需要已含一个采样点，作为 yaw 展开的参考，path_segment 少于两个点时不处理。
// insert_turn_stub 为 true 且 traj 末点离线段起点超过 1e-3 m 时，在线段前补两个 ds 为 0 的
// 转向采样点：先在末点位置转向线段起点方向，再在线段起点转向本线段方向。该条件
// 只会在第一段前成立，之后每段的起点都与 traj 末点重合。
// 全向模式下不插入转向采样点，yaw 保持 traj 末点的值。
void JPS2DSearch::appendRigidSamples(std::vector<Eigen::VectorXd> &traj,
                                     const std::vector<Eigen::Vector2d> &path_segment,
                                     bool insert_turn_stub)
{
    if (path_segment.size() < 2 || traj.empty())
    {
        return;
    }
    // 全向模式下禁用转向采样点，yaw 不随速度方向变化
    if (is_omni_mode)
        insert_turn_stub = false;

    traj.reserve(traj.size() + path_segment.size() * (insert_turn_stub ? 3 : 1));
    Eigen::VectorXd node(5);

    for (size_t i = 1; i < path_segment.size(); ++i)
    {
        const Eigen::Vector2d &prev_pt = path_segment[i - 1];
        const Eigen::Vector2d &curr_pt = path_segment[i];
        const Eigen::Vector2d last_pos = traj.back().head<2>();
        const double seg_len = (curr_pt - prev_pt).norm();

        if (insert_turn_stub && (prev_pt - last_pos).squaredNorm() > 1e-6)
        {
            double theta_stub = std::atan2(prev_pt.y() - last_pos.y(), prev_pt.x() - last_pos.x());
            normalizeAngle(traj.back()(2), theta_stub);
            node << last_pos.x(), last_pos.y(), theta_stub, theta_stub - traj.back()(2), 0;
            traj.push_back(node);

            double theta_prev = std::atan2(curr_pt.y() - prev_pt.y(), curr_pt.x() - prev_pt.x());
            normalizeAngle(traj.back()(2), theta_prev);
            node << prev_pt.x(), prev_pt.y(), theta_prev, theta_prev - traj.back()(2), 0;
            traj.push_back(node);
        }

        double theta;
        if (is_omni_mode)
        {
            // 全向模式保留当前 yaw，不随速度方向变化
            theta = traj.back()(2);
        }
        else
        {
            theta = std::atan2(curr_pt.y() - prev_pt.y(), curr_pt.x() - prev_pt.x());
            normalizeAngle(traj.back()(2), theta);
        }
        node << curr_pt.x(), curr_pt.y(), theta, theta - traj.back()(2), seg_len;
        traj.push_back(node);
    }
}

// 检查线段 start_pt 到 end_pt 是否靠近障碍，位置单位 m。
// 沿线段每隔 min(0.05, 0.5 * emergency_stop_dist) 取一个样本，起点本身不取样，
// 任一样本的 SDF 值小于 emergency_stop_dist 时返回 true。
// 线段长度小于 1e-6 m 时只检查 end_pt。
bool JPS2DSearch::isSegmentUnsafe(const Eigen::Vector2d &start_pt, const Eigen::Vector2d &end_pt,
                                  double emergency_stop_dist) const
{
    double seg_len = (end_pt - start_pt).norm();
    if (seg_len < 1e-6)
    {
        return kino_states_.sdf_map_ptr->getDistWithGradBilinear(end_pt) < emergency_stop_dist;
    }

    Eigen::Vector2d dir = (end_pt - start_pt) / seg_len;
    double step = std::min(0.05, emergency_stop_dist * 0.5);

    for (double travelled = step; travelled <= seg_len; travelled += step)
    {
        Eigen::Vector2d sample = start_pt + travelled * dir;
        if (kino_states_.sdf_map_ptr->getDistWithGradBilinear(sample) < emergency_stop_dist)
        {
            return true;
        }
    }
    return false;
}

// 沿 traj 给出的折线按速度曲线重新生成采样点，起点速度取 kino_states_.initial_velocity。
// dt 为速度更新周期 s，min_step 为单步最小位移 m，且不小于 1e-3 m。
// 每一步先确定目标速度 min(max_vel, sqrt(2 * max_acc * 剩余路程 + 0.01))，使终点前能减速，
// 当前速度每步最多变化 max_acc * dt，再沿折线前进 max(min_step, 速度 * dt)，
// 但不越过当前目标折线点。初速度接近 0 时，改用 min(max_vel, max_acc * dt) 作为起步速度，
// 方向取折线第一段。
// yaw 取前进方向，全向模式下保持不变。末点位置对齐到折线末点，
// 重采样结束时的速度写入 current_state_VAJ.x()。
// traj 少于两个点时只把 current_state_VAJ.x() 置为初速度大小。
void JPS2DSearch::resampleWithInitialVelocity(std::vector<Eigen::VectorXd> &traj, double dt,
                                              double min_step)
{
    if (traj.size() < 2)
    {
        kino_states_.current_state_VAJ.x() = kino_states_.initial_velocity.norm();
        return;
    }

    std::vector<Eigen::VectorXd> ref = traj;
    traj.clear();
    traj.reserve(ref.size());

    const double step = std::max(min_step, 1e-3);
    Eigen::Vector2d cur_pos = ref.front().head<2>();
    Eigen::Vector2d cur_vel = kino_states_.initial_velocity;
    double cur_speed = cur_vel.norm();

    if (cur_speed < 1e-4 && ref.size() > 1)
    {
        Eigen::Vector2d dir = (ref[1].head<2>() - ref[0].head<2>());
        double len = dir.norm();
        if (len > 1e-6)
        {
            dir /= len;
            cur_speed = std::min(kino_states_.max_vel, kino_states_.max_acc * dt);
            cur_vel = dir * cur_speed;
        }
    }

    traj.push_back(ref.front());

    // remaining_dists[k] 是从折线第 k 个点到末点的折线长度，用于减速判断
    std::vector<double> remaining_dists(ref.size(), 0.0);
    for (int k = static_cast<int>(ref.size()) - 2; k >= 0; --k)
    {
        remaining_dists[k] =
            remaining_dists[k + 1] + (ref[k + 1].head<2>() - ref[k].head<2>()).norm();
    }

    size_t ref_idx = 1;
    while (ref_idx < ref.size())
    {
        Eigen::Vector2d target = ref[ref_idx].head<2>();
        Eigen::Vector2d diff = target - cur_pos;
        double dist = diff.norm();
        if (dist < 1e-5)
        {
            ++ref_idx;
            continue;
        }
        Eigen::Vector2d dir = diff / dist;

        // 计算到轨迹终点的剩余距离
        double remaining_dist = remaining_dists[ref_idx] + dist;

        // 计算安全减速需要的速度上限: v² = 2*a*d => v = sqrt(2*a*d)
        double decel_limited_speed = std::sqrt(2.0 * kino_states_.max_acc * remaining_dist + 0.01);
        double target_speed = std::min(kino_states_.max_vel, decel_limited_speed);

        // 根据加速度限制调整速度（支持加速和减速）
        if (cur_speed < target_speed)
        {
            cur_speed = std::min(target_speed, cur_speed + kino_states_.max_acc * dt);
        }
        else if (cur_speed > target_speed)
        {
            cur_speed = std::max(target_speed, cur_speed - kino_states_.max_acc * dt);
        }

        double move = std::min(dist, std::max(step, cur_speed * dt));
        Eigen::Vector2d next_pos = cur_pos + dir * move;
        Eigen::Vector2d next_vel = dir * cur_speed;

        double next_yaw;
        if (is_omni_mode)
        {
            next_yaw = traj.back()(2);
        }
        else
        {
            next_yaw = (cur_speed > 1e-5) ? std::atan2(next_vel.y(), next_vel.x()) : traj.back()(2);
        }
        normalizeAngle(traj.back()(2), next_yaw);

        Eigen::VectorXd node(5);
        node << next_pos.x(), next_pos.y(), next_yaw, next_yaw - traj.back()(2), move;
        traj.push_back(node);

        cur_pos = next_pos;
        cur_vel = next_vel;
        if ((target - cur_pos).norm() < 1e-4)
            ++ref_idx;
    }

    traj.back().head<2>() = ref.back().head<2>();
    kino_states_.current_state_VAJ.x() = cur_speed;
}

// 把 sample_trajs 的末点对齐到几何路径终点，并重算末点的 yaw、dyaw 和 ds。
// 末点位置取 geometric_path.back()，末点 yaw 取 end_state_pos_yaw.z()，
// dyaw 为末点 yaw 与前一采样点 yaw 之差并归一化，ds 为两点间距。
// 只有一个采样点时 dyaw 与 ds 置 0。采样序列或几何路径为空时不处理。
void JPS2DSearch::alignTrajectoryEndpoint()
{
    if (kino_states_.sample_trajs.empty() || kino_states_.geometric_path.empty())
    {
        return;
    }

    Eigen::VectorXd &final_node = kino_states_.sample_trajs.back();
    final_node.head<2>() = kino_states_.geometric_path.back();
    double final_yaw = kino_states_.end_state_pos_yaw.z();

    if (kino_states_.sample_trajs.size() > 1)
    {
        Eigen::VectorXd &prev_node =
            kino_states_.sample_trajs[kino_states_.sample_trajs.size() - 2];
        double final_ds = (final_node.head<2>() - prev_node.head<2>()).norm();

        if (final_ds > 1e-4)
        {
            double yaw = atan2(final_node(1) - prev_node(1), final_node(0) - prev_node(0));
            normalizeAngle(prev_node(2), yaw);
            final_node(2) = yaw;
        }
        else
        {
            final_node(2) = prev_node(2);
        }

        normalizeAngle(final_node(2), final_yaw);
        final_node(3) = final_yaw - prev_node(2);
        normalizeAngle(0.0, final_node(3));
        final_node(2) = final_yaw;
        final_node(4) = final_ds;
    }
    else
    {
        final_node(2) = final_yaw;
        final_node(3) = 0.0;
        final_node(4) = 0.0;
    }
}

// 加密采样序列，使相邻采样点的位置间距不超过 max_seg_len，单位 m。
// 新增点沿线段等距分布，yaw 在两端点之间线性插值，dyaw 与 ds 随之重算。
// 位置重合的相邻点直接保留并把 ds 置 0。
// 点数少于 2 个或 max_seg_len 不大于 1e-4 时不处理。
void JPS2DSearch::densifyForTiming(std::vector<Eigen::VectorXd> &traj, double max_seg_len)
{
    if (traj.size() < 2 || max_seg_len <= 1e-4)
    {
        return;
    }

    std::vector<Eigen::VectorXd> dense;
    dense.reserve(traj.size() * 2);
    dense.push_back(traj.front());

    for (size_t i = 1; i < traj.size(); ++i)
    {
        Eigen::VectorXd target = traj[i];
        Eigen::Vector2d start_pos = dense.back().head<2>();
        Eigen::Vector2d end_pos = target.head<2>();
        double seg_len = (end_pos - start_pos).norm();

        double yaw_start = dense.back()(2);
        double yaw_end = target(2);
        normalizeAngle(yaw_start, yaw_end);
        target(2) = yaw_end;

        if (seg_len < 1e-6)
        {
            target(3) = yaw_end - yaw_start;
            normalizeAngle(0.0, target(3));
            target(4) = 0.0;
            dense.push_back(target);
            continue;
        }

        int pieces = std::max(1, static_cast<int>(std::ceil(seg_len / max_seg_len)));
        double step_len = seg_len / pieces;
        Eigen::Vector2d dir = (end_pos - start_pos) / seg_len;

        for (int p = 1; p <= pieces; ++p)
        {
            double dist = step_len * p;
            if (p == pieces)
            {
                Eigen::VectorXd node = target;
                normalizeAngle(dense.back()(2), node(2));
                node(3) = node(2) - dense.back()(2);
                normalizeAngle(0.0, node(3));
                node(4) = (node.head<2>() - dense.back().head<2>()).norm();
                dense.push_back(node);
            }
            else
            {
                Eigen::Vector2d pos = start_pos + dir * dist;
                double yaw_interp =
                    yaw_start + (yaw_end - yaw_start) * (static_cast<double>(p) / pieces);
                normalizeAngle(dense.back()(2), yaw_interp);
                Eigen::VectorXd mid_state(5);
                mid_state << pos.x(), pos.y(), yaw_interp, yaw_interp - dense.back()(2), step_len;
                normalizeAngle(0.0, mid_state(3));
                dense.push_back(mid_state);
            }
        }
    }

    traj.swap(dense);
}

// 对 getSampleTraj 得到的采样序列统一后处理，依次为：
// 1. 多于一个采样点时调用 resampleWithInitialVelocity，以 max(0.01, sample_time) 为速度更新周期、
//    0.03 m 为最小步长重采样，否则把 current_state_VAJ.x() 置为初速度大小。
// 2. alignTrajectoryEndpoint 对齐终点。
// 3. densifyForTiming 把相邻点间距加密到 0.05 m 以内。
// 采样序列为空时只把 current_state_VAJ.x() 置为初速度大小。
void JPS2DSearch::finalizeTrajectory()
{
    if (kino_states_.sample_trajs.empty())
    {
        kino_states_.current_state_VAJ.x() = kino_states_.initial_velocity.norm();
        return;
    }

    if (kino_states_.sample_trajs.size() > 1)
    {
        double dt = std::max(0.01, kino_states_.sample_time);
        resampleWithInitialVelocity(kino_states_.sample_trajs, dt, 0.03);
    }
    else
    {
        kino_states_.current_state_VAJ.x() = kino_states_.initial_velocity.norm();
    }

    alignTrajectoryEndpoint();
    densifyForTiming(kino_states_.sample_trajs, 0.05);

    std::cout << "[JPS Kino] Final sampling finished. Total samples: "
              << kino_states_.sample_trajs.size() << std::endl;
}

// 生成沿初速度方向制动到停止的采样点，追加到 traj，制动终点写入 final_brake_pos。
// 用于初速度方向与几何路径方向冲突较大时，先沿当前方向停下，再由调用方接回几何路径。
// 初速度小于 0.21 m/s 时不追加采样，final_brake_pos 取起点。
// 制动距离为 v^2 / (2 * max_acc)，沿初速度方向每 0.2 m 取一个采样点，yaw 保持起点 yaw，
// 最后一个采样点落在制动终点。任一采样点的 SDF 值小于 safe_dist 时放弃，
// 清空 traj 并让 final_brake_pos 取起点。
void JPS2DSearch::generateStopAndGoSamples(std::vector<Eigen::VectorXd> &traj,
                                           Eigen::Vector2d &final_brake_pos)
{
    const double initial_vel_norm = kino_states_.initial_velocity.norm();
    if (initial_vel_norm < 0.21)
    {
        final_brake_pos = kino_states_.start_state_pos_yaw.head<2>();
        return;
    }

    std::cout << "[JPS Kino Decision] Executing STOP-AND-GO maneuver." << std::endl;
    const double brake_dist = (initial_vel_norm * initial_vel_norm) / (2.0 * kino_states_.max_acc);
    const Eigen::Vector2d brake_dir = kino_states_.initial_velocity.normalized();
    const double start_yaw = kino_states_.start_state_pos_yaw.z();
    Eigen::Vector2d current_pos = kino_states_.start_state_pos_yaw.head<2>();
    const double sample_step = 0.2;
    double traveled_dist = 0.0;

    while (traveled_dist < brake_dist)
    {
        Eigen::Vector2d next_pos = current_pos + brake_dir * sample_step;
        if (kino_states_.sdf_map_ptr->getDistWithGradBilinear(next_pos) < kino_states_.safe_dist)
        {
            std::cerr << "[JPS Kino Decision] Stop-and-go maneuver aborted, brake path is not safe!"
                      << std::endl;
            traj.clear();
            final_brake_pos = kino_states_.start_state_pos_yaw.head<2>();
            return;
        }
        traveled_dist += sample_step;
        if (traveled_dist >= brake_dist)
            break;

        Eigen::VectorXd new_state(5);
        new_state << next_pos.x(), next_pos.y(), start_yaw, 0.0, sample_step;
        traj.push_back(new_state);
        current_pos = next_pos;
    }

    final_brake_pos = kino_states_.start_state_pos_yaw.head<2>() + brake_dir * brake_dist;
    double last_step = (final_brake_pos - current_pos).norm();
    Eigen::VectorXd final_state(5);
    final_state << final_brake_pos.x(), final_brake_pos.y(), start_yaw, 0.0, last_step;
    traj.push_back(final_state);
}

// 预测引导：用质点模型仿真机器人沿几何路径跟踪并减速，生成起始阶段的采样点。
// turn_weight 为跟踪加速度的权重，其余 1 - turn_weight 分给反向制动加速度，取值越小越偏向减速。
// dense_geometric_path 为加密后的几何路径，start_state5d 为首个采样点。
// 结果写入 traj_out，首个元素为 start_state5d。
// 仿真中出现点或线段的 SDF 值小于 0.6 * safe_dist 时，violated_safety 置 true 并返回 false。
// 仿真最长 2 s，每个周期 sample_time 执行以下计算：
// 1. 把当前位置投影到几何路径，得到横向误差，以及速度方向与路径方向的夹角。
// 2. 沿路径取前视点，前视距离为 |v| * T_p + 0.5 m，T_p = min(1, 0.4 + 0.1 * |v|) s，
//    跟踪加速度按 T_p 内到达前视点计算。
// 3. SDF 值小于 1.2 * safe_dist 时，叠加沿 SDF 梯度方向的排斥加速度。
// 4. 合成加速度为 turn_weight * 跟踪 + (1 - turn_weight) * 制动 + 排斥，限幅到 max_acc，
//    积分得到新的位置和速度，速度再按路径曲率估计的上限限幅。
// 5. 经过 0.3 s 后，横向误差和夹角都较小，或速度方向与路径方向高度一致，即认为收敛。
// 收敛后用三次 Bezier 曲线接回几何路径，剩余路径按刚性采样追加。
bool JPS2DSearch::tryPredictiveWithWeight(double turn_weight,
                                          const std::vector<Eigen::Vector2d> &dense_geometric_path,
                                          const Eigen::VectorXd &start_state5d,
                                          std::vector<Eigen::VectorXd> &traj_out,
                                          bool &violated_safety)
{
    // 当前行进方向的单位向量：优先取 traj_seq 末两点连线，间距须大于 1e-3 m，
    // 其次取初速度方向，最后取 +x 方向
    auto estimateHeading = [&](const std::vector<Eigen::VectorXd> &traj_seq) -> Eigen::Vector2d
    {
        if (traj_seq.size() >= 2)
        {
            Eigen::Vector2d diff =
                traj_seq.back().head<2>() - traj_seq[traj_seq.size() - 2].head<2>();
            double norm = diff.norm();
            if (norm > 1e-3)
            {
                return diff / norm;
            }
        }
        if (kino_states_.initial_velocity.norm() > 1e-3)
        {
            return kino_states_.initial_velocity.normalized();
        }
        return Eigen::Vector2d::UnitX();
    };

    // 从 traj_seq 末点出发，用三次 Bezier 曲线接到 remain_path 上的退出点，
    // 再把 remain_path 退出点之后的部分按刚性采样追加。
    // 起始切线取当前行进方向，退出点是 remain_path 上累计长度首次达到 blend_len 的顶点，
    // 路径不足时取最后一个顶点，终点切线取退出点所在线段的方向。
    // blend_len 取 transition_distance 并限制在 [0.8, 3.5] m。
    auto appendBlendedConnection =
        [&](std::vector<Eigen::VectorXd> &traj_seq, const std::vector<Eigen::Vector2d> &remain_path)
    {
        if (traj_seq.empty() || remain_path.size() < 2)
        {
            return;
        }

        Eigen::Vector2d start_heading = estimateHeading(traj_seq);
        if (start_heading.norm() < 1e-6)
        {
            Eigen::Vector2d alt = remain_path[1] - remain_path[0];
            if (alt.norm() > 1e-6)
            {
                start_heading = alt.normalized();
            }
            else
            {
                start_heading = Eigen::Vector2d::UnitX();
            }
        }

        double blend_len = std::clamp(kino_states_.transition_distance, 0.8, 3.5);
        if (!std::isfinite(blend_len) || blend_len < 0.5)
        {
            blend_len = 0.5;
        }

        size_t exit_idx = 1;
        double accum = 0.0;
        for (size_t i = 0; i < remain_path.size() - 1; ++i)
        {
            Eigen::Vector2d diff = remain_path[i + 1] - remain_path[i];
            double seg_len = diff.norm();
            if (seg_len < 1e-6)
            {
                continue;
            }
            accum += seg_len;
            exit_idx = i + 1;
            if (accum >= blend_len)
            {
                break;
            }
        }
        exit_idx = std::min(exit_idx, remain_path.size() - 1);
        Eigen::Vector2d exit_point = remain_path[exit_idx];

        Eigen::Vector2d exit_heading = Eigen::Vector2d::Zero();
        if (exit_idx > 0)
        {
            Eigen::Vector2d diff = remain_path[exit_idx] - remain_path[exit_idx - 1];
            if (diff.norm() > 1e-6)
            {
                exit_heading = diff.normalized();
            }
        }
        if (exit_heading.norm() < 1e-6 && remain_path.size() >= 2)
        {
            Eigen::Vector2d diff = remain_path.back() - remain_path[remain_path.size() - 2];
            if (diff.norm() > 1e-6)
            {
                exit_heading = diff.normalized();
            }
            else
            {
                exit_heading = start_heading;
            }
        }

        // Bezier 控制点 c0 到 c3，两个内部控制点距端点 ctrl_scale。
        // 曲线按约 0.12 m 间距采样，至少 4 个点，与上一采样点间距小于 1e-5 m 的点跳过
        Eigen::Vector2d c0 = traj_seq.back().head<2>();
        double ctrl_scale = std::max(0.25, blend_len * 0.35);
        Eigen::Vector2d c1 = c0 + start_heading * ctrl_scale;
        Eigen::Vector2d c3 = exit_point;
        Eigen::Vector2d c2 = c3 - exit_heading * ctrl_scale;

        int samples = std::max(4, static_cast<int>(std::ceil(blend_len / 0.12)));
        Eigen::VectorXd node(5);
        for (int i = 1; i <= samples; ++i)
        {
            double t = static_cast<double>(i) / static_cast<double>(samples);
            double omt = 1.0 - t;
            Eigen::Vector2d pos = omt * omt * omt * c0 + 3.0 * omt * omt * t * c1 +
                                  3.0 * omt * t * t * c2 + t * t * t * c3;
            if (i == samples)
            {
                pos = c3;
            }
            Eigen::Vector2d dpos =
                3.0 * omt * omt * (c1 - c0) + 6.0 * omt * t * (c2 - c1) + 3.0 * t * t * (c3 - c2);
            double yaw = traj_seq.back()(2);
            if (!is_omni_mode && dpos.norm() > 1e-4)
            {
                double target_yaw = std::atan2(dpos.y(), dpos.x());
                normalizeAngle(yaw, target_yaw);
                yaw = target_yaw;
            }

            double ds = (pos - traj_seq.back().head<2>()).norm();
            if (ds < 1e-5)
            {
                continue;
            }

            node << pos.x(), pos.y(), yaw, yaw - traj_seq.back()(2), ds;
            traj_seq.push_back(node);
        }

        std::vector<Eigen::Vector2d> tail;
        for (size_t k = exit_idx; k < remain_path.size(); ++k)
        {
            tail.push_back(remain_path[k]);
        }
        if (tail.size() >= 2)
        {
            appendRigidSamples(traj_seq, tail, false);
        }
    };

    // 仿真初值：位置和速度取规划起点状态
    traj_out.clear();
    traj_out.push_back(start_state5d);

    Eigen::Vector2d current_pos = kino_states_.start_state_pos_yaw.head<2>();
    Eigen::Vector2d current_vel = kino_states_.initial_velocity;

    const double dt = kino_states_.sample_time;
    const double max_sim_time = 2.0;
    const double emergency_stop_dist = 0.6 * kino_states_.safe_dist;

    // proj_search_hint 是下一次投影的起始线段，避免每个周期都从路径开头搜索
    size_t proj_search_hint = 0;
    int last_proj_idx = -1;
    violated_safety = false;

    for (double t = 0.0; t < max_sim_time; t += dt)
    {
        auto proj_info = getProjectionOnPath(dense_geometric_path, current_pos, proj_search_hint);
        last_proj_idx = proj_info.first;
        proj_search_hint = (proj_info.first >= 0) ? static_cast<size_t>(proj_info.first) : 0;

        if (last_proj_idx < 0 || last_proj_idx >= static_cast<int>(dense_geometric_path.size()) - 1)
        {
            break;
        }

        // 横向误差、速度方向与路径方向的夹角，以及前视距离
        Eigen::Vector2d path_dir =
            (dense_geometric_path[last_proj_idx + 1] - dense_geometric_path[last_proj_idx])
                .normalized();
        double lateral_error = (current_pos - proj_info.second).norm();
        Eigen::Vector2d vel_dir = (current_vel.norm() > 1e-6) ? current_vel.normalized() : path_dir;
        double angle_error = acos(std::clamp(vel_dir.dot(path_dir), -1.0, 1.0));

        const double T_p = std::min(1.0, 0.4 + current_vel.norm() * 0.1);
        double lookahead_dist = current_vel.norm() * T_p + 0.5;

        // 估算当前位置附近的路径曲率，曲率限速为 sqrt(0.6 * max_acc / 曲率)，不超过 max_vel
        double curvature = estimateLocalCurvature(dense_geometric_path, last_proj_idx);
        double curvature_vel_limit =
            (curvature > 1e-4)
                ? std::min(kino_states_.max_vel, std::sqrt(0.6 * kino_states_.max_acc / curvature))
                : kino_states_.max_vel;
        // 软限制：实际速度上限为曲率限速占 0.3、max_vel 占 0.7 的加权，避免曲率对速度影响过大
        double effective_vel_limit = 0.3 * curvature_vel_limit + 0.7 * kino_states_.max_vel;

        // 从投影点沿路径前进 lookahead_dist 得到前视点，路径不足时取路径终点
        Eigen::Vector2d target_point = proj_info.second;
        double dist_traveled = 0.0;
        for (size_t i = last_proj_idx; i < dense_geometric_path.size() - 1; ++i)
        {
            double seg_len = (dense_geometric_path[i + 1] - dense_geometric_path[i]).norm();
            if (dist_traveled + seg_len >= lookahead_dist)
            {
                double ratio = (lookahead_dist - dist_traveled) / seg_len;
                target_point = dense_geometric_path[i] +
                               ratio * (dense_geometric_path[i + 1] - dense_geometric_path[i]);
                break;
            }
            dist_traveled += seg_len;
            if (i == dense_geometric_path.size() - 2)
                target_point = dense_geometric_path.back();
        }

        // 跟踪加速度：恒定加速度在 T_p 内从当前位置和速度到达前视点所需的值
        Eigen::Vector2d a_tracking =
            2.0 * (target_point - current_pos - current_vel * T_p) / (T_p * T_p);

        // 排斥加速度：进入障碍影响范围后，大小随接近程度平方增长，最大 0.8 * max_acc，
        // 方向沿 SDF 梯度，即远离障碍
        Eigen::Vector2d grad = Eigen::Vector2d::Zero();
        Eigen::Vector2d a_repulsive = Eigen::Vector2d::Zero();
        const double influence_dist = 1.2 * kino_states_.safe_dist;
        double dist =
            kino_states_.sdf_map_ptr->getDistWithGradBilinear(current_pos, grad, influence_dist);
        if (dist < influence_dist && grad.squaredNorm() > 1e-9)
        {
            double repulsive_magnitude =
                kino_states_.max_acc * 0.8 * std::pow((influence_dist - dist) / influence_dist, 2);
            a_repulsive = repulsive_magnitude * grad.normalized();
        }

        // 制动加速度：与速度反向，大小 max_acc
        Eigen::Vector2d a_brake = Eigen::Vector2d::Zero();
        if (current_vel.norm() > 1e-4)
        {
            a_brake = -current_vel.normalized() * kino_states_.max_acc;
        }

        Eigen::Vector2d a_desired =
            turn_weight * a_tracking + (1.0 - turn_weight) * a_brake + a_repulsive;
        if (a_desired.norm() > kino_states_.max_acc)
        {
            a_desired = a_desired.normalized() * kino_states_.max_acc;
        }

        // 匀加速积分一个周期，随后限制速度矢量范数不超过 effective_vel_limit
        current_pos += current_vel * dt + 0.5 * a_desired * dt * dt;
        current_vel += a_desired * dt;

        double current_speed = current_vel.norm();
        if (current_speed > effective_vel_limit)
        {
            current_vel = current_vel.normalized() * effective_vel_limit;
        }

        // 记录新的采样点，yaw 取速度方向，全向模式下保持不变；随后做安全检查
        Eigen::VectorXd last_state_5d = traj_out.back();
        double next_yaw;
        if (is_omni_mode)
        {
            next_yaw = last_state_5d(2);
        }
        else
        {
            next_yaw = (current_vel.norm() > 1e-6) ? atan2(current_vel.y(), current_vel.x())
                                                   : last_state_5d(2);
            normalizeAngle(last_state_5d(2), next_yaw);
        }

        Eigen::VectorXd new_state_5d(5);
        new_state_5d << current_pos.x(), current_pos.y(), next_yaw, next_yaw - last_state_5d(2),
            (current_pos - last_state_5d.head<2>()).norm();
        traj_out.push_back(new_state_5d);

        bool point_unsafe =
            kino_states_.sdf_map_ptr->getDistWithGradBilinear(current_pos) < emergency_stop_dist;
        bool segment_unsafe =
            isSegmentUnsafe(last_state_5d.head<2>(), current_pos, emergency_stop_dist);

        if (point_unsafe || segment_unsafe)
        {
            violated_safety = true;
            break;
        }

        // 收敛判断：速度方向与路径方向对齐时可更快退出，横向误差和夹角用本周期开头的值
        double alignment = vel_dir.dot(path_dir);
        bool well_aligned = (alignment > 0.95); // 方向高度相近
        bool converged = (lateral_error < 0.25 && angle_error < 0.25);
        if (t > 0.3 && (converged || (well_aligned && lateral_error < 0.4)))
        {
            break;
        }
    }

    if (violated_safety || traj_out.size() <= 1)
        return false;

    // 把仿真末点投影回几何路径，从投影点起的剩余路径用于接回
    if (last_proj_idx != -1 && static_cast<size_t>(last_proj_idx) < dense_geometric_path.size() - 1)
    {
        auto final_proj_info =
            getProjectionOnPath(dense_geometric_path, traj_out.back().head<2>(), last_proj_idx);
        std::vector<Eigen::Vector2d> remaining_path;
        remaining_path.push_back(final_proj_info.second);
        for (size_t i = final_proj_info.first + 1; i < dense_geometric_path.size(); ++i)
            remaining_path.push_back(dense_geometric_path[i]);
        appendBlendedConnection(traj_out, remaining_path);
    }
    return true;
}

// 生成考虑初速度的位置序列 sample_trajs，按初速度与几何路径起始方向的关系分三档处理：
// 1. 初速度小于 0.1 m/s：直接沿几何路径刚性采样。
// 2. 初速度方向与路径起始方向的点积小于 -0.6，方向冲突较大：先沿初速度方向制动停止，
//    再接回几何路径。制动采样为空时依次尝试上一条 MINCO 轨迹回退和刚性采样。
// 3. 其他情况：做预测引导仿真，跟踪权重从 1.0 逐级降到 0.0，取第一个成功的结果。
//    全部失败时，出现过安全违规则改用制动方案，否则退回刚性采样。
// 最后由 finalizeTrajectory 重采样、对齐终点并加密。几何路径会先被替换为加密后的路径。
void JPS2DSearch::getSampleTraj()
{
    std::cout << "[JPS KINO DEBUG] getSampleTraj开始执行" << std::endl;
    std::cout << "[JPS KINO DEBUG] 几何路径大小: " << kino_states_.geometric_path.size()
              << std::endl;

    kino_states_.sample_trajs.clear();
    if (kino_states_.geometric_path.empty())
    {
        std::cout << "[JPS KINO DEBUG] 几何路径为空，直接返回" << std::endl;
        return;
    }
    // Step 0: 几何路径按 0.1 m 加密
    const double max_segment_length = 0.1;
    std::vector<Eigen::Vector2d> dense_geometric_path =
        densifyPath(kino_states_.geometric_path, max_segment_length);
    kino_states_.geometric_path = dense_geometric_path;

    std::cout << "[JPS KINO DEBUG] 加密后路径大小: " << dense_geometric_path.size() << std::endl;
    // 首个采样点为规划起点，dyaw 与 ds 为 0
    Eigen::VectorXd start_state5d(5);
    start_state5d << kino_states_.start_state_pos_yaw.x(), kino_states_.start_state_pos_yaw.y(),
        kino_states_.start_state_pos_yaw.z(), 0.0, 0.0;
    kino_states_.sample_trajs.push_back(start_state5d);

    std::cout << "[JPS KINO DEBUG] 起始状态: (" << start_state5d[0] << ", " << start_state5d[1]
              << ", " << start_state5d[2] << ")" << std::endl;
    const double initial_vel_norm = kino_states_.initial_velocity.norm();
    bool maneuver_success = false;

    std::cout << "[JPS KINO DEBUG] 初始速度大小: " << initial_vel_norm << std::endl;
    // --- Tier 1：低速直接刚性 ---
    if (initial_vel_norm < 0.1)
    {
        std::cout << "[JPS Kino] Initial state is near static. Using RIGID_TRACKING." << std::endl;
        appendRigidSamples(kino_states_.sample_trajs, dense_geometric_path,
                           /*insert_turn_stub=*/false);
        maneuver_success = true;
    }

    // --- Tier 2：Stop-and-Go ---
    // 初速度方向与路径起始方向的点积小于 -0.6 时，先制动再接回路径，否则进入 Tier 3
    if (!maneuver_success && dense_geometric_path.size() > 1)
    {
        Eigen::Vector2d initial_path_dir =
            (dense_geometric_path[1] - dense_geometric_path[0]).normalized();
        double dot_product = kino_states_.initial_velocity.normalized().dot(initial_path_dir);

        std::cout << "[JPS KINO DEBUG] 方向点积: " << dot_product << std::endl;

        if (dot_product < -0.6)
        {
            std::cout << "[JPS Kino Decision] High directional conflict detected. "
                      << "Attempting STOP-AND-GO (Plan B)." << std::endl;

            Eigen::Vector2d brake_end_pos;
            generateStopAndGoSamples(kino_states_.sample_trajs, brake_end_pos);

            // 制动采样生成成功：把制动终点投影回几何路径，从投影点起沿剩余路径刚性采样
            if (kino_states_.sample_trajs.size() > 1)
            {
                auto proj_info = getProjectionOnPath(dense_geometric_path, brake_end_pos);
                std::vector<Eigen::Vector2d> remaining_path;
                remaining_path.push_back(proj_info.second);
                for (size_t i = proj_info.first + 1; i < dense_geometric_path.size(); ++i)
                    remaining_path.push_back(dense_geometric_path[i]);

                appendRigidSamples(kino_states_.sample_trajs, remaining_path,
                                   /*insert_turn_stub=*/true);
                maneuver_success = true;
            }
            else
            {
                // 制动采样为空：优先用上一条 MINCO 轨迹回退，不可用时退回刚性采样
                std::cerr << "[JPS Kino ULTIMATE FALLBACK] Stop-and-Go failed. "
                          << "Trying previous-minco fallback before rigid tracking." << std::endl;
                bool used_prev = false;
                if (prev_minco_traj)
                {
                    kino_states_.sample_trajs.clear();
                    kino_states_.sample_trajs.push_back(start_state5d);
                    used_prev = tryUsePreviousMincoFallback(dense_geometric_path, start_state5d);
                }
                if (!used_prev)
                {
                    kino_states_.sample_trajs.clear();
                    kino_states_.sample_trajs.push_back(start_state5d);
                    appendRigidSamples(kino_states_.sample_trajs, dense_geometric_path,
                                       /*insert_turn_stub=*/false);
                }
                maneuver_success = true;
            }
        }
    }

    // --- Tier 3：自适应权重迭代采样 ---
    // 权重越小越偏向制动，逐级尝试直到仿真不违反安全距离且能收敛
    if (!maneuver_success)
    {
        std::cout << "[JPS Kino Decision] Executing PREDICTIVE GUIDANCE "
                  << "(Plan A with adaptive weight)." << std::endl;

        std::vector<double> weight_schedule = {1.0, 0.85, 0.7, 0.55, 0.4, 0.25, 0.125, 0.0};
        std::vector<Eigen::VectorXd> candidate;
        bool planA_success = false;
        bool any_safety_violation = false;

        for (double weight : weight_schedule)
        {
            bool safety_flag = false;
            if (tryPredictiveWithWeight(weight, dense_geometric_path, start_state5d, candidate,
                                        safety_flag))
            {
                kino_states_.sample_trajs = candidate;
                maneuver_success = true;
                planA_success = true;
                break;
            }
            if (safety_flag)
                any_safety_violation = true;
        }

        // 所有权重都失败：有安全违规走制动方案 Plan B，否则退回刚性采样 Plan C
        if (!planA_success)
        {
            if (any_safety_violation)
            {
                std::cout << "[JPS Kino Decision] Plan A failed due to safety. "
                          << "Attempting STOP-AND-GO (Plan B)." << std::endl;
                kino_states_.sample_trajs.clear();
                kino_states_.sample_trajs.push_back(start_state5d);

                Eigen::Vector2d brake_end_pos;
                generateStopAndGoSamples(kino_states_.sample_trajs, brake_end_pos);

                if (kino_states_.sample_trajs.size() > 1)
                {
                    auto proj_info = getProjectionOnPath(dense_geometric_path, brake_end_pos, 0);
                    std::vector<Eigen::Vector2d> remaining_path;
                    remaining_path.push_back(proj_info.second);
                    for (size_t i = proj_info.first + 1; i < dense_geometric_path.size(); ++i)
                        remaining_path.push_back(dense_geometric_path[i]);
                    appendRigidSamples(kino_states_.sample_trajs, remaining_path,
                                       /*insert_turn_stub=*/true);
                }
                else
                {
                    std::cerr
                        << "[JPS Kino ULTIMATE FALLBACK] Predictive guidance "
                        << "and Stop-and-Go both failed. Trying previous-minco fallback then RIGID_TRACKING."
                        << std::endl;
                    bool used_prev = false;
                    kino_states_.sample_trajs.clear();
                    kino_states_.sample_trajs.push_back(start_state5d);
                    if (prev_minco_traj)
                    {
                        used_prev =
                            tryUsePreviousMincoFallback(dense_geometric_path, start_state5d);
                    }
                    if (!used_prev)
                    {
                        kino_states_.sample_trajs.clear();
                        kino_states_.sample_trajs.push_back(start_state5d);
                        appendRigidSamples(kino_states_.sample_trajs, dense_geometric_path,
                                           /*insert_turn_stub=*/false);
                    }
                }
            }
            else
            {
                std::cerr << "[JPS Kino Decision] Plan A did not converge. "
                          << "Falling back to RIGID_TRACKING (Plan C)." << std::endl;
                kino_states_.sample_trajs.clear();
                kino_states_.sample_trajs.push_back(start_state5d);
                appendRigidSamples(kino_states_.sample_trajs, dense_geometric_path,
                                   /*insert_turn_stub=*/false);
            }
        }
    }

    std::cout << "[JPS KINO DEBUG] 采样轨迹大小（最终化前）: " << kino_states_.sample_trajs.size()
              << std::endl;
    // --- 统一后处理：二次采样 + 末端对齐 ---
    finalizeTrajectory();
    std::cout << "[JPS KINO DEBUG] getSampleTraj执行完成，最终采样轨迹大小: "
              << kino_states_.sample_trajs.size() << std::endl;
}

// 把 sample_trajs 截断后按梯形速度曲线重采样为带时间的点，写入 flat_traj_，
// 并用这些点的位置覆盖 path。
// 1. 累计各采样点的路程 cum_dist。当 total_dist 加上当前点的代价
//    yaw_weight * |dyaw| + distance_weight * |ds| 达到 traj_cut_length 时，在该线段内按比例
//    插值出截断点并停止，flat_traj_.if_cut 置 true。截断后的序列保存在 cut_sample_trajs。
// 2. 以 current_state_VAJ.x() 为起始速度、0 为终点速度，用 evaluateDuration 求总时间
//    total_time，小于 1e-4 s 时取 sample_time。
// 3. 每隔 sample_time 取一个时刻，用 evaluateLength 得到该时刻已走路程，在 cum_dist 中
//    定位线段并线性插值位置与 yaw，得到 [x, y, yaw, t]。首点时间为 0，末点取截断序列的末点，
//    时间为 total_time。
// 4. UnOccupied_times 共 n + 1 项，n 为点数。前 n 项取平均间隔 total_time / (n - 1)，
//    最后一项为末点与前一点的时间差，下限 1e-4 s。
// 采样序列为空时只清空 UnOccupied_traj_pts 后返回。
void JPS2DSearch::getTrajsWithTime(std::vector<Eigen::Vector2d> &path, FlatTrajData &flat_traj_)
{
    // 添加开始日志
    std::cout << "[JPS KINO DEBUG] getTrajsWithTime开始执行" << std::endl;
    std::cout << "[JPS KINO DEBUG] 输入路径大小: " << path.size() << std::endl;
    std::cout << "[JPS KINO DEBUG] 采样轨迹大小: " << kino_states_.sample_trajs.size() << std::endl;
    flat_traj_.UnOccupied_traj_pts.clear();
    if (kino_states_.sample_trajs.empty())
    {
        std::cout << "[JPS KINO DEBUG] 采样轨迹为空，直接返回" << std::endl;
        return;
    }

    // 步骤 1：累计路程并截断。cum_dist[i] 是 cut_sample_trajs 第 i 个点处的累计路程
    kino_states_.cut_sample_trajs.clear();
    kino_states_.cut_sample_trajs.push_back(kino_states_.sample_trajs.front());

    std::vector<double> cum_dist{0.0};
    double total_dist = 0.0;
    bool if_cut = false;

    std::cout << "[JPS KINO DEBUG] 开始构建切割轨迹" << std::endl;
    for (size_t i = 1; i < kino_states_.sample_trajs.size(); ++i)
    {
        const Eigen::VectorXd &node = kino_states_.sample_trajs[i];
        double seg_w = kino_states_.yaw_weight * std::abs(node[3]) +
                       kino_states_.distance_weight * std::abs(node[4]);

        if (!if_cut && total_dist + seg_w >= kino_states_.traj_cut_length && node[4] > 1e-6)
        {
            const Eigen::VectorXd &prev = kino_states_.sample_trajs[i - 1];
            double ratio = (kino_states_.traj_cut_length - total_dist) / seg_w;
            ratio = std::clamp(ratio, 0.0, 1.0);

            Eigen::Vector2d interp_pos = prev.head<2>() + ratio * (node.head<2>() - prev.head<2>());
            double yaw_prev = prev(2);
            double yaw_node = node(2);
            normalizeAngle(yaw_prev, yaw_node);
            double interp_yaw = yaw_prev + ratio * (yaw_node - yaw_prev);
            normalizeAngle(0.0, interp_yaw);

            Eigen::VectorXd cut_node(5);
            cut_node << interp_pos.x(), interp_pos.y(), interp_yaw, ratio * node[3],
                ratio * node[4];
            kino_states_.cut_sample_trajs.push_back(cut_node);

            total_dist += ratio * node[4];
            cum_dist.push_back(total_dist);
            if_cut = true;

            std::cout << "[JPS KINO DEBUG] 轨迹被切割，索引: " << i << ", 总距离: " << total_dist
                      << ", 切割比例: " << ratio << std::endl;
            break;
        }

        kino_states_.cut_sample_trajs.push_back(node);
        total_dist += std::abs(node[4]);
        cum_dist.push_back(total_dist);
    }

    if (!if_cut)
        total_dist = cum_dist.back();

    std::cout << "[JPS KINO DEBUG] 切割后轨迹大小: " << kino_states_.cut_sample_trajs.size()
              << ", 总距离: " << total_dist << std::endl;

    // 步骤 2：梯形速度曲线下的总时间
    const double start_speed = std::max(0.0, kino_states_.current_state_VAJ.x());
    double total_time =
        evaluateDuration(total_dist, start_speed, 0.0, kino_states_.max_vel, kino_states_.max_acc);
    if (total_time < 1e-4)
        total_time = kino_states_.sample_time;

    std::cout << "[JPS KINO DEBUG] 起始速度: " << start_speed << ", 总时间: " << total_time
              << ", 采样时间: " << kino_states_.sample_time << std::endl;

    const double sample_dt = std::max(kino_states_.sample_time, 1e-3);

    // 清空并重新填充轨迹点
    flat_traj_.UnOccupied_traj_pts.clear();
    flat_traj_.UnOccupied_traj_pts.reserve(total_time / sample_dt + 2);

    // 添加起始点
    flat_traj_.UnOccupied_traj_pts.push_back(
        (Eigen::Vector4d() << kino_states_.cut_sample_trajs.front()(0),
         kino_states_.cut_sample_trajs.front()(1), kino_states_.cut_sample_trajs.front()(2), 0.0)
            .finished());

    std::cout << "[JPS KINO DEBUG] 开始时间采样，总采样数预计: " << (total_time / sample_dt + 2)
              << std::endl;

    // 步骤 3：按时间采样。seg_idx 是已走路程 arc 所在线段的终点下标，随 t 单调前移
    size_t seg_idx = 1;
    int sample_count = 0;

    for (double t = sample_dt; t < total_time - 1e-3; t += sample_dt)
    {
        double arc = evaluateLength(t, total_dist, total_time, start_speed, 0.0,
                                    kino_states_.max_vel, kino_states_.max_acc);

        while (seg_idx < cum_dist.size() && cum_dist[seg_idx] < arc)
        {
            ++seg_idx;
        }

        if (seg_idx >= cum_dist.size())
        {
            std::cout << "[JPS KINO DEBUG] 段索引超出范围: " << seg_idx
                      << ", cum_dist大小: " << cum_dist.size() << std::endl;
            break;
        }

        const Eigen::VectorXd &curr = kino_states_.cut_sample_trajs[seg_idx];
        const Eigen::VectorXd &prev = kino_states_.cut_sample_trajs[seg_idx - 1];
        double seg_len = cum_dist[seg_idx] - cum_dist[seg_idx - 1];
        double ratio = (seg_len > 1e-6) ? (arc - cum_dist[seg_idx - 1]) / seg_len : 0.0;
        ratio = std::clamp(ratio, 0.0, 1.0);

        Eigen::Vector2d pos = prev.head<2>() + ratio * (curr.head<2>() - prev.head<2>());
        double yaw_prev = prev(2);
        double yaw_curr = curr(2);
        normalizeAngle(yaw_prev, yaw_curr);
        double yaw = yaw_prev + ratio * (yaw_curr - yaw_prev);
        normalizeAngle(0.0, yaw);

        Eigen::Vector4d pt;
        pt << pos.x(), pos.y(), yaw, t;
        flat_traj_.UnOccupied_traj_pts.push_back(pt);
        sample_count++;
    }

    std::cout << "[JPS KINO DEBUG] 实际采样点数: " << sample_count << std::endl;

    // 添加终点
    const Eigen::VectorXd &last = kino_states_.cut_sample_trajs.back();
    flat_traj_.UnOccupied_traj_pts.push_back(
        (Eigen::Vector4d() << last(0), last(1), last(2), total_time).finished());

    std::cout << "[JPS KINO DEBUG] 最终轨迹点数: " << flat_traj_.UnOccupied_traj_pts.size()
              << std::endl;

    // 步骤 4：时间向量大小 = 轨迹点数 + 1
    int time_size = flat_traj_.UnOccupied_traj_pts.size() + 1;
    flat_traj_.UnOccupied_times.resize(time_size);

    // 计算平均采样时间
    double Unoccupied_sampletime = kino_states_.sample_time;
    if (total_time > 0 && flat_traj_.UnOccupied_traj_pts.size() > 1)
    {
        Unoccupied_sampletime = total_time / (flat_traj_.UnOccupied_traj_pts.size() - 1);
    }

    flat_traj_.UnOccupied_times.setOnes();
    flat_traj_.UnOccupied_times *= Unoccupied_sampletime;

    // 最后一个元素取末点时刻与前一点时刻之差
    if (flat_traj_.UnOccupied_traj_pts.size() > 0)
    {
        double total_time = flat_traj_.UnOccupied_traj_pts.back()(3);
        double last_sample_time =
            (flat_traj_.UnOccupied_traj_pts.size() > 1)
                ? flat_traj_.UnOccupied_traj_pts[flat_traj_.UnOccupied_traj_pts.size() - 2](3)
                : 0.0;
        flat_traj_.UnOccupied_times(time_size - 1) = std::max(1e-4, total_time - last_sample_time);
    }

    // 更新输出路径
    path.clear();
    for (const auto &pt : flat_traj_.UnOccupied_traj_pts)
    {
        path.push_back(Eigen::Vector2d(pt.x(), pt.y()));
    }

    flat_traj_.if_cut = if_cut;

    std::cout << "[JPS KINO DEBUG] getTrajsWithTime执行完成" << std::endl;
    std::cout << "[JPS KINO DEBUG] 更新后输出路径大小: " << path.size() << std::endl;
    std::cout << "[JPS KINO DEBUG] 时间向量大小: " << flat_traj_.UnOccupied_times.size()
              << std::endl;
    std::cout << "[JPS KINO DEBUG] 时间向量格式: 所有元素=" << Unoccupied_sampletime
              << "，最后一个元素=" << flat_traj_.UnOccupied_times(time_size - 1) << std::endl;
}

// 利用上一条 MINCO 轨迹的分段端点构造减速采样，成功时追加到 sample_trajs 并返回 true。
// 以下情况返回 false：没有上一条轨迹，初速度接近 0，沿轨迹的可用距离小于制动距离的一半，
// 或沿途线段的 SDF 值小于 0.6 * safe_dist。
// 步骤：
// 1. 把当前起点投影到上一条轨迹的端点折线上，从投影点沿折线前进，累计到制动距离
//    v^2 / (2 * max_acc) 处作为停止点。
// 2. 依次追加四段刚性采样：投影点到停止点的减速段，停止点投影到几何路径后的剩余路径，
//    从停止点沿减速段反向回到投影点，最后从投影点接整条几何路径。
bool JPS2DSearch::tryUsePreviousMincoFallback(
    const std::vector<Eigen::Vector2d> &dense_geometric_path, const Eigen::VectorXd &start_state5d)
{
    if (!prev_minco_traj)
        return false;
    if (prev_minco_traj->getPieceNum() <= 0)
        return false;

    // 提取上次轨迹的关键点（稀疏结点）
    Eigen::MatrixXd pts_mat = prev_minco_traj->getPositions();
    int cols = pts_mat.cols();
    if (cols < 2)
        return false;
    std::vector<Eigen::Vector2d> prev_pts;
    prev_pts.reserve(cols);
    for (int i = 0; i < cols; ++i)
    {
        prev_pts.emplace_back(pts_mat(0, i), pts_mat(1, i));
    }

    // 投影当前起点到上次轨迹上
    Eigen::Vector2d cur_pos = kino_states_.start_state_pos_yaw.head<2>();
    auto proj = getProjectionOnPath(prev_pts, cur_pos, 0);
    int proj_idx = proj.first;
    Eigen::Vector2d proj_pt = proj.second;
    if (proj_idx < 0)
        return false;

    double init_v = kino_states_.initial_velocity.norm();
    if (init_v < 1e-4)
        return false;
    double brake_dist = (init_v * init_v) / (2.0 * std::max(1e-6, kino_states_.max_acc));

    // 沿上次轨迹向前累计距离，找到停止点
    double acc_dist = 0.0;
    Eigen::Vector2d last_pt = proj_pt;
    int stop_idx = proj_idx;
    Eigen::Vector2d stop_pt = proj_pt;
    for (int i = proj_idx; i < static_cast<int>(prev_pts.size()) - 1; ++i)
    {
        Eigen::Vector2d p1 = (i == proj_idx) ? proj_pt : prev_pts[i];
        Eigen::Vector2d p2 = prev_pts[i + 1];
        double seg = (p2 - p1).norm();
        // 安全检查：沿段上若有障碍则放弃
        if (isSegmentUnsafe(p1, p2, 0.6 * kino_states_.safe_dist))
        {
            return false;
        }
        acc_dist += seg;
        stop_pt = p2;
        stop_idx = i + 1;
        if (acc_dist >= brake_dist)
            break;
    }

    if (acc_dist < brake_dist * 0.5)
    {
        // 无足够距离进行制动，放弃使用上次轨迹
        return false;
    }

    // 构建减速段并追加到 sample_trajs（当前已包含起点）
    std::vector<Eigen::Vector2d> brake_points;
    brake_points.push_back(proj_pt);
    for (int i = proj_idx; i <= stop_idx; ++i)
    {
        brake_points.push_back(prev_pts[i]);
    }

    appendRigidSamples(kino_states_.sample_trajs, brake_points, /*insert_turn_stub=*/true);

    // 将停止点投影回当前几何路径并接回后续几何路径继续刚性采样
    auto final_proj = getProjectionOnPath(dense_geometric_path, stop_pt, 0);
    std::vector<Eigen::Vector2d> remaining_path;
    remaining_path.push_back(final_proj.second);
    for (size_t i = final_proj.first + 1; i < dense_geometric_path.size(); ++i)
        remaining_path.push_back(dense_geometric_path[i]);

    if (remaining_path.size() >= 2)
    {
        appendRigidSamples(kino_states_.sample_trajs, remaining_path, /*insert_turn_stub=*/true);
    }

    // 从停止点沿减速段反向回到上一条轨迹上的投影点，并追加到采样序列
    std::vector<Eigen::Vector2d> reverse_path;
    reverse_path.push_back(stop_pt);
    for (int i = stop_idx - 1; i >= proj_idx; --i)
    {
        reverse_path.push_back(prev_pts[i]);
    }

    appendRigidSamples(kino_states_.sample_trajs, reverse_path, /*insert_turn_stub=*/true);

    // 从投影点起接整条几何路径
    std::vector<Eigen::Vector2d> reconnect_path;
    reconnect_path.push_back(proj_pt);
    for (size_t i = 0; i < dense_geometric_path.size(); ++i)
    {
        reconnect_path.push_back(dense_geometric_path[i]);
    }

    appendRigidSamples(kino_states_.sample_trajs, reconnect_path, /*insert_turn_stub=*/true);

    return true;
}

// 梯形速度曲线下走完路程 length 所需的时间，单位 s。
// 速度从 startV 以加速度 maxA 变化到 maxV，匀速巡航，再以 maxA 变化到 endV，
// 速度单位 m/s，加速度单位 m/s^2。路程不足以完成加减速时，按从 startV 以 maxA
// 持续加速走完 length 计算。length 小于 1e-4 m 时返回 0。
double JPS2DSearch::evaluateDuration(const double &length, const double &startV, const double &endV,
                                     const double &maxV, const double &maxA)
{
    double t = 0.0;
    if (length < 1e-4)
        return t;
    double v_s = startV;
    double v_e = endV;
    double v_m = maxV;
    double a_m = maxA;

    double t1 = std::abs(v_m - v_s) / a_m;
    double d1 = (v_s + v_m) * t1 / 2.0;

    double t3 = std::abs(v_m - v_e) / a_m;
    double d3 = (v_m + v_e) * t3 / 2.0;

    if (length >= (d1 + d3))
    {
        double d2 = length - d1 - d3;
        double t2 = d2 / v_m;
        t = t1 + t2 + t3;
    }
    else
    {
        double delta = v_s * v_s + 2 * a_m * length;
        if (delta < 0)
            delta = 0;
        t = (sqrt(delta) - v_s) / a_m;
    }
    return t;
}

// 与 evaluateDuration 使用同一条梯形速度曲线，返回 curt 时刻已走过的路程，单位 m。
// locallength 与 localtime 是全程路程和总时间。加速段 s = v_s * t + a * t^2 / 2，
// 巡航段 s = d1 + v_m * (t - t1)，减速段用全程路程减去剩余时间内将走的路程。
// 路程不足以完成加减速时，全程按持续加速计算。locallength 小于 1e-4 m 时返回 0。
double JPS2DSearch::evaluateLength(const double &curt, const double &locallength,
                                   const double &localtime, const double &startV,
                                   const double &endV, const double &maxV, const double &maxA)
{
    double s = 0;
    if (locallength < 1e-4)
        return s;
    double v_s = startV;
    double v_e = endV;
    double v_m = maxV;
    double a_m = maxA;
    double T = localtime;
    double t = curt;

    double t1 = std::abs(v_m - v_s) / a_m;
    double d1 = (v_s + v_m) * t1 / 2.0;
    double t3 = std::abs(v_m - v_e) / a_m;

    if (locallength >= d1 + (v_m + v_e) * t3 / 2.0)
    {
        double t2 = T - t1 - t3;
        if (t <= t1)
        {
            s = v_s * t + 0.5 * a_m * t * t;
        }
        else if (t <= (t1 + t2))
        {
            s = d1 + v_m * (t - t1);
        }
        else
        {
            s = locallength - (v_e * (T - t) + 0.5 * a_m * (T - t) * (T - t));
        }
    }
    else
    {
        s = v_s * t + 0.5 * a_m * t * t;
    }
    return s;
}

// 简化 path_ 中的栅格路径，保留起点和终点。
// 1. 先合并同向的连续路径点，只保留方向变化处的点。
// 2. 再从当前点出发，找到向后最远且与当前点之间直线无碰撞的路径点，直接连接，
//    重复到终点。遇到第一个有碰撞的路径点即停止向后查找。碰撞检查见 checkLineCollision。
void JPS2DSearch::removeRedundantPts()
{
    if (path_.size() <= 2)
    {
        return;
    }

    // 方向限制地图的事件边界会在同一直线上产生上百个单位步长的状态。
    // 视线检查之前先合并这些状态，使长共线路径上的简化保持线性复杂度。
    std::vector<std::shared_ptr<State>> direction_changes;
    direction_changes.reserve(path_.size());
    direction_changes.push_back(path_.front());
    // 相邻两段叉积为 0 且点积为正，即同向共线，中间点可以丢弃
    for (std::size_t i = 1; i + 1 < path_.size(); ++i)
    {
        const int ax = path_[i]->x - path_[i - 1]->x;
        const int ay = path_[i]->y - path_[i - 1]->y;
        const int bx = path_[i + 1]->x - path_[i]->x;
        const int by = path_[i + 1]->y - path_[i]->y;
        const bool same_direction = ax * by == ay * bx && ax * bx + ay * by > 0;
        if (!same_direction)
        {
            direction_changes.push_back(path_[i]);
        }
    }
    direction_changes.push_back(path_.back());
    path_.swap(direction_changes);
    if (path_.size() <= 2)
    {
        return;
    }

    // 视线简化：栅格坐标按 origin + 索引 * scale 换算为世界坐标后检查碰撞
    std::vector<std::shared_ptr<State>> optimized_path;
    optimized_path.push_back(path_.front());

    int current = 0;
    while (current < static_cast<int>(path_.size() - 1))
    {
        int furthest_visible = current + 1;
        const Eigen::Vector2d current_pos(
            path_[current]->x * map_->getScale() + map_->getOrigin().x(),
            path_[current]->y * map_->getScale() + map_->getOrigin().y());

        for (int i = current + 2; i < static_cast<int>(path_.size()); ++i)
        {
            const Eigen::Vector2d test_pos(path_[i]->x * map_->getScale() + map_->getOrigin().x(),
                                           path_[i]->y * map_->getScale() + map_->getOrigin().y());

            if (!checkLineCollision(current_pos, test_pos))
            {
                furthest_visible = i;
            }
            else
            {
                break;
            }
        }

        optimized_path.push_back(path_[furthest_visible]);
        current = furthest_visible;
    }

    path_ = optimized_path;
}
