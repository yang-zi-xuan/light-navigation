// 路径端点安全点搜索的实现，接口约定见 gcopter/endpoint_optimizer.hpp。
// 端点所在栅格不满足安全距离时，在 SDFMap 的 4 邻域栅格上做 Dijkstra 搜索，
// 取累计路径最短且 SDF 值大于安全距离的栅格中心作为替代端点。
#include "gcopter/endpoint_optimizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <vector>

namespace gcopter
{
namespace
{

// 距离与 SDF 值比较使用的浮点容差，单位 m。
constexpr double kComparisonEpsilon = 1e-9;

// 优先队列中的一个待扩展栅格。
struct SearchEntry
{
    double distance;  // 从输入点出发到该栅格中心的累计路径长度，单位 m
    double clearance; // 该栅格的 SDF 值，单位 m
    int x;            // 栅格索引 x，对应地图 x 方向
    int y;            // 栅格索引 y，对应地图 y 方向
    int local_index;  // 栅格在搜索窗口内的行优先线性下标
};

// 优先队列比较器，堆顶是最先扩展的元素：累计距离小者优先，距离相同时 SDF 值大者优先，
// 再相同时按 y、x 从小到大，使同一输入的搜索结果保持确定。
struct SearchEntryGreater
{
    bool operator()(const SearchEntry &lhs, const SearchEntry &rhs) const
    {
        if (lhs.distance != rhs.distance)
        {
            return lhs.distance > rhs.distance;
        }
        if (lhs.clearance != rhs.clearance)
        {
            return lhs.clearance < rhs.clearance;
        }
        if (lhs.y != rhs.y)
        {
            return lhs.y > rhs.y;
        }
        return lhs.x > rhs.x;
    }
};

// SDF 值不是 NaN 且严格大于 safe_distance 时视为安全。
bool isSafeClearance(double clearance, double safe_distance)
{
    return !std::isnan(clearance) && clearance > safe_distance;
}

} // namespace

// 为 point 搜索满足 limits 的安全端点，状态含义见头文件。主要步骤：
// 1. 检查地图与输入点是否有效，将 point 换算为栅格索引。
// 2. 读取该栅格的 SDF 值，已安全则直接返回 UNCHANGED。
// 3. 以该栅格为中心划定方形搜索窗口，在窗口内做 4 邻域 Dijkstra 扩展。
// 4. 扩展到第一个安全栅格后，沿父节点回溯得到栅格路径，并返回该栅格中心。
EndpointOptimizationResult optimizeEndpoint(const sdf_map::SDFMap &map,
                                            const Eigen::Vector2d &point,
                                            const EndpointOptimizationLimits &limits)
{
    EndpointOptimizationResult result;
    result.point = point;

    // 步骤 1：检查地图尺寸、分辨率、原点、输入点是否有限，以及 SDF 数组长度与栅格总数一致
    const Eigen::Vector2i map_size = map.getSize();
    const Eigen::Vector2d map_origin = map.getOrigin();
    const double scale = map.getScale();
    const int64_t expected_cell_count =
        static_cast<int64_t>(map_size.x()) * static_cast<int64_t>(map_size.y());
    if (!point.allFinite() || !map_origin.allFinite() || map_size.x() <= 0 || map_size.y() <= 0 ||
        !std::isfinite(scale) || scale <= 0.0 || expected_cell_count <= 0 ||
        static_cast<uint64_t>(expected_cell_count) >
            static_cast<uint64_t>(std::numeric_limits<size_t>::max()) ||
        map.getSDFGrid().size() != static_cast<size_t>(expected_cell_count))
    {
        result.status = EndpointOptimizationStatus::INVALID_ARGUMENT;
        return result;
    }

    // 将输入点换算为栅格坐标并向下取整得到所在栅格，栅格 (x, y) 覆盖
    // [origin + (x, y) * scale, origin + (x + 1, y + 1) * scale)，落在范围外返回 OUT_OF_MAP
    const Eigen::Array2d grid_position = (point - map_origin).array() / scale;
    if (!grid_position.allFinite() || grid_position.x() < 0.0 || grid_position.y() < 0.0 ||
        grid_position.x() >= static_cast<double>(map_size.x()) ||
        grid_position.y() >= static_cast<double>(map_size.y()))
    {
        result.status = EndpointOptimizationStatus::OUT_OF_MAP;
        return result;
    }
    const Eigen::Vector2i start_grid(static_cast<int>(std::floor(grid_position.x())),
                                     static_cast<int>(std::floor(grid_position.y())));
    if (!map.isInMap(start_grid))
    {
        result.status = EndpointOptimizationStatus::OUT_OF_MAP;
        return result;
    }

    // 步骤 2：读取原栅格 SDF 值。未优化时 optimized_clearance 与 original_clearance 相同
    result.original_clearance = map.getDistance(start_grid);
    result.optimized_clearance = result.original_clearance;
    if (!std::isfinite(limits.safe_distance) || limits.safe_distance < 0.0)
    {
        result.status = EndpointOptimizationStatus::INVALID_ARGUMENT;
        return result;
    }
    if (isSafeClearance(result.original_clearance, limits.safe_distance))
    {
        result.status = EndpointOptimizationStatus::UNCHANGED;
        return result;
    }

    if (!std::isfinite(limits.max_search_distance) || limits.max_search_distance <= 0.0 ||
        limits.max_expanded_cells <= 0)
    {
        result.status = EndpointOptimizationStatus::INVALID_ARGUMENT;
        return result;
    }

    // 步骤 3：搜索窗口是以起点栅格为中心、半径为 ceil(max_search_distance / scale) + 1
    // 个栅格的方形区域，并裁剪到地图范围内。窗口外的栅格不参与扩展
    const double requested_cell_radius = std::ceil(limits.max_search_distance / scale) + 1.0;
    if (!std::isfinite(requested_cell_radius) ||
        requested_cell_radius > static_cast<double>(std::numeric_limits<int>::max()))
    {
        result.status = EndpointOptimizationStatus::INVALID_ARGUMENT;
        return result;
    }
    const int64_t cell_radius = static_cast<int64_t>(requested_cell_radius);
    const int min_x =
        static_cast<int>(std::max<int64_t>(0, static_cast<int64_t>(start_grid.x()) - cell_radius));
    const int max_x =
        static_cast<int>(std::min<int64_t>(static_cast<int64_t>(map_size.x()) - 1,
                                           static_cast<int64_t>(start_grid.x()) + cell_radius));
    const int min_y =
        static_cast<int>(std::max<int64_t>(0, static_cast<int64_t>(start_grid.y()) - cell_radius));
    const int max_y =
        static_cast<int>(std::min<int64_t>(static_cast<int64_t>(map_size.y()) - 1,
                                           static_cast<int64_t>(start_grid.y()) + cell_radius));
    const int window_width = max_x - min_x + 1;
    const int window_height = max_y - min_y + 1;
    const int64_t window_cell_count_64 =
        static_cast<int64_t>(window_width) * static_cast<int64_t>(window_height);
    if (window_cell_count_64 <= 0 ||
        window_cell_count_64 > static_cast<int64_t>(std::numeric_limits<int>::max()))
    {
        result.status = EndpointOptimizationStatus::INVALID_ARGUMENT;
        return result;
    }
    const int window_cell_count = static_cast<int>(window_cell_count_64);

    // 栅格索引到窗口内行优先线性下标的映射
    const auto localIndex = [min_x, min_y, window_width](int x, int y)
    {
        return (x - min_x) + (y - min_y) * window_width;
    };
    // 栅格中心的世界坐标，单位 m
    const auto cellCenter = [&map_origin, scale](int x, int y) -> Eigen::Vector2d
    {
        return (map_origin + (Eigen::Vector2d(static_cast<double>(x), static_cast<double>(y)) +
                              Eigen::Vector2d(0.5, 0.5)) *
                                 scale)
            .eval();
    };

    // 窗口内每个栅格的已知最短累计距离、父栅格下标和已扩展标记，父栅格下标为 -1 表示无父节点
    const double infinity = std::numeric_limits<double>::infinity();
    std::vector<double> best_distance(static_cast<size_t>(window_cell_count), infinity);
    std::vector<int> parent_index(static_cast<size_t>(window_cell_count), -1);
    std::vector<uint8_t> closed(static_cast<size_t>(window_cell_count), 0U);
    std::priority_queue<SearchEntry, std::vector<SearchEntry>, SearchEntryGreater> open;

    // 起点栅格的初始累计距离是输入点到该栅格中心的距离，已超出搜索距离则无解
    const int start_index = localIndex(start_grid.x(), start_grid.y());
    const double start_distance = (cellCenter(start_grid.x(), start_grid.y()) - point).norm();
    if (start_distance > limits.max_search_distance + kComparisonEpsilon)
    {
        result.status = EndpointOptimizationStatus::NO_SAFE_POINT_WITHIN_DISTANCE;
        return result;
    }
    best_distance[static_cast<size_t>(start_index)] = start_distance;
    open.push(SearchEntry{start_distance, result.original_clearance, start_grid.x(), start_grid.y(),
                          start_index});

    // 4 邻域的栅格索引增量 (dx, dy)
    static const int kDirections[4][2] = {
        {1, 0},
        {0, 1},
        {-1, 0},
        {0, -1},
    };

    // 步骤 4：Dijkstra 扩展。每次取出累计距离最小的栅格，第一个满足安全距离的栅格即为结果
    while (!open.empty())
    {
        // 扩展数达到上限后停止，在取出下一个元素之前检查
        if (result.expanded_cells >= limits.max_expanded_cells)
        {
            result.status = EndpointOptimizationStatus::EXPANSION_LIMIT_REACHED;
            return result;
        }

        // 跳过已扩展栅格，以及距离已被更短路径取代的过期队列项
        const SearchEntry current = open.top();
        open.pop();
        if (closed[static_cast<size_t>(current.local_index)] != 0U ||
            current.distance >
                best_distance[static_cast<size_t>(current.local_index)] + kComparisonEpsilon)
        {
            continue;
        }

        closed[static_cast<size_t>(current.local_index)] = 1U;
        ++result.expanded_cells;

        // 找到安全栅格：沿父节点从结果栅格回溯到起点栅格，再反转为起点到结果的顺序。
        // 回溯结果的末尾不是起点栅格说明父节点记录不自洽，按 INVALID_ARGUMENT 返回
        if (isSafeClearance(current.clearance, limits.safe_distance))
        {
            result.status = EndpointOptimizationStatus::OPTIMIZED;
            result.point = cellCenter(current.x, current.y);
            result.optimized_clearance = current.clearance;
            result.travel_distance = current.distance;
            int trace_index = current.local_index;
            while (trace_index >= 0)
            {
                const int path_x = min_x + trace_index % window_width;
                const int path_y = min_y + trace_index / window_width;
                result.escape_grid_path.emplace_back(path_x, path_y);
                if (trace_index == start_index)
                {
                    break;
                }
                trace_index = parent_index[static_cast<size_t>(trace_index)];
            }
            if (result.escape_grid_path.empty() || result.escape_grid_path.back() != start_grid)
            {
                result.status = EndpointOptimizationStatus::INVALID_ARGUMENT;
                result.escape_grid_path.clear();
                return result;
            }
            std::reverse(result.escape_grid_path.begin(), result.escape_grid_path.end());
            return result;
        }

        // 扩展 4 邻域：邻居需在窗口内、未扩展，且 SDF 值不低于当前栅格，
        // 即路径上的 SDF 值不下降。累计距离按每步一个栅格宽度 scale 递增，
        // 不得超过 max_search_distance，也不得劣于该邻居已记录的最短距离
        for (const auto &direction : kDirections)
        {
            const int next_x = current.x + direction[0];
            const int next_y = current.y + direction[1];
            if (next_x < min_x || next_x > max_x || next_y < min_y || next_y > max_y)
            {
                continue;
            }

            const int next_index = localIndex(next_x, next_y);
            if (closed[static_cast<size_t>(next_index)] != 0U)
            {
                continue;
            }

            const double next_clearance = map.getDistance(Eigen::Vector2i(next_x, next_y));
            if (std::isnan(next_clearance) ||
                next_clearance + kComparisonEpsilon < current.clearance)
            {
                continue;
            }

            const double next_distance = current.distance + scale;
            if (next_distance > limits.max_search_distance + kComparisonEpsilon ||
                next_distance + kComparisonEpsilon >=
                    best_distance[static_cast<size_t>(next_index)])
            {
                continue;
            }

            best_distance[static_cast<size_t>(next_index)] = next_distance;
            parent_index[static_cast<size_t>(next_index)] = current.local_index;
            open.push(SearchEntry{next_distance, next_clearance, next_x, next_y, next_index});
        }
    }

    // 队列耗尽仍没有安全栅格
    result.status = EndpointOptimizationStatus::NO_SAFE_POINT_WITHIN_DISTANCE;
    return result;
}

// 状态枚举对应的日志名称。
const char *endpointOptimizationStatusName(EndpointOptimizationStatus status)
{
    switch (status)
    {
    case EndpointOptimizationStatus::UNCHANGED:
        return "unchanged";
    case EndpointOptimizationStatus::OPTIMIZED:
        return "optimized";
    case EndpointOptimizationStatus::INVALID_ARGUMENT:
        return "invalid_argument";
    case EndpointOptimizationStatus::OUT_OF_MAP:
        return "out_of_map";
    case EndpointOptimizationStatus::EXPANSION_LIMIT_REACHED:
        return "expansion_limit_reached";
    case EndpointOptimizationStatus::NO_SAFE_POINT_WITHIN_DISTANCE:
        return "no_safe_point_within_distance";
    }
    return "unknown";
}

} // namespace gcopter
