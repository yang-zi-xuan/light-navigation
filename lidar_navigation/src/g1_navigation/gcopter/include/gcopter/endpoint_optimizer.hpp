// 路径端点（起点或终点）的安全点搜索接口。
// 当端点所在栅格的 SDF 值不大于安全距离时，在 SDFMap 的 4 邻域栅格上向外搜索，
// 找到最近的、SDF 值大于安全距离的栅格中心作为替代端点。实现位于 endpoint_optimizer.cpp。
#ifndef GCOPTER_ENDPOINT_OPTIMIZER_HPP
#define GCOPTER_ENDPOINT_OPTIMIZER_HPP

#include "gcopter/sdf_map.hpp"

#include <Eigen/Core>

#include <vector>

namespace gcopter
{

// optimizeEndpoint 的结果状态。success() 只把 UNCHANGED 和 OPTIMIZED 视为成功。
enum class EndpointOptimizationStatus
{
    UNCHANGED,                     // 原端点已满足安全距离，点位保持不变
    OPTIMIZED,                     // 已找到替代的安全栅格中心
    INVALID_ARGUMENT,              // 地图、端点或限制参数非法，或搜索回溯结果不自洽
    OUT_OF_MAP,                    // 端点落在 SDFMap 范围之外
    EXPANSION_LIMIT_REACHED,       // 已扩展栅格数达到 max_expanded_cells 仍未找到安全点
    NO_SAFE_POINT_WITHIN_DISTANCE, // 在 max_search_distance 内没有满足条件的栅格
};

// 端点搜索的限制参数，距离单位均为米。
struct EndpointOptimizationLimits
{
    double safe_distance = 0.25;     // 安全距离，SDF 值需严格大于该值才算安全，单位 m
    double max_search_distance = 1.0; // 搜索路径的最大累计长度，单位 m
    int max_expanded_cells = 2048;   // 最多扩展的栅格数，用于限制单次搜索耗时
};

// optimizeEndpoint 的返回内容。除 status 外，其余字段仅在对应状态下有意义。
struct EndpointOptimizationResult
{
    EndpointOptimizationStatus status = EndpointOptimizationStatus::INVALID_ARGUMENT;
    Eigen::Vector2d point = Eigen::Vector2d::Zero(); // 结果端点，世界坐标，单位 m。未优化时为输入点
    double original_clearance = 0.0;  // 输入点所在栅格的 SDF 值，单位 m
    double optimized_clearance = 0.0; // 结果点所在栅格的 SDF 值，单位 m
    double travel_distance = 0.0;     // 从输入点到结果点的栅格路径累计长度，单位 m
    int expanded_cells = 0;           // 本次搜索实际扩展的栅格数
    std::vector<Eigen::Vector2i> escape_grid_path; // 从输入点栅格到结果栅格的路径，栅格索引

    // 端点可直接使用：无需调整，或已调整成功。
    bool success() const
    {
        return status == EndpointOptimizationStatus::UNCHANGED ||
               status == EndpointOptimizationStatus::OPTIMIZED;
    }

    // 端点已被移动到新的栅格中心。
    bool changed() const
    {
        return status == EndpointOptimizationStatus::OPTIMIZED;
    }
};

// 在 map 上为 point（世界坐标，单位 m）搜索满足 limits 的安全端点。
// 输入点所在栅格已安全时返回 UNCHANGED。否则按累计路径长度从小到大扩展 4 邻域栅格，
// 邻居的 SDF 值不得低于当前栅格，遇到第一个安全栅格即返回其中心。
EndpointOptimizationResult optimizeEndpoint(const sdf_map::SDFMap &map,
                                            const Eigen::Vector2d &point,
                                            const EndpointOptimizationLimits &limits);

// 返回状态对应的小写英文名称，用于日志输出。
const char *endpointOptimizationStatusName(EndpointOptimizationStatus status);

} // namespace gcopter

#endif // GCOPTER_ENDPOINT_OPTIMIZER_HPP
