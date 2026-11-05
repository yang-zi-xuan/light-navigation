// optimizeEndpoint 的单元测试，测试地图均以 (0, 0) 为原点，用手工构造的 SDF 值验证：
// 端点已安全时保持不变，不安全时移动到最近的安全栅格中心，搜索距离、扩展数、
// 输入合法性和并列出口的限制，以及移动后的端点能让 JPS 搜索成功。
#include <gtest/gtest.h>

#include "gcopter/endpoint_optimizer.hpp"
#include "gcopter/jps_search.hpp"
#include "gcopter/sdf_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace
{

constexpr double kTolerance = 1e-9;

// 构造 width x height 栅格的地图，分辨率 scale 单位 m，所有栅格的 SDF 值都为 clearance。
sdf_map::SDFMap makeMap(int width, int height, double scale, double clearance)
{
    sdf_map::SDFMap map(Eigen::Vector2i(width, height), Eigen::Vector2d::Zero(), scale);
    std::fill(map.sdf.begin(), map.sdf.end(), clearance);
    return map;
}

// 修改栅格 (x, y) 的 SDF 值，单位 m。
void setClearance(sdf_map::SDFMap &map, int x, int y, double clearance)
{
    map.sdf[static_cast<size_t>(x + y * map.mapSize.x())] = clearance;
}

// 栅格 (x, y) 中心的世界坐标，单位 m。
Eigen::Vector2d cellCenter(const sdf_map::SDFMap &map, int x, int y)
{
    return map.getOrigin() + (Eigen::Vector2d(static_cast<double>(x), static_cast<double>(y)) +
                              Eigen::Vector2d(0.5, 0.5)) *
                                 map.getScale();
}

// 测试用搜索限制：安全距离固定 0.25 m，搜索距离与扩展数可调。
gcopter::EndpointOptimizationLimits limits(double max_distance = 1.0, int max_expanded_cells = 2048)
{
    gcopter::EndpointOptimizationLimits value;
    value.safe_distance = 0.25;
    value.max_search_distance = max_distance;
    value.max_expanded_cells = max_expanded_cells;
    return value;
}

// 15 x 7、分辨率 0.1 m 的地图：除 y = 3 这一行外 SDF 值均为 -1.0。
// 这一行从 x = 2 起向 +x 方向 SDF 值逐格上升，x = 2 到 5 依次为 -0.10、0.00、0.10、0.20，
// x = 6 起从 0.30 开始每格增加 0.10。以 (2, 3) 为起点时，最近的安全栅格是 (6, 3)，
// 路径长 0.4 m。
sdf_map::SDFMap makeEscapeCorridor()
{
    sdf_map::SDFMap map = makeMap(15, 7, 0.1, -1.0);
    setClearance(map, 2, 3, -0.10);
    setClearance(map, 3, 3, 0.00);
    setClearance(map, 4, 3, 0.10);
    setClearance(map, 5, 3, 0.20);
    for (int x = 6; x < 15; ++x)
    {
        setClearance(map, x, 3, 0.30 + 0.10 * static_cast<double>(x - 6));
    }
    return map;
}

// 端点所在栅格已安全时返回 UNCHANGED，点位、扩展数和路径均不变。
TEST(EndpointOptimizer, LeavesSafePointExactlyUnchanged)
{
    const sdf_map::SDFMap map = makeMap(10, 10, 0.1, 1.0);
    const Eigen::Vector2d original(0.37, 0.42);

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, original, limits());

    ASSERT_EQ(result.status, gcopter::EndpointOptimizationStatus::UNCHANGED);
    EXPECT_NEAR(result.point.x(), original.x(), kTolerance);
    EXPECT_NEAR(result.point.y(), original.y(), kTolerance);
    EXPECT_EQ(result.expanded_cells, 0);
    EXPECT_DOUBLE_EQ(result.travel_distance, 0.0);
    EXPECT_TRUE(result.escape_grid_path.empty());
}

// 不安全端点移动到走廊内最近的安全栅格中心，栅格路径逐步 4 邻域前进且 SDF 值不下降。
TEST(EndpointOptimizer, MovesUnsafeStartToNearestSafeCell)
{
    const sdf_map::SDFMap map = makeEscapeCorridor();
    const Eigen::Vector2d original = cellCenter(map, 2, 3);

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, original, limits());

    ASSERT_EQ(result.status, gcopter::EndpointOptimizationStatus::OPTIMIZED);
    EXPECT_NEAR(result.point.x(), cellCenter(map, 6, 3).x(), kTolerance);
    EXPECT_NEAR(result.point.y(), cellCenter(map, 6, 3).y(), kTolerance);
    EXPECT_GT(result.optimized_clearance, 0.25);
    EXPECT_NEAR(result.travel_distance, 0.4, kTolerance);
    ASSERT_EQ(result.escape_grid_path.size(), 5U);
    for (size_t index = 0; index < result.escape_grid_path.size(); ++index)
    {
        EXPECT_EQ(result.escape_grid_path[index].x(), static_cast<int>(index) + 2);
        EXPECT_EQ(result.escape_grid_path[index].y(), 3);
        if (index > 0U)
        {
            const Eigen::Vector2i step =
                result.escape_grid_path[index] - result.escape_grid_path[index - 1U];
            EXPECT_EQ(std::abs(step.x()) + std::abs(step.y()), 1);
            EXPECT_GE(map.getDistance(result.escape_grid_path[index]),
                      map.getDistance(result.escape_grid_path[index - 1U]));
        }
    }
}

// SDF 值恰好等于安全距离 0.25 m 时仍视为不安全，需要移动到 0.30 m 的相邻栅格。
TEST(EndpointOptimizer, TreatsJpsThresholdEqualityAsUnsafe)
{
    sdf_map::SDFMap map = makeMap(5, 3, 0.1, -1.0);
    setClearance(map, 1, 1, 0.25);
    setClearance(map, 2, 1, 0.30);

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, cellCenter(map, 1, 1), limits());

    ASSERT_EQ(result.status, gcopter::EndpointOptimizationStatus::OPTIMIZED);
    EXPECT_NEAR(result.point.x(), cellCenter(map, 2, 1).x(), kTolerance);
}

// 最大搜索距离 0.25 m 小于到安全栅格所需的 0.4 m，返回 NO_SAFE_POINT_WITHIN_DISTANCE。
TEST(EndpointOptimizer, EnforcesMaximumSearchDistance)
{
    const sdf_map::SDFMap map = makeEscapeCorridor();

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, cellCenter(map, 2, 3), limits(0.25, 2048));

    EXPECT_EQ(result.status, gcopter::EndpointOptimizationStatus::NO_SAFE_POINT_WITHIN_DISTANCE);
    EXPECT_FALSE(result.success());
}

// 最大扩展栅格数为 2 时，扩展 2 个栅格后返回 EXPANSION_LIMIT_REACHED。
TEST(EndpointOptimizer, EnforcesMaximumExpandedCells)
{
    const sdf_map::SDFMap map = makeEscapeCorridor();

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, cellCenter(map, 2, 3), limits(1.0, 2));

    EXPECT_EQ(result.status, gcopter::EndpointOptimizationStatus::EXPANSION_LIMIT_REACHED);
    EXPECT_EQ(result.expanded_cells, 2);
}

// 负坐标和极大坐标都返回 OUT_OF_MAP，不应访问栅格数组。
TEST(EndpointOptimizer, RejectsOutOfMapInputWithoutIndexingTheGrid)
{
    const sdf_map::SDFMap map = makeMap(10, 10, 0.1, 1.0);

    const gcopter::EndpointOptimizationResult negative_result =
        gcopter::optimizeEndpoint(map, Eigen::Vector2d(-0.01, 0.5), limits());
    const gcopter::EndpointOptimizationResult huge_result =
        gcopter::optimizeEndpoint(map, Eigen::Vector2d(1e100, 0.5), limits());

    EXPECT_EQ(negative_result.status, gcopter::EndpointOptimizationStatus::OUT_OF_MAP);
    EXPECT_FALSE(negative_result.success());
    EXPECT_EQ(huge_result.status, gcopter::EndpointOptimizationStatus::OUT_OF_MAP);
    EXPECT_FALSE(huge_result.success());
}

// SDF 数组长度与栅格总数不一致时返回 INVALID_ARGUMENT。
TEST(EndpointOptimizer, RejectsInconsistentMapStorage)
{
    sdf_map::SDFMap map = makeMap(10, 10, 0.1, 1.0);
    map.sdf.pop_back();

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, Eigen::Vector2d(0.5, 0.5), limits());

    EXPECT_EQ(result.status, gcopter::EndpointOptimizationStatus::INVALID_ARGUMENT);
    EXPECT_FALSE(result.success());
}

// 端点不安全且 max_expanded_cells 为 0 时返回 INVALID_ARGUMENT。
TEST(EndpointOptimizer, RejectsInvalidLimitsForUnsafePoint)
{
    sdf_map::SDFMap map = makeMap(5, 3, 0.1, -1.0);
    setClearance(map, 1, 1, 0.10);
    gcopter::EndpointOptimizationLimits invalid_limits = limits();
    invalid_limits.max_expanded_cells = 0;

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, cellCenter(map, 1, 1), invalid_limits);

    EXPECT_EQ(result.status, gcopter::EndpointOptimizationStatus::INVALID_ARGUMENT);
    EXPECT_FALSE(result.success());
}

// 起点 0.10 m 的邻居 SDF 值降为 0.05 m，搜索不能经过 SDF 值更低的栅格，
// 即使它的另一侧有 0.40 m 的安全栅格，也返回 NO_SAFE_POINT_WITHIN_DISTANCE。
TEST(EndpointOptimizer, DoesNotCrossTowardLowerClearance)
{
    sdf_map::SDFMap map = makeMap(5, 3, 0.1, -1.0);
    setClearance(map, 1, 1, 0.10);
    setClearance(map, 2, 1, 0.05);
    setClearance(map, 3, 1, 0.40);

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, cellCenter(map, 1, 1), limits());

    EXPECT_EQ(result.status, gcopter::EndpointOptimizationStatus::NO_SAFE_POINT_WITHIN_DISTANCE);
    EXPECT_FALSE(result.success());
}

// 起点左右两侧各有一个距离和 SDF 值都相同的安全栅格，重复调用 20 次都选 x 较小的 (2, 3)。
TEST(EndpointOptimizer, DeterministicallyChoosesOneOfEqualExits)
{
    sdf_map::SDFMap map = makeMap(7, 7, 0.1, -1.0);
    setClearance(map, 3, 3, 0.10);
    setClearance(map, 2, 3, 0.40);
    setClearance(map, 4, 3, 0.40);
    const Eigen::Vector2d original = cellCenter(map, 3, 3);

    for (int iteration = 0; iteration < 20; ++iteration)
    {
        const gcopter::EndpointOptimizationResult result =
            gcopter::optimizeEndpoint(map, original, limits());

        ASSERT_EQ(result.status, gcopter::EndpointOptimizationStatus::OPTIMIZED);
        EXPECT_NEAR(result.point.x(), cellCenter(map, 2, 3).x(), kTolerance);
        EXPECT_NEAR(result.point.y(), cellCenter(map, 2, 3).y(), kTolerance);
        ASSERT_EQ(result.escape_grid_path.size(), 2U);
        EXPECT_EQ(result.escape_grid_path.back(), Eigen::Vector2i(2, 3));
    }
}

// 与 JPS 的衔接：从原不安全起点搜索得到无穷大代价，移动到安全栅格中心后能搜到路径。
TEST(EndpointOptimizer, OptimizedStartAllowsJpsToLeaveTheObstacle)
{
    const sdf_map::SDFMap map = makeEscapeCorridor();
    const Eigen::Vector2d original = cellCenter(map, 2, 3);
    const Eigen::Vector2d goal = cellCenter(map, 12, 3);

    // 原起点：规划失败
    JPS::JPS2DSearch blocked_search(std::make_shared<sdf_map::SDFMap>(map), 0.25);
    blocked_search.setOmniMode(true);
    std::vector<Eigen::Vector2d> blocked_route;
    EXPECT_TRUE(std::isinf(blocked_search.planPath(original, goal, blocked_route)));

    const gcopter::EndpointOptimizationResult result =
        gcopter::optimizeEndpoint(map, original, limits());
    ASSERT_TRUE(result.success());
    ASSERT_TRUE(result.changed());

    // 优化后的起点：规划成功
    JPS::JPS2DSearch recovered_search(std::make_shared<sdf_map::SDFMap>(map), 0.25);
    recovered_search.setOmniMode(true);
    std::vector<Eigen::Vector2d> recovered_route;
    EXPECT_TRUE(std::isfinite(recovered_search.planPath(result.point, goal, recovered_route)));
    EXPECT_FALSE(recovered_route.empty());
}

} // namespace

TEST(SdfMapInput, FullSnapshotWithoutInitializeFlagSetsGeometry)
{
    sdf_map::SDFMap map;
    auto msg = std::make_shared<sdf_interfaces::msg::SdfMap>();
    msg->initialize = false;
    msg->map_size.x = 3;
    msg->map_size.y = 2;
    msg->origin.x = -1.0;
    msg->origin.y = 2.0;
    msg->scale = 0.1;
    msg->sdf = {1.0F, 0.5F, std::numeric_limits<float>::infinity(),
                -0.1F, 0.2F, 0.3F};
    ASSERT_TRUE(map.initFromMsg(msg));
    EXPECT_EQ(map.mapSize.x(), 3);
    EXPECT_EQ(map.mapSize.y(), 2);
    EXPECT_DOUBLE_EQ(map.origin.x(), -1.0);
    EXPECT_FLOAT_EQ(map.sdf[1], 0.5F);
    EXPECT_TRUE(std::isfinite(map.sdf[2]));
    EXPECT_GT(map.sdf[2], 1.0F);

    const auto original = map.sdf;
    msg->sdf[1] = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(map.initFromMsg(msg));
    EXPECT_EQ(map.sdf, original);
    msg->sdf[1] = -std::numeric_limits<float>::infinity();
    EXPECT_FALSE(map.initFromMsg(msg));
    EXPECT_EQ(map.sdf, original);
    msg->sdf.pop_back();
    EXPECT_FALSE(map.initFromMsg(msg));
    EXPECT_EQ(map.sdf, original);
}

TEST(JpsSparseStorage, BoundedCacheAndRepeatedQueriesKeepTheSameRoute)
{
    auto map = std::make_shared<sdf_map::SDFMap>(makeMap(40, 30, 0.1, 1.0));
    for (int y = 0; y < 25; ++y) setClearance(*map, 20, y, -1.0);
    JPS::JPS2DSearch reference(map, 0.25, 1000000);
    std::vector<Eigen::Vector2d> expected;
    const auto start = cellCenter(*map, 3, 4), goal = cellCenter(*map, 35, 7);
    const double cost = reference.planPath(start, goal, expected);
    ASSERT_TRUE(std::isfinite(cost));
    for (const size_t capacity : {size_t(0), size_t(1), size_t(8)})
    {
        JPS::JPS2DSearch bounded(map, 0.25, capacity);
        for (int repeat = 0; repeat < 3; ++repeat)
        {
            std::vector<Eigen::Vector2d> route;
            EXPECT_DOUBLE_EQ(bounded.planPath(start, goal, route), cost);
            ASSERT_EQ(route.size(), expected.size());
            for (size_t i = 0; i < route.size(); ++i) EXPECT_EQ(route[i], expected[i]);
        }
        std::vector<Eigen::Vector2d> reversed;
        EXPECT_TRUE(std::isfinite(bounded.planPath(goal, start, reversed)));
        setClearance(*map, 3, 4, -1.0);
        EXPECT_TRUE(std::isinf(bounded.planPath(start, goal, reversed)));
        setClearance(*map, 3, 4, 1.0);
    }
}

TEST(JpsSparseStorage, SixHundredMeterGeometryDoesNotAllocateGlobalDirectionTables)
{
    auto map = std::make_shared<sdf_map::SDFMap>(makeMap(6000, 6000, 0.1, -1.0));
    for (int x = 2998; x <= 3002; ++x) setClearance(*map, x, 3000, 1.0);
    JPS::JPS2DSearch search(map, 0.25);
    std::vector<Eigen::Vector2d> route;
    EXPECT_TRUE(std::isfinite(search.planPath(cellCenter(*map, 2998, 3000),
        cellCenter(*map, 3002, 3000), route)));
    EXPECT_FALSE(route.empty());
}
