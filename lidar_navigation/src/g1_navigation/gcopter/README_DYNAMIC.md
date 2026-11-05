# 动态障碍跟踪（非默认）

dynamic_obstacle_tracker 保留供显式开发，默认 classic 不启动。它处理感知数据，不发速度或 SDK 命令。核心为 `include/gcopter/dynamic_obstacle_tracker.hpp`，ROS 适配为 `src/dynamic_obstacle_tracker_node.cpp`。

输入 `/dynamic_obstacles` 是 map 系当前占据投影，包含静态墙，不自带物体身份；节点用新鲜 `/Odometry_to_base_link` 选局部 ROI。输出 `/g1/dynamic_obstacles` 为 DynamicObstacleArray，reliable/transient_local/depth 1，保留源观测时间。

中心和速度在 map 系，单位米、m/s。下游包络包含 `radius + uncertainty_radius + velocity_uncertainty*age`，仍须检查源/接收新鲜度。大表面按固定网格分片，ID 仅表示几何关联，不等于物理对象身份。

处理为体素聚合、聚类、预测位置关联和有限历史速度回归。歧义恢复未知速度；短时丢失外推并增加不确定性，超过 miss_retention 移除。无新输入只发 invalidation，不用重复缓存伪造新观测。

非法时间/frame/数值、容量超限或输入过期时输出 valid=false。新鲜空帧与无消息区分；时钟回退清历史。参数位于 dynamic_tracker.*，启动时读取；容量不足不静默截断。

占据融合、遮挡与量化会影响速度估计；名义静态分类不能覆盖对象突然加速。ROI 外仍依赖 SDF，未从 SDF 删除动态簇。测试入口为 `test/test_dynamic_obstacle_tracker.cpp`，覆盖源时间、关联、丢失、容量与表面覆盖，不代表物理安全保证。
