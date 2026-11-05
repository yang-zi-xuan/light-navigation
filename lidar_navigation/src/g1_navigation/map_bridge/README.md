# 二维障碍地图

将 map 系 `/rog_map/occ`、确认历史与可选静态图合成 `/sdf_map`。参数在 `g1_navigation_bringup/config/cloud_bridge_param.yaml`，启动时读取。本包不发布运动命令。

## 高度投影

默认 `obstacle_height_reference=relative_to_odometry`，以新鲜 `/Odometry_to_base_link` 的 z 为参考，取上下各 0.5 米体素；odom_timeout_s 默认 1 秒，obstacle_min_points 默认 1。该范围不是机身包络或地面分类，带内地面和桌面也可成为占据。

已知真实地面 map z 时可显式用 ground_z 和 ground_z_m。输入须为正确 frame、有限坐标与有效源时间；没有新鲜位姿时保留旧 SDF 并报告状态。窗口内点按 XY 聚合；空动态帧清除动态占据，确认历史只由真实 free 证据撤销。

## 窗口与历史

默认工作窗 100×100 米、分辨率 0.1 米，后台最多每 10 秒重建/接纳一次，保留当前位置每边 25 米覆盖余量。当前 ROG 占据仍按 5 Hz 更新。窗口移动不改变 map 坐标系，也不清除规划目标。

`rolling_enabled=false` 才加载 600×600 米空白备用图；空白与未知均不能证明现实可通行。大窗口需重新评估内存与消息负载。

历史使用实际世界 XYZ，默认最多 1000 万确认支持，进程退出清空。生产配置要求 9 次 hit 且跨度 2.5 秒晋升，12 次连续 free 且跨度 3 秒撤销，同高度 free 间隔不超过 0.5 秒。确认不因离窗、未观测或时间自动删除；显示端不再次积累历史。

- [滚动窗口机制](ROLLING_MAP_DESIGN.md)
- [历史证据与容量](STATIC_HISTORY_DESIGN.md)
- [ROG 射线接口](../rog_map/RAY_EVIDENCE_DESIGN.md)

`/dynamic_obstacles` 只显示当前投影；`/static_history_obstacles` 显示当前窗口的历史列，固定显示 z=0.2；`/g1/static_history/status` 提供计数与版本。显示高度不是真实障碍高度。

测试位于 test，覆盖高度、里程计回调、滚动窗口、历史证据和融合。
