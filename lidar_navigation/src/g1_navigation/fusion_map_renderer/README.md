# fusion_map_renderer

本地 C++17 图片节点，直接订阅地图与障碍快照，生成 Codex 的 `map_local` 和 `map_overview` PNG。地图样式取自 jiarun `g1_console` 的地图图层，无需启动网页、浏览器或 WebSocket 服务。节点只负责显示与已走路径抽稀；目标、规划和控制由原生导航栈执行。

## 输入与输出

| 方向 | 话题 | 类型 | 用途 |
| --- | --- | --- | --- |
| 输入 | `/esdf_map` | OccupancyGrid | 显示用距离场，可靠持久快照 |
| 输入 | `/dynamic_obstacles` | PointCloud2 | map_bridge 当前障碍投影，最新快照 |
| 输入 | `/static_history_obstacles` | PointCloud2 | map_bridge 世界 XYZ 历史的 XY 投影，可靠持久快照 |
| 输入 | `/g1/navigation/local_grid` | OccupancyGrid | 独立局部观测与回退显示 |
| 输入 | `/sdf_map` | SdfMap | 规划窗口几何 |
| 输入 | `/g1/navigation/state` | String JSON | 观测汇总节点的会话、位姿、目标和队列标记 |
| 输入 | `/g1/navigation/active_path` | Path | 规划路径；fusion launch 重映射至 `/g1/controller/reference_path` |
| 输出 | `/g1/navigation/map/{overview,local}/compressed` | CompressedImage | PNG，可靠持久快照 |
| 输出 | `/g1/navigation/map/views` | String JSON | 同一帧图片、几何、来源和各层年龄 |
| 输出 | `/g1/navigation/travelled_path` | Path | 抽稀后的已走路径 |

所有空间输入均使用 `map` 坐标。只读 `navigation_manager` 将当前会话的图片和几何转发到 `/g1/navigation/snapshot`，原有 Codex 图片和像素目标接口保持一致。

## 图像与视口

- `/esdf_map` 使用 RViz map 灰度：值0–100映射为 `255-floor(255×值/100)`，不透明、不做平滑插值；近障碍较黑，远处较白。浅色表示规划距离场间隙，不表示实测空闲。
- 当前障碍是橙色 `#e65100`、5像素方点，历史障碍是紫色 `#6a1b9a`、4像素方点；像素大小不随缩放改变。颜色区分数据来源，不区分移动或静止物体。
- 两个障碍图层只保留发布者的最新完整快照，有效空帧清空对应图层，不自行累积历史。保留各自原始时间，不用新 ESDF 或图片发布时间刷新障碍年龄。
- 距离场上叠加米制参考网格；已走轨迹蓝色、规划路径黄色、起点绿色，保留机器人朝向和 Codex 队列点标记。
- `local` 默认以机器人为中心，半径参数8米，矩形绘图区短边16米，画布最大960像素。`overview` 保留全局概览；两图都使用实际范围、`plot_rect`、`pixels_per_metre` 和尺寸解释像素，不依赖固定截图比例。
- `/g1/navigation/local_grid` 不覆盖 ESDF。无 ESDF 且未收到当前障碍快照时，才用黑白局部观测占据回退；有效空的当前快照不会触发旧占据回填。

显示视口不改变规划200×200米滚动窗口、局部观测50×50米或0.1米分辨率。`source_grid_topic`、`display_grid_available`、`dynamic_available`、`source_grid_available` 和 `observation_obstacle_fallback` 说明实际图层来源。距离场、当前障碍、局部观测和历史年龄独立报告；观测覆盖、未知与健康仍使用原有独立观测来源，显示发布时间不当作观测时间。

## 参数与运行

`fusion.launch.py` 启动此节点，无需另起网页或地图生成节点。参数均在启动时读取：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `snapshot_hz` | 1.0 | 图片发布频率 |
| `local_view_radius_m` | 8.0 | local 矩形短边的一半，米 |
| `local_view_image_height_px` | 960 | local 画布高度上限 |
| `travelled_path_min_spacing_m` | 0.1 | 已走路径最小采样间隔 |
| `travelled_path_capacity` | 20000 | 路径样本上限；达到后抽稀并增大间隔 |
| `travelled_path_publish_hz` | 0.5 | 路径发布频率，仅在变化时发布 |

`colcon test --packages-select fusion_map_renderer` 检查渲染、输入校验与快照行为；其中 ROS 测试固定使用隔离 domain 198、回环 DDS 和合成输入，不启动传感器或 SDK 输出。`python3 test/test_render_golden.py <render_cli路径> 12` 对照冻结的旧实现验证36组图片尺寸及坐标元数据，新配色与点大小由 C++ 像素断言验证。构建或离线验证不代表运行中的节点已更新。
