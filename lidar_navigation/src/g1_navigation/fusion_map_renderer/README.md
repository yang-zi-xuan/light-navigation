# fusion_map_renderer

C++17 节点，负责融合导航的二维地图图像和行走路径。2026-11-04 起这些工作不再由 Python `navigation_manager` 执行。

## 背景与实测

`navigation_manager` 在同一进程、同一把锁下处理目标队列服务、状态发布和地图渲染。真实数据下纯 Python 渲染 overview 约 0.42 s、local 约 0.29 s，ESDF 整图校验约 0.21 s，且每秒执行，GIL 被占满。`travelled_path` 为只增不减的 Path，每秒整条重新序列化，1 小时约 3.6 万个位姿，单次 `publish()` 约 0.64 s。

改动前后在 G1 上以 `get_parameters` 往返衡量 manager 响应（融合栈不带 `--actuate`，无 SDK）：

| 指标 | 改动前 | 改动后 |
| --- | --- | --- |
| 往返 p50 / p95 / max | 56 到 148 ms / 240 到 540 ms / 580 ms | 3.5 ms / 6 到 8 ms / 17 ms |
| `manage_queue_v2` p50 | 50 ms | 4.7 ms |
| `query` p95 | 280 ms | 10.5 ms |
| snapshot 间隔 | 2.1 s | 1.00 s |

20 m 外航点加 45 m 终点入队后，首个航点 153 ms 内进入 tracking。以上为静止、实验室场景的短时测量，不含实际行走。

## 接口

| 方向 | 话题 | 类型与 QoS | 含义 |
| --- | --- | --- | --- |
| 输入 | `/g1/navigation/state` | String JSON，reliable transient_local | manager 状态：会话、位姿、起点、目标、规划窗口 |
| 输入 | `/esdf_map`、`/g1/navigation/local_grid` | OccupancyGrid | 显示用距离场和观测栅格，map 系，0.1 m |
| 输入 | `/static_history_obstacles` | PointCloud2 | 上游历史 XYZ 的 XY 投影 |
| 输入 | `/sdf_map`、`/g1/navigation/active_path` | SdfMap、Path | 规划窗口几何、当前规划路线 |
| 输出 | `/g1/navigation/map/{overview,local}/compressed` | CompressedImage，latched | PNG |
| 输出 | `/g1/navigation/map/views` | String JSON，latched | 会话、序号、渲染耗时、两个视图的几何元数据和同一帧 base64 图像 |
| 输出 | `/g1/navigation/travelled_path` | Path，latched | 抽稀后的行走路径 |

manager 只把 `views` 中与当前会话一致的图像和几何放进 `/g1/navigation/snapshot`，不一致时在 `render_errors` 中写明原因。图像与几何在同一条消息里，避免错配。

## 行为说明

- 视图几何与 `lidar_fusion/render.py` 的原实现一致，由 `test/test_render_golden.py` 对 120 组随机状态做逐像素和元数据对照，全部一致。参考实现冻结在 `test/reference/render_reference.py`。
- 行走路径按 `travelled_path_min_spacing_m`（0.1 m）抽稀，静止不增加；超过 `travelled_path_capacity` 时隔点丢弃并加倍间距；按 `travelled_path_publish_hz` 降频且仅在变化时发布。原先每个里程计样本都保留。
- 规划路线只在存在待处理或执行中的目标时绘制。原先到达后黄线可能残留。
- 历史点云任一坐标非法时整帧拒绝，ESDF 值超出 -1 到 100 时整帧拒绝，局部栅格头部或数据长度不符时忽略。

## 参数

均在启动时读取，参数描述见节点 descriptor：`snapshot_hz`、`local_view_radius_m`、`local_view_image_height_px`、`travelled_path_min_spacing_m`、`travelled_path_capacity`、`travelled_path_publish_hz`。

## 验证

- `colcon test --packages-select fusion_map_renderer`：21 项 gtest，覆盖 JSON、渲染语义、栅格与点云校验、路径抽稀。
- `python3 test/test_render_golden.py <render_cli> [cases]`：与 Python 参考逐像素对照。
- lidar_fusion 离线与隔离 ROS 测试 98 项通过（1 项按设计跳过），规划到跟踪管线测试通过。

## 遗留

manager 的目标、队列、回执和控制使能逻辑仍是 Python，本次未移植。完整 C++ 移植需要对安全相关的使能和接管逻辑单独做等价性验证。没有进行实机运动验证。
