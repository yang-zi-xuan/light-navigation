# 雷达 ROS 接口

| 接口 | 用途 |
| --- | --- |
| `/utlidar/cloud_livox_mid360`、`/utlidar/imu_livox_mid360` | 原始点云与 IMU |
| `/g1/sensors/status` | 输入与时间映射诊断 |
| `/point_lio_enhance/lio_info` | 定位状态及匹配计数 |
| `/Odometry_to_base_link` | map → g1_base_link 的真实机体里程计 |
| `/g1/odometry/gravity_aligned` | 固定世界轴里程计，不能作为机头朝向 |
| `/cloud_registered` | map 注册点云 |
| `/sdf_map`、`/g1/sdf_observation` | 距离场与对应源观测 |
| `/esdf_map` | jiarun 黑白灰规划距离场底图，显示值 1–91；浅色不等于已观测空闲 |
| `/dynamic_obstacles` | 当前 ROG 占据投影 |
| `/static_history_obstacles` | 当前活动窗口的确认历史投影 |
| `/g1/navigation/submit`、`query`、`cancel` | 单目标服务与回执 |
| `/g1/navigation/manage_queue_v2` | 终点/中间点编辑；`APPEND_FINAL=5`原子保留旧终点为中间点并追加新终点 |
| `/g1/navigation/state`、`snapshot` | JSON 状态与带图快照 |
| `/g1/navigation/map/{overview,local}/compressed` | ESDF 黑白灰底图与导航标注的 PNG，几何随同快照发布 |
| `/g1/navigation/local_grid` | 0 空闲、100 占据、-1 未知 |
| `/g1/navigation/travelled_path` | 已走轨迹 |
| `/g1/navigation/queue`、`queue_state` | 原生 C++ 队列管理与状态；与 Codex 服务使用同一队列 |
| `/g1/navigation/active_goal`、`progress` | jiarun 原生队列目标与带执行身份的完成回执 |
| `/g1/navigation/adapter_state` | Codex 回执及队列状态，供只读观察节点汇总 |
| `/g1/navigation/bridge_state` | SDK/手柄诊断 |
| `/g1/navigation/pause`、`resume` | 操作员暂停/恢复 |
| `/minco_trajectory` | 规划轨迹 |
| `/g1/cmd_vel_ori` | 当前机体系速度请求 |
| `/g1/controller/status`、`reference_path` | 跟踪状态与参考路径 |
| `rt/vln/stick` | SDK 输出至 Longan 运控 |

ROS 类型与字段以 `plan_interfaces`、`sdf_interfaces` 和节点源码为准。运行使用 [融合入口](../ASTRA_FUSION.md)；模型使用 [Codex 工具](../../vln_demo/CODEX.md)，不直接发布低层电机命令。

[相对目标兼容接口](G1_RELATIVE_GOAL_QUICKSTART.md)仅用于非融合调用，不替代 Codex 带编号的目标服务。
