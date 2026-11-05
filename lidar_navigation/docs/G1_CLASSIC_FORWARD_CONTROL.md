# Classic 前向跟踪

默认链：ESDF/JPS/GCOPTER → `/minco_trajectory` → `mpc_tracking/forward_path_tracking`。规划器负责障碍与重规划；跟踪器不订阅地图、不新增障碍净空检查。

控制器将 MINCO 采样为空间路径，以实测位姿投影推进进度，不按轨迹发布时间结束。首条路径全局投影，后续单调局部投影；同目标有效新路径原子替换，坏替换保留旧路径。新目标替换旧目标；相同目标重发不清除已完成状态。

以机体系前瞻点计算 `kappa=2*y/(x²+y²)`。前向请求按方位误差从 10° 内的 1.0 m/s 线性降至 30° 的 0.6 m/s；30°–50° 跟踪时维持 0.6 m/s。达到 50° 原地对齐，回到 30° 恢复前进；横向请求为零。近 180° 转向保持方向，避免 ±π 抖动。

| 参数 | 当前值 |
| --- | ---: |
| `forward.cruise_speed_m_s` / `turn_speed_m_s` | 1.0 / 0.6 |
| `forward.lookahead_base_m` | 0.60 |
| `forward.tracking_yaw_gain` | 1.35 |
| `forward.max_yaw_command_rad_s` | 0.8 |
| `forward.max_yaw_command_rate_rad_s2` | 2.4 |
| `forward.heading_kp` | 2.2 |
| `forward.rotate_enter_angle_deg` / `rotate_exit_angle_deg` | 50 / 30 |
| `forward.min_rotation_command_rad_s` | 0.35 |

配置见 `mpc_tracking/config/forward_tracking.yaml`，其他参数由 bringup 依次加载。请求速度不是实测速度；SDK 编码标尺独立为前/后/侧/偏航 `1.0/0.6/0.5/1.57`。

停止半径沿用 0.4 米。规划器可将净空不足的目标最多调整 0.5 米，以实际优化终点判断停止区域；原目标保留为请求依据。到点锁存位置完成，必要时继续终端航向对齐。无效位姿/时间步、过期里程计或严重路径偏离时归零；请求重规划使用已有 `/force_replan` 冷却机制。

输出为 `/g1/cmd_vel_ori`、`/g1/controller/status` 和 `/g1/controller/reference_path`。融合身份字段仅用于回执；保留明确暂停、手柄和数值/轨迹检查，详见 [融合控制规则](../ASTRA_FUSION.md)。

离线验证入口为 `mpc_tracking/test/`；不以算法回归推断实机动力学或实时性能。
