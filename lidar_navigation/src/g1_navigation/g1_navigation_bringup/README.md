# G1 导航启动包

本包组织定位、地图、规划、跟踪和可选运动输出。Longan 统一使用 [fusion_control.sh](../../../scripts/fusion_control.sh)，运行规则见 [ASTRA_FUSION.md](../../../ASTRA_FUSION.md)。

| launch | 用途 |
| --- | --- |
| localization.launch.py | Point-LIO；直接读取既有 Livox 输入 |
| navigation.launch.py | ROGMap、map_bridge、目标桥、规划和选定跟踪器 |
| fusion.launch.py | 原生队列及 Codex 状态观测；actuate 默认 false，true 才启动 SDK 输出 |

默认 `navigation_backend=classic`，使用 global_planning 与 forward_path_tracking；legacy 仅供显式对照。`mpc=false` 不启动跟踪器。Codex 接口只支持 classic；原生 waypoint_queue 统一管理最多 4 个中间点和独立终点，manager 只读聚合状态与地图观测。不得并行两套队列 owner 或输出链。

控制配置依次加载 gcopter_param.yaml、g1_mpc.yaml、mpc_param.yaml、navigation_bridge.yaml、forward_tracking.yaml。定位配置为 `point_lio_enhance/config/g1_lio.yaml`；地图配置在本包 config 下。

LIO 初始化至少需要 1 秒静止 IMU，重力 9.7947 m/s²；不要求看见地面。map +Z 向上，启动 XYZ 默认零，X/Y 无地理航向约束。外参采用雷达倒置、位于机体参考点正上方 0.30 米的配置：`p_base=diag(1,-1,-1)*p_lidar+[0,0,0.30]`，实际安装需按现场标定。

真实机体位姿读 `/Odometry_to_base_link`，gravity_aligned 只是固定世界轴输出。地图默认 200×200 米滚动窗口、0.1 米分辨率，局部占据范围 50×50 米。完整接口见 [ROS 索引](../../../docs/G1_INTERFACE_INDEX.md)。

LIO CSV 由 ros_output.log_enable/log_file_path 配置，路径相对节点工作目录；配置和运行日志以实际加载版本为准。构建、测试和源码更新不会自动切换运行进程。
