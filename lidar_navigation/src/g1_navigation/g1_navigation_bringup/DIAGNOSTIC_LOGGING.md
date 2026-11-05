# 导航低频诊断记录

`localization.launch.py` 默认同时启动只读 `navigation_diagnostics.py`，因此当前Longan的 `fusion.launch.py` 也会启动记录。记录器不发布话题、不调用控制服务；退出或磁盘写入失败不触发导航重启。随所属launch退出，手动单独启动时使用Ctrl+C停止。

活动会话每秒记录一份JSONL快照。无新消息超过5秒时保存一次状态转变，然后降为每60秒一份心跳。缓存样本保留原消息ROS时间和单调接收年龄；重复读取缓存不会修改接收时间。记录内容包括：

- `/Odometry_to_base_link` 的完整位置、四元数、child坐标表达的速度与角速度。
- `/point_lio_enhance/lio_info` 的有效匹配数、更新批次、tracking_valid、处理耗时和地图数量。
- `/g1/sensors/status` 中 `g1_sensor_input` 的输入计数、消息年龄、NTP偏移和回调延迟。
- 兼容订阅 `/point_lio_enhance/tracking_status` 的 `g1_lio_tracking` 诊断。当前 LIO 基线不发布该恢复状态话题，因此不会生成 Healthy、Suspect、Recovering 或恢复种子的时间线；仅在接入确实发布该话题的兼容实现时记录其最近8次 state 或 reason 变化。当前定位信息以实际 `LioInfo` 和进程生命周期日志为准。
- `/g1/navigation/state` 中当前地图会话、规划窗口、目标、状态、停止原因及来源年龄。不保存图像、轨迹数组或任意工具输入。
- 主机1/5/15分钟负载、MemAvailable和Swap等低成本资源信息。

不订阅大地图、原始点云、原始IMU或相机。LIO原始滤波状态及偏置由独立5Hz CSV保留。每份快照上限64KiB，超出时跳过并每60秒至多提示一次。状态JSON非法时记录parse_error。记录器不将其健康判断回写到控制链。

参数位于 `config/diagnostic_logging.yaml`。默认目录为 `~/.local/state/longan-codex/navigation_diagnostics`，在3号机展开为 `/home/unitree/.local/state/longan-codex/navigation_diagnostics`，与启动工作目录无关，当前文件为 `navigation.jsonl`，轮转文件后缀为 `.1` 至 `.4`。单文件20MiB，当前文件与4份轮转合计不超过100MiB。轮转只管理该专用目录中的这些文件，不清理历史ROS日志和CSV。磁盘空闲不足1GiB时停止写入，恢复后继续，导航行为不受影响。

采样频率、空闲心跳周期、来源活跃期限、目录、单文件大小、文件份数和磁盘门限均为启动参数，详见参数行尾说明。修改远端参数后重新启动所属定位会话生效。5秒活跃期限仅控制日志频率，不能作为控制有效性或定位精度判据。

只运行记录器的命令为：

```bash
ros2 run g1_navigation_bringup navigation_diagnostics.py --ros-args --params-file /path/to/diagnostic_logging.yaml
```

该命令不会启动传感器、LIO、规划和执行器。Foxy包构建后可运行纯离线检查：

```bash
python3 src/g1_navigation/g1_navigation_bringup/test/test_navigation_diagnostics.py
```

检查覆盖活动与空闲频率、UTF-8字节轮转容量、低磁盘停写、超大快照、非有限数值和导航状态裁剪。低频日志保留故障时间线，不能代替原始点云与IMU回放数据，也不能证明定位正确。
