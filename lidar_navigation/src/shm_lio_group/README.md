# G1 雷达定位组

本目录沿用 BPX 的 `shm_lio_group` 功能分组，集中维护 G1 传感器接入与 point-lio-enhance。目录名用于组织源码；G1 当前使用已配置的 Cyclone DDS，未声明具备原 Fast DDS 的共享内存传输行为。

| 包 | 职责 | 参数 |
| --- | --- | --- |
| [point_lio_enhance](point_lio_enhance/README.md) | 直接接收原始雷达数据、统一时间和单位、重力初始化、三维 LIO、固定世界轴里程计与 CSV 诊断 | [g1_lio.yaml](point_lio_enhance/config/g1_lio.yaml) |

G1 已有传感器驱动，当前定位组直接接收它提供的数据。地图、规划和 MPC 保留在 `src/g1_navigation`，网页保留在 `src/g1_console`。定位入口由 `g1_navigation_bringup` 提供，只启动 LIO。

加载 Foxy、Cyclone DDS 和工作区环境后，运行：

```bash
ros2 launch g1_navigation_bringup localization.launch.py
```

两个定位入口默认读取算法包的同一份 `config/g1_lio.yaml`。也可单独运行 `ros2 launch point_lio_enhance independent_mapping_mid360.launch.py`。两个入口均直接接入原始传感器，任选一个，均无需传感器桥。`/g1/lidar/*` 仅为网页与诊断保留兼容输出。

默认开启三份逐帧日志：`lio_info_log.csv`、`lio_state_log.csv`、`Odometry_to_base_link_log.csv`。运行工作区的 `scripts/run_g1_debug.sh localization` 时，日志位于工作区 `lio_log/YYYYMMDD_HHMMSS/`，启动信息会打印绝对目录。文件格式和路径说明见算法包 README。

旧版 `g1_sensor_bridge` 已从活动源码和构建产物中删除。LIO 直接在 `point_lio_enhance` 内完成时间映射和 IMU 单位转换；历史兼容桥的迁移记录保存在 `docs/G1_SENSOR_TIME_DESIGN.md` 和 `.migration_backups/removed_g1_sensor_bridge_20261031.tar.gz`。

BPX 历史配置和旧导航入口保存在工作区 `archive`，不参与当前构建。历史来源清单与已有验证证据保持原记录。
