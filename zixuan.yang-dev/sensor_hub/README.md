# Sensor Hub

ROS 2 Foxy 传感器适配、状态、内存缓冲与被动录制。它不执行模型推理或运动控制。[接口](INTERFACE.md)定义数据契约，[架构](ARCHITECTURE.md)说明生命周期。

## 启动

从本检出目录的 `zixuan.yang-dev` 运行：

```bash
bash sensor_hub/scripts/build_sensor_hub.sh
bash sensor_hub/scripts/start_sensor_hub.sh config:="$PWD/sensor_hub/config/sensors_codex.yaml"
```

脚本加载 Unitree ROS 环境和本地 `install/local_setup.bash`。可用 `UNITREE_ROS2_SETUP` 指定前者，已加载环境时用 `SENSOR_HUB_SKIP_UNITREE_SETUP=1`。同 ROS 域禁止重复启动；共享 ADB/USB 设备不能靠不同 ROS 域隔离。退出用原终端 Ctrl+C。

默认 `sensors.yaml` 只启用手机普通图、GPS与可选导航；`sensors_codex.yaml` 增加手机高清及 Pocket 3 低频通道，`sensors_full.yaml` 保留完整适配配置。驱动、stream、必需性、QoS、超时与缓冲参数均以所选 YAML 为准，启动后修改需重载进程。Pocket 3 模型工具当前禁用。

## 数据源

| 来源 | 输入 | 输出 |
| --- | --- | --- |
| 手机相机 | ADB → scrcpy → GStreamer | BGR 普通/高清图、CameraInfo |
| 手机定位 | 统一导航页 `location.json` | GPS NavSatFix、状态 |
| 手机导航 | `navigation.json` | 路线及状态 JSON |
| G1 | 已有 `/lowstate`、`/secondary_imu` | JointState、Imu |
| Livox | 已有 `/utlidar/cloud_livox_mid360`、`/utlidar/imu_livox_mid360` | PointCloud2、Imu |
| RealSense | 默认订阅共享 ZMQ `tcp://127.0.0.1:5557` | 深度 Image、CameraInfo |
| 里程计 | 默认 `/dog_odom` | Odometry |

G1/Livox/里程计复用已有发布端，不另启驱动。共享深度只打开 SUB，不另开 D435；显式 `realsense.source: local` 才直接打开设备，不能与共享采集并行。不要为读取相机启动外部运控。RGB/IMU 是否可用由共享源协议和诊断决定，缺失不伪造数据。

## 数据有效性

- 手机图像默认 `bgr8`、640×360；高清尺寸和发布频率由配置指定。持续采集最新帧，无新帧不刷新旧图时间。
- GPS 固定只接受原始时间不超过 5 秒的真实卫星位置。缺失/过期发布 `STATUS_NO_FIX`、NaN 坐标、零定位时间戳，缓冲 `valid=false`。GPS 无 fix 是状态，不等于 ADB 断开。
- 手机页每秒更新采集心跳；持续无 GPS 不重开页面，只有采集停止/心跳失联才恢复。恢复不构建或安装 APK，不抢占导航地图。
- 深度为 `16UC1`，原值乘 `depth_scale_m` 得米；header 保留上游采集时间。内参取上游，缺少的畸变或姿态标定不推测。
- 每个 stream 单独检查时效。当前默认共享深度有效期 2 秒，未来容忍 0.25 秒；过期积压只重建本节点 SUB，不重启共享发布端。
- 必需流连续异常超过 `supervisor.recovery_timeout_sec`（默认 8 秒）才终止采集；恢复窗口不延长单帧有效期。

## 缓冲与录制

`buffer_manager` 全速订阅，再按 `sample_hz` 写入每流独立 RingBuffer。`capacity`、`retention_seconds`、`max_bytes` 限制容量，满后 `drop_oldest`。它不是进程 RSS 硬上限。

默认图像绕过缓冲，直接订阅图像 topic；GPS等小消息可通过 `SensorHubClient` 查询。`START/STOP` 只启停缓冲写入，不停止设备或 recorder。`read_*` 可复用或启动对应适配器；`record_*` 和 `record_data` 只订阅已有数据。

```bash
source install/local_setup.bash
ros2 run sensor_hub record_data --all --seconds 60
ros2 run sensor_hub record_data --streams phone_image phone_gps --seconds 60
```

录制持续写入 `data/` 下 rosbag2，细节见 [录制指南](RECORDING.md)。参数/状态 topic 不另建图像历史；缺失、过期和 NO_FIX 均保留真实状态。

## 离线检查

```bash
python3 -m compileall -q sensor_hub/sensor_hub
PYTHONPATH=sensor_hub python3 -m pytest -q sensor_hub/test
```

测试环境需可导入 ROS 2 Foxy 消息包。构建和离线检查不启动硬件，也不代表已切换部署。
