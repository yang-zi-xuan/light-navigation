# Sensor Hub 接口

启动及配置见 [README.md](README.md)。仅启用所选 YAML 中的 driver/stream；下表列出可用接口，不表示全部正在发布。

## 数据与状态

| Topic | 消息 | 说明 |
| --- | --- | --- |
| `/sensors/phone/image_raw`、`image_hd_raw` | Image | `bgr8`，普通图默认 640×360 |
| `/sensors/phone/camera_info`、`camera_info_hd` | CameraInfo | 与对应图像匹配；无标定值不推测 |
| `/sensors/phone/gps/fix` | NavSatFix | WGS84、真实 GPS；无信号为 NO_FIX |
| `/sensors/phone/navigation`、`navigation/status` | std_msgs/String | 手机导航 JSON，不进入图像/GPS缓冲 |
| `/sensors/g1/joint_states` | JointState | 关节状态 |
| `/sensors/g1/imu` | Imu | 本体 IMU |
| `/sensors/livox/points` | PointCloud2 | 原始点云转发 |
| `/sensors/livox/imu` | Imu | 雷达 IMU |
| `/sensors/depth/image_raw`、`camera_info` | Image、CameraInfo | `16UC1` 与上游内参 |
| `/sensors/realsense/color/image_raw`、`color/camera_info` | Image、CameraInfo | 取决于共享源是否提供 RGB |
| `/sensors/realsense/imu` | Imu | 取决于共享源是否提供 IMU |
| `/sensors/odometry/filtered` | Odometry | 配置来源的里程计 |

表中 Image/CameraInfo/NavSatFix/JointState/Imu/PointCloud2 均为 `sensor_msgs/msg/*`，Odometry 为 `nav_msgs/msg/Odometry`。Pocket 3 的图像/状态接口见 [POCKET3.md](POCKET3.md)，模型工具当前禁用。

设备诊断在 `/sensors/phone/status`、`/sensors/phone/gps/status`、`/sensors/g1/status`、`/sensors/livox/status`、`/sensors/realsense/status`、`/sensors/odometry/status`；均为 DiagnosticArray。`/sensors/buffer/status` 含每流计数、容量、频率、年龄和时间质量；`/sensors/system/status` 汇总必需流健康。

GPS 仅接受原始采样时间 5 秒内的位置。NO_FIX 的坐标为 NaN、时间为零、缓冲 `valid=false`；心跳刷新不会延长旧 fix 有效期。图片/状态话题存在不代表数据新鲜，需检查对应时间和有效标志。

## 缓冲查询

默认图像直接发布，不进入 RingBuffer；GetBuffer/read_phone_image 会提示直接订阅。小消息与显式启用缓冲的流可查询 `/sensors/buffer/get`，类型 `sensor_hub_msgs/srv/GetBuffer`。

```bash
ros2 run sensor_hub buffer_client phone_gps --query latest
ros2 run sensor_hub buffer_client g1_imu --query last_n --count 32
ros2 service call /sensors/buffer/get sensor_hub_msgs/srv/GetBuffer \
  '{stream_name: phone_gps, query: latest}'
```

响应中的 `BufferedSample` 保存 stream、topic/type、两种时间戳、序号、年龄、valid 和 CDR `serialized_data`。按 `message_type` 反序列化，或使用客户端：

```python
import rclpy
from sensor_hub.client import SensorHubClient

rclpy.init()
hub = SensorHubClient()
try:
    latest = hub.latest("phone_gps", max_age_seconds=2.0)
    history = hub.last_n("g1_imu", 32)
    interval = hub.range("livox_points", start_ns, end_ns)
    nearest = hub.nearest("odometry", timestamp_ns, max_delta_seconds=0.05)
    status = hub.status()
finally:
    hub.destroy_node()
    rclpy.shutdown()
```

`latest/nearest` 无匹配返回 None；`last_n/range` 返回旧到新的快照 tuple，range 包含端点。同步客户端不能在已被其他 executor spin 的同一节点上调用；已有 executor 时使用异步 service 或直接订阅。

QoS 以 `config/qos.yaml` 和每流覆盖为准；图像通常 best-effort，G1/Livox按实际发布端匹配。缓冲 `sample_hz` 不控制源发布频率，`max_bytes` 不等于进程 RSS 上限。

## 读取与录制

```bash
ros2 run sensor_hub read_phone_gps --once
ros2 run sensor_hub read_depth_image --once
ros2 run sensor_hub record_data --streams phone_image phone_gps --seconds 60
```

`read_<stream>` 可启动对应的本地 adapter/buffer；`--timeout` 只限制首样本等待，默认持续运行。`record_data` 与 `record_<stream>` 不启动数据源，参数、退出结果及导出见 [RECORDING.md](RECORDING.md)。

## 生命周期

```bash
ros2 topic pub --once /sensors/system/command sensor_hub_msgs/msg/SystemCommand \
  '{request_id: obs-1, command: 2, has_max_age: true, max_age_seconds: 1.0}'
```

START=1、OBSERVE=2、STOP=3。START/STOP 控制缓冲写入，不启停设备或 recorder；OBSERVE 返回独立流快照。请求结果在 `/sensors/system/lifecycle_status`，样本在 `/sensors/system/observation`，写入开关在 `/sensors/system/active`。字段见 [消息定义](../sensor_hub_msgs/README.md)。

## 深度图像像素读取

`16UC1` 原值乘 `/sensors/realsense/status` 中的 `depth_scale_m` 得米，零值为无效深度。按消息的 `step`、`is_bigendian` 解析像素；可视化亮度不是距离。`CameraInfo` 只使用上游提供的内参，缺失的畸变项不补造。

```bash
ros2 run rqt_image_view rqt_image_view
```

选择 `/sensors/depth/image_raw` 预览。共享深度发布端未运行时该流无数据；不能因此另开已被占用的相机。
