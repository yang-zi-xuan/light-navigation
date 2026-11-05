# Pocket 3 接口

**模型调用当前禁用，须用户明确恢复。** 以下保留驱动接口参考，不授权取图或云台动作。

USB连接并置于网络摄像头模式；一个节点持有设备锁、持续取最新帧，各通道独立限频。统一构建/启动见 [README.md](README.md)，独立配置为 `config/sensors_pocket3.yaml`。

## 图像与状态

| 话题 | 类型 | 默认输出 |
| --- | --- | --- |
| `/sensors/pocket3/image_raw` | Image | 1280×720，30Hz请求 |
| `/sensors/pocket3/image_hd_raw` | Image | 1280×720，1Hz |
| `/sensors/pocket3/image_low_raw` | Image | 640×360，1Hz |
| `/sensors/pocket3/camera_info`、`camera_info_hd`、`camera_info_low` | CameraInfo | 各自匹配图像 |
| `/sensors/pocket3/state` | Pocket3State | pan/tilt/zoom反馈，默认10Hz |
| `/sensors/pocket3/status` | DiagnosticArray | 图像、状态、连接和错误 |

`Image`为BGR；低频图来自同一最新源帧。配置中高频发布可关闭，采集仍持续；无新帧或过期不补发旧图。图像直接发布、不进入RingBuffer，状态可缓冲。各流独立监督。

图像时间是主机收帧时刻，状态时间是反馈读取时刻，不表示曝光同步。CameraInfo未标定时 `K[0]=0`；`angle_reference=device_uncalibrated`，设备pan/tilt不是机器人或世界朝向，不发布姿态TF。缩放只使用 `zoom_raw`，倍率未标定。

## 云台与横滚

`/sensors/pocket3/set_control` 类型为 `sensor_hub_msgs/srv/SetPocket3Control`，每次设置一项：`pan/tilt` 为弧度，`zoom_raw` 为原生整数。范围和步长来自状态。未知控制、非有限数、越界或非整数缩放被拒绝；有效值按步长量化。

`success` 表示USB写入被接受，不表示云台到位；`applied_value`为目标，`current_value`仅在 `feedback_valid` 时可用。后续反馈保留实际测量时间。

可选只读 `/dev/pocket3_roll` 模块发送UVC Roll Absolute GET请求；[模块说明](drivers/pocket3_roll/README.md)。ROS独立线程核对设备身份、时间及数值，成功才设 `roll_valid=true`，否则为false/NaN。横滚可用性不改变pan/tilt/zoom的整体 `valid`，不提供横滚控制。

## 配置与录制

`capture_fps` 是采集请求；`publish_fps/hd_publish_fps/low_publish_fps` 是发布上限。尺寸不能超过源帧，发布上限不能超过请求采集频率；各流 `stale_after_sec` 应大于其发布间隔。配置参数以YAML为准，实际频率受设备/USB/负载影响。

图像默认QoS为reliable、keep_last、depth=2，状态depth=10。`record_data`可被动录制所选图像及CameraInfo、状态、诊断；详见[录制指南](RECORDING.md)。录制入口不新开相机。
