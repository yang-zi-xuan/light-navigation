# 传感器录制与读回

录制被动订阅已有 ROS topic，不启动/停止采集、相机或运控。先按 [README](README.md) 启动采集，再在另一个加载相同本地 overlay 的终端运行：

```bash
ros2 run sensor_hub record_data --all --seconds 60
ros2 run sensor_hub record_data --streams phone_image phone_gps --seconds 60
ros2 run sensor_hub record_data --all --output "$PWD/data/experiment_001"
```

`--all` 只选配置中启用的流，可用 `--config` 指定 YAML；不扫描整个 ROS 图。`--streams` 支持单选、多选和逗号分隔。图像自动附带 CameraInfo/设备状态，重复状态话题去重。旧 `record_<stream>` 入口调用同一实现。

Ctrl+C 只结束本次 recorder，等待写盘和报告完成后再复制。采集的 STOP 只暂停缓冲，不结束 recorder；`read_*` 可能启动适配器，与录制行为不同。

## 文件与容量

默认保存到本源码副本 `data/<流名|multi|all>_<时间戳>/`。`SENSOR_HUB_DATA_DIR` 可改根目录，`--output` 指定完整新目录；已有目录拒绝覆盖。

| 文件 | 内容 |
| --- | --- |
| `*.db3` | ROS CDR 消息，包括图像、GPS、点云与 IMU |
| `metadata.yaml` | 包清单、话题与分卷 |
| `recording_report.json` | 实际消息数、缺失流、停止及完整性检查 |

录制持续写 SQLite，默认每 1024 MiB 分卷，并保留 1024 MiB 空闲空间。分卷大小不是总容量上限；磁盘不足时停止并报告，不自动删除旧数据。

```bash
ros2 run sensor_hub record_data --all --seconds 60 \
  --max-bag-size-mb 256 --min-free-mb 2048
```

RingBuffer 的 `sample_hz` 与淘汰计数不决定磁盘录制频率或丢帧数。DDS、SQLite和系统页缓存仍占内存；持续写入不保证每条消息已同步到物理介质。高负载或 best-effort 传输可能丢帧。

## 检查和读图

```bash
ros2 bag info data/experiment_001
cat data/experiment_001/recording_report.json
```

应保留所有分卷和 metadata。空包、只有状态而无主数据、缺 metadata 或非空 WAL 不能认定为完整录制。报告的文件/计数检查不证明 GPS 有效、全程零丢帧或跨传感器时钟同步。

图像保存在 `.db3` 中，不自动生成 PNG/MP4。离线导出时只读 SQLite `messages` 与 `topics`，以 `rclpy.serialization.deserialize_message` 解码对应消息；按 `encoding`、`step`、`is_bigendian` 处理像素。手机是 BGR，深度 `16UC1` 原值乘本次设备报告的 `depth_scale_m` 得米。灰度预览不能用于定量距离计算。

NO_FIX 消息可正常录入，但其 NaN 坐标不是有效定位。保留源 header 和接收时间，未经时钟对齐不要直接混合不同设备的原始时间。
