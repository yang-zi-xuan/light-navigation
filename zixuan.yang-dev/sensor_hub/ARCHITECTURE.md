# 传感器数据链路

```text
已有 G1/Livox/里程计 DDS ─┐
手机相机 / GPS / 导航 ───┼→ 标准 ROS topic ─┬→ 每流 RingBuffer → 查询 / OBSERVE
共享深度 ZMQ ────────────┘                 └→ 被动 recorder → rosbag2
```

采集、缓冲、录制相互独立。传感器系统不做定位融合、插值、模型推理或运动控制。输入话题不被覆盖；缺少数据时明确报告，不补造样本。

## 进程边界

- 总 launch 按配置启动本地适配器、buffer manager、lifecycle 与 supervisor。
- G1/Livox/里程计订阅已有 DDS，不启动外部驱动或 recorder。
- RealSense 默认消费共享相机的 `5557` 元数据流；`5556` 原始深度、`5559` 相机管理口不是本模块的采集入口。不能为了取图启动运控程序。
- 手机相机共用一个 scrcpy 取流；普通/高清发布分别限频。
- Android 导航与 GPS 共用页面和订阅，地图无 GPS 时继续可见。持续采集恢复仅恢复请求，不安装 APK。
- 同设备只运行一套采集。代码副本、构建 overlay 和 ROS 域隔离不能消除 USB/ADB 设备冲突。

## 时间与缓冲

样本保留 `sensor_timestamp_ns`、`receive_timestamp_ns`、`time_source`、`sequence` 和 `valid`。header 为零、倒退或数据过期按各流规则标无效；GPS 的 NO_FIX 单独表达无定位。

`capacity`、`sample_hz`、`retention_seconds`、`max_bytes` 与 `drop_policy` 来自 `streams.<name>.buffer`。`sample_hz` 只限制缓存写入，不限制原始发布或录制；缓存满后删除旧内存样本，不删除磁盘记录。图像缓冲关闭时，直接订阅图像 topic。

OBSERVE 是各流最新样本的集合，不表示同时曝光或硬件同步。跨设备时钟未经对齐时不直接比较原始时间；源时间与主机接收时间都保留。

## 生命周期

| 接口 | 类型 | 作用 |
| --- | --- | --- |
| `/sensors/system/command` | `SystemCommand` | START=1、OBSERVE=2、STOP=3；用 request_id 关联 |
| `/sensors/system/active` | `std_msgs/Bool` | 是否允许缓冲写入 |
| `/sensors/system/lifecycle_status` | `DiagnosticArray` | 请求结果、会话、缺失/过期流 |
| `/sensors/system/observation` | `SystemObservation` | 本次查询的 BufferedSample 数组 |
| `/sensors/system/status` | `DiagnosticArray` | supervisor 的健康状态 |

START 清理等待期限并要求新样本；STOP 暂停缓冲写入，保留适配器、监督与 recorder。OBSERVE 从已启用的独立缓冲取快照；空流列表表示配置中的启用流。结果保留各自 ROS 类型与序列化内容，不合成一种传感器类型。

`read_<stream>` 默认持续输出摘要，`--once` 读取一条。它可启动缺失的本地 adapter/buffer，但不启动 G1/Livox 外部源。`record_<stream>`、`record_data` 只被动订阅，停止录制不停止采集。

完整数据 topic、service 与客户端见 [INTERFACE.md](INTERFACE.md)，保存与读回见 [RECORDING.md](RECORDING.md)。
