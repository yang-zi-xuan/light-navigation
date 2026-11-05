# 传感器录制会话

本说明随录制复制。复制会话时保留整个目录和 `livox/` 所有分卷，等待终端输出 `Saved:` 后再复制。

## 文件

| 文件 | 内容 |
| --- | --- |
| `session.json` | 模式、起止时间、计数、completed、退出码、时间对齐及相机索引边界 |
| `realsense.bag` | 原生深度/RGB/加速度/陀螺仪；仅完整模式 |
| `camera_calibration.json` | 实际profiles、内参、流间外参、深度比例 |
| `camera_timestamps.csv` | 相机流、帧号、SDK/主机/对齐时间 |
| `livox/metadata.yaml`、`livox/*.db3` | ROS2原始CDR消息及约1GiB分卷 |
| `livox_timestamps.csv` | 雷达原始/接收时间和数据库索引 |
| `livox_aligned_timestamps.csv` | 原索引加时钟偏移、对齐时间及接收差 |
| `time_alignment.json`、`clock.csv` | NTP测量、有效性、主机Unix/单调时钟配对 |
| `recorder.log` | 录制日志 |
| `verify_recording.py`、`verification.json` | 离线读回工具及结果 |

先看 `session.completed` 和 `time_alignment.valid`。`mode=all` 包含相机，`livox_only` 只含雷达；缺少相机包在后者是正常状态。实际尺寸/格式取profiles，实际频率取读回结果，不能把配置频率当实测。

## 采集边界

完整模式复用共享相机，没有时启动并预热；停止录制不影响仍运行的运控，运控退出不影响录制。最后一个使用者退出才释放相机。复用时跟随已有配置，明确配置冲突时拒绝热切。

相机bag持续写入，时间戳及主机时钟约0.1秒写CSV；没有逐条fsync承诺。停止后关闭bag，再生成雷达索引与对齐报告。联合分析采用各传感器共同时间范围。

## 时间和索引

`*_ns` 均为整数纳秒，读取为int，做时间差后再转秒。

- 相机用 `(stream, frame_number)` 匹配CSV，并核对SDK毫秒时间。不同流帧号不能相互配对。
- `aligned_unix_ns` 仅在SDK为 `global_time` 时由SDK时间生成；其他时钟域为空。回放时主机时间不是采集时间。
- 相机recorder挂载/卸载可能产生CSV首尾余行，见 `camera_index_boundaries`。以bag实际帧为数据集，检查内部帧号缺口，不只比较总数。
- 雷达原消息键为 `(bag_file, bag_message_id)`，后者只在单分卷内唯一；`sample_index` 按topic跨分卷递增。
- `header_ns` 是原始ROS时间，`host_unix_ns` 是bag接收时间。`cloud/imu`分别对应 `/utlidar/cloud_livox_mid360` 与 `/utlidar/imu_livox_mid360`。
- NTP偏移定义为 `server_minus_host_ns`；`aligned_unix_ns=header_ns-server_minus_host_ns`。约每5秒及起止测内部NTP `192.168.123.161`，区间线性插值，区间外用最近值。
- 对齐失败时新增数值列为空，原因在 `invalid_clock_events/ntp_errors`。原bag/header和系统时钟不被修改。

用非空的aligned时间做最近邻或区间关联，不按序号一一对应。共同时间基不等于硬件触发同步；接收与对齐时间差包含传输、排队和组帧，不能当成同步精度。点云点内time字段需确认单位和参考点后使用。

## 数据格式与标定

RealSense原生bag用librealsense/pyrealsense2读取，不是ROS SQLite。关闭实时回放，逐帧使用SDK流类型和帧号；回调外保留数组须copy。

| 数据 | 格式/单位 |
| --- | --- |
| 深度 | Z16、uint16；乘本会话depth_scale_m得米，0无效 |
| RGB | RGB8、H×W×3、uint8，非BGR |
| 加速度/角速度 | m/s²、rad/s，独立原始流 |
| Livox | 按SQLite索引读CDR，再按topics.type反序列化 |

图像未对齐、未缩放、未滤波，分辨率不同不能直接对应像素。CameraInfo/标定文件含各流内参与畸变；流间外参使用SDK顺序（rotation按列优先、translation为米）。反投影/转换/再投影应使用这些参数。

保存的相机外参只覆盖RealSense内部，不含到机器人或Livox的安装标定。雷达坐标系取消息 `header.frame_id`。

## 离线核对

在可导入ROS2、NumPy、pyrealsense2的Python环境、会话目录中运行：

```bash
source /opt/ros/foxy/setup.bash
python3 ./verify_recording.py .
ros2 bag info ./livox
```

工具写 `verification.json`：相机CSV/bag计数、频率、帧号连续性、差异、雷达字段和时间对齐状态。频率按 `(数量-1)/(末时间-首时间)`；结合profiles、首尾边界与非递增时间检查。`read`表示读回完成，不表示定位、标定或时钟对齐有效。
