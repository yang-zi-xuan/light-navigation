# RealSense 录制会话

等待终端输出 `Saved:` 后复制整个会话目录。先检查 `session.json` 的 `completed`。

| 文件 | 内容 |
| --- | --- |
| `session.json` | 起止时间、相机来源、帧计数、完成状态及索引边界 |
| `realsense.bag` | RealSense 原生深度、RGB、加速度及陀螺仪 |
| `camera_calibration.json` | 实际数据流配置、相机内参和流间外参 |
| `camera_timestamps.csv` | 流名、帧号、设备时刻、主机时刻及适用的对齐时间 |
| `clock.csv` | 主机 Unix 和单调时钟样本 |
| `verify_recording.py` | 离线读回工具，执行后保存 `verification.json` |

录制复用共享相机的当前配置。显式配置冲突时拒绝启动。关闭录制后，其他采集者仍能使用共享相机。

用流名和帧号对应 bag 中的帧与 CSV。不同流的帧号应分别计数。
`aligned_unix_ns` 只在设备时钟已对齐时填写。bag 回放时的主机时间与采样时间无关。
色彩图为 RGB8，深度图为 Z16。深度换算使用本会话的 `depth_scale_m`。
内参、畸变参数及流间外参均从 `camera_calibration.json` 读取。

在可导入 `pyrealsense2` 的 Python 环境运行：

```bash
python3 ./verify_recording.py .
```
