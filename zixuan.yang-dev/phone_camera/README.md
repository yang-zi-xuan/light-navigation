# 手机相机

使用 Android Camera2 → scrcpy → USB/ADB → GStreamer 解码，提供实时 OpenCV BGR 帧。默认不保存视频，也不创建 `/dev/videoN`。

## 前提

- USB 调试已授权，`adb devices -l` 显示实体手机为 `device`。
- `bin/scrcpy` 与 `bin/scrcpy-server` 版本匹配；源码在 [phone-camera/source](../phone-camera/source/README.md)。
- Python、NumPy、OpenCV、GStreamer及 H.264 解码插件可用。
- 同一手机相机只允许一个取流进程；ROS 采集运行时复用其 topic。

从 `zixuan.yang-dev` 执行：

```bash
phone_camera/scripts/list_cameras.sh
python3 phone_camera/examples/read_camera.py \
  --facing back --width 1280 --height 720 --fps 30 --no-display
phone_camera/scripts/camera_preview.sh --facing back
```

多设备用 `--serial`，特定摄像头用 `--camera-id`；预览脚本支持 `--size`、`--fps`、`--record`、`--no-window`。配置帧率是请求值，实际帧率取决于设备和负载。

```python
from phone_camera.examples.read_camera import ScrcpyCamera

with ScrcpyCamera(facing="back", width=1280, height=720, fps=30) as camera:
    for frame in camera.frames():
        # uint8, H×W×3, BGR；调用方处理或保存。
        pass
```

ROS `phone_camera_node` 共用源帧发布普通/高清图；尺寸、发布频率、重连与超时见 `sensor_hub/config/sensors*.yaml`。无新帧不重新标记旧图时间。普通/高清流是否启用与手机是否连接分别报告。

ROS 启动、topic 和录制见 [Sensor Hub](../sensor_hub/README.md)。图像、视频和本地二进制不提交。
