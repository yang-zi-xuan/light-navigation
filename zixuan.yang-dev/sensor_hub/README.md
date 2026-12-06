# Sensor Hub

按所选配置采集和转发传感器数据，提供逐流状态、缓存与被动录制；不执行模型推理或运动控制。共享设备应复用已有采集源，不同时打开同一手机或相机。

设备与采集的配置、启动和关闭统一见[工作区启动指南](../../docs/WORKSPACE_STARTUP.md)。保存已有数据流及读回方法见[录制指南](RECORDING.md)；录制不代表设备或运动已启动。

## Insta360 X4 Air

在 G1 项目根目录运行以下命令。将 `archive` 指向厂商提供的 Jetson aarch64 CameraSDK 2.2.4 压缩包。

```bash
archive=/path/to/jetson-camera-sdk.tar.gz
sdk="$HOME/.local/share/astra-navigation/insta360-sdk/2.2.4"
mkdir -p "$sdk"
tar xzf "$archive" --strip-components=1 -C "$sdk"
sudo install -m 0644 zixuan.yang-dev/sensor_hub/drivers/insta360/70-astra-insta360.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=2e1a --attr-match=idProduct=0002
sudo udevadm settle
bash zixuan.yang-dev/sensor_hub/scripts/build_insta360.sh
```

服务用户需在 `plugdev` 组。SDK 通过 USB 同时读取两个镜头和本机 V3 工厂标定。NVDEC 解码、VIC 转换像素格式，CUDA 按镜头参数重投影并在接缝处羽化，NVJPEG 编码一张 1664×832 的等距柱状全景 JPEG。横向覆盖 360°，纵向覆盖 180°。采集启动时取一段稳定的相机 IMU 重力样本校平画面。当前安装的无屏面朝机身前方，对应预览流的第二枚镜头，其水平投影为中央 0° 经线。重新安装或改变倾角后，重新启动采集可更新水平基准。

两个模型话题 `/sensors/insta360/image/compressed` 和 `/sensors/insta360/video/compressed` 使用 `sensor_msgs/CompressedImage`，`frame_id` 为 `insta360_panorama_optical`，时间戳为 G1 接收 SDK 视频数据的时刻。只开图像时约每秒拼接一帧，开启视频时约每秒拼接六帧。图像与视频复用同一张全景，CUDA 拼接使用低优先级流。
