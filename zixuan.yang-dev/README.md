# 本地传感器工作区

本目录是 Longan 根仓库内的传感器副本，使用自己的源码和 overlay。外部 `/home/unitree/zixuan.yang`、`/home/unitree/zixuan.yang-dev` 和 `pihai` 独立维护，不覆盖或重启它们。来源见 [SENSOR_IMPORT_MANIFEST.json](SENSOR_IMPORT_MANIFEST.json)。

## 构建与启动

在当前检出目录执行：

```bash
cd zixuan.yang-dev
bash sensor_hub/scripts/build_sensor_hub.sh
bash sensor_hub/scripts/start_sensor_hub.sh config:="$PWD/sensor_hub/config/sensors_codex.yaml"
```

构建产物在本目录 `build/install/log`。启动脚本加载本地 overlay；同 ROS 域的正常入口有单实例锁。同一 ADB 设备或相机不能由两套采集同时打开；切换前在原终端退出旧采集。采集不启动雷达导航或底层运控。

| 配置 | 用途 |
| --- | --- |
| `sensor_hub/config/sensors.yaml` | 默认手机普通图、GPS及可选手机导航 |
| `sensor_hub/config/sensors_codex.yaml` | 手机普通/高清图、GPS、导航及 Pocket 3 低频图和状态 |
| `sensor_hub/config/sensors_full.yaml` | 按需启用完整传感器适配与缓冲 |
| `sensor_hub/config/sensors_pocket3.yaml` | 独立 Pocket 3 配置 |

Pocket 3 模型工具当前禁用，恢复须用户明确授权；配置中保留驱动不代表允许模型调用。

## 手机连接

手机通过 USB 连接，开启 USB 调试并确认 ADB 授权；`adb devices -l` 应显示 `device`。多台实体手机用 `--serial` 指定。相机依赖匹配的 scrcpy 客户端/server、GStreamer、NumPy 和 OpenCV。定位依赖 Android 助手及手机精确定位权限。

地图与 GPS 共用手机页面。有有效 GPS 时发布位置，无 GPS 时保持地图并发布 NO_FIX；网络粗定位是独立参考。无 fix、流未启用和页面不可见不是同一状态。

## 文档

- [采集与配置](sensor_hub/README.md)、[ROS 接口](sensor_hub/INTERFACE.md)、[数据链路](sensor_hub/ARCHITECTURE.md)
- [录制与读回](sensor_hub/RECORDING.md)、[消息定义](sensor_hub_msgs/README.md)
- [手机相机](phone_camera/README.md)、[定位与导航](phone_gps/README.md)、[Android 构建](phone_gps/android-helper/README.md)
- [Pocket 3 接口](sensor_hub/POCKET3.md)、[scrcpy 上游文档](phone-camera/source/README.md)

实际高德配置、签名密钥、设备数据、日志和构建产物不提交。
