# 手机接入与采集

本机已安装ADB与Android USB规则，已授权一加PMB110（Android 16），并安装当前发布的“手机导航与定位”APK。应用私有目录保存高德Web配置；凭据不放入Git、启动参数或文档。

## 当前功能

- 后置相机共用一帧发布普通640×360和高清1280×720，读取/发布约1Hz；图像直接发布，不进入buffer。
- GPS仍只接受新鲜卫星定位，无GPS时发布NO_FIX及NaN，网络粗定位不冒充GPS。
- 导航助手提供地图、路线及状态；未设置目的地时idle是正常状态。地图截图与GPS/路线有效性分别判断。
- 新配置为 `zixuan.yang-dev/sensor_hub/config/sensors_phone.yaml`，只开启手机，Pocket、G1、雷达、深度、里程计及录制均不由这个入口启动。原有15号全传感器配置保持原样。

## 启动与停止

安装完成时已启动本次临时用户服务 `astra-phone-sensors`，SSH断开后继续运行；没有设置手机采集开机自启。它与手动终端入口不能重复运行，原有单实例锁会阻止重复采集。

查看当前状态与日志：

```bash
systemctl --user status astra-phone-sensors
journalctl _SYSTEMD_USER_UNIT=astra-phone-sensors.service -f
```

停止当前临时服务：

```bash
systemctl --user stop astra-phone-sensors
```

机器人重启后，或停止当前服务后，在终端手动启动：

```bash
cd /home/unitree/astra-navigation
bash ./run_phone_sensors.sh
```

终端Ctrl+C结束该次手动采集。手机保持已解锁、导航助手在前台；定位权限选择使用期间允许并开启精确定位。前台常亮由应用负责，不修改手机全局锁屏或安全设置。

## APK与USB配置

最新安装包位于 `releases/phone-gps-helper-latest.apk`，与手机实际安装APK的SHA-256一致：

`42c877111394d9fba7a461e6708a107df38706d867878b8e8c571aff86270ef3`

机器人系统安装包：`adb`、`android-sdk-platform-tools-common`。USB规则模板为 `config/70-astra-phone.rules`，本机已安装至 `/etc/udev/rules.d/70-astra-phone.rules`，只给plugdev组访问一加/OPPO的USB设备。新手机或换机器人后，仍须在手机上人工确认USB调试授权与应用安装。

## 验证

本次20秒窗口，普通/高清各收到21帧，约1.036Hz，21个不同图像摘要和采样时间戳；普通及高清来自同帧。Codex桥实际读取两路图像均ok，地图截图ok；导航idle，GPS暂无卫星fix。没有发布机器人运动，也没有重启原Codex桥、雷达或底层运控。
