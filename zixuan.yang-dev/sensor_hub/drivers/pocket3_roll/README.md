# Pocket 3 原生横滚反馈

此依赖适用于 Jetson `5.10.104-tegra`。当前系统的 V4L2 未映射标准 Camera Terminal Roll Absolute；小型只读模块提供 `/dev/pocket3_roll`，不接管或卸载 `uvcvideo`。VID/PID 固定为 `2ca3:0023`，只发送 Roll Absolute 的 GET_INFO/CUR/MIN/MAX/RES，不暴露写入、任意 USB 请求、复位或解绑功能。

在开发目录构建、安装并启用重启后加载：

```bash
cd zixuan.yang-dev
bash sensor_hub/drivers/pocket3_roll/build.sh
sudo bash sensor_hub/drivers/pocket3_roll/install.sh
cat /dev/pocket3_roll
```

每次重新打开并读取，得到一次带设备身份和时间戳的 JSON 快照。范围与当前值以设备返回结果为准。原生 UVC 单位为度，ROS 转为弧度，依然是设备未标定参考系。读取成功不代表已经完成机器人外参标定。

节点普通用户运行。每个 USB 请求最长 1 秒，单快照有 5 次请求，另有锁等待；ROS 使用独立线程读取，失败或过期会使 `roll_valid=false` 和 `roll_rad=NaN`，不以零值代替失败。不保证底层 USB 超时情况下的固定 10 Hz。

安装位置是当前内核的 `/lib/modules/<kernel>/extra/pocket3_roll.ko`，自动加载配置仅含本模块名。更换内核后需要重新构建、安装匹配版本。取消自动加载时，先正常结束 Pocket 3 节点，然后：

```bash
sudo rm /etc/modules-load.d/sensor-hub-pocket3-roll.conf
sudo modprobe -r pocket3_roll
```

以上移除只针对该横滚模块，不涉及 UVC 或其他相机驱动。
