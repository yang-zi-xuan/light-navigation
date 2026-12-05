# G1 #15 相机与工具桥

联合入口位于 `/home/unitree/astra-navigation`。

```bash
bash robot_stack.sh start
bash robot_stack.sh status
bash robot_stack.sh logs
bash robot_stack.sh stop
```

G1 #15 导航采集使用 `zixuan.yang-dev/sensor_hub/config/sensors_g1_15_navigation.yaml`，包括胸前相机、手机 GPS 和配置中的辅助图像。Pocket 4 切到网络摄像头模式后使用 USB 接入。只采集手机时运行 `bash run_phone_sensors.sh`。

`robot_stack.sh start` 负责观察所需的采集与 Astra 桥接。LightNav 开环执行的网关、启动和停止命令见 [工作区启动手册](WORKSPACE_STARTUP.md)。
