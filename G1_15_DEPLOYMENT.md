# 15号G1部署与接口验证

> 本文为初次部署历史。当前手机已接入，联合启动、已修复问题与最终验证以 [G1_15_STACK.md](G1_15_STACK.md) 为准。新版通用 `fusion_control.sh start` 默认启用 SDK 输出；当前新机联合入口及专属观测封装显式传入 `--no-actuate`，保留下文只观测行为。

2026-11-05：最新源码同步、独立dev仓库与APK信息见 [Astra Navigation](ASTRA_NAVIGATION.md)。下文保留初次部署的硬件配置、验证记录及启动方式。

2026-11-04，将3号工作区备份部署到15号 `/home/unitree/longan-codex-dev`。归档SHA-256 `23cd40bf4547096d07ef92f9e75f38a8f148d52cdffe45645982f62613812ec7`，传输后校验一致。源版本 `b2dc594affabe5e7b403fb45e8d65aa56b6e83ff`。15号板卡序列号1421426022480，与3号1424325092443不同；自动化工具逐次检查物理板卡。未覆盖外部pihai。

## 已完成

- 部署完整备份中的代码、模型、安装程序和参数，隔离准备ROS Python3.8和Codex Python3.11.18环境。
- 构建Unitree官方ROS消息包，修复失效overlay路径与ARM64 OpenMP加载。
- 为真实Mid360s构建独立官方SDK和驱动，匹配现有LIO的PointCloud2 ring/time契约，保留安全阈值。
- 使用专属DDS接收缓冲16MiB，持久化内核rmem_max64MiB，外部DDS XML保持原样。LIO、TF、地图持续运行，保留actuate=false。
- D435i单一共享SDK采集补齐RGB、IMU接口，避免与后续既有运控采集入口争用设备。5556/5557原接口及5559 owner管理保持兼容。
- 15号专用配置关闭手机、Pocket和录制；里程计使用真实机体topic `/Odometry_to_base_link`，源订阅BEST_EFFORT与原有RELIABLE规范化输出分别配置。
- MCP原生客户端initialize与list_tools成功，14项工具，ROS桥capabilities及新鲜LIO状态通过。9个engine反序列化及执行上下文创建通过。

## 最终60秒真实并发验证

探针退出0；传感器launch在完整窗口结束时仍运行。下表为实际接收数，包含变化的传感器时间戳。TF没有单个header，单独记录变换。未据此承诺满帧吞吐。

| Topic | 样本数 | 不同时间戳数 |
| --- | ---: | ---: |
| /sensors/g1/joint_states | 8078 | 8078 |
| /sensors/g1/imu | 8045 | 8045 |
| /sensors/depth/image_raw | 166 | 166 |
| /sensors/realsense/color/image_raw | 72 | 72 |
| /sensors/realsense/imu | 8138 | 8137 |
| /sensors/livox/points | 599 | 599 |
| /sensors/livox/imu | 8709 | 8709 |
| /sensors/odometry/filtered | 448 | 448 |
| /Odometry_to_base_link | 447 | 447 |
| /tf | 894 | 不适用 |

TF观察到map到g1_base_link及g1_world_base。最终日志无FATAL。测试结束后正常停止本次sensor_hub并释放相机owner；雷达、只观测LIO和Codex桥保留运行。相机RGB有过期样本丢弃记录，接受的样本通过既有新鲜度检查，未放宽阈值。

## 启动与停止

当前桥服务为 `longan-codex-bridge.service`；雷达与观测临时用户单元为 `g1-15-mid360s.service`、`g1-15-lidar-observe.service`。后两项重启机器人后不自动启动。

机器人重启后，先在独立终端运行：

```bash
bash /home/unitree/astra-navigation/lidar_navigation/scripts/start_g1_15_mid360s.sh
```

再在独立终端运行观测与规划：

```bash
bash /home/unitree/astra-navigation/lidar_navigation/scripts/start_g1_15_observe.sh
```

需要采集其余传感器时，在独立终端运行：

```bash
bash /home/unitree/astra-navigation/run_g1_15_sensors.sh
```

最后一项显式选择15号profile，启动共享相机并由前台ROS启动进程持有owner，退出后既有管理器回收该owner；其他owner保持原有管理。终端Ctrl+C结束自己的入口；当前临时雷达单元可通过 `systemctl --user stop g1-15-lidar-observe g1-15-mid360s` 停止。工具桥仅订阅与转接，不启动运动输出。

## 连接与未验收项

本次部署及最终验收均走有线。15号别名为g1-15-wired、g1-15-wireless与g1-15；3号别名保留为g1-03-wireless和g1-03-hotspot，旧g1-wireless/g1-hotspot仍属3号。具体地址见G1_LOCAL_CONFIG.md。按用户最新要求，无线连通性暂缓验证。

手机与Pocket未接入，相关驱动已禁用。遥控器独立topic本次没有新样本，未验收按键、急停、移动导航、实际策略推理或执行器。SDK运动桥保持关闭。本次9engine验证只覆盖加载和上下文创建。不存在Git历史的迁移归档未进行正式源码提交，源版本和部署补丁均留证据。

## 证据与恢复

[最终传感器计数](../../.validation/g1_15/final_sensor_samples.json)、[验收元信息](../../.validation/g1_15/final_sensor_meta.json)、[最终服务状态](../../.validation/g1_15/final_status.txt)、[雷达部署说明](../../.validation/g1_15/lidar_result.md)、[Unitree消息验证](../../.validation/g1_15/unitree_interfaces_result.md)、[MCP握手](../../.validation/g1_15/mcp_e2e.txt)、[共享相机补丁](../../.validation/g1_15/shared_camera_interface_fix/README.md)、[里程计QoS补丁](../../.validation/g1_15/odometry_source_qos_fix/README.md)。

目标源码修改前副本保存在工作区 `.migration_backups`，具体原值与恢复方法见各补丁说明及雷达部署说明。原始3号备份保持不变。最终profile及启动环境已同步本地验证目录。

最终复核：三项服务active；未发现SDK运动输出进程；最终60秒并发运行及退出日志无FATAL或QoS不兼容。最终部署文件及SHA-256见 `.validation/g1_15/final_deployed_files/SHA256.json`。无线未作最终连通性验收。
