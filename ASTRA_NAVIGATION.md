# Astra Navigation

新机器人（15号）使用独立Git仓库，主分支为 `master`，后续更新直接提交到主分支，不继承老机历史。实际工程目录已改为 `/home/unitree/astra-navigation`。旧路径 `/home/unitree/longan-codex-dev` 仅为指向新目录的兼容符号链接，供已编译overlay、虚拟环境和现有进程继续使用，不是第二份代码；暂勿删除该链接。VS Code可打开 `Astra Navigation.code-workspace`。

## 当前雷达同步版本

雷达源码采用3号机 `/home/unitree/longan-codex-dev` 的完整提交 `475835cfeacc173c446dafdc0f9a1a1585301d6f`（2026-11-05），包含定位、原生目标队列、规划跟踪、地图图层和启动检查；旧机尚未提交的定位修改不在此次同步范围。模型的雷达工具说明同步更新，新机手机采集及图片异步归档保留。

逐文件来源、哈希与新机适配见 [雷达同步清单](lidar_navigation/ROBOT_SYNC_MANIFEST.json)。初次完整工作区迁移来源仍保留在 `MIGRATION_SOURCE.json`；不复制旧机Git历史、构建产物或私密配置，也不回写旧机与原始jiarun工程。

## 新机适配

- 独立Mid360s驱动发布本机ROS epoch时间；`g1_lio.yaml` 保持 `sensor_input.use_ntp: false`，其余LIO配置采用此次最新源码。
- 保留新机DDS配置、Livox SDK/驱动、雷达采集脚本与ROS消息包。
- 保留 `odometry_node.py` 的源QoS适配，以及 `realsense_node.py` 和共享相机的接口适配。
- 15号全传感器profile维持现有选择。后续手机接入已完成：使用独立 `sensors_phone.yaml` 和 `run_phone_sensors.sh`，详见 `PHONE_SETUP.md`；Pocket仍关闭。

## 最新APK

安装文件：`releases/phone-gps-helper-latest.apk`。

SHA-256：`42c877111394d9fba7a461e6708a107df38706d867878b8e8c571aff86270ef3`。

APK共90546字节，与老机Longan集成版最终签名包一致。它包含统一地图/GPS页面、GPS采集心跳、目标及视野命令；不要用独立zixuan工程的旧包或unsigned/aligned中间产物替换。

## 验证与运行边界

雷达同步进行独立构建与离线测试，不启动雷达采集、Codex桥、传感器或运控，不发送实机运动。当前验证结果见 `lidar_navigation/ROBOT_SYNC_VALIDATION.json`，初次迁移结果保留在 `MIGRATION_VALIDATION.json`。源码更新不会自动重启已有进程。

15号当前启动优先参考 `G1_15_STACK.md` 和 `lidar_navigation/docs/G1_15_MID360S_DEPLOYMENT.md`；`G1_15_DEPLOYMENT.md`保留初次部署验证；`WORKSPACE_STARTUP.md` 为同步来的通用/源机指南，涉及网卡、雷达时间和手机启用时优先遵循本机专用配置。

本机可独立查看版本：

```bash
cd /home/unitree/astra-navigation
git status
git log --oneline -5
```

运行日志、构建产物、APK、模型及私密配置不进入Git；源代码、新机配置模板、部署说明和APK校验清单纳入版本管理。初次迁移的文件副本保留在 `.migration_backups/astra_navigation_20261105_102144/`。雷达同步的构建与验证记录位于 `.runtime/lidar-sync-20261105/`。
