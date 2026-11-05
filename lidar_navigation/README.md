# 雷达定位与导航

Astra Navigation 的独立 ROS 2 子工作区，使用根仓库 `master` 主分支。定位、地图、规划和跟踪以 `/home/unitree/jiarun/G1_of_Astra_ws` 为来源，保留 Codex 目标、队列与回执适配；不回写原 jiarun、pihai 或独立传感器工程。当前新机同步来源见 `ROBOT_SYNC_MANIFEST.json`，更早来源保留在 `IMPORT_MANIFEST.json`、`UPSTREAM_SYNC_MANIFEST.json`。

从本目录执行：

```bash
source /home/unitree/cyclonedds_ws/install/setup.bash
bash scripts/build_g1_workspace.sh -DUNITREE_SDK2_ROOT=/home/unitree/astra-navigation/.runtime/third_party/unitree_sdk2
bash scripts/g1_control.sh start               # 定位、地图、规划和 SDK 运动输出
bash scripts/g1_control.sh start --no-actuate  # 只定位、地图、规划，不启用 SDK 输出
```

15号联合只观测入口见 [整套启动说明](../G1_15_STACK.md)，其封装显式使用 `--no-actuate`。上面的通用完整启动入口 `g1_control.sh start` 默认启用SDK输出。已有本工作区实例时先在原终端退出；不要并行启动两套导航或自动输出源。构建更新本地安装，构建成功后再启动；构建失败时不能把旧安装当作已更新。启动前会检查必要的包和可执行文件，缺失时直接报告并退出，不进入自动重试。

- [运行、职责与控制规则](ASTRA_FUSION.md)
- [Codex 工具与任务队列](../vln_demo/CODEX.md)
- [ROS 接口](docs/G1_INTERFACE_INDEX.md)
- [前向跟踪器](docs/G1_CLASSIC_FORWARD_CONTROL.md)
- [运动输出桥](docs/G1_NAVIGATION_BRIDGE_DESIGN.md)
- [离线验证入口](VALIDATION.md)

当前默认链为 Point-LIO → ROGMap/map_bridge → ESDF/JPS/GCOPTER → forward_path_tracking → navigation_bridge → Longan 运控。SE2、动态预测和旧 MPC 保留源码供显式开发与回归，默认不启用。

依赖 ROS 2 Foxy、Cyclone DDS、PCL、Eigen、OpenCV、TBB、ament/gtest 和 Unitree SDK2。只构建本地 `build/install`；SDK 路径可用 `-DUNITREE_SDK2_ROOT=...` 指定，纯 ROS 构建可用 `-DBUILD_UNITREE_SDK_BRIDGE=OFF`。
