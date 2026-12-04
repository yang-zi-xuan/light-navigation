# 雷达定位与导航

提供 Point-LIO 定位、LightNav 输出的路径跟踪和自研运动桥。模型推理服务通过 HTTPS 接入，空间记忆继续订阅 Point-LIO 的配准点云和位姿。

构建入口为 `bash scripts/build_g1_workspace.sh`。它构建 `g1_navigation_bringup` 及其依赖，并从现有机器人目录查找 Unitree SDK2 和 CycloneDDS。专用安装可用 `UNITREE_SDK2_ROOT`、`G1_DDS_ROOT`、`DDS_INCLUDE_DIR` 和 `DDS_LIBRARY` 覆盖。

启动、观察、暂停和关闭见 [生命周期说明](docs/G1_LIFECYCLE.md) 和 [工作区启动指南](../WORKSPACE_STARTUP.md)。
