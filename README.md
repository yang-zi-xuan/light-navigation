# Astra Navigation

新机器整套启动与检查优先见 [G1_15_STACK.md](G1_15_STACK.md)。

手机接入、采集启动与日志见 [PHONE_SETUP.md](PHONE_SETUP.md)。

新机器人独立工作区，主分支 `master`。部署与版本说明见 [ASTRA_NAVIGATION.md](ASTRA_NAVIGATION.md)。15号当前启动参考 [G1_15_STACK.md](G1_15_STACK.md)，初次迁移记录见 [G1_15_DEPLOYMENT.md](G1_15_DEPLOYMENT.md)；实际目录为 `/home/unitree/astra-navigation`；旧目录名仅保留兼容链接，供现有构建产物和运行进程使用。

通过 MCP 向导航模型提供手机、雷达和运控工具。导航说明由 MCP 初始化统一提供，内容与 `vln_demo/CODEX.md` 相同；启动、维护与工程说明供操作员和开发者使用。

| 入口 | 内容 |
| --- | --- |
| [导航模型说明](vln_demo/CODEX.md) | 导航准则、工具与坐标边界，与当前挂载 schema 配套使用 |
| [工作区启动与维护指南](WORKSPACE_STARTUP.md) | 设备启动、网络切换、客户端连接、交接与关闭 |
| [机器人任务接口](vln_demo/README.md) | MCP、人工 CLI 与接口文档索引 |
| [本地图片知识库](shared_knowledge/README.md) | 参考图片、索引和场景说明 |
| [传感器](zixuan.yang-dev/README.md) | 本地采集与手机导航 |
| [雷达导航](lidar_navigation/ASTRA_FUSION.md) | 构建、启动、运动输出与暂停 |
| [底层运控](hiking_deploy_g1/README.md) | 既有控制器与部署 |
| [开发约定](AGENTS.md)、[版本边界](VERSIONING.md) | 独立仓库、master 主分支提交、正式提交和外部工程隔离 |

新机 `robot_stack.sh start` 和 `start_g1_15_observe.sh` 显式使用 `--no-actuate`，保持只采集、定位和规划。通用 `fusion_control.sh start` 默认启用 SDK 运动桥；手动只观测时仍须加 `--no-actuate` 并使用新机 DDS 配置，具体命令见启动指南。工具桥只连接已运行的采集和雷达，不启动设备或底层控制器。

手机相机与导航截图保存到任务的“提取信息”，发点时的雷达原图、标注图和回执保存到“决策”。新任务在 `.runtime/navigation_maps/` 下按首次归档分配时的北京时间命名目录，格式为 `YYYY-MM-DD_HH-MM-SS`，同秒任务加后缀；既有任务目录继续复用。路径与配置见[文件位置与维护边界](WORKSPACE_STARTUP.md#8-文件位置与维护边界)。
