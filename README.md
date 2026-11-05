# Astra Navigation

新机器整套启动与检查优先见 [G1_15_STACK.md](G1_15_STACK.md)。

手机接入、采集启动与日志见 [PHONE_SETUP.md](PHONE_SETUP.md)。

新机器人独立工作区，开发分支 `dev`。部署与版本说明见 [ASTRA_NAVIGATION.md](ASTRA_NAVIGATION.md)。15号当前启动参考 [G1_15_STACK.md](G1_15_STACK.md)，初次迁移记录见 [G1_15_DEPLOYMENT.md](G1_15_DEPLOYMENT.md)；实际目录为 `/home/unitree/astra-navigation`；旧目录名仅保留兼容链接，供现有构建产物和运行进程使用。

Codex 通过 MCP 或 JSON CLI 调用手机、雷达和运控工具。高层负责理解任务与选择路线，雷达负责局部规划、避障和跟踪；工具本身不调用模型API。

| 入口 | 内容 |
| --- | --- |
| [工作区启动与使用指南](WORKSPACE_STARTUP.md) | 启动顺序、网络切换、新模型交接、导航指令和工具速查 |
| [Codex工具](vln_demo/CODEX.md) | 接入、参数、回执、导航图片归档 |
| [本地图片知识库](shared_knowledge/README.md) | 存放参考图片、图片索引和场景说明 |
| [传感器](zixuan.yang-dev/README.md) | 本地采集与手机导航 |
| [雷达导航](lidar_navigation/ASTRA_FUSION.md) | 构建、启动、运动输出与暂停 |
| [底层运控](hiking_deploy_g1/README.md) | 既有控制器与部署 |
| [开发约定](AGENTS.md)、[版本边界](VERSIONING.md) | 仓库、提交和外部工程隔离 |

## Codex接入

```bash
cd /home/unitree/astra-navigation/vln_demo
python3.11 -m venv .venv-codex
.venv-codex/bin/python -m pip install -r requirements-codex.txt
bash run_codex.sh --cli --list-tools
bash run_codex.sh --bridge-service install
bash run_codex.sh --attach ipc:///tmp/longan_codex_bridge.sock
```

MCP配置见 [codex.toml.example](vln_demo/config/codex.toml.example)。多轮CLI保持同一 `--session`，任务结束调用 `robot_stop`。

工具桥只连接已运行的采集和雷达，不启动底层控制器。新机 `robot_stack.sh start` 和 `start_g1_15_observe.sh` 显式使用 `--no-actuate`，保持只采集、定位和规划。通用 `fusion_control.sh start` 默认启用 SDK 运动桥；手动只观测时必须加 `--no-actuate`。明确启用实际运动输出使用：

```bash
cd /home/unitree/astra-navigation/lidar_navigation
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh start --actuate
```

底层运控需已运行；同工作区已有雷达实例时，先在原启动终端退出。`lidar` 与 `direct` 不并行输出，手柄、急停和暂停优先。

导航使用少量有依据的远目标，移动中持续判断任务进展。地理路线只用手机工具；Pocket 3暂禁。手机相机/导航截图和发点时的雷达图自动异步归档到 `.runtime/navigation_maps/`，按任务分成“提取信息”和“决策”两个目录；保存内容与调用说明见 [Codex工具](vln_demo/CODEX.md)。详细操作以Codex工具说明为准。
