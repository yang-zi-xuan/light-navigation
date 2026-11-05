# 机器人任务接口

当前入口为[Codex MCP](CODEX.md)，JSON CLI保留人工/调试用途：模型只接收信息和发送运动指令，本地工具负责观测、目标下发和回执。

用最少的时间和最少的信息做出快速规划，可以移动就立刻下发移动目标。边移动边决策，雷达负责规划，其他信息只约束道路与语义边界。

只按照说明调用工具，不检查错误，不进行错误分析，不分析过程构成，不重复调用工具。模型只负责接收信息和发送运动指令，持续完成任务；用现有信息做出抉择，不因信息缺失或工具错误终止任务。新信息读取、原ID回执查询及停止契约见[导航准则](CODEX.md#导航准则)。

以下接入由操作员在任务前完成；实机雷达用 `fusion_control.sh start --actuate`，多轮调用使用持久工具桥：

```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --bridge-service install
# 然后在此受信工作区建立或重新连接Codex客户端，加载仓库.codex/config.toml。
# 模型直接调用longan_robot的robot_observe，一次结果同时收到状态和原生图片。
# 以下CLI仅供人工/调试，整个任务保持同一session；图片仅返回落盘路径。
bash run_codex.sh --cli --session task01 robot_observe '{"sources":["map_local","phone"]}'
```

默认MCP入口只连接已有桥，不启动设备。导航模型观测取图必须直接使用原生MCP `robot_observe`，同次接收 `TextContent` 与 `ImageContent` 并看图决策，不走 `exec`/CLI路径再调用 `view_image`，不打印base64或猜路径代替图片输入。当前客户端未挂载时如实说明并按项目配置连接；仅修改文件不能热添加工具。详见[接口说明](CODEX.md)。

原生工具调用示意（非shell命令）：`robot_observe({"sources":["map_overview","phone"]})`。任务保持同一MCP连接及owner，不能把MCP owner与CLI `--session` 当作同一会话。

延长已有路线使用 `robot_append_final`：一次调用将未完成旧终点保留为最后一个中间点，新点成为终点，当前执行继续。最多4个未完成中间点，容量不足时整次拒绝；参数、边界和示例见[工具说明](CODEX.md#工具)。

- [CODEX.md](CODEX.md)：工具、坐标、队列、手机导航、任务图片归档。
- [雷达与运控](../lidar_navigation/ASTRA_FUSION.md)：构建、实机输出、手柄与暂停。
- [传感器](../zixuan.yang-dev/README.md)：手机、RealSense与采集。
- `agent_harness/codex_tools.py`：MCP/CLI共享参数契约。
- `tests/`：离线和隔离集成测试。

`run_harness.sh` 与 `agent_context/` 保留旧Agents SDK兼容入口，契约见[AUTONOMOUS_NAVIGATION.md](AUTONOMOUS_NAVIGATION.md)，不用于Codex任务。不要为使用Codex启动旧模型循环或配置其API key。
