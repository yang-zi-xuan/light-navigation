# 机器人任务接口

导航模型使用原生 MCP；JSON CLI 用于人工调试。`CODEX.md` 链接到 `agent_harness/navigation_instructions.md`，MCP 初始化也读取这一份说明，客户端已提供时无需再重复注入。文档按使用者分开：

| 文档 | 用途 |
| --- | --- |
| [CODEX.md](CODEX.md) | 导航模型执行任务的说明，与当前挂载的工具 schema 配套使用 |
| [工作区启动指南](../WORKSPACE_STARTUP.md) | 准备设备、联网、工具桥、人工 CLI 及交接任务 |
| [新机启动与配置](../G1_15_STACK.md)、[手机接入](../PHONE_SETUP.md) | 新 G1 #15 的硬件与采集配置；联合采集入口保持 `--no-actuate` |
| [图片归档维护](../WORKSPACE_STARTUP.md#8-文件位置与维护边界) | 北京时间任务目录、手机信息提取与雷达决策记录 |
| [版本边界](../VERSIONING.md) | 仓库与提交要求 |
| [工具定义](agent_harness/codex_tools.py)、[测试](tests/) | MCP/CLI共享参数契约与验证 |

旧 `run_harness.sh` 与 `agent_context/` 的兼容维护说明见 [AUTONOMOUS_NAVIGATION.md](AUTONOMOUS_NAVIGATION.md)。
