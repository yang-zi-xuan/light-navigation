# 任务入口

- 本分支提供 Astra 导航工具和操作员直连 LightNav 的终端，执行 G1 行走命令。移除独立手臂和灵巧手动作接口。机体诊断读取关节和指尖位置，底层步态按现有策略协调全身关节。
- 导航任务遵守 [README.md](README.md) 的行动准则和已挂载工具的参数定义。[CODEX.md](astra_tools/CODEX.md) 提供导航工具补充说明，MCP 已提供同一份说明时无需重复读取。开发和排障按明确请求执行。
- 用户明确要求开发、排查或配置时，遵守 [VERSIONING.md](VERSIONING.md)。
- 部署或验证需要重启闭环执行器时，按 [WORKSPACE_STARTUP.md](docs/WORKSPACE_STARTUP.md) 调用 `./astra motion shutdown`。相机与工具桥通过 `./astra` 管理，底层运控由现场操作员启用。日常导航无需读取启动说明。
