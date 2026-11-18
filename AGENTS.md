# 任务入口

- 导航任务遵守 [CODEX.md](vln_demo/CODEX.md) 和已挂载工具的参数定义；MCP 已提供同一份说明时不重复读取。只接收信息和下发指令，不转入开发或排障。
- 用户明确要求开发、排查或配置时，遵守 [VERSIONING.md](VERSIONING.md)。
- 部署或验证需要重启融合服务时，由助手按 [WORKSPACE_STARTUP.md](WORKSPACE_STARTUP.md) 调用 `fusion_control.sh shutdown`，更新后按原运控、末端和采集选项启动。硬件上电、接线、遥控操作和现场净空确认由操作员负责。日常导航无需读取启动说明。
