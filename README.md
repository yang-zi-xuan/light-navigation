# Astra Navigation

G1 #15 的导航工作区：`/home/unitree/astra-navigation`，当前分支 `master`。

- [日常启动命令](使用说明.md) 按官方运控和自研运控分别列出。
- [部署与操作手册](WORKSPACE_STARTUP.md) 包括 SSH、手机、采集、暂停、关闭及日志。
- [导航准则与工具](vln_demo/CODEX.md)：供导航模型使用，MCP 已提供时无需重复读取。
- [参考资料](shared_knowledge/README.md)：用户图片、资料与索引。
- [开发约定](VERSIONING.md)：本仓库的修改和提交规则。

日常操作以启动手册为准；已有组件运行时复用，不重复启动同一设备。

## 三维空间记忆与多位置任务

空间历史点云、机体关节模型默认随既有定位导航入口启动，包括 `robot_stack.sh start`、`fusion_control.sh start` 的定位分支和 `sonic_radar.sh`。同一空间实例通过内部管理器复用，定位终端退出保留点池；`robot_stack.sh stop` 显式结束所属空间服务。状态用 `bash robot_stack.sh spatial-status`，机体反馈独立重载用 `bash robot_stack.sh body-reload`。MCP 注册通过现有 `robot_stack.sh spatial-mcp` 接入安装好的 stdio。工作站图像、模型工具和完整说明见 [空间服务说明](spatial_memory/README.md)。

工作站任务坐标持久化与机器人内存点池分别管理。需要保持现场地图时，仅停止工作站任务入口。空间服务不会请求运动控制权；手机图继续由现有视觉工具提供，供模型辨认目标和结构。完整步骤及缺测、定位会话和图片状态见上述说明。
