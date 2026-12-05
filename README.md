# Astra Navigation

Astra 用胸前相机观察并拆分任务，LightNav 根据连续八帧图像输出十个机身相对航点，G1 的开环执行器把航点转成定时速度命令交给自研运控。

本分支的动作范围是 Astra 导航和 G1 行走。独立手臂和灵巧手动作工具已移除。机体诊断保留只读关节与指尖反馈，底层步态继续协调全身关节。

每段平移的目标速度为 1.2 m/s，持续时间等于该段距离除以 1.2。`navigation_query` 的完成回执表示发令计时结束。Astra 可重新观察画面确认实际位置。

| 服务 | 工具 |
| --- | --- |
| `astra-navigation` | `navigation_observe`、`navigation_submit`、`navigation_query`、`navigation_status`、`navigation_stop` |
| `astra-voice` | `voice_listen`、`voice_speak` |
| `astra-task-archive` | `archive_overview`、`archive_list`、`archive_read`、`archive_read_image` |

`astra_tools` 提供工具定义和服务实现，`deployment` 管理旧 G1 与 G1 #15 的部署配置。通过 `./astra` 构建、安装和启动。默认启动相机与导航工具桥，按配置启用语音和任务归档。现场启用底层运控后，通过 `./astra motion start --actuate` 启动开环执行器。

现场操作员也可以运行 `./astra lightnav`，在终端直接给 LightNav 输入导航指令并查看执行回执。见 [LightNav 终端说明](astra_tools/README.md#直接使用-lightnav)。

- [日常启动命令](docs/使用说明.md)
- [部署与操作手册](docs/WORKSPACE_STARTUP.md)
- [导航工具与准则](astra_tools/CODEX.md)
- [参考资料与索引](docs/reference/README.md)
- [开发约定](VERSIONING.md)

| 目录 | 内容 |
| --- | --- |
| `astra_tools/` | Astra 可调用的导航、语音和任务归档服务 |
| `deployment/` | G1 部署配置、服务定义与 USB 设备规则 |
| `operations/` | 对话归档、相机录制和 CPU 调度 |
| `docs/` | 操作手册和本地参考资料索引 |
| `lightnav_navigation/`、`hiking_deploy_g1/` | 开环执行和 G1 底层运控 |
| `robot_interfaces_ws/`、`zixuan.yang-dev/`、`spatial_memory/` | ROS 消息、传感器采集和只读机体反馈 |
| `releases/` | 手机辅助应用的发布信息 |
