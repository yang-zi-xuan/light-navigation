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

- [日常启动命令](使用说明.md)
- [部署与操作手册](WORKSPACE_STARTUP.md)
- [导航工具与准则](astra_tools/CODEX.md)
- [参考资料与索引](shared_knowledge/README.md)
- [开发约定](VERSIONING.md)
