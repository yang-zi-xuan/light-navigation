# 定位导航启动、关闭与恢复

从 `lidar_navigation` 目录执行。推理服务及采集准备见 [G1 启动手册](../../WORKSPACE_STARTUP.md)。

| 操作 | 命令 |
| --- | --- |
| 启动观察定位 | `bash scripts/fusion_control.sh start --no-actuate` |
| 启动实机自研导航 | `bash scripts/fusion_control.sh start --actuate` |
| 查看本入口进程 | `bash scripts/fusion_control.sh lifecycle-status` |
| 读取 Point-LIO 状态 | `bash scripts/fusion_control.sh status` |
| 暂停运动出口 | `bash scripts/fusion_control.sh pause` |
| 恢复运动出口 | `bash scripts/fusion_control.sh resume` |
| 退出本入口 | `bash scripts/fusion_control.sh shutdown` |

启动前检查工作区 ROS 安装，识别同一 ROS 域的其他定位和运动桥。已占用时先在相应入口退出。`restart` 完成启动预检后只停止本入口的进程，再按本次参数启动。

运动模式把自研 SDK 运动桥作为独立伴随进程，定位或跟踪器异常时分别恢复。模型任务结束应从原模型会话调用 `robot_stop`。`pause` 独立锁定运动出口，操作员确认任务已停止后再 `resume`。手柄接管和急停保持原有优先权。

通过 `bash scripts/test_fusion_offline.sh` 可在隔离的 ROS 域运行构建后的测试。
