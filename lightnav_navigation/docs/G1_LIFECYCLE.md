# LightNav 执行器的启动、关闭与恢复

从 `lightnav_navigation` 目录执行。实际启用电机的底层自研运控由现场操作员按 [G1 启动手册](../../WORKSPACE_STARTUP.md) 启动。

| 操作 | 命令 |
| --- | --- |
| 启动开环执行 | `bash scripts/fusion_control.sh start --actuate` |
| 启动可选 Pocket 4 观察 | `bash scripts/fusion_control.sh start --no-actuate --pocket4` |
| 查看本入口进程 | `bash scripts/fusion_control.sh lifecycle-status` |
| 读取开环执行状态 | `bash scripts/fusion_control.sh status` |
| 暂停运动出口 | `bash scripts/fusion_control.sh pause` |
| 恢复运动出口 | `bash scripts/fusion_control.sh resume` |
| 退出本入口 | `bash scripts/fusion_control.sh shutdown` |

执行器和自研 SDK 运动桥由同一入口管理，任一进程退出后分别恢复。新任务通过 `robot_navigate` 提交，`robot_stop` 取消当前任务。隔离验证用 `bash scripts/test_fusion_offline.sh`。
