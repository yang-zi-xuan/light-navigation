# LightNav 执行器的启动、关闭与恢复

从项目根目录执行。实际启用电机的底层自研运控由现场操作员按 [G1 启动手册](../../docs/WORKSPACE_STARTUP.md) 启动。

| 操作 | 命令 |
| --- | --- |
| 启动相机和工具桥 | `./astra start` |
| 启动开环执行 | `./astra motion start --actuate` |
| 读取开环执行状态 | `./astra motion status` |
| 暂停运动出口 | `./astra motion pause` |
| 恢复运动出口 | `./astra motion resume` |
| 退出执行器 | `./astra motion shutdown` |

执行器和自研 SDK 运动桥由同一入口管理，任一进程退出后分别恢复。新任务通过 `navigation_submit` 提交，`navigation_stop` 取消当前任务。隔离验证用 `bash lightnav_navigation/scripts/test_fusion_offline.sh`。
