# 雷达验证

构建后，从本目录运行：

```bash
bash scripts/test_fusion_offline.sh
```

脚本使用隔离 ROS 域和回环网络，覆盖状态/队列、地图、规划、跟踪和桥接；管线速度仅驱动模拟位姿，不启动真实采集、SDK 输出或运控。运行前阅读脚本所需依赖及域设置，测试清理自身子进程。

其他入口：

- `src/g1_navigation/lidar_fusion/test/`：只读观察聚合、原接口与地图渲染；`test_native_queue_pipeline.py` 验证队列回执与手柄接管，`test_native_control_pipeline.py` 使用真实规划器和跟踪器完成模拟位姿闭环。
- `src/g1_navigation/mpc_tracking/test/`：前向控制、里程计与 MINCO 接口。
- `src/g1_navigation/navigation_bridge/test/`：轴编码、手柄、暂停及假 IPC。
- `src/g1_navigation/map_bridge/test/`、`rog_map/test/`：滚动地图与历史证据。
- `src/g1_navigation/gcopter/test/`：搜索、轨迹和模拟管线。
- `scripts/test_navigation_launch_config.py`：本地原生队列唯一执行入口，以及 SDK 手柄优先开关。

构建/离线通过不证明实机到达、物理速度或长期实时性能。按实际运行结果报告验证范围；日志、数据、build/install 不提交。
