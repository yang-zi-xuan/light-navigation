# GCOPTER 与 MPC 联通测试

`test_planner_mpc_pipeline.py` 在 Linux ROS 2 Foxy 工作区加载后执行，依赖已经构建安装的 `gcopter`、`mpc_tracking`、`g1_navigation_bringup`、`sdf_interfaces`、`plan_interfaces` 和 `rmw_cyclonedds_cpp`。从工作区根目录运行：

```bash
source /opt/ros/foxy/setup.bash
source install/setup.bash
python3 src/g1_navigation/gcopter/test/test_planner_mpc_pipeline.py
```

脚本使用独立 ROS domain `174` 和回环 DDS。该 domain 应由本测试独占。脚本启动实际规划器和 MPC，读取安装目录中的 G1 参数，不覆盖安全距离与算法限制。输入为 `200 × 200`、分辨率 `0.05 m` 的空闲 SDF 和原点处持续更新的里程计，frame 为 `map`，child 为 `g1_lidar_base`。确认 DDS 匹配并收到 `/esdf_map` 地图回执后，只发送一次目标 `[2.0, 0.0]`。

验收包括合法且有限的 MINCO 分段时间与控制点、`map` 中的有限非零速度候选，以及 `CmdVelOri` 中始终为零的 `f_x/f_y/tau_z`。脚本最后输出 JSON，失败时附带 DDS 状态和两个进程的日志尾部。正常结束、检查失败或中断都会清理本次创建的进程组。

本测试验证 ROS 消息与算法软件联通，不启动模拟器、传感器或机器人控制。当前真实地图的净空拒绝结果和真实 G1 到达效果需分别记录。
