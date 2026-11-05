# 轨迹跟踪

复用 BPX MINCO 跟踪和 qpOASES，保留 mpc_tracking 包名及现有依赖许可证。当前默认是 forward_path_tracking；旧 MPC 与 SE2 控制器仅供显式开发和对照。

## 默认前向控制器

输入为 map 中 MINCO 轨迹与 `/Odometry_to_base_link`，输出 `/g1/cmd_vel_ori`。v_x/v_y 已在当前 g1_base_link 中，下游不要按 ori_yaw 再旋转。100 Hz 控制按实测位置推进空间路径，横移为零；速度、转向和到点规则见 [前向跟踪说明](../../../docs/G1_CLASSIC_FORWARD_CONTROL.md)。

融合目标通过 `/g1/navigation/goal` 接收，goal_id 只关联回执。保留里程计、数值、轨迹格式及终点校验，不增加 LIO、新鲜度心跳或身份许可；障碍与重规划由 GCOPTER 处理。显式暂停、取消与清旧路线持续有效，见 [融合契约](../../../ASTRA_FUSION.md)。

未给 yaw 时到点不强制转向；给出 yaw 时完成终端对齐。坏替换轨迹保留旧路径，输入失效归零。输出状态 `/g1/controller/status` 包含 mode、reason、progress_m、reference_yaw、deviation_m、endpoint_adjustment_m、compute_ms 及速度/偏航请求；mode 为 aligning/tracking/terminal/stopped。参考路径在 `/g1/controller/reference_path`。

## 非默认实现

旧 MPC 读取三维 child-frame twist，先完整旋到世界轴后用于平面求解；配置来自 g1_mpc.yaml 和 mpc_param.yaml。q_weight/r_weight 长度为 6/3，元素须有限且非负。模型质量、惯量和响应参数不是 G1 实测标定。

SE2 控制器消费 `/g1/se2_path`，用响应模型预测候选速度和碰撞，并输出 `/g1/se2_controller/status`、`/g1/se2_prediction`。其地图/动态输入有效性和 plan_id 规则只属于该非默认实现，不应套用到 classic。算法边界见 [SE2 规划](../gcopter/README_SE2.md)。

本包不创建 SDK 会话，真实输出由 navigation_bridge 完成。测试位于 test；隔离管线见 [GCOPTER 测试](../gcopter/test/README.md)。
