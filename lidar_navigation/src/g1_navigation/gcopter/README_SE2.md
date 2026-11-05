# SE2 规划器（非默认）

se2_planner 保留供显式开发和回归，Longan 默认 classic 不启动它。不要与 classic 同时发布目标/控制输出。

输入：`/Odometry_to_base_link`、`/sdf_map`、`/g1/sdf_observation`、`/g1/goal_pose`，动态模式另需 `/g1/dynamic_obstacles`。输出 `/g1/se2_path` 和 `/g1/se2_planner/status`。所有空间数据均在 map 系。

核心 `include/gcopter/se2_planner.hpp` 搜索连续 x/y/yaw 与 yaw-rate 状态，按响应模型和变化率约束生成前进原语，并逐段检查 SDF/动态圆盘。停止区外没有倒走、横移或原地转向原语；后方目标需要回转空间。

同目标重规划在后台有界 worker 进行；旧路径有效时保留，候选经最新输入复验后替换。新目标、输入失效、碰撞或硬偏差使路径无效；失败不发布部分路径。plan_id 对应不可变路径，同一活动路径的刷新不重置进度。

完整 SDF 与轻量观测按 revision 配对；重复源时间不续期。动态预测使用恒速外推及不确定半径，视域外仍按静态 SDF 处理，不能据此证明整条长路径的动态安全。

参数由源码和配置中的 se2.*、dynamic.*、controller.*、encoder.* 提供。当前响应、延迟与动力学参数为名义值；算法可行不等于实机可执行。测试位于 test；该非默认模块的时效/plan_id检查不应添加到 classic 融合链。
