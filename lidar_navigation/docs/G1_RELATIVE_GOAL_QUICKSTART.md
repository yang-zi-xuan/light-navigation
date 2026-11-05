# 相对目标兼容接口

`relative_goal_bridge` 将观测时刻的机体系目标转换为 map 目标，不创建 SDK 会话。Codex 融合使用带编号的 submit/queue 服务；此接口用于独立导航调用。

| 接口 | 类型与用途 |
| --- | --- |
| `/Odometry_to_base_link` | Odometry，map → g1_base_link 历史样本 |
| `/g1/relative_goal` | RelativeGoal 请求 |
| `/g1/relative_goal/result` | RelativeGoalResult 回执 |
| `/g1/goal_pose` | PoseStamped，仅接受后发布 map 目标 |

请求字段：`header.stamp` 必须是决策实际使用的 odom 源时间，不能用推理结束或发送时间代替；`header.frame_id=g1_base_link`；`request_id` 非空、会话内唯一、最多 256 字节；x 向前、y 向左（米），delta_yaw 左转为正（弧度）。

回执保留 reference_stamp、matched_odom_stamp、accepted、reason 和转换后的 goal。accepted 仅表示已转换发布，不代表规划成功或到达。重复 ID 不再次发布。

默认保留 10 秒历史；参考时间最多过去 5 秒、未来 0.05 秒，最近样本匹配误差上限 0.06 秒，等距选较早样本，等待历史覆盖最多 0.25 秒。最新 odom 源时间与接收年龄上限 0.5 秒；超过 0.5 秒样本间隙切断历史。时钟回退清空历史与待处理请求，保留已使用 ID。

navigation.launch.py 默认启动该桥；独立转换入口为 `ros2 launch navigation_bridge relative_goal_bridge.launch.py`，不要重复启动。速度桥的 navigation_bridge.launch.py 不包含目标转换。
