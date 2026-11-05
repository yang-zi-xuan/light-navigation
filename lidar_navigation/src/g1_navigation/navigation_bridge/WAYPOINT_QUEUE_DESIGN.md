# 导航队列

Longan/Codex 与 classic 共用本地原生 waypoint_queue；CodexQueueAdapter 在同一队列上提供原有工具接口和回执。navigation_manager 仅聚合观测与地图，不发布目标或控制指令。

融合队列最多 4 个未完成中间点，加 1 个独立终点。工具接口见 [CODEX.md](../../../../vln_demo/CODEX.md)。

| 操作 | 行为 |
| --- | --- |
| robot_add_waypoint | 追加中间点；before_id 可插到指定点之前 |
| robot_set_final，clear_intermediates=true | 清空旧中间点，重置路线并更新终点 |
| robot_set_final，clear_intermediates=false | 保留未完成中间点及顺序，只更新终点 |
| robot_append_final | 未完成旧终点转为最后中间点，再追加新终点；一次原子提交且保留当前执行 |
| robot_remove_waypoints | 按 ID 删除未完成中间点，不删除终点 |
| robot_goal / robot_goal_pixel | 清空队列，替换为单目标 |

无终点时中间点只暂存；设置终点并保留中间点后开始执行。到达当前点自动切到下一个。编辑等待点不打断当前目标；插到当前点之前或删除当前点会切换目标。保留当前中间点时更新终点不会打断它。

`APPEND_FINAL=5` 用于持续向后延长路线，例如 `A（终点）` 追加B后为 `A（中间点）→ B（终点）`。保留旧终点的ID、坐标与执行身份；当前点不重发、不清除有效轨迹。无终点时设置新终点并启动暂存点；已完成旧终点不再次插入。新ID须与保留点不同；需要保留旧终点而4个中间点已满时，操作原子拒绝且不改变队列、目标代次或执行。完成旧终点的ID不再占用保留队列，可供新任务点使用。

waypoint_id 标识点，request_id 标识操作，不能混用。状态和回执中的 waypoint_queue 返回 ID 与顺序。未知回执只查原请求，不换 ID 重发。明确停止、手柄接管或坐标系重置按现有规则撤销相应队列。

工具通过 `/g1/navigation/manage_queue_v2` 调用；`manage_queue` 保留旧调用兼容。原有 submit/query/cancel、state/snapshot、pause/resume 同时保留。所有字段以 plan_interfaces 服务定义为准，工具、桥、队列和 overlay 必须一致。身份字段只关联回执及取消，不成为运动许可。

## 定位恢复后的清空

当前LIO沿用历史定位基线，取消进程内历史种子恢复，`LioInfo.recovery_count`兼容保留并固定为0。waypoint_queue订阅`/point_lio_enhance/lio_info`，首个样本只记录基线，相同计数保持队列。既有计数变化处理保留兼容性：其后计数出现任何变化即按CLEAR_ALL语义清空队列并取消活动目标，状态原因记为`lio_recovery`，外部PoseStamped的stamp水位同样提升至当前时刻加50 ms。清空沿用既有取消链：规划器清除have_plan，前向节点清路径并发布零候选，旧MINCO因generation不匹配被拒绝。

定位进程退出后，托管入口必须重启整个launch。waypoint_queue随进程重新建立session_id并丢弃旧目标，观测器随新session清除旧位姿与地图，调用方必须重新提供目标。单独重启LIO时计数为0到0，不能据此检测地图原点变化，因此不支持保留其它导航进程的局部重启。订阅使用SensorDataQoS。隔离ROS测试覆盖首个样本基线、计数不变保留目标、计数变化清空并拒绝旧MINCO，实机运动未验收。
