# 机器人任务接口

导航模型通过原生 MCP 使用[导航说明](CODEX.md)和当前工具参数。MCP 初始化已提供说明时，无需重复读取或注入。

设备由操作员按[启动指南](../WORKSPACE_STARTUP.md)准备；JSON CLI 仅供人工调试。

## 雷达图中的机器人位置与决策归档

`map_fused` 在送给模型前叠加蓝色 `ROBOT` 位置标记；有有效 `yaw` 时箭头表示机器人在 map 平面的朝向（+X 向右、+Y 向上）。位置来自同一读取快照的 `pose`，不是固定图中心；原有地图范围、分辨率、比例和像素 token 几何保持不变。标记属于显示叠加，不是障碍，被覆盖的栅格不能据此当作空闲。位姿缺失或无效时不猜点；图外位置不会挪到图中心，具体状态见 `robot_marker`。

`pose_stamp_ns` 与 ESDF、障碍层的源时间分别保留，不能认为位置和两层地图严格同步。取图归档和决策归档源 PNG 保存模型实际看到的同一份含标记字节；决策派生图再连接该快照的机器人起点与本次目标，历史图无 `ROBOT` 时使用蓝色 `START` 标记。虚线只是起点到目标的方向示意，不是实际避障规划或已行走轨迹。结构化起点、时间和像素位置保存在决策 JSON 的 `decision_start`。

## 公开事件日志

需要按 Codex / Claude Code 对话查看持续更新的 Markdown 和调用图片时，使用
[对话自动归档](../conversation_archive/README.md)。每个对话以开始的北京时间建目录，
默认位于 `.runtime/conversation_logs/`，后台程序自动更新 `对话记录.md`，不调用模型。
下面的导航事件日志继续作为原始诊断记录保留。

MCP/CLI 与常驻桥接进程启动后自动记录 JSONL，默认目录为仓库的
`.runtime/decision_logs/`，可用 `LONGAN_DECISION_LOG_DIR` 更改。日志不入 Git。
每个进程生成独立的 `codex_tools-*.jsonl` 或 `ros_bridge-*.jsonl`，可直接打开查看；
每个流默认按 16 MiB 滚动，最多保留 8 个文件。重启会建立新流，不删除旧进程的日志。

- `tool.started/completed/cancelled/failed`：导航工具名、公开参数（包括 `reason`）、返回结果、耗时，以及运行时拒绝和重复请求。
- `rpc.started/completed`：桥接请求、实际回执、排队时间 `queue_wait_ms` 和处理时间 `handler_ms`。已有 MCP 连接也可在桥接层记录。
- `navigation.state_changed/state_sample`：收到的 ROS 状态变化立即记录，位置和进度最多每秒采样一次；无新 ROS 消息时不生成虚假采样。
- `runtime.*`、`bridge.*`：进程会话及关闭事件；`journal_health` 字段/事件报告丢失和写入错误。

同一层内用 `call_id` 配对调用起止；跨层用 `command_id`/`goal_id`、`request_id`、
`map_session_id` 和 `task_id` 关联。图片仍在原图片存档内，工具结果中的
`information_archive`/`radar_archive` 保留路径及快照 ID，日志不重复保存图片数据。
时间戳使用 UTC，`timestamp_ns` 可排序；同一流还提供递增 `seq`。

写入在后台线程进行，不等待磁盘、不重试导航指令。队列满或磁盘故障会丢失事件，
恢复后记录累计计数；桥接 `capabilities.decision_journal` 可查询路径、积压和错误。
超长内容会截断并标记 `truncated`；凭据字段脱敏。正常关闭最多等待 2 秒排空日志，
断电或强杀可能丢失尚未写出的记录。这是诊断日志，不是指令恢复依据。

范围限于导航接口公开事件，不读取隐藏推理，也不自动记录聊天界面的文字、其他 MCP
或 shell 工具。无调用间隔可能包含计算、网络或用户等待，不能直接当作模型推理耗时。
更新代码后，新建 MCP 连接才会启用工具层记录；桥接层需加载新版进程。
