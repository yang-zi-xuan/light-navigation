# 机器人任务接口

导航模型通过原生 MCP 使用[导航说明](CODEX.md)和当前工具参数。MCP 初始化已提供说明时，无需重复读取或注入。

设备由操作员按[启动指南](../WORKSPACE_STARTUP.md)准备；JSON CLI 仅供人工调试。

## 模型可见信息

原生 MCP 的正常雷达观测只呈现一份当前图片坐标表、机器人位置、执行状态、源数据年龄和必要图例，省略重复表格与内部诊断。图片字节、像素 token 绑定、日志和完整归档保持原样；错误、状态不确定、新业务字段和运动回执完整保留。调试 CLI 仍可读取完整结果。更新后新建 MCP 连接即可加载。

## 雷达图中的机器人位置与决策归档

`map_fused` 在送给模型前叠加蓝色 `ROBOT` 位置标记；有有效 `yaw` 时箭头表示机器人在 map 平面的朝向（+X 向右、+Y 向上）。位置来自同一读取快照的 `pose`，不是固定图中心；图片会自动收紧外围纯色边缘，标记使用当前视图的几何。标记属于显示叠加，不是障碍，被覆盖的栅格不能据此当作空闲。位姿缺失或无效时不猜点；图外位置不会挪到图中心，具体状态见 `robot_marker`。

`pose_stamp_ns` 与 ESDF、障碍层的源时间分别保留，不能认为位置和两层地图严格同步。取图归档和决策归档源 PNG 保存模型实际看到的同一份含标记的自适应图片字节，完整全分辨率融合图及视图变换另存；决策派生图再连接该快照的机器人起点与本次目标，历史图无 `ROBOT` 时使用蓝色 `START` 标记。虚线只是起点到目标的方向示意，不是实际避障规划或已行走轨迹。结构化起点、时间和像素位置保存在决策 JSON 的 `decision_start`。

只读信息归档和决策目标归档均保存两份图片：决策目录的 `*_radar.png` 为模型视图、`*_full.png` 为完整源图；提取信息目录对应为 `*_map_fused.png` 与 `*_map_fused_full.png`。完整源图只从同一快照缓存读取；缺缓存或校验不匹配时保留实际模型图片，并记录归档 partial，不用后续新帧替代。

## 自适应图片与坐标接口

模型收到一张自动收紧纯色边缘的图片及对应的 `geometry`，图片上已有蓝色 `ROBOT` 和有效的朝向箭头。模型按这张图片的原生 `u/v` 和本帧 `observation_token` 选点，工具负责换算；不自行二次缩放，不用客户端显示像素，也不沿用旧帧范围。图外目标仍可使用有可靠依据的 map 米制坐标。

首版采用 `uniform_border_crop`：只省略外围同一种白色或未知灰色背景，不插值、不重采样，保持一格一像素，并保留所有非背景 ESDF 灰阶与橙色障碍像素。白色表示 ESDF 饱和距离至少 1 米，不是已确认空闲。内容包围框外留约 3 米，视图至少 30×30 米，机器人周边至少留 5 米，均受源图边界限制。位姿无效、图外或无法安全收紧时保留全图。这里减少的是纯色边缘展示；不能据此宣称任意缩图均不损失细节。完整全分辨率原图另存，避免丢失原始观察范围。

完整归档保留 `source_geometry` 和 `geometry.view_transform`；导航模型只需使用当前图片的必要坐标字段。以下字段供软件换算、归档和复查；除最后一行的 geometry 顶层标志外，均位于 `geometry.view_transform`：

| 字段 | 含义 |
| --- | --- |
| `source_size_px` / `output_size_px` | 完整原图 / 模型图片的原生宽高 |
| `crop_rect_px=[left,top,right,bottom]` | 完整原图中的裁剪范围，右、下边界不包含 |
| `scale_x` / `scale_y` | 当前均为 1.0，表示没有 resize |
| `source_resolution_m` / `resolution_m` | 源图 / 模型图每像素米数，当前相同 |
| `background_rgb` / `removed_pixels_uniform` | 被省略纯色背景及一致性记录 |
| `geometry.crop_applied` / `geometry.resampling_applied` | geometry 顶层的是否实际裁剪 / 是否重采样，后者为 false |

`geometry.xmin/xmax/ymin/ymax` 是当前图片像素中心的 map 米制范围；`pixels_per_metre` 与源图相同。原生像素到 map 的换算为 `x=xmin+u/pixels_per_metre`、`y=ymax-v/pixels_per_metre`，回到完整原图为 `u_full=u+left`、`v_full=v+top`。例如全图 1500×1500、裁剪框 `[500,500,1000,1000]` 得到 500×500 图片；其中 `(u,v)=(100,120)` 对应全图 `(600,620)`，并不是再次乘除缩放系数。客户端若改变显示尺寸，应先还原到图片原生像素，不能直接提交显示坐标。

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
