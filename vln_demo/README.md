# 机器人任务接口

导航模型通过原生 MCP 使用[导航说明](CODEX.md)和当前工具参数。MCP 初始化已提供说明时，无需重复读取或注入。

设备由操作员按[启动指南](../WORKSPACE_STARTUP.md)准备；JSON CLI 仅供人工调试。

## 模型可见信息

原生 MCP 在正常雷达观测中保留当前图片坐标、机器人位置、执行状态、源数据年龄和图例，省略重复表格与内部诊断。图片字节、token 绑定、原始日志和归档不变；错误、不确定状态、新业务字段及运动回执完整保留。调试 CLI 可读完整结果。新建 MCP 连接加载新版说明；修改文案不重启服务。

## 融合信息规划

结合视觉细节、雷达广域远距信息、手机导航及参考路线，规划终点和必要中间点。按新鲜度、可靠性及坐标关系判断，尽量做有依据的长距离规划；遵守底层避障、急停和停止约束。

| 来源 | 优点 | 局限 |
| --- | --- | --- |
| 手机相机及其他视觉图像 | 道路、入口、路面和语义细节丰富 | 视角有限，可能受遮挡 |
| 雷达 | 较广视角、远距离空间布局与障碍信息 | 可能受环境和硬件条件影响，近处可能有较大噪声；亮色或无障碍不证明可通行 |
| 手机导航 | 路线、方向和目的地关系 | 需结合定位精度、路线更新与信息新鲜度；地理坐标不能直接作为 map 目标 |

## 雷达图中的机器人位置与决策归档

`map_fused` 在送给模型前标出蓝色小空心圈（`ROBOT`）：半径 3px、1px 轮廓和单像素中心点；有效 `yaw` 用长 13px、宽 1px 的开口箭头表示 map 朝向（+X 向右、+Y 向上）。不画黑底标签，以减少障碍遮挡。标记按本帧裁剪几何投影同快照 `pose`，不固定在图中心；它不是障碍，覆盖格不当空闲。无效位姿不猜点，图外位置不挪到中心，状态见 `geometry.robot_marker`。

`pose_stamp_ns` 与两地图层源时间独立保留，不代表严格同步。读图与决策归档保存模型所见的同一份含标记 PNG，完整源图及变换另存。决策派生图以小空心圈和 1px 虚线连接本帧起点与目标，身份说明放在图下；已有机器人标记不重复覆盖，历史图无 `ROBOT` 时记录蓝色 `START`。虚线只表意图，不是避障规划或已走轨迹。起点、时间和像素位置记录在决策 JSON 的 `decision_start`。

决策归档的 `*_radar.png` 为模型视图，`*_full.png` 为完整源图；信息归档对应 `*_map_fused.png` 与 `*_map_fused_full.png`。完整源图仅取同快照缓存；缓存缺失或校验不匹配时保留实际模型图，标为 partial，不用新帧替代。

图外终点和中间点用有可靠依据的 map 绝对米制 `x,y`，不发越界 `u/v`。图片边界不限制米制选点；未知不当空闲，可执行性以实际回执为准。JSON 保留真实坐标、图外投影及可见状态；派生图只画连线的图内部分，以边缘箭头表示方向，不冒充目标真实位置，不改变底图范围或比例尺。

## 自适应图片与坐标接口

模型使用本帧 `geometry`、原生 `u/v` 和 `observation_token` 选图内点，由工具换算；不二次缩放、不用客户端显示像素或旧帧范围。图外点用可靠 map `x,y`。

`uniform_border_crop` 仅省略外围同一种白色或未知灰色，保持一格一像素，不插值、不重采样，保留全部非背景 ESDF 灰阶及橙色障碍。白色表示 ESDF 饱和距离至少 1 米，不表示已知空闲。内容外留约 3 米，视图至少 30×30 米，机器人周边至少 5 米，均受源图边界限制；位姿无效、图外或无法安全裁剪时保留全图。完整源图另存；该裁剪契约不适用于任意缩图。

归档保留 `source_geometry` 和 `geometry.view_transform`，供软件换算和复查；模型只需用当前图片坐标。下表除末行外均为 `view_transform` 字段：

| 字段 | 含义 |
| --- | --- |
| `source_size_px` / `output_size_px` | 完整原图 / 模型图片的原生宽高 |
| `crop_rect_px=[left,top,right,bottom]` | 完整原图中的裁剪范围，右、下边界不包含 |
| `scale_x` / `scale_y` | 当前均为 1.0，表示没有 resize |
| `source_resolution_m` / `resolution_m` | 源图 / 模型图每像素米数，当前相同 |
| `background_rgb` / `removed_pixels_uniform` | 被省略纯色背景及一致性记录 |
| `geometry.crop_applied` / `geometry.resampling_applied` | geometry 顶层的是否实际裁剪 / 是否重采样，后者为 false |

`geometry.xmin/xmax/ymin/ymax` 是当前图片像素中心的 map 米制范围，`pixels_per_metre` 与源图相同。换算为 `x=xmin+u/pixels_per_metre`、`y=ymax-v/pixels_per_metre`；全图像素为 `u_full=u+left`、`v_full=v+top`。例如裁剪框 `[500,500,1000,1000]` 中的 `(100,120)` 对应全图 `(600,620)`。客户端改变显示尺寸后须还原原生像素，不能提交显示坐标。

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
