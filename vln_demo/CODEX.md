# Codex 机器人接口

Codex导航模型通过MCP调用本地工具；JSON CLI保留人工/调试用途。入口不调用模型、不需要 API key，不启动运控、雷达或采集。参数以 `agent_harness/codex_tools.py` 和 `--list-tools` 为准。

默认使用仓库根目录的 [`.codex/config.toml`](../.codex/config.toml) 接入 `longan_robot` MCP；它只连接已有的持久工具桥，不设置模型或推理参数。[Codex官方说明](https://learn.chatgpt.com/docs/extend/mcp?surface=cli)支持受信项目的此配置。客户端在本工作区建立或重新连接后加载；当前会话的工具列表不会因修改文件立即新增，重连客户端不需要重启设备或工具桥。

导航模型观测取图必须直接调用原生MCP `robot_observe`，在同次结果接收状态文字 `TextContent` 与原生图片 `ImageContent`，收到后即可看图决策，不走 `exec`/CLI返回路径后再调用 `view_image`。`observations[].image_indices` 按图片顺序从0对应图片，保留原图尺寸与像素token。JSON CLI是文字接口，只返回 `images[].path`，不作为导航模型取图入口；不打印base64、Markdown或猜路径代替图片输入。客户端未挂载MCP时如实说明，并按项目配置连接，不能宣称已经热挂载。

## 本地参考资料

用户图片放在仓库根目录的 [`shared_knowledge/images/`](../shared_knowledge/images/)，用 `shared_knowledge/documents/索引.md` 记录图片路径和用途；详见[图片知识库说明](../shared_knowledge/README.md)。任务涉及已存资料时按需读取索引及相关原图，图片与用户说明留在本机，不提交 Git。

知识库图片用于地点、外观和语义参考，不代表当前位姿或通行状态，其像素不能直接用于雷达目标。`robot_observe` 的来源仍是实时传感器，当前不支持读取本地知识库；静态文件须按其实际路径查看。

## 导航准则

1. 用最少的时间和最少的信息做出快速规划，可以移动就立刻下发移动目标。
2. 边移动边接收信息和决策，尽量不中断当前运动；路线不变就保持目标，不等停下来再规划。

   移动中规划好后续新点后，直接调用 `robot_append_final`，把新点追加到当前终点之后；原终点保留为中间点，当前运动继续。

3. 雷达负责路径规划、避障和跟踪；相机、手机路线等额外信息只约束道路、入口和玻璃、草坪等语义边界，不验收雷达路径。
4. 只按照说明调用工具，不检查错误，不进行错误分析，不分析过程构成，不重复调用工具。模型只负责接收信息和发送运动指令，持续完成任务；用现有信息做出抉择，不因信息缺失或工具错误终止任务。

不重复相同指令或无变化查询；移动中获取任务所需的新信息、查询未知结果的原ID回执仍可调用。信息缺失或工具错误时保留已有有效目标，按现有信息继续决策；不凭空设点，不绕过底层停止。

受理目标、开始移动、经过中间点均不等于完成。任务完成或用户停止时，显式 `robot_stop` 并报告真实回执。手柄接管、急停和显式暂停优先，不重发目标恢复运动，不自动切换后端。

Pocket 3暂禁：不得调用 `robot_camera`、`observe_pocket3_*`、`set_pocket3_control`，不得请求 `pocket3`、`pocket3_hd`、`camera_state`；须用户明确恢复。

## 工具

目标、队列和直控指令使用唯一 `request_id` 与简短 `reason`；手机写入只用 `request_id`，`robot_stop` 只传 `reason`。同ID同参数返回原回执；结果未知用 `robot_query` 查原ID，不换ID重发。回执的 `accepted` 表示受理，`command_outcome_unknown` 表示待核实。

| 工具 | 参数与行为 |
|---|---|
| `robot_status` | 缓存位姿、进度、队列；`detail=true`附传感器状态 |
| `robot_observe` | 选择1–3个`sources`；`include_state=true`附控制状态 |
| `robot_goal` | map绝对`x,y`米制单目标，清空队列；可选`yaw_deg` |
| `robot_goal_pixel` | 对应雷达原图`u,v`及`observation_token`，清空队列 |
| `robot_set_final` | `waypoint_id`、坐标、必填`clear_intermediates`，设置终点 |
| `robot_append_final` | 新`waypoint_id`和坐标，原子延长路线：未完成旧终点变为最后中间点，新点成为终点 |
| `robot_add_waypoint` | `waypoint_id`、坐标，可选`before_id`；最多4个中间点 |
| `robot_remove_waypoints` | `ids`删除未完成中间点，不能删终点 |
| `robot_query` | 查原`request_id`的回执/进度，不发运动 |
| `robot_stop` | 取消本会话已知运动与队列，不解除暂停或急停 |
| `robot_move` | direct专用，绑定token；`lx,ly,rx`∈[-1,1]，`duration_s`=0.1–5秒 |
| `set_phone_navigation_target` | 已核验GCJ02终点、最多8个途经点；可请求手机导航 |
| `set_phone_navigation_view` | 调整手机地图缩放/中心并返回截图，不动机器人 |
| `robot_camera` | 暂时禁用 |

队列坐标提供 `x,y` 或 `u,v` 一组，不能混用；仅像素必须附原图token。`clear_intermediates=true` 清空旧中间点，`false` 保留未完成点及顺序，正在执行的保留点不中断。模型按路线约束自主选择。无终点时中间点暂存，之后用 `robot_set_final(clear_intermediates=false)` 或 `robot_append_final` 设置终点并开始执行。`before_id` 可插到指定中间点之前；删当前点则切到下一点。状态和回执中的 `waypoint_queue` 返回ID与顺序。

继续向路线后方延长时，使用 `robot_append_final`。例如当前路线为 `WP1 → A（终点）`，追加 B 后变成 `WP1 → A（中间点）→ B（终点）`。这是一次原子队列操作；A 的ID、坐标及未完成顺序保留，正在执行的点不重发，当前轨迹继续。新终点须使用与保留点不同的 `waypoint_id`，并使用唯一 `request_id`。

若尚无终点，该操作直接设置新终点并启动已有暂存点；若旧终点已完成，则直接开始前往新终点，不重复经过旧点。最多4个未完成中间点：需要保留旧终点而容量已满，或新点ID冲突时，整次拒绝，原路线不变。该接口不接受 `clear_intermediates` 或 `before_id`。旧运行版本不支持时明确返回不支持，不回退为替换终点或多次调用；未知回执只查原请求ID。

米制目标无需token或提交前状态查询。owner、地图会话与代次仅关联回执/取消范围，不作为额外运动许可；像素token只定位几何。地图坐标系实际重置后必须重新建立坐标依据。

`yaw_deg` 从map +X逆时针增加，省略不要求终点对向。direct摇杆正方向：`lx`右移、`ly`前进、`rx`右转，死区0.15，数值不是米/秒；到期自动归零。

## 观测与坐标

`sources`：`map_local`、`map_overview`、`phone`、`phone_hd`、`depth`、`color`、`gps`、`route`、`route_map`、`route_screen`。另有暂禁的Pocket来源。手机普通/高清为同一机位；`color`是RealSense彩色，`depth`是米制深度摘要与预览。

每帧附来源、尺寸及年龄；无图或过期如实返回状态。雷达距离场、当前障碍、局部观测和历史层的年龄独立报告；`/esdf_map`的时间戳是显示发布时间，不能用它或最新接收时间刷新实际观测新鲜度。原有健康与新鲜度仍使用独立的`/g1/navigation/local_grid`等观测来源。

雷达图直接使用jiarun同源数据和地图样式，由本地PNG节点生成，不依赖网页。底图采用jiarun的`/esdf_map`黑白灰距离场，`/dynamic_obstacles`当前障碍为橙色5像素方点，`/static_history_obstacles`已确认XYZ历史为紫色4像素方点；仅显示最新完整快照，有效空帧清空，不自行累积。颜色表示来源，不表示障碍移动或静止；蓝已走轨迹、黄规划路径、绿起点。`/esdf_map`与RViz的map配色一致，栅格值0–100映射为`255-floor(255×值/100)`；该话题实际将SDF的0–1米编码为91–1，对应近黑到近白，叠加米制参考网格。

`map_local`默认机器人中心半径参数8米的矩形视口，短边16米、画布最大960像素；`map_overview`保留全局范围。像素使用对应原图几何和token，不按固定截图尺寸换算。每张图携带实际范围、尺寸、`plot_rect`和`pixels_per_metre`。规划窗200×200米滚动、局部观测50×50米、0.1米分辨率不变；图幅不等于规划覆盖。

浅色仅表示规划间隙，不表示实测已知空闲；未知与原有健康/新鲜度依据独立局部观测。显示发布时间不当观测时间，按距离场/当前障碍/观测/历史各层年龄判断。`local_grid`不叠到ESDF上；无ESDF且未收到当前障碍快照时才用黑白观测回退层，收到有效空快照后也不恢复旧占据。来源与可用性看`source_grid_topic`、`display_grid_available`、`dynamic_available`和`source_grid_available`。

map +X向图右、+Y向图上，不等于地理东/北或机身前/左。可靠map坐标可在图片之外；像素必须位于对应原始图片绘图区。未知不当作空闲。手机WGS84/GCJ02坐标或截图不能直接作为雷达目标，转换须有依据。

## 手机导航

可按需联网、网页搜索、抓取及调用外部地图接口，结合手机导航/定位工具获取地理地图、道路路线和地点坐标。实时定位以实际观测为准；外部地点坐标须核验来源与坐标系，不编造坐标。

导航地图与GPS同页发布。有效GPS发布真实定位，无信号返回NO_FIX且保持地图前台；缺失信息按返回状态使用或报告，不推断故障原因。网络粗定位不能冒充GPS。

- `route`：文字/JSON路线指引。
- `route_map`：可见地图区域，长边≤960像素。
- `route_screen`：完整可见导航内容区，长边≤1920像素。

只读不会打开或安装应用。图片用 `ok/fresh`，导航用 `navigation_ok/navigable` 判断信息可用性；地图预览不等于有效指引。GPS为WGS84，手机路线/目标为GCJ02；地理方向不是机身朝向，步行ETA不是运动时长。

设置手机任务：`coordinate_system="gcj02"`，`destination={longitude,latitude,name?}`，`waypoints`最多8个。`start_navigation=true`请求步行导航；默认false仅设目标。回读route核对 `target_request_id`、终点、有序 `target_waypoints`及 `ok/fresh/navigable`。`confirmed`不表示已有GPS/路线；`waiting_location`表示等待定位。未知结果读手机状态，`robot_query`不查手机请求。`robot_stop`不清除手机目标。

调整视图：`zoom`=0.125–8，默认1（级别16）；`offset_east_m/offset_north_m`各±50000米，默认0。偏移相对本次有效GCJ02位置，不累加；优先GPS，其次有效粗定位，无位置则失败。`source`选route_map或route_screen。`map_viewport`返回实际zoom、origin、center、bounds和request_id；结果未知读同来源核对，瓦片未完整加载只需读新帧。视图保持到下一次调整、手动操作或页面重建。

手机写入/截图部署见[手机助手说明](../zixuan.yang-dev/phone_gps/android-helper/README.md)。

## 会话与图片归档

CLI使用固定 `--session`，状态保存在 `.runtime/codex/<session>/`；`--state-dir`或`LONGAN_CODEX_STATE_DIR`可覆盖。CLI退出不会停止已受理任务。MCP正常断开尽力取消本owner运动，但工具桥不可达或进程被强杀时不能保证停止；正常结束必须显式stop。

导航任务保持同一MCP连接及owner；MCP owner与CLI的 `--session` 不是同一标识，不混用会话发送动作。

图片归档按任务分类，默认根目录 `.runtime/navigation_maps/`；桥启动前用 `LONGAN_NAVIGATION_ARCHIVE_DIR`可更改。CLI按固定session；MCP可设 `LONGAN_NAVIGATION_TASK_ID`，默认初始owner。同任务停止后继续保持原任务分类。新的目录结构：

```text
.runtime/navigation_maps/<任务名及短哈希>/
├── 提取信息/    # 手机普通/高清图、手机导航地图/全屏截图及调用记录
└── 决策/        # 雷达发点原图、目标标注图及运动回执
```

**提取信息**：`robot_observe`实际返回的 `phone`（手机普通图）、`phone_hd`（手机高清图）、`route_map`（手机导航地图）、`route_screen`（手机导航全屏）自动归档。`set_phone_navigation_view`调整视野后返回的导航截图同样归档。每次调用独立编号；同一调用的多张图和文字元数据保存在同一份JSON中，保留来源和原图片索引。相同画面被多次调用时分别留记录，不覆盖前次调用。

图片保存实际返回给模型的原始JPEG/PNG字节，不重新截图、缩放或压缩；JSON保留工具名、调用参数、任务/owner、返回元数据和时间信息。采集时间沿用来源元数据，请求时间、返回时间和存盘时间分别记录。没有返回图片的失败/纯文字读取不生成假图片；同批其他来源失败时，仍保存实际返回的手机图片。此机制只记录上述手机图像，不因保存而补读相机，不新增模型调用，也不占信息获取预算。

图片经内部RPC交给常驻桥的后台线程，调用方只等短入队回执，不等写盘。`information_archive`返回入队状态与保存路径，JSON中的最终状态才代表落盘结果。队列/字节预算有上限，满队列、旧桥不支持或写盘失败只影响归档状态，不改原取图结果或发运动指令；模型无需为了补归档重复取图。

**决策**：每次派发目标/终点/中间点后，桥异步保存后续雷达原图、标注图与JSON。文件名含UTC时间、点类型和请求ID；`_radar.png`是原图，`_target.png`突出本次点。图外点用边缘标记，紫红意图线不是规划路径。`radar_archive`返回路径/状态，最终状态以JSON为准。拒绝/未知的已派发指令保留原回执；重复查询、未派发请求、删点、停止和直控不新增点图。

归档不改变运动回执。CLI退出不影响常驻桥存图；桥异常退出可能中断未落盘记录。图片全部保留，不自动清理、不提交Git。此前已经生成的雷达文件保持原位，避免旧JSON和回执中的路径失效；后续记录使用上述两个子目录。

## 最小调用示例

导航模型使用已挂载的MCP工具。以下是原生工具调用示意，非shell命令；同一次返回文字和图片后直接决策：

```text
robot_observe({"sources":["map_overview","phone"]})
```

已有目标后，按相同坐标规则在后方追加一个新终点（示例坐标须由实际观测确定）：

```text
robot_append_final({"request_id":"extend01","waypoint_id":"next_corner","x":40,"y":12,"reason":"沿已确认道路延长至下一路口"})
```

以下CLI仅供人工/调试；图片返回文件路径，不用于导航模型取图：

```bash
bash run_codex.sh --cli --session walk01 robot_observe '{"sources":["map_overview","phone"]}'
bash run_codex.sh --cli --session walk01 robot_goal '{"x":12,"y":3,"request_id":"goal01","reason":"沿已确认通道前往出口"}'
bash run_codex.sh --cli --session walk01 robot_query '{"request_id":"goal01"}'
bash run_codex.sh --cli --session walk01 robot_stop '{"reason":"任务结束"}'
```

示例坐标需由实际任务观测确定；查询期间保留运动，任务完成或用户停止时调用 `robot_stop`，手柄接管、急停和显式暂停仍优先。

## 启动

本工作区独立运行定位、地图、jiarun 原生队列、规划及跟踪。原有 Codex 服务由本地 C++ 队列兼容层提供；`navigation_manager` 只汇总观测，保留状态、图片和归档契约。运行时不连接 jiarun 工作区的进程或 build/install。

完整启动顺序、首次环境准备、Wi-Fi 切换和新模型交接见[工作区启动与使用指南](../WORKSPACE_STARTUP.md)。新 G1 #15 使用 [G1_15_STACK.md](../G1_15_STACK.md) 中的本机驱动与 DDS 配置；`robot_stack.sh start` 通过专属封装显式传入 `--no-actuate`，保持只采集和观测。

以下是操作员在任务前执行的运维步骤，不是导航模型的排障或恢复流程。

在本检出目录准备各子项目的独立 overlay，依次按各自说明启动底层运控、采集与雷达。不要并行启动同设备采集，或改动外部 pihai/传感器工程。

```bash
cd /home/unitree/astra-navigation/lidar_navigation
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh start --actuate
```

默认启用实机运动输出，`--actuate` 保留兼容；只需定位、建图和规划时使用 `--no-actuate`。已有本工作区雷达实例时先在其终端退出，再启动。手柄、急停和显式暂停始终优先。

```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --bridge-service install
bash run_codex.sh --backend lidar --attach ipc:///tmp/longan_codex_bridge.sock
```

持久桥为 systemd 用户服务 `longan-codex-bridge.service`。它只订阅与转发请求，不启动设备、不恢复运动；支持 `--bridge-service status|start|stop|uninstall`。异常退出自动恢复，查询仍用原 session/request_id，不能重发未知运动。

| 入口 | 用途 |
|---|---|
| `--backend lidar` | MCP，默认临时桥，连接退出后回收 |
| `--attach ipc:///tmp/longan_codex_bridge.sock` | MCP连接已有持久桥 |
| `--cli --session <任务名> <工具> '<JSON>'` | 单次调用，默认连接持久桥 |
| `--bridge-only` | 手工运行独立桥，不作为跨轮常驻方案 |
| `--cli --list-tools` | 当前完整参数表 |

`lidar/direct` 启动时选定，不自动切换、不并行占用输出。direct 仅用于已授权的既有直控流程。Codex 不使用旧 `run_harness.sh` 模型循环。

工具 Python 为3.10以上，ROS Foxy桥使用原Python3.8环境。启动器优先 `.venv-codex`，可用 `VLN_CODEX_PYTHON` 指定；`HIKING_ROS_PYTHON` 指定桥解释器。依赖见 `requirements-codex.txt`，MCP配置模板见 [config/codex.toml.example](config/codex.toml.example)。

开发测试使用 `tests/`。局部二维观测由ROG的`publishFusionGrid`投影：机体Z上下各0.5米高度带内，整列各高度均有known-free证据才标二维空闲，因此稀疏射线会留下未知；本次显示方式不改变该观测规则。修改说明不需重启设备；CLI下次调用加载新代码，MCP提示词重连后加载。桥代码更新需由操作员更新工具桥服务。
