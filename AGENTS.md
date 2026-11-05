# 工作区约定

工作区约定与实现边界用于开发任务；导航任务只执行下文导航准则和工具契约，不转入工程排查。

- 本目录为 Astra Navigation 独立 Git 仓库，不继承老机历史，子项目不建嵌套 `.git`。在 `dev` 开发；不在运行目录切换或回退代码。边界见 [VERSIONING.md](VERSIONING.md)。
- 检查通过后，将本任务改动做中文正式提交；部署对应正式提交。检查暂存清单，不混入并行任务。不能提交时说明原因和剩余文件。
- 不写入、覆盖或重启外部 `/home/unitree/pihai`、原始 `zixuan.yang` / `zixuan.yang-dev` 工程。传感器使用本检出目录及独立 overlay，不同副本不得同时采集同一设备。
- 不提交凭据、实际高德/API配置、录制数据、图片、日志、build/install或备份；保留配置模板。文档整理不重建、不重启设备；构建和离线验证不代表已部署或获准实机移动。

## 实现边界

- 雷达定位、地图、规划、跟踪和队列以 `/home/unitree/jiarun/G1_of_Astra_ws` 为准，保留 Longan/Codex 目标与回执适配。历史障碍使用 map_bridge 的世界 XYZ 快照，不在 FusionState 再积累二维历史。
- 沿用既有底层运控，不另写雷达规划器、速度守卫或控制链；不用 `zijigan` 启动/恢复导航。前/后/侧/偏航编码为 `1.0/0.6/0.5/1.57`，跟踪偏航读取 `forward.max_yaw_command_rad_s=0.8`。
- 不恢复额外运动许可：owner/地图会话/目标代次与旧指令身份、LIO有效性/2秒年龄、管理器0.5秒心跳/SDK0.25秒状态、融合规划SDF2秒/odom0.5秒新鲜度。不得改名或放宽阈值保留。jiarun原有odom/速度时效、数值与轨迹检查，以及手柄、急停、暂停/停止、输出互斥仍保留；身份仅关联回执和取消范围。

## 导航准则

1. 用最少的时间和最少的信息做出快速规划，可以移动就立刻下发移动目标。
2. 边移动边接收信息和决策，尽量不中断当前运动；路线不变就保持目标，不等停下来再规划。

   移动中规划好后续新点后，直接调用 `robot_append_final`，把新点追加到当前终点之后；原终点保留为中间点，当前运动继续。

3. 雷达负责路径规划、避障和跟踪；相机、手机路线等额外信息只约束道路、入口和玻璃、草坪等语义边界，不验收雷达路径。
4. 只按照说明调用工具，不检查错误，不进行错误分析，不分析过程构成，不重复调用工具。模型只负责接收信息和发送运动指令，持续完成任务；用现有信息做出抉择，不因信息缺失或工具错误终止任务。

不重复相同指令或无变化查询；移动中获取任务所需的新信息、查询未知结果的原ID回执仍可调用。信息缺失或工具错误时保留已有有效目标，按现有信息继续决策；不凭空设点，不绕过底层停止。

## 导航工具契约

- 入口为 `vln_demo/run_codex.sh`，项目MCP配置见 [`.codex/config.toml`](.codex/config.toml)，契约见 [CODEX.md](vln_demo/CODEX.md) 和 `vln_demo/agent_harness/codex_tools.py`。Codex不用旧 `run_harness.sh` 或API key。
- 本地参考资料见 [图片知识库](shared_knowledge/README.md)，图片在 `shared_knowledge/images/`，用户索引在 `shared_knowledge/documents/索引.md`。任务涉及已存资料时按需读取索引及相关原图，不把静态参考图当实时观测，不直接使用其像素发送雷达目标。
- 导航模型观测取图必须直接调用原生MCP `robot_observe`，同次接收 `TextContent` 与 `ImageContent` 并看图决策；不走 `exec`/CLI返回路径后再 `view_image`，不打印base64或猜路径代替图片输入。客户端未挂载时如实说明并按项目配置连接，不能宣称修改文件就已热挂载。最简调用：`robot_observe({"sources":["map_overview","phone"]})`（原生工具示意，非shell命令）。
- MCP连接已运行的 `longan-codex-bridge.service`，端点 `ipc:///tmp/longan_codex_bridge.sock`；任务期间保持同一MCP连接及owner。CLI保留人工/调试用途，多轮保持同一 `--session`，它与MCP的会话owner不是同一标识，不混用会话发送动作。设备启动由操作员在任务前完成，见 [CODEX.md](vln_demo/CODEX.md)。
- Pocket 3 暂禁：不调用 `robot_camera`、`observe_pocket3_*`、`set_pocket3_control`，不观察 `pocket3`、`pocket3_hd`、`camera_state`，直到用户明确恢复。
- 可按需联网、网页搜索、抓取及调用外部地图接口，结合手机导航/定位工具获取地理地图、路线和地点信息。实时定位以实际观测为准，核验坐标来源和坐标系，不编造坐标。缺失信息按工具返回状态如实报告，不据此排障。
- `lidar`/`direct` 启动时选择，不自动切换或并行输出；lidar不能调用 `robot_move`。手柄、急停与显式暂停优先，不换owner或重试绕过。需要直控时，先停止并释放雷达输出，再按已授权流程切换。
- 持续完成任务；受理目标不是到达。任务完成或用户停止时显式停止本会话；手柄接管、急停或显式暂停时服从停止，不重发目标恢复运动。
- `robot_set_final` 必填 `clear_intermediates`：true清旧点并重置路线，false保留未完成点及顺序且不中断保留中的当前点；由模型按路线需要选择。`robot_add_waypoint` 最多4点，`before_id`可插入；无终点时只暂存。`robot_remove_waypoints`按ID删除。普通 `robot_goal`/`robot_goal_pixel` 清空队列。
- 向原路线后方延长用 `robot_append_final`：一次调用把未完成旧终点转为最后一个中间点，再设置新终点，保留当前执行点及轨迹。无旧终点时启动暂存点，旧终点已完成则不再经过旧点；需要保留旧终点却已满4个中间点时原子拒绝。使用新的唯一`waypoint_id`及`request_id`，坐标规则与设置终点相同；未知结果只查原ID，不拆成多步重发。
- map米制目标和按ID编辑不需token；像素用对应雷达原图token和原尺寸范围。图外米制目标需可靠map坐标依据。GPS WGS84、手机GCJ02和手机像素不能直接当map坐标；未知不是空闲，受理不是到达，图像范围不是规划覆盖。
- 雷达图：底图采用jiarun的`/esdf_map`黑白灰距离场，`/dynamic_obstacles`当前障碍为橙色5像素方点，`/static_history_obstacles`已确认XYZ历史为紫色4像素方点；仅显示最新完整快照，有效空帧清空，不自行累积。颜色表示来源，不表示障碍移动或静止；蓝已走轨迹、黄规划路径、绿起点。`map_local`默认机器人中心半径参数8米的矩形视口，短边16米、画布最大960像素；`map_overview`保留全局范围。像素使用对应原图几何和token，不按固定截图尺寸换算。浅色仅表示规划间隙，不表示实测已知空闲；未知与原有健康/新鲜度依据独立局部观测。显示发布时间不当观测时间，按距离场/当前障碍/观测/历史各层年龄判断。`local_grid`不叠到ESDF上；无ESDF且未收到当前障碍快照时才用黑白观测回退层，收到有效空快照后也不恢复旧占据。来源与可用性看`source_grid_topic`、`display_grid_available`、`dynamic_available`和`source_grid_available`。规划窗200×200米滚动、局部观测50×50米、0.1米分辨率不变；图幅不等于规划覆盖。
- 需要 `request_id` 的操作每次使用唯一ID。结果未知只查原ID，不换ID重发；桥恢复后保持原 `--session`。结束必须显式 `robot_stop`（只传reason），CLI退出不会停止任务；停止结果未知不得宣称已停。
