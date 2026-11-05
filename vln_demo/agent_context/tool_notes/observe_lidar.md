Codex导航模型取雷达图必须直接调用原生MCP robot_observe，例如robot_observe({"sources":["map_overview","phone"]})（原生工具示意，非shell命令）。同次结果包含TextContent与ImageContent，收到后直接看图决策；不走exec/CLI返回路径后再view_image，不打印base64或猜路径代替图片输入。CLI保留人工/调试用途；客户端未挂载MCP时如实说明并按项目配置连接，不能宣称已热挂载。

只读map位姿/目标/进度；include_image=true附overview或local图。`map_local`默认机器人中心半径参数8米的矩形视口，短边16米、画布最大960像素；`map_overview`保留全局范围。像素使用对应原图几何和token，不按固定截图尺寸换算。

底图采用jiarun的`/esdf_map`黑白灰距离场，`/dynamic_obstacles`当前障碍为橙色5像素方点，`/static_history_obstacles`已确认XYZ历史为紫色4像素方点；仅显示最新完整快照，有效空帧清空，不自行累积。颜色表示来源，不表示障碍移动或静止；蓝已走轨迹、黄规划路径、绿起点。浅色仅表示规划间隙，不表示实测已知空闲；未知与原有健康/新鲜度依据独立局部观测。显示发布时间不当观测时间，按距离场/当前障碍/观测/历史各层年龄判断。`local_grid`不叠到ESDF上；无ESDF且未收到当前障碍快照时才用黑白观测回退层，收到有效空快照后也不恢复旧占据。来源与可用性看`source_grid_topic`、`display_grid_available`、`dynamic_available`和`source_grid_available`。规划窗200×200米滚动、局部观测50×50米、0.1米分辨率不变；图幅不等于规划覆盖。不逐段验收雷达规划。
