Codex导航模型取雷达图必须直接调用原生MCP robot_observe，例如robot_observe({"sources":["map_overview","phone"]})（原生工具示意，非shell命令）。同次结果包含TextContent与ImageContent，收到后直接看图决策；不走exec/CLI返回路径后再view_image，不打印base64或猜路径代替图片输入。CLI保留人工/调试用途；客户端未挂载MCP时如实说明并按项目配置连接，不能宣称已热挂载。

只读map位姿/目标/进度；include_image=true附overview或半径25米local图。底图为`/esdf_map`黑白灰距离场，历史与当前占据均黑色，蓝已走、黄规划、绿起点。浅色仅表示规划间隙，不表示实测已知空闲；未知与原有健康/新鲜度仍依据独立局部观测。显示发布时间不当观测时间，按显示/观测/历史各层年龄判断。未收到该话题时用黑白观测底图，来源与可用性看`source_grid_topic`、`display_grid_available`和`source_grid_available`。规划窗100×100米，局部50×50米、0.1米分辨率；图幅不等于规划覆盖，不逐段验收雷达规划。
