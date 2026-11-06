Codex导航模型取雷达图必须直接调用原生MCP robot_observe，例如robot_observe({"sources":["map_fused","phone"]})（原生工具示意，非shell命令）。同次结果包含TextContent与ImageContent，收到后直接看图决策；不走exec/CLI返回路径后再view_image，不打印base64或猜路径代替图片输入。CLI保留人工/调试用途；客户端未挂载MCP时如实说明并按项目配置连接，不能宣称已热挂载。

只读map位姿/目标/进度；include_image=true返回view=fused自适应融合图：/esdf_map距离场越亮距障碍越远，橙红色是/dynamic_obstacles当前障碍，未知格用灰色显示。雷达扫描可能受环境、硬件影响；选点以视觉为主，由相机确认道路、入口和可通行性，亮色或缺少障碍不能证明可通行，仍遵守底层避障和停止约束。

图片自动收紧外围纯色边缘，不插值缩放，保留非背景地图细节。geometry就是当前图片的坐标依据；用本帧原生u/v与observation_token，由工具换算，不自行二次缩放或用客户端显示像素；每帧读取当前geometry，不沿用旧图参数。+X向右、+Y向上。

图片已标蓝色ROBOT及有效yaw朝向箭头，来自同快照pose，不固定在图中心。pose/robot_pixel/robot_marker保留位置、像素与标记状态。标记不是障碍，覆盖格不当空闲；位姿无效不猜点，图外位置不挪到中心。pose_stamp_ns与地图层时间独立，不代表同步。

地图两层须在同一会话；ESDF可复用但保留真实年龄，障碍层须新鲜。fresh不代表同步，合成时间不能代替源时间，source_age_s可能因静态底图较老而超过新鲜阈值。map_grid（/g1/navigation/local_grid）暂不可用，不回退旧图源或token。

模型读图和归档PNG字节一致，完整全图与变换另存；决策图连同帧起点到本次目标，历史图无ROBOT时用START。虚线只是意图方向，不是规划或已行走轨迹。图幅不等于规划覆盖，不逐段验收雷达规划。
