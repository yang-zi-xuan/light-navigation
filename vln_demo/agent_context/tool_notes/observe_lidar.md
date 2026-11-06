observe_lidar只读map位姿、目标和进度；include_image=true返回view=fused自适应融合图。Codex原生入口用robot_observe直接接收TextContent和ImageContent，不经exec/CLI取路径再view_image，不用base64或猜路径代替图片。未挂载MCP时如实说明，不宣称已热挂载。

/esdf_map越亮表示距障碍越远，灰色未知；橙红色是/dynamic_obstacles当前障碍。融合视觉细节、雷达广域和远距离信息和手机导航做有依据的长距离规划。雷达可能受环境与硬件影响，近处可能有较大噪声；亮色或未显示障碍不证明可通行，仍遵守底层避障和停止约束。

图片只收紧外围纯色边缘，不插值缩放，保留非背景细节。geometry对应本帧图片；用原生u/v及observation_token交工具换算，不二次缩放或用旧帧、客户端显示像素。map +X向右、+Y向上；有依据的map x/y可选图外终点或中间点，像素必须在图内，执行以实际回执为准。

蓝色小空心圈（ROBOT）标同快照pose，细箭头表示有效yaw朝向，不固定在图中心，不绘黑底文字块。pose、robot_pixel、robot_marker分别提供位置、像素和标记状态。标记不是障碍，覆盖格不当空闲；无效位姿不猜点，图外位置不挪回图内。pose_stamp_ns独立于地图层时间，不表示同步。

两层须属同一地图会话；ESDF可复用，但保留真实年龄，障碍层须新鲜。fresh不代表同步；分别看source_ages_s，合成时间不代替源时间，source_age_s可能因旧底图而超过新鲜阈值。map_grid（/g1/navigation/local_grid）暂不可用，不回退旧图源或token。

模型图片与归档PNG字节一致，完整全图及变换另存。决策图连接同帧机器人起点与目标，旧图无ROBOT时用START；虚线仅示意意图，不是规划或已行走轨迹。JSON保留真实目标坐标和图外状态；图外用边缘箭头示方向，底图范围不变，不表示目标在边缘或图外已可通行。
