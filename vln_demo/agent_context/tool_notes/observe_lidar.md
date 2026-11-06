Codex导航模型取雷达图必须直接调用原生MCP robot_observe，例如robot_observe({"sources":["map_fused","phone"]})（原生工具示意，非shell命令）。同次结果包含TextContent与ImageContent，收到后直接看图决策；不走exec/CLI返回路径后再view_image，不打印base64或猜路径代替图片输入。CLI保留人工/调试用途；客户端未挂载MCP时如实说明并按项目配置连接，不能宣称已热挂载。

只读map位姿/目标/进度；include_image=true返回view=fused的完整融合图。map_fused 将 `/esdf_map` 的完整二维距离场与 `/dynamic_obstacles` 的当前障碍投影合成为 RGB 图片：底图越亮表示距障碍越远，ESDF 编码 1 对应距离至少 1 米、91 对应 0 米，-1 为未知灰色；橙红色为当前障碍投影。它不是占据概率图，亮色不证明经过观测或语义上可通行，仍须结合相机约束道路、草坪和玻璃等边界。完整保留 ESDF 的尺寸、分辨率和范围（当前约 150×150 米），一格对应一个像素，不裁剪、不拼历史；以本次元数据为准。图像 +X 向右、+Y 向上，机器人位姿和像素位置见 pose、robot_pixel；像素按同一帧几何和 token 换算。两层须在同一地图会话内；分别报告源时间戳、年龄及时间差，ESDF 按变化发布，允许复用该会话内的静态底图并明确其年龄，障碍层必须新鲜；合成时间不能代替源时间。fresh 表示导航状态和障碍层有效，不代表两层同步采样；synchronized=false，source_age_s 保留较老层的真实年龄，可能大于新鲜度阈值。map_grid（`/g1/navigation/local_grid`）暂不可用，不得作为回退图源，旧 grid 图片 token 不可用于选点。

读图和决策归档使用实际读到的同一帧完整融合原图；决策记录只在该帧叠加本次目标，不另取图片。图幅不等于规划覆盖，不逐段验收雷达规划。
