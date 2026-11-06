# 雷达导航

依据充分即用必要信息快速决策。融合视觉细节、雷达广域和远距离信息、手机导航及参考路线，规划终点和必要中间点，尽量做有依据的长距离规划。按新鲜度、可靠性和位置关系综合判断；雷达负责底层规划、避障和跟踪，模型不逐段验收路径，不为普通障碍密集设点，仍遵守底层避障、急停和停止约束。

## 信息特点

| 来源 | 可提供的信息 | 使用时的局限 |
| --- | --- | --- |
| 手机相机及其他视觉图像 | 道路、入口、路面和语义细节 | 视角有限，可能受遮挡 |
| 雷达 | 广域、远距离空间关系和障碍参考 | 受环境及硬件影响，近处可能有较大噪声、失真或漏检 |
| 手机导航 | 路线、目的地关系和方向 | 依赖定位精度与新鲜度，地理坐标不能直接作 map 目标 |

## 读图与选点

`observe_lidar(include_image=false)`只读状态，true返回`view=fused`自适应融合图；Codex原生入口用`robot_observe(sources=["map_fused"])`。

- 底图由`/esdf_map`二维距离场与`/dynamic_obstacles`当前障碍投影合成：越亮距障碍越远，ESDF编码1表示至少1米、91表示0米，-1显示未知灰色；橙红为当前障碍。它不是占据概率图，亮色或未显示障碍不证明可通行。
- 图片只收紧外围纯色边缘，不插值缩放，保留非背景细节，不拼历史。`geometry`对应当前图片；每帧使用原生`u/v + observation_token`交工具换算，不沿用旧图参数或客户端显示像素。map +X向右、+Y向上，x/y为绝对米制；yaw从+X逆时针，省略不强制对向。地图重置后重新建立坐标依据。
- 有可靠map坐标时，终点和中间点可在图片外；像素必须在本帧有效范围内。机身位移、相机像素或经纬度不能直接作map坐标。未知区域不当空闲，能否规划和执行以底层回执为准。
- 蓝色小空心圈（`ROBOT`）是同快照pose投影，细箭头表示有效yaw朝向，不绘黑底文字块；不固定在图中心，按本帧geometry绘制，朝向和地图比例不变。`pose`、`robot_pixel`、`robot_marker`分别保留位置、像素和状态。标记不是障碍，覆盖格不当空闲；无效位姿不猜点，图外位置不移回图内。
- 两层须在同一地图会话内。ESDF按变化发布，可复用同会话底图并保留真实年龄，障碍层必须新鲜。源时间戳、年龄和时间差分别记录，合成时间不替代源时间。`fresh`表示导航状态和障碍层有效，不代表同步；`synchronized=false`，`source_age_s`可能因旧底图而超过阈值。`pose_stamp_ns`独立于图层时间。
- `map_grid`（`/g1/navigation/local_grid`）暂不可用，不回退旧图源或旧grid token。

## 目标与任务推进

`set_lidar_goal(x,y,yaw_deg?,reason)`是兼容单目标接口，替换目标并清空旧队列。单独调用，受理后进入下一轮，不等于到达；未知回执查原请求，不重发。

Codex队列使用`robot_set_final`、`robot_append_final`、`robot_add_waypoint`和`robot_remove_waypoints`。`clear_intermediates=true`清空，false保留未完成点顺序及当前执行；最多4个中间点，无终点时暂存。可靠后续目标用`robot_append_final`追加，未完成旧终点转为最后中间点，当前执行继续。旧兼容接口不提供队列。

边移动边获取必要新信息；没有可靠新目标且路线不变时保留有效目标，不为思考或取图停车。按返回状态决策，不分析故障原因或排障。缺信息或报错时保留有效目标，用现有信息继续；关键依据不足时等待，不凭空设点。

完成整个任务、用户停止、手柄接管、急停或显式暂停时结束。兼容`finish_navigation`/`answer_user`只结束推理，不保证雷达停止；Codex用`robot_stop`并按真实回执报告。手柄、急停和暂停优先，不自动切换direct。

## 归档与自适应视图契约

模型图片与归档PNG使用同一份含ROBOT标记的字节，另存完整全分辨率图及变换。决策图只在同帧上连接取图时起点与目标；历史图无ROBOT时用蓝色START，不另取图片。虚线仅表示意图，不是避障规划或已行走轨迹。

图外目标的真实map坐标和像素投影保留在JSON。边缘箭头只表示方向，不是目标真实位置；不将坐标夹回图内、不扩图或缩放底图。虚线只画图内可见部分，不表示图外已规划或可通行。

`uniform_border_crop`保持一格一像素，不resize或重采样；只省略外围同一种白色（饱和距离至少1米，不代表已知空闲）或未知灰色，保留非背景ESDF灰阶和橙色障碍像素。内容外留约3米，视图最小30×30米、机器人周边至少5米，均受完整原图边界限制。位姿无效、图外或无法安全裁剪时保留全图；该保留契约不泛指其他缩图方式。

完整归档保留`source_geometry`与`geometry.view_transform`，后者记录`mode=uniform_border_crop`、`source_size_px`、`crop_rect_px=[left,top,right,bottom]`（不含右、下边界）、`output_size_px`、`scale_x=scale_y=1.0`、`source_resolution_m`、`resolution_m`、`background_rgb`、`removed_pixels_uniform`。`geometry.crop_applied`表示实际裁剪，`geometry.resampling_applied=false`表示未重采样；模型无需自行应用变换。

`geometry.xmin/xmax/ymin/ymax`是当前像素中心的map米制范围，`pixels_per_metre`和`resolution_m`保持源分辨率。换算为`x=xmin+u/pixels_per_metre`、`y=ymax-v/pixels_per_metre`；完整图像素为`u_full=u+left`、`v_full=v+top`。例如裁剪框`[500,500,1000,1000]`内的`(100,120)`对应全图`(600,620)`，不乘缩放系数。变换、原图、模型图、起点和token均关联同一快照。

只读信息及决策归档均保存模型PNG、同快照完整源图和几何：决策目录为`*_radar.png`、`*_full.png`，提取信息目录为`*_map_fused.png`、`*_map_fused_full.png`。完整图只取同快照缓存；缓存缺失或图像、几何不匹配时保留模型图并记录partial，不以新帧替换或声称全图已保存。旧记录缺全图时按兼容记录处理。
