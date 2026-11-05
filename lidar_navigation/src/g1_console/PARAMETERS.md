# 包安装配置说明

`setup.cfg` 采用 setuptools 配置语法。行尾 `#` 文本会成为配置字符串的一部分，因此两项路径使用独立行注释。

| 文件与字段 | 含义 |
| --- | --- |
| `setup.cfg [develop].script_dir` | develop 模式下 ROS 入口脚本安装目录，保留 `$base/lib/g1_console`。 |
| `setup.cfg [install].install_scripts` | 正式安装时使用的 ROS 入口脚本目录，值与开发模式一致。 |

控制台运行 profile 的每项 YAML 参数在 `config/observe.yaml` 行尾说明；Web 工程严格 JSON 参数见 [web/PARAMETERS.md](web/PARAMETERS.md)。views 指定三个独立主选项及固定坐标系，layers.view 指定归属，style 为默认浏览器样式。

显示和点云保留机制复用 BPX 控制台，G1 输入、坐标约束和范围见 [DESIGN.md](DESIGN.md)。profile_id 为 g1-sensors-rviz-v1，浏览器偏好独立于 BPX。下面的参数只作用于浏览器显示。

| 参数路径 | 含义、单位与适用条件 |
| --- | --- |
| views[].scene.background | 场景背景的十六进制 RGB，按各自 RViz Global Options 设置。 |
| views[].scene.grid.visible | 是否显示本视图的 Grid。 |
| views[].scene.grid.color、alpha | 网格 RGB 与0至1的不透明度。 |
| views[].scene.grid.cell_size_m、cell_count | XY网格单元边长及每方向单元数；单位分别为m与个。原配置Grid的Lines使用单像素线。 |
| views[].scene.axes | 固定坐标轴声明数组。空数组不绘制额外原点轴。 |
| views[].scene.axes[].frame、length_m、radius_m | 坐标系、轴长m及RViz Radius属性值。官方Axes把该属性传入圆柱横向scale，实际圆柱半径为属性值的一半。 |
| layers[].default_visible | 默认显隐，只接受布尔值；额外数据入口默认false。 |
| layers[].encoding | OccupancyGrid调色声明；参考导航使用map，原始栅格值保持不变。 |
| layers[].style.colorBy、color | flat、height、intensity分别对应固定色、Z轴、强度；color为十六进制RGB。 |
| layers[].style.color_transformer | rviz采用官方颜色范围、rainbow及缺字段行为，避免套用网页自定色带。 |
| layers[].style.channel_name | Intensity读取的原字段名；原雷达强度使用intensity别名，AxisColor的高度使用z。 |
| layers[].style.auto_bounds | true逐帧按有效字段自动计算范围；false使用手动范围。 |
| layers[].style.rainbow、invert_rainbow | Intensity是否使用RViz rainbow及是否反转；AxisColor按官方Z轴色带处理。 |
| layers[].style.min_color、max_color | Intensity关闭rainbow时使用的低值与高值RGB。 |
| layers[].style.intensity_min、intensity_max | 关闭自动范围后的强度范围；单位沿用消息字段，不能当作m。 |
| layers[].style.height_min_m、height_max_m | 关闭AxisColor自动范围后的Z轴范围，单位m。 |
| layers[].style.size_mode、size、size_pixels | meters 对应相机朝向的 Flat Squares，以 size 指定边长 m；pixels 对应 Points，以 size_pixels 指定实际像素边长。RViz 样式在 DPR 2 下仍保持配置的像素数。 |
| layers[].style.alpha | 图层不透明度，0至1。Marker仍使用消息自身颜色和透明度。 |
| layers[].style.decay_seconds | 点云显示保留时长s，从浏览器首次收到该源样本的单调时刻开始；0仅保留最新快照。重连重发、重复消费和样式修改不刷新起点，无新数据时正常过期。真实age_seconds继续用于链路与数据新鲜度。 |
| layers[].style.max_history_points、max_history_frames | 点云历史总点数及帧数上限，超预算移除最旧帧。 |
| layers[].style.pose_shape | Odometry姿态几何，axes或arrow。 |
| layers[].style.axes_length、axes_radius | Odometry或TF的轴长m及RViz Radius属性值；官方圆柱实际半径是属性值的一半。TF Marker Scale1的默认值为0.2与0.02，机身Odometry为1与0.1。 |
| layers[].style.shaft_length、shaft_radius、head_length、head_radius | Arrow几何的RViz属性值，单位m。两个radius属性按官方Arrow::set传入直径，实际物理半径为属性值的一半。 |
| layers[].style.covariance_visible | 按原pose.covariance绘制位姿协方差；参考两个Odometry均开启。 |
| layers[].style.covariance_position_color、covariance_position_alpha、covariance_position_scale | 位置协方差椭球颜色、不透明度0至1及标准差倍数；参考值#cc33cc、0.3、1。 |
| layers[].style.covariance_orientation_color、covariance_orientation_alpha、covariance_orientation_scale | 姿态协方差使用Unique颜色模式，参考颜色#ffff7f、不透明度0.5、标准差倍数1。 |
| layers[].style.covariance_orientation_offset、covariance_orientation_frame | 姿态误差图形的偏移m及方向参考local或fixed；参考值1与local。 |
| layers[].style.position_tolerance、angle_tolerance | Odometry新增姿态的位移与角度阈值，单位m与rad。 |
| layers[].style.trail | 网页额外累计轨迹预算；参考Odometry Keep1与Path BufferLength1使用0。 |
| layers[].style.width | Path保存的Line Width，单位m；参考Path使用Lines，实际显示为单像素，不能强行套成Billboards。 |
| layers[].style.tf_display_mode | tf或axes，默认tf。tf使用RViz TF Display的名称、箭头、Marker Scale与年龄淡出；axes只绘制独立坐标轴，变换查询成功显示、失败隐藏，没有年龄淡出。 |
| layers[].style.tf_frames、labels、tf_arrows | TF允许显示的帧名、tf模式是否显示名称及实际父子箭头。仅对实际变换绘制，缺变换不构造原点姿态；axes模式不显示名称和父子箭头。 |
| layers[].style.tf_axes、tf_marker_scale | tf模式是否绘制坐标轴及RViz Marker Scale。默认比例1时轴长0.2m、横向尺寸0.02m；axes模式使用显式axes_length与axes_radius，忽略这两项TF属性。 |
| layers[].style.tf_timeout_seconds | tf模式的动态链显示期限，单位s，参考值15。按fixed frame到目标帧整条链的真实时间计算年龄，静态子帧继承动态祖先年龄；全静态链与axes模式没有动态期限。 |

scene.grid.cell_count 接受 1 至 1000 的整数，scene.axes 最多 8 项且只接受所属 fixed_frame；动态坐标轴使用 TF 图层。tf_frames 最多 128 个非空、不重复的帧名。参数错误在 profile 加载时报告字段路径。

layers[].durability支持transient_local，网关对GCOPTER Marker保留该语义。volatile显示点云QoS为BestEffort、depth=1，transient_local图层为Reliable、depth=1；profile没有未被消费的reliability或depth字段。图层数受budgets.max_layers=40限制。

二维地图显示 `/dynamic_obstacles` 当前投影障碍点云，默认可见，颜色 `#e65100`，尺寸 5 px，`decay_seconds=0` 与 `max_history_frames=1` 保留最新快照，空观测清除旧点。map_bridge 固定 z=0.2 m 为显示高度，保留消息源时间。该层可单独关闭并释放带宽，按所属 map 视图共享权重 8。原始、配准及预测点云不加入二维地图。

`budgets.cloud_stream_bytes_per_second` 当前表示全网关显示编码包共享预算，默认8388608 B/s。活跃客户端按map、processed、raw的8:3:1分配，隐藏时归还份额。`max_cloud_batch_bytes=65536` 限制单批点数据，`max_pending_cloud_frames=2` 和 `max_stream_cloud_frames=2` 限制点云积压，`max_cloud_queue_seconds=0.2` 限制旧帧等待。`display_hz=60` 为调度上限，连接状态每秒发送一次。实际新帧频率受ROS输入和链路限制。

`max_map_cells=36000000` 兼容600m备用地图，默认100m滚动地图为1000000格。65536格以上的OccupancyGrid采用无损zlib压缩；压缩后的完整信封仍须满足 `max_message_bytes`，超限明确报告显示错误。该限额不改变导航地图。

点云显示寿命从浏览器首次收到该源样本时开始。received_at、age_seconds、消息时间和TF保持真实值；同源样本的首次接收记录受有界缓存约束，已过期样本不能因重发重新获得完整寿命。stale_seconds及链路年龄继续表示真实数据状态，显示仍可见不表示数据仍新鲜。

`ros2 launch g1_console console.launch.py` 仅启动 Web 网关，参数如下：

| 参数 | 含义与默认值 |
| --- | --- |
| domain_id | 与生产者相同的 ROS domain，继承 ROS_DOMAIN_ID 或 0，整数 0 至 232。 |
| port | 127.0.0.1 的 HTTP 端口，默认 8875，整数 1024 至 65535。 |
| python_executable | 含 rclpy、aiohttp、PyYAML 的解释器，优先 G1_CONSOLE_PYTHON，否则当前 PATH 中的 python3。 |
| profile | 默认 ament share 下 config/observe.yaml，只读显示和有限接口配置。 |
| web_root | 默认 ament share 下 index.html 实际所在目录，兼容符号链接安装；必须包含构建页面和 assets。 |

| enable_goals | 默认 false；true 开启固定 /g1/goal_pose 目标发布，仅连接规划/MPC，不连接机身执行器。 |

`static_history_obstacles`图层订阅`/static_history_obstacles`，默认可见，固定紫色`#6a1b9a`、4 px，与当前障碍区分。`durability=transient_local`在现有网关中建立reliable、depth1订阅，重新显示可获取完整快照。只显示最新一帧，不累积网页历史，不设静态占据过期阈值。它与当前障碍均共享map权重8，独立隐藏可释放订阅。
