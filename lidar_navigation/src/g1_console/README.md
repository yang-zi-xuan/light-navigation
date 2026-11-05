# g1_console

G1 的雷达定位、二维地图、规划与 MPC 输出网页调试工具，使用 ROS 2 Foxy。页面显示真实 ROS 数据，可选发布导航目标。本包不含机器人控制、动作调用或 Unitree SDK 会话。

二维地图中的 `/Odometry_to_base_link` 图层在航向箭头上叠加机体XYZ坐标轴，红色X、绿色Y、蓝色Z跟随消息完整姿态。两者共用原有里程计订阅，图层隐藏时一并隐藏，不增加点云传输。

## 启动与访问

加载 Foxy 和 G1 工作区后启动观察模式：

```bash
ros2 launch g1_console console.launch.py
```

启用规划目标调试：

```bash
ros2 launch g1_console console.launch.py enable_goals:=true
```

网关默认仅监听 `127.0.0.1:8875`。通过项目 SSH 转发，将本机 `8875` 转发到 G1 的 `127.0.0.1:8875`，浏览器访问 `http://127.0.0.1:8875`。端口与 BPX 的 `8765` 分开。前端开发服务器使用 `5175`，占用时直接报错。关闭网页或 SSH 转发不会停止独立启动的 ROS 生产节点。

`python_executable` 指定具备 rclpy、aiohttp 和 PyYAML 的 Python 3.8；也可用 `G1_CONSOLE_PYTHON` 设置。Foxy 依赖固定于 `requirements-foxy.txt`，ROS 类型与 PyYAML 来自目标机 ROS 环境。前端只在开发机构建，目标机部署 `web/dist`。

## 输入、显示和目标

| 视图 | frame | 默认输入 |
| --- | --- | --- |
| 原始雷达 | livox_frame | /g1/lidar/points，时间桥映射后的标准 PointCloud2 |
| 处理后点云 | map | /cloud_registered、/g1/odometry/gravity_aligned、/Odometry_to_base_link、/tf |
| 实时二维地图 | map | /esdf_map 距离场栅格、/dynamic_obstacles 当前障碍投影、/static_history_obstacles 历史占据、JPS 路线、MINCO 轨迹、前向控制状态及机体朝向 |

时间桥的原始来源为 `/utlidar/cloud_livox_mid360`。网页不改变点坐标、TF 或地图占据编码。`g1_base_link` 表示按当前安装假设建立的 G1 机体参考，界面据此命名位姿和坐标轴。水平地面约束由定位实现，网页的网格与测量平面采用当前视图 `z=0`，不能视作额外地面标定。

重力固定里程计默认开启，输入 `/g1/odometry/gravity_aligned`，显示 `g1_world_base` 的移动XYZ和固定坐标轴。雷达实际位姿可按需开启，保留真实roll、pitch、yaw。两路位置使用同一雷达参考点；固定朝向图层不改变点云或实际雷达TF。

本地 observe.yaml 默认关闭目标入口。launch 的 `enable_goals:=true` 显式开启；默认 false 通过 `--disable-goals` 覆盖 profile，保证只读。托管入口随 `--no-actuate` 关闭网页目标和队列写操作，`--actuate` 才开启。Console 不创建 SDK 运动桥。固定 HTTP 入口发布 `geometry_msgs/msg/PoseStamped` 到 `/g1/goal_pose`，frame 为 `map`。位置单位 m，yaw 单位 rad。SE2 规划器生成前进位置与朝向路径，抵达位置阈值后使用目标 yaw 对齐。坐标必须有限且位于配置范围内；相同页面和 `request_id` 重复请求只返回原发布回执。HTTP 202 表示目标已经发布，`navigation_result=not_evaluated` 表示未判断到达。

导航页显示旧规划器发布的 `/esdf_map`、JPS 搜索路线、MINCO 优化轨迹，以及前向控制器的 `/g1/controller/reference_path`、`/g1/controller/status` 和轨迹 Marker。状态面板显示优化轨迹最近接收时间及控制器状态或停止原因。旧规划器没有发布状态话题，因此网页不推断规划成功或失败。相对目标转换回执继续显示。短点击选点或手动创建草稿后，需要编辑或确认目标朝向才可发布。

ROS 生产节点独立运行，缺数据、缺 TF、旧数据和转换失败分别显示。点云保留各帧的消息时间与 TF，原始和配准点云默认持续显示最后有效帧。超过10 s未更新时标记数据旧；真实源年龄继续单独显示，不阻断画面。其他图层的显示寿命由浏览器首次接收时刻计算。曲线页通过只读 Topic 订阅检查 IMU、里程计和 MPC 数值字段。

## 按需传输与带宽

页面默认打开二维地图。三个视图共用一个 WebSocket，切换视图只更新 `display_layers` 需求。隐藏图层、离开工作台或将浏览器标签页放到后台时停止相应显示数据；曲线仅在前台曲线页订阅，暂停或隐藏曲线时释放对应话题。ROS 生产节点继续独立运行。

全网关显示编码包共享 `budgets.cloud_stream_bytes_per_second`，默认 8 MiB/s。多个可见客户端按二维地图、处理后点云、原始点云的 8:3:1 权重分配，单独显示一个视图时可使用全部配额；隐藏客户端立即归还配额。点云仍受 ACK 反馈、自适应抽样与 0.2 s 过期窗口约束。调度频率不代表传感器采样频率。

二维视图保留栅格、实时障碍投影、路线、轨迹、位姿及状态。二维点云仅包含 map_bridge 的 `/dynamic_obstacles` 和 `/static_history_obstacles`。当前障碍，默认使用橙红色 5 px 显示当前投影障碍格，只保留最新快照，空观测清除旧点，固定 z=0.2 m 为调试显示高度。历史占据默认使用紫色4 px显示活动窗口内的最新快照，reliable、transient_local订阅支持按需恢复。关闭任一层会释放对应显示订阅。扩展点云、原始和配准二维点云、静态点云、未知体素、SE2 预测等入口从当前 profile 删除。较大地图采用无损 zlib 传输，保持原始栅格值、分辨率、原点与 ROS 时间。默认导航地图为当前位置附近 100 m 工作窗口，600 m 空白图为关闭滚动机制后的备用配置，详见 [地图与传输调整](../../docs/G1_MAP_CONSOLE_TUNING_20261103.md)。

## 配置和来源

[DESIGN.md](DESIGN.md) 记录本次范围和接口；[PARAMETERS.md](PARAMETERS.md) 与 `config/observe.yaml` 说明参数。包从 BPX 控制台迁移，保留点云传输、显示预算、地图与 Three.js 渲染规则。`test/reference/SOURCES.json` 记录显示参考快照的 SHA256。BPX 原目录保持只读。

## 验证

在已加载 ROS 环境的本包目录运行：

```bash
python3 -m pytest test --ignore=test/test_console_launch.py -q
```

`test/test_console_launch.py` 需要先构建安装 g1_console，覆盖实际 launch、静态资源、无效参数、端口冲突和退出清理。隔离测试使用 `ROS_DOMAIN_ID=227 ROS_LOCALHOST_ONLY=1`。前端在 `web` 下执行 `npm test`、`npm run build` 和 `npm run format:check`。`test/browser_real.py` 对正在运行的网关验证三个视图、无数据状态和窄屏；`--require-live` 仅在真实生产者已运行时使用。

本机 Jazzy 检查只能证明本机兼容和显示行为，目标机 Foxy 启动与真实数据证据由部署记录单独提供。
