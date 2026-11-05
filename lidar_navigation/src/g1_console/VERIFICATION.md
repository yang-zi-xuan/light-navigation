# G1 网页迁移验证

## 2026-11-03实时障碍投影恢复

根据最新显示需求，二维地图恢复 `/dynamic_obstacles` 当前障碍点云层，默认橙红色 5 px，并追加 `/static_history_obstacles` 历史占据层，默认紫色 4 px，两层仅保留各自最新完整快照。`map_bridge/src/bridge_node.cpp` 的 `pubTestPcd` 输出 map 系投影格中心，z 固定为 0.2 m，使用 `obstacle_source_stamp_` 并发布空帧。参数修改前已读取远端 jiarun 的 observe.yaml，确认与本地逐字节相同，原文件与比较记录保存在工作区 `.migration_backups/2026-11-03-console-dynamic-obstacles`。

本机配置23项检查及前端112项测试、TypeScript、Vite、Prettier通过。历史层追加后，定向需求与空帧15项前端测试、TypeScript和Vite通过。Chrome离线输入实际渲染600x600压缩栅格、324个当前障碍及324个历史占据点；隐藏两层释放对应需求并保留ESDF，当前障碍空帧清除旧点，恢复后重新显示。三视图共用WS、后台和设置页释放、曲线失败重试及跨会话处理通过，未捕获JS和场景错误为空。桌面与390px截图已目视核查，橙红当前障碍、紫色历史占据与灰度ESDF可区分，无横向溢出。[浏览器结果](../../docs/verification/2026-11-03/console_dynamic_obstacles/browser_demand_result.json)及相邻PNG保存证据。

该恢复仅修改profile及相关文档与测试，生产前端JS、后端协议、8:3:1权重和按需订阅实现保持原版本。目标机Foxy及真实障碍消息验证由统一部署另行记录。本子任务没有启动或停止远端进程，没有发布导航目标。

## 2026-11-03按需传输验收

该阶段版本已部署G1的jiarun工作区。目标机Foxy四包构建通过，安装后端107项pytest通过；本机前端110项测试、TypeScript、Vite和格式检查通过。默认100m、0.1m分辨率的百万格地图完成实流渲染，使用无损zlib-int8-base64，该阶段二维地图不包含点云与预测入口；实时障碍点云由上面的最新需求恢复。

三临时客户端检查通过8:3:1预算分配，隐藏地图后处理后点云和原始点云按3:1分配，仅处理后可见时获得全部8MiB/s预算。三个视图共用一个WebSocket；隐藏点云、受控document.hidden事件和设置页均停止对应显示包。桌面和390px窄屏通过实际显示与目视检查，无JavaScript、console或场景错误。

末帧网关接收到发送年龄为地图19.84ms、处理后点云1.97ms、原始点云2.07ms，属于单帧网关观察，不是完整显示延迟分位数。headless SwiftShader为9至12FPS，未取得真实GPU浏览器稳定帧率或改动前console对照。实流证据及频率定义见 [measurement_notes.md](../../docs/verification/2026-11-03/console_bandwidth/live/measurement_notes.md)。最终部署、内存与定位观察见 [地图及console调整](../../docs/G1_MAP_CONSOLE_TUNING_20261103.md)。

所有测试客户端与目标机测试进程已停止。本次未提交导航目标，未启动控制器或SDK。

## 2026-10-29阶段验证

日期为2026-10-29。以下分别记录本机隔离检查与通过无线SSH转发访问G1的浏览器观察。目标机定位数值、构建与完整链路结果见工作区部署记录。

| 检查 | 结果 |
| --- | --- |
| 后端 pytest，隔离 domain227 | 93通过，含标准PointCloud2、TF、Marker、曲线、HTTP目标去重/令牌/关闭开关及无机身写入口 |
| 前端 Vitest | 14个测试文件、96项通过 |
| TypeScript与Vite构建 | 通过，生成web/dist；单包JS约919kB，gzip约255kB，保留打包体积提示 |
| Prettier | 检查通过 |
| colcon g1_console | 本机独立构建安装通过 |
| 实际ros2 launch | 5项通过，包含静态资源、端口冲突、无效参数、子进程异常和退出清理 |
| 浏览器观察模式 | 三个视图、图层隔离、样式、TF/话题/曲线/设置入口通过，390px窄屏无横向溢出，无未捕获JS错误 |
| 浏览器目标模式 | 隔离domain224发布 /g1/goal_pose，map，x=1.2m，y=-0.4m，HTTP202；不判断到达 |
| Python3.8语法 | Python AST feature_version3.8解析通过；不等于目标机依赖运行通过 |

浏览器证据保存在 [观察结果](test/artifacts/browser-observe/browser-real-results.json) 和 [目标回执](test/artifacts/browser-goal/result.json)，相邻PNG为桌面、窄屏和目标页截图。该本机运行没有传感器生产者，空数据状态符合实际情况。

针对Foxy移除了Path.is_relative_to和aiohttp.RequestKey依赖，直接模块启动按index.html真实路径解析静态根目录。前端和Python显示层保留真实源时间与逐帧TF，原始与配准点云默认保留最后有效帧。静态路径修复后已通过实际浏览器HTTP/静态资源验证。

机身控制、动作调用、执行器、导航到达判定、真实无线链路质量和现场地面误差均不在本子任务的验证结果内。

## 本次网页适配复验

固定朝向图层与显示文案调整后，WSL Jazzy隔离domain227的后端93项检查通过，其中配置检查29项。TypeScript和Vite构建通过，Prettier通过。aiohttp保留一条RequestKey建议警告，字符串Request key用于Foxy兼容。

新增默认显示层`gravity_odom`订阅`/g1/odometry/gravity_aligned`，实际姿态层保留`/Odometry_to_base_link`并默认关闭。固定参考frame采用`g1_world_base`。原始点云默认3 px，参考平面明确标记为当前frame的z=0。

## G1实流浏览器观察

通过本机`http://127.0.0.1:8875`的SSH转发，使用Codex内置浏览器读取目标机服务。首轮实际观察到原始点云11915点，配准点云1649点，雷达参考位姿1项，TF3项；场景错误集合为空，浏览器日志没有error或warn。点数是所选时刻的显示抽样数，不代表传感器总点数。

原始点云切换到3 px后空间轮廓可辨认；配准点云适配视图后可见青色空间轮廓。TF树显示`map -> g1_lidar_base -> g1_lio_imu -> livox_frame`，动态边约10 Hz。390 px视口实际scrollWidth为375 px，无横向溢出。以上浏览器截图已在本次工具记录中检查，未将其复制成独立文件。

ROGMap组件链接和Foxy参数加载修复后，最终实流页面加载`index-9xutIMLi.js`。原始点云、配准点云、重力固定里程计与TF持续更新。所选时刻处理后视图显示配准点云1319点、重力固定里程计1项、TF4项，场景错误集合为空。TF树同时显示`map -> g1_world_base`和实际雷达链，两条动态边约10.1 Hz，所选时刻年龄0.11 s。

二维地图采用正交相机，实际收到160000格ESDF、3034点动态障碍和1项固定坐标轴。障碍轮廓和距离场可见，场景错误集合为空。浏览器error和warn日志为空。静态障碍与先验空闲图层没有数据，当前使用空先验图和实时占据构建。

通过网页输入并发布`map`坐标中的目标`x=1.0 m, y=-1.0 m, yaw=0`。页面显示目标已发布，按钮禁用，并收到`/visualizer/spheres`的2个起终点标记。远端`g1_all_functional_20261029.log`记录ROS时间`1793256421.171874116`的规划失败：`Start endpoint optimization failed: reason=no_safe_point_within_distance, clearance=0.180, expanded=1`。因此此次真实场景目标没有生成搜索路线、优化轨迹或MPC预测；网页发布和标记显示已验证，实际规划成功与MPC实流轨迹展示未通过此次现场条件验证。

## point_lio_enhance更名后的只读复验

最终全栈恢复后，HTTP首页返回200，仍引用已经完成显示检查的`index-9xutIMLi.js`。本轮浏览器工具没有可用连接，因此沿用同一前端JS的既有渲染证据，本轮仅核验HTTP与WebSocket传输。

三个视图均收到至少两条不同时间戳的有效消息：原始点云11915点，配准点云2964点，动态障碍1620点，ESDF160000格。重力固定里程计为`map -> g1_world_base`，末条XYZ为`[-0.00086135,-0.00329981,0.00329862] m`，orientation为`[0,0,0,1]`，固定坐标系TF继续更新。上述数字是抽样时刻的内容，不构成定位精度结论。本轮只读复验没有发布目标。

机器可读证据见[最终HTTP与流检查](test/artifacts/final-stream-readonly/result.json)。
