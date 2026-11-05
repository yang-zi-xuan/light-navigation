# Codex—雷达—运控

## 运行

在当前检出目录的 `lidar_navigation` 中执行：

```bash
bash scripts/fusion_control.sh build
bash scripts/g1_control.sh start --no-actuate  # 定位、地图、规划；不启动 SDK 输出
bash scripts/g1_control.sh start               # 启用实机运动输出
```

`start` 默认启用 SDK 运动桥，`--no-actuate` 显式关闭。底层运控与原始雷达、手机采集由各自入口准备；雷达、队列、规划、跟踪、Codex 适配与地图渲染均使用本工作区的源码和独立 overlay，不需要 jiarun 工作区的进程或构建产物。

启动器加载本地 overlay，并取得与其他雷达入口共享的独占锁；已有实例时拒绝重复启动，由操作员在原入口退出后再切换。保留底层运控、相机和原始雷达驱动；不使用 `zijigan` 启动或恢复导航。定位初始化时保持静止。

```bash
bash scripts/fusion_control.sh pause   # 撤销目标并暂停自动输出，保留建图
bash scripts/fusion_control.sh resume  # 操作员明确恢复；有效手柄输入仍优先
bash scripts/fusion_control.sh status
```

`stop` 等同 `pause`。Ctrl+C 关闭本启动器的雷达进程树。软件暂停不会因手柄松开或重连自动解除，模型不能调用人工恢复接口。源码修改、构建和离线测试不等于实机移动授权或部署切换。

## 导航职责

Codex 根据任务、雷达图、位姿、相机和手机路线选择尽可能远的目标，仅用少量中间点表达必经入口、路口或道路约束。雷达自主规划、绕障和跟踪，模型不验收具体路径或逐障碍安排走法。

移动期间持续获取必要的新信息，判断任务进展；路线意图未变就保持目标。普通局部障碍不要求更换目标。只有玻璃、草坪等语义限制或明确执行阻塞，才调整终点或中间点。未知区域不能当作已确认空闲，手机经纬度不能直接作为 map 米制坐标。

工具、去重、任务结束与停止规则见 [CODEX.md](../vln_demo/CODEX.md)。`lidar` 与 `direct` 不自动切换、不并行输出；手柄、急停、显式暂停和输出互斥始终保留。

## 控制契约

- 本地移植的 jiarun C++ `waypoint_queue` 是唯一执行队列，沿 `/g1/navigation/active_goal` → GCOPTER → MINCO → 前向跟踪器运行。原 `submit/query/cancel/manage_queue_v2` 服务在同一个队列实例上完成原子操作和回执关联；Python `navigation_manager` 只汇总观测并发布状态和图片，不再调度运动。
- 默认 classic 使用 ESDF/JPS/GCOPTER 与前向跟踪器；障碍检查属于规划器，跟踪器不额外订阅地图或增加净空门控。
- 无效替换轨迹保留旧有效轨迹；单次规划失败保留目标重试；定位短暂失效时零速等待。保留上游里程计、速度消息时效、有限数值和轨迹检查。
- owner、地图会话、控制/目标代次只关联回执及取消，不能成为普通运动许可。不得增加 LIO 有效性/2 秒年龄、manager 0.5 秒心跳、SDK 0.25 秒状态、融合规划 SDF 2 秒或 odom 0.5 秒的新鲜度许可，也不能通过改名或放宽阈值保留这些条件。
- 手柄任意轴超出 0.15 死区、任意按键或非法轴值优先于自动输出。WirelessController 与 LowState 两路输入独立保留 0.5 秒；无消息不等于手柄接管。真实接管撤销旧目标，解除后不自动恢复旧目标。
- 桥编码标尺为前/后/侧 `1.0/0.6/0.5 m/s`、偏航 `1.57 rad/s`；跟踪偏航上限独立为 `forward.max_yaw_command_rad_s=0.8`。
- 实际坐标系重置、多定位源冲突及既有执行回执监控仍按源码处理。底层运控沿用现有实现，不另建控制链。

## 地图与坐标

`map` 是本次定位会话的固定局部坐标系，单位米，+Z 向上，yaw 绕 +Z 逆时针为正；地图上方不是地理北。真实机体位姿来自 `/Odometry_to_base_link`，固定世界轴里程计不能用于机头朝向。

默认规划窗口 200×200 米，分辨率 0.1 米；局部更新与导出 50×50 米，ROG 实际分配 505×505×13 格。overview 显示窗口及轨迹/目标，local 是机器人周围半径 25 米圆图。显示范围不等于可规划范围。

| 图层 | 含义 |
| --- | --- |
| 黑白灰底图 | `/esdf_map` 的规划距离场，沿用 jiarun 的 RViz map 灰度；越浅表示距融合障碍越远 |
| 黑色障碍叠层 | map_bridge 已确认的世界 XYZ 历史及最新局部占据，不按颜色区分年龄 |
| 灰色未知 | 底图缺失的区域；等待 ESDF 时显示原始观测栅格，未知仍为灰色 |
| 蓝色 | 已走轨迹 |
| 黄色 | 雷达规划路径 |
| 紫色菱形 `WP1`…`WP4` | 按当前队列顺序排列的未完成中间点 |
| 橙色菱形 `WPn ACTIVE` | 当前正在执行的中间点；独立终点仍标为黄色 `FINAL` |

中间点由导航状态中的 `waypoint_queue` 直接绘制，插入、删除及到达切换会随下一张图更新。overview 包含当前中间点和终点；local 保持半径 25 米，圈外点在顶栏标为 `OUT`。队列标记不连接成规划路径，不改变执行或参数。

历史由 map_bridge 单独维护，观测端不再次累积二维历史。原生历史快照整体替换，撤销及离开活动窗口的点不保留在显示端。`/esdf_map` 只用于显示，不写入观测栅格或刷新其健康状态；浅色不证明实际扫过或可通行。图片几何中的 `source_grid_topic`、`display_grid_available` 标明底图来源，`display_source_age_s`、`display_received_age_s` 是显示层年龄，真实观测仍看 `observation_grid_stamp_ns` 和 `observation_ages`。发布者为 ESDF 加上的显示时间不能代替传感器源时间。

`/g1/navigation/local_grid` 保留原始观测语义：ROG 对每个 XY 格检查机体上下约 0.5 米的所有高度层，任一层占据则为障碍，所有层已知空闲才为空闲，否则未知。稀疏射线可能使前方大片区域仍为未知，这不能直接说明雷达没有回波。改变显示底图不改变该投影规则或规划、跟踪与运动控制。

## 接口与配置

主接口见 [ROS 索引](docs/G1_INTERFACE_INDEX.md)。工具通过 `submit/query/cancel` 和 `manage_queue_v2` 工作；队列最多 4 个中间点加 1 个终点。设置终点必须显式选择 `clear_intermediates`：true 重置路线，false 保留未完成中间点及顺序；无终点的中间点只暂存。

沿原路线继续延长用 `robot_append_final`（`APPEND_FINAL=5`）：一次原子操作保留所有未完成中间点，把未完成旧终点移到中间点末尾，再设置新终点。当前执行点的身份和轨迹保持；旧终点已完成则不重复经过。需要保留旧终点而已有4个中间点，或新ID与保留点冲突时，整次拒绝且原路线不变。无终点时直接设置新终点并启动暂存点。该操作不使用 `clear_intermediates`。

配置位于 `src/g1_navigation/g1_navigation_bringup/config`、`mpc_tracking/config`、`navigation_bridge/config`。工具桥、manager、ROS 消息和 SDK 桥应来自同一正式提交；IPC v3 不与旧协议混用。离线检查见 [VALIDATION.md](VALIDATION.md)。

控制实现的来源校验和与九份参数的语义校验和记录在 [NATIVE_QUEUE_PORT.json](NATIVE_QUEUE_PORT.json)。该文件用于溯源，启动不读取外部工作区。
