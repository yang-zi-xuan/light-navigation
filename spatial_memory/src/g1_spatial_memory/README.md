# G1 局部空间记忆

AI 的常用入口是完整点云图、像素深度回查和命名位置查询。机器人与工作站的启动命令、MCP 配置、五个任务工具和门把手示例见[任务空间工具使用说明](TASK_TOOLS.md)。

`g1_spatial_memory` 把 G1 定位链路输出的地图系 XYZ 保存到当前会话。默认保存 LIO 的逐帧注册回波坐标，平面筛选关闭。需要减少点数和处理量时可显式选择 LIO 原生增量质心。任务 AI 可以在完整视图上命名多个位置，随后批量查询它们相对基座或双手的坐标。表面标记会随独立新观测修正。底层历史点查询仍提供点身份、观测时间与可见性。该包对外提供 ROS 2 服务和 stdio MCP 工具，查询过程中不会发出运动命令。

## 在 Linux ROS 2 工作区构建

在含有 `src/g1_spatial_memory` 的工作区根目录执行。构建需要 ROS 2、C++17、`colcon` 和在当前环境可发现的 `point_lio_enhance` 消息包。空间 MCP 进程使用 `python3`、`rclpy`、NumPy 和用于绘制前视图的 Pillow。机体模型节点订阅 `unitree_hg/msg/LowState`，需加载提供这类消息的安装。现场 Foxy 安装可按以下顺序加载。将 `G1_LIO_SETUP` 设置为当前设备上已有定位安装的 `setup.bash` 绝对路径。

```bash
export G1_WS="$PWD"
source /opt/ros/foxy/setup.bash
source "$G1_LIO_SETUP"
ros2 pkg prefix point_lio_enhance
python3 -c "import rclpy, numpy, PIL"
colcon build --base-paths src/g1_spatial_memory --packages-select g1_spatial_memory --cmake-args -DBUILD_TESTING=ON
source "$G1_WS/install/setup.bash"
ros2 interface show g1_spatial_memory/msg/MemoryPose
```

后续终端需要加载同一个 `install/setup.bash`，并使用与数据发布端一致的 `ROS_DOMAIN_ID` 和 DDS 环境。上述构建命令只发现本包，定位和驱动从现有安装中解析。

## 启动定位与记忆节点

1. 检查已有定位输出及发布者数量。三个输入话题各需要一个有效发布者。原始雷达工作时，`/Odometry_to_base_link` 仍需定位 LIO 产生。

   ```bash
   ros2 topic info /Odometry_to_base_link
   ros2 topic info /cloud_accumulated
   ros2 topic info /cloud_registered
   ros2 topic info /point_lio_enhance/lio_info
   ```

2. 如果现场尚未运行定位且原始 Livox 雷达与 IMU 已准备好，在单独的终端启动项目的独立定位入口。已运行的 LIO 可直接复用。入口使用该定位包安装的 `g1_lio.yaml`。[定位 launch](../shm_lio_group/point_lio_enhance/launch/independent_mapping_mid360.launch.py)

   ```bash
   ros2 launch point_lio_enhance independent_mapping_mid360.launch.py
   ```

3. 在另一个终端启动记忆节点。默认读取 `/cloud_registered` 的完整注册帧。需要质心采样时，复制安装的 `config/memory.yaml`，把 `cloud_topic` 改成 `/cloud_accumulated`。在 Foxy 的现场安装，节点名限定的参数文件优先于通配命令行覆盖。将所选文件通过 `params:=/absolute/path/memory.yaml` 传给同一 launch。

   ```bash
   ros2 launch g1_spatial_memory memory.launch.py
   ```

4. 查看诊断和实际入池的一个局部区域。以下查询框以机体系表达，三个半边长单位均为米。服务返回本次使用的 `frame`、`session`、`revision`、`pose_ns`、`fresh` 和是否截断。

   ```bash
   ros2 topic echo /spatial_memory/status
   ```

   ```bash
   ros2 service call /spatial_memory/get_region g1_spatial_memory/srv/GetRegion \
     '{frame: g1_base_link, center: {x: 0.8, y: 0.0, z: 0.2}, half_extent: {x: 0.3, y: 0.4, z: 0.5}, limit: 16}'
   ```

`/spatial_memory/pose` 发布已经通过同源时间对齐与健康检查的机体位姿和会话号。节点在没有注册点云的时段仍可以接纳有效位姿、更新坐标转换和出界计时。此时诊断为 `pose_without_fresh_cloud`。如果状态为 `waiting_for_lio` 或 `stale_pose`，检查定位话题、消息源时间、`tracking_valid` 和发布者数量。实际入池要求点云的源时间与同会话、有效跟踪的机体位姿完全相同。原生增量由 LIO 定时发布，最多接受 250 ms 内轻微迟到、仍晚于上一个已入池批次的增量。节点保留原批次时间和最新机体位姿。定位连续性中断、更晚的有效穿过已清除点或两端超出保留半径时，分别拒收过期批次或范围外的点。运行数据可从诊断中的 `accepted_poses`、`frame_ns`、`points`、`buckets` 及各拒绝计数交叉核对。

## 让 AI 调用

使用 MCP 客户端的标准输入输出服务器配置。以下为采用 `mcpServers` 键的客户端示例，将 `G1_WS` 的值替换成运行 MCP 可执行文件的 Linux 主机上的绝对路径。桥和几何节点需要能在同一 DDS 域中相互发现。调用端通过子进程的标准输入输出读写 JSON-RPC。

```json
{
  "mcpServers": {
    "g1-spatial-memory": {
      "command": "/bin/bash",
      "args": ["-c", "source /opt/ros/foxy/setup.bash && source \"$G1_WS/install/setup.bash\" && exec ros2 run g1_spatial_memory spatial_memory_mcp"],
      "env": {
        "G1_WS": "/absolute/path/to/G1_of_Astra_ws",
        "G1_MEMORY_SERVICE_NS": "/spatial_memory"
      }
    }
  }
}
```

空间记忆 MCP 使用雷达点图、定位和关节状态。网页以实测点云表示环境，以关节反馈驱动的轻量立体模型表示 G1。胸前手机由独立的 `task_phone_mcp` 工具 `get_task_phone_image` 按需取图并释放采集。已运行图源时，agent_harness 的 `observe_phone_image` 和 `observe_phone_image_hd` 也可读取图像。手机的几何先验仅包含胸前的大致安装位置。

部署端通过 `G1_TASK_PHONE_MCP_PYTHON` 选择已有导航 MCP 的 Python 解释器，通过 `G1_TASK_PHONE_DRIVER_ROOT` 指定含有 `phone_camera` 的驱动目录。15 号机的设置与调用命令见[任务视觉接口](../../docs/local_spatial_memory/13-task-vision.md)。

| 工具 | 参数与结果 |
| --- | --- |
| `get_region` | `center` 与 `half_extent` 各为三个数。坐标单位为米，默认地图系。每维半边长须大于 0 且至多 12 m。可传 `frame`、`limit`、`expected_session`、`expected_revision`。MCP 默认取 24 个结果，显式上限 128。逐点裁剪，顺序不表示置信度或距离排名。 |
| `locate` | 传先前返回的 `session` 和点 `id`。机体系使用 `g1_base_link`，已接入的 TF 使用帧名。使用实时关节模型时传 `body/<URDF连杆名>`，例如 `body/right_wrist_yaw_link`。可传 `expected_revision` 限定地图版本。 |
| `get_history` | 传 `session`、`id`，可选 `limit`。存活点返回首见及最近直接支持时间。有限事件环保留 `cleared`、`outside_timeout` 或 `capacity_replaced`。超出保留期的旧 ID 返回 `expired_or_unknown_id`。 |
| `get_scene_overview` | 当前会话的一份全图分散采样、机体参考位姿、点池规模及身体对齐状态。MCP 的点列表最多返回 256 点。可传 `front_view=true` 生成正前方的虚拟几何视图及编号锚点。网页可先请求快速预览，再读取完整点池的各个槽段。 |
| `get_body_model` | 查询真实关节驱动的整个模型或指定连杆。示例参数为 `{"link":"right_wrist_yaw_link"}`。需要原始关节角时传 `include_joints=true`。检查结果中的参考系、时间和有效性。 |

可在已加载 overlay 的终端执行以下最小协议样例。MCP 文本内容中嵌有序列化后的 JSON。会话、点 ID、修订号及纳秒时间在 MCP 中均为十进制字符串。

```bash
ros2 run g1_spatial_memory spatial_memory_mcp <<'JSONL'
{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"local-check","version":"1"}}}
{"jsonrpc":"2.0","method":"notifications/initialized"}
{"jsonrpc":"2.0","id":2,"method":"tools/list"}
{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"get_region","arguments":{"frame":"g1_base_link","center":[0.8,0,0.2],"half_extent":[0.3,0.4,0.5],"limit":16}}}
JSONL
```

在持续的客户端连接中，保存上一个工具结果的 `session` 和 `points[i].id`，将两者原样传给 `locate`。下例展示工具参数的格式，数字为示例。跨帧跟踪通常只传会话与点身份。若必须与上一次查询使用同一修订，另传 `expected_revision` 并处理 `snapshot_expired`。

```json
{"name":"locate","arguments":{"session":"12345","id":"4294967296","frame":"g1_base_link"}}
```

将 `frame` 改为 `body/right_wrist_yaw_link` 可直接取得目标点相对右腕连杆原点的 XYZ，单位为米，轴向沿该 URDF 连杆。服务用同一地图会话的新鲜记录计算 `Rᵀ (p_map − t_link)`。地图位姿、机体模型采用的定位源时间和关节包主机接收时间两两须相差至多 100 ms。关节包的已知年龄与机体消息接收后的等待合计至多 350 ms。显式指定非零 `expected_revision` 时，地图查询须返回该版本，机体记录还须具有与地图完全相同的定位源时间。

区域、点位、场景与块结果的 `cloud_topic` 给出实际输入话题。`source_kind=lio_accumulated_centroid` 表示原生批次质心，`source_kind=lio_registered_return` 表示注册回波。质心最近一次源批次与当前位姿同戳时，`position_basis=lio_batch_centroid`；历史观测为 `historical_only`。注册回波在当前帧为 `measured`。原生批次的 `last_direct_ns` 是 LIO 发布窗口的最新输入时间，一个窗口可含多帧。

结果中的 `pose_ns` 是地图位姿时刻，`body_transform.pose_ns` 与 `body_transform.joint_ns` 是换算采用的机体定位源时间和关节接收时间。`point.last_direct_ns`、`point.visibility` 和 `point.position_basis` 仍描述地图点原有测量。对失效 ID、过期地图或关节、会话不一致、配对超时和不存在的连杆，返回相应状态和 `point=null`。连杆输出的 `fresh` 同时要求地图与机体变换有效，`map_fresh` 单独反映地图位姿的新鲜度。

`status=ok` 表示查询完成。`fresh` 表示位姿可用于当前时刻，判断点是否刚被看到还需查看 `visibility`、`position_basis`、`last_direct_ns` 和 `evidence_ns`。一个 `historical_only` 点是以前在该地图位置测得的表面。移动物体在遮挡后的实际位置仍需重新观测。`truncated=true` 表示结果达到查询限额或候选限额，空列表只表示本次没有返回满足条件的代表点。

`get_region` 的 `coverage` 说明本次框内查询的覆盖情况。`retained_samples_only` 表示已列出框内保留的实测点，`retained_samples_only_truncated` 表示输出或候选扫描达到上限，`no_retained_samples` 表示框内没有保留的样本，`query_unavailable` 表示该次查询未执行。未观测空间始终未知。

`counter_scope=whole_map_session` 表示所有计数均覆盖返回的 `session` 的整张点图。`stored_points` 是全图当前点数，`point_pool_limit`、`bucket_cap`、`coverage_reserve_slots` 分别是总槽位上限、每个厘米桶的上限和供新桶优先使用的槽位数。`pool_rejected`、`coverage_reserve_rejected`、`bucket_rejected`、`index_rejected` 分别累计满池保护、新桶预留、单桶满额、索引容量导致的拒收。`input_budget_skipped` 累计每帧处理上限跳过的输入点。判定某处是否有实测支持仍需检查该框返回的样本。

`get_region` 接受可选的 `fit_plane=true`。返回的 `plane_fit` 对同一查询返回的至多 128 个点拟合一个平面。支持点须覆盖至少 12 个厘米格，并在平面内两个主方向各展开至少 6 cm，且覆盖二维区域。拟合给每个厘米格相等总权重，同时检查每个原始点的残差。点曾收到穿过证据时会排除。超过 2.5 mm 的加权均方根残差、超过 5 mm 的最大残差、可分辨双层、近线状和支撑不足均返回 `undetermined`。这些筛选值用于描述样本的一致性。传感器误差和地图定位误差仍须另行标定。

成功时 `plane_fit` 给出请求坐标系内的 `center_m`、单位法向 `normal_xyz`、实际支持点数、三维包围范围、平面内跨度和残差。法向绝对值最大的分量取正。法向朝向机器人与否、自由空间和运动物体当前位置都需要相应的观测依据。`query_truncated=true` 时，拟合仅涵盖此次实际返回的子集。

## 网页预览与全量点读取

ROS 服务 `/spatial_memory/get_scene` 在同一修订抽取实测点。显式 `limit` 上限为 131,072，传零使用 4,096。稀疏槽段或超出点数限制时，预览返回的点数可小于请求。空间 MCP 的 `get_scene_overview` 继续采用 256 点上限。

需要完整 XYZ 时使用 `/spatial_memory/get_scene_chunk`。请求 `chunk` 从 0 开始，每块扫描连续 65,536 个点槽。0 至 127 覆盖 8,388,608 槽。每个成功响应给出 `session`、`frame`、`revision`、`chunk`、`allocated_slots`、`stored_points` 和按槽号顺序排列的浮点 `xyz` 三元组。空闲槽被跳过，已分配槽末端以外的合法块返回空数组，128 及以上返回 `invalid_request`。一块最多复制 786,432 B 坐标数据。

单块属于同一地图修订。地图持续更新时，各块的 `revision` 可不同。调用方应在 `session` 或 `frame` 变化时清空缓存，同一会话内收到新块时替换该块旧数据，包括返回空块的情况。`allocated_slots` 表示已分配过的槽跨度，含其中已释放的槽。`stored_points` 是本次读取时全图仍有效的代表点数。地图保持同一修订时，逐块三元组总数等于它。[服务数据定义](srv/GetSceneChunk.srv) · [满池逐点核验](../../docs/local_spatial_memory/evidence/scene25/chunk-core.json)

## 注册回波与质心输入的复验

安装 ROS 包后，可在 15 号机的独立回环域运行验收探针。从包源码目录执行以下命令。为验证大样本传输，探针在自己的回环 DDS 域使用 8 MiB 接收缓冲；大帧可按同一源时间重发，超限拒收须由节点诊断计数确认。该参数只影响验收进程。探针依次使用正式的完整注册回波配置、只改点源的质心配置、只开启稳定平面筛选的注册回波配置。完整注册帧测试覆盖 131,072 个 XYZ，并核对超出 1.5 MiB 的输入遭拒。探针记录源批次与查询位姿时间、坐标、来源标签和失跟拒绝。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=183 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  python3 test/probe_native_input.py /tmp/native-input-probe.json
```

离线对照可使用本包测试构建生成的 `replay_lio_support`。输入是 `test/record_lio_registration.py` 格式的 NPZ 及记录到达次序与校验值的同名 JSON。三个档位读取同一定位会话，输出各源批次选中的 XYZ、回放结束仍在池内的 XYZ 与计数。下例从工作区根目录执行，`$RECORD` 指向归档 NPZ，`$RESULTS` 是保存输出的目录。

```bash
python3 src/g1_spatial_memory/test/replay_lio_support.py "$RECORD" \
  build/g1_spatial_memory/replay_lio_support "$RESULTS"
python3 src/g1_spatial_memory/test/analyze_lio_walls.py "$RECORD" "$RESULTS/native-walls.json" \
  --candidate "$RESULTS/native-pool.npz"
```

在 31 s 的 15 号机记录中，三个档位最终留下的 6,055,891 组 XYZ 均在其原始来源批次中逐字节核对一致。八处墙片的厚度和覆盖差异、测试时序与执行平台见[同源回放证据](../../docs/local_spatial_memory/evidence/scene25/lio-input-replay.json)与[安装节点的双档验证](../../docs/local_spatial_memory/evidence/scene25/native-input-probe.json)。

## 配置与能力范围

节点在启动时读取参数。常用几何、定位、时间和坐标参数见[默认 YAML](config/memory.yaml)。节点启动后执行 `ros2 param dump /spatial_memory` 可以读取该实例的完整参数。深度通道和机体球包络的完整声明见[深度适配器](src/depth_adapter.cpp)，投影门限的默认值见[可见性接口](include/g1_spatial_memory/visibility.hpp)。

| 配置项 | 生效条件与含义 |
| --- | --- |
| `capacity`、`bucket_limit`、`radius_m`、`height_m`、`outside_s`、`max_pose_gap_s`、`history_limit` | 默认 8,388,608 槽；每个对齐的 1 cm³ 桶至多 20 个实测 XYZ。水平半径 4 m。脚底高度由关节与定位同步解算，沿地图重力轴向上保留 1.8 m。水平范围外连续 10 s 才按距离遗忘；位姿连续性中断时重新计时。 |
| `cloud_topic`、`odom_topic`、`info_topic`、`map_frame`、`base_frame` | 定义环境点源、机体位姿、健康状态和参考系。机体系和自定义 TF 都按有效位姿的源时间查询。 |
| `lio_accumulated_topic`、`lio_surface_support_enabled`、`registered_ray_topic` | 正式配置直接处理 `/cloud_registered` 中每个通过布局检查的回波，最多 1,572,864 字节。通过有限值与已启用的机体掩膜检查后，逐点尝试写入 XYZ，仍受半径、桶和总池限制。可显式选择质心档，或在注册档开启默认关闭的局部平面筛选。射线信息另需完整注册扫描、健康同戳的机体位姿和传感器姿态。 |
| `fresh_s`、`stale_pair_reset_s`、`max_pose_speed_mps`、`pose_jump_margin_m`、`max_pose_angular_speed_radps`、`pose_jump_margin_rad` | 控制新鲜度及定位会话切换。发布源切换、确认的源时间回退或超限的位姿跳变会使旧点 ID 失效。 |
| `depth_enabled`、`depth_geometry_verified`、`depth_optical_frame`、`depth_unit_m`、`depth_rectified` | 默认关闭深度通道。启用需要经核验的深度坐标、内参、采样时间、TF 和身体包络。深度图与 CameraInfo 同戳同系。`16UC1` 需要真实米每单位比例，`32FC1` 数据按米读取。 |
| `depth_near_m`、`depth_far_m`、`depth_axial_tolerance_m`、`depth_max_patch_span_m`、`depth_lateral_error_m`、`depth_coverage_m`、`depth_sample_budget` | 定义深度范围、轴向误差、邻域跳变、横向误差、有证据的覆盖半径和每帧历史点核验预算。有效深度输入来自 `/sensors/depth/image_raw` 和 `/sensors/depth/camera_info`。 |
| `body_model_verified`、`body_sphere_links`、`body_spheres_xyzr`、`body_required_joints`、`body_sweep_padding_m`、`body_joint_slop_ms` | 每个球由连杆名及该连杆系下的中心 XYZ、半径组成，长度单位为米。按 `/sensors/g1/joint_states`、源时刻 TF 与运动裕量检查身体遮挡。配置包络后，缺少有效的身体姿态会使当前注册云暂停入池。默认配置没有实机身体包络。 |

满池时，新区域和覆盖不足的厘米桶可从较远的历史块取得槽位，精确比较候选点与新回波到机体的水平距离，同时保留局部冗余检查和有限的新区域配额。容量替换和有穿透证据的清除分别记录。阈值、真实面板与满池重放见[当前实测](../../docs/local_spatial_memory/17-local-working-volume.md)。

点池最后八分之一槽优先保留新出现的厘米桶。无标签注册云触及限额时，服务可把由同一微区锚点支撑的冗余槽分配给新桶或同桶尚未表示的细节，也可用真实新回波更新已保留至少 1 s 的冗余点。每次替换保留旧 ID 的失效事件，分配新的点 ID。区域响应和诊断按会话累计 `new_bucket_replaced`、`local_detail_replaced`、`measurement_renewed`。每帧搜索预算用尽后仍未接纳的请求另计入 `replacement_budget_skipped`，该数与拒收计数有重叠。距离压力策略和可见性保护的适用范围见上文。内存核算要包含实际启用的进程，`fixed_bytes` 只计固定数组。[25 点策略、条件、对照结果和复跑命令](../../docs/local_spatial_memory/11-pool-update.md)

深度通道核验历史点，可将其标记为命中、遮挡、可见性未知或穿过。连续三次独立有效穿过需要至少 0.2 s 跨度，相邻间隔至多 0.5 s。当前建点来源由 `cloud_topic` 指定。生成新深度点、从原始雷达逐束去畸变验证、物体识别、关节物体跟踪和运动控制均属此包以外的工作。

机体模型按现场低频关节反馈与通过检查的 LIO 位姿做运动学计算。缺少有效外参或时间配对时返回躯干下方的模型根坐标系 `pelvis`，仅在有效同地图会话中显示叠加。传感器安装位置来自 URDF。运行默认不采集手机或 D435i 图像。[机体模型、参数与坐标公式](BODY_MODEL.md)

## 测试入口

以下命令在工作区根目录运行。标准构建测试检查核心几何与深度分类，填池测试用构造点实际占满默认容量。Python 读取器测试在已加载 overlay、独立非零 ROS 域且仅本机可发现时，还会执行真实的服务超时与迟到响应恢复测试。

```bash
colcon test --base-paths src/g1_spatial_memory --packages-select g1_spatial_memory --event-handlers console_direct+
colcon test-result --verbose
./build/g1_spatial_memory/test_memory --stress
```

实录覆盖对照需要 149 帧原始归档。回放、会话重置、手腕运动学和构造深度测试会在本机独立 DDS 域发布测试消息。15 号板卡的 Foxy 隔离测试已使用 Fast RTPS 验证，请在单独测试终端执行以下环境设置。实机观察使用现场驱动的 DDS 配置，需要另开终端并启动定位 LIO。

```bash
export G1_RECORDING="$G1_WS/../.validation/local_spatial_memory_20261201_lio/registered.npz"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
unset CYCLONEDDS_URI
python3 src/g1_spatial_memory/test/replay_reserve.py --input "$G1_RECORDING" \
  --test-exe build/g1_spatial_memory/test_memory --out /tmp/g1-reserve.json
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=173 python3 src/g1_spatial_memory/test/probe_replay.py "$G1_RECORDING" /tmp/g1-replay.json
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=173 python3 src/g1_spatial_memory/test/probe_depth.py /tmp/g1-depth.json
ROS_DOMAIN_ID=177 python3 src/g1_spatial_memory/test/probe_session.py /tmp/g1-session.json
ROS_DOMAIN_ID=173 python3 src/g1_spatial_memory/test/test_reader.py -v
```

现场测量命令为 `python3 "$G1_WS/src/g1_spatial_memory/test/probe_live.py" /tmp/g1-live.json`。各探针的编排、输入和断言可直接在[测试目录](test/)核对。项目中的[空间记忆设计与证据索引](../../docs/local_spatial_memory/index.html)记录各轮测试的输入条件和结论。
