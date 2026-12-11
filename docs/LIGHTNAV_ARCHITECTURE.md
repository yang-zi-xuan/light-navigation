# LightNav 0.5 在 G1 上的导航架构

本文对应 11 号 G1 的 `deployment/g1-11` 分支，以 `d2dc119` 为实现基线。Astra、豆包实时通话和直连终端都能提交导航任务。G1 为每个任务持续选择新画面和本轮文字，远端 LightNav 预测局部航点，机载跟踪器把航点转换成机身速度，自研运控执行行走。手机高德可提供室外步行路线，机身或雷达里程计负责测量机器人的局部运动。[模型工具说明](../README.md) · [操作员使用说明](../使用说明.md)

## 从一句指令到机身速度

```mermaid
flowchart TD
    A[Astra 工具 / LightNav 终端] --> S[G1 导航任务与逐轮调度]
    D[豆包实时语音与视频] --> S
    D -->|可选目的地| M[手机高德步行路线]
    M -->|当前路段、进度与方位| S
    C[胸前手机或 Insta360 连续画面] -->|JPEG 与时间戳| S
    S -->|本轮文字、所选新帧| L[LightNav 模型服务]
    L -->|10 个相对位姿、时间间隔、停车标志| S
    S -->|带拍图时间和轨迹代次的航点| T[G1 闭环轨迹跟踪器]
    O[机身里程计或雷达里程计] -->|历史位姿与实测速度| T
    T -->|前向、横向、偏航速度| B[运动桥与自研步态运控]
    T -->|接替、停止、定位状态| S
```

贯穿链路的三个编号各有用途。`request_id` 标识一次用户导航任务，`inference_sequence` 标识该任务的推理轮次，`navigation_generation` 标识交给跟踪器的一版轨迹。高德目的地另有 `target_request_id`，用来核实手机正在指引的确实是本任务指定的目的地。豆包的 `call_id` 用于工具调用去重和回执关联。[任务状态与调度](../astra_tools/agent_harness/lightnav.py) · [轨迹消息](../lightnav_navigation/src/g1_navigation/plan_interfaces/msg/LightNavTrajectory.msg)

## 各个模型的输入与输出

| 模型或策略 | 输入 | 输出与部署位置 |
| --- | --- | --- |
| Astra 上层模型 | 用户任务、MCP 工具定义、按需获得的相机图和状态回执 | 调用导航或观测工具并处理回执。Astra 客户端通过工具桥接入 G1。 |
| 豆包 Seed-Realtime | 实时通话的 16 kHz PCM 麦克风音频、当前视频源的 RGB 图像、系统提示及工具回执 | 24 kHz PCM 语音、转写与结构化工具调用。G1 通话网关把导航调用转换为本地任务。 |
| LightNav 0.5 | 当前 JPEG、同回合选出的视觉历史、本轮文字、相机类型及检查点定义的机器人参数 | 十个局部位姿、停车判断，以及可选指点和目标可见性。运行在独立 GPU 服务。 |
| 机载盲走与感知步态策略 | 目标机身速度、IMU 与关节等本体观测。感知策略还读取 RealSense 深度观测。 | 输出关节动作，由机载控制器转换为关节控制指令。盲走与感知策略通过现场手柄选择。 |

高德步行路线、里程计和轨迹跟踪器是这条链路中的算法模块。它们分别提供路段指引、局部运动估计，以及发给步态策略的机身速度。它们的入口、状态和坐标约定见下文。[豆包音频协议实现](../astra_tools/agent_harness/realtime.py) · [机载策略配置](../hiking_deploy_g1/instinct_onboard/configs/g1_four_policies.yaml)

## 任务入口与相机选择

| 入口 | 输入 | 返回与持续行为 |
| --- | --- | --- |
| Astra MCP | `navigation_submit(instruction, source?)`。相机可选 `phone` 或 `insta360`，默认手机。 | 受理后返回 `request_id`。用 `navigation_query` 查该请求，`navigation_status` 查全局状态，`navigation_stop` 取消本会话任务。 |
| `./astra lightnav` | 操作员在终端输入完整指令。用 `--source` 或 `/source` 选择下一项任务的相机。 | 使用同一调度器；终端能显示等待、恢复、手柄接管和任务结束。输入 `/stop` 取消当前会话任务。 |
| `./astra realtime` | 豆包通过实时音视频通话接收语音和画面，调用 `netnav_submit(instruction, destination?, use_amap?)`。已确认的地名可同时交给手机，原始任务交给导航器。 | 一次提交可驱动多轮 LightNav。语音导航默认使用 Insta360；通话画面可独立切到手机或 Pocket。手机处理结果和导航受理结果分别回报。 |

Astra 的 `navigation_observe` 可查看手机、Insta360、已配置的 Pocket 和 RealSense 彩色画面。正式连续导航在每次任务上固定一种视觉投影。胸前手机使用 `pinhole`，其 JPEG 与编码器时钟映射记录按同一时间戳配对。Insta360 使用 `panorama`，双镜头画面在机载端拼成一张 2:1 等距柱状全景，中心对应机身正前方，左右边缘在身后相接。导航取连续视频输出，时间依据为 G1 收到相机压缩帧的时刻；USB 与相机采集延迟会带来对齐误差。单独取图和连续全景是两个采集输出。[相机与时间配对](../astra_tools/agent_harness/lightnav_ros.py) · [豆包工具与会话](../astra_tools/agent_harness/realtime.py)

## 单帧上传、持续推理与官方视觉历史

1. 新任务建立本地请求。进入可推理状态后，客户端通过 WebSocket 发送 `login` 和 `reset`，核实任务类型、预测长度和 `waypoint_dt_s`，并为本回合固定相机模型。
2. 相机持续采集。调度器同时只等一个推理结果，待发送位置保留当前任务最新的一帧。收到更晚的有效画面时更新这个位置。当前推理返回后，用最新画面继续下一轮，因此采集、推理和执行可处在不同进度。
3. 每次 `next` 包含序号、一张新 JPEG 和本轮文字。支持协商传输方式的服务可接收原始 JPEG 二进制；标准文本协议把同一 JPEG 编成 Base64。客户端核对响应序号、十行三列的有限数值、正的时间间隔和布尔停车标志。
4. 远端同一模型回合保留视觉历史。当前配置恢复了官方检查点的 SlowFast 分层采样。当历史足够长时，一种典型组成是当前与相邻帧 2 张、近期密集帧 32 张、中期成对采样 20 张、远期稀疏采样 26 张，另保留开头 2 张锚帧，合计约 82 张不同图像。短回合按当时已有的帧构造输入，分层重合帧会去重。这个数量描述服务端采样，每次 G1 仍只上传一张新图。

官方检查点的 `video_fps=10`，十个输出点的标称间隔为 0.1 秒，约覆盖一秒模型时域。G1 的实际轮次间隔还包含获取新帧、上传、排队、模型计算与回包；应以连续两轮的采集和发送时间衡量。网络重连会开始新的模型回合、重新积累图像历史。可恢复错误沿用本地任务和任务级轮次，模型连接内的序号从头计算。[官方检查点配置](https://huggingface.co/LightOriginsHQ/LightNav-0.5/resolve/main/eval_config.json) · [官方 WebSocket 协议](https://github.com/lightorigins/LightNav-0.5/blob/main/docs/PROTOCOL.md) · [客户端实现](../astra_tools/agent_harness/lightnav.py)

### 模型返回什么

| 字段 | 含义与使用方 |
| --- | --- |
| `actions.actions` | 十个按顺序排列的 `(x, y, yaw)`。每个点均相对本轮拍图时的机身，x 向前、y 向左，单位米；yaw 左转为正，单位弧度。各行给出相对拍照位姿的累计参考。 |
| `waypoint_dt_s`、`stop` | 参考点的时间间隔和模型停车判断，分别进入跟踪参考与任务状态机。 |
| `pointing`、`visible` | 协议提供的图像指点和可见性信息。有效的 APOS／OPOS 像素点可绘制在该轮原图上，用于分析模型输出。 |
| `seq`、`latency_ms`、可选分项耗时 | 用于匹配回包、分析服务端计算、客户端上传和等待。 |

## 手机高德如何参与一轮决策

**目的地、路线版本和路段提示是三件事。** 目的地下发后，G1 核实手机回执中的目标标识。同名地点可按候选项确认；查询成功、目的地已写入、等待定位和已开始引导有各自回执。手机根据真实位置规划步行路线，为当前段和后续路口提供文字、剩余距离及到达状态。发生偏航时，手机先比较当前路线与候选路线，确认改线后更新已选路线版本。G1 可将当前路段作为模型文字输入；完整步行折线由地图侧维护。[目的地下发](../astra_tools/agent_harness/amap_destination.py) · [路段读取与转换](../astra_tools/agent_harness/phone_navigation.py)

| 任务方式 | 发给 LightNav 的文字 |
| --- | --- |
| 纯视觉 | 每轮用原始完整任务和当前新图。 |
| 开启高德文字、任务未绑定手机目的地 | 当前路线有可用文字时附加到原始任务。暂时缺少提示时可单用原始任务。 |
| 绑定高德目的地且接入已开启 | 首次实际推理发送当前路段并附上总任务。此后每轮按真实进度只发送当前路段的指引。同一任务恢复定位或重连后继续使用任务级轮次规则。 |

在接入路线起点、沿路段行进和到达路口时，文字分别表达接入方位与距离、路段剩余距离、下一段出口或转向。程序可以用经过安装朝向换算的手机真北航向将地理方向转换为机身相对方向；文本中的顺时针方位和航点中的逆时针 yaw 分别按各自约定解释。绑定任务若缺少所需的有效定位、路段或航向，会停车并保留任务。可在 `amap_read_guidance` 或 `./astra amap watch` 查看手机实际提供的指引。[路段处理](../astra_tools/agent_harness/phone_navigation.py) · [只读监视器](../astra_tools/agent_harness/amap_monitor.py)

操作员可通过 `./astra amap on|off|status` 或交互终端的 `/amap` 查看和切换文字接入。新启动的豆包普通通话或航点预览默认关闭文字接入，自动重连会保留当次选择。豆包提交具名目的地并取得手机确认后，默认启用步行指引；显式 `use_amap=false` 可选择视觉导航，`use_amap=true` 且省略目的地可绑定手机已经选好的目标。开关变化在后续轮次生效。[语音工具与开关](../astra_tools/agent_harness/realtime.py)

## 位姿、换轨与底层运控

跟踪器保存带时间戳的局部位姿。雷达模式使用 MID-360 点云和 IMU，通过 Point-LIO 发布 `/Odometry_to_base_link`；机身估计器提供带协方差的速度观测辅助雷达估计。机身模式使用骨盆 IMU、关节运动学和足底支撑，结合腰部姿态，将导航基座的位姿、速度、有效状态和重置编号发布到 `/g1/body_odom/tracking`。跟踪器每次选用其中一个局部坐标系。现场可用 `./astra odometry status` 查看选择。[里程计与跟踪说明](../lightnav_navigation/README.md) · [机身估计器](../lightnav_navigation/src/g1_body_odometry/README.md)

| 环节 | 输入 → 输出 |
| --- | --- |
| 时间与坐标对齐 | LightNav 航点、照片时间、定位版本 → 查找并插值拍照时的局部位姿。对于第 i 个航点，局部参考位置为 `p₀ + R(yaw₀) · (xᵢ,yᵢ)`，航向为 `wrap(yaw₀ + yawᵢ)`。 |
| 轨迹接替 | `/lightnav/trajectory` 携带完整十点、请求与代次、推理序号、采集时间、定位版本和时间间隔。跟踪器用当前位姿和实测运动方向在新折线上选择接入位置，保留上个周期命令的连续性。 |
| 闭环发令 | 路径进度、前方参考、逐点朝向、当前速度 → 每个控制周期计算前向、横向和偏航速度。常规行进优先对准前方路段，明确的侧移轨迹可横移；接近轨迹末端时参考实测运动进行制动。 |
| 运动桥与步态 | 跟踪器发布 `/g1/cmd_vel_ori`，ROS 运动桥将命令送入本机通信通道，SDK 桥转换为自研运控消费的 DDS 操纵量。底层运控结合当前行走策略、IMU 与关节反馈生成实际关节控制。 |

一段十点轨迹耗尽时，当前导航任务可等待新一轮推理。新的有效轨迹返回前，执行器只跟踪尚可用的旧轨迹。定位丢失、时钟异常或坐标系重置时，跟踪器清空旧参考并发零速；定位恢复后用新帧生成同一定位版本内的轨迹。旧帧对应的航点不能跨定位重置直接接替。[跟踪节点](../lightnav_navigation/src/g1_navigation/mpc_tracking/src/forward_path_tracking_node.cpp) · [轨迹接入与速度计算](../lightnav_navigation/src/g1_navigation/mpc_tracking/include/mpc_tracking/forward_tracker.hpp)

## 完成、暂停与取消

| 事件 | 系统处理与可见回执 |
| --- | --- |
| 普通视觉任务返回 `stop=true` | 请求执行器停车，确认后将任务记为完成。 |
| 绑定路线尚未到达，模型先请求停车 | 先停车，保留原任务，用新画面和有效路段继续判断。地图任务只有在同一手机目的地返回有效到达状态、且执行器确认停车后才记为完成。 |
| 等待地图指引或局部定位 | 保留任务标识；等待状态和恢复原因对查询端可见。终端和实时通话能显示状态变化。 |
| 普通换轨或新任务接替 | 同一任务按轮次发布新轨迹。新用户任务另有请求标识，已失效任务的迟到回包无法重新下发轨迹。 |
| 手柄接管、会话停止或退出通话 | 取消所属导航、清空剩余轨迹，回报停车结果；手柄回中后需要新的导航提交。停车未确认时保留相应错误回执。 |

## 验证、运行边界与日志

| 入口 | 能验证什么 |
| --- | --- |
| `./astra realtime --observe-only` | 豆包双向语音、持续视频及只读观测。工具目录移除导航提交。 |
| `./astra realtime --waypoints-only` | 真语音工具调用、当前相机和远端模型的连续航点；预览可在独立桥接实例中只推理，回执能区分是否挂载跟踪器、是否产生运动输出。 |
| `./astra lightnav --preview --source insta360 --rounds 3` | 使用所选里程计和专用预览跟踪器验证图像、模型、时间对齐与换轨。预览话题和取消服务独立，预览跟踪器不发布机身速度。 |
| 正式行走 | `./astra start` 启动配置的采集、定位与工具桥；全景视频由 `./astra insta360 video start` 开启。操作员另行启用 `./astra control --actuate` 和 `./astra motion start --actuate`。 |

`./astra build` 和 `./astra install` 使用机器人部署配置组装 ROS overlay、机载 Python 环境、工具清单和服务。GPU 模型服务独立部署；机载侧负责采集、全景拼接、地图接入、任务调度和闭环控制。CPU 调度区分实时运控、传感器、定位、导航、实时音视频与后台任务。可用 `./astra status`、`./astra motion status`、`./astra cpu status` 核对运行状态。[部署与启动](WORKSPACE_STARTUP.md) · [CPU 调度](../operations/cpu_scheduler/README.md)

任务日志由后台队列自动写入，模型无需调用归档工具。按请求标识关联以下记录，即可分别判断指令生成、模型预测和底层跟踪发生了什么。[归档结构](WORKSPACE_STARTUP.md#自动归档和导航日志) · [逐轮图像与模型输出归档](../astra_tools/agent_harness/lightnav_round.py)

| 审查的问题 | 对应证据 |
| --- | --- |
| 哪个入口发起了任务？ | Astra 工具记录或豆包工具 `call_id`、原任务、地图目标回执、LightNav 的 `request_id`。 |
| 模型这一轮看到、读到了什么？ | `lightnav.round` 中的实际输入 JPEG、`input_sha256`、`capture_stamp_ns`、`task_instruction`、`instruction`、`amap_guidance`。地图绑定、路段版本、是否采用指引可逐轮追溯。 |
| 模型给出了什么？ | 十个相对航点、`waypoint_dt_s`、`stop`、可见性、指点标记图和响应耗时。轮次的 `outcome` 记录发布、丢弃或推理错误。 |
| 机器人执行了什么？ | 同一请求和轨迹代次的跟踪回执、定位版本、拍照与接替位姿、接入进度、期望与实测速度、手柄接管及最终停车回执。原始预测和实际行走可分别核对。 |
