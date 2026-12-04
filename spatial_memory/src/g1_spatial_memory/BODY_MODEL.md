# 三维视图与 AI 共用的 G1 机体几何

`g1_body_model` 消费实机 G1 的电机关节反馈、空间记忆节点接受的定位姿态和 LIO 的刚体外参。默认以 10 Hz 向 `/spatial_memory/body` 发布 `std_msgs/msg/String`，每条消息内含一个 JSON 快照。坐标单位为 m，关节角为 rad，四元数按 x、y、z、w 排列。实现只进行正运动学、矩阵乘法和线段端点换算，适用于网页渲染与模型查询。[实现](scripts/g1_body_model.py) · [运动学](scripts/body_kinematics.py)

## 模型及配置依据

机上模型文件为 `g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf`。本包数据由 SHA-256 为 `e2b2d6bfe58f6b8d57b9f28df9ad9e5e5d0ea728f562e925b8b1482a902b6ff3` 的模型提取，包括 29 个本体活动关节、头、掌根、雷达、前下视深度相机的固定关节及足底四点。原文件固定关节 `mid360_joint` 和 `d435_joint` 均以 `torso_link` 为父。两只掌根的名称分别为 `L_hand_base_link`、`R_hand_base_link`。索引顺序遵循 Unitree 的 G1JointIndex，0 至 11 为两腿、12 至 14 为腰、15 至 28 为双臂。仅在单位为关节角的 PR 模式接受本体反馈，AB 模式另报状态。手指使用同一 URDF 的 24 个关节，经掌根与各侧六轴反馈相连。[本体参数与许可](config/g1_body_29dof.json) · [手部参数](config/g1_dfq_fingers.json) · [官方关节索引](../../vendor/unitree/unitree_sdk2/example/g1/low_level/g1_ankle_swing_example.cpp)

点云与机体通过 Mid-360 对齐。首先用同一组关节角求 `T_pelvis_link` 和 `T_pelvis_mid360`，再读取 LIO 在已接受定位时刻发布的 TF `T_base_lidar` 及机体位姿 `T_map_base`。这里 `T_A_B` 把 B 系中的坐标变换到 A 系。

```
T_map_link = T_map_base × T_base_lidar × inverse(T_pelvis_mid360) × T_pelvis_link
```

该链保留活动腰部对腿、头与手相对位置的影响。模型中的头部连接原点位于几何外形的下方，显示用头部线段连接两肩中点与 Mid-360。四肢连接实际关节原点，脚掌采用实测模型的足底接触点，胸部和肢体半径属于外形近似。`segments` 供快速显示，碰撞或穿过判定需要经检验的碰撞包络。`d435_link` 仅用于绘制传感器安装位置。胸前手机不属于此坐标链。

## 时间、坐标和返回状态

默认同时观察高频 `/lowstate` 和低频 `/lf/lowstate`，优先采用高频。原生订阅回调按每个样本的 DDS writer GID 区分发布者，观察窗为 350 ms。每路首次使用时要求实际收到前进的设备 tick、PR 模式及 29 个有限角度。

高频话题只有一名实际送样者时，节点可独立使用该来源。该发送者的设备 tick 和完整角度用于更新机体，两个话题在相同 tick 采到的角度差异只参与多发送者仲裁。当多名高频发布者同时送样时，节点以唯一、新鲜的低频发布者作对照。每名高频发布者须与低频在最近 1 s 内至少三个不同设备 tick 上吻合，每次核对机型、模式和全部 29 个角度。相同 tick 下与低频矛盾的发布者退出候选，等待 350 ms 后重新积累匹配证据。按最近八个 50 ms 时间桶内的实际前进样本数选出一名合格发布者。现任候选继续合格时，更换要求另一名候选的前进样本数至少多 50%，且至少多五个样本。高频话题订阅队列的深度为 8，可暂存相邻发布者的同时刻数据。实测与低频对照者仍分别受 350 ms 新鲜度检查约束。实际关节始终取自选中的一份完整数据包。每个话题至多追踪四名实收发布者，每名保留 512 个按 tick 索引的短时槽位，达到容量后标记该路身份歧义。

没有合格高频来源时，节点采用满足新鲜度和单一实收来源要求的低频数据。高频恢复并符合所需证据条件时重新取得优先级。显式指定单个 `joint_topic` 时仅检查该话题；遇到同时送样的多个 GID 时报告来源歧义。切换话题、实收发布者或设备计数器代际时清空旧的姿态配对历史，更新 `feedback_epoch`。[原生订阅](src/joint_reader.cpp) · [来源比对](src/joint_source_tracking.hpp) · [机体输入选择](scripts/joint_feedback_input.py)

节点在同一进程的原生接收回调内保存机器人 ROS 时间、主机单调时间、DDS 源时戳及设备 tick。每 10 ms 将各路最新候选交给机体模型，多次读取同一 tick 保留首次接收时刻。姿态历史最多保留 512 份关节反馈，根据回调接收的 ROS 时间与 LIO 位姿配对，实时配对差上限为 100 ms。控制板设备 tick 与 LIO 位姿使用不同时间域。所报配对差包含 DDS 传输和回调延迟。反馈中断后，最近实测角度在同一身份和会话下最多保留 24 小时。定位仍更新时，用当前接受的定位姿态重新解算各连杆位置。有效期与估计状态见下表。

| 字段 | 语义 |
| --- | --- |
| `frame`、`fresh`、`status` | `ok` 表示位姿、关节与雷达外参均可用于地图系换算。关节有效而定位或外参缺失时，返回 `pelvis` 坐标并给出降级原因。沿用实测关节时返回 `status=held_joints`、`fresh=false`。关节测量超过 24 小时、数据无效或来源冲突时返回空几何。地图位姿缓存另设 10 s 限期，留存角度只供显示和历史查询。 |
| `session`、`pose_ns`、`joint_ns`、`joint_offset_ms`、`joint_tick` | 地图会话、定位源时间、所选关节包的机器人接收时间、两者的有符号毫秒差及设备 tick。纳秒和会话按十进制字符串传输。 |
| `feedback_epoch` | 机体反馈历史的标识。进程启动、历史清空时更新。读取方可用它隔离前后两段反馈。 |
| `links`、`joints_rad` | 按名称给出连杆原点、朝向和 29 轴的关节角。所有连杆姿态均已表达在本条消息的 `frame` 中。 |
| `segments`、`sensors` | 提供显示线段的两端、半径及部位类别，以及 Mid-360、D435i 安装坐标和各自用途。 |
| `sources` | 模型名、校验值、输入话题、对齐来源、基座与雷达的帧名和时间类别。 |

网页和 AI 合并场景时需校验同一地图会话、坐标系及定位时差。断流后即使最后一份 JSON 仍在缓存，也应重新检查接收年龄。原始源格式及字段由[机体节点](scripts/g1_body_model.py)定义。

## 运行与检查

### 15 号机 RH56DFQ 反馈

15 号机现有项目的两路实物接线配置为 FTDI 板 FTBJJUCX 的 if02 接左手、if01 接右手。Modbus 地址均为 1，波特率为 115200。机上每侧的两种 Dex3 状态话题在域 0 中各发现一个发布端，4 秒同时订阅共收到零条消息。直接读取两侧 FC03 寄存器 1546 分别得到六个 0 至 1000 的实测位置。通道顺序为小指、无名指、中指、食指、拇指屈伸、拇指侧摆。状态寄存器 255 表示未报告。原始有符号力数据可用于查看寄存器变化，尚无已标定的接触判断或触觉阵列。目标寄存器 1486 的实测读数有多轴与位置不同。[实测寄存器、接线及 DDS 记录](../../docs/local_spatial_memory/evidence/scene21/dfq-readonly-hands.json)

`hands.left` 和 `hands.right` 各自输出 `status`、`fresh`、`geometry_available`、`positions_raw` 和 `model_joints_rad`。独立线程先向已经运行的共享服务发状态查询。服务报告忙、返回缓存或发生短时断流时，各侧可沿用最近一次实测指位。现场可选的空闲串口模式只读取位置寄存器，沿用实机协议的设备互斥锁，每帧读完释放，有持有者时返回 `serial_busy`。共享服务能返回完整诊断时一并给出相应原始字段。来源 `dfq_fc03_1546` 表示空闲串口读取，`dfq_broker_state` 表示共享服务读取。[反馈实现](scripts/dfq_feedback.py) · [串口交还验证](../../docs/local_spatial_memory/evidence/scene21/dfq-port-handoff.json)

主机记录一次读取的开始和结束时间，用中点作为 `sample_ns`，同时提供 `read_span_ms`。每侧保存最近 16 份实测。在 500 ms 内，测量区间两端与本体参考时间的偏差都在 130 ms 内时，该侧按实时反馈输出 12 个指骨。短时断流或配对超时时，节点最多沿用 24 小时内的实测指位，以本条快照的掌根重新计算指骨，标为 `held=true`、`fresh=false`。原始 `sample_ns` 和读取来源保留，`age_ms` 随时间增长。新实测按配对时刻重新参与解算。四指的掌指关节将原始值从 1000 至 0 线性换算成 0 至 1.7 rad，拇指屈伸为 0 至 0.5 rad，侧摆为 −0.1 至 1.3 rad。其余角度按 URDF mimic 与关节限位计算。每个指骨返回 `position_basis=uncalibrated_encoder_fk`。AI 通过 `get_body_model` 查询六轴读数与模型角度，通过 `locate` 的 `body/<link>` 查询目标的指骨系位置。指骨系查询额外检查手数据与选定地图位姿的时差。[宇树仿真角度换算](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/dds/inspire_dds.py#L93-L103)

12 秒实机影子验证中，双手各读取 71 次，两侧采样间隔中位数均约 171 ms。135 条机体状态有 19 条新鲜地图姿态，其余 116 条标为 `stale_pose`。19 条均成功对齐双手，逐指骨与机上独立 DFQ 规划器换算比对，最大连杆原点偏差 0.79 微米。两者使用相同的名义运动学模型；实机手指与外部量具之间的精度尚未标定。[双手逐帧数据及运动学核对](../../docs/local_spatial_memory/evidence/scene21/dfq-live-fk.json) · [复测程序](test/probe_dfq_feedback.py)

| ROS 参数 | 对应环境变量 | 用途 |
| --- | --- | --- |
| `dfq_left_port`、`dfq_right_port` | `G1_DFQ_LEFT_PORT`、`G1_DFQ_RIGHT_PORT` | 已核对的单侧串口绝对路径。缺省为空，相应侧报告未配置。 |
| `dfq_state_dir` | 通过 ROS 参数设置 | 已有共享服务的状态目录，默认 `~/.local/state/astra-navigation/inspire-dfq`，用于确定本机抽象 Unix 套接字地址。 |
| `dfq_read_idle_serial` | `G1_DFQ_READ_IDLE_SERIAL` | 默认关闭。15 号机设置为 1 时允许在共享服务未运行的情况下执行短 FC03 读事务。 |
| `dfq_driver_dir` | `G1_DFQ_DRIVER_DIR` | 空闲串口模式使用的现有驱动目录，15 号机为 `/home/unitree/astra-navigation/vln_demo`。 |
| `finger_model_file` | 通过 ROS 参数设置 | 同源 URDF 的手指关节参数文件，默认使用包内的 `g1_dfq_fingers.json`。 |

### 本体运行入口

生产会话 `3899241986387742177` 的 MCP 已实测返回左右两组位置和 24 个指骨，同时通过了左右食指中节的独立查询。在运行节点所在进程只读观察 2.2 秒，左右两个物理端口均多次出现驱动互斥锁与打开的设备 FD，随后均回到释放状态。进程之间的竞争与交还另用同机伪终端及同一驱动验证。[生产 MCP 记录](../../docs/local_spatial_memory/evidence/scene21/dfq-production-mcp.json) · [实机物理端口关闭与解锁记录](../../docs/local_spatial_memory/evidence/scene21/dfq-production-serial-leases.json)

在 15 号机上先加载定位和空间记忆的运行环境，同时加载 `/home/unitree/astra-navigation/robot_interfaces_ws/install/setup.bash` 提供的 `unitree_hg/msg/LowState` 接口。MCP 和可视化可以共享同一个正在发布的节点。默认参数如下。

| ROS 参数 | 默认值 | 用途 |
| --- | --- | --- |
| `model_file` | 包内 `config/g1_body_29dof.json` | 从 URDF 提取的机体模型和索引。 |
| `body_hz` | 10.0 | 输出频率，单位 Hz，支持大于零且至多 30。 |
| `joint_topic` | `auto` | 自动优先高频 `/lowstate`，其次为 `/lf/lowstate`。指定任一实际 ROS 话题名时，仅从该话题接收 `unitree_hg/msg/LowState`。 |
| `base_frame`、`lidar_frame` | `g1_base_link`、`livox_frame` | 两个帧必须与当前 LIO 使用的基座及注册雷达一致。 |

```bash
ros2 run g1_spatial_memory g1_body_model
```

若要只使用低频关节流，可给同一入口设置 `--ros-args -p joint_topic:=/lf/lowstate`。节点的 `sources.joint_topic`、`sources.joint_writer_gid` 显示选中的话题和实收发布者；`sources.joint_inputs` 给出每条候选来源的状态。`sources.joint_selection` 列出实收发布者数、与低频匹配的近期 tick 数、近期实际前进样本数及低频对照者 GID。顶层 `joint_tick` 和 `joint_ns` 属于本次姿态选用的样本，`sources.last_input_tick` 和 `sources.last_input_dds_source_ns` 属于最近纳入历史的输入样本。

在已加载环境的另一个终端执行现场交叉核验，节点须已有有效 LIO 位姿。探针默认独立订阅两个关节话题，按输出注明的话题与设备 tick 比较 29 轴，同时按位姿源时间核验 TF。机体节点指定自定义话题时，探针传入相同的 `--joint-topic`。

```bash
python3 src/g1_spatial_memory/test/probe_body_stream.py /tmp/g1-body.json --seconds 6
```

这个测试验证同一时刻的程序链与关节顺序。真实手指接触点精度还取决于实际安装公差、控制器角零偏、时间同步及末端几何，需要用独立位置参照检查。[实时交叉核验探针](test/probe_body_stream.py) · [运动学与异常回归](test/test_body.py)

2026 年 12 月 1 日，15 号实机连续 6 s 发布了 61 条地图系机体状态，覆盖 61 个不同关节 tick。状态间隔中位数为 100.015 ms，关节接收时间与定位源时间的绝对差 P95 为 24.219 ms。另一路订阅收到了其中 59 个相同 tick，29 轴角度的最大差为 5.00 × 10⁻⁸ rad。60 条状态取得了独立的同刻地图到雷达 TF，图中雷达原点的最大坐标差为 7.74 × 10⁻⁷ m。[15 号实机核验记录](../../docs/local_spatial_memory/evidence/spatial-web/body-stream-crosscheck.json)
