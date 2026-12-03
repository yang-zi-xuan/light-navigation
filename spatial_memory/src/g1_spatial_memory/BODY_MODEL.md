# 三维视图与 AI 共用的 G1 机体几何

`g1_body_model` 消费实机 G1 的低频电机反馈、空间记忆节点接受的定位姿态和 LIO 的刚体外参。默认以 10 Hz 向 `/spatial_memory/body` 发布 `std_msgs/msg/String`，每条消息内含一个 JSON 快照。坐标单位为 m，关节角为 rad，四元数按 x、y、z、w 排列。实现只进行正运动学、矩阵乘法和线段端点换算，适用于网页渲染与模型查询。[实现](scripts/g1_body_model.py) · [运动学](scripts/body_kinematics.py)

## 模型及配置依据

机上模型文件为 `g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf`。本包数据由 SHA-256 为 `e2b2d6bfe58f6b8d57b9f28df9ad9e5e5d0ea728f562e925b8b1482a902b6ff3` 的模型提取，包括 29 个本体活动关节、头、掌根、雷达、前下视深度相机的固定关节及足底四点。原文件固定关节 `mid360_joint` 和 `d435_joint` 均以 `torso_link` 为父。两只掌根的名称分别为 `L_hand_base_link`、`R_hand_base_link`。索引顺序遵循 Unitree 的 G1JointIndex，0 至 11 为两腿、12 至 14 为腰、15 至 28 为双臂。仅在单位为关节角的 PR 模式接受本体反馈，AB 模式另报状态。手指使用同一 URDF 的 24 个关节，经掌根与各侧六轴反馈相连。[本体参数与许可](config/g1_body_29dof.json) · [手部参数](config/g1_dfq_fingers.json) · [官方关节索引](../../vendor/unitree/unitree_sdk2/example/g1/low_level/g1_ankle_swing_example.cpp)

点云与机体通过 Mid-360 对齐。首先用同一组关节角求 `T_pelvis_link` 和 `T_pelvis_mid360`，再读取 LIO 在已接受定位时刻发布的 TF `T_base_lidar` 及机体位姿 `T_map_base`。这里 `T_A_B` 把 B 系中的坐标变换到 A 系。

```
T_map_link = T_map_base × T_base_lidar × inverse(T_pelvis_mid360) × T_pelvis_link
```

该链保留活动腰部对腿、头与手相对位置的影响。模型中的头部连接原点位于几何外形的下方，显示用头部线段连接两肩中点与 Mid-360。四肢连接实际关节原点，脚掌采用实测模型的足底接触点，胸部和肢体半径属于外形近似。`segments` 供快速显示，碰撞或穿过判定需要经检验的碰撞包络。`d435_link` 仅用于绘制传感器安装位置。胸前手机不属于此坐标链。

## 时间、坐标和返回状态

关节来自 `/lf/lowstate` 的单一发布者，15 号机当前读取到约 20 Hz。消息包含设备 tick，缺少与 LIO 同域的 ROS 采样时戳。节点记录每次接收的机器人 ROS 时间和单调时间，在最多 512 份反馈中选出最接近当前定位源时刻的一份，保留原始角度和 tick。实时配对差上限为 100 ms，本体反馈的新鲜度门限为 350 ms。短时缺包可沿用最近实测的角度，最多 10 s。定位仍更新时，用当前接受的定位姿态重新解算各连杆位置。重复 tick 保留原始采样时间。时钟回退、机型变化和定位会话切换清空留存。所报时差包含传输与接收延迟，关节实际采样时刻仍需独立核验。

| 字段 | 语义 |
| --- | --- |
| `frame`、`fresh`、`status` | `ok` 表示位姿、关节与雷达外参均可用于地图系换算。关节有效而定位或外参缺失时，返回 `pelvis` 坐标并给出降级原因。沿用实测关节时返回 `status=held_joints`、`fresh=false`。超过 10 s、数据无效或输入多源时返回空几何。 |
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

主机记录一次读取的开始和结束时间，用中点作为 `sample_ns`，同时提供 `read_span_ms`。每侧保存最近 16 份实测。在 500 ms 内，测量区间两端与本体参考时间的偏差都在 130 ms 内时，该侧按实时反馈输出 12 个指骨。短时断流或配对超时时，节点最多沿用 10 s 内的实测指位，以本条快照的掌根重新计算指骨，标为 `held=true`、`fresh=false`。原始 `sample_ns` 和读取来源保留，`age_ms` 随时间增长。新实测按配对时刻重新参与解算。四指的掌指关节将原始值从 1000 至 0 线性换算成 0 至 1.7 rad，拇指屈伸为 0 至 0.5 rad，侧摆为 −0.1 至 1.3 rad。其余角度按 URDF mimic 与关节限位计算。每个指骨返回 `position_basis=uncalibrated_encoder_fk`。AI 通过 `get_body_model` 查询六轴读数与模型角度，通过 `locate` 的 `body/<link>` 查询目标的指骨系位置。指骨系查询额外检查手数据与选定地图位姿的时差。[宇树仿真角度换算](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/dds/inspire_dds.py#L93-L103)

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
| `joint_topic` | `/lf/lowstate` | G1 的 PR 关节反馈。 |
| `base_frame`、`lidar_frame` | `g1_base_link`、`livox_frame` | 两个帧必须与当前 LIO 使用的基座及注册雷达一致。 |

```bash
ros2 run g1_spatial_memory g1_body_model
```

在已加载环境的另一个终端执行现场交叉核验，节点须已有有效 LIO 位姿。探针将模型输出与另一个独立订阅者收到的原始关节包以及 TF 的地图到雷达变换对照，并写出刷新间隔、大小、配对误差和状态统计。

```bash
python3 src/g1_spatial_memory/test/probe_body_stream.py /tmp/g1-body.json --seconds 6
```

这个测试验证同一时刻的程序链与关节顺序。真实手指接触点精度还取决于实际安装公差、控制器角零偏、时间同步及末端几何，需要用独立位置参照检查。[实时交叉核验探针](test/probe_body_stream.py) · [运动学与异常回归](test/test_body.py)

2026 年 12 月 1 日，15 号实机连续 6 s 发布了 61 条地图系机体状态，覆盖 61 个不同关节 tick。状态间隔中位数为 100.015 ms，关节接收时间与定位源时间的绝对差 P95 为 24.219 ms。另一路订阅收到了其中 59 个相同 tick，29 轴角度的最大差为 5.00 × 10⁻⁸ rad。60 条状态取得了独立的同刻地图到雷达 TF，图中雷达原点的最大坐标差为 7.74 × 10⁻⁷ m。[15 号实机核验记录](../../docs/local_spatial_memory/evidence/spatial-web/body-stream-crosscheck.json)
