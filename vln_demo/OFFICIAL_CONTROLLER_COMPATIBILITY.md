# 官方运控与独立上身能力

官方控制器的速度接口与 `rt/arm_sdk` 是两条不同通路。查询版本、读取状态成功或 DDS 发布成功，都不能证明运动已执行。本机官方配置开放 `ai/802/0` 的原地上身接入，使用 `integration` 模式，由操作员继续验证实际运动效果；状态明确报告 `motion_validated=false`。

## 状态与配置

`navigation_bridge_official.yaml` 的 `loco.walking_fsm_ids` 只决定速度出口。`arm_only_fsm_ids: [802]` 和 `arm_only_fsm_modes: [0]` 独立决定原地上身通路；两份编号列表不能重叠。底层 `LocoConfig` 的上身列表仍默认为空，官方配置显式开放本机状态，不能把 `802` 加入行走列表。

显式配置的上身状态仅在官方 `ai` 模式、FSM 与子模式均匹配时报告 `controller_state=arms_only`。SDK 速度门仍为 `Holding=true`、`Ready=false`，不会发送速度 RPC，包括退出时的零速度。它不切换官方模式，也不释放官方本体运控。

模型侧分别读取 `control.official.arm_sdk_available` 与 `velocity_available`。原地上身可用时，`walking=false`、速度不可用可以同时成立。`scope=stationary` 仅描述接入范围，不是机身静止传感器，也不保证行走中操作的动态稳定性。

手柄、显式暂停、反馈或状态失联仍有优先权。独立上身状态首次 RPC 失败就撤销能力，不沿用上一次成功状态。显式恢复可以清除手臂暂停，但保持速度门关闭；中断的轨迹不会自行续跑。

## 原地接管保护

原地上身通路必须读取带有效 CRC、模式一致且新鲜的官方 `rt/lowcmd`。`arm_sdk.admission_mode: integration` 使用模型关节范围执行原地手臂动作；`qualified` 保留连续 25 秒稳定、0.05 rad 接管锚点及原控制参考的资格检查，也是直接运行 SDK 节点时的默认模式。

接管保留原有 PD 保持力矩：冻结原增益，以原目标误差及速度目标计算前馈；不能直接用实测角和零前馈替换原输出，也不在线追随可能已经混入自身命令的参考。

`integration` 撤去试验用的接管锚点位移上限。目标和轨迹使用模型关节限位及安全余量，关节速度仍不超过模型配置（当前 0.5 rad/s）。接管前仍检查静止状态及原 PD 输出吻合；运动中使用实际 SDK 控制律和实测力矩检查，避免把预期的手臂运动误判成原控制参考漂移。腰部参考、机身活动、官方模式、手柄、暂停及失联保护仍有效。

`control.integration_reference_change_limits` 配置接管后腰部源命令相对接管快照的变化容忍值：目标角 `0.35 rad`（约 20°）、目标速度 `1 rad/s`、前馈力矩 `10 N·m`、Kp `20 N·m/rad`、Kd `2 N·m·s/rad`。它们只放宽 `native_reference_changed` 的比较条件，不改变实际发送的目标、增益和前馈，也不是实际运动许可或物理额定值。`qualified` 和连续稳定检查仍用原阈值。整段配置缺失时回退旧值；存在时五项都必须是有限正数。

状态的 `source_reference_change_limits` 显示当前实际采用的阈值；发生参考变化回交时，`source_reference_change_detail` 保留首次触发的关节、字段、基线、当前值、差值和阈值。状态查询不覆盖这份故障记录。

Integration 的腿部反馈门限由 `control.integration_body_leg_velocity_rad_s` 和 `control.integration_body_leg_displacement_rad` 配置，当前分别为 `0.75 rad/s` 和 `0.40 rad`，按操作员要求由 `0.15/0.08` 各扩大五倍。前者检查每个腿轴的反馈速度绝对值，后者检查相对最初接管快照的累计角差；不向腿部发送运动目标。配置必须显式提供这两项有限正数，缺失时报错，不回退旧阈值。Qualified 及其连续稳定窗口保持原值；机身姿态、IMU、上身、力矩、人工和失联检查仍独立生效。这是工程容忍配置，不是已验证的站姿稳定边界。

Integration 的机身反馈门限也显式配置：`integration_body_roll_pitch_absolute_rad=0.60`（绝对 roll/pitch，原值的两倍）、`integration_body_roll_pitch_change_rad=0.25`（相对最初接管姿态的最短 roll/pitch 角差，原值的五倍）、`integration_body_gyro_norm_rad_s=1.05`（三轴 IMU 角速度欧氏模长，原值的三倍）。三项必须提供有限正数，不兼容缺失字段的旧配置；Qualified 及其连续稳定窗口仍用原值。这些是反馈接受门限，不下发新的机身姿态或速度目标，不代表已完成实机稳定性验证。

运动中的跟踪误差和逐关节力矩上限读取共享模型；`qualified` 继续使用原小幅资格阈值。当前配置显式设定 `control.integration_measured_collision_check=false`：`integration` 在接纳轨迹时检查整条路径，执行期间不再计算反馈姿态的保守包络并据此中断。状态报告 `collision_policy=planned_only`、`measured_collision_check_enabled=false`。缺少此配置的旧模型仍保留反馈包络检查，设为 `true` 可恢复；配置必须是布尔值。关节、跟踪误差、速度、力矩、机身活动、失联和人工停止保护仍有效，但这不提供执行期间的几何碰撞检测。

力矩上限来自官方 URDF 的 `limit.effort`，不是通过实机测得的可用负载，也不保证任意姿态的控制效果。两种模式都不会因允许更大位移而提高增益或在线追随原参考修改前馈。

规划先尝试直线和肩前过渡点；受阻时再搜索同一目标的其他关节解和绕行姿态，只移动请求的那只手臂。路径中间点仍逐段检查机身及另一只手臂的碰撞，绕行不以缩小末端包络或穿过躯干为代价。目标本身被包络占用，或在有限搜索内找不到路径时，仍会拒绝，并说明原因。起点已有的模型重叠只允许向外退出；不会因更换中间点而重置这项约束。

原地候选通路的遗留标记阻止重启后直接以权重 1 恢复。显式 `--release-and-exit` 仅连续发布权重 0 的交还帧；它能确认本进程的发布结果，不能代替硬件接管确认。

## 保护清单与数值来源

以下是仓库配置和实现中的保护，不代表运行中的二进制已经更新，也不代表硬件运动已经验证。`Integration`、`Qualified` 是本工程的准入策略；`ArmsOnly` 也是本工程能力枚举。这里把“工程设定”“官方示例参数”和“官方 URDF 模型限额”分别标明，不能把其中任一类统一称为官方安全值。

数值对应[共享模型配置](../lidar_navigation/src/g1_navigation/navigation_bridge/config/g1_arm_model.json)、[执行核心](../lidar_navigation/src/g1_navigation/navigation_bridge/include/navigation_bridge/arm_outlet_core.hpp)、[接管与恢复辅助逻辑](../lidar_navigation/src/g1_navigation/navigation_bridge/include/navigation_bridge/arm_sdk_startup.hpp)及[规划器](agent_harness/arm_plan.py)。实际运行实例采用什么配置，应读取该实例的 `protection_limits`，不能只根据当前源码推断。

轨迹容纳预算为 128 点、180 秒，下列五项搜索预算为原值两倍。Integration 的腿部和机身反馈门限见下表；起点匹配、到位、跟踪、上身速度、力矩、数据新鲜度和人工停止门限保持原值。部分既往尝试在目标轨迹尚未发送时已经进入故障或得到 `unknown` 响应；未知响应不能确定是哪一道保护触发，也不能把放宽接受门限作为兼容性或实机稳定性已经验证的证据。

### 边界、有效性与机身状态

表中的 native 接管、身体稳定和 PD 检查均针对原地 `ArmsOnly` 通路；原 Walking 通路沿用其自身规则。

| 类别 | 检查与当前值 | 适用范围 | 出处与解释 |
| --- | --- | --- | --- |
| 关节范围 | 共享模型每个关节的原范围两端各收 `0.03 rad`；轨迹只含双臂 14 轴，腰部保持接管角 | 两模式均检查轨迹；Integration 还检查实测角处于模型范围 | 原范围转录自模型；`0.03` 余量是工程值，不是放宽限位的许可 |
| 角度有效性 | 17 轴角度及相关速度、力矩必须有限；基础角度 sanity 为绝对值不超过 `6.3 rad` | 两模式，接管及运动中 | 工程有效性检查；`6.3` 不是允许动作范围，模型限位仍独立检查 |
| 轨迹关节速度 | 最大 `0.5 rad/s`；规划按其 `0.8` 倍定时，输出每拍另限步长 | 两模式，轨迹准入和执行 | `0.5` 来自[官方 arm7 示例](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/g1/high_level/g1_arm7_sdk_dds_example.cpp)的 `max_joint_velocity`，是示例值；`0.8` 是工程余量 |
| 工具点速度 | 默认 `0.15 m/s`、上限 `0.3 m/s`；超过上限会限速并回报 | Python 规划器，两模式 | 工程值；按实际关节插值曲线计算时长和全段速度界，回执平均速度可能更低 |
| 接管前关节速度 | 全部上身 17 轴实测速度绝对值不超过 `0.15 rad/s` | 两模式原地接管前；Qualified 原地运动中仍使用此值 | 工程静止准入值；Integration 运动中改用模型 `0.5 rad/s`，不把正常臂运动继续当成接管前静止状态 |
| 力矩上限 | Integration：腰 yaw/roll/pitch 为 `88/35/35 N·m`，肩、肘、腕 roll 为 `25 N·m`，腕 pitch/yaw 为 `5 N·m`；Qualified：所有腕轴 `3 N·m`，其余 `5 N·m` | 两模式检查实际 SDK 输出预测力矩；Integration 另检查实测力矩，接管前还检查原 PD 控制律 | Integration 数值取自[官方 DFQ URDF](https://github.com/unitreerobotics/unitree_ros/blob/157ff950351e5f535e03c5d85a16b7d594b3dbcc/robots/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf)的 `limit.effort`，属于模型限额，不是本机连续负载验收；Qualified 的 `3/5` 是工程试验值 |
| LowState 完整性 | CRC 有效、tick 严格递增；允许正常 uint32 回绕 | 两模式及探针 | CRC 算法按官方 SDK；递增 tick 接受策略是工程有效性门。重复、倒退或坏 CRC 包不覆盖有效快照，也不刷新时间戳 |
| native 帧合法性 | `rt/lowcmd` CRC 有效；`mode_pr/mode_machine` 与有效 LowState 一致；17 个 motor.mode 均为 `1` | 两模式原地接管及运动中 | 帧定义来自 SDK；把这些条件组合成接受门是工程策略。只订阅本体命令，不建立 `rt/lowcmd` 发布器 |
| native 与反馈新鲜度 | 各不超过 `0.1 s`；两者本机接收时间差不超过 `0.005 s` | 两模式原地通路 | 工程值；5 ms 是本机接收时间配对检查，不是官方跨源时钟同步保证 |
| 通用反馈与状态期限 | LowState 暂停推进门 `0.1 s`，原通用失联回交门 `1 s`，导航出口 IPC 状态期限 `2 s` | 两模式；原地 native 通路会先被上述 `0.1 s` 新鲜度门拦截 | 工程值；不能把原地失联容忍理解为可继续用旧反馈 1 秒 |
| 腿部速度 | 12 个腿关节各自 `abs(dq)`：Integration `≤0.75 rad/s`，Qualified `≤0.15 rad/s` | 原地接管及运动中 | 工程反馈接受门；Integration 按操作员要求扩大五倍，不是腿电机速度指令或额定值 |
| 机身角速度 | IMU 三轴角速度模长：Integration `≤1.05 rad/s`，Qualified `≤0.35 rad/s` | 原地接管及运动中 | 工程反馈接受门；Integration 扩大三倍，仍为欧氏模长而非逐轴上限 |
| 绝对姿态 | roll、pitch 各自绝对值：Integration `≤0.60 rad`，Qualified `≤0.30 rad` | 原地接管及运动中 | 工程反馈接受门；Integration 扩大两倍，不新增绝对 yaw 限制 |
| 相对姿态 | roll、pitch 相对最初接管快照的最短角差：Integration `≤0.25 rad`，Qualified `≤0.05 rad` | 原地接管后 | 工程反馈接受门；Integration 扩大五倍，锚点不逐帧重置 |
| 腿部位移 | 每个腿关节相对最初接管快照角差：Integration `≤0.40 rad`，Qualified `≤0.08 rad` | 原地接管后 | 工程反馈接受门；Integration 扩大五倍，仍按固定锚点累计，不能逐帧重置；不是腿的机械活动范围 |

上述腿部速度、角速度、绝对姿态和相对机身变化门均逐拍检查，没有持续时间去抖；状态中的 `body_guard_duration_s=0` 表示这一点，不表示关闭保护。

已核对的官方 arm7、XR 源码和 Motion 文档没有给出本机 `ai/802/0` 接管时的腿速、IMU 姿态或时序量化允差。URDF 中手臂 `22/37 rad/s`、腿部 `20/30/32 rad/s` 是逐关节模型速度字段，不能换算成平衡站姿允许的腿部活动或机身倾斜。[官方 XR README](https://github.com/unitreerobotics/xr_teleoperate/blob/main/README.md)仍对整套 `--motion` 遥操作限定 Regular 模式；[Motion 说明](https://github.com/unitreerobotics/xr_teleoperate/wiki/Motion)也没有提供上述站姿允差。原始 `rt/arm_sdk` 的本机接入和整套遥操作支持范围不能互相代替。

### 跟踪、PD、源参考与准入

| 类别 | 检查与当前值 | Integration | Qualified / 来源 |
| --- | --- | --- | --- |
| 模式能力 | 当前新鲜官方状态必须匹配所配置的 `ai/802/0`，与接管时 sink、控制状态、FSM、子模式保持一致 | 原地能力，`walking=false`、速度门关闭 | 同样检查；802 配置是本机工程接入选择，不是官方通用固件保证 |
| 连续稳定资格 | 连续 `25 s`；相对窗口起点 native q/dq/tau/Kp/Kd 差分别不超过 `0.01 rad / 0.05 rad/s / 0.1 N·m / 1e-4 / 1e-4`；实测上身及腿角漂移不超过 `0.03 rad`，roll/pitch 漂移不超过 `0.02 rad` | 不要求满足 25 秒；不伪造已稳定状态 | 要求完整窗口，失效或越界从新窗口计时；全部是工程资格值 |
| 接管锚点 | 相对接管角位移 `0.05 rad` | 已取消该试验范围门，使用模型关节范围 | 保留，工程试验门 |
| native 增益接受上界 | Kp：腰、肩、肘、腕 roll `60`，腕 pitch/yaw `40`；Kd：腰 `3`，双臂 `1.5`；必须为有限正数 | 接管及运动中检查参考帧；实际输出使用接管时冻结的增益 | 同样检查。`60/1.5` 参考 arm7 示例，腕部 `40` 为本工程选择；官方 XR 的另一套增益不等于本工程允许上界或硬件额定值 |
| PD 保持与匹配 | `tau_ff = tau_native + kp*(q_native-q_anchor) + kd*dq_native`；接管前预测力矩与 `tau_est` 差不超过 `0.5 N·m` | 接管前检查；运动中检查冻结的 SDK 输出控制律和实测力矩，跳过旧 native 臂控制律的残差匹配 | 运动中继续原参考匹配；公式与 `0.5` 残差门为工程接管方案，官方未保证固件内部混合完全等价 |
| 原地跟踪 | 实测角与当前命令角误差门：Integration `0.3 rad`、Qualified `0.05 rad` | 原地 native 每拍检查，越界回交；不是等待 0.5 秒才生效 | 同样每拍检查；均为工程值 |
| 原通用跟踪 | 误差 `0.3 rad` 持续超过 `0.5 s` 后停止推进、按实测角保持；累计 `5` 次则回交；连续正常 `2 s` 重置次数 | 不替代原地 native 的逐拍跟踪门 | 原 Walking 路径的工程策略保持原样 |
| 到位 | 原地 native 终点实测误差 `≤0.01 rad`；原 Walking 路径 `≤0.1 rad`；终点等待最多 `1 s` | 保留；命令到终点不等于已到位 | 保留；工程值，不因增加轨迹总时长而扩大到位误差或等待时间 |
| 源参考变化 | 相对接管快照 q/dq/tau/Kp/Kd 差：`0.35 rad / 1 rad/s / 10 N·m / 20 / 2` | 只检查冻结保持的腰部源参考；不重新调整实际输出增益或前馈 | 检查全部 17 轴，仍用稳定资格的 `0.01/0.05/0.1/1e-4/1e-4`；两套均为工程值 |
| 起点一致性 | 新轨迹 `start[14]` 与当前命令角各差不超过 `0.05 rad` | 保留，防止规划期间状态变化后执行旧起点轨迹 | 保留；工程值，不是可执行关节范围 |
| 准入与身份 | 仅 Holding 接纳新轨迹；禁止 released/releasing/engaging/moving 叠加新动作；请求需要 owner/id；同 id 不同内容拒绝 | 保留 | 保留；工程并发与幂等策略 |

### 几何、预算、人工优先与恢复

| 类别 | 当前值或规则 | 范围与解释 |
| --- | --- | --- |
| 几何模型 | DFQ 每手 13 个腕坐标局部胶囊；前臂半径 `0.045 m`、距肘 `0.06 m` 后开始检查；净空余量 `0.01 m`；沿胶囊采样间距 `0.02 m` | 两模式规划和轨迹准入；DFQ 覆盖来自官方网格计算，机身禁入体、前臂估计、余量和离散采样是工程模型，不是物理无碰撞证明 |
| 路径碰撞 | 关节插值检查最大步长 `0.05 rad`；目标臂终点自身碰撞拒绝；初始已有穿透按 `PathClearance` 只允许不加深地退出，数值容差 `0.001 m`，逃出后不能再进入 | Python 规划使用逐臂和完整路径检查，C++ 再做轨迹准入；`0.05 rad` 是采样分辨率，增大它不会扩大可达范围，只会减少检查点 |
| 执行反馈碰撞 | `control.integration_measured_collision_check=false`，`collision_policy=planned_only` | 只关闭 Integration 反馈保守包络导致的几何中断；轨迹准入仍检查。Qualified 行为保持原样，不能宣称执行中具备连续几何碰撞检测 |
| Cartesian 请求 | 仅单臂 left/right；目标模长最多 `2 m`；移动小于 `0.005 m` 拒绝；IK 位置误差容忍 `0.002 m` | 工程输入和数值求解限制，不是机器人 2 米工作空间保证；规划不移动腰或对臂来腾位置 |
| 轨迹容纳预算 | 最多 `128` 点、总时长最多 `180 s`；每段至少 `0.02 s` | 本轮由 64 点/60 秒扩大；只容纳更多或更慢的已检查轨迹，不提高瞬时速度、力矩或误差许可 |
| 搜索预算 | IK 种子 `128`、合法目标解最多 `20`、树搜索 `520` 次、最多 `320` 节点、碰撞查询步预算 `8400` | 本轮五项翻倍；确定性有界搜索，耗尽只表示未在预算内找到路径，不证明不存在路径 |
| 求解步长 | 每次 IK 最多 `40` 次迭代、单步最大 `0.15 rad`；树扩展最大 `0.4 rad`；输出重采样目标步长 `0.15 rad`；shortcut 最多 `2` 轮 | 工程数值预算，所有候选边仍按上述碰撞检查步长验证；这些不是单次动作总位移上限 |
| 控制推进 | 发布 `50 Hz`；加减速时间 `0.25 s`，每拍用于积分的 dt 最多两个控制周期 | 工程调度和限步策略；不靠加快发布频率扩大允许运动 |
| 等待与记录预算 | 工具同步等待最多 `20 s`，更长轨迹返回 executing 后继续 query；core 历史预算 `256` 条，模型会话回执上限 `4096` 条；服务数据报最多 `60000` 字节 | 工程资源预算；20 秒不是物理轨迹超时，也不会因单次工具返回就重复发送动作 |
| 未知回执 | 发送前持久化 pending，结果未知时保留 `arm_outcome_unknown`，查询或停止处理前阻止后续新臂动作；规划结果在 stop 后不得迟到下发 | 工程结果确认和取消围栏，不能把 unknown 当作已执行或完全未执行 |
| 人工输入 | `rt/wirelesscontroller` 与有效 LowState 遥控数据独立；任一摇杆绝对值超过 `0.15`、任意按键或无效输入即获优先；样本有效期 `0.5 s` | 两模式；中性另一来源不能冲掉新鲜人工输入。原地 native 优先回交；原 Walking 动作按既有减速/保持规则处理；不改硬件急停 |
| 暂停、模式与失联 | 显式 Paused、人工优先、官方能力/模式变化和失联继续拦截；原地能力首次 RPC 失败即撤销，不用旧成功刷新有效期 | 两模式；802 不因此被加入速度白名单，也不下发 SetFsm/ReleaseMode 接管本体 |
| 权重与正常回交 | 接管权重渐入 `1 s`，正常回交 `0.8 s`，故障快速回交 `0.2 s`；native 帧头及输出增益、前馈保持会话快照 | 工程值；权重使用官方 `motor_cmd[29].q`，渐变不能替代实测跟踪和控制状态检查 |
| 发布失败与遗留 marker | native Write 失败触发快速回交并粘性保留标记；清除标记须有至少 `10` 个成功零权重帧且成功帧跨度 `≥0.22 s`；50 Hz native 零尾段至少 `12` 帧 | 两模式的原地 native 会话；成功 Write 是发布证据，仍不是硬件已交还的确认 |
| 重启与直接交还 | native 标签或真实 FSM802 遗留标记禁止自动 weight=1 恢复；显式 direct release 只发 weight=0，总期限 `2 s`，有效状态超时或写失败保留标记 | 工程恢复策略；旧 Walking 恢复必须重新确认真实 FSM 为 `500/501/801` 且没有已观测的人工/暂停/802冲突；查询失败不盲接管 |
| 发布器所有权 | 本机 `/tmp/g1_arm_sdk_UID.lock` 独占；仅发布 `rt/arm_sdk`；探针同样需租约且拒绝遗留 marker | 工程进程互斥；不停止或取代官方本体运控，也不能证明排除了不遵守该本机锁的外部发布器 |

## 首次故障诊断

状态顶层的 `protection_limits` 始终列出本实例的原地 native 门限，`scope=stationary_native_pd`；包括准入模式、身体稳定、原地速度和跟踪、新鲜度/配对、力矩与 native 增益上界、关节上下界、源参考容差、轨迹资源预算、到位及回交要求。这不是 Walking 全部运行门限的通用报告，也不代表每个值在每个阶段都生效；例如 `requires_qualified_stability=false` 时，列出的 25 秒不是 Integration 的接管要求，`anchor_limit_rad=null` 表示没有资格锚点范围门。

成功接管后的 native 会话在 core.tick 首次因实时保护退出时，`fault_snapshot` 锁存以下观测。它记录触发保护前的阶段和降权前的权重，查询状态不重新生成，进入 Released 后仍保留；下一次接管被接受时清空。尚未被接受的 engage 拒绝、服务失联或缺少快照不能被解释成某个保护已经触发。纯 SDK 适配层 Write 失败没有同次反馈参数，不生成猜测的原始快照；已有快照仍不覆盖。

| 快照字段 | 含义 |
| --- | --- |
| `reason`、`phase`、`weight` | 首次保护原因、故障前阶段和降权前权重；后续回交变化不覆盖首因 |
| `now_ns`、`feedback_stamp_ns`、`native_stamp_ns`、`status_stamp_ns` | 同次检查使用的本机单调时刻与各数据时间戳，可用于判断新鲜度和配对问题 |
| `q`、`dq`、`tau_est`（各 17 轴）、`leg_q`、`leg_dq`（各 12 轴）、`imu_rpy`、`imu_gyro`（各 3 轴） | 当时原始观测；非有限数组值用 null 表示，不由角差伪造速度，也不证明独立传感器已验证实际运动 |
| `anchor`、`q_cmd`、`leg_anchor`、`imu_rpy_anchor` | 接管及当前受检命令基准，用于区分跟踪误差、腿部位移和机身姿态变化；输出保护处的 `q_cmd` 可能是尚未发布的候选，不能直接当作已发送目标 |
| `fsm_id`、`fsm_mode`、`protection_limits` | 当时观测到的官方状态与完整门限副本，避免用事后改过的配置解释旧故障 |
| 可选 `trigger` | 腿速含 `field=leg_dq`、`motor_index`、实值及门限；腿位移含 `field=leg_q_delta`、`anchor` 和绝对 `delta`。绝对姿态含 `field=imu_rpy`、roll/pitch 轴和实值；相对姿态含 `field=imu_rpy_delta`、轴、锚点与最短角差；角速度含 `field=imu_gyro_norm`、三轴实值和整体 `norm`。这些故障均记录 `limit`；上身速度另含 `joint`、`joint_index`。其他原因仍由 reason、原始数组和门限分析，不能假定每种故障都有该字段 |

快照通过状态接口读取，可由调用方保存；控制线程不额外同步输出整份快照，以免日志背压拖延回交。如果进程退出前没有收集快照，不能事后凭故障码重构原始值。`source_reference_change_detail` 继续单独说明源参考变化，含义不变。诊断不增加回交等待，也不改变上述保护值；`unknown`、DDS Write 成功、收到回执和真实运动到位仍须分别判断。

## 调用与现场验证

构建后可单独验证真实 SDK 发布，无需启动导航：

```bash
bash lidar_navigation/scripts/fusion_control.sh arm-probe 12
```

探针只发送零权重帧，查询前后的官方 `ai/802/0` 状态，报告成功发布次数及 `sdk_call_validated`。它不会调用 `engage`，也不把发布成功报告成运动到位；已有手臂出口或遗留接管标记会阻止探针运行。

操作员现场测试时，使用已有官方入口选择实际末端：

```bash
bash lidar_navigation/scripts/fusion_control.sh start --controller official --end-effector inspire_dfq
bash lidar_navigation/scripts/fusion_control.sh arm-status
```

上身状态应报告 `admission_mode=integration`、`controller.state=arms_only`、`walking=false`。之后可以请求模型范围内的原地手臂动作；实时保护拒绝或中断时会返回具体原因。绕行回执包含实际路径长度和规划方式，不能把目标直线距离当成绕行距离。运动效果仍由操作员验证。

动作时长通过 `robot_arm_move.speed_m_s` 请求末端速度上限，并读取规划回执的 `duration_s` 核对。对既有站姿的左手“前移 0.10 m、上移 0.20 m”，离线重算 `0.02 m/s` 约 14.14 秒，`0.08 m/s` 约 3.96 秒，仍使用原有 0.5 rad/s 关节限速和规划的 0.8 倍余量。此例不需要提高保护阈值；具体新姿态应重规划。`duration_s` 是轨迹时长，接管、规划及实际跟踪到位时间另计，不能承诺从发出请求到实体完成的绝对时限；过不了接管检查时也不能用提速绕过。

## 因时 DFQ 末端

新增 `inspire_dfq` 选项，原有 `rubber_hand`、`dex3` 及默认值不变。操作员选择官方出口时，可以按实际硬件使用 `--end-effector inspire_dfq`；它只选择末端几何，手指仍由[独立因时工具](INSPIRE_HAND.md)控制。

DFQ 几何来自[宇树官方模型](https://github.com/unitreerobotics/unitree_ros/blob/157ff950351e5f535e03c5d85a16b7d594b3dbcc/robots/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf)和左右手全部 26 个碰撞网格。规划使用腕部坐标系中的 13 个手掌、指节局部胶囊，替换整只手统一半径 15 cm 的胶囊，减少空白区域造成的误判；仍覆盖官方关节限位、mimic 关系和连续采样补偿，保留原有 1 cm 净空余量。共享模型的 `collision_capsules` 同时供 Python 规划器和 C++ 轨迹准入使用，旧末端配置保留原胶囊。新旧几何互不保证包含关系，已有轨迹必须用当前几何重新规划、检查。

掌部虚拟点和原有 TCP 定义不变，仍不是实测抓取 TCP。网格覆盖证明及跨语言回归不能替代实机标定，也不涵盖线缆或额外负载。

固件的具体混合方式、负载、安装和接管参数均会影响实际行为。实机资格记录、包络计算和验收流水保存于忽略的 `.runtime/`；不把未通过的资格测试写成已支持。

因时手返回的 `STATUS=255` 尚无已核对的公开定义，不把它解释成健康或可动作状态，也不在本次上身预算调整中绕过手部检查。
