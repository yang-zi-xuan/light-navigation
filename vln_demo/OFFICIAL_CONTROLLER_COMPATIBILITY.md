# 官方运控与独立上身能力

官方控制器的速度接口与 `rt/arm_sdk` 是两条不同通路。查询版本、读取状态成功或 DDS 发布成功，都不能证明运动已执行。本机官方配置开放 `ai/802/0` 的原地上身接入，使用 `integration` 模式，由操作员继续验证实际运动效果；状态明确报告 `motion_validated=false`。

## 状态与配置

`navigation_bridge_official.yaml` 的 `loco.walking_fsm_ids` 只决定速度出口。`arm_only_fsm_ids: [802]` 和 `arm_only_fsm_modes: [0]` 独立决定原地上身通路；两份编号列表不能重叠。底层 `LocoConfig` 的上身列表仍默认为空，官方配置显式开放本机状态，不能把 `802` 加入行走列表。

显式配置的上身状态仅在官方 `ai` 模式、FSM 与子模式均匹配时报告 `controller_state=arms_only`。SDK 速度门仍为 `Holding=true`、`Ready=false`，不会发送速度 RPC，包括退出时的零速度。它不切换官方模式，也不释放官方本体运控。

模型侧分别读取 `control.official.arm_sdk_available` 与 `velocity_available`。原地上身可用时，`walking=false`、速度不可用可以同时成立。`scope=stationary` 仅描述验收范围，不是机身静止传感器，也不保证行走中操作的动态稳定性。

手柄、显式暂停、反馈或状态失联仍有优先权。独立上身状态首次 RPC 失败就撤销能力，不沿用上一次成功状态。显式恢复可以清除手臂暂停，但保持速度门关闭；中断的轨迹不会自行续跑。

## 原地接管保护

原地上身通路必须读取带有效 CRC、模式一致且新鲜的官方 `rt/lowcmd`。`arm_sdk.admission_mode: integration` 使用模型关节范围执行原地手臂动作；`qualified` 保留连续 25 秒稳定、0.05 rad 接管锚点及原控制参考的资格检查，也是直接运行 SDK 节点时的默认模式。

接管保留原有 PD 保持力矩：冻结原增益，以原目标误差及速度目标计算前馈；不能直接用实测角和零前馈替换原输出，也不在线追随可能已经混入自身命令的参考。

`integration` 撤去试验用的接管锚点位移上限。目标和轨迹使用模型关节限位及安全余量，关节速度仍不超过模型配置（当前 0.5 rad/s）。接管前仍检查静止状态及原 PD 输出吻合；运动中使用实际 SDK 控制律和实测力矩检查，避免把预期的手臂运动误判成原控制参考漂移。腰部参考、机身活动、官方模式、手柄、暂停及失联保护仍有效。

`control.integration_reference_change_limits` 配置接管后腰部源命令相对接管快照的变化容忍值：目标角 `0.35 rad`（约 20°）、目标速度 `1 rad/s`、前馈力矩 `10 N·m`、Kp `20 N·m/rad`、Kd `2 N·m·s/rad`。它们只放宽 `native_reference_changed` 的比较条件，不改变实际发送的目标、增益和前馈，也不是实际运动许可或物理额定值。`qualified` 和连续稳定检查仍用原阈值。整段配置缺失时回退旧值；存在时五项都必须是有限正数。

状态的 `source_reference_change_limits` 显示当前实际采用的阈值；发生参考变化回交时，`source_reference_change_detail` 保留首次触发的关节、字段、基线、当前值、差值和阈值。状态查询不覆盖这份故障记录。

运动中的跟踪误差和逐关节力矩上限读取共享模型；`qualified` 继续使用原小幅资格阈值。当前配置显式设定 `control.integration_measured_collision_check=false`：`integration` 在接纳轨迹时检查整条路径，执行期间不再计算反馈姿态的保守包络并据此中断。状态报告 `collision_policy=planned_only`、`measured_collision_check_enabled=false`。缺少此配置的旧模型仍保留反馈包络检查，设为 `true` 可恢复；配置必须是布尔值。关节、跟踪误差、速度、力矩、机身活动、失联和人工停止保护仍有效，但这不提供执行期间的几何碰撞检测。

力矩上限来自官方 URDF 的 `limit.effort`，不是通过实机测得的可用负载，也不保证任意姿态的控制效果。两种模式都不会因允许更大位移而提高增益或在线追随原参考修改前馈。

规划先尝试直线和肩前过渡点；受阻时再搜索同一目标的其他关节解和绕行姿态，只移动请求的那只手臂。路径中间点仍逐段检查机身及另一只手臂的碰撞，绕行不以缩小末端包络或穿过躯干为代价。目标本身被包络占用，或在有限搜索内找不到路径时，仍会拒绝，并说明原因。起点已有的模型重叠只允许向外退出；不会因更换中间点而重置这项约束。

原地候选通路的遗留标记阻止重启后直接以权重 1 恢复。显式 `--release-and-exit` 仅连续发布权重 0 的交还帧；它能确认本进程的发布结果，不能代替硬件接管确认。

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

## 因时 DFQ 末端

新增 `inspire_dfq` 选项，原有 `rubber_hand`、`dex3` 及默认值不变。操作员选择官方出口时，可以按实际硬件使用 `--end-effector inspire_dfq`；它只选择末端几何，手指仍由[独立因时工具](INSPIRE_HAND.md)控制。

DFQ 几何来自[宇树官方模型](https://github.com/unitreerobotics/unitree_ros/blob/157ff950351e5f535e03c5d85a16b7d594b3dbcc/robots/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf)和左右手全部 26 个碰撞网格。规划使用腕部坐标系中的 13 个手掌、指节局部胶囊，替换整只手统一半径 15 cm 的胶囊，减少空白区域造成的误判；仍覆盖官方关节限位、mimic 关系和连续采样补偿，保留原有 1 cm 净空余量。共享模型的 `collision_capsules` 同时供 Python 规划器和 C++ 轨迹准入使用，旧末端配置保留原胶囊。新旧几何互不保证包含关系，已有轨迹必须用当前几何重新规划、检查。

掌部虚拟点和原有 TCP 定义不变，仍不是实测抓取 TCP。网格覆盖证明及跨语言回归不能替代实机标定，也不涵盖线缆或额外负载。

固件的具体混合方式、负载、安装和接管参数均会影响实际行为。实机资格记录、包络计算和验收流水保存于忽略的 `.runtime/`；不把未通过的资格测试写成已支持。
