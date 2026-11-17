# 官方运控与独立上身能力

官方控制器的速度接口与 `rt/arm_sdk` 是两条不同通路。查询版本、读取状态成功或 DDS 发布成功，都不能证明运动已执行。本机官方配置开放 `ai/802/0` 的原地上身接入，使用 `integration` 模式，由操作员继续验证实际运动效果；状态明确报告 `motion_validated=false`。

## 状态与配置

`navigation_bridge_official.yaml` 的 `loco.walking_fsm_ids` 只决定速度出口。`arm_only_fsm_ids: [802]` 和 `arm_only_fsm_modes: [0]` 独立决定原地上身通路；两份编号列表不能重叠。底层 `LocoConfig` 的上身列表仍默认为空，官方配置显式开放本机状态，不能把 `802` 加入行走列表。

显式配置的上身状态仅在官方 `ai` 模式、FSM 与子模式均匹配时报告 `controller_state=arms_only`。SDK 速度门仍为 `Holding=true`、`Ready=false`，不会发送速度 RPC，包括退出时的零速度。它不切换官方模式，也不释放官方本体运控。

模型侧分别读取 `control.official.arm_sdk_available` 与 `velocity_available`。原地上身可用时，`walking=false`、速度不可用可以同时成立。`scope=stationary` 仅描述验收范围，不是机身静止传感器，也不保证行走中操作的动态稳定性。

手柄、显式暂停、反馈或状态失联仍有优先权。独立上身状态首次 RPC 失败就撤销能力，不沿用上一次成功状态。显式恢复可以清除手臂暂停，但保持速度门关闭；中断的轨迹不会自行续跑。

## 原地接管保护

原地上身通路必须读取带有效 CRC、模式一致且新鲜的官方 `rt/lowcmd`。`arm_sdk.admission_mode: integration` 只跳过接管前连续 25 秒的参考稳定验收；`qualified` 保留该门槛，也是直接运行 SDK 节点时的默认模式。两种模式都保留接管后的原参考漂移保护。

接管保留原有 PD 保持力矩：冻结原增益，以原目标误差及速度目标计算前馈；不能直接用实测角和零前馈替换原输出，也不在线追随可能已经混入自身命令的参考。

单次接管内所有关节目标都受同一实测锚点约束，累计偏移不超过 0.05 rad。原参考漂移、跟随误差、机身活动、反馈失效或官方状态变化都会触发快速交还。该限制只用于原地小幅资格验证，不授权行走、跑步或 Cartesian 操作。通过这些软件检查仍不能替代本机完整动作验收。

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

上身状态应报告 `admission_mode=integration`、`controller.state=arms_only`、`walking=false`。之后可以请求原地小幅手臂动作；实时保护拒绝或中断时会返回具体原因。运动效果及更大范围的动作仍由操作员验证。

## 因时 DFQ 末端

新增 `inspire_dfq` 选项，原有 `rubber_hand`、`dex3` 及默认值不变。操作员选择官方出口时，可以按实际硬件使用 `--end-effector inspire_dfq`；它只选择末端几何，手指仍由[独立因时工具](INSPIRE_HAND.md)控制。

DFQ 几何来自[宇树官方模型](https://github.com/unitreerobotics/unitree_ros/blob/157ff950351e5f535e03c5d85a16b7d594b3dbcc/robots/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf)和左右手碰撞网格，使用覆盖手指活动范围的保守包络。掌部虚拟点不是实测抓取 TCP；包络可能拒绝部分常见姿态的 Cartesian 路径。不能通过缩小包络或放宽碰撞保护来代替标定，原地小幅关节验收也不能替代 Cartesian 验收。

固件的具体混合方式、负载、安装和接管参数均会影响实际行为。实机资格记录、包络计算和验收流水保存于忽略的 `.runtime/`；不把未通过的资格测试写成已支持。
