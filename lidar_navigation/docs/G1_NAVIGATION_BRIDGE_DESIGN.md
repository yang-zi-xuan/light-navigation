# 导航运动输出桥

桥把 `/g1/cmd_vel_ori` 转成 Unitree `WirelessController_`，通过 DDS `rt/vln/stick` 交给 Longan 运控。它不发布 LowCmd、不切换电机模式，底层策略、手柄和急停仍由既有运控处理。

ROS 适配器 `navigation_bridge_node` 与 SDK 进程 `navigation_bridge_sdk_node` 分离，通过 `/tmp/g1_navigation_bridge.sock` 的 Unix datagram 通信，避免同进程重复建立 Cyclone DDS domain。默认 domain 0；配置在 `navigation_bridge/config/navigation_bridge.yaml`。

## 轴与时间

`CmdVelOri.v_x/v_y` 已在当前机体系中，桥不按 `ori_yaw` 再旋转。轴符号为 `ly=v_x`、`lx=-v_y`、`rx=-v_yaw`，使用 0.15 逆死区和前/后/侧/偏航 `1.0/0.6/0.5/1.57` 编码标尺。跟踪偏航请求上限独立为 0.8 rad/s。

速度订阅 depth 1、best effort、volatile。保留上游 header 倒序、0.25 秒年龄、0.05 秒未来容差和有限值检查，零时间戳沿用兼容行为。SDK 保留 sequence 去重及最后实际速度输出后 0.2 秒断流补零；状态查询和 Enable 不续期。

## 控制与互斥

- 普通有效速度不等待 manager 心跳或 SDK 状态，不按 owner/session/epoch/generation 放行。
- `enabled=false` 明确 Pause 并补零；仅明确 Enable 或人工恢复解除。控制消息断流不改变该开关。
- Clear 在换点/清除旧路径时补零，按 `replacement_goal_id` 去重，不成为普通速度许可。
- WirelessController 与 LowState 手柄输入独立保留 0.5 秒。轴超过 0.15、任意按键或非法轴值优先于自动输出。
- SDK 取得当前用户唯一输出锁，launch 取得 socket 锁；不抢占现有实例或删除他人 socket。
- `bridge_state.ready_is_diagnostic=true`；ready、boot、epoch 和状态年龄仅诊断。

IPC v3 的 Command 为 48 字节，两个桥进程必须同版本构建。实机通过 `fusion_control.sh start --actuate` 启用，不单独拼接第二条输出链。

构建依赖 ROS 2 Foxy、Unitree SDK2、ddsc/ddscxx 和 Threads；SDK 路径用 CMake 参数指定。验证见 `navigation_bridge/test/test_manual_gate.cpp`；ROS 假 IPC 测试用 `RUN_ROS_BRIDGE_SIM_TESTS=1`、隔离 domain 230 和 localhost，不启动 SDK 或硬件。
