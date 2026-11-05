# navigation_bridge

将当前机体系 `/g1/cmd_vel_ori` 转成 SDK DDS `rt/vln/stick`，由 Longan 底层运控执行。桥不发 LowCmd、不切换运动模式。

- [轴编码、时间与控制契约](../../../docs/G1_NAVIGATION_BRIDGE_DESIGN.md)
- [相对目标兼容接口](../../../docs/G1_RELATIVE_GOAL_QUICKSTART.md)
- [任务队列](WAYPOINT_QUEUE_DESIGN.md)
- [统一运行入口](../../../ASTRA_FUSION.md)

配置在 config/navigation_bridge.yaml。实机使用 `fusion_control.sh start --actuate`；默认 start 只有定位与规划。ROS 与 SDK 两进程使用 IPC v3，必须同版本构建。

手柄、急停、显式暂停/停止与输出互斥保留；owner/session/epoch/generation、manager 心跳和 SDK ready/年龄不作为普通速度许可。不要通过重复启动、替换 socket 或换 owner 绕过接管。

离线测试位于 test，覆盖编码、时间/数值拒绝、手柄、暂停与假 IPC；不以离线通过推断实际运动能力。
