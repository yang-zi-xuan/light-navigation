# 因时 RH56 灵巧手独立 MCP

这是新增的手指接口，入口为 `agent_harness.inspire_hand_mcp`。它不导入 `RobotRuntime`，不调用官方本体运控服务，不发布 `rt/lowcmd` 或 `rt/arm_sdk`，也不改动原有导航、手臂和手指工具。串口驱动只用 Python 标准库；MCP 使用工程现有的 `mcp`、`jsonschema` 依赖。

当前用户提供的型号是左手 `RH56DFQ-2L`；双手经集成板连接到 G1，单根 USB 在系统中可能暴露多个 UART。首版要求左右手分别占用两个不同的真实串口；同一个真实串口即使配置不同 ID 也会拒绝。USB 设备名或 UART 编号不能证明左右映射，操作员需按接线确认。不要把 USB 转串口芯片的 `bcdDevice` 当成手部固件版本。

## 使用

在本工作区执行以下命令，仅显示 USB/串口清单，不自动选端口：

```bash
cd /home/unitree/astra-navigation/vln_demo
.venv-codex/bin/python -m agent_harness.inspire_hand_mcp --status
```

确认左右实际接线后，使用稳定设备路径读取状态；下面的路径是占位示例，需替换为本机实际值：

```bash
.venv-codex/bin/python -m agent_harness.inspire_hand_mcp \
  --left-port /dev/serial/by-path/LEFT_HAND_UART \
  --right-port /dev/serial/by-path/RIGHT_HAND_UART \
  --left-id 1 --right-id 1 --status
```

以 [config/inspire_hand_mcp.toml.example](config/inspire_hand_mcp.toml.example) 为模板新增独立 MCP 服务。默认只读；无端口配置时仍可连接 MCP、列出工具，并通过状态工具查看设备清单。启用运动必须显式配置所用手的端口并添加 `--actuate`。启动本身不发送动作。串口权限和设备接线由操作员处理；不要为排查此接口启动、停止或替换本体运控服务。

同一手部串口不能同时由本接口和原有官方手部串口桥等进程占用。操作员应先停止占用该串口的手部桥；这不涉及停止机器人本体运控。驱动使用设备锁和 `TIOCEXCL` 阻止后续重复打开，但 `TIOCEXCL` 不能撤销其他进程已经打开的文件描述符，也不能证明端口此前无人占用。

可设置 `--state-dir` 保存请求回执和端口占用信息。应持续使用同一目录，以便连接中断或进程重启后按原 `request_id` 查询。目录一旦存在历史写请求，就绑定对应的左右端口及 ID；更改映射需使用独立回执目录，不应删除旧回执来绕过绑定。尚无写请求历史时允许调整映射。`--force-limit` 与 `--speed-limit` 默认均为原始协议值 `100`，它们不代表 100 N 或 100 rad/s，不能按物理单位使用。

## 四个工具

| 工具 | 参数和行为 |
|---|---|
| `inspire_hand_state` | `side` 为 `left`、`right` 或默认 `both`。读取配置、通信和手部反馈；无端口时只列设备。 |
| `inspire_hand_move` | 必填 `request_id`、`reason`、`side`（单手）、`angles`（六整数），可选 `duration_s`。等待执行结果后返回，检查 `reached`；超时或连接中断后查询原 ID。 |
| `inspire_hand_stop` | 必填 `request_id`、`reason`，`side` 默认 `both`。先取消软件插值，再尝试保持当前实测位置；检查 `physical_hold_confirmed`。 |
| `inspire_hand_query` | 按 `request_id` 查询已有受理、执行、完成或失败结果。 |

角度顺序固定为：**小指、无名指、中指、食指、拇指弯曲、拇指旋转**。`angles` 使用 RH56 协议的原始 `0–1000` 整数，通常 `0` 为闭合端、`1000` 为张开端；它不是关节弧度，也不是 DEX3 七轴角度。每次每轴相对当前实测位置最多变化 `200`；`duration_s` 为 `0.5–15` 秒，默认 `2` 秒。

例如，仅在已确认左手端口、状态有效并启用运动后，下面的请求才有可能执行；角度必须从刚读取的实测位置选取，不能直接照抄此数组：

```json
{"request_id":"left-small-test-001","reason":"左手小幅低速验证","side":"left","angles":[900,900,900,900,900,900],"duration_s":2}
```

写请求使用唯一 `request_id`，格式为 1–80 个英文字母、数字、下划线或连字符。超时或回执未知时，先查询原 ID；换一个新 ID 重发可能造成重复动作。`stop` 仍需工作中的串口和有效反馈；它不是断电、卸力、硬件急停或机器人本体停止。通信失败不能报告为已停止。

`move.reached=true` 和 `stop.physical_hold_confirmed=true` 均要求：反馈无故障、过温或保护态，六轴 `statuses` 全为 `2` 或 `3`，连续两次实测位置差每轴不超过 `5 raw`，且每轴距离目标不超过 `20 raw`。控制器在 `0.75` 秒确认窗口内仅补读反馈，不为确认而重发角度。确认失败会保留未到位或未确认状态，写入 ACK 或瞬间经过目标不算完成。

`stop` 先取消软件插值；若初次读取已发现故障、过温或保护态，就拒绝写入保持角度，返回 `physical_hold_confirmed=false`。`software_cancelled=true` 只表明软件插值已取消，不能证明实体手指已经停止。

未定义的状态值（例如 `255 / 0xFF`）会保留在只读反馈中，`move` 和 `stop` 的硬件写入均被拒绝，错误为 `hand_status_unknown`。不能将它猜作正常、已停止或未使能；需要按实际型号和固件向厂家核对。因时官方上位机的“参数 → 内部参数”可查看固件号和设备 SN，见[官方上位机手册](https://www.inspire-robots.com/d/file/p/2026/09-22/dexterous%20hands.pdf)。

关闭 MCP 连接、退出进程或收到终止信号时，控制器取消剩余软件插值，等待所有在途操作将回执入库后关闭串口，**不会追加保持、归零或卸力写入**。灵巧手可能仍执行最后接收的目标并保持受力；不能将进程退出等同于手指已停止或已卸力。

## 协议依据与验收边界

宇树官方提供 [DFX 串口桥](https://github.com/unitreerobotics/dfx_inspire_service) 和 [DFQ 专用 G1 URDF](https://github.com/unitreerobotics/unitree_ros/blob/master/robots/g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf)。URDF 描述手部几何及联动关节，不是手指硬件驱动。官方 [RH56 通用手册](https://en.inspire-robots.com/wp-content/uploads/2026/09/INSPIRE-ROBOTS-THE-DEXTEROUS-HAND-RH56-SERIES-USER-MANUAL.pdf) 描述 RS485、115200/8N1、`0x11` 读寄存器和 `0x12` 写寄存器协议；角度设置地址为 `1486`，实际角度为 `1546`，每组六轴共 `12` 字节。宇树桥的 [读取实现](https://github.com/unitreerobotics/dfx_inspire_service/blob/master/include/inspire.h) 使用相同地址。

此实现以该协议为依据；**RH56DFQ-2L 的具体硬件、固件和集成板映射仍需实机核对**。通用手册没有公开可用于此型号的固件版本寄存器；成功回包仅证明所读协议有效，不证明软硬件版本完全一致。因时不同产品的力、速度能力不同，不能将 DFX、BFX 或 FTP 的最大参数直接视为这只 DFQ 的实测规格。

实机验收至少应覆盖：端口与左右映射；只读六轴反馈、故障和温度；小幅单手运动及查询完成；软件保持停止；请求重复与重连；运动前后官方运控状态对照。当前代码和模拟测试不能替代上述验收，也不能证明行走时的动态稳定性。原有手臂接口会接管腰与双臂；本独立手指接口不能消除该行为。
