# RH56DFQ 灵巧手

现场动作确认集成板 `if01` 对应右手，`if02` 对应左手，两路设备地址均为 1。Codex 加载[项目配置](../.codex/config.toml)，支持项目级 JSON 的客户端加载[同机配置](../.mcp.json)。每次只用一个手部服务访问这两路串口。如果收到 `controller_in_use`，可继续用原客户端，也可断开原客户端的 `inspire_dfq`、重新连接新客户端的手部工具。用 `inspire_dfq_state` 核对 `actuate` 和所需手的 `available`、`positions`。

| 工具 | 参数与结果 |
|---|---|
| `inspire_dfq_state` | `side` 可为 `left`、`right`、`both`，默认双手。读取实测位置、目标、状态、故障、电流和温度。 |
| `inspire_dfq_move` | 用 `side` 和 `angles` 指定一只手的六轴目标，另填唯一 `request_id` 和 `reason`。设备确认写入后返回。 |
| `inspire_dfq_move_axis` | 用 `side`、`finger` 和 `angle` 指定一只手的单轴目标，另填唯一 `request_id` 和 `reason`。食指需要拇指让路时，`duration_s` 指定每段让路动作的等待时间，默认 2 秒。 |
| `inspire_dfq_stop` | 指定 `side`、唯一 `request_id` 和 `reason`，尝试保持当前实测位置。对于一只手，可再指定 `finger` 保持该轴。回执的 `physical_hold_confirmed` 表示保持已确认。 |
| `inspire_dfq_query` | 按 `request_id` 查看该次请求的写入结果。 |

`angles` 依次为小指、无名指、中指、食指、拇指弯曲、拇指旋转，使用 0–1000 的协议原始值。前五轴从 0 到 1000 表示从收拢端到伸展端。第六轴单独控制拇指侧摆。点按时可用 `inspire_dfq_move_axis` 的 `finger=index` 伸出食指，随后在 `inspire_dfq_state` 的 `positions[3]` 核对实测值。

单轴名称依次为 `pinky`、`ring`、`middle`、`index`、`thumb_bend`、`thumb_rotation`。已有其他轴的电流保护时，可以请求移动一个健康轴。目标轴速度设定高于配置上限时，工具先调低该轴速度并核对寄存器，再写角度。用 `state` 中的 `speed_settings` 和 `configured_speed_limit` 可核对设备设定与程序上限。

收到最终角度写入回执后，`move` 和 `move_axis` 返回 `status=sent`、`reached=null`。查当前指位用 `state` 的 `positions`。需要手指保持当前位置时显式调用 `stop`，以 `physical_hold_confirmed` 核对结果。

每个新目标使用新的 `request_id` 即可发送，即使之前的动作超时、保持未确认或写入结果未知。重复提交相同的请求和 ID 只返回已有回执。客户端丢失回复时，用原 ID 查询那次请求。

## 食指路径规划

`move_axis` 的 `finger=index` 以六轴实测位置为起点。路径有间隙时直接发送食指目标。需要拇指让路时，先发送拇指屈伸或侧摆目标，按本次实测位置确认间隙后再发送食指目标。`planned_steps` 列出计划，`completed_steps` 记录已确认的让路动作。拇指路径检查包含已观测到的过冲余量。找不到路径会返回 `index_path_blocked`。若拇指让路超时、实测路径受阻或触发保护，本次规划结束。下一条独立请求仍可发送。

若起始手形里拇指与食指的几何模型已重叠，规划器会检查伸展拇指能否使两节指骨分开。分块包围盒给出的重叠深度跳变时，它再用整节指骨的外包盒复核脱离趋势，并检查分块包围盒在分开后是否再次相交。拇指让路后，食指整段路径仍须与拇指保持至少 4 毫米的模型间隙。

碰撞几何采用宇树 [G1 DFQ URDF 和 STL](https://github.com/unitreerobotics/unitree_ros/tree/157ff950351e5f535e03c5d85a16b7d594b3dbcc/robots/g1_description) 的连杆和关节。大部分连杆使用包围 STL 三角形分组的有向盒子，拇指近节与手掌凹槽之间使用每 40 个原始单位测算的网格距离，检查时取邻近样点的最小值。角度来自宇树 [仿真换算](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/dds/inspire_dds.py#L116)，实机尚未标定。此检查覆盖手内几何，外物、线缆和运动中的结构形变需要现场验证。

## 反馈与保护

本机两只手静止时会有轴返回 `255`，表示该轴状态未报告。可在 `state` 中同时查看实际角度和目标寄存器。

发送时检查当前固件保护、故障和温度。串口断开或进程退出后，设备仍可能执行已收到的目标。

本机用 `--finger-force 500` 配置左右手各轴的闭合力阈值（约 4.90 N），速度上限为 100。若需调低上限，控制器先写入并核对限值，再发送新角度。若需提高力阈值，控制器在设备确认新角度写入后应用该阈值。调用手指工具时无需填写力值。`inspire_dfq_state` 的 `force_limits` 列出设备当前的六轴设定。启动和查询状态时均不写设备。

该接口只访问手部 Modbus 串口，不接入本体运控。原有手部工具仍可单独使用，但两个手部进程不能同时占用同一串口。
