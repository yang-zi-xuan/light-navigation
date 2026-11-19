# RH56DFQ 灵巧手

本机工程的 [MCP 配置](../.codex/config.toml) 已绑定集成板的两个串口。现场动作确认 `if01` 对应右手，第二路 `if02` 对应左手。两路设备地址均为 1。Codex 客户端重新连接本工程后会加载这项配置。

| 工具 | 参数与结果 |
|---|---|
| `inspire_dfq_state` | `side` 可为 `left`、`right`、`both`，默认双手。读取实测位置、目标、状态、故障、电流和温度。 |
| `inspire_dfq_move` | `side` 为左或右，另填 `angles`、唯一 `request_id` 和 `reason`。可用 `duration_s` 调整反馈确认等待时间，默认 2 秒。 |
| `inspire_dfq_move_axis` | 用 `finger` 和 `angle` 指定一个轴及其目标。打开食指时，规划可先让开拇指，再移动食指。 |
| `inspire_dfq_stop` | 指定 `side`、唯一 `request_id` 和 `reason`，尝试保持当前实测位置。对于一只手，可再指定 `finger` 保持该轴并处理该轴的未确认回执。回执的 `physical_hold_confirmed` 表示保持已确认。 |
| `inspire_dfq_query` | 按 `request_id` 查看回执，包括设备是否收到和反馈是否到位。 |

`angles` 依次为小指、无名指、中指、食指、拇指弯曲、拇指旋转，使用 0–1000 的协议原始值。增大角度设定通常是张开，每次各轴最多改变 1000。先从 `positions` 取六轴起点，然后只修改需要运动的轴。

单轴名称依次为 `pinky`、`ring`、`middle`、`index`、`thumb_bend`、`thumb_rotation`。已有其他轴的电流保护时，可以请求移动一个健康轴。目标轴速度设定高于配置上限时，工具先调低该轴速度并核对寄存器，再写角度。用 `state` 中的 `speed_settings` 和 `configured_speed_limit` 可核对设备设定与程序上限。

若只想移动无名指，用 `move_axis` 将 `ring` 设为新目标即可。`move` 会更新整手六轴目标。

同一只手还在等待到位时，新的有效移动请求可以替换旧动作。旧动作的回执记为 `status=superseded`。重复提交相同的请求和 `request_id` 只返回已有回执。

到 `duration_s` 截止时仍未到位，工具保存 `status=expired`、`reached=false` 的回执并结束本次动作，不再补发保持指令或重试。此后可用新的 `request_id` 下发新目标。硬件可能继续执行上次写入的目标，直到相应轴收到下一条指令。需要停在当前位置时调用 `stop`，查看 `physical_hold_confirmed`。如果客户端丢失回复，先用原 `request_id` 查询执行结果。

若 `state` 列出 `unresolved_request_ids`，可用 `query` 查看每条回执。对于已写入、但到期未能确认保持的单轴目标，下一条动作会先核对该轴最后的目标寄存器和连续反馈。目标吻合、位置稳定且接近目标、电流为零并通过设备状态检查后，才继续执行。旧回执保留 `physical_hold_confirmed=false`。串口写入结果仍未知时，新动作会报告 `unresolved_hand_motion`。

## 食指路径规划

`move_axis` 的 `finger=index` 以六轴实测位置为起点。食指路径有间隙时直接移动。张开受阻时，搜索拇指屈伸和侧摆目标，每次只发一个轴，随后以实测位置重新检查下一段。拇指路径检查包含已观测到的过冲余量。找不到路径会返回 `index_path_blocked`。`planned_steps` 是计划，`completed_steps` 记录绕行中已确认的动作。`duration_s` 适用于每一段。某段超时、姿态变化或触发设备保护时，本次规划结束，后续各段不再下发。

碰撞几何采用宇树 [G1 DFQ URDF 和 STL](https://github.com/unitreerobotics/unitree_ros/tree/157ff950351e5f535e03c5d85a16b7d594b3dbcc/robots/g1_description) 的连杆和关节。大部分连杆使用包围 STL 三角形分组的有向盒子，拇指近节与手掌凹槽之间使用每 40 个原始单位测算的网格距离，检查时取邻近样点的最小值。角度来自宇树 [仿真换算](https://github.com/unitreerobotics/unitree_sim_isaaclab/blob/main/dds/inspire_dds.py#L116)，实机尚未标定。此检查覆盖手内几何，外物、线缆和运动中的结构形变需要现场验证。

## 反馈与保护

本机两只手静止时会有轴返回 `255`。实际运动中，报告状态的轴会返回正常运动、到位或保护码，其他轴可能继续返回 `255`。接口保留各轴的原始状态。到位要求目标寄存器回读一致，以及连续三次实测位置稳定且接近目标。

收到固件保护、故障或过温时，接口停止这次动作确认并报告错误。电流和原始力反馈用于查看；接口不再以电流数值阈值拒绝动作。串口断开或进程退出后，设备仍可能保留已收到的目标。

本机用 `--finger-force 500` 将左右手各六个轴的闭合力阈值统一设为 500（约 4.90 N），速度上限为 100。控制器在移动前按需写入并核对相应轴的力阈值。调用手指工具时无需填写力值。用 `inspire_dfq_state` 查询两只手，各自的 `force_limits` 列出六个轴的设备回读值。启动和查询状态时均不写设备。

如果提高阈值可能让某个手指执行之前保留的角度目标，先用 `stop` 指定那只手和对应的 `finger`，确认 `physical_hold_confirmed=true` 后再下发新动作。

该接口只访问手部 Modbus 串口，不接入本体运控。原有手部工具仍可单独使用，但两个手部进程不能同时占用同一串口。
