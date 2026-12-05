# 机器人任务接口

Astra 的导航工具使用胸前手机相机和 LightNav。G1 按模型预测的机身相对路点开环执行平移，速度为 1.2 m/s，每段时长按距离计算。设备的启动与运行方式见[仓库启动指南](../docs/WORKSPACE_STARTUP.md)。

连接导航 MCP 后会收到[导航说明](agent_harness/navigation_instructions.md)和当前工具定义。先用 navigation_observe 读取 phone，再把其 observation_token 与当前移动指令交给 navigation_submit。navigation_status 查看取帧、推理和执行状态。navigation_query 的 completed 表示一批路点的执行时间已到，是否到达以画面或现场观察为准。navigation_stop 取消本会话的导航。

JSON CLI 与 MCP 使用相同的五个工具。连续调用时使用同一个 session，以便查询或取消该会话的请求。单次 CLI 调用退出后，已提交的导航仍由桥接进程执行。

在仓库根目录执行 `bash astra call --session <名称> navigation_status '{}'` 可查询执行状态。支持 stdio 的客户端使用 `bash astra mcp navigation` 加载 `astra-navigation`。

## 直接使用 LightNav

相机和工具桥启动后，在仓库根目录执行 `./astra lightnav`。终端接收局部导航指令，从胸前相机取得连续八帧，并将指令交给 LightNav。现场完成运控启动后，由现有执行器执行航点。输入新指令时，新模型结果按现有规则接替正在执行的轨迹。

| 输入 | 用途 |
| --- | --- |
| 导航指令 | 提交任务并显示请求 ID |
| `/status` | 查看相机和当前导航状态 |
| `/query [请求ID]` | 查询回执，省略 ID 时查询本会话最近的请求 |
| `/watch [请求ID]` | 跟踪回执的变化，期间可按 `Ctrl+C` 停止会话并退出 |
| `/stop` | 停止本终端会话的导航 |
| `/exit` 或 `Ctrl+C` | 结束会话并在有任务时请求停止，终端报告停止回执 |

`completed` 表示一批航点的执行计时结束。可用 `/status` 查看任务是否仍活跃，也可观察实际位置。

## LightNav 服务配置

用户服务读取 ~/.config/astra/lightnav.env。参考 [配置示例](config/lightnav.env.example)，指定 HTTPS 地址、CA 文件路径和 API 密钥文件路径。将实际密钥保存在配置指向的独立文件中。

## 导航任务日志

日志保存在项目的 `.runtime/decision_logs/`，格式为 JSONL。可用 `ASTRA_DECISION_LOG_DIR` 设置目录，已有 `LONGAN_DECISION_LOG_DIR` 配置也可继续使用。

| 文件前缀 | 内容 |
| --- | --- |
| `codex_tools-` | Astra 的观测、导航提交与停止回执，按 `source` 区分 MCP 和 CLI |
| `lightnav_console-` | 直连终端的原始指令、提交结果与停止回执，取图失败的指令也会记录 |
| `ros_bridge-` | LightNav 推理尝试和执行状态，包含帧时间戳、推理耗时、航点、换轨和停止结果 |

用 `request_id` 串联提交、推理和执行事件。同一请求的多次推理由尝试 ID 区分。`completed` 表示本次轨迹的发令计时结束。状态轮询和已移除的工具调用省略。推理日志只记录采集时间和结构化航点。Astra 显式观测的原图由任务归档保存。

日志通过有界队列交给后台线程写入。队列拥塞或写入失败时记录丢失计数，导航继续处理。历史日志和原图可在原目录读取。

需要查看 Codex 或 Claude Code 对话的持续归档时，参见[对话自动归档](../operations/conversation_archive/README.md)。

## 任务归档

可选的 `astra-task-archive` 使用 `bash astra mcp archive` 启动。调用 `archive_overview({})` 列出任务，然后通过返回的任务 ID 或目录名调用 `archive_list`。`archive_read` 分页读取原文，`archive_read_image` 返回原始图片。

默认查找当前信息归档和旧版轨迹目录中的 SQLite 归档。可在服务环境中用 `ASTRA_TASK_ARCHIVE_ROOT` 指定归档根目录。原有 `VLN_MEMORY_DIR` 和 `VLN_MEMORY_TASK_ID` 配置可继续将服务限制在一个已存在的 SQLite 任务。
