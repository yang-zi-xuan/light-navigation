# G1 部署与使用

旧 G1 的工作区位于 `/home/unitree/Astra Navigation`。G1 #15 的工作区通常位于 `/home/unitree/astra-navigation`。在目标工作区运行以下命令。

## 构建与安装

```bash
./astra build --profile old-g1
./astra install --profile old-g1 --lightnav-env "$PWD/.runtime/old-g1/lightnav.env"
./astra start
./astra status
```

G1 #15 选 `--profile g1-15`。安装时按板卡序列号检查目标，并使用该配置的 Python、ROS overlay、相机和网卡。先用 `./astra install --help` 检查可覆盖的部署参数。用 `--render-only --output-dir /path/to/preview` 可以预览配置和客户端清单。

LightNav 网关从本地环境文件读取。G1 #15 的默认位置是 `~/.config/astra/lightnav.env`。在部署时继续引用已有凭据文件。

```ini
LIGHTNAV_BASE_URL=https://lightnav-renlab.local:8051/v1
LIGHTNAV_API_KEY_FILE=/path/to/authorized-key
LIGHTNAV_CA_FILE=/path/to/lightnav-ca.pem
```

多视角使用独立的 WebSocket 地址和标定文件。两种后端的参数见[多视角配置](../astra_tools/README.md#多视角配置)。

`./astra install` 从同一台机器人配置生成 `.mcp.json`、`.codex/config.toml` 和用户服务定义。重新连接 Astra 后加载已配置的工具。导航默认可用，安装时可用 `--with-voice` 启用语音。

## 相机与工具桥

`./astra phone start` 启动已配置的相机采集和导航工具桥。启用了 Pocket 3 或 Pocket 4 的 G1 会同时采集手机和所选 Pocket 相机。也可以用 `./astra start` 启动采集和工具桥，加 `--voice` 可一并启动语音。用 `./astra logs --follow` 查看日志，`./astra stop` 关闭服务。若同一机器仍在运行上一版独立的手机采集或工具桥用户服务，先结束导航会话，再按原流程停止旧服务并切换。旧 G1 的 LightNav 网关 SSH 隧道属于网关连接，需保持运行。

胸前手机通过 USB 接入 G1，开启 USB 调试并授权，保持手机已解锁。必要时用 `adb install -r releases/phone-gps-helper-latest.apk` 安装辅助应用，并在手机上授予应用和定位权限。胸前普通图为 640×360、10 Hz，`navigation_observe` 可读取普通图、高清图及当前部署配置中的辅助 RGB。G1 #15 使用 [相机配置](../zixuan.yang-dev/sensor_hub/config/sensors_g1_15_navigation.yaml)。Pocket 3 和 Pocket 4 都通过 USB 以网络摄像头模式接入。

旧 G1 在约 30 秒内收不到必需的手机画面时会退出采集。重新接入并授权胸前手机后，在项目根目录运行 `./astra phone start`。

机体诊断使用 `bash spatial_memory/run_body.sh`，见[只读关节和指尖反馈](../spatial_memory/README.md)。用 `./astra cpu status --sample-seconds 10` 查看各核负载与角色调度。安装和策略见[动态 CPU 调度](../operations/cpu_scheduler/README.md)。

## 自动归档和导航日志

新任务默认写入 `.runtime/decision_logs/<来源>/<任务目录>/`。任务目录以北京时间的实际会话启动时间命名，格式为 `YYYY-MM-DD_HH-MM-SS_<任务短标识>`。同一任务在各来源目录下使用同一个目录名、`task_id` 和 `task_started_at_ns`。可通过 `ASTRA_DECISION_LOG_DIR` 设置根目录，已有 `LONGAN_DECISION_LOG_DIR` 配置继续有效。

使用自定义目录时，为工具桥、导航客户端和归档查询服务设置同一个绝对路径。

| 来源目录 | 保存内容 |
| --- | --- |
| `codex/` | Astra 工具的调用参数、结果、回执和返回的相机图像。图片与详细取图记录位于任务目录下的 `提取信息/`。 |
| `doubao/` | 豆包实时会话的工具调用、选帧和媒体统计。按 `call_id`、`request_id` 关联 LightNav 推理和执行回执。 |
| `lightnav/` | 直连终端的指令、取图、提交和停止回执，以及模型的实际输入图、帧时间戳、响应、耗时和预测航点。 |
| `ros_bridge/` | 桥接请求与回执、下发航点、换轨和执行状态。开环参考位置和存在新鲜定位数据时的实测位置分别标记。 |

每次新的导航 MCP 会话或 `./astra lightnav` 进程对应一个任务。宿主复用同一 MCP 连接时，该连接内的工具调用会继续写入同一任务。`./astra call --session` 会复用该会话文件记录的任务。工具桥的服务事件归入 `_service/`。

JSONL 日志由后台线程写入。用 `call_id` 关联工具调用和桥接回执，用 `request_id` 查同一条指令的提交、推理和执行事件，用 `attempt_id` 查单轮推理。`archive_model` 标记记录来源。`lightnav.inference.finished` 中的 `image_paths` 相对于该 JSONL 所在的任务目录，顺序和该轮帧时间戳一致。日志附带的图片随对应 JSONL 分片轮转，`image_archive_status` 记录归档结果。队列满或写入失败时累计丢失计数，导航继续运行。历史平铺日志可直接在 `.runtime/decision_logs/*.jsonl` 查看。

可直接查看文件，也可用 `./astra mcp archive` 启动只读历史查询服务。`archive_overview` 列出任务，`archive_list` 用 `source` 筛选单个来源，`archive_read` 分页读取记录原文，`archive_read_image` 返回归档图片。服务也可读取原有 `.runtime/navigation_maps/` 中的观测及旧版 SQLite。`ASTRA_TASK_ARCHIVE_ROOT` 可指定旧版归档根目录，已有 `VLN_MEMORY_DIR` 和 `VLN_MEMORY_TASK_ID` 配置继续有效。Codex 和 Claude Code 的对话记录见[对话自动归档](../operations/conversation_archive/README.md)。

## 豆包实时通话与 NetNav

在 G1 安装 `astra_tools/requirements-codex.txt` 到部署使用的 MCP Python 环境。实时通话需要语音构建与服务。将豆包 API Key 写入 `~/.config/astra/doubao-api-key`，文件权限设为 `600`。安装参数 `--doubao-api-key-file` 或通话参数 `--api-key-file` 可指定其他私有路径。

```bash
./astra build --profile old-g1 --voice
./astra install --profile old-g1 --with-voice --pocket4
```

旧 G1 安装时按设备选 `--pocket3` 或 `--pocket4`。更换相机型号后按原部署参数重新生成配置，并重新连接导航 MCP 客户端。语音服务、相机采集和实时通话分别启动。

| 用途 | 命令 |
| --- | --- |
| 启动本地语音服务 | `./astra voice start` |
| 采集已配置的相机画面 | `./astra phone start` |
| 测试对话和画面 | `./astra realtime --observe-only` |
| 语音预览 LightNav 航点 | `./astra realtime --waypoints-only` |
| 开启普通通话和云台控制 | `./astra realtime` |

启动实时通话后，对着 G1 麦克风说话。G1 采集已配置的相机画面，通话持续上传当前选中的一路。默认使用手机画面，也可用与设备匹配的 `--source pocket3` 或 `--source pocket4`。说「切到 Pocket 3」「切到 Pocket 4」或「切回手机」可以切换画面。两种 Pocket 共用 `pocket_video` 和 `pocket_set_view`。云台工具支持绝对角和相对角，回传设备已接收的目标及最新读数。

豆包通过 `navigation_observe` 获取选定画面的 `frame_id`，再向 `netnav_submit` 传入短指令和 `frame_ids` 数组。每台物理相机可选一张，普通图和高清图属于同一相机。预览可选手机、Pocket 3 或同时选择两路。画面覆盖已标定的固定相机组且满足时间同步要求时，LightNav 通过原生 WebSocket 联合推理。其他情况按视角分别推理，返回各自的候选航点。

航点预览不需要启动开环执行器。它只运行 LightNav 推理并返回结果，禁用云台控制和导航停止工具。Pocket 3 单图预览按图像关联的云台偏航角将航点换算到机身坐标。当前偏航角由主机接收时间附近的稳定样本估计，换算只考虑平面偏航。缺少关联姿态时，回执仅提供该视角的原始航点。

开环执行器启动后，运行 `./astra realtime` 进行语音导航。行走使用一张可导航的图或满足标定及时间同步要求的相机组。NetNav 依次回报 LightNav 推理、行走或转身结果。用 `./astra netnav turn --degrees ANGLE` 单独试转，正值左转、负值右转，范围为 ±180°。用 `Ctrl+C` 退出通话，并停止该终端发出的导航任务。

## 开环执行和停止

现场操作员在终端运行 `./astra control --actuate` 启动底层运控，再按[手柄操作](../使用说明.md#3-启动行走)选择模式。底层运控和开环执行器均使用已安装的部署配置。现场就绪后，在另一个终端启动开环执行器。

```bash
./astra motion start --actuate
./astra motion status
```

`navigation_observe` 的 RGB 图像条目提供观测令牌。`navigation_submit` 接收令牌数组和指令。单图走 HTTP，已标定的同步相机组走 WebSocket。LightNav 返回十个 `[前向, 左移, 航向]` 航点。开环执行器按每段位移方向和预估机身航向的最短夹角选动作。夹角在左右 45° 以内时，保持航向并直接发送前向和横向速度。超出范围时，先转到位移方向。独立的原地转向按模型给出的航向执行。转向期间执行当前动作，转完后用完成后拍摄的新图规划下一段。平移合速度为 1.2 m/s，时长为距离除以 1.2，新结果可直接接替正在执行的平移轨迹。`navigation_query` 的完成回执表示发令计时结束，Astra 可复查画面确认实际位置。

任务停止使用同一会话的 `navigation_stop`。用 `./astra motion pause` 和 `./astra motion resume` 暂停和恢复运动出口，用 `./astra motion shutdown` 退出执行器。底层运控由现场操作员退出。

工具的参数定义见[导航工具说明](../astra_tools/CODEX.md)。语音配置见 [G1 语音工具](../astra_tools/G1_VOICE.md)。
