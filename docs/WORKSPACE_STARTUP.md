# G1 部署与使用

旧 G1 的工作区位于 `/home/unitree/Astra Navigation`。G1 #15 的 LightNav 工作区位于 `/home/unitree/light-nav navigation`。在目标工作区运行以下命令。

## 构建与安装

```bash
./astra build --profile old-g1
./astra install --profile old-g1 --lightnav-env "$PWD/.runtime/old-g1/lightnav.env"
./astra start
./astra status
```

G1 #15 选 `--profile g1-15`。安装时按板卡序列号检查目标，并使用该配置的 Python、ROS overlay、相机和网卡。先用 `./astra install --help` 检查可覆盖的部署参数。用 `--render-only --output-dir /path/to/preview` 可以预览配置和客户端清单。

G1 #15 的开发工作区 `~/astra-navigation` 和 LightNav 共用相机及 ROS 导航资源。接管会检查这个仓库及其已登记的 Git 工作树，按具体启动程序和服务归属识别冲突。在 LightNav 目录运行 `./astra start --takeover --dry-run` 可列出将退出的服务、采集启动器、融合导航启动器和仍在占用电机的控制器。预览退出码为 0 时可以接管，列有阻碍时为 1。

`./astra start --takeover` 先核对现场占用，正常退出已识别的旧工作区资源，复查后启动本项目采集、所选定位和工具桥。检查发现旧运控持有电机时，命令会列出 PID，现场操作员让机器人停稳并在原运控终端正常退出后可重试。原始雷达驱动、其他开发终端及无关任务继续运行。Insta360 按下文单独启动，实机步态仍由操作员启用。

LightNav 网关从本地环境文件读取。G1 #15 的默认位置是 `~/.config/astra/lightnav.env`。在部署时继续引用已有凭据文件。

```ini
LIGHTNAV_BASE_URL=https://lightnav-renlab.local:8051/v1
LIGHTNAV_API_KEY_FILE=/path/to/authorized-key
LIGHTNAV_CA_FILE=/path/to/lightnav-ca.pem
```

LightNav 使用一个持续的原生 WebSocket 会话，默认通过既有 SSH 隧道访问本机环回地址。原生客户端安装依赖见 astra_tools/requirements-lightnav.txt。

`./astra install` 从同一台机器人配置生成 `.mcp.json`、`.codex/config.toml` 和用户服务定义。重新连接 Astra 后加载已配置的工具。导航默认可用，安装时可用 `--with-voice` 启用语音。

## 相机与工具桥

各路采集可独立启动。`./astra phone start` 采集胸前手机，`./astra pocket start` 采集配置的 Pocket。Insta360 使用 `./astra insta360 image start` 和 `./astra insta360 video start`，两者共用一个 USB 会话，停止一路时另一路继续工作。各命令均可使用 `status` 和 `stop`。项目启动命令 `./astra start` 启动已配置的手机、Pocket、定位和工具桥，加 `--voice` 可一并启动语音。旧 G1 的 LightNav 网关继续使用既有 SSH 隧道。

X4 Air 使用官方 Jetson CameraSDK。NVDEC 解码 H.264，VIC 转换像素格式，低优先级 CUDA 流按两枚镜头的工厂标定重投影、融合接缝，NVJPEG 编码 1664×832 全景。图像独开时约 1 Hz，视频启用时约 6 Hz，两路复用同一拼接结果。仅在录制 MP4 时启用 NVENC。可用 `tegrastats --interval 1000` 查看板上 GR3D、温度及内存。[SDK 安装、话题和权限](../zixuan.yang-dev/sensor_hub/README.md)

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
| `ros_bridge/` | 桥接请求与回执、下发航点、换轨和执行状态。跟踪回执记录拍照与换轨位姿、世界系航点、接入位置、当前进度、跟踪器选用的航向、侧移权重，以及机身实测速率与发令速率。 |

每次新的导航 MCP 会话或 `./astra lightnav` 进程对应一个任务。宿主复用同一 MCP 连接时，该连接内的工具调用会继续写入同一任务。`./astra call --session` 会复用该会话文件记录的任务。工具桥的服务事件归入 `_service/`。

JSONL 日志由后台线程写入。用 `call_id` 关联工具调用和桥接回执，用 `request_id` 查同一条指令的提交、推理和执行事件，用 `attempt_id` 查单轮推理。`archive_model` 标记记录来源。`lightnav.round` 中的 `image_paths` 相对于该 JSONL 所在的任务目录，顺序和该轮帧时间戳一致。日志附带的图片随对应 JSONL 分片轮转，`image_archive_status` 记录归档结果。队列满或写入失败时累计丢失计数，导航继续运行。历史平铺日志可直接在 `.runtime/decision_logs/*.jsonl` 查看。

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
| 采集手机或配置的 Pocket | `./astra phone start` 或 `./astra pocket start` |
| 采集 Insta360 视频 | `./astra insta360 video start` |
| 测试对话和画面 | `./astra realtime --observe-only` |
| 语音预览 LightNav 航点 | `./astra realtime --waypoints-only` |
| 开启普通通话和云台控制 | `./astra realtime` |

启动实时通话后，对着 G1 麦克风说话。`./astra realtime` 默认上传 Insta360 的实时全景画面。也可以用 `--source phone`、`--source pocket3` 或 `--source pocket4` 指定起始画面。说「切到影石」「切到 Pocket 3」或「切回手机」可以切换画面。两种 Pocket 共用 `pocket_video` 和 `pocket_set_view`。云台工具支持绝对角和相对角，回传设备已接收的目标及最新读数。

豆包通过 `netnav_submit(instruction)` 提交一次完整任务。语音行走和航点预览默认用 Insta360 的最新全景视频帧。先运行 `./astra insta360 video start` 开启全景采集。通话观看的手机、Pocket 或 Insta360 画面可独立切换。

## 闭环执行、预览和停止

`./astra start` 启动相机、已配置的定位服务与工具桥。通过 `./astra status` 查看服务，通过 `./astra lightnav --preview --rounds 4` 在专用话题上运行无电机输出预览。交互提示接收一条完整指令。指定 `--instruction` 可直接送入文本，`--output PATH` 可保存该次预览的任务目录树。

正式终端和预览均接受 `--source phone` 或 `--source insta360`。全景使用 `./astra insta360 video start` 的连续拼接输出。终端内的 `/source` 显示下一条任务选用的相机，`/source insta360` 和 `/source phone` 改变下一次提交的来源。每个任务固定相机和模型投影方式。当前安装的全景中心已对准机身前方。全景按 G1 收到相机压缩帧的时间对齐所选里程计的位姿，USB 传输引入的延迟会影响运动时的对齐精度。

真机行走由现场操作员分别启用 `./astra control --actuate` 和 `./astra motion start --actuate`。
执行器按拍照时间匹配所选里程计，将累计航点投影到连续定位坐标系，新回包在控制周期整条接替。显式停止或手柄接管清空任务。用 `./astra motion shutdown` 退出执行器。

所选里程计位姿跳变、定位中断或估计器重启时，执行器清空旧轨迹并发零速。终端提示等待定位恢复时，原请求 ID、指令和相机选择仍有效。定位恢复后，LightNav 自动用新的相机画面重新规划；跟踪器接入新轨迹后，终端会提示恢复。等待期间同样可以用 `/stop` 或手柄结束任务。

`./astra odometry status` 查看当前来源。导航任务结束且执行器已退出后，使用 `./astra odometry set body` 或 `./astra odometry set lidar` 切换。雷达模式使用 MID-360 点云、雷达 IMU 和 `/g1/body_odom/lio_velocity` 提供的机身速度辅助观测。机身模式独立使用骨盆 IMU、腿部关节和足底支撑估计，根据腰部关节姿态将结果换算到 `g1_base_link`。两种模式分别维护自己的局部坐标系。
