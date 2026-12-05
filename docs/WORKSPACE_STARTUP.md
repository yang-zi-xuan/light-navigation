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

`./astra install` 从同一台机器人配置生成 `.mcp.json`、`.codex/config.toml` 和用户服务定义。重新连接 Astra 后加载新的服务名称。导航默认可用，安装时用 `--with-voice` 和 `--with-archive` 启用语音和任务归档。归档入口 `archive_overview` 可查找原任务 ID 和目录名。

## 相机与工具桥

`./astra start` 默认启动相机与导航工具桥。用 `./astra logs --follow` 查看日志，`./astra stop` 关闭服务。若同一机器仍在运行上一版独立的手机采集或工具桥用户服务，先结束导航会话，再按原流程停止旧服务并切换。旧 G1 的 LightNav 网关 SSH 隧道属于网关连接，需保持运行。

导航指令、LightNav 推理和执行回执保存在工作区的 `.runtime/decision_logs/`。可按 `request_id` 追踪一次任务。字段和文件位置见[导航任务日志](../astra_tools/README.md#导航任务日志)。

胸前手机通过 USB 接入 G1，开启 USB 调试并授权，保持手机已解锁。必要时用 `adb install -r releases/phone-gps-helper-latest.apk` 安装辅助应用，并在手机上授予应用和定位权限。胸前普通图为 640×360、10 Hz，`navigation_observe` 可读取普通图、高清图及当前部署配置中的辅助 RGB。G1 #15 使用 [相机配置](../zixuan.yang-dev/sensor_hub/config/sensors_g1_15_navigation.yaml)。Pocket 4 选择网络摄像头模式后通过 USB 接入。

旧 G1 在约 30 秒内收不到必需画面时会退出采集。重新接入并授权胸前手机后，在项目根目录运行 `./astra start`。

机体诊断使用 `bash spatial_memory/run_body.sh`，见[只读关节和指尖反馈](../spatial_memory/README.md)。用 `./astra cpu status --sample-seconds 10` 查看各核负载与角色调度。安装和策略见[动态 CPU 调度](../operations/cpu_scheduler/README.md)。

## 开环执行和停止

现场操作员按原流程启用底层自研运控及手柄。启动使用部署配置的执行器，`--actuate` 只用于已完成现场准备的运行。

```bash
./astra motion start --actuate
./astra motion status
```

`navigation_observe` 的胸前普通图提供观测 token，`navigation_submit` 用 token 提交局部导航指令。LightNav 返回十个 `[前向, 左移, 航向]` 航点，执行器以 1.2 m/s 发送各段平移目标，发送时长为距离除以 1.2。原地转向使用模型航点的时间间隔。新结果返回后接替正在执行的轨迹。`navigation_query` 的完成回执表示发令计时结束，Astra 可复查画面确认实际位置。

任务停止使用同一会话的 `navigation_stop`。用 `./astra motion pause` 和 `./astra motion resume` 暂停和恢复运动出口，用 `./astra motion shutdown` 退出执行器。底层运控由现场操作员退出。

工具的参数定义见[导航工具说明](../astra_tools/CODEX.md)。语音配置见 [G1 语音工具](../astra_tools/G1_VOICE.md)。
