# G1 启动与使用

机器人工作区通常位于 `/home/unitree/astra-navigation`。已单独部署的旧 G1 使用 `/home/unitree/Astra Navigation`。

## 连接与采集

连接手机热点或使用已配置的有线 SSH。可在机器人上用 `ip -br address` 查看 `wlan0` 地址。手机用 USB 线连接机器人，开启 USB 调试并确认授权。

首次给手机安装导航助手时，可用 `adb install -r releases/phone-gps-helper-latest.apk`。使用时保持手机解锁，并在手机端完成应用和定位权限设置。

```bash
cd /home/unitree/astra-navigation
bash robot_stack.sh start
bash robot_stack.sh status
```

联合入口启动图像采集和 Astra 工具桥。胸前普通图为 640×360、10 Hz，Astra 也能查看配置中的高清图和辅助 RGB。仅采集手机时运行 `bash run_phone_sensors.sh`。同时使用 Pocket 4 时，在相机上选择网络摄像头模式，再运行 `bash run_phone_sensors.sh --pocket4`。

只读的机身关节反馈可以通过 `bash robot_stack.sh body-reload` 启动。语音入口见 [G1 语音工具](vln_demo/G1_VOICE.md)。

需要配置进程 CPU 权重时，见 [动态 CPU 调度](cpu_scheduler/README.md)。

## LightNav 网关

G1 通过 HTTPS 调用 Renlab。工具桥用户服务读取 `~/.config/astra/lightnav.env`，旧 G1 的独立部署读取 `.runtime/old-g1/lightnav.env`。

```ini
LIGHTNAV_BASE_URL=https://lightnav-renlab.local:8051/v1
LIGHTNAV_API_KEY_FILE=/path/to/authorized-key
LIGHTNAV_CA_FILE=/path/to/lightnav-ca.pem
```

首次使用标准工具桥时，运行 `bash vln_demo/run_codex.sh --bridge-service install`。用 `bash vln_demo/run_codex.sh --bridge-service status` 检查状态。

`robot_observe` 取得画面和观测 token，`robot_navigate` 提交子任务。LightNav 返回机身坐标系中十个 `[前向, 左移, 航向]` 航点，执行器用相邻点的差按 1.2 m/s 发送平移速度目标，时长等于距离除以 1.2。原地转向使用模型的航点时间间隔。新结果到达时接替当前计划。计时结束后发零速并报告完成，实际到达可通过画面确认。

## 开环执行与停止

首次部署或源码更新后，构建导航包：

```bash
bash lightnav_navigation/scripts/fusion_control.sh build
```

现场操作员按原流程启用自研运控和手柄，在两个终端依次运行：

```bash
bash hiking_deploy_g1/run_d435_cpp.sh --interface eth0 --nodryrun
bash lightnav_navigation/scripts/fusion_control.sh start --actuate
```

`--no-actuate` 用于观察；没有附带相机选项时，观察由采集和 Astra 工具桥提供。底层运控使用自身的步态、IMU、手柄和急停。1.2 m/s 是发给运控的平移目标，实际行走速度由步态和地面条件决定。

任务停止时使用原会话的 `robot_stop`。入口也提供以下操作：

| 操作 | 命令 |
| --- | --- |
| 暂停运动出口 | `bash lightnav_navigation/scripts/fusion_control.sh pause` |
| 恢复运动出口 | `bash lightnav_navigation/scripts/fusion_control.sh resume` |
| 查看执行状态 | `bash lightnav_navigation/scripts/fusion_control.sh status` |
| 退出导航进程 | `bash lightnav_navigation/scripts/fusion_control.sh shutdown` |

用 `bash robot_stack.sh stop` 停止采集及机体反馈，通过 `bash vln_demo/run_codex.sh --bridge-service stop` 停止标准 Astra 工具桥。底层运控由现场操作员按原流程退出。工具契约见 [CODEX.md](vln_demo/CODEX.md)。
