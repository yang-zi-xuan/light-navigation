# G1 #15 启动与使用

工作区：`/home/unitree/astra-navigation`。除标明 Windows 的命令外，以下命令均在机器人上执行。手机、雷达、相机和运控各保留一套运行实例。

## 动态 CPU 调度（一次性安装）

使用动态 CPU 权重时，先由操作员安装系统调度服务：

```bash
sudo /usr/bin/python3 /home/unitree/astra-navigation/cpu_scheduler/install.py --user unitree
```

安装后仍使用下文的启动命令，新启动的运控、关键传感器、雷达、手机和工具桥自动归组。调度器不自动重启或接管已有进程；共享相机也要等现有使用者正常退出、下次创建采集进程才生效。没有安装时入口会提示未启用，沿用原启动方式。权重、日志、停用和回退见 [动态 CPU 调度](cpu_scheduler/README.md)。

## 连接电脑

电脑与机器人连接同一个手机热点后，在 Windows PowerShell 中使用已配置的免密 SSH：

```powershell
ssh unitree-new-hotspot
```

网线连接可使用 `ssh unitree-new-wired`，对应 `unitree@192.168.123.164`。VS Code 的 Remote-SSH 选择同一地址，再打开工作区目录。

热点分配的 IP 可能改变。在机器人上用 `ip -br address` 查看 `wlan0` 地址，更新 Windows `%USERPROFILE%\.ssh\config` 中对应 Host 的 `HostName`。上网 Wi-Fi 的变化不需要把机器人控制网卡 `eth0` 改为 `wlan0`。

## 准备手机

手机用数据线连接机器人，开启 USB 调试并在手机上授权。首次安装或更新助手：

```bash
adb install -r /home/unitree/astra-navigation/releases/phone-gps-helper-latest.apk
```

在手机上完成安装确认、允许精确定位，并在应用设置中填写高德 Web 配置。使用时保持手机解锁、导航助手在前台。没有设置目的地时 `idle` 正常；无卫星定位时 GPS 返回无定位。

## 准备 Pocket 4 云台相机

用 USB-C 数据线将 Pocket 4 连接到机器人，开机后在相机屏幕上选择“网络摄像头（Webcam）”。采集配置使用 `device: auto`，按设备名识别 Pocket 4。

`robot_stack.sh start` 默认启动可选的 Pocket 4 采集。Pocket 4 水平角左转为正、俯仰角抬头为正，设备参数保存在采集配置的 `pocket4` 节。

两个 G1 #15 配置均已启用 Pocket 4。修改相机配置后需重新连接导航 MCP，刷新模型工具列表。

## 启动采集与观察

```bash
cd /home/unitree/astra-navigation
bash robot_stack.sh start
bash robot_stack.sh status
bash robot_stack.sh logs
```

这会启动本机雷达驱动、Point-LIO 定位、导航用传感器采集，并启动已有的 Codex 工具桥。**联合入口使用 `--no-actuate`，不启动底层运控或 SDK 运动输出，也不下发目标。** 启动后保持机器人静止，等待定位初始化；是否就绪以状态和日志为准。

默认提供手机普通图 640×360、高清图 1280×720（读取配置为 10 Hz）、GPS、导航信息及已配置的 D435/里程计观测；Pocket 4 作为可选设备启用，自动录制关闭。重复 `start` 会保留已有服务；前台单独采集仍需先在原终端退出。Mid360s 原始点云和 IMU 采集已通过 `astra-mid360s.service` 设置开机自启，进程退出后每 3 秒重启。定位和其他传感器采集通过联合入口启动。雷达服务管理详见 [G1 #15 联合运行](G1_15_STACK.md#mid360s-开机采集与故障恢复)。

只用手机时运行以下命令；入口会先检测并关闭同一 ROS 域中当前用户的已有 sensor_hub 采集实例（包括后台采集服务），清理本工作区残留的手机取流子进程，确认退出后再启动手机采集；清理失败时不会启动新采集：

```bash
cd /home/unitree/astra-navigation
bash run_phone_sensors.sh
```

此入口默认只采集手机图像、GPS 和导航；在原终端按 `Ctrl+C` 退出。

只需要手机与 Pocket 4 时，先将 Pocket 4 设为网络摄像头模式，再使用：

```bash
bash /home/unitree/astra-navigation/run_phone_sensors.sh --pocket4
```

此模式加载 `sensors_phone_pocket4.yaml`，只启动手机与 Pocket 4，沿用现有采集实例的检测和替换流程。

需要同时采集雷达里程计时，使用导航配置和 `run_g1_15_sensors.sh`。D435 已被其他程序独占时，该入口默认移除本次 RealSense 数据流，继续采集手机和里程计。命令末尾加 `--no-depth` 可直接跳过 D435，加 `--require-depth` 可要求相机成功接入。里程计及本次已启用的必需深度流仍受超时检查。完整命令见[日常启动说明](使用说明.md#采集配置)。

需要恢复完整联合采集时，退出上述前台采集后再执行 `bash robot_stack.sh start`；若前台雷达运动模式仍在运行，不要执行该联合启动命令，见下文。

## 启用 LightNav 导航

### 推理服务

LightNav 网关已在 Renlab 的 x86_64 环境上用本地 vLLM 后端验证。G1 Orin NX 通过 HTTPS 调用网关，机载 Codex 工具桥和 ROS Foxy 跟踪器继续使用现有环境。

将实际地址、密钥文件和 CA 文件配置到运行工具桥的环境。G1 通过 mDNS 解析网关主机名。无法解析时，可用当前 Wi-Fi IPv4 覆盖 URL，前提是该地址也出现在 TLS 证书中。默认地址为 `https://lightnav-renlab.local:8051/v1`，默认密钥与 CA 文件位于 `/lightnav-assets/runtime`。systemd 用户服务读取 `~/.config/astra/lightnav.env`，文件格式如下。前台启动时可用相同变量并加上 `export`。

```ini
LIGHTNAV_BASE_URL=https://lightnav-renlab.local:8051/v1
LIGHTNAV_API_KEY_FILE=/path/to/authorized-key
LIGHTNAV_CA_FILE=/path/to/lightnav-ca.pem
```

G1 读取 `/sensors/phone/image_raw` 和 `/Odometry_to_base_link`。手机普通图配置为 640×360、10 Hz，Point-LIO 使用 MID360s 数据计算位姿。机载跟踪器把推理返回的路径交给现有自研运控执行。

### 现场启动

采集和 MID360s 驱动先就绪。如果曾用 `robot_stack.sh start` 启动观察定位，切换运动模式前先退出观察定位单元，保持传感器采集。

```bash
systemctl --user stop astra-lidar-observe.service
```

现场确认站位、手柄和急停。终端一启动原自研底层运控，`--nodryrun` 会启用电机输出。

```bash
cd /home/unitree/astra-navigation/hiking_deploy_g1
./run_d435_cpp.sh --interface eth0 --nodryrun
```

终端二用明确的 `--actuate` 选项启动定位、LightNav 跟踪器和自研运动桥。

```bash
cd /home/unitree/astra-navigation/lidar_navigation
bash scripts/fusion_control.sh start --actuate
```

定位初始化时保持机器人静止。启动脚本发现同一 ROS 域已有定位或运动桥时会报告冲突，应先在对应入口退出。仅运行定位时使用 `--no-actuate`。

## 模型连接

联合入口启动已安装的 `robot-navigation-bridge.service`。首次部署 LightNav 时，运行 `bash vln_demo/run_codex.sh --bridge-service install` 写入本分支的服务定义。通过 `bash vln_demo/run_codex.sh --bridge-service status` 检查状态。

从机器人工作区启动 Codex，客户端读取项目 MCP 配置。`robot_observe` 获取手机图和观测 token，`robot_navigate` 提交文字导航指令，`robot_query` 查询进度。模型工具契约见 [CODEX.md](vln_demo/CODEX.md)。

```bash
bash /home/unitree/astra-navigation/vln_demo/run_codex.sh \
  --backend lightnav --attach ipc:///tmp/longan_codex_bridge.sock
```

语音和空间历史观测由独立 MCP 提供。见 [G1 语音工具](vln_demo/G1_VOICE.md) 和 [空间服务说明](spatial_memory/README.md)。

## 暂停、恢复与关闭

任务结束时在原模型会话调用 `robot_stop`，用回执确认导航取消。手柄接管和急停优先。操作员可在雷达目录按需使用以下命令。

| 操作 | 命令 | 行为 |
| --- | --- | --- |
| 暂停运动出口 | `bash scripts/fusion_control.sh pause` | 锁定自研运动出口 |
| 恢复运动出口 | `bash scripts/fusion_control.sh resume` | 解除软件暂停。确认任务已停止后再恢复 |
| 退出定位导航 | `bash scripts/fusion_control.sh shutdown` | 结束本入口拥有的定位、跟踪器和运动桥 |
| 查看状态 | `bash scripts/fusion_control.sh lifecycle-status` | 查看本入口的进程状态 |
| 重启观察定位 | `bash scripts/fusion_control.sh restart --no-actuate` | 重启本入口的定位会话 |

停止联合入口用 `bash robot_stack.sh stop`。底层运控按现场手柄和原运控终端的停机流程退出。需要关闭模型工具桥时运行 `bash vln_demo/run_codex.sh --bridge-service stop`。

联合服务日志使用 `bash robot_stack.sh logs`，前台程序在各自终端输出。通过 `journalctl --user -u robot-navigation-bridge.service -n 80 -f` 查看工具桥日志。对话归档见 [对话自动归档](conversation_archive/README.md)。

## 切换 Wi-Fi

在任务开始前处理网络，最好保留有线 SSH。查看已保存的连接和地址：

```bash
nmcli -f NAME,TYPE connection show
nmcli connection show --active
ip -br address
```

现有热点连接名为 `astra-phone-hotspot`，实验室连接名为 `renlab-bot_5G`。选择要使用的连接名：

```bash
sudo nmcli --ask connection up id "<已保存连接名>" ifname wlan0
```

连接新网络：

```bash
sudo nmcli --ask device wifi connect "<Wi-Fi名称>" ifname wlan0
```

密码在终端提示时输入；也可用 `sudo nmtui` 编辑网络。切换正在承载 SSH 的 Wi-Fi 会断开连接，完成后用新地址重新连接。

## 三维空间记忆与多位置任务

15 号机的 `robot_stack.sh start` 和 `fusion_control.sh start` 定位分支会准备历史点云、机体关节反馈和本机查询服务。运行中单独应用查询更新用 `bash robot_stack.sh spatial-query-start`。重载后重新取图获得新的 `view_ref`。状态用 `bash robot_stack.sh spatial-status`，机体反馈可用 `bash robot_stack.sh body-reload` 独立重载。

退出定位终端后，点池和查询进程继续保留。用 `bash robot_stack.sh stop` 结束所属空间服务。G1 本机命名位置保存在 `~/.local/share/g1-spatial-tasks`。Windows 可运行独立查询端，使用自己的标记文件。通过 `robot_stack.sh spatial-mcp` 连接。更新工具后，在已有会话中重连空间和导航 MCP 或重新打开会话。见 [空间服务说明](spatial_memory/README.md)。
