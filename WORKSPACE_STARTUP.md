# Astra Navigation 工作区启动与维护指南

> 新 G1 #15 的当前启动方式、硬件配置与验证见 [G1_15_STACK.md](G1_15_STACK.md)。下列通用入口须使用该机器的 DDS 配置。

适用目录：`/home/unitree/astra-navigation`。本文供操作员准备系统、切换网络、连接客户端与关闭系统；导航模型只需接收 [CODEX.md](vln_demo/CODEX.md)、当前工具定义和用户任务。

日常顺序是：**准备机器人与原始雷达数据 → 启动底层运控 → 启动手机采集 → 启动雷达导航 → 启动持久工具桥 → 连接模型客户端 → 下发导航任务**。已有对应进程时复用，不能重复启动同一设备的采集或控制。

文中的 Bash 命令由操作员在机器人电脑上执行。启动、联网和维护安排在任务开始前，本文不作为导航模型提示。`<...>` 必须替换为实际值；人工调试示例中的坐标不代表当前机器人位置或可通行目标。

## 1. 各部分负责什么

| 部分 | 目录或入口 | 职责 |
| --- | --- | --- |
| 底层运控 | `hiking_deploy_g1/run_d435_cpp.sh` | 运行已有策略与机器人控制，复用或启动本地共享 D435 深度采集 |
| 手机与传感器采集 | `zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh` | 提供手机画面、GPS、导航信息，以及所选配置启用的传感器流 |
| 雷达导航 | `lidar_navigation/scripts/fusion_control.sh` | 启动本地定位、建图、原生队列、规划与跟踪；默认启用 SDK 输出，`--no-actuate` 显式关闭 |
| 持久工具桥 | `vln_demo/run_codex.sh --bridge-service ...` | 订阅已有数据、转发目标、保存回执；不启动设备或模型 |
| 模型工具接口 | `.codex/config.toml`、`vln_demo/run_codex.sh` | 通过原生 MCP 向模型提供观测和导航工具 |
| 参考资料 | `shared_knowledge/` | 保存地点、入口、外观等静态参考资料 |

模型负责理解任务、选择道路和目标；雷达负责路径规划、局部避障和跟踪。不要另外启动旧 `run_harness.sh` 模型循环，也不用 `zijigan` 启动或恢复导航。

## 2. 第一次使用前准备

### 2.1 环境与设备前提

- 本机已配置 ROS 2 Foxy、CycloneDDS、Unitree 通信环境，以及本工作区的底层 Python 环境和模型资产。`hiking_deploy_g1/setup_g1_foxy.sh` 会加载现有 ROS/DDS 与本地 `.venv`。
- 原始 Livox 发布端提供 `/utlidar/cloud_livox_mid360` 和 `/utlidar/imu_livox_mid360`。新 G1 #15 由 `robot_stack.sh` 调用专属 `start_g1_15_mid360s.sh` 启动独立驱动；Sensor Hub、fusion 和工具桥自身不启动原始驱动。保留本机 Mid360s 网络及 `sensor_input.use_ntp=false`，避免重复转换已经是本机时间的采样戳。
- 手机通过 USB 连接，开启 USB 调试并确认 ADB 授权；已安装导航助手、授予精确定位权限，并准备好手机自身的网络。
- 涉及地图和步行路线时，手机导航助手已配置高德 Web JSAPI Key 与 securityJsCode，保持导航页面前台可见。配置与安装细节见[手机定位与导航](zixuan.yang-dev/phone_gps/README.md)和[Android 助手](zixuan.yang-dev/phone_gps/android-helper/README.md)。
- 所有组件使用一致的 ROS 域与通信配置。雷达默认域为 `0`；单纯切换上网 Wi-Fi 不需要改 ROS 域。

操作员查看手机连接：

```bash
adb devices -l
```

目标设备应显示 `device`；`unauthorized` 表示仍需在手机上确认授权。多手机场景按传感器配置中的 `serial` 指定目标设备。

### 2.2 构建与工具依赖：首次准备或代码更新时执行

已有匹配的环境、模型引擎和构建产物时跳过本节，不必每次启动都重建。下列步骤不是从空白系统安装所有依赖的脚本；各组件完整前提见对应 README。

底层运控与模型引擎：

```bash
cd /home/unitree/astra-navigation/hiking_deploy_g1
source setup_g1_foxy.sh
python instinct_onboard/scripts/build_tensorrt.py --all
cmake -S instinct_onboard/cpp -B instinct_onboard/cpp/build
cmake --build instinct_onboard/cpp/build -j2
```

本地传感器 overlay：

```bash
cd /home/unitree/astra-navigation/zixuan.yang-dev
bash sensor_hub/scripts/build_sensor_hub.sh
```

本地雷达导航 overlay：

```bash
cd /home/unitree/astra-navigation/lidar_navigation
bash scripts/fusion_control.sh build
```

模型工具使用独立的 Python 3.10 以上环境，以下以已安装的 Python 3.11 为例：

```bash
cd /home/unitree/astra-navigation/vln_demo
python3.11 -m venv .venv-codex
.venv-codex/bin/python -m pip install -r requirements-codex.txt
bash run_codex.sh --cli --list-tools
```

启动器优先使用 `.venv-codex`，可用 `VLN_CODEX_PYTHON` 指定工具解释器。ROS Foxy 桥默认使用 `hiking_deploy_g1/.venv/bin/python`，可用 `HIKING_ROS_PYTHON` 指定。不要把这两个环境混为一套；本地工具入口不需要模型 API key。自定义变量须进入实际启动进程的环境：直接运行可继承终端环境，systemd 用户服务不会自动继承当前终端新设置的变量，须单独配置服务环境。

## 3. 日常启动：按顺序使用不同终端

先完成网络和手机准备，再启动下列组件。使用本检出目录的构建与配置；同设备已有实例时先由操作员按原流程处理，不同时运行外部副本。定位初始化期间保持机器人静止。

### 3.1 终端 A：底层运控

实机运控命令：

```bash
cd /home/unitree/astra-navigation/hiking_deploy_g1
./run_d435_cpp.sh --nodryrun
```

启动后等待手柄 `START`，回到默认姿态后由操作员选择所需策略。`L2` 或 `R2` 会立即关闭电机。具体按钮和策略见 [C++ 控制器说明](hiking_deploy_g1/instinct_onboard/cpp/README.md)。

该入口会复用或启动本地共享 D435 深度流，无需再启动另一套 D435 采集。默认配置为 `instinct_onboard/configs/g1_four_policies.yaml`；C++ 与 Python 控制器不能同时控制机器人。

如只需 dry-run，使用下面这条替代命令，不能与上面命令同时运行：

```bash
./run_d435_cpp.sh
```

dry-run 不向真实控制话题发送电机命令，但仍可能采集设备数据；它不是纯离线检查。

### 3.2 终端 B：手机采集

当前 Pocket 3 工具暂禁，日常使用仅手机配置：

```bash
cd /home/unitree/astra-navigation/zixuan.yang-dev
bash sensor_hub/scripts/start_sensor_hub.sh \
  config:="$PWD/sensor_hub/config/sensors.yaml"
```

此配置提供手机普通画面、GPS 和手机导航。`sensors_codex.yaml` 还启用了 Pocket 3 驱动及相关流，不应把它当作纯手机配置照抄。需要手机高清或其他流时，由操作员在任务前准备明确禁用 Pocket 3 的本地配置；不能仅因为工具表存在某个来源就认定它已经启用。

同 ROS 域的正常启动入口有单实例锁；换域也不能让两个副本同时打开同一 USB/ADB 设备。退出本采集使用原终端 `Ctrl+C`。详细说明见 [Sensor Hub](zixuan.yang-dev/sensor_hub/README.md)。

### 3.3 终端 C：雷达导航

实机导航使用：

```bash
cd /home/unitree/astra-navigation/lidar_navigation
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh start --actuate
```

新版雷达默认启用 SDK 运动输出，`--actuate` 保留兼容；底层运控和数据发布端仍需已运行。只需定位、建图和规划时，显式使用 `--no-actuate`：

```bash
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh start --no-actuate
```

`--no-actuate` 时，即使目标受理、状态显示 `tracking`，也不会通过该桥驱动机器人。新机 `robot_stack.sh start` 的 `start_g1_15_observe.sh` 已固定传入这一参数，因此联合采集入口仍不启动 SDK 运动输出。已有本工作区雷达实例时，不要再次启动；需要切换启动模式时，由操作员在原终端退出后再启动。不能把这个流程用于绕过手柄、急停或暂停。

本地执行链为原生 `waypoint_queue` → GCOPTER/MINCO → 前向跟踪器；Codex 兼容层接收目标和提供回执，`navigation_manager` 只汇总观测。定位、规划和跟踪均使用当前工作区安装产物，不加载外部 jiarun 的运行进程或安装目录。启动前检查包和可执行文件是否齐全。

`fusion_control.sh restart [--no-actuate]` 重建本工作区雷达组，`shutdown` 退出该组，`lifecycle-status` 查看管理状态。`restart` 默认启用 SDK 输出，观察模式仍须显式传入 `--no-actuate`；旧地图目标不会自动重发。生命周期说明见 [G1_LIFECYCLE.md](lidar_navigation/docs/G1_LIFECYCLE.md)。

### 3.4 终端 D：持久工具桥

第一次安装用户服务：

```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --bridge-service install
```

`install` 会创建、启用并立即启动 `longan-codex-bridge.service`。已安装但未运行时使用：

```bash
bash run_codex.sh --bridge-service start
```

操作员查看状态：

```bash
bash run_codex.sh --bridge-service status
```

这是 `systemd --user` 服务，连接端点固定为 `ipc:///tmp/longan_codex_bridge.sock`。它只订阅和转发已有能力，不启动传感器、雷达或底层控制器，也不回放运动指令。已经运行时无需重复安装。

### 3.5 连接 Codex 或其他模型客户端

在支持本机 MCP 的客户端中打开本工作区。项目已有 [`.codex/config.toml`](.codex/config.toml)：

```toml
[mcp_servers.longan_robot]
command = "bash"
args = ["/home/unitree/astra-navigation/vln_demo/run_codex.sh", "--backend", "lidar", "--attach", "ipc:///tmp/longan_codex_bridge.sock"]
startup_timeout_sec = 20
tool_timeout_sec = 30
```

Codex 支持在受信项目的 `.codex/config.toml` 中配置 MCP。客户端建立或重新连接后应能看到 `longan_robot`；修改文件不等于当前对话已热挂载工具。配置方式见 [OpenAI 官方 MCP 文档](https://learn.chatgpt.com/docs/extend/mcp?surface=cli)。

若使用已安装的 Codex CLI，可从工作区启动客户端：

```bash
cd /home/unitree/astra-navigation
codex
```

在 Codex CLI 的交互界面输入 `/mcp` 查看连接。IDE 使用其 MCP 配置和重连入口。仅连接客户端不构成导航任务，模型仍需收到明确任务后才发布动作。

其他模型客户端需支持原生 MCP 工具及图片结果，并在能访问本工作区、Python 环境和 IPC 的机器人主机环境执行以下 **STDIO 服务命令**：

```bash
bash /home/unitree/astra-navigation/vln_demo/run_codex.sh \
  --backend lidar --attach ipc:///tmp/longan_codex_bridge.sock
```

这条命令供 MCP 客户端启动，不是聊天程序或整套机器人的一键启动脚本；在普通终端单独运行会等待 MCP 协议输入。`ipc://` 是本机进程通信地址，不能当作远程 HTTP 服务地址。

`--backend lidar` 是本文的导航模式。`direct` 仅用于另行授权的既有直控流程；不能自动切换或与雷达并行输出。受管理的持久桥只支持 `lidar`。

## 4. 修改网络、切换 Wi-Fi、连接新网络

本机有 NetworkManager 的 `nmcli` 和文字界面 `nmtui`；本工作区没有专用 Wi-Fi 切换脚本。以下用于普通个人 Wi-Fi/热点，企业 802.1X 网络需要管理员提供认证参数。

这些操作在导航任务开始前进行。切换承载 SSH 的 Wi-Fi 会断开远程终端，应在本机终端或独立有线管理连接下操作。无需先断开旧网络再连接新网络。

### 4.1 查看网卡、已保存连接和 IP

```bash
nmcli device status
nmcli connection show --active
nmcli -f NAME,UUID,TYPE,DEVICE connection show
ip -br address
ip route
```

本机整理时无线接口为 `wlan0`、有线接口为 `eth0`；以实际查询结果为准。**连接名**是保存的配置名称，**SSID**是无线网络名称，两者不一定相同。下面的 `wlan0` 按实际接口替换。

### 4.2 打开无线并扫描

```bash
sudo nmcli radio wifi on
nmcli device wifi list ifname wlan0 --rescan yes
```

### 4.3 切换到已经保存的网络

```bash
sudo nmcli --ask connection up id "<已保存连接名>" ifname wlan0
```

### 4.4 连接并保存一个新网络

```bash
sudo nmcli --ask device wifi connect "<Wi-Fi名称SSID>" \
  ifname wlan0 name "<要保存的连接名>"
```

`--ask` 在终端提示输入密码，避免把真实密码写进命令历史或本文。首次连接隐藏网络时：

```bash
sudo nmcli --ask device wifi connect "<隐藏Wi-Fi名称SSID>" \
  ifname wlan0 name "<要保存的连接名>" hidden yes
```

### 4.5 修改密码、SSID、连接名和自动连接设置

修改密码可打开文字界面：

```bash
sudo nmtui
```

选择“编辑连接”，选中对应 Wi-Fi，修改密码或 SSID 并保存，再使用 `nmcli --ask connection up` 激活。也可用 `sudo nmtui-edit` 直接进入编辑界面。

其他常用修改命令如下，按需要单独选择执行：

```bash
# 修改配置对应的无线网络名称
sudo nmcli connection modify "<连接名>" wifi.ssid "<新的SSID>"

# 修改保存的配置名称
sudo nmcli connection modify "<原连接名>" connection.id "<新连接名>"

# 允许自动连接；数值越大，自动选择时越优先
sudo nmcli connection modify "<连接名>" \
  connection.autoconnect yes connection.autoconnect-priority 20

# 不再自动连接某个旧网络
sudo nmcli connection modify "<旧连接名>" connection.autoconnect no

# 激活修改后的配置
sudo nmcli --ask connection up id "<修改后的连接名>" ifname wlan0
```

如果只是新增另一处场地的网络，使用新增连接方式保留旧配置。明确需要忘记某网络时才删除保存的配置：

```bash
sudo nmcli connection delete id "<要删除的连接名>"
```

完成后用 `nmcli connection show --active` 和 `ip -br address` 查看结果。参数以本机 `nmcli ... --help` 为准，另见 [NetworkManager 官方 nmcli 手册](https://networkmanager.dev/docs/api/latest/nmcli.html)。

### 4.6 换 Wi-Fi 后，项目哪些地址需要改

| 链路 | 与 Wi-Fi 切换的关系 |
| --- | --- |
| SSH/远程 IDE | 无线 IP 可能改变，需要用新地址重新连接 |
| 机器人有线控制 | 导航桥默认 `dds.network_interface: eth0`，应与底层控制器接口一致；不因换上网 Wi-Fi 而改成 `wlan0` |
| ROS/CycloneDDS | 按已有机器人通信配置运行；单纯换 Wi-Fi 不顺带修改 ROS 域或 DDS 配置 |
| Codex 工具桥 | `ipc:///tmp/longan_codex_bridge.sock` 是本机地址，无需改成新无线 IP |
| 共享深度 | 默认 `tcp://127.0.0.1:5557` 是本机地址，不随无线 IP 改变 |
| 手机相机与导航读取 | 默认走 USB/ADB，无需填写手机无线 IP |
| 手机地图联网 | 手机需要自己的可用网络；修改机器人 Wi-Fi 不会同步修改手机 Wi-Fi |

依据：[导航桥配置](lidar_navigation/src/g1_navigation/navigation_bridge/config/navigation_bridge.yaml)、[ROS 环境脚本](hiking_deploy_g1/setup_g1_foxy.sh)、[手机相机说明](zixuan.yang-dev/phone_camera/README.md)。

## 5. 交接给导航模型

新模型只需以下三项：

| 内容 | 交付方式 |
| --- | --- |
| [导航说明 CODEX.md](vln_demo/CODEX.md) | 通过 MCP 初始化说明提供一次；客户端未自动传入时，再读取此文件 |
| 当前工具 schema | 由已连接的 MCP 提供，不要求模型阅读工具源码 |
| 实际用户任务 | 给出目的地、必经入口或道路约束；涉及已有参考资料时附相关索引或路径 |

不要同时粘贴 CODEX 全文和同内容的 MCP 初始化说明。本文与各组件部署文档供操作员使用，无需交给导航模型。

可将用户任务写成：

```text
请按当前导航说明和已挂载工具，完成以下任务：
目的地：<实际目的地>。
必须遵守的入口、道路或其他任务约束：<实际约束，没有则省略>。
相关参考资料：<任务需要的索引或原图路径，没有则省略>。
```

## 6. 人工 CLI 调试

人工查看全部参数、单次调试可使用 JSON CLI：

```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --cli --list-tools
bash run_codex.sh --cli --session manual01 robot_status '{"detail":true}'
```

人工发布米制目标、查询和结束的语法示例（坐标仍须由实际任务确定）：

```bash
bash run_codex.sh --cli --session manual01 robot_goal '{"x":12,"y":3,"request_id":"manual01_goal01","reason":"前往已确认目标"}'
bash run_codex.sh --cli --session manual01 robot_query '{"request_id":"manual01_goal01"}'
bash run_codex.sh --cli --session manual01 robot_stop '{"reason":"人工任务结束"}'
```

这些分别在需要派发、查询、结束时执行，不是依次运行就算完成任务。多轮 CLI 始终保持同一个 `--session`。MCP owner 与 CLI session 不是同一个身份，不能交替用于同一运动任务，也不能用新 CLI 会话的 stop 冒充停止原 MCP 任务。CLI 退出不会停止已受理运动。

CLI 的图像结果只返回文件路径；导航模型必须使用原生 MCP 观测，不能将 CLI 当作替代取图通道。

## 7. 正常结束、暂停和关闭

1. 在发布任务的原 MCP 会话中显式调用 `robot_stop({"reason":"任务结束"})`，并按真实回执报告结果。人工 CLI 任务则使用原 `--session` 调用 stop。
2. 操作员如需保留建图但暂停自动输出，使用下面的 `pause`。
3. 如需关闭本工作区雷达组，在 `lidar_navigation` 下执行 `bash scripts/fusion_control.sh shutdown`；采集在原启动终端按 `Ctrl+C`，底层运控按既有手柄与停机流程处理。
4. 无需继续提供工具时，再停止持久工具桥。

```bash
cd /home/unitree/astra-navigation/lidar_navigation
bash scripts/fusion_control.sh pause
```

`fusion_control.sh stop` 等同 `pause`，不会退出雷达进程。只有操作员明确恢复时才执行：

```bash
bash scripts/fusion_control.sh resume
```

该命令不是导航模型的恢复接口，且有效手柄输入仍优先。操作员需要持续查看雷达状态可用 `bash scripts/fusion_control.sh status`，它会持续输出，按 `Ctrl+C` 结束查看。

停止工具桥：

```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --bridge-service stop
```

退出客户端、断开 SSH、关闭终端或停止工具桥，都不能代替原任务会话的显式 `robot_stop`。异常断连时不能仅凭客户端退出宣称机器人已停。

## 8. 文件位置与维护边界

| 位置 | 内容 |
| --- | --- |
| `.runtime/codex/<session>/` | 人工 CLI 会话和回执状态；可由 `--state-dir` 或 `LONGAN_CODEX_STATE_DIR` 指定其他目录 |
| `.runtime/navigation_maps/<北京时间任务目录>/提取信息/` | 工具实际返回的手机普通/高清图、导航地图/全屏截图及调用JSON |
| `.runtime/navigation_maps/<北京时间任务目录>/决策/` | 目标派发后异步保存的雷达原图、目标标注图和 JSON 回执 |
| `.runtime/navigation_maps/.tasks/*.task` | 任务 ID 与目录的持久映射，供手机和雷达归档在重启后复用同一目录 |
| `shared_knowledge/images/` | 本地静态参考图片 |
| `shared_knowledge/documents/索引.md` | 用户参考资料的名称、路径与用途 |

新任务目录由工具在首次归档分配时按北京时间（Asia/Shanghai，UTC+8）自动命名为 `YYYY-MM-DD_HH-MM-SS`，同秒的不同任务依次加 `_02`、`_03` 等后缀。同一任务的手机与雷达归档共用目录；桥重启后通过 `.tasks` 继续复用。已有旧命名任务目录保持原位，不重命名或搬迁；图片和 JSON 文件名仍保留 UTC 时间戳。模型无需命名、补取图片或检查归档。

自定义图片归档目录时，将 `LONGAN_NAVIGATION_ARCHIVE_DIR` 配置到实际工具桥进程环境；受管理的桥须单独设置 systemd 服务环境，仅在终端 export 后执行 `--bridge-service start` 不会自动传入。MCP 任务标识 `LONGAN_NAVIGATION_TASK_ID` 则配置到客户端启动的 MCP 服务进程环境。默认使用上表路径即可；归档不是导航实时观测，模型无需为补归档而重复取图。

本工作区是 Astra Navigation 独立 Git 仓库，不继承老机历史，更新直接提交到 `master` 主分支；检查通过后按 [VERSIONING.md](VERSIONING.md) 做中文正式提交。不要在运行目录切分支或回退代码，不覆盖或重启外部 `/home/unitree/pihai`、`/home/unitree/jiarun/G1_of_Astra_ws`、原始 `zixuan.yang` / `zixuan.yang-dev` 工程。

实际网络密码、API/高德配置、模型资产、图片、录制、日志、build/install 和备份不提交。文档整理不需要重建或重启设备；提交、构建、部署与实机移动是不同操作。具体接口和后续变化以 [AGENTS.md](AGENTS.md)、[CODEX.md](vln_demo/CODEX.md)及对应组件说明为准。
