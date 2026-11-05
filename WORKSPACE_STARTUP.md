# Longan 工作区启动、联网与模型导航指南

> 新 G1 #15 的当前启动方式、硬件配置与验证见 [G1_15_STACK.md](G1_15_STACK.md)。下列通用入口须使用该机器的 DDS 配置。

适用目录：`/home/unitree/astra-navigation`。本文按本工作区现有脚本和工具契约整理，供操作员启动系统、切换网络，以及给新模型交接导航任务使用。

日常顺序是：**准备机器人与原始雷达数据 → 启动底层运控 → 启动手机采集 → 启动雷达导航 → 启动持久工具桥 → 连接模型客户端 → 下发导航任务**。已有对应进程时复用，不能重复启动同一设备的采集或控制。

文中的 Bash 命令由操作员在机器人电脑上执行；标为原生 MCP 的调用由模型通过已挂载工具执行。启动、联网和维护安排在任务开始前，导航模型执行任务时不转入工程排查或重启流程。本文中的 `<...>` 必须替换为实际值；示例坐标不代表当前机器人位置或可通行目标。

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

## 5. 新模型先看什么

| 顺序 | 资料 | 应掌握的内容 |
| --- | --- | --- |
| 1 | [AGENTS.md](AGENTS.md) | 导航准则、工作边界、禁止事项、会话和停止规则 |
| 2 | [vln_demo/CODEX.md](vln_demo/CODEX.md) | 原生观测、工具参数、队列、坐标、回执与完成判断 |
| 3 | 本文第 3、6、7 节 | 操作员已启动什么、怎样发指令、有哪些工具 |
| 按任务需要 | [图片知识库说明](shared_knowledge/README.md)及 `shared_knowledge/documents/索引.md` | 找到相关参考原图并实际查看，理解地点外观或入口 |
| 仅工程维护需要 | [VERSIONING.md](VERSIONING.md)、[工具 schema](vln_demo/agent_harness/codex_tools.py)、[雷达说明](lidar_navigation/ASTRA_FUSION.md) | 版本、实现和部署边界；导航任务中无需通读实现或做排障 |

可将以下内容连同实际目的地交给新模型：

```text
工作区：/home/unitree/astra-navigation。
先读 AGENTS.md 和 vln_demo/CODEX.md，遵守当前原生 longan_robot MCP 工具契约。
操作员负责在任务前启动底层运控、采集、雷达和工具桥。
实时取图直接调用原生 robot_observe，同次接收文字与图片并看图；不用 CLI 路径替代。
若任务涉及已有参考图，读 shared_knowledge 的说明、索引及相关原图；静态图不是实时观测。
用最少必要信息选择有依据的目标；雷达负责规划、避障和跟踪。
运动中继续判断任务进展；路线不变保持目标，向后延长用 robot_append_final。
保持同一 MCP 连接和 owner；新指令使用唯一 request_id。
未知运动结果查询原 request_id，不换 ID 重发，不转入工程排查。
Pocket 3 当前禁用；服从手柄、急停与显式暂停，不重发目标恢复运动。
受理不是到达；整个任务完成或用户停止时显式 robot_stop，并报告真实回执。
本次目的地与必须遵守的道路/入口约束：由用户在此补充。
```

## 6. 模型如何发布导航指令

### 6.1 观测、设置终点、运动中延长、结束

下面是**原生 MCP 工具调用示意，不是 Bash 命令或可直接运行的脚本**。坐标、像素、token 均须来自实际观测或可靠 map 依据；每次新任务、新操作需使用新的唯一 ID。

先获取任务需要的信息：

```text
robot_observe({"sources":["map_overview","phone"],"include_state":true})
```

有可用图片时，同一次结果包含 `TextContent` 和 `ImageContent`；无图或纯文字来源按实际状态返回。`observations[].image_indices` 从 0 对应返回的图片。模型直接看图，不通过 `exec`/CLI 获取路径后再用 `view_image` 代替实时观测。

假设已确认某个目标的 map 坐标，设置第一处终点。以下选择重置原路线：

```text
robot_set_final({"request_id":"walk01_goal01","waypoint_id":"corner_a","x":12,"y":3,"clear_intermediates":true,"reason":"沿已确认道路前往第一处路口"})
```

`clear_intermediates` 必填：`true` 清掉旧中间点；`false` 保留未完成中间点及顺序，正在执行的保留点不中断。有暂存中间点且希望按序启动时，使用 `false`。

移动中获取必要的新信息。路线不变就保留目标；确认下一段目标后，直接追加新终点：

```text
robot_append_final({"request_id":"walk01_extend01","waypoint_id":"corner_b","x":18,"y":6,"reason":"沿同一道路继续前往下一路口"})
```

原路线 `corner_a（终点）` 变成 `corner_a（中间点）→ corner_b（终点）`，已有中间点和当前执行继续保留。该工具不传 `clear_intermediates` 或 `before_id`，不能拆成“替换终点再补点”的多个请求。

需要核实未知结果或取得新的进度时，查询原请求，不固定重复轮询：

```text
robot_query({"request_id":"walk01_extend01"})
```

`accepted` 只表示受理；`command_outcome_unknown` 表示结果未知。结合回执进度与任务所需的新观测确认完成。整个任务完成或用户要求停止时：

```text
robot_stop({"reason":"本次导航任务结束"})
```

`robot_stop` 只传 `reason`。停止回执未知时不能宣称已停。手柄接管、急停或显式暂停时服从停止，不通过新目标、换 owner 或切换后端恢复运动。

### 6.2 单目标、像素目标与中间点

只需替换成单个米制目标并清空原队列时：

```text
robot_goal({"request_id":"single01_goal01","x":12,"y":3,"reason":"前往已确认的单个目标"})
```

如果选择的是本次雷达原图中的像素：

```text
robot_goal_pixel({"request_id":"pixel01_goal01","observation_token":"REPLACE_WITH_RADAR_TOKEN","u":320,"v":240,"reason":"前往雷达原图中已确认的通道目标"})
```

该例的 token、`u,v` 必须替换。只能使用对应 `map_local` / `map_overview` 原图及其原始尺寸绘图区，不能用手机图、缩放后预览图或知识库图片。此工具同样清空队列，不用于延长原路线。

必经入口或道路约束可用少量中间点表达：

```text
robot_add_waypoint({"request_id":"queue01_add01","waypoint_id":"gate","x":8,"y":2,"reason":"需要经过已确认入口"})
robot_remove_waypoints({"request_id":"queue01_remove01","ids":["gate"],"reason":"路线更新后不再需要该入口点"})
```

以上是添加与删除的独立语法例，不是要求连续执行。最多 4 个未完成中间点；无终点时添加的点只暂存。`before_id` 可将新点插在指定中间点之前。删除只能作用于已知未完成中间点，不能删终点；删除当前点会切到下一点。队列 ID 和顺序见 `waypoint_queue`。

`robot_append_final` 会把未完成旧终点也计入中间点容量；容量已满或 ID 冲突时整次拒绝，原路线不变。旧终点已完成则不会再次经过它；无旧终点时直接设新终点并启动暂存点。

### 6.3 坐标与地图的最小规则

- `x,y` 是本次定位会话的 map 绝对坐标，单位米。map `+X` 向图右、`+Y` 向图上，不等于地理东/北或机身前/左。可选 `yaw_deg` 从 map `+X` 逆时针计角。
- map 米制目标与按 ID 编辑不需要 token，也不要求提交前做额外状态查询。图外目标必须有可靠 map 坐标依据；坐标系实际重置后重新建立依据。
- GPS 是 WGS84；手机路线和目标是 GCJ02。两者都不能直接充当 map 坐标，手机像素也不能充当雷达像素。
- 雷达图黑白灰底图来自 `/esdf_map`，橙色叠加 `/dynamic_obstacles` 当前障碍，紫色叠加 `/static_history_obstacles` 已确认 XYZ 历史；颜色表示来源，不表示运动状态。蓝色是已走轨迹，黄色是规划路径，绿色是起点。浅色仅表示规划距离场间隙，不证明实测已知空闲。局部图是机器人中心半径参数 8 米的矩形视口，短边 16 米；总览图保留全局范围，像素目标必须使用对应原图几何与 token。
- 未知不是空闲，画布范围不是规划覆盖。默认规划滚动窗 200×200 米，局部更新 50×50 米，分辨率 0.1 米。显示层发布时间不能代替实际观测时间；来源和年龄按返回字段判断。

## 7. 工具和观测来源速查

当前公开工具共 14 个，包含暂禁的 `robot_camera`。最终参数以[工具定义](vln_demo/agent_harness/codex_tools.py)和当前挂载 schema 为准。

### 7.1 工具表

目标、队列和直控操作均需 `request_id` 与 `reason`；手机写入仅需 `request_id`，不传 `reason`。ID 为 1–80 位字母、数字、下划线或连字符，`reason` 为 1–500 字符。新操作使用新 ID；未知结果保留原 ID。

下表“一组坐标”指 `x,y`，或 `u,v,observation_token`，两组不能混用；各点工具可选 `yaw_deg`。

| 工具 | 主要参数 | 用途与限制 |
| --- | --- | --- |
| `robot_status` | 可选 `detail` | 只读缓存位姿、进度和队列；`true` 附传感器状态，不取图 |
| `robot_observe` | 必填 `sources`；可选 `include_state` | 读取 1–3 个不重复来源，返回文字和原生图片；`include_state=true` 附控制状态 |
| `robot_goal` | `request_id, reason, x, y` | lidar 米制单目标，替换目标并清空队列 |
| `robot_goal_pixel` | `request_id, reason, observation_token, u, v` | lidar 原图像素单目标，替换目标并清空队列 |
| `robot_set_final` | `request_id, reason, waypoint_id, clear_intermediates` 加一组坐标 | 设置终点，显式选择清除或保留中间点 |
| `robot_append_final` | `request_id, reason, waypoint_id` 加一组坐标 | 原子延长路线，保留当前执行，未完成旧终点变中间点 |
| `robot_add_waypoint` | `request_id, reason, waypoint_id` 加一组坐标；可选 `before_id` | 添加必要中间点，最多 4 个；无终点时暂存 |
| `robot_remove_waypoints` | `request_id, reason, ids` | 删除 1–4 个已知未完成中间点，不删除终点 |
| `robot_query` | `request_id` | 查询原运动/队列请求回执和进度，不发送运动，不查手机请求 |
| `robot_stop` | 仅 `reason` | 取消本会话已知运动和队列，不解除急停/暂停，不清手机目标 |
| `robot_move` | `request_id, reason, observation_token, lx, ly, rx, duration_s` | 仅 direct；各轴 [-1,1]，死区 0.15；`lx` 右移、`ly` 前进、`rx` 右转；0.1–5 秒到期归零，轴值不是米/秒 |
| `set_phone_navigation_target` | `request_id, coordinate_system, destination`；可选 `waypoints, start_navigation` | 固定 `coordinate_system="gcj02"`，使用已核验 GCJ02；终点为 `{longitude,latitude,name?}`；最多 8 个有序途经点；默认仅设目标，`start_navigation=true` 请求步行导航，不移动机器人 |
| `set_phone_navigation_view` | `request_id`；可选 `zoom, offset_east_m, offset_north_m, source` | 调整手机地图并返回截图；zoom 为 0.125–8，默认 1；东/北偏移各 ±50000 米，默认 0；source 为 `route_map` 或 `route_screen` |
| `robot_camera` | 当前不得调用 | Pocket 3 暂禁，须用户明确恢复 |

### 7.2 `robot_observe` 的来源

| 来源 | 含义 | 本文手机默认配置下的说明 |
| --- | --- | --- |
| `map_overview` | 雷达全景图 | 来自运行中的雷达，可用于对应 token 的像素选点 |
| `map_local` | 机器人附近局部雷达图 | 同上，不能把图外区域视为已覆盖 |
| `phone` | 手机普通相机画面 | 默认提供；不是导航地图截图 |
| `phone_hd` | 同机位手机高清画面 | 需额外配置启用 |
| `gps` | 手机真实 GPS 和状态 | 无定位按 NO_FIX 使用或报告，不虚构位置 |
| `route` | 手机路线文字/JSON | 返回路线及状态；有效步行指引需页面、网络和定位条件满足，无 GPS 时仍可返回缺失定位的状态 |
| `route_map` | 手机可见地图截图，长边最多 960 像素 | 地理参考，不能用于雷达像素目标 |
| `route_screen` | 完整可见导航内容区，长边最多 1920 像素 | 地理参考，不能用于雷达像素目标 |
| `depth` | 米制深度摘要和预览 | 需相应共享源及采集流可用 |
| `color` | RealSense 彩色画面 | 需相应源与采集流可用，不能假定与深度一起提供 |
| `pocket3`、`pocket3_hd`、`camera_state` | Pocket 3 图像或状态 | 当前禁止请求 |

来源存在于 schema 不代表已启用或有新鲜数据。无图、过期或缺失时按返回状态使用现有信息，不凭空设点、不为此重启设备。导航期间不重复无变化查询；获取任务所需的新信息和查询未知结果的原 ID 仍可进行。

### 7.3 手机导航的回读

手机目标与机器人目标是两个接口。设置手机目标后，通过 `robot_observe` 的 `route` 核对 `target_request_id`、终点、有序 `target_waypoints` 及 `ok/fresh/navigable`。`confirmed` 不代表已有 GPS 或有效路线；`waiting_location` 表示等待定位。

调整手机视野示例：

```text
set_phone_navigation_view({"request_id":"phone_view01","zoom":0.5,"offset_east_m":0,"offset_north_m":0,"source":"route_map"})
```

偏移相对本次有效 GCJ02 位置，不累加；优先 GPS，其次有效粗定位，无位置则失败。未知结果读取同来源并核对 `map_viewport.request_id`；手机目标未知结果读取 `route`，不用 `robot_query` 查询手机请求。图片 `ok/fresh` 与导航 `navigation_ok/navigable` 分开判断，地图能显示不代表指引有效。

### 7.4 人工 CLI 与模型 MCP 的区别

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

## 8. 正常结束、暂停和关闭

1. 在发布任务的原 MCP 会话中显式调用 `robot_stop({"reason":"任务结束"})`，并按真实回执报告结果。人工 CLI 任务则使用原 `--session` 调用 stop。
2. 操作员如需保留建图但暂停自动输出，使用下面的 `pause`。
3. 如需关闭雷达和采集，在它们各自原启动终端按 `Ctrl+C`；底层运控按既有手柄与停机流程处理。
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

## 9. 文件位置与维护边界

| 位置 | 内容 |
| --- | --- |
| `.runtime/codex/<session>/` | 人工 CLI 会话和回执状态；可由 `--state-dir` 或 `LONGAN_CODEX_STATE_DIR` 指定其他目录 |
| `.runtime/navigation_maps/<任务分类>/提取信息/` | 工具实际返回的手机普通/高清图、导航地图/全屏截图及调用JSON |
| `.runtime/navigation_maps/<任务分类>/决策/` | 目标派发后异步保存的雷达原图、目标标注图和 JSON 回执 |
| `shared_knowledge/images/` | 本地静态参考图片 |
| `shared_knowledge/documents/索引.md` | 用户参考资料的名称、路径与用途 |

自定义图片归档目录时，将 `LONGAN_NAVIGATION_ARCHIVE_DIR` 配置到实际工具桥进程环境；受管理的桥须单独设置 systemd 服务环境，仅在终端 export 后执行 `--bridge-service start` 不会自动传入。MCP 任务分类的 `LONGAN_NAVIGATION_TASK_ID` 则配置到客户端启动的 MCP 服务进程环境。默认使用上表路径即可；归档不是导航实时观测，模型无需为补归档而重复取图。

本工作区使用统一 Git 仓库，在 `dev` 开发，`master` 保留稳定版；检查通过后按 [VERSIONING.md](VERSIONING.md) 做中文正式提交。不要在运行目录切分支或回退代码，不覆盖或重启外部 `/home/unitree/pihai`、`/home/unitree/jiarun/G1_of_Astra_ws`、原始 `zixuan.yang` / `zixuan.yang-dev` 工程。

实际网络密码、API/高德配置、模型资产、图片、录制、日志、build/install 和备份不提交。文档整理不需要重建或重启设备；提交、构建、部署与实机移动是不同操作。具体接口和后续变化以 [AGENTS.md](AGENTS.md)、[CODEX.md](vln_demo/CODEX.md)及对应组件说明为准。
