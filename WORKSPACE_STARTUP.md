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

`robot_stack.sh start` 默认启动 Pocket 4 采集，它是可选设备：未连接或未进入摄像头模式时等待设备，不阻断其他采集和导航。模型通过 `robot_observe` 的 `pocket4` / `pocket4_hd` 取图，用 `set_pocket4_view` 调整水平角、俯仰角和变焦。Pocket 4 水平角左转为正、俯仰角抬头为正，参数在配置的 `pocket4` 节中维护。

两个 G1 #15 配置均已启用 Pocket 4。修改相机配置后需重新连接导航 MCP，刷新模型工具列表。

## 启动采集与观察

```bash
cd /home/unitree/astra-navigation
bash robot_stack.sh start
bash robot_stack.sh status
bash robot_stack.sh logs
```

这会启动本机雷达驱动、定位/地图/规划、导航用传感器采集，并启动已有的 Codex 工具桥。**联合入口使用 `--no-actuate`，不启动底层运控或 SDK 运动输出，也不下发目标。** 启动后保持机器人静止，等待定位初始化；是否就绪以状态和日志为准。

默认提供手机普通图 640×360、高清图 1280×720（均约 1 Hz）、GPS、导航信息及已配置的 D435/里程计观测；Pocket 4 作为可选设备启用，自动录制关闭。重复 `start` 会保留已有服务；前台单独采集仍需先在原终端退出。Mid360s 原始点云和 IMU 采集已通过 `astra-mid360s.service` 设置开机自启，进程退出后每 3 秒重启。定位、规划及其他传感器采集沿用手动启动。雷达服务管理详见 [G1 #15 联合运行](G1_15_STACK.md#mid360s-开机采集与故障恢复)。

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

需要同时采集雷达里程计时，使用导航配置和 `run_g1_15_sensors.sh`。D435 已被其他程序独占时，该入口默认移除本次 RealSense 数据流，继续采集手机和里程计。命令末尾加 `--no-depth` 可直接跳过 D435，加 `--require-depth` 可要求相机成功接入。里程计及本次已启用的必需深度流仍受超时检查。完整命令见[日常启动说明](使用说明.md#sonic-planner-实机)。

需要恢复完整联合采集时，退出上述前台采集后再执行 `bash robot_stack.sh start`；若前台雷达运动模式仍在运行，不要执行该联合启动命令，见下文。

## 启用实机行走

人在现场准备好手柄后，在终端一启动底层运控：

```bash
cd /home/unitree/astra-navigation/hiking_deploy_g1
./run_d435_cpp.sh --interface eth0 --nodryrun
```

`--nodryrun` 会启用真实电机输出，按终端提示操作手柄并选择策略。手柄接管与急停始终保留。

相机启动会复用已有共享采集；需要新建采集时，先停止原视频服务并等待设备释放，对短暂的设备忙进行有限重试。持续占用时报告可见的占用进程，无法读取的进程会明确提示；未知采集或录制进程需操作员关闭。相机就绪后才启动运控；启动失败会恢复原视频服务，详情见 `hiking_deploy_g1/.d435_validation/shared_camera.log`。

终端二启动雷达运动模式；入口先检测并关闭同一 ROS 域中当前用户的旧雷达导航实例，再启动新实例，保留原始雷达驱动和传感器采集：

```bash
cd /home/unitree/astra-navigation/lidar_navigation
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh start --actuate
```

切换模式会重建定位会话，旧目标失效。前台运动模式运行时，不要再次执行 `robot_stack.sh start`。仅需单独运行雷达观察模式时，将最后一条命令的 `--actuate` 改为 `--no-actuate`。

直接调用 `fusion_control.sh start` 或 `restart` 时，旧自研和官方模式默认启用运动输出。SONIC 实机模式需显式加 `--actuate`。本机使用 ROS 域 `0`、`eth0` 与 `config/g1_15_cyclonedds.xml`。

## 用 SONIC Planner 实机走行和控臂

在 G1 #15 上先让吊架承重，松开手柄按键并让摇杆回中。在第一个终端启动运控。SONIC 加载模型后通过宇树接口请求官方运控释放电机，确认交权后进入阻尼。

```bash
G1_SONIC_BACKEND=tensorrt bash /home/unitree/astra-navigation/lidar_navigation/scripts/fusion_control.sh start --controller sonic --actuate
```

终端显示 `State: passive` 后按一下 `Start`。`preparing` 使用旧自研的回位曲线、站姿和关节增益。回位时间结束后显示 `State: ready` 并保持站姿。确认机器人已摆好，再按 `L1 + 方向键左` 启动 Planner。`F1` 切到阻尼。摇杆控制走行和转向，回中至少 0.5 秒后可用 `L1 + Y` 切换左手平掌预设。

在第二个终端运行雷达定位与导航，可在命令末尾加 `--pocket3`。雷达为导航和定距位移提供里程计。`robot_arm_move` 使用 SONIC 的关节反馈，左右手分别提交 `reference_point="sonic_palm"` 的目标，走行时可同时跟踪。

```bash
bash /home/unitree/astra-navigation/lidar_navigation/scripts/sonic_radar.sh
```

15 号机的第二个终端会从停止状态启动或复用 Mid360s、工具桥、空间点池与机体反馈。雷达导航拥有唯一的 LIO，导航和空间记忆共用其配准点云和位姿。定位锁被旧导航占用时先退出旧实例。空间地图的就绪状态用 `bash ~/astra-navigation/robot_stack.sh spatial-status` 检查。需要手机、D435 和 GPS 的完整采集命令见[日常启动说明](使用说明.md#sonic-planner-实机)。

## 用 SONIC Planner 预演手掌目标

G1 #15 上运行以下命令。保持终端打开，在另一个机载终端或 VS Code 远程窗口连接导航工具。

```bash
cd /home/unitree/astra-navigation/lidar_navigation
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" G1_SONIC_BACKEND=tensorrt \
  bash scripts/fusion_control.sh start --controller sonic --no-actuate
```

在模型客户端重新连接导航工具后，调用 `robot_arm_move` 时传 `preview: true` 和
`reference_point: "sonic_palm"`。例如将左掌相对当前模拟位置上移 2 厘米：

```json
{"request_id":"sonic-left-up-01","reason":"预演左掌上移","side":"left","relative":true,"x":0,"y":0,"z":0.02,"reference_point":"sonic_palm","preview":true}
```

用 `robot_query` 查询原请求，用 `robot_arm_release` 传入新的 `request_id`、`reason` 和
`preview: true` 收手。坐标轴随骨盆，x 向前、y 向左、z 向上。目标代表腕部定义的虚拟掌心，
规划和跟踪由 SONIC 统一完成。左右手可分别提交目标。预演反馈来自 MuJoCo，电机输出关闭。
手柄、导航和掌心控制的使用方式见 [SONIC 运行说明](sonic_g1/README.md)。

## 使用官方运控与手臂

一次任务只选一种底层运控。下表列出原有两种运控，SONIC 的启动方法见上一节。

| | 自研运控（默认） | 官方运控 |
| --- | --- | --- |
| 是什么 | `run_d435_cpp.sh` 启动的策略运控，上一节的流程 | 宇树出厂的运控，用遥控器站立和行走 |
| 行走 | 雷达目标、队列和 `robot_move` | 同样的工具，由官方运控执行 |
| 手臂 | 不可用（策略每个周期控制全部关节） | `robot_arm_move` 控制掌心位姿，`robot_arm_step` 小幅走位，`robot_arm_release` 交还双臂 |
| 楼梯、坡道 | 支持 | 没有验证过 |

本机已在官方常规运控 `ai/501/0` 下用左食指触碰模拟 5 楼键，并确认撤手和交还。

### 一次性部署

官方模式需要新的可执行文件和配置。雷达运动模式未运行时：

```bash
cd /home/unitree/astra-navigation/lidar_navigation
bash ../vln_demo/scripts/bootstrap_official_arm_ik.sh
bash scripts/build_g1_workspace.sh \
  -DUNITREE_SDK2_ROOT=/home/unitree/astra-navigation/.runtime/third_party/unitree_sdk2 \
  --packages-select navigation_bridge mpc_tracking
bash /home/unitree/astra-navigation/vln_demo/run_codex.sh --bridge-service stop
bash /home/unitree/astra-navigation/vln_demo/run_codex.sh --bridge-service start
```

这次构建同时更新自研模式使用的运控出口程序，所以部署后第一次用自研模式行走也要有人看着。没有部署时，自研模式照常可用，选择官方模式会被启动检查拒绝并列出缺少的文件。

### 启动

1. 退出自研运控。
2. 用遥控器让官方运控站立并进入行走状态，机器人能用摇杆走动。
3. 终端二启动雷达运动模式时加上运控选择：

   ```bash
   cd /home/unitree/astra-navigation/lidar_navigation
   G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh start --actuate \
     --controller official --end-effector inspire_dfq --pocket4
   ```

   本机因时 RH56DFQ 使用 `inspire_dfq`。橡胶手使用 `rubber_hand`，宇树 DEX3 使用 `dex3`。此选项选择手臂模型的末端，RH56DFQ 的手指动作通过[独立手部 MCP](vln_demo/INSPIRE_DFQ.md) 调用。按键示例使用 Pocket 4，可按设备选取采集参数。
4. 终端三的手机采集与原来相同。
5. 在客户端中刷新工具清单，仍显示旧工具时重新连接。

启动时官方运控已在行走状态，雷达目标和直控立即可用。否则运控出口处于“运控未就绪”保持，等它进入行走状态后执行一次 `bash scripts/fusion_control.sh resume`。任务中用遥控器把官方运控切出行走状态（例如阻尼）时同样进入保持：队列清空，手臂立即交还，回到行走状态后也要 `resume`。

`G1_ARM_OUTLET=false` 加在启动命令前，可以只用官方运控行走、不启动手臂出口。

在 `ai/501/0` 原地接入手臂时，运控出口用骨盆里程计 `/state_estimator/odom_pelvis` 和机身 IMU 判断站稳。骨盆在连续 0.25 秒内的水平位移须在 1 厘米内，水平速度须在 0.04 米/秒内。站立时的踝关节微调可以正常发生。涉及走跑模式切换或手臂小步移动后的交还时，仍需通过原有的腿部静止检查。

### 手臂相关的命令

在 `lidar_navigation` 目录执行：

| 命令 | 作用 |
| --- | --- |
| `bash scripts/fusion_control.sh controller-probe` | 只读。打印官方运控的模式名、状态机编号和请求耗时，不发速度、不改模式 |
| `bash scripts/fusion_control.sh arm-status` | 手臂是否被接管、权重、保持原因、故障 |
| `bash scripts/fusion_control.sh arm-release` | 把双臂和腰交还给官方运控并等待确认，不管模型会话留下什么 |
| `bash scripts/fusion_control.sh arm-release --direct` | 导航栈没有运行时用：单独启动一次手臂出口，接回手臂、交还、退出 |
| `bash scripts/fusion_control.sh pause` | 暂停运控和导航。常规模式下，已接入的手臂会中断动作并开始交还 |

模型在手臂保持期间可以继续校正落点。现场人员确认站稳、手柄回中和急停解除后，可用 `bash scripts/fusion_control.sh resume` 恢复软件暂停。恢复后重新取图、下发新目标。

### 更换设备后的验证

每一步都需要人在现场；手臂步骤先在吊架或有人扶持的情况下做。发现与下面不符就停下，不要继续后面的步骤。

命令行也可直接提交动作。手臂动作成功提交时没有输出。同一组验证用同一个 `--session`：

```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --cli --session verify robot_observe '{"sources":["phone"]}'
# 直控需要上一条输出里的 observation_token
bash run_codex.sh --cli --session verify robot_move '{"request_id":"walk1","observation_token":"<observation_token>","reason":"官方运控首次验证","segments":[{"forward_m":0.3,"speed_m_s":0.2}]}'
bash run_codex.sh --cli --session verify robot_arm_move '{"request_id":"arm1","reason":"手臂首次验证","side":"left","x":0,"y":0,"z":0.03,"relative":true}'
bash run_codex.sh --cli --session verify robot_arm_release '{"request_id":"rel1","reason":"验证结束"}'
bash run_codex.sh --cli --session verify robot_stop '{"reason":"验证结束"}'
```

每条指令换一个新的 `request_id`；同一会话重发相同 ID 和参数会去重。命令行两次调用之间手臂保持被接管的状态。

**行走（先做）**

1. 按“启动”一节启动。
2. 下发上面那条 `robot_move`（前进 0.3 米，0.2 m/s），观察机器人走动及自动停车。
3. 行走中拨动遥控器摇杆：机器人应立即听遥控器的，松开后不再继续原来的动作。再试 `pause` 和 `resume`。
4. 行走中结束运控出口进程（终端二 `Ctrl+C`）：机器人应在约半秒内自己停下。
5. 量几段 `robot_move` 的实际距离和角度，回填 [motion_plan.py](vln_demo/agent_harness/motion_plan.py) 的官方运控标定表（起步时滞现在按 0 处理，所以会走得偏短）；速度上限与 yaml 的 `encoder` 同时改。
6. 下发一个两三米外的雷达目标，观察到点停车。

**手臂（行走通过后再做，先站立不动）**

1. 下发上面那条 `robot_arm_move`（左手向上 0.03 米）。预期：手臂在约 1 秒内被平稳接管，不跳动，另一只手和腰保持不动。接管瞬间有跳动、腰部发软或抖动，立即 `arm-release` 并停止验证。
2. 再做几次 0.05–0.1 米的移动，观察实际位置并记录手臂伸出时的下垂量。
3. 手臂保持时用遥控器切到阻尼：手臂应立即交还。
4. 用 MCP 收回手臂，再调用 `robot_arm_release`；也可用 `arm-release` 交还。
5. 小幅走位验收使用手臂接入后的 `robot_arm_step`。走位后以新画面核对手和外物的间距。

验证中核对出的数值回填配置文件后重新启动；验证记录放在 `.runtime/` 下，不写进本手册。

### 需要知道的事实

- **手臂不避外物。** 路径只避开机器人自身（躯干、头、胸前设备、两腿之间、另一只手），手臂是位置控制、不感知接触。
- **胸前设备的禁入区是估计值。** [g1_arm_model.json](lidar_navigation/src/g1_navigation/navigation_bridge/config/g1_arm_model.json) 里手机的占位没有量过，Pocket 4 的安装位置未知、不在其内；Dex3 的末端点也是估计。按实际安装修改该文件的 `keep_out` 和 `end_effectors`，改后运行 `vln_demo/tests/make_arm_kinematics_fixture.py` 并重新构建。
- **手够不到地面。** 掌心最低只到骨盆下方约 0.15 米，正前方最远不到半米。
- **掌心与手指。** `robot_arm_move` 可指定骨盆系的掌心位置和三个姿态角。因时手用 `inspire_dfq_move_axis` 或 `inspire_dfq_move` 指定手指目标。
- **官方模式的速度上限是保守初值。** 前进 0.6、后退 0.4、横移 0.3 m/s，转向 0.8 rad/s。
- **工具随运控选择变化。** 切换自研与官方运控后刷新工具清单，客户端未刷新时重新连接 MCP。
- **官方运控和手臂工具只走本工作区的 MCP。** 另一个工程 `/home/unitree/robot-harness` 自己启动运控出口，没有运控选择，始终是自研运控，它的模型看不到手臂工具；那边的白名单、工具分组和停止时交还手臂已经备好，等它支持选择运控后才会用到。

## 连接模型与查看地图

联合入口会启动已安装的工具桥 `robot-navigation-bridge.service`。单独查看或启动它：

```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --bridge-service status
bash run_codex.sh --bridge-service start
```

若服务尚未安装，使用 `bash run_codex.sh --bridge-service install`；它会安装、启用并立即启动工具桥。工具桥自身不启动采集或运控。

在机器人工作区启动 Codex：

```bash
cd /home/unitree/astra-navigation
codex
```

Codex 使用[工作区配置](.codex/config.toml)，支持项目 `.mcp.json` 的客户端可加载[同机服务配置](.mcp.json)。导航使用 `longan_robot`，因时手使用 `inspire_dfq`。这两份客户端配置通过 `LONGAN_POCKET_CAMERA=pocket3` 挂载 Pocket 3 的取图、状态和云台控制；可改为 `pocket4` 或 `none` 后重新连接 MCP。此选项只选择模型接口，实际采集仍由融合入口的 `--pocket3` / `--pocket4` 决定。多个客户端可以同时连接并调用灵巧手和官方手臂。单独接入导航时，STDIO 入口如下。

```bash
LONGAN_POCKET_CAMERA=pocket3 bash /home/unitree/astra-navigation/vln_demo/run_codex.sh \
  --backend lidar --attach ipc:///tmp/longan_codex_bridge.sock
```

该命令由客户端启动，直接在终端运行会等待 MCP 输入。导航模型使用 [CODEX.md](vln_demo/CODEX.md) 与挂载工具，无需重复粘贴启动手册。

G1 的本地中文识别和扬声器播报由独立的 `g1_voice` 提供。启动命令和 USB 麦克风配置见 [G1 语音工具](vln_demo/G1_VOICE.md)。

雷达启动后可查看网页控制台。Windows 另开一个终端建立转发：

```powershell
ssh -L 8875:127.0.0.1:8875 unitree-new-hotspot
```

保持该连接，浏览器访问 `http://127.0.0.1:8875`。网线连接时换成 `unitree-new-wired`。`--no-actuate` 的控制台只观察；启用运动模式后才允许发送目标。

## 暂停、恢复与关闭

任务结束时，在原模型会话显式调用 `robot_stop`。关闭客户端、断开 SSH 或停止工具桥，不等于已停止已受理的运动。

操作员在雷达目录按需执行下列命令；这些是不同操作，不要依次全部运行：

| 操作 | 命令 | 含义 |
| --- | --- | --- |
| 暂停 | `bash scripts/fusion_control.sh pause` | 暂停自动执行，雷达进程继续运行；`stop` 与此相同 |
| 恢复 | `bash scripts/fusion_control.sh resume` | 明确恢复软件暂停，手柄和急停仍优先 |
| 退出雷达组 | `bash scripts/fusion_control.sh shutdown` | 退出本工作区当前雷达进程组 |
| 查看管理状态 | `bash scripts/fusion_control.sh lifecycle-status` | 查看是否运行及退出状态 |
| 重启观察模式 | `bash scripts/fusion_control.sh restart --no-actuate` | 重建定位会话，清空持久队列，旧目标不自动重发 |

官方常规运控下，`pause` 会触发手臂交还，`shutdown` 会先请求交还。[使用官方运控与手臂](#使用官方运控与手臂)

雷达因定位故障自动整组重启时，队列节点会把未完成的中间点和终点连同它们相对机身的位置写在 `lidar_navigation/runtime/goal_queue.json`，新会话收到首个位姿后按该相对位置重新换算并继续执行，不需要模型重发；记录超过 30 秒或操作员执行 `start` / `restart` / `shutdown` 时该文件被清除，不恢复。重启空窗期模型下发的队列指令由工具桥代收，恢复后按原顺序补发。

关闭联合入口的服务：

```bash
cd /home/unitree/astra-navigation
bash robot_stack.sh stop
```

它只停止联合入口创建的采集、观察雷达及驱动服务，不停止独立运控、前台运动雷达或 Codex 工具桥。前台雷达先按上表 `shutdown`，底层运控按手柄及原终端的停机流程退出。无需继续提供工具时，再运行：

```bash
bash /home/unitree/astra-navigation/vln_demo/run_codex.sh --bridge-service stop
```

## 日志与图片

Codex / Claude Code 的对话归档在 `.runtime/conversation_logs/`。每个对话按开始的北京时间命名目录，其中的 `对话记录.md` 随客户端新记录自动更新，并关联同目录 `images/` 中的调用图片。程序本地运行，不调用模型。首次安装：

```bash
python3 /home/unitree/astra-navigation/conversation_archive/service.py install
python3 /home/unitree/astra-navigation/conversation_archive/archive.py status
```

记录范围、额度快照与停用方法见 [对话自动归档](conversation_archive/README.md)。

联合服务日志使用 `bash robot_stack.sh logs`；前台程序的日志在各自终端。工具桥日志：

```bash
journalctl --user -u robot-navigation-bridge.service -n 80 -f
```

| 路径 | 内容 |
| --- | --- |
| `.runtime/navigation_maps/<任务时间>/提取信息/` | 实际调用返回的手机图片、导航截图、模型所见的含蓝色 ROBOT 与朝向标记的自适应雷达图、另存的完整全分辨率原图及调用记录 |
| `.runtime/navigation_maps/<任务时间>/决策/` | 同一帧含机器人标记的模型图原字节、另存的完整全分辨率原图与裁剪变换，以及起点到目标的意图连线、目标标注与回执；JSON 的 decision_start 保存快照起点和时间。支持图外目标，JSON 保留真实 map 坐标和图外投影，派生图用边缘箭头表示方向、底图范围不变；边缘标记不是目标实际位置，无对应原帧时记录缺失 |
| `shared_knowledge/images/` | 用户参考图片 |
| `shared_knowledge/documents/索引.md` | 参考资料索引 |

新任务图片目录按北京时间命名；同一任务的两类记录放在一起。旧记录保持原位置。

蓝色 `ROBOT` 使用同一读取快照的 `pose`，有效 `yaw` 以 map 平面朝向箭头显示（+X 向右、+Y 向上）；标记不固定在图中心，按当前视图几何显示，也不是障碍。图片自动收紧外围纯色边缘，不插值缩放；模型使用当前图片的 geometry、原生 u/v 和 token，不自行二次缩放。完整原图与变换另存，具体字段见 [自适应图片与坐标接口](vln_demo/README.md#自适应图片与坐标接口)。被标记覆盖的栅格不作为空闲证据，位姿缺失或无效时不猜点。位置时间 `pose_stamp_ns` 和地图层时间分别保留，不代表严格同步。历史图无 `ROBOT` 时决策图用蓝色 `START` 标起点；起终点虚线是方向示意，不是实际规划或已行走轨迹。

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

15 号机的 `robot_stack.sh start`、`fusion_control.sh start` 定位分支和 `sonic_radar.sh` 都会准备历史点云、机体关节反馈和本机查询服务。启动时按查询代码和指腹模型的版本复用或重载查询进程。运行中单独应用查询更新用 `bash robot_stack.sh spatial-query-start`。重载后重新取图获得新的 `view_ref`。状态用 `bash robot_stack.sh spatial-status`，机体反馈独立重载用 `bash robot_stack.sh body-reload`。

退出定位终端后，点池和查询进程继续保留。用 `bash robot_stack.sh stop` 结束所属空间服务。G1 本机命名位置保存在 `~/.local/share/g1-spatial-tasks`。Windows 可运行独立查询端，使用自己的标记文件。模型通过 `robot_stack.sh spatial-mcp` 连接。更新工具后，在已有的 g1codex 会话中重连空间和导航两个 MCP，或重新打开会话。空间查询参数应有 `tracking_step`，启用 SONIC 手臂时 `robot_arm_move` 参数应有 `spatial_target`。详见[空间服务说明](spatial_memory/README.md)。
