# 新 G1 #15 联合运行

工作区 `/home/unitree/astra-navigation`，主分支 `master`，板卡序列号 `1421426022480`。本文是 2026-11-05 新机器的联合配置；初次迁移记录 `G1_15_DEPLOYMENT.md` 已移出工作区，用 `git show 3aa53d8^:G1_15_DEPLOYMENT.md` 查看。

## 采集、定位和模型工具

```bash
cd /home/unitree/astra-navigation
bash robot_stack.sh start
bash robot_stack.sh status
bash robot_stack.sh logs
# 停止本入口创建的采集、雷达定位，不停止独立运控或 Codex 桥
bash robot_stack.sh stop
```

`start` 复用持久用户服务 `astra-mid360s.service` 运行 Mid360s 驱动，使用临时用户服务启动 LIO/规划/二维地图和导航用 sensor_hub，并确保已有的 Codex 桥服务运行。重复启动保留已运行的进程；从 phone-only 切换时先关闭其服务，避免两个进程抢手机。`start` 是启动请求，初始化结果以日志和 status 为准。

### Mid360s 开机采集与故障恢复

仅雷达原始点云与 IMU 发布已设置为开机自启动，用户 `unitree` 的 linger 已启用，退出 SSH 后继续运行。LIO、规划、网页控制台、其他传感器和运动控制沿用各自启动方式。服务固定 ROS 域为 `0`，等待 `eth0` 的本机雷达地址就绪；驱动退出后每 3 秒重试，无重试次数上限。已有采集脚本的板卡检查和单实例锁保持有效。

服务源文件为 `lidar_navigation/config/systemd/astra-mid360s.service`，安装位置为 `~/.config/systemd/user/astra-mid360s.service`。首次安装或更新服务文件：

```bash
mkdir -p ~/.config/systemd/user
cp lidar_navigation/config/systemd/astra-mid360s.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable astra-mid360s.service
# 先退出原终端的手工驱动，再启动服务，避免单实例锁冲突
systemctl --user start astra-mid360s.service
```

日常检查与管理：

```bash
systemctl --user status astra-mid360s.service
journalctl --user-unit=astra-mid360s.service -n 60 -f
# 明确停止不会触发自动重启；下次开机仍自动采集
systemctl --user stop astra-mid360s.service
systemctl --user start astra-mid360s.service
# 如需取消开机采集并立即停止
systemctl --user disable --now astra-mid360s.service
```

发布话题为 `/utlidar/cloud_livox_mid360` 与 `/utlidar/imu_livox_mid360`。`robot_stack.sh stop` 也会明确停止该雷达服务；再次 `robot_stack.sh start` 会恢复采集。自动恢复针对进程退出，未配置数据停滞看门狗。开机行为以 enable 和 linger 配置保证，本次未重启机器人进行整机开机验收。


雷达已同步老机完整提交 `475835c` 的原生队列、规划、跟踪与地图渲染。`fusion_control.sh start` 和 `restart` 现在默认启用 SDK 输出；新机 `start_g1_15_observe.sh` 显式使用 `start --no-actuate`，所以此联合入口保持 `actuate=false`，不会启动实际运控、SDK运动输出，也不设置导航目标。手机双路图为 640×360 和 1280×720，均 1 Hz，直接发布、不进入图像 buffer。GPS、手机导航、D435深度/RGB/IMU及机体里程计由 sensor_hub 采集。原生 G1 状态/IMU 和 Livox 点云/IMU 仍由既有硬件与雷达驱动提供给运控/LIO；日常导航不再额外启动它们的规范化转发器和重复buffer，给实时运控保留CPU空间。GPS无卫星定位时返回无定位，不用网络定位伪装GPS；手机未设目的地时导航状态为 idle。Pocket 4 作为可选设备启用，Pocket 3 和自动录制关闭。

`run_g1_15_sensors.sh` 默认复用共享 D435 采集或打开空闲设备。检测到其他进程独占时，本次 sensor_hub 跳过 RealSense 深度、彩色和相机 IMU，继续手机与里程计等采集。`--no-depth` 显式跳过 D435。`--require-depth` 允许向厂家服务请求设备交接，要求 D435 成功接入。采集服务只向 ROS launch 主进程发送停止信号，由 launch 关闭自己的节点。相机管理器按 owner 回收，保留独立运控和录制的 owner。

## 完整数据采集配置

`robot_stack.sh` 默认使用 `sensors_g1_15_navigation.yaml`。完整 `sensors_g1_15.yaml` 保留 G1/Livox 规范化话题与buffer，已做数据验证；它有显著额外CPU开销。需要完整采集时，先退出当前采集，再单独启动（不并行运行两套）：

```bash
systemctl --user stop astra-sensors
bash /home/unitree/astra-navigation/run_g1_15_sensors.sh
```

前台Ctrl+C退出后，`bash robot_stack.sh start`恢复导航采集。也可用 `G1_SENSOR_CONFIG=/absolute/config.yaml` 显式选择配置。自定义配置移出原目录时，应包含完整 `qos` 设置；原配置默认从同级 `qos.yaml` 补载。

## 实际行走入口（需人在现场）

本次配置检查没有下发真实运动。下面是后续明确启用运动时的命令，`--nodryrun` 会接管厂家运控并发布正式电机指令：

终端一：
```bash
cd /home/unitree/astra-navigation/hiking_deploy_g1
./run_d435_cpp.sh --interface eth0 --nodryrun
```

按控制器现有提示操作手柄，选用所需策略；保留原手柄优先与急停逻辑。终端二把只观测雷达切换到 SDK 输出模式（切换会重建本次定位会话，旧目标失效）：
```bash
systemctl --user stop astra-lidar-observe
cd /home/unitree/astra-navigation/lidar_navigation
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh start --actuate
```

Mid360s驱动与导航采集保持运行。不要在前台 `--actuate` 正运行时再次执行 `robot_stack.sh start`；结束该前台雷达后才能重新启动只观测模式。工具桥已有 `lidar` 配置，连接入口：
```bash
cd /home/unitree/astra-navigation/vln_demo
bash run_codex.sh --attach ipc:///tmp/longan_codex_bridge.sock
```

上面是自研策略运控的入口。改用宇树官方运控（模型可以使用手臂）时不启动终端一，终端二加 `--controller official`；部署、启动和首次上机验证见[使用官方运控与手臂](WORKSPACE_STARTUP.md#使用官方运控与手臂)。

明确暂停/恢复命令（不等同于退出全部采集）：
```bash
cd /home/unitree/astra-navigation/lidar_navigation
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh pause
G1_DDS_CONFIG="$PWD/config/g1_15_cyclonedds.xml" bash scripts/fusion_control.sh resume
```

## 雷达构建与机器配置

新机独立 Mid360s 驱动、`config/g1_15_mid360s.json`、`config/g1_15_cyclonedds.xml` 和硬件身份检查保持本机配置。`g1_lio.yaml` 的 `sensor_input.use_ntp=false` 必须保留：驱动已生成本机 ROS 时间戳，不能再次应用板卡 NTP 偏移。雷达初始化、规划与地图算法参数使用本次完整源版本。

雷达默认构建包含 SDK 桥；本机完整 SDK 位于 `.runtime/third_party/unitree_sdk2`。构建时使用雷达项目参数 `UNITREE_SDK2_ROOT`，与下一节运控项目的 `UNITREE_SDK_DIR` 不同：

```bash
cd /home/unitree/astra-navigation/lidar_navigation
bash scripts/build_g1_workspace.sh \
  -DUNITREE_SDK2_ROOT=/home/unitree/astra-navigation/.runtime/third_party/unitree_sdk2
```

构建只生成本机产物，不启动导航或运动。启动入口会检查安装完整性；同步改动后必须先构建，不能沿用旧消息定义或复制其他工作区的 `build/install`。

## 运控构建依赖

新机系统安装的旧 SDK 缺少 `unitree/idl/hg`。已将现有本地完整 SDK 的 include、aarch64静态库和许可证复制到本工作区的 `.runtime/third_party/unitree_sdk2`；只读来源，没有改动 pihai。`SOURCE.json` 保存来源与211文件哈希。依赖目录不入Git，重新迁移时需一起复制或重新准备同版本SDK。

```bash
cd /home/unitree/astra-navigation/hiking_deploy_g1
source ./setup_g1_foxy.sh
cmake -S instinct_onboard/cpp -B instinct_onboard/cpp/build-new-machine-verify \
  -DUNITREE_SDK_DIR=/home/unitree/astra-navigation/.runtime/third_party/unitree_sdk2 \
  -DCMAKE_BUILD_TYPE=Release
nice -n 19 cmake --build instinct_onboard/cpp/build-new-machine-verify -j2
(cd instinct_onboard/cpp/build-new-machine-verify && ctest --output-on-failure)
# 无DDS、无相机、无电机发布的模型加载/初始化检查
instinct_onboard/cpp/build-new-machine-verify/g1_four_policies \
  --root "$PWD" --replay /dev/null --output /dev/null --no-voice
```

本次独立构建未覆盖正常入口使用的 `cpp/build/g1_four_policies`。原可执行程序和新构建均已完成模型加载检查。

## 本次补齐与修复

- 完整采集配置合入手机双路图像、GPS和导航，并统一使用同域单实例锁。
- 修复厂家视频服务退出后留下僵尸进程，导致D435误报5秒释放超时；只计存活进程，不放宽超时。
- 修复深度/RGB赋值 ROS Image 时逐字节 Python 校验造成的积压，使用字节数组保留完全相同的图像数据。
- 新增联合启动、停止、状态和日志入口；运行证据 `G1_15_STACK_VALIDATION.json` 已移出工作区，用 `git show 3aa53d8^:G1_15_STACK_VALIDATION.json` 查看。

全仓 pre-commit 已在隔离副本执行；格式化、既有模型 YAML 的 Python 标签以及 `empy` 拼写检查未全部通过。未把全仓格式化混入本次功能修改，详细结果纳入验证记录。

## 此前联合验证结果（雷达同步前）

以下是本次雷达同步前的采集基线，不能替代新版本构建、离线和实机验证。

2026-11-05：默认导航配置连续30秒验证，手机普通/高清约1Hz、雷达点云约10Hz、局部/总览图均1Hz。探针接收深度约45Hz、RGB约27Hz，实际共享相机上游为60/30Hz；接收统计不等同于硬件配置频率。所有必需采集流healthy，LIO tracking_valid=true，工具桥取手机图、深度/RGB、两种雷达图和手机地图成功。重复start保持全部PID不变；退出采集时保留独立相机owner已验证。

真实65帧深度与本体状态输入的离线回放通过两个D435策略，深度中位年龄约17ms；没有创建电机命令发布器。CPU负载仍偏高，里程计观测健康偶有新鲜度波动，未放宽阈值，因此不能把本次数据/离线验收等同于实际连续行走验收。内存约9GB以上可用、未使用swap。实机运动、遥控接管和急停响应仍需单独现场验证。

## 三维空间记忆与多位置任务

15 号机的 `robot_stack.sh start`、`fusion_control.sh start` 定位分支和 `sonic_radar.sh` 都会准备历史点云、机体关节反馈和本机查询服务。启动时按查询代码和指腹模型的版本复用或重载查询进程。运行中单独应用查询更新用 `bash robot_stack.sh spatial-query-start`。重载后重新取图获得新的 `view_ref`。状态用 `bash robot_stack.sh spatial-status`，机体反馈独立重载用 `bash robot_stack.sh body-reload`。

退出定位终端后，点池和查询进程继续保留。用 `bash robot_stack.sh stop` 结束所属空间服务。G1 本机命名位置保存在 `~/.local/share/g1-spatial-tasks`。Windows 可运行独立查询端，使用自己的标记文件。模型通过 `robot_stack.sh spatial-mcp` 连接，工具参数更新后重新连接客户端。详见[空间服务说明](spatial_memory/README.md)。
