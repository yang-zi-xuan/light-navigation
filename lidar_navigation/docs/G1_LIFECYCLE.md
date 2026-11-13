# 定位导航启动、关闭与恢复

Astra Navigation 使用 `/home/unitree/astra-navigation/lidar_navigation`，代码分支为 `master`。jiarun 使用 `/home/unitree/jiarun/G1_of_Astra_ws`。两处都提供 `scripts/g1_control.sh`，同一台机器人一次只运行一套。

## 日常操作

先进入需要使用的工作区，然后执行：

```bash
bash scripts/g1_control.sh start
```

默认启动定位、导航与 SDK 运动桥。Longan 同时包含融合导航管理、地图渲染和 jiarun 已安装的 console。定位和导航标准输出直接显示在当前终端，ROS 日志与原有 5 Hz CSV 继续保留。jiarun 另外写入 `runtime/localization.log` 和 `runtime/navigation.log`。

Longan 的 start 和 restart 都自动启动 console，`--no-actuate` 也保留网页。网页默认监听 `127.0.0.1:8875`，通过 SSH 转发访问。console 与本次导航共享进程归属，shutdown、终端退出及整组故障重建都会关闭本次 console。已有独立 console 或端口占用时启动报错，并保留原服务。

`G1_CONSOLE_WORKSPACE` 指定 console 来源工作区，默认 `$HOME/jiarun/G1_of_Astra_ws`。`G1_CONSOLE_PYTHON` 指定其 Python，默认使用来源工作区的 `.venv/bin/python`。`G1_CONSOLE_PORT` 指定 loopback HTTP 端口，默认 8875，范围 1024 至 65535。入口只加载该工作区的 `g1_console` 包，定位和导航继续使用 Longan 安装。console 沿用远端现有 profile 和前端文件，脚本不修改这些参数。

15号默认从 `/home/unitree/jiarun/G1_of_Astra_ws` 加载console，定位导航仍使用Longan安装。默认DDS为 `config/g1_15_cyclonedds.xml`，`G1_DDS_CONFIG` 可覆盖。Mid360s原始采集仍由 `scripts/start_g1_15_mid360s.sh` 启动，主入口不重复创建驱动。15号保留 `sensor_input.use_ntp=false`，因为本机Mid360s驱动已输出本机ROS时间。`start --no-actuate` 关闭SDK桥和console目标发布，保留网页。

仅需要定位导航而关闭 SDK 运动桥时，使用：

```bash
bash scripts/g1_control.sh start --no-actuate
```

`start` 和 `restart` 可加 `--controller custom|official`（默认 custom）和 `--end-effector rubber_hand|dex3`，选择运控出口驱动哪一种底层运控。选择通过环境变量传给两棵进程树，自动重启沿用同一选择，并记录在 `runtime/controller.json`（带 owner 身份，owner 退出时删除）。观察模式不启动运控出口，不能选择运控。

- **custom**：运控出口把速度编码成摇杆量发到 `rt/vln/stick`，由自研策略运控读取。命令行与加入本选项之前完全相同。
- **official**：运控出口改为调用官方运控的速度接口，约每 0.5 秒查询一次官方运控的模式和状态机；另外启动手臂出口 `g1_arm_sdk_node`。启动前检查自研运控不在运行。官方运控不在行走状态时出口保持并在 `bridge_state` 里报告 `controller_holding`，队列按暂停处理；回到行走状态后需要 `resume`。

手臂出口是运控出口 launch 里的第三个进程，自己自动重启，退出不影响行走。它被强杀时在 `/tmp` 留下标记文件，重启后一看到关节状态就按实测姿态接回手臂并交还。`shutdown` 时它在约 1 秒内把手臂交还，在监督器给 SIGINT 的 2 秒窗口之内。`arm-status`、`arm-release`、`arm-release --direct`、`controller-probe` 的用法见[工作区启动指南](../../WORKSPACE_STARTUP.md#使用官方运控与手臂)。

既有底层运控、雷达数据发布和 DDS 环境仍由各自现有入口准备。该脚本不重新启动机器人底层策略，也不新增传感器采集会话。

在另一个终端进入同一工作区：

```bash
bash scripts/g1_control.sh status
bash scripts/g1_control.sh shutdown
bash scripts/g1_control.sh restart
```

`status` 返回本工作区托管进程状态。`shutdown` 关闭整组并取消自动重试。`restart` 先关闭再启动，日志显示在执行 restart 的终端。restart 默认启动运动桥，仅定位导航时使用 `restart --no-actuate`。启动终端的 Ctrl+C 同样关闭整组并取消重试。

重复 start 会拒绝覆盖已运行实例。旧版脚本启动且尚未登记托管身份的实例，应先在其原终端退出。Longan 原有 `fusion_control.sh stop` 与 `pause` 都表示暂停导航；关闭进程请使用新的 shutdown。

## 故障恢复

定位算法以历史提交`428ef10`为基线，生效LIO参数保留远端当前配置，进程内历史播种恢复已移除。独立生命周期监测不改写状态、协方差、地图或匹配有效性条件。启动20秒未完成初始化（初始化采用窗口平均值判据）、2秒没有完整扫描进展、2秒没有现有有效匹配，均请求退出。输入恢复不清零匹配计时。完整1秒窗口的平均速度模长或累计路程速度达到3 m/s、短间隔位置跳变达到2米、状态非有限数值、源时间回退、状态停止输出或10秒内无法组成完整速度窗口，同样触发整组从零重启。退出清理超过5秒时强制结束进程。新阈值由`point_lio_enhance/config/lifecycle_restart.yaml`集中管理。详见[启动与恢复设计](../src/shm_lio_group/point_lio_enhance/STARTUP_RECOVERY_DESIGN.md)。

外层监督清理本次实例残留，再用短退避重新启动整组。本代运行满5秒视为已完成启动，下次等待固定0.2秒并清零失败计数；不足5秒退出视为启动失败，等待依次为0.2、0.4、0.8、1.6秒并保持2秒上限。运行时长在清理前统计，残留进程必须先全部清理完成。每次重新启动均继承当前实例最初选择的运动桥模式。

当前局部滚动地图配置为100 m × 100 m，分辨率0.1 m，对应1000 × 1000格。窗口重建最短间隔10秒，窗内动态占据输入目标5 Hz；实际处理和构建耗时需单独测量。

整组进程重启建立新地图会话。监督器自动重启时，队列节点从 `runtime/goal_queue.json` 恢复未完成的中间点和终点：文件由队列节点在每次编辑和位姿更新时写入，记录每个点相对机身的前向/左向位移；新会话收到首个合理位姿后按该位移重新换算坐标、恢复回执并继续执行，队列为空则停止。只有记录不超过 `queue.restore_max_age_s`（30 秒）且带有效位姿时才恢复；`fusion_control.sh start|restart|shutdown` 会删除该文件，因此操作员重启不恢复旧目标。上一会话坐标系下发的点由队列按会话谱系自动换算，更早会话的坐标被拒绝。禁止仅重启LIO并保留旧地图和导航队列。显式shutdown、Ctrl+C及终端挂断SIGHUP均关闭本实例并取消自动重启。前台启动需要保留终端会话；脚本不自动设置开机启动服务。

两套入口都使用 PID、启动时间、UID 与实例标识确认归属，并对关闭设置等待上限。旧版 jiarun `run_g1_debug.sh all` 仍保留；需要整组自动恢复时使用 `g1_control.sh`。

## 验证边界

历史基线身份为`428ef10`，不能仅根据历史日志时间认定某次运行与该提交完全相同。当前版本的验证记录见[本机同步验证](../ROBOT_SYNC_INCREMENT_VALIDATION_20261105.json)。构建、单元测试和无运动启停不能证明现场行走漂移或所有故障后的定位准确性。
