# 定位导航启动、关闭与恢复

Astra Navigation 使用 `/home/unitree/astra-navigation/lidar_navigation`，代码分支为 `dev`。jiarun 使用 `/home/unitree/jiarun/G1_of_Astra_ws`。两处都提供 `scripts/g1_control.sh`，同一台机器人一次只运行一套。

## 日常操作

先进入需要使用的工作区，然后执行：

```bash
bash scripts/g1_control.sh start
```

默认启动定位、导航与 SDK 运动桥。Longan 同时包含融合导航管理和地图渲染，不启动 console；jiarun 同时启动 console。定位和导航标准输出直接显示在当前终端，ROS 日志与原有 5 Hz CSV 继续保留。jiarun 另外写入 `runtime/localization.log` 和 `runtime/navigation.log`。

仅需要定位导航而关闭 SDK 运动桥时，使用：

```bash
bash scripts/g1_control.sh start --no-actuate
```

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

定位出现异常时先尝试进程内历史 state/P 和已有地图，确认通过后恢复输出。历史缓存不能证明绝对位置准确，也不能消除已积累的慢漂移。

启动 60 秒未完成初始化、运行五秒无完整扫描进入恢复后再持续 30 秒失败时，定位进程明确退出。外层监督清理本次实例残留，再用短退避重新启动整组。刚启动就反复退出时，等待为 2、3、4、5 秒；连续运行至少 30 秒后，下次等待一秒。每次重新启动均继承当前实例最初选择的运动桥模式。

进程内恢复保留地图。整组进程重启建立新地图会话，旧目标不重发；需要重新下达导航目标。显式 shutdown 和 Ctrl+C 不触发自动重启。脚本不自动设置开机启动服务，已有 systemd 配置保持原值。

两套入口都使用 PID、启动时间、UID 与实例标识确认归属，并对关闭设置等待上限。旧版 jiarun `run_g1_debug.sh all` 仍保留；需要整组自动恢复时使用 `g1_control.sh`。

## 验证边界

定位算法与参数基线为 2026-11-04 23:08 的 `428ef10`。本轮保留初始化窗口与关闭修复，新增故障历史恢复与进程监督。构建、定向测试和隔离启停证据见本次验证记录；不以这些检查代替现场行走漂移或所有严重故障后的定位恢复验收。

2026-11-05 在 3 号机完成两工作区构建，各五组定位定向测试通过。隔离 ROS 域 198 下，两套完整被动入口均成功启动并关闭，Longan 无 console，jiarun 有 console，均无 SDK 运动桥。整组关闭分别约 1.4 秒与 2.1 秒。Longan 定位进程受控异常退出后，整组自动重建至新 LIO 进程约 3.7 秒，手动 restart 至新 LIO 进程约 4.0 秒。这些耗时表示进程启动，不表示已获得有效定位。

独立定位程序两轮 SIGINT 均正常退出，关闭约 0.03 秒；无输入启动等待在约 60.1 秒主动结束。共享生命周期、互斥和退出码检查共 45 项通过，jiarun 另完成完整入口、日志、域和旧入口冲突的定向检查。实测使用隔离数据域，未测试实际运动输出、现场漂移或严重错误后的地图匹配恢复成功率。

用户最终要求已将两处 start 和 restart 默认改为启用 SDK 运动桥；`--actuate` 保留兼容，`--no-actuate` 显式关闭。此最终选项变更经过假命令参数验证，未启动真实运动桥。前述运行耗时来自被动模式。
