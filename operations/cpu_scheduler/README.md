# 动态 CPU 调度

G1 使用全部在线核心，由 Linux 在核心之间调度可运行线程。网口、USB 中断和串行线程会使各核忙碌率有所不同。管理员安装后使用 cgroup v1 `cpu,cpuacct` 权重，普通用户也可用下述后台优先级分配。调度只改相对优先级，CPU 配额为无限，运控的实时策略沿用原配置。

## 一次性安装

在工作区先检查兼容性，再由操作员安装：

```bash
cd /home/unitree/astra-navigation
python3 operations/cpu_scheduler/install.py --user unitree --check
sudo /usr/bin/python3 operations/cpu_scheduler/install.py --user unitree
```

安装需要 root，因为系统 CPU 控制器不允许普通用户创建资源组。安装器将代码复制到 root 所有的 `/usr/local/lib/astra-cpu-scheduler/`，配置写入 `/etc/astra-cpu-scheduler.json`。开机执行的管理员服务只使用这份安装副本。相同用户再次安装会更新代码并保留已有配置；不同用户不能直接覆盖。

`astra-cpu-groups.service` 创建资源组，向目标用户委派各组的 `cgroup.procs` 和 `cpu.shares`，另委派 `background/tasks` 供标注和归档线程独立归组。`astra-cpu-scheduler.service` 以普通用户运行并开机启动。安装器检查资源组和后台状态。

**安装不会接管已经运行的程序。** 在操作员按原流程正常退出、下次启动后，启动入口才会归组。共享 D435 需要等所有使用者正常释放后重新创建采集进程，复用安装前的采集进程不会自动归组。不要为安装调度器在行走中重启程序。

## 仍使用原来的启动命令

参见 [工作区启动说明](../../docs/WORKSPACE_STARTUP.md)。不用每次额外运行调度器，也不用加 `taskset`。

| 角色 | 自动接入的入口 / 进程 | 正常权重 | 拥挤时权重 |
| --- | --- | ---: | ---: |
| control | 自研运控、闭环跟踪器和 SDK 运动桥 | 8192 | 8192 |
| localization | 机身里程计及雷达模式使用的 Point-LIO | 4096 | 4096 |
| critical-sensors | 深度配置所用的共享 D435 采集 | 4096 | 4096 |
| realtime-audio | 豆包实时通话、麦克风和扬声器服务 | 4096 | 4096 |
| navigation | Astra 导航桥、导航工具客户端和 LightNav 终端 | 2048 | 2048 |
| phone | 胸前手机采集、采集启动器及公共传感器管理进程 | 2048 | 2048 |
| realtime-video | Pocket 3/4 采集及其子进程、豆包实时 JPEG 处理 | 1024 | 1024 |
| background | 导航图片标注及归档、语音工具客户端、机体诊断、调度器 | 512 | 128 |

旧工作区调用 `join radar` 或 `run radar` 时，进程进入同一个 `localization` 资源组。

这些值表达同级组竞争时的相对权重。空闲 CPU 时间可以被其他组使用。父组 `/sys/fs/cgroup/cpu/astra-1000` 权重为 1024，与系统其他顶层资源组竞争。LightNav 在远端运行，G1 通过 WebSocket 发送手机图像并接收航点。桥内 OpenCV 使用一个线程，OpenMP 和 OpenBLAS 默认也使用一个线程，OpenMP 默认被动等待。

启动入口在启动运控、获取相机或接替旧执行器前完成归组。加入时回读 `/proc/PID/cgroup`，后续线程、子进程及自动恢复进程继承分组。共享相机通过原位 `exec` 单独归入关键传感器组。

未安装系统配置时，视频处理使用至少 `nice 4`，后台入口使用至少 `nice 8`，其余角色沿用继承的优先级。旧版管理员副本可使用兼容组，升级调度器后启用独立角色。已安装的资源组缺失、不可写或存在异常配额时，新启动会报告异常。组有效但后台状态不新鲜时，内核继续应用当前权重。

## 调节规则与观测

默认每秒采样一次 `/proc/stat` 和 control 组线程的 `/proc/PID/task/TID/schedstat`。只有 control 组存在进程时才进入拥挤模式：整机 CPU 忙碌比例达到 85%，或 control 线程累计等待占“运行加等待”的比例达到 20% 且累计等待至少 10 毫秒，连续 3 次满足后切换。任意模式切换后至少保持 10 秒，因此刚启动时也先观察 10 秒。

恢复需要 CPU 忙碌比例不超过 65%，且累计等待比例不超过 5%（或累计等待低于上述最小值），连续 10 次满足，并达到最短保持时间。等待门槛随实际采样间隔放大，为 `10 毫秒 × max(1, 采样秒数)`。没有 control 进程时恢复正常权重。缺失测量继续显示为未知。线程身份同时使用 PID/TID 与启动时间，避免编号复用污染差分。

这些是累计调度等待指标，不是单次最坏延迟，也不是机器人状态/IMU 接收间隔。每秒调节处理持续竞争，不能保证消除 100 毫秒失联；原有运控超时、急停和安全检查保持原样。

在项目根目录测量各核过去 10 秒的负载，并查看调度状态。

```bash
./astra cpu status --sample-seconds 10
systemctl status astra-cpu-scheduler.service
journalctl -u astra-cpu-scheduler.service -n 60 -f
```

`cpu_sample.per_core_cpu_fraction` 的值为 0 到 1，表示各在线核心在采样窗口内的忙碌比例。`policy` 显示当前使用 `nice_fallback` 或 `cgroup_v1`。`enrollment_ready` 表示资源组可用，`daemon_fresh` 表示后台状态新鲜。`groups` 列出实际 shares、成员和允许的核心。运行中的成员出现在组内后即可确认接入。后台在 `/run/astra-cpu-scheduler/status.json` 更新最新快照，模式切换和错误写入系统 journal。

配置可调整采样间隔、进入/恢复阈值、连续样本数及最短保持时间，字段见 `scheduler.py` 的 `DEFAULTS`。修改后只需 `sudo systemctl restart astra-cpu-scheduler.service`。不要在这里改变运控接收超时。正常停止后台会恢复正常权重；异常退出由 systemd 重启。若被 SIGKILL 或系统故障打断，可能短暂保留上次权重，状态会显示不新鲜。

## 停用与回退

只暂停动态调节：

```bash
sudo systemctl stop astra-cpu-scheduler.service
```

此时仍保留正常的组权重；之后可 `sudo systemctl start astra-cpu-scheduler.service` 恢复。完整停用需同时移开系统配置，避免下次开机时入口等待不存在的组：

```bash
sudo systemctl disable --now astra-cpu-scheduler.service
sudo mv /etc/astra-cpu-scheduler.json /etc/astra-cpu-scheduler.json.disabled
```

现有进程仍留在原组，不在停用时强行迁移；操作员正常退出后，下次新启动不再归组。资源组随系统重启消失。重新启用可恢复配置文件，再 `sudo systemctl restart astra-cpu-groups.service` 和 `sudo systemctl enable --now astra-cpu-scheduler.service`；如果之前曾停止过组服务，先检查调度状态。

## 离线验证

```bash
python3 -m unittest discover -s operations/cpu_scheduler -p 'test_*.py'
python3 operations/cpu_scheduler/install.py --user unitree --output-dir .runtime/cpu-scheduler-validation/units
systemd-analyze verify .runtime/cpu-scheduler-validation/units/*.service
```

测试使用临时文件模拟 cgroup/proc，另用无硬件子进程验证 exec 的 PID、FD 和信号语义，不向真实 cgroup 写入。它们验证逻辑与入口行为；不能代替管理员安装后的内核归组验证和实机负载验收。
