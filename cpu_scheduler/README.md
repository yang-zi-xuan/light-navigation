# 动态 CPU 调度

适用于当前 G1 的 Linux cgroup v1 `cpu,cpuacct` 层级。仍使用全部 8 个核心，由内核按竞争情况分配时间；不设固定绑核、CPU 配额或实时调度策略。此功能只管理 CPU 权重，不负责启动、停机或重启机器人程序。

## 一次性安装

在工作区先检查兼容性，再由操作员安装：

```bash
cd /home/unitree/astra-navigation
python3 cpu_scheduler/install.py --user unitree --check
sudo /usr/bin/python3 cpu_scheduler/install.py --user unitree
```

安装需要 root，因为系统 CPU 控制器不允许普通用户创建资源组。安装器将代码复制到 root 所有的 `/usr/local/lib/astra-cpu-scheduler/`，配置写入 `/etc/astra-cpu-scheduler.json`。开机执行的管理员服务只使用这份安装副本。相同用户再次安装会更新代码并保留已有配置；不同用户不能直接覆盖。

`astra-cpu-groups.service` 创建资源组，只向目标用户委派各组的 `cgroup.procs` 和 `cpu.shares`。`astra-cpu-scheduler.service` 以普通用户运行，设置开机启动；安装成功必须同时读到有效资源组和新鲜的后台状态。后台不具备启动运控或迁移其他用户进程的职责。

**安装不会接管已经运行的程序。** 在操作员按原流程正常退出、下次启动后，启动入口才会归组。共享 D435 需要等所有使用者正常释放后重新创建采集进程，复用安装前的采集进程不会自动归组。不要为安装调度器在行走中重启程序。

## 仍使用原来的启动命令

参见 [工作区启动说明](../WORKSPACE_STARTUP.md)。不用每次额外运行调度器，也不用加 `taskset`。

| 角色 | 自动接入的入口 / 进程 | 正常权重 | 拥挤时权重 |
| --- | --- | ---: | ---: |
| control | `hiking_deploy_g1/run_d435_cpp.sh`，含运控及其 DDS、推理线程 | 8192 | 8192 |
| critical-sensors | `start_g1_15_mid360s.sh` 原始雷达驱动；共享 D435 实际采集进程 | 4096 | 4096 |
| radar | `fusion_control.sh start/restart` 的生命周期管理及其定位、地图、规划、跟踪、控制台子进程 | 2048 | 1024 |
| phone | `run_phone_sensors.sh`、`run_g1_15_sensors.sh` 的采集进程 | 1024 | 512 |
| background | `run_codex.sh --bridge-only` 常驻工具桥、调度器自身及联合启动入口 | 512 | 128 |

这些值是同级组竞争时的相对权重，不是 CPU 百分比、核心数或时延保证。空闲资源可以被其他组使用。父组 `/sys/fs/cgroup/cpu/astra-1000` 权重为 1024，与系统其他顶层资源组继续竞争；未经过这些入口启动的程序不受本方案归组。MCP 自带的临时工具桥仍继承调用方资源组。

启动入口在启动运控、获取相机或接替旧雷达前完成归组。加入时回读 `/proc/PID/cgroup`，保留原有 PID、锁、信号和退出处理；后续线程、子进程及雷达自动恢复进程继承分组。共享相机通过原位 `exec` 单独归入关键传感器组，不受第一个使用者角色影响。

未安装系统配置时，入口明确提示“未启用”，继续原来的启动流程。已安装但组缺失、不可写或存在异常配额时，新启动会失败并报错，不继续替换旧实例。组有效但后台状态不新鲜时，入口提示调节异常，内核仍按当前权重调度。

## 调节规则与观测

默认每秒采样一次 `/proc/stat` 和 control 组线程的 `/proc/PID/task/TID/schedstat`。只有 control 组存在进程时才进入拥挤模式：整机 CPU 忙碌比例达到 85%，或 control 线程累计等待占“运行加等待”的比例达到 20% 且累计等待至少 10 毫秒，连续 3 次满足后切换。任意模式切换后至少保持 10 秒，因此刚启动时也先观察 10 秒。

恢复需要 CPU 忙碌比例不超过 65%，且累计等待比例不超过 5%（或累计等待低于上述最小值），连续 10 次满足，并达到最短保持时间。等待门槛随实际采样间隔放大：`10 毫秒 × max(1, 采样秒数)`。没有 control 进程时恢复正常权重；缺失测量不会被当作正常测量。线程身份同时使用 PID/TID 与启动时间，避免退出后的编号复用污染差分。

这些是累计调度等待指标，不是单次最坏延迟，也不是机器人状态/IMU 接收间隔。每秒调节处理持续竞争，不能保证消除 100 毫秒失联；原有运控超时、急停和安全检查保持原样。

查看实际归组与权重：

```bash
python3 /home/unitree/astra-navigation/cpu_scheduler/scheduler.py status --json
systemctl status astra-cpu-scheduler.service
journalctl -u astra-cpu-scheduler.service -n 60 -f
```

`installed` 表示配置已安装，`enrollment_ready` 表示资源组可用，`daemon_fresh` 表示同一开机周期、同一后台进程有新鲜心跳。`groups` 列出实际 shares、无限配额 `-1`、CPU 使用计数、成员 PID、进程名、CPU 分组及允许的核心列表。必须在各业务组看到对应进程，才能确认业务已接入；空组不表示已接管。后台心跳在 `/run/astra-cpu-scheduler/status.json`，只保留最新快照；启动、模式切换、退出和错误以 JSON 行写入系统 journal。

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
python3 -m unittest discover -s cpu_scheduler -p 'test_*.py'
python3 cpu_scheduler/install.py --user unitree --output-dir .runtime/cpu-scheduler-validation/units
systemd-analyze verify .runtime/cpu-scheduler-validation/units/*.service
```

测试使用临时文件模拟 cgroup/proc，另用无硬件子进程验证 exec 的 PID、FD 和信号语义，不向真实 cgroup 写入。它们验证逻辑与入口行为；不能代替管理员安装后的内核归组验证和实机负载验收。
