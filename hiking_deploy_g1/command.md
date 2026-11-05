# 常用入口

在本目录执行，配置与按钮见 [README.md](README.md)。

```bash
./run_d435_cpp.sh                       # dry-run
./run_d435_cpp.sh --nodryrun             # 实机
./run_d435_cpp.sh --nodryrun --record    # 实机并录制
```

隔离仿真分别在两个终端加载 `sim2sim/env_sim.sh`：

```bash
source sim2sim/env_sim.sh
python sim2sim/g1_mujoco_bridge.py
```

```bash
source sim2sim/env_sim.sh
python instinct_onboard/scripts/g1_parkour_laptop.py --zmq_addr tcp://127.0.0.1:5556 --nodryrun
```

不要混用实机与仿真的DDS环境，也不要并行启动两个运控输出源。
