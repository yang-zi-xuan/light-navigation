# G1 底层运控

本目录部署Unitree G1策略、共享深度采集和控制录制，属于Longan根仓库。外部 `/home/unitree/pihai` 独立维护；本目录修改不覆盖或重启它。

## 当前入口

从本目录运行：

```bash
source setup_g1_foxy.sh
python instinct_onboard/scripts/build_tensorrt.py --all
cmake -S instinct_onboard/cpp -B instinct_onboard/cpp/build
cmake --build instinct_onboard/cpp/build -j2
./run_d435_cpp.sh                # dry-run
./run_d435_cpp.sh --nodryrun     # 实机运控
```

运行配置为 `instinct_onboard/configs/g1_four_policies.yaml`，可用 `--config`替换。C++入口使用SDK2/TensorRT，默认dry-run；Python入口使用同一策略配置，不能与C++同时控制机器人。模型路径、历史长度、PD、关节映射及深度采样以选定配置和部署包为准。

`run_d435_cpp.sh`通过本检出目录的共享相机管理器复用/启动深度流，再运行控制器；它不是单纯的相机查看命令。启动后等待START，回到默认姿态后等待策略选择；L2/R2为立即电机关闭。完整按钮、策略及构建参数见 [C++入口](instinct_onboard/cpp/README.md)。

雷达目标要驱动本运控，还须使用[雷达实机入口](../lidar_navigation/ASTRA_FUSION.md) `fusion_control.sh start --actuate`。底层运控运行不等于雷达运动输出桥已启用。

## 数据与策略

- 相机只采集一次；Hiking按控制tick构造历史，D435按capture索引构造历史，不能混用帧顺序或归一化。
- 原始深度乘设备比例转米，预处理与模型导出契约一致。网络输出、混合目标和实际发送关节目标应分别保存。
- 改ONNX后重新生成匹配engine；改配置后按正常流程重启对应控制器，不在运行目录切换分支。
- 实机与仿真使用不同DDS环境；`setup_g1_foxy.sh`用于本机部署，`sim2sim/env_sim.sh`用于隔离仿真。
- 模型导出或数值检查不证明地形运动能力；旧D435 5800包未通过楼梯部署验收。

## 文档

| 入口 | 内容 |
| --- | --- |
| [C++控制器](instinct_onboard/cpp/README.md) | 当前策略、按钮、TensorRT与运行配置 |
| [部署框架](instinct_onboard/README.md) | Python、ROS/DDS与环境依赖 |
| [策略适配契约](docs/POLICY_CONTRACT.md) | 关节/观测/动作/历史边界 |
| [控制录制](docs/CPP_RECORDING.md) | 原始输入输出、离线读回和可视化 |
| [sim2sim](sim2sim/README.md) | MuJoCo场景与闭环测试 |

源码来自 [project-instinct/instinct_onboard](https://github.com/project-instinct/instinct_onboard)，CRC来自 [g1_crc](https://github.com/ZiwenZhuang/g1_crc)，消息/DDS来自 [unitree_ros2](https://github.com/unitreerobotics/unitree_ros2)。模型、引擎、录制数据和构建产物留在本地。
