# G1 关节与惯性里程计

P0 至 P2 使用机身 IMU 与腿关节运动学。偏置先验来自 15 号 2026-11-16 的既有记录。启动时自动处理静止状态，无需单独延长采样。躯干 IMU 只用于成对比对重力方向。

输入为 Unitree ROS 2 Foxy 的 `/lowstate` 和可选 `/secondary_imu`。主输入使用 DDS 源时间戳，不使用雷达 IMU、厂家里程计或地图。节点没有运控接口。

## 构建与启动

在已加载 Foxy、Cyclone DDS 和 Unitree 消息安装环境的终端中构建 ROS 包，再加载该包的 install 环境。

```bash
colcon build --packages-select g1_body_odometry --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch g1_body_odometry body_odometry.launch.py
```

复用 15 号现有 ROS Domain 和 Cyclone DDS 配置。启动可通过 `params_file:=` 指定已有远端配置。现有导航入口与本节点允许并行；该节点不替换 LIO 或导航的输入。

## 输出与状态

| 话题 | 契约 |
| --- | --- |
| `/g1/body_odom` | `nav_msgs/msg/Odometry`，最高 100 Hz，新样本才发布。位姿在 `body_odom`，速度在 `pelvis` 并对应骨盆原点。传感器 QoS。 |
| `/g1/body_odom/status` | `diagnostic_msgs/msg/DiagnosticArray`，默认 10 Hz，可靠 QoS。含模式、姿态和平移有效位、锚点掩码、统计与时间。 |

无可靠支撑时，姿态与平移分别标记有效性。短时惯性桥接之后保持位置并增加不确定度。静止检测根据机体和关节观测成立，无法辨别稳定匀速搬运和静止。躺卧和倾倒姿态下的足端几何门控会抑制锚点创建。起身后重新建立接触时保留已发布的位姿起点。TF 默认关闭，启用时仅在平移有效时广播。

DDS 源时间用于积分。本机用近 10 秒发送与接收时刻差的分箱最小值将它映射到 ROS 时间。缺失 DDS 时间戳的输入会计数并丢弃。输出诊断给出接收和有效输入状态，便于识别有消息但无法估计的情况。接受样本的有效期由单调时钟检查。由于板载时间契约未公开，映射结果为相对延迟较小的时间对齐近似。

官方 29 DoF URDF 的固定版本、校验和和生成方式见 `tools/generate_urdf_geometry.py`。生成的几何表随包构建，节点启动时无需加载 URDF。

## 验证入口

```bash
cmake -S . -B /tmp/g1-body-odom-build -DBODY_ODOMETRY_STANDALONE=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/g1-body-odom-build -j2
ctest --test-dir /tmp/g1-body-odom-build --output-on-failure
```

可用 `g1_body_odom_replay` 回放已有记录，查看锁定阶段位移、时间缺口、重复样本和内核耗时。合成序列用于状态转换与数值回归。动态轨迹没有外部参考时，无法从测试结果得出实机定位精度。
