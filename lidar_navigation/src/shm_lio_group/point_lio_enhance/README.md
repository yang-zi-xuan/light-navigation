# point-lio-enhance G1 迁移说明

本轮定位算法和参数以 `428ef10` 为基线。当前完整入口见 [启动与重启说明](../../../docs/G1_LIFECYCLE.md)，初始化和退出见 [启动设计](STARTUP_RECOVERY_DESIGN.md)，历史恢复与超时边界见 [恢复设计](RECOVERY_DESIGN.md)。

本目录为 point-lio-enhance 的 G1 Foxy 迁移版本，来源是 BPX 中原名 batch_lio 的定位代码。当前 ROS 包和节点名为 point_lio_enhance，可执行文件为 point_lio_enhance_node。直接订阅 `/utlidar/cloud_livox_mid360` 与 `/utlidar/imu_livox_mid360`，由进程内 `SensorInput` 统一采样时钟并将加速度从 g 转成 SI，再交给 LIO 同步器。默认入口不启动独立 bridge，不依赖 livox_ros_driver2 消息和驱动。任意初始姿态通过 IMU 样本均值的重力方向建立 map 水平方向，起始参考点 XYZ 默认为零，后续保留完整三维位移；地面可见性不参与启动判断。权威参数为本包 [config/g1_lio.yaml](config/g1_lio.yaml)，完整启动入口见 [g1_navigation_bringup](../../g1_navigation/g1_navigation_bringup/README.md)。

G1 使用用户指定的合肥重力加速度 9.7947 m/s²。mapping.gravity 默认 [0,0,-9.7947]，SI 输入对应的 mapping.acc_norm 默认 9.7947。Estimator 中 G_m_s2 在首帧按配置重力模长赋值，IMU 初始化、零偏计算、观测与状态输出沿用同一换算比例 G_m_s2 / acc_norm，G1 配置下该比例为 1。

/g1/odometry/gravity_aligned 为同雷达参考位置的固定朝向输出，g1_world_base 的轴始终平行 map，保留完整 XYZ 和 map 基底线速度。现有六自由度里程计与传感器 TF 继续表示机器人姿态，接口与坐标初始化约定见 G1 入口说明。

定位诊断话题为 /point_lio_enhance/lio_info 和 /point_lio_enhance/lio_state，对应 point_lio_enhance/msg/LioInfo 与 point_lio_enhance/msg/LioState。

`LioState.acc_body_norm` 记录 `acc_body` 三轴向量的模长。此前版本误写为加速度偏置模长，历史 CSV 应忽略该标量并从 `acc_body_x/y/z` 重新计算；三轴向量字段保持可用。本次只修正诊断赋值，滤波状态和算法保持原实现。

## G1 启动与日志约定

G1 定位使用本包 `config/g1_lio.yaml` 作为唯一维护参数。完整定位入口是 `ros2 launch g1_navigation_bringup localization.launch.py`，只启动 LIO。也可使用 `ros2 launch point_lio_enhance independent_mapping_mid360.launch.py`；该入口默认读取同一 G1 参数，可用 `config_file:=/absolute/path/config.yaml` 指定参数。两个入口任选一个，均直接接收原始雷达输入，保留 YAML 中的参数值。

`/g1/lidar/points` 与 `/g1/lidar/imu` 仅作为有订阅者时发布的兼容调试输出。时间映射、QoS、回放配置与故障处理见 [G1_SENSOR_TIME_DESIGN.md](../../../docs/G1_SENSOR_TIME_DESIGN.md)。独立 NTP 线程不占用 ROS 回调；两个原始订阅和同步定时器串行访问输入队列，累计点云发布使用独立回调组。工作线程忙时只更新尚未交接的点云到最新终点，IMU 与速度样本完整保留。惯性队列按 4096 条限制容量，超限明确停止定位，不静默丢样本。

`ros_output.log_enable` 默认开启，`ros_output.log_rate_hz` 默认为 5.0 Hz，仅在启动时读取，取有限正数且不超过纳秒时间分辨率对应的 1e9 Hz。三份 CSV 独立按消息的 ROS 采样时间选择真实样本，每个 0.2 秒时隙最多写一行，输入不足时不补行，重复时间戳跳过，时间倒退时重新建立采样相位。固定相位允许输入抖动下保持长期 5 Hz，相邻行间隔随输入采样时刻变化。日志限采样不改变里程计、诊断话题和 TF 的发布频率。

`ros_output.log_file_path` 默认为 `./lio_log`。每次启动在此目录下建立 `YYYYMMDD_HHMMSS` 子目录，保存 BPX 沿用的 `lio_info_log.csv`、`lio_state_log.csv` 和 `Odometry_to_base_link_log.csv`。三份 CSV 分别记录每帧处理统计、滤波状态及雷达参考点的六自由度里程计；固定轴输出的位置与该参考点相同。`runtime_pos_log_enable` 是旧逐点日志开关，继续关闭。

相对日志路径按进程工作目录解析。通过 `scripts/run_g1_debug.sh localization` 启动时，日志位于工作区 `lio_log`。直接执行 ROS launch 时，日志位于调用终端当前目录的 `lio_log`。节点启动会打印实际绝对目录，目录创建或文件打开失败会明确报告；启动时磁盘可用空间不足 10% 会停止创建日志文件；写入阶段继续检查磁盘余量，不足时跳过写入并告警。

CSV 容量受 `ros_output.log_max_session_mb` 和 `ros_output.log_max_total_mb` 限制，默认分别为 64 MiB 和 512 MiB，均为启动时读取的有限正数。前者约束本次三表合计，后者在启动时扫描 `log_file_path` 内已有 CSV，再叠加当前三表大小。达到上限时关闭 CSV 并告警，保留已有文件，定位输出继续；边界最多超出一行。不协调其它进程同时写入同一目录。

本文下方保留 Point-LIO 上游算法介绍和历史操作说明。部署本迁移时使用上述 G1 入口。迁移来源的 [BPX 历史参数](../../../archive/bpx_lio_config/mid360.yaml) 含原 BPX 安装值，当前 launch 不加载该文件。
# Point-LIO
## Point-LIO: Robust High-Bandwidth Lidar-Inertial Odometry

## 1. Introduction

<div align="center">
    <div align="center">
        <img src="https://github.com/hku-mars/Point-LIO/raw/master/image/toc4.png" width = 75% >
    </div>
    <font color=#a0a0a0 size=2>The framework and key points of the Point-LIO.</font>
</div>

**Point-LIO** is a robust and high-bandwidth LiDAR-inertial odometry with the capability to estimate extremely aggressive robotic motions. Point-LIO has two key novelties that enable a high-bandwidth LiDAR-inertial odometry (LIO). The first one is a point-by-point LIO framework, where the state is updated at each LiDAR point measurement without accumulating them into a frame. This point-by-point update allows an extremely high-frequency odometry output, significantly increases the odometry bandwidth, and also fundamentally removes the artificial in-frame motion distortion in aggressive motions. The second main novelty is a stochastic process-augmented kinematic model which models the IMU measurements as an output, instead of input as in existing filter-based odometry or SLAM systems, of the model. This new modeling method enables accurate localization and reliable mapping for aggressive motions even when IMU measurements are saturated. In experiments, Point-LIO is able to provide accurate, high-frequency odometry (4-8 kHz) and reliable mapping under severe vibrations and aggressive motions with high angular velocity (75 rad s^{-1}) beyond the IMU measuring ranges. And Point-LIO is computationally efficient, robust, versatile on public datasets with general motions. As an odometry, Point-LIO could be used in various autonomous tasks, such as trajectory planning, control, and perception, especially in cases involving very fast ego-motions (e.g., in the presence of severe vibration and high angular or linear velocity) or requiring high-rate odometry output and mapping (e.g., for high-rate feedback control and perception).

## **1.1. Developers:**
The codes of this repo are contributed by:
[Dongjiao He (贺东娇)](https://github.com/Joanna-HE) and [Wei Xu (徐威)](https://github.com/XW-HKU)


## **1.2. Related paper**
Our paper is accepted to Advanced Intelligent Systems(AIS), and is in the process of production. The preprint version is attached here, [Point-LIO_preprint.pdf](https://github.com/hku-mars/Point-LIO/files/10989136/Point-LIO_preprint.pdf)


## **1.3. Related video**
Our accompany video is available on **YouTube**.
<div align="center">
    <a href="https://youtu.be/oS83xUs42Uw" target="_blank"><img src="https://github.com/hku-mars/Point-LIO/raw/master/image/final.png" width=60% /></a>
</div>

## 2. What can Point-LIO do?
### 2.1 Simultaneous LiDAR localization and mapping (SLAM) without motion distortion

### 2.2 Produce high odometry output frequence and high bandwidth

### 2.3 SLAM with aggressive motions even the IMU is saturated

# **3. Prerequisites**

## **3.1 Ubuntu and [ROS](https://www.ros.org/)**
We tested our code on Ubuntu18.04 with ros melodic and Ubuntu20.04 with noetic. Additional ROS package is required:
```
sudo apt-get install ros-xxx-pcl-conversions
```

## **3.2 Eigen**
Following the official [Eigen installation](eigen.tuxfamily.org/index.php?title=Main_Page), or directly install Eigen by:
```
sudo apt-get install libeigen3-dev
```

## **3.3 livox_ros_driver2**
Follow [livox_ros_driver2 Installation](https://github.com/Livox-SDK/livox_ros_driver2).

*Remarks:*
- Since the Point-LIO supports Livox serials LiDAR, so the **livox_ros_driver2** must be installed and **sourced** before run any Point-LIO luanch file.
- How to source? The easiest way is add the line ``` source $Licox_ros_driver2_dir$/install/setup.sh ``` to the end of file ``` ~/.bashrc ```, where ``` $Livox_ros_driver2_dir$ ``` is the directory of the livox ros driver workspace (should be the ``` ws_livox ``` directory if you completely followed the livox official document).

## 4. Build
Clone the repository and colcon_build:

```
    cd ~/$A_ROS_DIR$/src
    git clone https://github.com/hku-mars/Point-LIO.git
    cd Point-LIO
    cd ../..
    colcon build --symlink-install
    source install/setup.sh
```
- Remember to source the livox_ros_driver2 before build (follow 3.3 **livox_ros_driver2**)
- If you want to use a custom build of PCL, add the following line to ~/.bashrc
```export PCL_ROOT={CUSTOM_PCL_PATH}```

## 5. Directly run
Important notes:

A. Please make sure the IMU and LiDAR are **Synchronized**, that's important.

B. Please obtain the saturation values of your used IMU (i.e., accelerator and gyroscope), and the units of the accelerator of your used IMU, then modify the .yaml file according to those settings. That's improtant.

C. The warning message "Failed to find match for field 'time'." means the timestamps of each LiDAR points are missed in the rosbag file. That is important because Point-LIO processes at the sampling time of each LiDAR point.

D. We recommend to set the **extrinsic_est_en** to false if the extrinsic is give. As for the extrinsic initiallization, please refer to our recent work: [**Robust and Online LiDAR-inertial Initialization**](https://github.com/hku-mars/LiDAR_IMU_Init).

E. If a high odometry output frequency without downsample is required, set ``` publish_odometry_without_downsample ``` as true. Then the warning message of tf "TF_REPEATED_DATA" will pop up in the terminal window, because the time interval between two publish odometery is too small. The following command could be used to suppress this warning to a smaller frequency:

in your ros_ws/src,

git clone --branch throttle-tf-repeated-data-error git@github.com:BadgerTechnologies/geometry2.git

Then rebuild, source setup.bash, run and then it should be reduced down to once every 10 seconds. If 10 seconds is still too much log output then change the ros::Duration(10.0) to 10000 seconds or whatever you like.

### 5.1 For Mid360

Connect to your PC to Livox Mid360 LiDAR by following  [Livox-ros-driver2 installation](https://github.com/Livox-SDK/livox_ros_driver2), then

```sh
    cd ~/$Point_LIO_ROS_DIR$
    source devel/setup.sh
    ros2 launch point_lio mapping_mid360.launch.py
    ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

- For livox serials, Point-LIO only support the data collected by the ``` msg_MID360_launch.py ``` since only its ``` livox_ros_driver2/msg/custom_msg ``` data structure produces the timestamp of each LiDAR point which is very important for Point-LIO. ``` rviz_MID360_launch.py ``` can not produce it right now.

- If you want to change the frame rate, please modify the **publish_freq** parameter in the [msg_MID360_launch.py](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/launch_ROS2/msg_MID360_launch.py) of [Livox-ros-driver2](https://github.com/Livox-SDK/livox_ros_driver2) before make the livox_ros_driver2 pakage.

### 5.2 For Avia

As avia's Livox driver is `livox_ros2_driver`, not `livox_ros_driver2`, you need to do as follows.

1. Follow the [Livox official tutorial](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/README.md) to install `livox_ros2_driver` first.
2. Then, you will need to modify the content in the `point_lio` source code by replacing `livox_ros_driver2::msg::CustomMsg` with `livox_ros2_driver::msg::CustomMsg` and replacing `<livox_ros_driver2/msg/custom_msg.hpp>` with `<livox_ros2_driver/msg/custom_msg.hpp>`.

Connect to your PC to Livox Avia LiDAR by following  [Livox-ros2-driver installation](https://github.com/Livox-SDK/livox_ros2_driver), then

```sh
    cd ~/$Point_LIO_ROS_DIR$
    source install/setup.sh
    ros2 launch point_lio mapping_avia.launch.py
    ros2 launch livox_ros2_driver livox_lidar_msg_launch.py
```

### 5.3 For Livox serials with external IMU

mapping_avia.launch theratically supports mid-70, mid-40 or other livox serial LiDAR, but need to setup some parameters befor run:

Edit ``` config/avia.yaml ``` to set the below parameters:

1. LiDAR point cloud topic name: ``` lid_topic ```
2. IMU topic name: ``` imu_topic ```
3. Translational extrinsic: ``` extrinsic_T ```
4. Rotational extrinsic: ``` extrinsic_R ``` (only support rotation matrix)
- The extrinsic parameters in Point-LIO is defined as the LiDAR's pose (position and rotation matrix) in IMU body frame (i.e. the IMU is the base frame). They can be found in the official manual.
5. Saturation value of IMU's accelerator and gyroscope: ```satu_acc```, ```satu_gyro```
6. The norm of IMU's acceleration according to unit of acceleration messages: ``` acc_norm ```

### 5.4 For Velodyne or Ouster (Velodyne as an example)

Step A: Setup before run

Edit ``` config/velodyne.yaml ``` to set the below parameters:

1. LiDAR point cloud topic name: ``` lid_topic ```
2. IMU topic name: ``` imu_topic ``` (both internal and external, 6-aixes or 9-axies are fine)
3. Set the parameter ```timestamp_unit``` based on the unit of **time** (Velodyne) or **t** (Ouster) field in PoindCloud2 rostopic
4. Line number (we tested 16, 32 and 64 line, but not tested 128 or above): ``` scan_line ```
5. Translational extrinsic: ``` extrinsic_T ```
6. Rotational extrinsic: ``` extrinsic_R ``` (only support rotation matrix)
- The extrinsic parameters in Point-LIO is defined as the LiDAR's pose (position and rotation matrix) in IMU body frame (i.e. the IMU is the base frame).
7. Saturation value of IMU's accelerator and gyroscope: ```satu_acc```, ```satu_gyro```
8. The norm of IMU's acceleration according to unit of acceleration messages: ``` acc_norm ```

Step B: Run below

```sh
    cd ~/$Point_LIO_ROS_DIR$
    source install/setup.sh
    ros2 launch point_lio mapping_velody16.launch.py
```

Step C: Run LiDAR's ros driver or play rosbag.

### 5.5 PCD file save

Set ``` pcd_save_enable ``` in launchfile to ``` 1 ```. All the scans (in global frame) will be accumulated and saved to the file ``` Point-LIO/PCD/scans.pcd ``` after the Point-LIO is terminated. ```pcl_viewer scans.pcd``` can visualize the point clouds.

*Tips for pcl_viewer:*
- change what to visualize/color by pressing keyboard 1,2,3,4,5 when pcl_viewer is running. 

```
    1 is all random
    2 is X values
    3 is Y values
    4 is Z values
    5 is intensity
```

# **6. Examples**

## **6.1. Example-1: SLAM on datasets with aggressive motions where IMU is saturated**
<div align="center">
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example1.gif"  width="40%" />
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example2.gif"  width="54%" />
</div>

## **6.2. Example-2: Application on FPV and PULSAR**
<div align="center">
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example3.gif"  width="58%" />
<img src="https://github.com/hku-mars/Point-LIO/raw/master/image/example4.gif"  width="35%" />
</div>

PULSAR is a self-rotating actuated by only one motor, [PULSAR](https://github.com/hku-mars/PULSAR)

## 7. Contact us
If you have any questions about this work, please feel free to contact me <hdj65822ATconnect.hku.hk> and Dr. Fu Zhang <fuzhangAThku.hk> via email.
