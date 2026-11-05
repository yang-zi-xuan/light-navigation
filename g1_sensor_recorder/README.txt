G1 原始传感器录制：方案、操作与实测结果
2026-10-23，机器人 unitree@192.168.112.126
部署目录：/home/unitree/pihai/g1_sensor_recorder

1. 使用

无论感知行走是否运行，都可在机器人终端开始完整录制：
  cd /home/unitree/pihai/g1_sensor_recorder
  ./record_standalone.sh

record_standalone.sh 和 run_record.sh 是同一个完整录制入口。
已有共享采集进程时直接复用；没有时自动启动并预热3秒。已有采集不重复预热。
程序不发送运动指令。
在录制终端按 Ctrl+C 停止，等待 Saved 后再复制数据。
之后可重复启动录制，每次产生新的会话目录。

需要感知行走时，在另一终端正常运行，先录制或先行走均可：
  cd /home/unitree/pihai/hiking_deploy_g1
  ./run_d435_cpp.sh

停止录制不影响仍在运行的 hiking；退出 hiking 也不影响仍在进行的录制。
最后一个使用者退出时才关闭共享相机并恢复原先运行的前置 video_hub_pc4。
共享采集期间前置视频不可用，胸部视频不变。
首次升级时，若仍在运行旧版 hiking，需在机器人静止后退出并重新启动一次。

定时录制：
  ./record_standalone.sh --seconds 60
指定输出目录：
  ./record_standalone.sh --output /home/unitree/pihai/sensor_data
只录 Livox（无需 hiking 运行）：
  ./run_record.sh --livox-only

两个入口的完整模式均在共享设备上动态挂载原生 recorder，停录时卸载。
hiking 仍在使用相机时，启停录制保持相机采集与5556/5557深度发布运行。
相机与Livox的启停时间略有不同，联合使用取共同时间范围。
每次创建新会话目录，默认位于本目录 recordings/。RECORDER_PYTHON 可指定兼容的 Python。
会话目录从录制开始就自带 README.md 和 verify_recording.py。README 在结束时写入本次
实际相机配置和完成状态，并详细说明文件、时间戳、单位及解析方法；交付时复制整个会话目录。

2. 实机环境及原有实现

Ubuntu 20.04，aarch64 Tegra；ROS2 Foxy、CycloneDDS；同时装有 ROS1 Noetic。
DDS 使用 eth0 192.168.123.164，Wi-Fi 192.168.112.126；NVMe约1.9T，检查时可用约1.8T。

已检查 hiking 的 run_d435_cpp.sh、setup_g1_foxy.sh、stream_depth_history.py、
g1_four_policies.yaml 和 CPP_RECORDING.md。
当前 hiking 配置为深度 640×480@60 Hz，capture_frequency_hz=50 是控制侧配置，
本次保持不变，不代表相机帧率。启动脚本运行相机深度发布进程和C++控制器。
现有 recording 保存控制周期、网络输入输出、动作和力矩等，不能替代六路传感器录制。
共享采集进程统一打开深度、RGB和两路IMU；原生录制器使用同一设备的实际流配置。
camera_control通过acquire/release按使用者PID管理采集生命周期，最后一个使用者退出才释放设备。

videohub_pc4 是宇树前置视频采集/编码服务，版本1.0.2.3，使用 /dev/video4。
sysfs和sudo fuser均确认该节点为D435i RGB接口、由该进程占用。
其程序包含1920×1080@15 YUY2输入、H.264与JPEG编码，发布frontvideostream等视频接口。
官方服务控制：/unitree/sbin/mscli stopservice/startservice video_hub_pc4。
前置服务由共享采集生命周期管理；video_hub_pc4_chest 是独立胸部视频服务，不停止它。

3. 设备与正常频率

RealSense D435i：序列号243422073232，固件5.15.1.55，pyrealsense2 2.54.2.5684，USB3 5000M。
本机枚举确认加速度计支持100/200 Hz，陀螺仪支持200/400 Hz。
本机枚举确认深度640×480 Z16支持60 Hz；RGB使用848×480 RGB8@30。
默认按hiking配置启动：深度640×480 Z16@60，RGB848×480 RGB8@30，Accel@200，Gyro@400。
已有共享采集时，录制跟随其实际配置；实际profile写入每次会话的camera_calibration.json。
hiking显式指定的配置若与正在运行的采集配置不一致，会拒绝启动，不会热切相机配置。
共享采集60 Hz录制已完成静止状态实机验收，结果见第6节。
无图像对齐、缩放、滤波和IMU插值/融合，采用SDK输出的原始数据。

Livox现有接口为：
  /utlidar/cloud_livox_mid360   sensor_msgs/msg/PointCloud2
  /utlidar/imu_livox_mid360     sensor_msgs/msg/Imu
MID-360官方点采样率200000点/秒，典型点云组帧率10 Hz，IMU默认200 Hz。
10 Hz是每秒打包10帧点云，不是每秒只测10个点。现有接口实测与这一配置相符。
发布者为宇树bare DDS应用；recorder订阅已有数据，不启动第二个Livox驱动或更改UDP目的端。
本机未读到厂商驱动的源码/固件版本，雷达型号依据现有MID-360接口标识。

点云每点22字节，原样保留x/y/z/intensity(float32)、ring(uint16)、time(float32)。
一次采样约20064点/帧，time值5000～100320000；该字段单位和相对起点尚未确认，保留原值。
IMU实测加速度模长约1.00095；官方Livox原始协议单位为g、角速度rad/s。
导航端使用此接口的加速度时按g转换为m/s²；原始bag保留原值。
orientation全零，不作为有效姿态读取。没有将SLAM点云或地图作为原始点云交付。

4. 时间偏差根因与已实现的处理

本机chrony同时配置机器人内部NTP源192.168.123.161和互联网NTP池。
开机日志显示先按内部时钟回拨891.341040秒，再按互联网源前拨886.467936秒。
检查时本机选择互联网时间，内部源显示^x、约886.5秒差异。
Livox原始header沿用机器人内部时基，因此与这台采集机的Unix时间相差约886秒。

recorder每5秒向192.168.123.161执行一次标准NTP四时间戳测量，起止各测一次。
保存四个原始时标、server_minus_host_ns、往返时间RTT和服务器精度信息。
对落盘的每条Livox消息按NTP测量插值得到：
  aligned_unix_ns = original_header_ns - server_minus_host_ns
点云和IMU使用同一个时钟映射，不分别用接收延迟估计偏移。
每条索引包含bag文件名和SQLite message id，可准确回到原始消息。
RealSense启用SDK global_time，其每帧时间同样映射至采集机Unix时基，并输出aligned_unix_ns。
原始bag、原始header、逐点time和原始SDK时间均保留，不改变机器人或雷达系统时钟。
这是共同软件时基；没有配置额外的硬件触发/PTP同步。

本次录制验证中，NTP server-minus-host约-886.474秒；3次测量RTT分别约
1.593、0.292、0.340毫秒，无对时异常或时钟跳变。
对齐后IMU接收时间减采集时间中位数0.158毫秒，点云中位数101.363毫秒，
后者包含约100毫秒组帧时间。这些值是消息接收延迟，不是全部传感器的总同步误差。
如后续会话出现时钟跳变或NTP不可用，time_alignment.json明确记录原因及valid状态。

5. 保存格式与导航交付

每个会话包含：
  README.md                    本次配置、文件说明和完整解析指引
  verify_recording.py           随数据保存的离线读取及统计脚本
  realsense.bag                 RealSense原生无压缩数据，含四路流和设备元数据
  camera_calibration.json      图像/运动内参、畸变、深度比例、流间出厂外参
  camera_timestamps.csv        帧号、SDK时间域、主机接收时间及aligned_unix_ns
  livox/                       ROS2 SQLite3 bag，1 GiB分卷，完整原始CDR消息
  livox_timestamps.csv         每条落盘消息的原始header与bag接收时间
  livox_aligned_timestamps.csv 同一消息在共同Unix时基的aligned_unix_ns
  time_alignment.json          NTP测量、映射方法、有效性和延迟统计
  clock.csv                    主机Unix/monotonic时间对
  session.json                 模式、帧计数、起止、完成状态及camera_index_boundaries
  recorder.log                 ROS2录制日志
  verification.json            运行离线验收工具后生成的实际帧率和读回统计

RealSense bag用librealsense/RealSense Viewer读取；Livox bag用ROS2 Foxy读取。
导航代码按aligned_unix_ns关联两类数据，保留原始时标用于复查。
ROS2 bag中的原始header未覆盖，不能忽略配套索引而直接按两种原始header混合。
完整交付应包含整个会话、recorder源码、此说明及相机—雷达安装外参。
相机流间出厂外参已自动保存；机器人安装外参需要使用实际标定结果，不能凭空填值。

相机回调将时间戳入队，独立录制线程约每0.1秒写入CSV，SDK连续写入原生bag。
动态挂载/卸载recorder时，CSV可能含bag范围之外的首尾边界行，session.json中的
camera_index_boundaries记录边界信息。按stream、frame_number及sensor_timestamp_ms关联；
实际录制帧以bag读回为准，bag内部丢帧查看读回帧号连续性。

6. 实测验收（深度640×480@60 Hz）

本次会话：/home/unitree/pihai/g1_sensor_recorder/recordings/20261023_184405_858841
从未运行采集的状态启动，预热3秒后正式录制约5秒，文件总量0.367 GiB。
以下频率用(N-1)/(最后采集时间-首个采集时间)计算：

流                    配置Hz       实测Hz       落盘条数
D435i 深度             60           59.947       301
D435i RGB              30           30.005       151
D435i 加速度计         200          200.526      1007
D435i 陀螺仪           400          399.160      2005
Livox 点云             10           9.969        44
Livox IMU              200          199.966      888

相机四路帧号均无缺口，原生bag读回计数与采集CSV逐路完全一致。
Livox包成功反序列化；time_alignment_valid=true；completed=true。

共享生命周期已验证：录制独立启动采集，另一个使用者按hiking相同方式加入；
停止录制后采集持续，第二次录制正常完成，最后一个使用者释放后前置视频恢复。
期间深度发布实测59.812 Hz，最大消息间隔34.239毫秒，消息序号无缺口。
在机器人静止状态验证，未启动运动控制。

离线验收命令（不启动传感器、不向机器人发布数据）：
  source /opt/ros/foxy/setup.bash
  /home/unitree/pihai/hiking_deploy_g1/.venv/bin/python \
    /home/unitree/pihai/g1_sensor_recorder/verify_recording.py 会话目录

7. 带宽、容量与并行运行

所选无压缩载荷：深度36.864 MB/s，RGB36.6336 MB/s，图像合计73.4976 MB/s。
Livox点云约4.41 MB/s，合计约77.9 MB/s、280.5 GB/小时，另计索引与元数据。
按约310 GB/小时预留，本机约1.8T可用空间对应约6小时；以实际剩余空间为准。
直接写本地NVMe，正常停止后再复制给导航同事，不实时通过Wi-Fi搬运全部图像。

完整录制可单独运行，也可与感知行走共用同一采集进程；两者启动、退出顺序不限。
录制停止后等待Saved再交付；最后一个使用者退出时释放相机。仅录Livox直接订阅已有DDS数据。

官方资料：
MID-360规格：https://www.livoxtech.com/mid-360/specs
MID-360协议：https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html
RealSense录制接口：https://github.com/realsenseai/librealsense/blob/v2.55.1/doc/record-and-playback.md
