# G1 15 Mid360s deployment

This directory adds acquisition for the actual Mid360s detected on G1 15. Board serial is 1421426022480. LiDAR identity is ARMCP7M0036677, device type 35, address 192.168.123.120. The host data interface is eth0 at 192.168.123.164. G1 3 is a different board and must retain separate SSH aliases.

## Sources and build

Official Livox SDK2 master commit c0796f04c143143899c87a773d9f6b7136453c0b, SDK version 1.5.2, fetched 2026-11-04 from https://github.com/Livox-SDK/Livox-SDK2. The original system SDK rejected device type 35. The new SDK is installed only in dependencies/livox_sdk_install.

Official livox_ros_driver2 snapshot version 1.2.8, source commit 21445540f0d100dc86a7e6df312dd70bbdb4afdf, came from this project's vendor/sensors snapshot of https://github.com/Livox-SDK/livox_ros_driver2. Source is dependencies/livox_ws/src/livox_ros_driver2. ROS2 package manifest and launch files were selected before colcon build. Build cache records the isolated SDK library and include directory. No global SDK replacement was performed.

The driver src/lddc.cpp PointCloud2 serializer retains the original upstream file as lddc.cpp.upstream. Output matches the existing G1 contract: packed x/y/z/intensity FLOAT32 at offsets 0/4/8/12, ring UINT16 at 16, time FLOAT32 at 18, point_step 22. time is nanoseconds relative to the frame base_time. The driver's offset_time input contains absolute nanoseconds, so subtraction occurs before conversion to FLOAT32. XYZ is in metres and IMU acceleration remains in g. Existing LIO acceleration_scale converts its IMU input. Source and installed g1_lio.yaml sensor_input.use_ntp are false because this driver publishes local ROS epoch stamps. No safety thresholds or calibration extrinsics were changed.

## Configuration reference

config/g1_15_mid360s.json is valid JSON. Its official Mid360s fields have these roles:

| Key | Meaning |
| --- | --- |
| lidar_summary_info.lidar_type | SDK configuration family selector, official Mid360s value 8 |
| Mid360s.lidar_net_info.cmd_data_port | LiDAR command UDP port, 56100 |
| Mid360s.lidar_net_info.push_msg_port | LiDAR push UDP port, 56200 |
| Mid360s.lidar_net_info.point_data_port | LiDAR point UDP port, 56300 |
| Mid360s.lidar_net_info.imu_data_port | LiDAR IMU UDP port, 56400 |
| Mid360s.lidar_net_info.log_data_port | LiDAR log UDP port, 56500; runtime recording disabled |
| Mid360s.host_net_info[].host_ip | G1 15 eth0 receiving address 192.168.123.164 |
| Mid360s.host_net_info[].cmd_data_port | Host command UDP port, 56101 |
| Mid360s.host_net_info[].push_msg_port | Host push UDP port, 56201 |
| Mid360s.host_net_info[].point_data_port | Host point UDP port, 56301 |
| Mid360s.host_net_info[].imu_data_port | Host IMU UDP port, 56401 |
| Mid360s.host_net_info[].log_data_port | Host log UDP port, 56501; runtime recording disabled |
| lidar_configs[].ip | Verified LiDAR address 192.168.123.120 |
| lidar_configs[].pcl_data_type | Official SDK Cartesian high precision packet selector 1 |
| lidar_configs[].pattern_mode | Official non-repetitive scan selector 0 |
| lidar_configs[].extrinsic_parameter.roll/pitch/yaw | SDK rotation angles in degrees, zero; LIO retains existing downstream extrinsics |
| lidar_configs[].extrinsic_parameter.x/y/z | SDK translation in millimetres, zero; LIO retains existing downstream extrinsics |

config/g1_15_cyclonedds.xml binds eth0, allows discovery multicast, and requests a 16 MiB receive socket buffer. Fragmented PointCloud2 frames are about 440 kB. The original kernel receive maximum 212992 caused fragmented cloud loss and LIO's existing 4096 IMU input safety shutdown. /etc/sysctl.d/91-g1-15-lidar.conf sets net.core.rmem_max=67108864. That dedicated file was absent before deployment. Rollback removes that dedicated file and restores sysctl net.core.rmem_max=212992, then restarts only the affected acquisition/observation units. Other machine DDS participants may retain smaller sockets and global UDP error counts are not a loss metric for this pipeline.

## Acquisition and observation

scripts/start_g1_15_mid360s.sh guards the board serial and a process lock. It starts the isolated official driver, configures sensor normal mode and IMU, and remaps actual sensor data to /utlidar/cloud_livox_mid360 and /utlidar/imu_livox_mid360. No robot motor API is used.

scripts/start_g1_15_observe.sh selects the isolated DDS configuration and explicitly calls fusion_control.sh start --no-actuate. This preserves actuate=false after the generic start command changed to enable the SDK output bridge by default. Do not pass --actuate without new explicit operator authorization. Keep the robot still during LIO initialization.

Temporary persistent-session units were started with:

```bash
systemd-run --user --unit=g1-15-mid360s --property=Restart=no --collect /bin/bash /home/unitree/astra-navigation/lidar_navigation/scripts/start_g1_15_mid360s.sh
systemd-run --user --unit=g1-15-lidar-observe --property=Restart=no --collect /bin/bash /home/unitree/astra-navigation/lidar_navigation/scripts/start_g1_15_observe.sh
systemctl --user status g1-15-mid360s g1-15-lidar-observe
```

These transient units survive SSH session disconnection and stop at robot reboot. Stop only these owned processes with systemctl --user stop g1-15-lidar-observe g1-15-mid360s. Final boot services are owned by the main deployment integration.

## Validation and limits

A continuous 45-second actual sensor window after buffer repair received 449 raw clouds, 8928 raw IMUs, 447 registered clouds, 448 odometry messages, 894 TF messages and 42 local grids. Every 5-second bucket continued refreshing clouds and odometry at approximately 10 Hz. This window began after startup, and both units had already run for more than two minutes when independently checked. No IMU queue protection was disabled. All 55 installed ELF objects resolve their linked libraries after sourcing the intended overlays, and no broken symlinks were found.

Stationary sensing, odometry and map production were verified. Motion accuracy, moving navigation and actuator outputs were not exercised. Phone and Pocket interfaces are outside this sensor-only deployment validation. Full concurrent sensor evidence is recorded by the main deployment integration.
