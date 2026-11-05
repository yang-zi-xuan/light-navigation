# 定位同步与无约束扫描

同步器使用 steady_clock 等待 IMU 覆盖，`system.imu_wait_timeout_s` 默认 2 秒；关联与积分仍使用源 ROS 时间。原始点云/IMU 队列有界，超时只丢点云，不静默删掉连续积分输入。

Measures_Thread 为单元素交接槽，前组消费前不覆盖。每帧保留未消费的尾部 IMU/速度样本，下一次交接按顺序追加；初始化统计后清空已用样本。交接后样本超过 4096 条时明确结束定位。

整帧没有有效点面约束时，保留内部惯性状态与尾样本，但不发布该帧 Odometry、TF、点云，也不插入地图。LioInfo 继续记录 lidar_valid_points、lidar_update_batches、tracking_valid。零匹配检查不能识别所有几何退化或替代全局重定位。

测试覆盖真实经过时间、延迟恢复、超时、交接不覆盖、尾样本连续性、初始化与容量。时间映射和单位见 [雷达输入](../../../docs/G1_SENSOR_TIME_DESIGN.md)。
