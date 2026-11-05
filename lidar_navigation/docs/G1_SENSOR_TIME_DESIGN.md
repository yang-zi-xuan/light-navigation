# 雷达输入与时间

Point-LIO 直接订阅 `/utlidar/cloud_livox_mid360` 和 `/utlidar/imu_livox_mid360`，QoS 为 best effort、volatile，队列深度分别为 5、200。PointCloud2 的 x/y/z/intensity 为 float32，ring 为 uint16，time 为帧内纳秒偏移；两路 frame 为 livox_frame。

启动时通过机器人内部 NTP 参考选择三次有效查询中 RTT 最短的一次，冻结共享偏移：`aligned=original-server_minus_host`。保留源采样时间和逐点偏移，不用到达时间代替。NTP 暂时失联继续使用固定映射；时钟跳变或传感器时间回退锁存故障，重启定位建立新会话。

IMU 加速度按配置乘 9.7947 转成 m/s²，协方差乘其平方；角速度保留 rad/s。无有效四元数时 orientation_covariance[0]=-1。重力为 `[0,0,-9.7947]`，禁止重复换算。

输入与同步器串行访问，NTP 等待独立运行。工作线程忙时保留连续 IMU/速度样本；容量不足明确停止，不静默截断积分数据。同步连续性见 [定位输入说明](../src/shm_lio_group/point_lio_enhance/DRIFT_REPAIR_DESIGN.md)。

`/g1/lidar/points`、`/g1/lidar/imu` 仅按需发布调试输出，LIO 不回订阅；输入输出 remap 同名时禁止回发。`/g1/sensors/status` 报告固定偏移、RTT、计数、年龄与回调耗时。

回放已映射 ROS 时间且加速度为 SI 的数据时，改输入话题并设置 `sensor_input.use_ntp=false`、`acceleration_scale=1.0`、`publish_debug=false`。固定映射不能消除路径不对称和长期时钟漂移，运行验证需同时看双流频率与时间残差。
