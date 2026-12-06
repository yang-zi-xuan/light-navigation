# G1 机身里程计

节点订阅 `/lowstate` 和 `/lf/secondary_imu`，用骨盆惯性、足底接触运动学和实时腰部三轴关节状态估计运动。节点在 `/g1/body_odom/lio_velocity` 发布 Mid-360 IMU 坐标系下的速度及协方差，供 Point-LIO 作为辅助观测。`/g1/body_odom/status` 给出输入时钟、足底支撑和估计状态。默认关闭机身 TF 广播。

机身、雷达定位和各自的参数由 `g1_navigation_bringup localization.launch.py` 启动。部署用骨盆陀螺仪零偏位于 `config/body_odometry.yaml`，按本机静置数据取均值。每台机器人单独测量。
