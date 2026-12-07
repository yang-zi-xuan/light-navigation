# G1 机身里程计

节点订阅 `/lowstate` 和 `/lf/secondary_imu`，用骨盆惯性、足底接触运动学和实时腰部三轴关节状态估计运动。节点在 `/g1/body_odom/lio_velocity` 发布 Mid-360 IMU 坐标系下的速度及协方差，供 Point-LIO 作为辅助观测。`/g1/body_odom/status` 给出输入时钟、足底支撑和估计状态。默认关闭机身 TF 广播。

骨盆位姿通过 `/g1/body_odom` 发布。导航跟踪器订阅 `/g1/body_odom/tracking`，每条消息给出导航基座 `g1_base_link` 在局部坐标系 `body_odom` 中的位姿、基座速度、采样时间、有效标志和坐标系重置编号。跟踪器据此按拍摄时间查询位姿。

机身估计器由 `astra-body-odometry.service` 独立启动；雷达定位由 `astra-localization.service` 管理。用 `./astra odometry set body` 或 `./astra odometry set lidar` 选择导航位姿来源。机身节点读取两种模式共用的机身基准外参与 `config/body_odometry.yaml`。骨盆陀螺仪零偏按每台机器的静置数据单独测量。
