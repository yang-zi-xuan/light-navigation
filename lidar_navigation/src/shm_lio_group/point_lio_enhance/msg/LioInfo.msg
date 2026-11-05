std_msgs/Header header

# Lidar Size, IMU Size, Vel Size
int32 lidar_size
int32 downsample_lidar_size
int32 time_seq_size
int32 imu_size
int32 vel_size

# Time Diff and process time const
float64 time_diff_now_and_last
float64 time_process
float64 time_downsample
float64 time_update
float64 time_pub
float64 time_map_increament

# Map Size
int32 ivox_map_size

# 本帧实际采用的点面约束和批次数。false 时停止 odom/cloud 发布及地图插入。
int32 lidar_valid_points
int32 lidar_update_batches
bool tracking_valid

# 进程内恢复每接受一个历史种子加一。计数变化表示位姿已由历史状态重置，
# 此前的目标与轨迹针对旧位姿生成，导航队列据此清空。LIO 重新初始化时从 0 重计，任何变化都视为重置。
uint32 recovery_count
