std_msgs/Header header

int32 cnt

# vel
float64[3] vel_world
float64[3] vel_body
# accel
float64[3] acc_world
float64[3] acc_body
float64 acc_body_norm

# state pos
float64[3] pos_world

# gyro
float64[3] omega_body

# offset
float64[3] gyro_bias
float64[3] accel_bias

# Gravity
float64[3] gravity

# imu
float64[3] imu_accel
float64[3] imu_gyro
float64 imu_accel_norm