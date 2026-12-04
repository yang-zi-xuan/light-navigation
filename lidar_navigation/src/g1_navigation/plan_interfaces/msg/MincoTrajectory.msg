# 头部分，便于追踪消息发布时间
std_msgs/Header header
string map_session_id
string goal_id
uint64 generation
uint64 control_epoch
bool has_terminal_yaw

# 头部 pva 参数（假设每个为 3 维数组：位置、速度、加速度分别对应 x, y, z 方向）
float64[3] head_position
float64[3] head_velocity
float64[3] head_acceleration

# 尾部 pva 参数
float64[3] tail_position
float64[3] tail_velocity
float64[3] tail_acceleration

# 终点期望航向，map 坐标系，单位 rad。移动阶段由 MPC 使用轨迹切线航向，
# 进入终点位置阈值后切换到该字段执行原地对齐。
float64 terminal_yaw

# 轨迹分段数
int32 piece_n

# 轨迹中的控制点，数量为 piece_n-1
geometry_msgs/Point[] points

# 轨迹中控制点周围是否拥挤，数量为 piece_n-1
int32[] is_point_spacious

# 对应每段的时间差，数量为 piece_n
float64[] times

# 轨迹与狗洞黑色区域有效相交的原始时间区间，单位秒，相对于本条轨迹起点
float64[] cross_hole_enter_times
float64[] cross_hole_exit_times

# 考虑提前伸缩和离开后保持的生效时间区间，单位秒，相对于本条轨迹起点
float64[] cross_hole_active_start_times
float64[] cross_hole_active_end_times

# 每个有效相交段命中的黑像素数量，用于调试和阈值确认
int32[] cross_hole_black_pixel_counts

# Queue command identity; empty session and generation zero retain standalone legacy mode.
string navigation_session
uint64 navigation_generation

# Optional world-frame yaw at the head, every interior point, and the tail.
# The waypoint tracker uses these knots directly with the corresponding segment times.
float64[] waypoint_yaws
