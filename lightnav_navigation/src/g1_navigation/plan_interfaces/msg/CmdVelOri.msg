# 头部分，便于追踪消息发布时间
std_msgs/Header header
string map_session_id
string goal_id
uint64 generation
uint64 control_epoch
bool fusion_valid

# 速度命令（机体坐标系下）
float64 v_x
float64 v_y
float64 v_yaw
float64 ori_yaw

# 力和力矩命令（机体坐标系下，来自MPC前馈控制）
float64 f_x      # X方向力 (N)
float64 f_y      # Y方向力 (N)
float64 tau_z    # 绕Z轴力矩 (N·m)

# 决定是否云台跟随底盘且不旋转的标志位
int32 follow_chassis

# 25cm狗洞区域伸缩变形标志，1表示进入/保持变形模式，0表示正常
int32 cross_hole_deform
