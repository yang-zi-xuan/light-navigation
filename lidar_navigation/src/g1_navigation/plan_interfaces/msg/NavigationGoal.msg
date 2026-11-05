std_msgs/Header header
string map_session_id
string goal_id
uint64 generation
uint64 control_epoch
float64 x
float64 y
bool has_yaw
float64 yaw

# Standalone waypoint-queue command. Fusion uses its original fields above.
string session_id
bool active
string waypoint_id
bool intermediate
geometry_msgs/Pose pose
# Terminal-yaw choice for the standalone queue path.
bool queue_has_yaw true
