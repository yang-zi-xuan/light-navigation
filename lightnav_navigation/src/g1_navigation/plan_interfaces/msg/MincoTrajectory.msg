# Relative to g1_base_link at the start of this open-loop execution.
std_msgs/Header header
string navigation_session
uint64 navigation_generation
string goal_id

# Metres forward, metres left, and counterclockwise yaw in radians.
# The executor starts from (0, 0, 0); this array contains only model poses.
geometry_msgs/Pose2D[] waypoints

# Segment duration for successive poses with identical XY positions.
float64 waypoint_dt_s
