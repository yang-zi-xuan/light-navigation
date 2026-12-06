# Relative to g1_base_link at the start of this open-loop execution.
std_msgs/Header header
string navigation_session
uint64 navigation_generation
string goal_id

# Oldest camera capture used by this prediction, in Unix nanoseconds. Zero means unknown.
uint64 observation_capture_stamp_ns

# Metres forward, metres left, and counterclockwise yaw in radians.
# The executor starts from (0, 0, 0); this array contains only model poses.
geometry_msgs/Pose2D[] waypoints

# Segment duration for successive poses with identical XY positions.
float64 waypoint_dt_s

# Standalone NetNav pivot in radians. A nonzero angle requires an empty waypoint array.
float64 turn_angle_rad
