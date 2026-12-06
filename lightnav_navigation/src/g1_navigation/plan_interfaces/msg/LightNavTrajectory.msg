# Body-relative cumulative positions and headings for one capture.
std_msgs/Header header
string navigation_session
uint64 navigation_generation
string goal_id
uint64 inference_sequence
uint64 observation_capture_stamp_ns
float64 waypoint_dt_s
geometry_msgs/Pose2D[] waypoints
