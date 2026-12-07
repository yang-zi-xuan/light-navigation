# Body-relative cumulative positions and headings for one capture.
std_msgs/Header header
string navigation_session
uint64 navigation_generation
string goal_id
uint64 inference_sequence
uint64 observation_capture_stamp_ns
# Continuous tracker odometry segment in which this image was selected.
uint64 localization_revision_ns
float64 waypoint_dt_s
geometry_msgs/Pose2D[] waypoints
