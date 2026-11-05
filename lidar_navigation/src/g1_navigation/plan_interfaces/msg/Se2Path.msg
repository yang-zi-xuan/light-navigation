# Publication time in the ROS clock; frame_id is map.
std_msgs/Header header
# Monotonically increasing within the planner process, including invalidations.
uint64 plan_id
# False invalidates the preceding plan and requires zero command.
bool valid
string reason
# Original requested world pose, distinct from the last path sample.
geometry_msgs/Pose goal
# Ordered world poses along forward primitives, including the initial pose.
geometry_msgs/Pose[] poses
