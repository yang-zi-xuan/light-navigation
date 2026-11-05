std_msgs/Header header
string map_session_id
uint64 control_epoch
uint64 generation
bool enabled
string reason
# Queue stage changes discard the previous path. Repeated heartbeats keep this
# true; consumers apply it once for the named replacement target.
bool discard_previous_path
# Explicit route-edit target, used only to preserve that target if goal/trajectory
# arrives before its clear-path command. Empty means no replacement target.
string replacement_goal_id
