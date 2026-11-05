# Unique item ID, UTF-8 up to 128 bytes; pose in map, metres and quaternion.
string id
geometry_msgs/PoseStamped pose
# Existing queue clients require terminal yaw; Codex may omit it.
bool has_yaw true
