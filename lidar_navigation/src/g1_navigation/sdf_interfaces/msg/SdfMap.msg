bool initialize
std_msgs/Header header
uint64 revision
sdf_interfaces/Vec2i map_size
sdf_interfaces/Vec2d origin
float64 scale
# SDF value for every 0.1 m cell, in metres. float32 is sufficient for the
# planner's clearance thresholds and avoids duplicating 64-bit values in DDS.
float32[] sdf
