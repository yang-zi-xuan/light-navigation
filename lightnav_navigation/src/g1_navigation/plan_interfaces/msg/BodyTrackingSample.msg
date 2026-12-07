# Pose of g1_base_link in body_odom, and twist at that origin in g1_base_link axes.
# The mapped acquisition stamp, validity and coordinate segment belong to this sample.
std_msgs/Header header
uint64 epoch_ns
bool valid
geometry_msgs/Pose pose
geometry_msgs/Twist twist
