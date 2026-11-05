# Reference pose observation ROS time, NOT request arrival or model completion time.
# frame_id must be g1_base_link; x forward, y left, angles CCW about world up.
std_msgs/Header header
# Unique nonempty ID. Retransmission must not generate a second goal.
string request_id
float64 x
float64 y
float64 delta_yaw
