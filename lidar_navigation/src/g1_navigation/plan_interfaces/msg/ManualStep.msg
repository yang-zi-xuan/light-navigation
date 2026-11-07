# Queue-owned manual step command for the navigation bridge. A fresh header stamp
# is required; cancel=true ends the named step early.
std_msgs/Header header
string session_id
string request_id
float64 lx
float64 ly
float64 rx
float64 duration_s
bool cancel
