# Queue-owned manual step command for the navigation bridge. A fresh header stamp
# is required; cancel=true ends the named step early.
std_msgs/Header header
string session_id
string request_id
# Executed in order without stopping between segments; empty only when cancel=true.
ManualSegment[] segments
bool cancel
