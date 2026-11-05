# One on-demand snapshot assembled from independent sensor buffers.
std_msgs/Header header
string request_id
string session_id
bool success
string error
sensor_hub_msgs/BufferedSample[] samples
string[] missing_streams
string[] stale_streams
