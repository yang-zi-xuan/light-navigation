# Raw USB control readback, not a calibrated pose or a TF transform.
# header.stamp is the host receive time of this readback. Invalid messages
# retain the last read time (or zero when no valid read has been received).
std_msgs/Header header
string angle_reference
string timestamp_source
bool connected
# True only when all pan/tilt/zoom readbacks are fresh and valid. Unknown
# roll and an uncalibrated zoom ratio do not make these three controls invalid.
bool valid
bool pan_valid
bool tilt_valid
bool roll_valid
bool zoom_valid
bool zoom_ratio_valid
# Device pan/tilt convention converted from arcseconds to radians. Do not
# interpret these angles as calibrated ROS yaw/pitch or world orientation.
float64 pan_rad
float64 tilt_rad
float64 roll_rad
float64 zoom_ratio
int32 pan_raw
int32 tilt_raw
int32 zoom_raw
float64 pan_min_rad
float64 pan_max_rad
float64 pan_step_rad
float64 tilt_min_rad
float64 tilt_max_rad
float64 tilt_step_rad
int32 zoom_min_raw
int32 zoom_max_raw
int32 zoom_step_raw
bool pan_writable
bool tilt_writable
bool zoom_writable
string last_error
