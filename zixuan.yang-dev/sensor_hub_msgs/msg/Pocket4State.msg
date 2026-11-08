# DJI Osmo Pocket 4 gimbal and zoom readback in the robot-facing convention.
# Angles come from the camera's own UVC controls after the configured sign and
# zero offset; they are not a calibrated pose or a TF transform.
# header.stamp is the host receive time of the readback.
std_msgs/Header header
string device
bool connected
# True when pan, tilt and zoom readbacks are fresh and valid.
bool valid
# Degrees. pan > 0 looks to the robot's left, tilt > 0 looks up; 0/0 is the
# installed forward direction.
float64 pan_deg
float64 tilt_deg
float64 pan_min_deg
float64 pan_max_deg
float64 tilt_min_deg
float64 tilt_max_deg
# 1.0 is the widest view. zoom_source is "device" when the camera's UVC zoom
# control is used and "digital" when the node crops the published frames.
float64 zoom_ratio
float64 zoom_min_ratio
float64 zoom_max_ratio
string zoom_source
# Approximate horizontal field of view of the published image at the current zoom.
float64 hfov_deg
bool pan_writable
bool tilt_writable
bool zoom_writable
int32 pan_raw
int32 tilt_raw
int32 zoom_raw
string last_error
