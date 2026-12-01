# One constant joystick segment of a manual step. Segments of one step run back
# to back without a neutral packet between them; the controller's own
# acceleration limits blend one segment into the next.
# Axes in [-1, 1]; lx right, ly forward, rx turn right. The controller applies its own deadband.
float64 lx
float64 ly
float64 rx
# Seconds this segment is held before the next one starts, at least 0.05.
float64 duration_s

# SI relative pose plus speed caps, used only by the SONIC outlet.
float64 forward_m
float64 left_m
float64 turn_rad
float64 speed_m_s
float64 turn_speed_rad_s
