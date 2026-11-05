std_msgs/Header header
string session_id
uint64 revision
uint64 generation
string active_id
bool completed
# Remaining intermediate items, including the active item; at most four.
NavigationWaypoint[] intermediates
bool has_final
NavigationWaypoint final_goal
# At most four adjacent-segment previews, each carrying its own map version.
NavigationSegmentPreview[] previews
string reason
