std_msgs/Header header
unique_identifier_msgs/UUID permission_id
nav_msgs/Path path
float32 speed_limit
# Optional scheduled speeds at path knots (m/s), matching their ROS arrival stamps.
float64[] speeds
# Optional follower read-only leader observation transformed into local odom frame.
bool has_leader
k7_msgs/FleetState leader_state
float32 gap
float32 lateral_offset
