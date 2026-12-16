# Autonomous strategy-layer output. This is not an operator command and does
# not authorize motion or firing by itself.
std_msgs/Header header
uint16 source_version
bool valid
string phase                 # normalized match phase; empty/UNKNOWN when not available
float32 time_remaining_s
float32 own_control_degree
float32 enemy_control_degree
string posture               # AGGRESSIVE / BALANCED / DEFENSIVE
bool strategy_goal_valid
float32 strategy_goal_age_s
string strategy_goal_route_key
bool base_threat             # an observed ENEMY is within the configured defended area
bool tunnel_required         # the selected strategy route crosses a tunnel
bool tunnel_route_confirmed  # the selected tunnel route was pre-confirmed/validated
bool pursue_valid
uint32 pursue_target_id
float32 pursue_target_x_m
float32 pursue_target_y_m
uint32 local_enemy_count
uint32 local_friend_count
bool local_superiority_ok
string reason
