# Referee/match adapter output. Rules and units for control degree are defined
# by the season's official manual; this contract only carries the values.
std_msgs/Header header
uint16 source_version
bool valid
bool match_active
bool paused
string phase                 # PREP / EARLY / MID / LATE / END / PAUSED / ENDED
float32 time_remaining_s
float32 own_control_degree
float32 enemy_control_degree
bool alive
float32 hp_ratio
uint16 ammo_remaining
bool at_supply
bool supply_available
