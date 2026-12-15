# Self-aim camera/chain output. Fire execution is still gated by SafetyStatus
# and the tactical layer; this message does not authorize firing by itself.
std_msgs/Header header
uint16 source_version
bool valid
uint32 target_id
bool tracking
bool aim_ready
bool fire_solution_valid
float32 target_age_s
float32 target_confidence
float32 target_range_m
float32 latency_ms
bool heat_blocked
string reason
