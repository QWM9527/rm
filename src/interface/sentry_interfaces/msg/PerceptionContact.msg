uint8 CLASS_UNKNOWN=0
uint8 CLASS_FRIEND=1
uint8 CLASS_ENEMY=2

uint32 id
uint8 classification           # CLASS_UNKNOWN / CLASS_FRIEND / CLASS_ENEMY
float32 confidence
float32 age_s                  # age of the source observation
float32 range_m
float32 bearing_rad
float32 relative_x_m           # in the containing header's frame
float32 relative_y_m
bool position_valid
