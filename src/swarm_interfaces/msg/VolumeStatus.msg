uint64 volume_id
uint8 STATE_ADMISSIBLE=0
uint8 STATE_MISSING_LIDAR=1
uint8 STATE_MISSING_THERMAL=2
uint8 STATE_MISSING_LEADER=3
uint8 STATE_STALE=4
uint8 STATE_REJECTED=5
uint8 state
string reason
float32 age_lidar_s                    # -1 = never observed
float32 age_thermal_s
float32 age_leader_s
