# Per-category evidence for leader-admissible space. Relay never refreshes evidence:
# meta.measurement_time is the original measurement time.
Meta meta
uint8 CAT_LIDAR_SCOUT=0
uint8 CAT_THERMAL_SCOUT=1
uint8 CAT_LEADER_DISTANT=2
uint8 category
uint64[] voxel_ids
float32 coverage                       # fraction of volume covered in [0,1]
float32 occlusion                      # fraction occluded in [0,1]
float32 pose_sigma_m                   # 1-sigma pose uncertainty at measurement
