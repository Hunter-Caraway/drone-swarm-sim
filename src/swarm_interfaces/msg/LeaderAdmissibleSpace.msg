# Replaces v0.1 LeaderSafeEnvelope. Policy scores, not calibrated probabilities.
Meta meta
uint64 version
geometry_msgs/Point grid_origin
float32 cell_size_m                    # horizontal grid resolution
float32 z_min_agl_m
float32 z_max_agl_m
uint32 size_x
uint32 size_y
VolumeStatus[] volumes
