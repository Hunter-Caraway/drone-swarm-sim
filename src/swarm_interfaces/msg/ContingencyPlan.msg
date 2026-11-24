# Preloaded link-loss plan sent by the leader to each scout (REQ-LL-1). A disconnected scout
# acts only on its last plan + local map. Timer/limit values are carried here, not defaulted.
Meta meta
string drone_id
geometry_msgs/Point rendezvous_slot
geometry_msgs/Point[] return_corridor  # through verified free space
geometry_msgs/Point safe_area_slot
float32 suspect_ratio                  # heartbeat ratio below which link is SUSPECT
float32 heartbeat_loss_s               # no-heartbeat time before link is LOST
float32 t1_s                           # L1 -> L2 timer
float32 t2_s                           # L2 -> L3 timer
float32 reserve_limit                  # energy fraction at which optional mapping stops
