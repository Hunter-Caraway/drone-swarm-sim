Meta meta
string task_id
string drone_id
uint8 TYPE_FRONTIER=0
uint8 TYPE_STRUCTURE_PERIMETER=1
uint8 TYPE_ENVELOPE_VERIFY=2
uint8 TYPE_REOBSERVE=3
uint8 TYPE_HOLD=4
uint8 TYPE_RENDEZVOUS=5
uint8 TYPE_RETURN_SAFE_AREA=6
uint8 TYPE_ESCORT_LEADER=7
uint8 type
geometry_msgs/Point goal               # meta.frame_id
string ref_id                          # structure / observation / volume id the task refers to (optional)
float32 max_speed_mps                  # constraint; 0 = planner default
float32 min_alt_agl_m                  # constraint; 0 = unset
float32 max_alt_agl_m                  # constraint; 0 = unset
