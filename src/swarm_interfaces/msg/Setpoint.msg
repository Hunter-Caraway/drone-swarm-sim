# Gated flight setpoint (arbiter->gate->adapter). Frame in meta.frame_id (ENU 'map' for now).
Meta meta
uint8 TYPE_POSITION=0
uint8 TYPE_VELOCITY=1
uint8 type
geometry_msgs/Point position          # ENU, meters (used when type=POSITION)
float32 yaw                           # rad, ENU; NaN = unset
geometry_msgs/Vector3 velocity        # m/s, heading-relative body (used when type=VELOCITY)
float32 yaw_rate                      # rad/s; NaN = unset
float32 max_speed_mps                 # 0 = unset
