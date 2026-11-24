# Operator -> current leader only (doc 01 §9.1). Replaces v0.1 OperatorCommand.
uint64 seq
uint8 TYPE_TOGGLE_MODE=0               # Auto <-> MANUAL_LEADER (application mode, not PX4 Manual)
uint8 TYPE_MANUAL_VELOCITY=1
uint8 TYPE_HOLD=2
uint8 TYPE_RELEASE_DRONE=3
uint8 TYPE_SET_INTENT=4
uint8 TYPE_APPOINT_LEADER=5
uint8 type
# Payload (use the fields relevant to `type`)
geometry_msgs/Vector3 velocity         # MANUAL_VELOCITY: m/s, heading-relative per REQ-PAD-5
float32 yaw_rate                       # MANUAL_VELOCITY: rad/s
float32 climb_rate                     # MANUAL_VELOCITY: m/s
string drone_id                        # RELEASE_DRONE / APPOINT_LEADER
MissionIntent intent                   # SET_INTENT
