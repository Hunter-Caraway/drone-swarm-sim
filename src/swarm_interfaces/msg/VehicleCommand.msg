# Directed discrete command (arbiter/supervisor->adapter)
Meta meta
string vehicle_id                     # must match the addressed /uav_N; adapter rejects a mismatch (REQ-ID-4)
uint8 CMD_ARM=0
uint8 CMD_DISARM=1
uint8 CMD_TAKEOFF=2
uint8 CMD_LAND=3
uint8 CMD_HOLD=4
uint8 command
string command_id                     # opaque correlation id echoed in the ack
float32 altitude_m                    # for TAKEOFF; 0/NaN otherwise
