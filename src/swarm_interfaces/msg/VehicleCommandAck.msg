# Adapter->caller progress/result
Meta meta
string vehicle_id
uint8 command                         # mirrors VehicleCommand.command
string command_id
uint8 STAGE_RECEIVED=0
uint8 STAGE_REJECTED=1
uint8 STAGE_PX4_ACK=2
uint8 STAGE_COMPLETED=3
uint8 STAGE_FAILED=4
uint8 stage
string detail                         # free text, e.g. "wrong_vehicle", "busy_with=takeoff"
