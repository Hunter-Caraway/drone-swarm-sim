# One directed link as seen by a vehicle (used inside DroneStatus).
string peer_id
uint8 state                    # LinkQuality.STATE_* values
float32 ratio                  # heartbeat receive ratio in [0,1]
