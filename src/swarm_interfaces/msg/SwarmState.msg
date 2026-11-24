Meta meta
string leader_id
uint32 term
builtin_interfaces/Time lease_expiry   # leader lease expiry (REQ-SUC-6); commands after this are stale
string[] membership                    # vehicle ids in the last replicated membership snapshot
DroneStatus[] drones                   # dynamically sized (REQ-S-2)
