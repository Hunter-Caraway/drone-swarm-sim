# swarm_px4_adapter (WP-04)
Only node that talks to PX4. See `adapter_node.py` docstring for the typed command/ack contract (`adapter/command`, `adapter/ack`, `cmd/setpoint_gated`). NED<->ENU lives in `frames.py` (unit tests: `test/test_frames.py`).

Command semantics (`flight_logic.py`, unit tests `test/test_state_machine.py`):
| Command | Behaviour |
|---|---|
| `arm` | PX4 Hold mode, then arm. Vehicle stays grounded: no Offboard, no setpoint stream. PX4 preflight auto-disarm (`COM_DISARM_PRFLT`, default) still applies. |
| `takeoff` | The only entry into Offboard: stream, mode switch (+ arm), climb. |
| `disarm` | Only while the PX4 land detector says landed. Otherwise rejected `airborne_use_land` (or `land_state_unknown`), nothing changes. |
| `land` | NAV_LAND; the stream stays on until PX4 leaves Offboard. |
| `hold` | Setpoint := current pose. |
