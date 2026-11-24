# swarm_px4_adapter (WP-04)
Only node that talks to PX4. See `adapter_node.py` docstring for the typed command/ack contract (`adapter/command`, `adapter/ack`, `cmd/setpoint_gated`). NED<->ENU lives in `frames.py` (unit tests: `test/test_frames.py`).
