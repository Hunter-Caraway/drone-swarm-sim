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

## Safety closure (WP-04b, REQ-SAF-10/12, ADR-7 Option A)
On a fault the adapter goes silent and leaves the reaction to PX4's native failsafes (params untouched, REQ-SAF-11).

**[OPEN] This does not currently stop the vehicle.** In SITL (PX4 1.16.2, default params, no stick input) PX4 reports Position mode, cannot run it
and falls back to its Descend task: no horizontal position or velocity control. Measured from about 9 m/s: about 100 m of travel in 20 s while
descending at 0.7 m/s. See `handoffs/WP-04/02-impl-report.amend-2.md`.

| Condition | Adapter behaviour |
|---|---|
| Following gated setpoints, data older than 0.5 s `[ENG]` (or past `valid_until`) | Drops the goal, streams nothing. A fresh setpoint within 0.5 s `[ENG]` resumes. |
| Still stale after that, or PX4 left Offboard | Latches `gated_setpoint_stale`. |
| `safety/fallback_request` true while streaming, no takeoff/land/disarm pending | Latches `fallback_request` at once. |
| Latched | `status`: health CRITICAL, `fallback_active`, `fallback_reason=...`; one `adapter/ack` CMD_HOLD STAGE_FAILED; `hold` rejected; gated setpoints ignored. Cleared only by an accepted `takeoff`. `land` works. |

A gated setpoint needs a non-zero `meta.measurement_time` on the node clock. Setpoints are ignored while takeoff, land or disarm is pending.
Unit tests: `test/test_watchdog.py` (state machine), `test/test_node_watchdog.py` (ROS node wiring, needs built interfaces). SITL: `test/sitl_wp04b.py`.
