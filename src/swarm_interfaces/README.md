# swarm_interfaces

ROS 2 Jazzy messages, services and actions for the drone-swarm simulation. Implements doc 01 **v0.2 §10** (brief WP-02 r1). Frozen once WP-02 is accepted; changes need an amendment brief.

## Conventions
- Units SI. Frame `map` is ENU. Clock = sim time. Distances m, speeds m/s, angles rad, energy as fraction 0..1.
- Arrays are dynamically sized; no fixed drone count anywhere (REQ-S-2). `SwarmState.drones`/`membership` scale to 12+.
- Enums are `uint8` constants declared in the message that uses them, named `<GROUP>_<NAME>` (e.g. `DroneStatus.CONTROL_AUTO`). Group prefix is part of the contract.
- `quality`, `confidence`, and evidence scores are **policy scores**, not calibrated probabilities.
- Default thresholds/timers are **not** baked into interfaces; they are carried as fields or parameters (`[ENG]`/`[OPEN]` defaults live in doc 01).

## `Meta` (embedded as `meta` in most messages)
`schema_version, vehicle_id, mission_id, frame_id, measurement_time, publication_time, sequence, valid_until, provenance[] (source ids), quality + quality_reasons[], authority_term`.
Measurement, publication and validity times are **separate**. Relay never changes `measurement_time` (REQ-ENV-4), so evidence age is always `now - measurement_time`. Authority validity (`authority_term`, `SwarmState.lease_expiry`) is separate from data freshness.

## Interfaces
| Interface | Kind | Notes |
|---|---|---|
| `Meta`, `LinkState`, `VolumeStatus` | msg | helper types |
| `DroneStatus` | msg | role, phase, pose, `alt_agl_m`, energy, `loc_state`+`loc_reasons`, `links[]`, link-loss SM state, `control_mode`, health |
| `SwarmState` | msg | `leader_id`, `term`, `lease_expiry`, `membership[]`, `drones[]` |
| `Heartbeat` | msg | role, term, seq |
| `MissionIntent` | msg | `explore_radius_m`, mode, `priority_structure_ids[]`, seq |
| `TaskAssignment` | msg | task type, goal, optional `ref_id`, speed/altitude constraints |
| `ContingencyPlan` | msg | rendezvous slot, return corridor, safe-area slot, timers, reserve limit (REQ-LL-1) |
| `EvidenceUpdate` | msg | category, voxel ids, coverage, occlusion, pose sigma |
| `LeaderAdmissibleSpace` | msg | replaces v0.1 `LeaderSafeEnvelope`; version, grid meta, per-volume state + reason + per-category age |
| `MapDelta` | msg | base version; layer = occupancy/height/explored/visibility (REQ-MAP-1) + thermal_hazard [ENG]; compressed cells |
| `ObservationReport` | msg | kind, position, 3x3 covariance, confidence, sources, first/last measurement time, status |
| `ObservationAction` | srv | `ACTION_MARK`, `ACTION_DISMISS`, `ACTION_REQUEST_REOBSERVE` only |
| `LocalizationState` | msg | replaces v0.1 `GpsConfidence` |
| `LinkQuality` | msg | from/to, ratio, latency, state |
| `OperatorRequest` / `OperatorAck` | msg | replace v0.1 `OperatorCommand`; include `TYPE_APPOINT_LEADER` |
| `VoteRequest` / `VoteReply` / `LeaseRenew` | msg | leader succession (REQ-SUC-4/6) |
| `NavigateTo` | action | **owned by `swarm_planner`, not the adapter**; result includes `RESULT_INFEASIBLE` |
| `SafetyEvent` | msg | rule id, action REJECT/CLAMP/HOLD/HOLD_FAILED, detail |
| `Setpoint` | msg | **(amend-1, WP-02a)** gated flight setpoint arbiter→gate→adapter; `TYPE_POSITION`/`TYPE_VELOCITY`, position, yaw, velocity, yaw_rate, `max_speed_mps` (0/NaN = unset) |
| `VehicleCommand` | msg | **(amend-1)** directed discrete command → adapter; `CMD_ARM/DISARM/TAKEOFF/LAND/HOLD`, `vehicle_id` (adapter rejects mismatch, REQ-ID-4), `command_id`, `altitude_m` |
| `VehicleCommandAck` | msg | **(amend-1)** adapter→caller; `STAGE_RECEIVED/REJECTED/PX4_ACK/COMPLETED/FAILED`, echoes `command`/`command_id`, `detail` |

## Enum meanings
- **Role:** `LEADER`, `SCOUT`. Identity (`uav_N`), role and authority term are independent (REQ-ID-3).
- **Phase:** `TAKEOFF, MISSION, ROLE_TRANSITION, RECOVERY, LANDING`. Altitude bands apply in `MISSION` (doc 01 §6).
- **Localization state:** `NOMINAL, DEGRADED, UNRELIABLE, RECOVERING`; reasons `GNSS_ABSENT, GNSS_NOISY, GNSS_INCONSISTENT, ODOM_STALE, ESTIMATOR_RESET, COVARIANCE_HIGH`.
- **Link-loss SM (`DroneStatus.LL_*`):** `EXPLORE, LINK_SUSPECT, L1_LOCAL_MAP_RECONNECT, L2_RENDEZVOUS, L3_RETURN_TO_VERIFIED_SAFE_AREA, RECOVERED_ESCORT, CONTINGENCY_FAILED` (doc 01 §9.2). `RECOVERED_ESCORT` is latched until operator release.
- **Link state (`LinkQuality.STATE_*`):** `UP, SUSPECT, LOST`.
- **Control mode:** `AUTO`, `MANUAL_LEADER`. **`MANUAL_LEADER` is an application mode, not PX4 Manual.** PX4 stays in Offboard; manual setpoints still pass arbiter and safety gate.
- **Evidence categories:** `LIDAR_SCOUT, THERMAL_SCOUT, LEADER_DISTANT`. A volume is admissible only with all three fresh; thermal absence never implies clearance.
- **Volume state:** `ADMISSIBLE, MISSING_LIDAR, MISSING_THERMAL, MISSING_LEADER, STALE, REJECTED` (REQ-ENV-9).
- **Task types:** `FRONTIER, STRUCTURE_PERIMETER, ENVELOPE_VERIFY, REOBSERVE, HOLD, RENDEZVOUS, RETURN_SAFE_AREA, ESCORT_LEADER`.
- **Mission mode:** `FRONTIER, STRUCTURE_LED, HOLD`.
- **Observation kind:** `THERMAL_ANOMALY, HOT_HAZARD, STRUCTURE, LANDMARK`. **Status:** `NEW, MARKED, DISMISSED, REOBSERVE_REQUESTED, REOBSERVED`. Operator actions are exactly mark, dismiss, request re-observation.
- **Operator request types:** `TOGGLE_MODE, MANUAL_VELOCITY, HOLD, RELEASE_DRONE, SET_INTENT, APPOINT_LEADER`. Operator traffic goes only to the current leader.
- **Safety actions:** `REJECT, CLAMP, HOLD, HOLD_FAILED`. A hold that cannot be supported is reported `HOLD_FAILED`, never success (REQ-SAF-12).
- **NavigateTo result:** `SUCCEEDED, INFEASIBLE, ABORTED, CANCELED`. `INFEASIBLE` = no clearance-respecting path (REQ-SAF-13).

## Notes
- No separate `gps_state` enum: v0.2 replaces it with `LocalizationState`.
- `OperatorRequest`, `OperatorAck` and the vote/lease messages carry no `Meta`, per the §10 table; they carry their own `seq`/`term`.

## Tests
`bash scripts/tests/wp-02.sh` (see `scripts/tests/wp-02.sh`): `colcon build`/`test`, a Python test that fails on any mismatch with the expected v0.2 interface set, fields and enums, a C++ compile test, and `scripts/check_vocabulary.sh`.
