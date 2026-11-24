# H2 Implementation Report — WP-05 (brief r0, finalised against merged WP-04)

- **Implementer:** Claude Sonnet 5.5 · **Branch:** `t3/wp-05-command-arbiter-safety-gate` (see `git log -1`)
- **Base:** `master` @ `c1c7df1` merged in as `89100c2` (**no conflicts**). Previous WP-05 commit: `4044910`.

## Status
AC1–AC5 pass. AC5 now runs on **real PX4 SITL** through arbiter → gate → `swarm_px4_adapter` → PX4 (replaces the earlier `[OPEN]` stub).
Two consecutive full `scripts/test_wp.sh WP-05` runs exited 0 with no code change between them. Simulation only; not flight validation.

**Open safety gap (not fixable in this WP's file scope):** `HOLD_FAILED` stops the gated stream but nothing acts on it. See "Gaps" 1.

## Typed interface and canonical topics (inside `/uav_N`)
| Topic | Type | Direction |
|---|---|---|
| `cmd/autonomy`, `cmd/manual_leader` | `swarm_interfaces/Setpoint` | sources → arbiter |
| `cmd/arbitrated` | `swarm_interfaces/Setpoint` | arbiter → gate |
| `cmd/setpoint_gated` (**canonical adapter input**) | `swarm_interfaces/Setpoint`, `TYPE_POSITION`, ENU `map` | gate → adapter |
| `cmd/active_source` (`String`), `cmd/supervisor_hold` (`Bool`), `cmd/mode` (`String`), `cmd/route_in` (`Path`) | unchanged | |
| `adapter/ack` (`VehicleCommandAck`) | **new gate input** | adapter → gate (takeoff yield) |
| `safety/events` (`SafetyEvent`), `safety/fallback_request` (`Bool`) | unchanged | gate → HUD / fallback |

`PoseStamped` is no longer used anywhere in `swarm_safety`.

### Meta handling (REQ-SAF-10, REQ-ENV-4)
- Age is measured from the **older of receipt time and `meta.measurement_time`**; `now > meta.valid_until` is stale; a zero `measurement_time` is stale. Applies to setpoints (arbiter and gate), own `status` and `localization_state`.
- The arbiter never changes `measurement_time`; it sets `vehicle_id`, `publication_time`, `sequence`, appends provenance, and caps `valid_until` at `measurement_time + timeout`.
- Gate PASS output keeps the input's `measurement_time`, `mission_id`, `authority_term`, `yaw`, `max_speed_mps`. HOLD output carries the own-pose `measurement_time` and NaN yaw. `quality_reasons` = verdict + rule ids.
- `TYPE_VELOCITY` or a non-`map` frame is rejected (REQ-SAF-9): the gate cannot envelope-check it.
- **All chain nodes must share the adapter's clock** (`use_sim_time:=true` in sim; new launch argument, default false). A mismatch makes inputs stale (HOLD / HOLD_FAILED).

## Behaviour changes found necessary for live integration (please review)
| Change | Why |
|---|---|
| `HoldLatch`: HOLD point is latched at entry (also after REJECT) until PASS or HOLD_FAILED | "current pose" re-sampled at 20 Hz drifts with the vehicle |
| `TakeoffYield`: no gated setpoint between the adapter's takeoff `RECEIVED` and `COMPLETED/FAILED/REJECTED` ack (bounded 90 s `[ENG]`); HOLD_FAILED still reported | the adapter accepts setpoints once armed in Offboard, so a gate HOLD would overwrite the takeoff goal (from code reading; the broken case was not run) |
| A `status` flagged `no_position_estimate` is unusable | the adapter then publishes a zero pose |
| A `localization_state` stream that has been seen and then stalls makes own state stale → HOLD_FAILED | previously the last value was trusted forever |

`require_map` still defaults **true** (no map ⇒ unknown ⇒ REJECT). The SITL and stand-in runs set `require_map:=false`, so they exercise only map-independent rules. **Clearance against a real map remains a WP-11 integration item.**

## Per-AC results
| AC | Result | Evidence (`handoffs/WP-05/logs/`) |
|---|---|---|
| AC1 rules | PASS, 79 tests | `ac1_rules.log` |
| AC2 property | PASS, 2 tests (60k + 20k) plus a 3000-step typed node-chain sweep in `typed_chain.log` | `ac2_property.log` |
| AC3 / AC4 | PASS, 16 tests | `ac3_ac4_arbiter_gate.log` |
| Typed chain (new) | PASS, 20 tests: real nodes in-process, controlled clock | `typed_chain.log` |
| **AC5 SITL** | **PASS** | `ac5_sitl_check.log`, `ac5_sitl_result.json` |
| AC5 stand-in (kept, extra) | PASS, phases RECOVERY and TAKEOFF | `ac5_standin_*` |
| Lint | PASS: WP paths vocabulary + no-truth; repo-wide `check_vocabulary.sh` now passes and is gating | `lint.log` |

The unit tests in AC1–AC4 are pure Python on tuples and never built `PoseStamped`, so they are unchanged; typed `Setpoint` coverage is in `test_typed_chain.py` and the two ROS-graph checks.

### AC5 on SITL (vehicle `uav_2`, scout; committed run = second full run)
| Check | Measured |
|---|---|
| arm → takeoff 15 m | takeoff sent immediately on the arm ack; no auto-disarm; 0 gated setpoints during takeoff |
| commanded 60 m | gated max **50.000 m**; adapter→PX4 `TrajectorySetpoint` max 50.000001 m (float32); 26 REQ-SAF-3 CLAMP events (1 s dedupe) |
| flown altitude | PX4 estimator / status peak **50.017 m** (first run 50.015 m): 1.5–1.7 cm controller overshoot above a setpoint at the ceiling. Pass bound +0.5 m `[ENG]` |
| HOLD on timeout (mid-descent toward 30 m) | REQ-SAF-10 HOLD events; latched 43.12 m, spread 0; vehicle 43.12–43.14 m after 12–16 s |
| HOLD_FAILED (UNRELIABLE injected) | REQ-SAF-12 events, `fallback_request=true`, 0 gated setpoints, no HOLD-success event |
| recovery + land | gated output resumed; directed land completed and disarmed |

Injected in SITL: `cmd/autonomy` (no planner yet) and `localization_state` (no estimator publisher yet). No simulator truth is read.

## Gaps / risks
1. **HOLD_FAILED has no effect on the vehicle.** SITL: for 9 s after UNRELIABLE the adapter kept streaming its last goal (30 m), the vehicle flew on to 30.06 m, PX4 stayed in Offboard with no failsafe. The earlier report's claim that "the stream lapses ⇒ PX4 Offboard-loss failsafe" was **wrong** for the merged adapter: it streams its own goal at 20 Hz regardless of `cmd/setpoint_gated`, and nothing subscribes to `safety/fallback_request`. By the same code path a dead gate would leave the last goal active (not tested). This falls short of REQ-SAF-10/12 end to end. Needs an adapter amendment (gated-input watchdog) and the ADR-7 fallback decision `[OPEN]`.
2. The adapter always reports `phase = PHASE_TAKEOFF`, so preferred bands (REQ-SAF-1/2) and ground-plane terrain clearance are **never active** in the live chain. Covered by unit / stand-in tests only; needs a mission-phase owner.
3. The adapter's takeoff goal does not pass through the gate (WP-04 design; adapter limits altitude to 1–50 m). The gate does not check geofence or ceiling for it (REQ-SAF-9). A gate restarted mid-takeoff misses the ack and does not yield.
4. Directed `CMD_HOLD` is overwritten by the next gated setpoint; use `cmd/supervisor_hold` while the chain runs.
5. Outside takeoff, the gate publishes HOLD setpoints even when the adapter is not accepting them; the adapter logs a warning for each (several hundred lines in `sitl_container.log`), and the gate's HOLD events are emitted while grounded.
6. The ceiling clamp has no inset, so overshoot can exceed 50 m by centimetres in flight. Whether the setpoint ceiling needs a margin is `[OPEN]`.
7. Not run in SITL: leader role / admissible volume, geofence rejection, separation, clearance, non-1.0 real-time factor `[OPEN]`.
8. `swarm_bringup` does not build or launch `swarm_safety` (outside this WP's scope); the test builds it in the sim container and launches it for `uav_2` only.
9. Unchanged from r0: leader-volume cell mapping `[OPEN]`; peer poses use receipt time and no comms-lag margin; swept volume is a sampled sphere segment; AC2 uses a seeded sweep (no `hypothesis` in the image). Defaults remain `[ENG]` except 8 m separation `[OPEN]`.

## Files changed
`src/swarm_safety/swarm_safety/{arbiter,arbiter_node,common,gate_core,gate_node}.py`, `launch/safety_chain.launch.py`, `test/inros_climb_check.py`, new `test/test_typed_chain.py`, new `test/sitl_ac5_check.py`, `scripts/tests/wp-05.sh`, `handoffs/WP-05/**`.

## Test instructions
From the worktree root, on the docker host (needs image `drone-swarm-sim:dev`, built by `scripts/sim build`; about 4 minutes):
```bash
scripts/test_wp.sh WP-05                    # unit + typed chain + lint + stand-in + PX4 SITL; exit 0 iff no FAIL
WP05_SKIP_SITL=1 scripts/test_wp.sh WP-05   # without SITL; AC5 is reported SKIPPED, never PASS
```
The runner uses container `drone-swarm-sim-wp05` (override `SIM_CONTAINER`) and a temporary `SIM_WORK`, and removes both on exit. `scripts/sim up` exits 1 even on success when detached (its last statement), so the runner waits for the `READY` line instead; `scripts/sim` is outside this WP's scope.
