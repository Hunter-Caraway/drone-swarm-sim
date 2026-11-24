# H2 Implementation Report — WP-04 (brief r0, revision **r1**)

**r1 (REVISE loop 1) is described at the end. It supersedes the r0 statements below about arm, land, `armed_in_offboard`, and the adapter having no state-machine tests.**

- **Implementer:** Claude Sonnet 5.5 (medium) · **Branch/SHA:** `t3/wp-04-multi-vehicle-px4-adapter` (SHA = the commit containing this file; see `git log -1`)

## Changes
| Path | Change |
|---|---|
| `config/vehicles.yaml` | manifest: 3 vehicles (uav_1 leader inst 0, uav_2/uav_3 scouts), identity, frames, spawn poses on the launch pad, preferred bands |
| `src/swarm_bringup/**` | ament_python: `manifest.py` (loader/validator), `launch/swarm_sim.launch.py`, `scripts/swarm_up.sh`, `wp04_acceptance.py` (in-sim AC1–AC4 driver / stand-in gate), `test/test_manifest.py` |
| `src/swarm_px4_adapter/**` | ament_python: `adapter_node.py`, `frames.py` (NED↔ENU), `test/test_frames.py` |
| `scripts/sim` | new `up --swarm [--manifest]` path (repo mounted read-only at /opt/swarm_repo); `exec` also sources /work/ws if built. WP-01 `up --drones N` path untouched |
| `scripts/tests/wp-04.sh` | non-interactive test (the generic `scripts/test_wp.sh WP-04` dispatcher already maps to it; no dispatcher edit needed) |
| `handoffs/WP-04/{02-impl-report.md,logs/,results.json}` | this report + test evidence |

## Design notes
- **Launch:** Gazebo server (WP-03 `rubble_district`) → `/clock` bridge (sim clock; ROS nodes `use_sim_time:=true`) → XRCE agent → one PX4 SITL per vehicle (PX4 standalone spawns `x500_<instance>` at the manifest pose, `PX4_UXRCE_DDS_NS=uav_N` for every instance incl. 0) → stand-in GCS heartbeat (WP-01) → one adapter per vehicle in `/uav_N`. Workspace is colcon-built inside the container at `up` time into /work/ws (Dockerfile is out of scope).
- **Derived world:** the WP-03 SDF declares its own plugins, so Gazebo ignores PX4's `server.config`; the x500 barometer/magnetometer never published ("barometer 0 missing / Found 0 compass", no EKF position). `src/swarm_world` is read-only, so launch writes `/work/world_derived.sdf` = WP-03 SDF + Contact/AirPressure/AirSpeed/ApplyLinkWrench/Magnetometer systems. Rendering `Sensors` system deliberately not added (no cameras yet). **Sensor WPs must own this.**
- **px4_rootfs is wiped at each launch** so failsafe params are the airframe defaults (REQ-SAF-11). Params are never written by the adapter.
- **Identity:** loader enforces namespace == `/id` (REQ-ID-2), uniqueness, role ∈ {leader, scout} independent of identity (REQ-ID-3, unit-tested), and `mav_system_id == dds_client_key == px4_instance+1` — this matches PX4 v1.16.2 `rcS` lines 140–141 (read in the container) [ENG].
- **Frames:** `map`=ENU; each vehicle's PX4 local NED origin is its EKF start point = manifest spawn pose, so `map = spawn + ned_to_enu(local)`. Spawn pose is configuration, not simulator truth. Measured: reported pose within 0.05 m of spawn at rest. `alt_agl_m` = estimator z above the z=0 ground plane (REQ-W-8).
- **PX4 topics (verified in container):** 1.16.2 puts live data on `fmu/out/vehicle_status_v1` (the unversioned `vehicle_status` topic exists but carried nothing for us); `vehicle_local_position` unversioned works. `px4-param --instance N` is needed to query instances > 0.
- **Offboard:** adapter streams OffboardControlMode(position)+TrajectorySetpoint at 20 Hz only while "offboard_stream_on"; arm = stream ≥0.5 s → DO_SET_MODE offboard → ARM. All motion is Offboard. Hold = setpoint := current pose. Land = NAV_LAND. Timestamps to PX4 = wall µs (XRCE time-sync uses agent wall clock); to ROS = node (sim) clock. **[OPEN]** not tested at RTF ≠ 1.
- **Gated input:** `/uav_N/cmd/setpoint_gated` (`swarm_interfaces/Setpoint`, TYPE_POSITION, ENU, `meta.frame_id=map`; yaw NaN = keep current). This is the canonical topic WP-05's `safety_gate` publishes. Adapter rejects z outside [0, 50] and non-finite x/y as a sanity check [ENG]; real clamping is WP-05. TYPE_VELOCITY is ignored (warn) for now.
- **Command/ack (typed, WP-02a):** `/uav_N/adapter/command` (`swarm_interfaces/VehicleCommand`: vehicle_id, command CMD_ARM/DISARM/TAKEOFF/LAND/HOLD, command_id, altitude_m) and `/uav_N/adapter/ack` (`swarm_interfaces/VehicleCommandAck`: STAGE_RECEIVED/REJECTED/PX4_ACK/COMPLETED/FAILED + detail; Meta populated with vehicle_id, times, sequence). A vehicle_id mismatch is rejected (`STAGE_REJECTED`, detail `wrong_vehicle(...)`).
- PX4 `target_system`/`target_component` fields are used directly; added to the REQ-TERM-1 allow-list (standard MAVLink names).
- Thresholds (reach tol 1.0 m, 20 Hz, arm timeout 12 s, stagger 8 s) are `[ENG]`. Sim results are not flight validation.

## Deviations from brief
| Item | Deviation | REQ id | Reason |
|---|---|---|---|
| Derived SDF with extra sensor plugins | launch-time copy of WP-03 world | — | WP-03 world read-only; needed for EKF |
| `scripts/test_wp.sh` | no edit | — | already generic; maps WP-04 → `scripts/tests/wp-04.sh` |

## Known gaps / risks
- **GPU/rendering not exercised** (no camera sensors; Sensors system absent). Ran with `--gpu dri`; no renderer used.
- Gazebo real-time factor not measured; host load was high (load avg 8–14) during runs; WP-01's gcs heartbeat still masks real data-link-loss behaviour.
- AC4 action: PX4 moved OFFBOARD(14) → nav_state 2 (POSCTL/position mode) ~1.1 s after the stream stopped (matches COM_OF_LOSS_T=1.0, COM_OBL_RC_ACT=0) with `failsafe` true and `offboard_control_signal_lost` true. Whether position mode is a *safe* fallback without RC is a WP-01/ADR question; we did not retune.
- Adapter has no unit tests beyond frames (state machine is exercised in-sim only). `phase` in DroneStatus is fixed to TAKEOFF; link-loss state unset.
- Startup takes ~3.5 min (sequential PX4 starts + DDS).

## Test instructions for the test runner
Run exactly, from repo root (no sim container running, host :8080 free):
```bash
scripts/sim build            # image already built is fine; no Dockerfile changes in WP-04
scripts/test_wp.sh WP-04     # ~10 min; writes handoffs/WP-04/logs/* and results.json; non-zero exit on any FAIL
docker ps --filter name=drone-swarm-sim -q   # must print nothing afterwards
```
| AC # | How it is checked | Expected evidence |
|---|---|---|
| AC1 | `logs/ac1_manifest_unit.log` (unittest OK) + `logs/ac1_directed_addressing.log`: telemetry per vehicle, directed arm/disarm of each vehicle, other two stay disarmed with no ack, 3 mis-addressed commands rejected, no bare `/fmu/*`, no cross-namespace topics | `AC1_OK` |
| AC2 | `logs/ac2_takeoff_bands.log`: leader→35 m, scouts→15 m, status `alt_agl_m` inside bands | `AC2_OK` |
| AC3 | `logs/ac3_setpoint_reached.log`: gated setpoints (±3–5 m lateral over the pad), error ≤1.0 m | `AC3_OK` |
| AC4 | `logs/ac4_offboard_loss.log` + `logs/px4_failsafe_params.log` + `logs/px4_2.log`: kill uav_3 adapter → nav_state leaves 14, `failsafe`, `offboard_control_signal_lost`; others stay 14; params equal WP-01 defaults on all 3 | `AC4_OK`; px4_2.log has `Failsafe activated` |
| AC5 | `logs/ac5_frames_unit.log` | 5 tests `OK` |

Results of my run: see `handoffs/WP-04/results.json` (committed).

## Re-test after typed-interface swap (2026-11-24) — NOT fully green
Three consecutive `scripts/test_wp.sh WP-04` runs on the typed interface: AC1 PASS and AC5 PASS every time (typed acks, `wrong_vehicle` rejections, directed arm/disarm all observed in `logs/sim_container.log`). AC2/AC3 FAILED every run and AC4 failed in 2 of 3 (passed in run 2), because in AC2 one or two scouts' PX4 instances refused to arm after the AC1 arm/disarm cycle: `Preflight Fail: Battery unhealthy` → `Arming denied` (px4_1/px4_2 logs; uav_1 always took off to 35 m). The affected vehicle varied between runs (uav_2+uav_3, uav_2, …). The pre-swap committed run (1e29baf) had no "Battery unhealthy" lines. The adapter→PX4 messages and the setpoint/arming logic are unchanged by the swap (only the ROS-side command/ack/setpoint types changed), so this is suspected to be a PX4 SITL battery-health issue that surfaces intermittently, **but that is unconfirmed**: an attempted baseline re-run of 1e29baf in a scratch checkout was invalid (container build error, unrelated), so no like-for-like comparison exists. Needs investigation (e.g. PX4 sim battery / `SIM_BAT_*` state after the first arm cycle) before WP-04 is accepted.

## Fix: PX4 SITL simulated battery (2026-11-24) — ALL 5 ACs GREEN, 2/2 runs
**Root cause (confirmed).** Pre-fix `px4_2.log`/`px4_1.log` contained `Preflight Fail: Battery unhealthy` → `Arming denied: Resolve system health failures first` (6× in px4_2 of the failing run); the post-fix logs contain none. PX4 v1.16.2 `battery_simulator` (verified in the image: `src/modules/simulation/battery_simulator/BatterySimulator.cpp`, `battery_simulator_params.c`) drains `1/SIM_BAT_DRAIN` per second **while armed** (default 60 s) down to a floor of `SIM_BAT_MIN_PCT` (default 50 %) and snaps back to 100 % on disarm. Repeated arm/disarm cycles across AC1–AC4 hit this and the battery health check latched unhealthy, blocking later arming (AC2 → AC3; AC4 intermittently, since its victim vehicle's takeoff state depended on the same arming). The pre-swap run passed because it finished before this surfaced. Not caused by the typed-interface swap. Note: the `battery warning (fast)` lines in px4 logs are just the tone-alarm tune that plays after any `Failsafe activated` (it also appears in the passing runs after the intentional AC4 failsafe) — not a battery fault by itself. I did not isolate the exact health-check latch mechanism beyond the before/after logs; the fix is empirically verified.

**Fix.** `src/swarm_bringup/launch/swarm_sim.launch.py` (`SIM_BATTERY_PARAMS`) sets, for every PX4 instance, via PX4's `PX4_PARAM_<name>` env override (handled in `ROMFS/px4fmu_common/init.d-posix/rcS`, verified):
- `SIM_BAT_MIN_PCT = 100` — [ENG] floor at 100 % → battery never depletes (param range 0–100, verified via `param show` and source).
- `SIM_BAT_DRAIN = 86400` — [ENG] max allowed drain interval (belt and braces).
`docker/scripts/sim_up.sh` (WP-01 single-vehicle path) gets the same two env vars; that file is baked into the image, so it needs `scripts/sim build` to take effect and was **not** exercised by the WP-04 runs.
Params confirmed to exist with defaults `SIM_BAT_ENABLE=1, SIM_BAT_DRAIN=60, SIM_BAT_MIN_PCT=50` via `px4-param show` in a running container.

**Untouched:** all real failsafe params (COM_OF_LOSS_T, COM_OBL_RC_ACT, NAV_DLL_ACT, COM_DL_LOSS_T, COM_RC_LOSS_T, NAV_RCL_ACT, COM_LOW_BAT_ACT, BAT_*_THR, …) — `px4_failsafe_params.log` still equals WP-01 defaults on all 3 (AC4 check). REQ-SAF-11 / rule 3 preserved; the simulated battery is sim fidelity only. Simulation result, not flight validation.

**Results (2 consecutive `scripts/test_wp.sh WP-04`, fresh container each):**
| Run | AC1 | AC2 | AC3 | AC4 | AC5 |
|---|---|---|---|---|---|
| 1 | PASS | PASS | PASS | PASS | PASS |
| 2 | PASS | PASS | PASS | PASS | PASS |
AC4: PX4 left OFFBOARD→nav_state 2 with `failsafe` true in both runs, others stayed OFFBOARD; no AC4 failure recurred once arming was healthy (earlier AC4 flakes were the victim vehicle failing to be armed/airborne, not a separate failsafe issue). Committed `results.json` and logs are from run 2.

## r1 — fix for review finding F1 (2026-11-24)

**Defect (confirmed from the r0 logs cited in `04-review-packet.md`).** A bare `arm` entered Offboard with a ground-level setpoint, PX4 logged `Takeoff detected`, denied the following disarm (`Disarming denied: not landed`), the adapter had already stopped the stream, and the Offboard-loss failsafe landed and disarmed the vehicle.

### Changes
| Path | Change |
|---|---|
| `src/swarm_px4_adapter/swarm_px4_adapter/flight_logic.py` (new) | command state machine moved out of the node, no ROS imports |
| `.../adapter_node.py` | now only ROS/PX4 I/O; sole publisher to `fmu/in/*` as before; adds the Hold mode request (`DO_SET_MODE` 1, 4, 3) |
| `src/swarm_px4_adapter/test/test_state_machine.py` (new) | 20 unit tests |
| `src/swarm_px4_adapter/README.md` | command semantics table |
| `src/swarm_bringup/swarm_bringup/wp04_acceptance.py` | AC1 now asserts armed-and-grounded and a clean disarm; new `airdisarm` and `land` steps |
| `scripts/tests/wp-04.sh` | PX4 log check inside AC1; new results `STATE_UNIT`, `AIRBORNE_DISARM`, `LAND` |

### Command behaviour
- **arm:** request PX4 Hold (auto loiter), send ARM only after `vehicle_status` reports Hold; completes with `armed_on_ground`. No Offboard, no stream, no setpoint. Rejected `land_state_unknown` / `airborne` if the land detector does not say landed. Hold is requested first because the vehicle may still be in Offboard or Land mode from an earlier flight. PX4 v1.16.2 `navigator/loiter.cpp` sets an idle setpoint for a landed vehicle in Hold (read in the container image).
- **takeoff:** the only entry into Offboard (stream 0.5 s, mode + arm, climb). Works from disarmed or after a bare arm.
- **disarm:** sent only while a land-detector sample no older than 3 s `[ENG]` says landed (replaces the 0.5 m height guard, finding F2). Retried every 2 s `[ENG]`, never forced; completes when PX4 reports disarmed; on 5 s timeout it fails and leaves any stream running.
- **disarm while airborne: REJECTED `airborne_use_land`**, with no state change (stream, goal and mode untouched). Chosen over automatic land-then-disarm: a disarm request should not start a descent over a location nobody chose, and the caller (WP-05 arbiter) can send `land`, which already ends in PX4's auto-disarm. Unknown/stale land state is rejected as `land_state_unknown`.
- **land (hardening, same class of defect):** r0 stopped the stream before PX4 confirmed the mode change, so a lost `NAV_LAND` would have ended in the Offboard-loss failsafe. The stream now runs (goal = current pose) until PX4 reports it has left Offboard; `NAV_LAND` is resent every 2 s `[ENG]` meanwhile. Setpoints are ignored during a pending land/disarm. A land that preempts a pending command acks that command `failed preempted_by_land`.
- The stream also stops once the vehicle is disarmed. Takeoff proof-of-life and failure handling are as in r0. No PX4 params written; failsafes unchanged (REQ-SAF-11).
- **For WP-05:** PX4's preflight auto-disarm (`COM_DISARM_PRFLT`, default 10 s in the v1.16.2 source, plus spool-up) applies to a bare arm, so an armed vehicle that gets no `takeoff` disarms itself. Not retuned; the auto-disarm itself was not exercised in these runs `[OPEN]`.

### Unit tests (`logs/adapter_state_unit.log`, 20 OK, fake clock and fake PX4 outputs)
- arm: Hold then arm, armed and grounded, never Offboard, zero stream cycles; timeout never arms; unknown land state rejected; arm in flight rejected without mode change; busy reject.
- takeoff: from disarmed and after bare arm (pre-stream, Offboard, climb, completion, stream continues); altitude range; failed takeoff stops stream; hold.
- disarm: landed is commanded and completes only on PX4 confirmation; grounded in Offboard keeps streaming until confirmed; denial times out with stream kept; airborne rejected with no side effects; low-altitude airborne rejected; stale land state rejected; already disarmed.
- land: stream kept until Offboard left; preempts takeoff; external disarm stops stream.

### Full SITL results: `scripts/test_wp.sh WP-04`, 2 consecutive runs, fresh container each, both exit 0
| Run | AC1 | AC2 | AC3 | AC4 | AC5 | STATE_UNIT | AIRBORNE_DISARM | LAND | Logs |
|---|---|---|---|---|---|---|---|---|---|
| 1 | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | `logs/r1_run1/` |
| 2 | PASS | PASS | PASS | PASS | PASS | PASS | PASS | PASS | `logs/` + `results.json` |

**AC1 evidence (both runs).** Each `logs/px4_{0,1,2}_ac1.log` (PX4 log snapshot taken right after AC1) has exactly these arm/disarm/flight events:
```
INFO  [commander] Armed by external command
INFO  [commander] Disarmed by external command
```
No `Takeoff detected`, `Disarming denied`, `Failsafe activated`, `Disarmed by landing` or preflight auto-disarm; `wp-04.sh` fails AC1 if any appears. `ac1_directed_addressing.log`: for all 3, `arm_detail=armed_on_ground`, `ever_offboard/ever_streaming/ever_not_landed/ever_failsafe=false` over 3 s armed, estimated altitude change at most 0.02 m in both runs, `disarm_detail=disarmed`.

**Later flight events in the full PX4 logs** are expected: `Takeoff detected` from AC2/LAND takeoffs, and one `Failsafe activated` per run, on uav_3 (`px4_2.log`), which is AC4's intentional adapter kill.

**Live checks of the new paths.** `airborne_disarm.log`: all 3 rejected `airborne_use_land`, still armed, Offboard and streaming, altitude held. `land_after_ac4.log`: uav_1 and uav_2 land without failsafe, then uav_1 bare arm (grounded), takeoff to 5 m, land.

### Not addressed in r1 / limits
- Review items F3 (image rebuild / WP-01 smoke test), F4, F5 and `DroneStatus.phase` are unchanged.
- `scripts/test_wp.sh` deletes old files under `logs/`; the H3 tester's `h3_*.log` files were restored from git. The other r0 logs in `logs/` are replaced by r1 run 2.
- Thresholds are `[ENG]`. Simulation results are not real-world flight validation.
