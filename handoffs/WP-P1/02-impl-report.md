# H2 Implementation Report — WP-P1 prototype autonomy (coordinated patrol) (brief r0)

- **Implementer:** Claude Sonnet 5.5 · **Branch:** `t3/wp-p1-coordinated-patrol-autonomy` · **Base:** `e7a4323` (the commit that carries this report is the deliverable; not merged)
- **Result:** `scripts/test_wp.sh WP-P1` run twice on the final code, exit 0 both times; AC1–AC4 PASS in both.
- Everything below is PROTOTYPE, simulation only. It is not real-world flight validation.

## Changes
| Path | Change |
|---|---|
| `src/swarm_agent/` (new) | `patrol.py` (plan, route generator, validator, path follower; no ROS), `supervisor.py` (state machine; no ROS), `agent_node.py`, `relay_node.py` (`phase_relay`), `msgs.py`, `config/p0_patrol.yaml`, `launch/p0_patrol.launch.py`, `launch/p0_demo.launch.py`, `README.md`, tests, SITL driver `test/sitl_wp_p1.py` |
| `scripts/tests/wp-p1.sh` (new) | AC runner; reuses WP-23 `lib_wait.sh` / `swarm_wait.py`, UDPv4 transport, battery detector report |
| `scripts/tests/wp_p1_clearance_check.py` (new) | Evaluation-only check of planned and flown positions against the world file |
| `handoffs/WP-P1/` | this report, `results.json`, `logs/` |

No other package, `config/`, or doc changed. The runner checks `swarm_interfaces`, `swarm_safety`, `swarm_px4_adapter`, `swarm_operator`, `swarm_bringup`, `swarm_world` and `config` against `e7a4323` (`logs/lint.log`).

## Design notes

### Chain
`agent` → `cmd/autonomy` → `command_arbiter` → `safety_gate` → `cmd/setpoint_gated` → `swarm_px4_adapter` → PX4. The agent sends arm / takeoff / land as `VehicleCommand` on `adapter/command`. It publishes no PX4 topic, and all its topics are relative to its own namespace.

### Phase = MISSION (the F2 issue)
The adapter hard-codes `DroneStatus.phase = TAKEOFF` (`adapter_node.py`, read-only here). So:
- `agent` publishes `agent/phase` (`std_msgs/UInt8`, `DroneStatus.PHASE_*`).
- `phase_relay` republishes the adapter's `status` as `agent/status` with that phase and the control mode. Pose, health and all meta times are copied unchanged.
- `p0_patrol.launch.py` remaps the gate's `status` input to `agent/status`. This is launch wiring only; no gate rule changed.

The relay is a separate process on purpose. If the agent dies, the gate keeps its pose feed, the gate holds, the phase (and so the bands) stays applied, and manual control stays available. The cost: the relay is a new dependency of the gate. Its death was tested (AC4): failed hold → PX4 Hold.

**The adapter's own `status` still says TAKEOFF.** The HUD (WP-06-live) and any other phase consumer must read `/uav_N/agent/status`.

### Supervisor
`WAIT → ARMING → TAKEOFF → PATROL → LANDING → LANDED` (or `FAILED`). It waits for the chain to be up (arbiter heartbeat, adapter subscribed, gate subscribed to adapter acks) and sends takeoff on the tick after the arm ack (0.052 s measured; PX4's preflight auto-disarm is not approached). Arm is retried 8× at 5 s, takeoff 3×; a missing final takeoff ack fails without re-commanding. No phase is published before takeoff, so a restarted agent refused with `airborne` cannot relabel a flying vehicle.

Land: `VehicleCommand` `CMD_LAND` on `/uav_N/agent/command`. It lands **in place**.

### Patrol (all [ENG]; `config/p0_patrol.yaml`)
| Vehicle | Start delay | Takeoff | Patrol alt | Pattern |
|---|---|---|---|---|
| `uav_1` leader | 0 s | 35 m | 35 m | orbit, centre (0,0), r 19 m |
| `uav_3` scout (west) | 20 s | 18 m | 15 m | orbit, centre (−50,−12), r 12 m |
| `uav_2` scout (east) | 40 s | 12 m | 15 m | lawnmower x 32…50, y −16…14, lane 6 m |

- **Inputs:** the plan, `boundary.yaml` (geofence) and the vehicle's own pose estimate from `status`. No world file, truth YAML or `/sim/*`.
- **Separation:** planned routes are ≥ 8 m apart pointwise, ignoring time. The pads are 3–6 m apart, so takeoffs are staggered and the scouts climb to 18 m and 12 m, then change to 15 m inside their own sectors. Ground spacing on the pad is below 8 m by configuration; separation is judged between airborne vehicles.
- **Clearance:** by construction only. I chose the areas with knowledge of the world as author of a declared plan. `wp_p1_clearance_check.py` (evaluation, outside the autonomy) verifies planned and flown positions are ≥ 5.5 m from every collision box.
- **Follower:** setpoint at most 3 m ahead along the path and never more than 3 m from the vehicle; progress comes from the vehicle's own position.
- **Manual:** the leader's agent stops publishing `cmd/autonomy` on `cmd/mode = MANUAL_LEADER`. On `AUTONOMY` it climbs or descends to 35 m in place, then flies to the nearest orbit point. Scouts ignore the mode, as the arbiter does.

### Demo launch relaxations (launch arguments only)
`p0_patrol.launch.py` defaults both to **true** (safe). With those defaults the gate rejects the patrol (no map). `p0_demo.launch.py` sets:

| Argument | Why off | What is lost |
|---|---|---|
| `require_map:=false` (D-P0-7) | no occupancy map exists in P0 | **no run-time obstacle clearance check**, for autonomy or manual flight (terrain clearance remains) |
| `enforce_leader_admissible:=false` (D-P0-6) | nothing publishes the admissible volume | REQ-SAF-7 not enforced |

Ceiling, mission-phase bands, geofence, command timeouts and PX4 failsafes stay on.

**Behaviour change from WP-10 in the demo:** because the phase is now MISSION, manual leader altitude is clamped to 30–40 m (REQ-SAF-1 event). The operator can no longer climb to the 50 m ceiling or descend below 30 m.

## Deviations from brief
| Item | Deviation | REQ id | Reason |
|---|---|---|---|
| Branch name | `t3/wp-p1-coordinated-patrol-autonomy`, base `e7a4323` (brief: `wp/p1-proto-autonomy`, `0150059`) | — | branch of the assigned worktree |
| Extra node `phase_relay` + gate input remap | not named in the brief | REQ-SAF-1/2 | adapter is read-only and fixes the phase |
| Extra file `scripts/tests/wp_p1_clearance_check.py` | beyond the listed test file | REQ-SAF-4, REQ-TRUTH-1 | evaluation needs the world file, which the autonomy package must not read |
| AC4 wording "kill the leader's autonomy stream → adapter watchdog → PX4 Hold" | killing the autonomy stream alone does **not** trip the adapter watchdog: the gate holds first and PX4 stays in Offboard. The watchdog trips when the gate is lost. | REQ-SAF-10 | behaviour of the merged chain; both layers tested and reported separately |
| Doc 01 | new [ENG] values are tagged in code/config and here, not added to doc 01 | rule 3b | docs outside file scope |

Interface changes: none.

## Known gaps / risks
- **[OPEN] No run-time separation enforcement.** No peer feed exists (`swarm_comms` not built), so the gate's REQ-SAF-6 check has no peers. Separation rests on the plan. Manual flight can bring the leader near a scout only in plan view: the bands keep ≥ 10 m vertical between leader and scouts in MISSION.
- **[OPEN] Rejoin path is not obstacle-checked.** It is a straight line at patrol altitude; for the leader at 35 m this is above the current world's structures (evaluation knowledge, not sensed).
- **[OPEN] Start delays are time-based.** There is no inter-vehicle coordination; "coordinated" means one pre-declared plan. A very slow takeoff would not delay the next vehicle.
- **[OPEN] Relay death leaves a window of about 1 s** (the gate's own-pose timeout) in which setpoints are still passed against the last pose. Measured: last PX4 setpoint 1.048 s after the kill, 5.4–5.5 m travel at 2.26 m/s before settling.
- **[OPEN] No recovery after a fallback latch.** The agent keeps publishing; only a new takeoff clears the adapter latch, and nothing in the demo issues one. An agent restarted while airborne goes to `FAILED` and does not resume.
- **[OPEN] Land is in place** and is not exposed through the operator gateway. The scout areas and leader orbit were picked over flat ground by the author, but a land during transit or manual flight could be over rubble.
- The safe-default launch was not flown in SITL; it is covered by AC1 (launch defaults, and the real gate rules rejecting a patrol setpoint with REQ-SAF-8).
- `scripts/check_vocabulary.sh` fails on the base commit because of `docs/05-prototype-plan.md:22` (not in this WP's scope). The runner reports it as INFO and fails only for hits in WP-P1 files; `swarm_agent` is clean.

## Test instructions for the test runner
From repo root:
```bash
scripts/sim build            # only if image drone-swarm-sim:dev is missing (it was present; not rebuilt here)
scripts/test_wp.sh WP-P1     # about 6 min; uses container drone-swarm-sim-wpp1 and a temporary SIM_WORK
```
To run the demo by hand:
```bash
scripts/sim up --swarm
scripts/sim exec 'python3 /opt/swarm_repo/scripts/tests/swarm_wait.py --swarm /opt/swarm_repo/config/vehicles.yaml --timeout 300'
scripts/sim exec 'cd /work/ws && colcon build --packages-select swarm_safety swarm_operator swarm_agent'
scripts/sim exec 'ros2 launch swarm_agent p0_demo.launch.py'
```

| AC # | How it is checked | Expected evidence |
|---|---|---|
| 1 | unit + node tests in a throwaway container (`logs/ac1_unit.log`); plan clearance (`eval_clearance_plan.log`) | 28 tests OK, none skipped; `CLEARANCE_OK` |
| 2 | driver `ac2` (`flight.log`, `wp_p1_trace.csv`) | `AC2_OK` |
| 3 | driver `ac3`, operator input only via `/operator/request` | `AC3_OK` |
| 4 | driver `ac4`, `pkill -9` of real processes | `AC4_OK` |

## Evidence (final code: run 1 / run 2; `logs/run{1,2}_*`)

### AC1 — PASS / PASS
28 tests: fence, R_bound, band per role, ≥ 8 m between routes and takeoff columns, validator rejects bad plans, follower flies laps, every simulated setpoint gets PASS with no event from the real `swarm_safety.rules`, supervisor transitions, real agent + relay nodes against a fake adapter, launch defaults. Planned minimum clearance: 18.2 / 10.1 / 9.0 m (uav_1/2/3).

### AC2 — PASS / PASS (75 s window with all three in MISSION and on their loops)
| | uav_1 | uav_2 | uav_3 |
|---|---|---|---|
| Takeoff completed, alt (run 1) | 34.02 m | 11.06 m | 17.07 m |
| Altitude min–max, run 1 | 34.98–35.02 | 14.09–15.02 | 14.98–15.04 |
| Altitude min–max, run 2 | 34.98–35.02 | 14.23–15.03 | 14.98–15.32 |
| Path flown, m (1 / 2) | 165.0 / 165.1 | 159.5 / 160.0 | 166.1 / 166.9 |
| Max distance from planned loop, m | 0.15 / 0.14 | 0.92 / 0.78 | 0.14 / 0.36 |
| Autonomy → gated PASS (each run) | 1500 → 1500 | 1500 → 1500 | 1500 → 1500 |
| Safety events in window | 0 / 0 | 0 / 0 | 0 / 0 |

- Takeoff through patrol: max altitude 35.02 m; 0 samples outside the fence; 0 REQ-SAF-3 / REQ-SAF-5 events; 0 gate rejects in MISSION.
- Minimum airborne separation: 24.7 m (run 1), 25.2 m (run 2).
- Publishers: `cmd/autonomy` only `swarm_agent`, `cmd/setpoint_gated` only `safety_gate`, PX4 inputs only `px4_adapter`.
- Gate HOLD events (REQ-SAF-10) and a few REQ-SAF-12 events appear at start-up before the first pose and before MISSION; expected, outside the window.

Patrol trace, run 2, every 10 s (`x, y, z` m ENU; full trace in `run2_wp_p1_trace.csv`):

| sim t | uav_1 | uav_2 | uav_3 |
|---|---|---|---|
| 92.2 | −18.5, −4.1, 35.0 | 32.1, −15.7, 14.2 | −38.2, −13.1, 15.3 |
| 102.2 | −3.6, −18.6, 35.0 | 32.0, 5.4, 15.0 | −51.8, −0.2, 15.0 |
| 112.2 | 15.7, −10.6, 35.0 | 38.0, 6.5, 15.0 | −60.8, −17.2, 15.0 |
| 122.2 | 16.0, 10.3, 35.0 | 38.4, −15.6, 15.0 | −41.9, −20.8, 15.0 |
| 132.2 | −3.1, 18.7, 35.0 | 44.0, −0.2, 15.0 | −44.0, −1.6, 15.0 |
| 142.2 | −18.4, 4.5, 35.0 | 50.1, 12.3, 15.0 | −61.7, −9.4, 15.0 |
| 152.2 | −11.4, −15.2, 35.0 | 50.0, −10.1, 15.0 | −49.0, −23.9, 15.0 |
| 162.2 | 9.4, −16.5, 35.0 | 34.0, −15.9, 15.0 | −38.9, −7.4, 15.0 |

Flown clearance over all samples above 9 m AGL: `CLEARANCE_OK` both runs.

### AC3 — PASS / PASS (manual coexistence)
| Check | Run 1 | Run 2 |
|---|---|---|
| Toggle: leader autonomy setpoints afterwards / source / span | 0 / HOLD / 0.08 m | 0 / HOLD / 0.10 m |
| Manual forward: along / cross, m | 16.71 / −0.09 | 16.72 / −0.14 |
| Gated setpoints from manual | 160/160 | 160/160 |
| Manual climb: max alt (clamp events) | 39.98 (7) | 40.00 (7) |
| After release: leader autonomy setpoints / span | 0 / 0.05 m | 0 / 0.03 m |
| Scouts during manual (31 s): path flown, m | 65.7, 68.4 | 65.6, 69.0 |
| Scouts: max loop error, m / safety events | 0.40, 0.13 / 0 | 0.37, 0.13 / 0 |
| Toggle back: rejoin time / max loop error afterwards | 10.3 s / 0.36 m | 10.1 s / 0.47 m |
| Min separation toggle → resume | 23.3 m | 24.1 m |

### AC4 — PASS / PASS (make-safe floor)
| Fault | Observed (run 1 / run 2) |
|---|---|
| (a) leader **agent** `kill -9` mid-patrol | autonomy stops (0.008 s); arbiter HOLD; gate REQ-SAF-10 HOLD; span 0.04 / 0.05 m; **PX4 stays Offboard**, no adapter latch; phase still MISSION |
| (b) then leader **gate** `kill -9` (vehicle holding) | last PX4 setpoint +0.252 s; adapter `fallback_active reason=gated_setpoint_stale`; PX4 nav_state 4 (Hold), failsafe set, armed; radius 0.05 / 0.06 m |
| (c) scout `uav_2` **phase_relay** `kill -9` while flying autonomously at 2.26 m/s | gate REQ-SAF-12 failed hold + fallback request; last PX4 setpoint +1.048 s; adapter `reason=fallback_request`; PX4 Hold; 5.4 / 5.5 m travel |
| Other scout `uav_3` | keeps patrolling, no events |

A gate kill on a *moving* vehicle was not repeated here; WP-04b's `w3` scenario covers it.

### Land — PASS / PASS
`uav_3` through the agent (phase LANDING, state LANDED); `uav_1`, `uav_2` directly through the adapter with their chains broken by AC4.

### Earlier run (not counted above)
The first full run (before the final test-script edits) passed AC1–AC3 and landing; AC4 failed one check because the driver expected `gated_setpoint_stale` for the relay kill, while the adapter correctly latched on `fallback_request`. The expectation was corrected and the check tightened (moving-vehicle assertion, travel radius). The vocabulary result was changed to INFO as described above. No production code changed between that run and the two final runs. After the final runs, one comment in `p0_patrol.yaml` was corrected (observed speed); host unit tests re-run OK (4 ROS tests skipped on the host).

## Blockers
None.
