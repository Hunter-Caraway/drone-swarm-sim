# H2 Implementation Report — WP-04b (amendment 2): adapter safety watchdog + fallback consumer

- **Implementer:** Claude Sonnet 5.5 · **Branch:** `t3/wp-04b-gated-watchdog-fallback` (brief names `wp/04b-safety-watchdog`; the worktree was already on this one) · **Base:** `cd6c806` · **SHA:** the commit containing this file
- **Brief:** `01-brief.amend-2.md` · **Template note:** simulation results only, not real-world flight validation.

## Status: NOT ACCEPTABLE AS IS. AC-W3 FAILS. REQ-SAF-10/12 are not met end to end
The adapter side works: it stops streaming, PX4 leaves Offboard, the failure is latched and reported, and the adapter does not resume. **The vehicle then does not hold.** It flies through the stale goal. The cause is PX4's native reaction under the default configuration, which the brief and ADR-7 assumed would be a position hold. Closing it needs an owner decision (ADR-7), because every remedy is outside this brief.

| AC | Run 1 | Run 2 | Evidence (`handoffs/WP-04/logs/`, copies in `wp04b_run1/`, `wp04b_run2/`) |
|---|---|---|---|
| AC1–AC5, STATE_UNIT, AIRBORNE_DISARM, LAND | PASS | PASS | `ac*.log`, `adapter_state_unit.log` (20 OK) |
| WATCHDOG_UNIT, LINT | PASS | PASS | `watchdog_unit.log` (25 OK), `watchdog_node_unit.log` (5 OK), `lint.log` |
| **AC-W1** | PASS | PASS | unit + node tests |
| **AC-W2** (stop + latch + report) | PASS | PASS | unit + node + SITL `CHECK w2_adapter OK` |
| W2_VEHICLE_HOLD (extra; not part of AC-W2) | **FAIL** | **FAIL** | `CHECK w2_vehicle FAIL`, `w2_result.json` |
| **AC-W3** | **FAIL** | **FAIL** | `CHECK w3_adapter OK`, `CHECK w3_vehicle FAIL`, `w3_result.json` |
| **AC-W4** | PASS | PASS | AC1–AC5 pass; failsafe params == WP-01 defaults in both swarms (`px4_failsafe_params*.log`) |
| REPO_VOCAB (info) | hit | hit | `docs/adr/ADR-7-hold-fallback.md:15` |

`scripts/test_wp.sh WP-04` exits **1** in both runs, because of the two vehicle-hold results.

## Blocker B1 — PX4's reaction to the silent stream is not a hold
Measured in `wp04b_run{1,2}/w3_result.json` (safety_gate killed with `pkill -9` mid-transit; times are sim seconds after the kill):

| Event | Run 1 | Run 2 |
|---|---|---|
| Last `TrajectorySetpoint` / `OffboardControlMode` to PX4 | 0.352 | 0.400 |
| Latched flag in `status` | 0.900 | 0.900 |
| PX4 leaves Offboard (`nav_state` 14 → 2, `failsafe` true); limit 2.0 | 1.368 | 1.456 |
| Closest approach to the stale goal (required ≥ 15 m) | 0.58 m | 0.30 m |
| Travel toward the goal after the fault in 20 s (limit 30 m) | 96.8 m | 103.2 m |
| Horizontal speed at 0 / 5 / 10 / 19 s (m/s) | 8.8 / 7.1 / 4.0 / 1.3 | 8.8 / 7.4 / 4.3 / 1.5 |
| Descent rate from 5 s on | ~0.7 m/s | ~0.7 m/s |
| PX4 stream messages after good input returns (60 fresh setpoints) | 0 | 0 |

PX4 log in both (`px4_uav_3_wp04b.log`): `Failsafe activated`, then `Matching flight task was not able to run, Nav state: 2, Task: 1`.

Chain of causes, from PX4 **v1.16.2** (tag `cec6f597`, `git ls-remote https://github.com/PX4/PX4-Autopilot.git v1.16.2`; source read in the image under `/opt/PX4-Autopilot/src/modules`):
1. `COM_OBL_RC_ACT=0` is "Position mode" (`commander/commander_params.c`); `failsafe.cpp` `fromOffboardLossActParam` gives `FallbackPosCtrl`.
2. `failsafe/framework.cpp` `modeCanRun` does not check the manual-control requirement ("handled separately"), so POSCTL is selected with no sticks. SITL had `manual_control_signal_lost=true`.
3. The manual-control-loss failsafe is not raised: `failsafe.cpp` ignores it when sticks were already absent at arming (`_manual_control_lost_at_arming`).
4. `flight_mode_manager/FlightModeManager.cpp`: in POSCTL the stick-based position and altitude tasks fail, and it falls through to `Descend` (`FlightTaskIndex` 1).
5. `tasks/Descend/FlightTaskDescend.cpp`: vertical speed = `MPC_LAND_SPEED`, horizontal **acceleration** setpoint 0 ("stay level"). Horizontal velocity is not controlled and decays only through drag.

Step 4 as the reason the stick tasks fail is my reading of the source (`Sticks::checkAndUpdateStickInputs`); the log line and the measured motion are observed.

Consequences:
- REQ-SAF-10: the adapter no longer continues the last command, but the vehicle keeps moving. Nothing enforces the geofence meanwhile: w3 run 2 was past the district polygon edge (y = 85 m) at the end of the 20 s window (y = 86.6), and both w2 flights ended it near y = 83, still moving (about 5 m more in the next 5 s).
- The WP-04 AC4 observation "nav_state 2 position-hold" (repeated in ADR-7 and the brief) was a **mode number only**; position was never measured. The same PX4 behaviour is expected for any Offboard loss, including an adapter crash.
- The distances depend on speed at the fault. Speed was high because the test sends one far goal straight to the position controller.

### Options for the owner (not implemented, not tested)
| Option | What | Cost |
|---|---|---|
| 1 | Set `COM_OBL_RC_ACT` to Hold (5) or Land (4) | Changes a failsafe param: needs a REQ-SAF-11 / ADR-7 amendment and new WP-01 baseline. Smallest change; Hold depends on a good position estimate. `[VALIDATE]` in SITL, including the `UNRELIABLE` case. |
| 2 | Adapter commands PX4 Hold (existing `set_mode_hold`) before going silent | ADR-7 Option B-lite. Covers faults the adapter survives, not an adapter crash. |
| 3 | Supply a simulated stick input so Position mode can run | Models an RC link the project does not describe. Not recommended. |

I recommend deciding between 1 and 1+2, then re-running this AC-W3 unchanged.

## Behaviour implemented
- `flight_logic.py`: gated-follow state, watchdog, fallback latch. `adapter_node.py`: Meta-based age on the node (sim) clock, `safety/fallback_request` subscription, status flags, ack.
- **Timeout `[ENG]` 0.5 s** (`GATED_TIMEOUT_S`) on `meta.measurement_time` age, shortened by `valid_until`. Below `COM_OF_LOSS_T` = 1.0 s. At expiry the goal is dropped and nothing is sent.
- **Resume grace `[ENG]` 0.5 s** (`RESUME_GRACE_S`): a fresh setpoint resumes; otherwise latch. The latch comes 0.5 s after the stream stops and PX4 needs 1.0 s of silence to declare loss, so a stream is never restarted under an active PX4 failsafe (measured: latch 0.9 s, Offboard exit 1.37–1.46 s after the last gated setpoint). Leaving Offboard during the pause latches at once.
- `fallback_request` true while streaming with no takeoff/land/disarm pending latches immediately. During takeoff it is deferred to completion (the gate repeats it). Not streaming (grounded): ignored.
- Latch surfaced on frozen interfaces: `DroneStatus.health=CRITICAL`, flags `fallback_active`, `fallback_reason=gated_setpoint_stale|fallback_request`; one `VehicleCommandAck` `CMD_HOLD` / `STAGE_FAILED`, `command_id=fallback-<vid>-<n>`. Cleared only by an accepted `takeoff`. `land` works while latched.
- The flag is `fallback_active`; the brief's wording for it uses a term REQ-TERM-1 forbids.
- PX4 params: none written.

## Deviations and behaviour changes
| Item | Detail |
|---|---|
| Gated setpoints during takeoff | Now ignored while takeoff is pending (before: accepted once armed in Offboard, overwriting the climb goal). Needed so takeoff owns its goal and a stray setpoint cannot trip the watchdog. |
| Unstamped / old setpoints | `measurement_time=0`, older than 0.5 s, or expired are now ignored. |
| `hold` command | Rejected while the gated input is stale or latched. |
| Failed disarm while following | Gate gets 0.5 s to supply a fresh setpoint, else latch. |
| AC3 driver | A single setpoint is no longer followed for ever, so `test/sitl_wp04b.py standin` streams AC3's setpoint at 20 Hz. AC3's assertions are the unchanged `wp04_acceptance.ac3`; `src/swarm_bringup` is untouched. |
| `wp-04.sh` | Second fresh swarm for w2 (uav_2) and w3 (uav_3); log cleanup keeps `h3_*` and subdirectories; `fastdds shm clean` after AC4. |

## Commands
```bash
scripts/test_wp.sh WP-04        # about 8 min; image drone-swarm-sim:dev already built (no image change)
```
Run twice back to back on the final test script; `exit.txt` in each run directory.

## Earlier runs during development (not the committed evidence; logs overwritten)
- Two runs on the final adapter code, before a lint fix, gave the same verdicts as the table. Their lint step passed falsely (the grep matched its own pattern); fixed.
- Test-harness failures fixed before those: "graph not ready" / `LAND` "not ready" after AC4's `kill -9`. Reproduced: 4 of 8 new probes failed discovery after a kill; `fastdds shm clean` removed 1 zombie port and 6 of 6 then passed; UDPv4-only probes also passed.
- w3 could not re-arm uav_2 after w2 (`Preflight Fail: Battery unhealthy` after a time-sync jump); w2 and w3 now use separate vehicles. Root cause `[OPEN]`.

## WP-05 regression (`scripts/tests/wp-05.sh`, one run, its logs restored afterwards)
All PASS, including the four SITL checks, except `LINT`, which fails on the ADR-7 line above (file unchanged by this branch).

## Known gaps / follow-ups
1. **B1** above (blocking).
2. **`[OPEN]` gate hold latch across takeoff (WP-05, `swarm_safety`).** In w3 run 1 the vehicle was at 28.5 m, not 35 m, four seconds after takeoff completed. That gate logged its 1 Hz HOLD events straight through the takeoff (run 2 shows a gap), so it apparently missed the takeoff ack and did not yield. Inference: it then streamed a hold point latched before or during the climb and the vehicle began descending to it. Related to WP-05 review F7. Not reproduced or fixed here.
3. `docs/adr/ADR-7-hold-fallback.md:15` fails `scripts/check_vocabulary.sh` on the base commit (docs out of scope).
4. The new `[ENG]` values are tagged in code and here, **not in doc 01** (rule 3b; out of file scope).
5. The adapter rejects data older than 0.5 s, while the gate may build a HOLD from a status up to 1.0 s old. Normal 5 Hz status keeps it near 0.2 s; under heavy lag the watchdog would latch (fails toward silence, which today means B1).
6. A node restarted after a crash may hit the same shared-memory discovery problem outside tests. `[OPEN]`.
7. `swarm_safety` is still not launched by bringup (WP-05 F4). Without a gate, a takeoff hover is adapter-owned and not watched.
