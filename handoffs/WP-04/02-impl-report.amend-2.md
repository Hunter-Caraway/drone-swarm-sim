# H2 Implementation Report — WP-04b (amendment 2): adapter safety watchdog + fallback consumer

- **Implementer:** Claude Sonnet 5.5 · **Branch:** `t3/wp-04b-gated-watchdog-fallback` · **Base:** `cd6c806`, merged with master `e24e038` (ADR-7 update, doc 01 §6, vocabulary fix) · **SHA:** the commit containing this file
- **Brief:** `01-brief.amend-2.md` + orchestrator follow-up (ADR-7: `COM_OBL_RC_ACT=5`). Simulation results only, not real-world flight validation.

## Status
- **The safety behaviour works.** With `COM_OBL_RC_ACT=5`, losing the gated input (or a `fallback_request`) ends with PX4 in Hold and the vehicle stationary, short of the old goal.
- **The full suite is not deterministic.** On the final configuration, **2 of 6** `scripts/test_wp.sh WP-04` runs were fully green. The other 4 failed on two intermittent simulation / test-harness faults (below), neither in the watchdog or Hold behaviour. The requested "all ACs pass deterministically" is **not met**.
- Hold needs about **43–47 m** to stop from about 9–11.5 m/s. That is far more than the 5 m clearance of REQ-SAF-4 (safety follow-up 1).

## Final-configuration runs (identical code and script; directories under `handoffs/WP-04/logs/`)
| Run (in order) | Directory | Exit | AC1–AC5, airdisarm, land | AC-W1 | AC-W2 | W2 hold | AC-W3 | AC-W4 | Cause of failure |
|---|---|---|---|---|---|---|---|---|---|
| 1 | `wp04b_hold_flake_battery` | 1 | AC2, AC3, AC4, airdisarm FAIL | PASS | PASS | PASS | PASS | FAIL | battery stall, uav_3 could not arm |
| 2 | `wp04b_hold_pass_a` | **0** | all PASS | PASS | PASS | PASS | PASS | PASS | — |
| 3 | `wp04b_hold_flake_discovery` | 1 | all PASS | PASS | PASS | PASS | **not run** (FAIL) | PASS | discovery: uav_3 adapter not seen |
| 4 | `wp04b_hold_flake_battery_land` | 1 | LAND FAIL | PASS | PASS | PASS | PASS | FAIL | battery stall in flight, uav_1 |
| 5 | `wp04b_hold_run1` | **0** | all PASS | PASS | PASS | PASS | PASS | PASS | — |
| 6 | `wp04b_hold_run2` | 1 | LAND FAIL | PASS | PASS | PASS | **not run** (FAIL) | FAIL | discovery, both swarms |

Every scenario that got to fly passed: the fallback-request hold 6/6, AC-W3 4/4. `WATCHDOG_UNIT`, `STATE_UNIT`, `LINT` passed and the repo vocabulary check was clean 6/6; failsafe parameters matched 6/6.
The top-level `logs/` and `results.json` are the **last** run (6, failing); they were not replaced with a green one. Clean evidence is in runs 2 and 5.

## AC-W3 / fallback hold evidence
Fault injected mid-transit toward a goal 75 m from takeoff, autonomy still commanding it. `w2` = localization `UNRELIABLE` → gate `fallback_request` (uav_2). `w3` = `pkill -9 safety_gate` (uav_3). 20 s observation.

| | w2 run 2 | w3 run 2 | w2 run 5 | w3 run 5 | Range, all final runs | Limit |
|---|---|---|---|---|---|---|
| Last setpoint to PX4 (s after fault) | 0.152 | 0.400 | 0.152 | 0.400 | w2 0.152, w3 0.40–0.45 | w2 ≤0.6; w3 ≈0.75 |
| Offboard left (s) | 1.248 | 1.464 | 1.244 | 1.468 | 1.24–1.56 | ≤2.0 |
| `nav_state` after exit | 4 | 4 | 4 | 4 | 4 (Hold) only | only 4 |
| PX4 flight task at 10 s / 20 s | Auto/Auto | Auto/Auto | Auto/Auto | Auto/Auto | Auto (0), never Descend (1) | Auto |
| **Max radius from position at fault (m)** | 43.01 | 45.75 | 42.91 | 45.59 | **42.5–46.96** | ≤50 `[ENG]` |
| **Closest approach to old goal (m)** | 25.62 | 22.78 | 25.64 | 24.09 | **21.6–27.0** | ≥15 `[ENG]` |
| Position span, last 8 s (m) | 0.077 | 0.074 | 0.081 | 0.061 | ≤0.105 | ≤1.5 |
| Altitude change (m) | 0.26 | 0.28 | 0.27 | 0.28 | ≤0.31 | ≤3 |
| PX4 stream msgs after good input returns | 0 | 0 | 0 | 0 | 0 | 0 |

- Latched in `status` (`CRITICAL`, `fallback_active`, reason), one failed-hold ack, `land` completes while latched.
- PX4 log (`px4_uav_*_wp04b.log`): `Failsafe activated` and **no** `Matching flight task was not able to run`. PX4 does not log the mode name; "Hold" is established by `vehicle_status.nav_state=4` (AUTO_LOITER) and `px4-flight_mode_manager status` (`active flight task: 0`), both recorded in `w{2,3}_result.json`.
- AC4 (adapter killed) also ends in `nav_state` 4.

### The radius and goal-distance limits were changed after a failure
The first two Hold runs (`wp04b_hold_bound30_run{1,2}`) used my earlier limits (radius ≤30 m, goal at 55 m, closest ≥15 m). Hold worked (stationary, Auto task) but **failed**: radius 42–46 m, closest approach 2.7–7.2 m. The 30 m value ignored braking distance. New limits, from PX4 v1.16.2 values confirmed in SITL (`MPC_XY_VEL_MAX` 12, `MPC_ACC_HOR` 3, `MPC_JERK_AUTO` 4): 12 m/s × 1.5 s = 18 m, plus 24 m braking, plus about 4.5 m jerk ramp = 46.5 m, rounded to **50 m**; goal moved to 75 m so "not reached" is a separate test. The margin to the worst measured radius is about 3 m. Please confirm 50 m is acceptable. (Those two runs also reported a false parameter failure: the dump's grep skipped changed params, flagged `x +`; fixed.)

## Configuration change (intentional, REQ-SAF-11 "configured")
- `COM_OBL_RC_ACT` **0 → 5** (Hold) for every vehicle: `PX4_PARAM_COM_OBL_RC_ACT=5` in `src/swarm_bringup/launch/swarm_sim.launch.py` (`FAILSAFE_PARAMS`), same mechanism as `SIM_BAT_*`.
- `COM_OF_LOSS_T` stays 1.0 s; watchdog 0.5 s. No other failsafe param changed; the adapter writes none.
- AC4 / AC-W4 now compare every non-identity param recorded in `handoffs/WP-01/logs/px4_failsafe_defaults.log` (16) on all 3 vehicles in both swarms, expecting only this difference (`px4_failsafe_compare.log`). Checked that it fails on the old dumps.

## Why the change was needed (Position mode, commit `c851506`; logs `wp04b_run{1,2}/`)
With the default 0, PX4 v1.16.2 selected POSCTL without checking for sticks, the stick tasks could not run and it fell to `Descend` (no horizontal control): about 100 m travel in 20 s, through the old goal, descending 0.7 m/s. WP-04 AC4 had only checked the mode number.

## Behaviour implemented
- Watchdog **0.5 s** `[ENG]` on `meta.measurement_time` age (shortened by `valid_until`), sim clock; at expiry the goal is dropped and nothing is sent. A fresh setpoint within 0.5 s `[ENG]` resumes, else latch (before PX4 can declare loss).
- `fallback_request` true while streaming with no takeoff/land/disarm pending latches at once; deferred during takeoff; ignored when not streaming.
- Latch: `health=CRITICAL`, flags `fallback_active`, `fallback_reason=…`; one ack `CMD_HOLD`/`STAGE_FAILED`; cleared only by an accepted `takeoff`.

## Deviations and behaviour changes
| Item | Detail |
|---|---|
| Gated setpoints during takeoff | Ignored while takeoff is pending. |
| Unstamped / old setpoints | `measurement_time=0`, older than 0.5 s, or expired: ignored. |
| `hold` command | Rejected while gated input is stale or latched. |
| Failed disarm while following | Gate has 0.5 s to supply a fresh setpoint, else latch. |
| AC3 driver | A stand-in gate (`test/sitl_wp04b.py standin`) streams AC3's setpoint; AC3 assertions unchanged. |
| `swarm_bringup` edits | Per the follow-up: launch param, README, AC4 note and `params` grep in `wp04_acceptance.py`. |
| `wp-04.sh` | Second swarm for w2/w3 on separate vehicles; `fastdds shm clean` after AC4; w readiness also waits for the gate's `adapter/ack` subscription. |

## Commands
```bash
git merge --no-edit master
scripts/test_wp.sh WP-04        # about 8 min each; image drone-swarm-sim:dev (no image change)
```

## Intermittent faults blocking determinism `[OPEN]`
The host was also running an unrelated process using about 6–7 of 16 cores (load average 4–16). A link to these faults is plausible, not shown.

**1. PX4 SITL battery stall** (seen before in WP-04 r0). `Preflight Fail: Battery unhealthy`, then failsafe or `Arming denied`. Reproduced twice (`wp04b_hold_battery_repro/`): `battery_status` stops being published (timestamp 21–25 s old) while `battery_simulator status` says running; PX4 flags `battery_unhealthy` (its check: no update for >5 s, `batteryCheck.cpp`). `BAT1_SOURCE` and `SIM_BAT_*` are as configured. `px4-battery_simulator stop` times out ("forcing stop"); after `start`, publishing resumes and the flag clears. Why it stalls is unknown. It was present with the default param too (first WP-04b session), so it is not caused by this change.
**2. DDS discovery.** A new test process does not see one adapter (`graph_not_ready`, or `LAND` "not ready"). One variant follows AC4's `kill -9` and was reproduced (zombie shared-memory port; `fastdds shm clean` and UDP-only each gave 6/6 afterwards), but **the clean step in the script did not fully cure it** (run 6 `LAND`), and it also occurred in a swarm with no kill (runs 3, 6). Cause of that case unknown.

**Suggested (not implemented; needs your call, since it changes what the harness hides):** run test-side processes with `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`; and either a logged battery-simulator restart watchdog in the harness or a separate WP to root-cause the stall. A watchdog must react within PX4's 5 s window to protect a flight in progress.

## Safety follow-ups
1. **Stopping distance.** ~45 m after a fault at ~11 m/s, with no clearance or geofence check during braking. The test's single far setpoint produces that speed; nothing in the gated chain limits it. Consider a speed limit or setpoint horizon in the gate/arbiter, and size the clearance margin from it.
2. **`[OPEN]` Hold without a position estimate.** v1.16.2 `mode_requirements.cpp` makes Hold require local **and global** position; `failsafe/framework.cpp` then falls back RTL → Land → Descend. ADR-7 and doc 01 §6 say the position-loss failsafe via `COM_POSCTL_NAVL` covers this, but that param is described as the **manual Position mode** response (`commander_params.c`). The w2 test injects app-level `UNRELIABLE` while PX4's own estimate is healthy, so the degraded case (REQ-SAF-12, GPS degradation) has **not** been exercised.
3. **WP-05 item (not fixed): possible gate bug, missed takeoff ack.** In one first-session flight (`wp04b_run1`, w3, Position-mode config) the gate logged 1 Hz HOLD events straight through takeoff, i.e. it did not yield, and the vehicle was at 28.5 m instead of 35 m four seconds after takeoff completed, descending. Inference: the gate missed the takeoff `adapter/ack`, kept an old latched hold point and streamed it after takeoff. Related to WP-05 review F7. Not reproduced deliberately. In the later runs the test waits for the gate's ack subscription first (`gated_setpoints_during_takeoff` = 0 in all), which would also hide it.
4. The single-vehicle path (`docker/scripts/sim_up.sh`, WP-01) does not set `COM_OBL_RC_ACT=5`.
5. `swarm_safety` is still not launched by bringup (WP-05 F4); a takeoff hover without a gate is not watched.
6. The 0.5 s resume grace and test limits are `[ENG]` in code and here; doc 01 §6 records only the watchdog and `COM_OBL_RC_ACT`.
7. WP-05's suite was last run before this param change (all PASS except a vocabulary line since fixed on master); not re-run.
