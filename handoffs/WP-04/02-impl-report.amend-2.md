# H2 Implementation Report — WP-04b (amendment 2): adapter safety watchdog + fallback consumer

- **Implementer:** Claude Sonnet 5.5 · **Branch:** `t3/wp-04b-gated-watchdog-fallback` · **Base:** `cd6c806`, merged with master through WP-23 (`5c94ba5`) · **Tested code:** `07e2eb2`; this report and the logs are the commit after it
- **Brief:** `01-brief.amend-2.md` + orchestrator follow-ups (ADR-7 `COM_OBL_RC_ACT=5`; WP-23 reconciliation). Simulation results only, not real-world flight validation.

## Status
- **3 of 3 consecutive `scripts/test_wp.sh WP-04` runs fully green** (exit 0; 17 PASS, 0 FAIL, 1 INFO each) on the reconciled code.
- Losing the gated input, or a `fallback_request`, ends with PX4 in Hold and the vehicle stationary, short of the old goal.
- Three runs is a small sample for intermittent faults; it shows repeatability, not proof of determinism.
- Hold needs about **42–46 m** to stop from about 9–11 m/s, far more than the 5 m clearance of REQ-SAF-4 (safety follow-up 1).

## Reconciliation with WP-23 (merge `5b4557d`)
| File | Resolution |
|---|---|
| `scripts/tests/wp-04.sh` (conflict) | Both kept. All bring-ups use `sim_wait_swarm`; AC1 log snapshot uses `sim_wait_file`; post-kill and new stand-in-gate / safety-chain waits use `sim_wait_graph`; unit containers get `DDS_DOCKER_ARGS`; `SIM_CONTAINER` honoured. Removed: fixed polling loop, `fastdds shm clean`, stand-in `pkill`. `DDS_SHM` covers both swarms; battery records are collected from both before teardown. New `BATTERY_CLEAN` result fails on a vehicle restart, failed recovery or missing record; a module-restart recovery passes. |
| `src/swarm_bringup/README.md` (conflict) | `COM_OBL_RC_ACT=5` sentence + WP-23 infrastructure section (its older "defaults" sentence dropped). |
| `swarm_sim.launch.py` (auto-merged) | Has `SIM_BATTERY_PARAMS`, `FAILSAFE_PARAMS` and the battery-stall detector. |
| `scripts/sim`, `docker/Dockerfile`, `docker/scripts/sim_up.sh` | Taken from WP-23 (no branch edits). Image rebuilt with `scripts/sim build`. |

Unchanged since `bd01976`: watchdog 0.5 s, resume grace 0.5 s, adapter source. `COM_OBL_RC_ACT=5` read back on all 3 vehicles in both swarms in every run.

## Final runs (`handoffs/WP-04/logs/wp04b_reconciled_run{1,2,3}/`)
| Result | Run 1 | Run 2 | Run 3 |
|---|---|---|---|
| AC1, AC2, AC3, AC4, AC5, airborne disarm, land | PASS | PASS | PASS |
| STATE_UNIT, WATCHDOG_UNIT, LINT | PASS | PASS | PASS |
| AC-W1 / AC-W2 / W2 hold | PASS | PASS | PASS |
| **AC-W3** | PASS | PASS | PASS |
| AC-W4 | PASS | PASS | PASS |
| DDS_SHM / BATTERY_CLEAN | PASS | PASS | PASS |
| Battery stalls / module recoveries / vehicle restarts | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |

Load average 0.6–1.9 (idle host). The committed top-level `logs/` and `results.json` are run 3.

### The first three reconciled runs failed (`wp04b_reconciled_prefix_run{1,2,3}/`, code `5b4557d`)
All three: 16 PASS, only **AC-W3 FAIL** (`graph_not_ready`; the w3 flight never started). **Cause: a bug in my own test driver**, not DDS or PX4. `Safety.ready()` ran before the first `/clock` message, so its 120 s sim-time deadline started at 0 and expired when the clock arrived, once the sim was older than 120 s (w3 follows w2; w2 starts younger). Probe with sim time over 150 s: **1 of 8** ready before the fix, **8 of 8** after (`wp04b_ready_bug/`). Fixed in `07e2eb2` with a wall-clock budget that also requires a non-zero sim clock.

Pre-fix run 2 also had one battery stall (uav_3, disarmed), recovered by a module restart after 6.0 s; no vehicle restart; the other results passed.

**Correction to my previous report:** it blamed the w3 `graph_not_ready` failures (runs 3 and 6, and one in the first session) on DDS discovery. They match this driver bug; they were not shown to be a DDS fault. The `LAND` "not ready" failures use a wall-clock driver and are unaffected by it; the kill-related discovery fault was reproduced separately.

## AC-W3 / fallback hold evidence (final runs)
Fault injected mid-transit toward a goal 75 m from takeoff, autonomy still commanding it. `w2` = localization `UNRELIABLE` -> gate `fallback_request` (uav_2). `w3` = `pkill -9 safety_gate` (uav_3). 20 s observation.

| | w2 run 1 / 2 / 3 | w3 run 1 / 2 / 3 | Limit |
|---|---|---|---|
| Last setpoint to PX4 (s after fault) | 0.152 / 0.152 / 0.152 | 0.352 / 0.352 / 0.400 | w2 <=0.6; w3 about 0.75 |
| Offboard left (s) | 1.244 / 1.244 / 1.240 | 1.464 / 1.460 / 1.460 | <=2.0 |
| `nav_state` after exit | 4 / 4 / 4 | 4 / 4 / 4 | only 4 (Hold) |
| PX4 flight task at 10 s and 20 s | Auto | Auto | Auto, never Descend |
| **Max radius from position at fault (m)** | 42.49 / 42.99 / 42.87 | 45.73 / 45.41 / 45.56 | <=50 `[ENG]` |
| **Closest approach to old goal (m)** | 27.07 / 25.64 / 25.83 | 22.80 / 24.06 / 24.09 | >=15 `[ENG]` |
| Position span, last 8 s (m) | 0.067 / 0.060 / 0.086 | 0.112 / 0.080 / 0.094 | <=1.5 |
| Altitude change (m) | 0.28 / 0.25 / 0.26 | 0.28 / 0.28 / 0.27 | <=3 |
| PX4 stream msgs after good input returns | 0 | 0 | 0 |

- Latched in `status` (`CRITICAL`, `fallback_active`, reason), one failed-hold ack, `land` completes while latched.
- PX4 log (`px4_uav_*_wp04b.log`): no `Matching flight task was not able to run`. PX4 does not log the mode name; Hold is established by `vehicle_status.nav_state=4` (AUTO_LOITER) and `px4-flight_mode_manager status` (`active flight task: 0`), recorded in `w{2,3}_result.json`.
- AC4 (adapter killed) also ends in `nav_state` 4.

### The radius and goal-distance limits were changed after a failure
The first two Hold runs (`wp04b_hold_bound30_run{1,2}`) used my earlier limits (radius ≤30 m, goal at 55 m, closest ≥15 m). Hold worked (stationary, Auto task) but **failed**: radius 42–46 m, closest approach 2.7–7.2 m. The 30 m value ignored braking distance. New limits, from PX4 v1.16.2 values confirmed in SITL (`MPC_XY_VEL_MAX` 12, `MPC_ACC_HOR` 3, `MPC_JERK_AUTO` 4): 12 m/s × 1.5 s = 18 m, plus 24 m braking, plus about 4.5 m jerk ramp = 46.5 m, rounded to **50 m**; goal moved to 75 m so "not reached" is a separate test. The margin to the worst measured radius is about 3 m. ADR-7 now records 50 m as a placeholder test bound, not an accepted safety value. (Those two runs also reported a false parameter failure: the dump's grep skipped changed params, flagged `x +`; fixed.)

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
| `wp-04.sh` | Second swarm for w2/w3 on separate vehicles; WP-23 helpers; w readiness also waits for the gate's `adapter/ack` subscription. |

## Commands
```bash
git merge --no-edit master
scripts/sim build               # required: WP-23 changed the image
scripts/test_wp.sh WP-04        # about 7 min each
```

## Earlier development runs (superseded; logs kept)
- `wp04b_run{1,2}`: default `COM_OBL_RC_ACT=0`, vehicle did not hold.
- `wp04b_hold_bound30_run{1,2}`: Hold worked, old 30 m limits failed.
- `wp04b_hold_*`: before WP-23, 2 of 6 green (battery stall, discovery, and the driver bug above). The stall reproduction is in `wp04b_hold_battery_repro/`; WP-23's detector now handles it. Its root cause is still unknown `[OPEN]`.

## Safety follow-ups
1. **Stopping distance.** ~45 m after a fault at ~11 m/s, with no clearance or geofence check during braking. The test's single far setpoint produces that speed; nothing in the gated chain limits it. Consider a speed limit or setpoint horizon in the gate/arbiter, and size the clearance margin from it.
2. **`[OPEN]` Hold without a position estimate** (now also in ADR-7 "Open corrections"). v1.16.2 `mode_requirements.cpp` makes Hold require local **and global** position; `failsafe/framework.cpp` then falls back RTL → Land → Descend. ADR-7 and doc 01 §6 say the position-loss failsafe via `COM_POSCTL_NAVL` covers this, but that param is described as the **manual Position mode** response (`commander_params.c`). The w2 test injects app-level `UNRELIABLE` while PX4's own estimate is healthy, so the degraded case (REQ-SAF-12, GPS degradation) has **not** been exercised.
3. **WP-05 item (not fixed): possible gate bug, missed takeoff ack.** In one first-session flight (`wp04b_run1`, w3, Position-mode config) the gate logged 1 Hz HOLD events straight through takeoff, i.e. it did not yield, and the vehicle was at 28.5 m instead of 35 m four seconds after takeoff completed, descending. Inference: the gate missed the takeoff `adapter/ack`, kept an old latched hold point and streamed it after takeoff. Related to WP-05 review F7. Not reproduced deliberately. In the later runs the test waits for the gate's ack subscription first (`gated_setpoints_during_takeoff` = 0 in all), which would also hide it.
4. The single-vehicle path (`docker/scripts/sim_up.sh`, WP-01) does not set `COM_OBL_RC_ACT=5`.
5. `swarm_safety` is still not launched by bringup (WP-05 F4); a takeoff hover without a gate is not watched.
6. The 0.5 s resume grace and test limits are `[ENG]` in code and here; doc 01 §6 records only the watchdog and `COM_OBL_RC_ACT`.
7. WP-05's and WP-23's suites were not re-run on this branch after the merge.
