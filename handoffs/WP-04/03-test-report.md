# H3 Test Run Report — WP-04 (brief r0)

- **Runner:** Claude Sonnet 5.5 · **Date:** 2026-11-24T17:29:13-05:00 → 17:30:57-05:00
- **Git SHA:** `61d6ba1a40f406b10213b527906dc0a4463eb8b5` (branch `t3/wp-04-multi-vehicle-px4-adapter`, clean tree before the run) · **Image:** `drone-swarm-sim:dev`, id `sha256:b2e46307d193f7462d27fa62799d4a8c4d09143af224f17a68accda8c459588c` (created 2026-11-24T12:51:50-05:00) · **Host:** x86_64 Linux 7.2.15 (Omarchy), 16 cores, load average at start 2.27 / 4.57 / 5.51

**Overall: exit code 0; AC1–AC5 PASS** (one run). Simulation result, not flight validation. See anomalies.

## Rules followed
- [x] Ran `scripts/test_wp.sh WP-04` verbatim, once. `scripts/sim build` (listed first in `02-impl-report.md`) was **not run**: the dispatch asked for the test command only, and the impl report says the existing image is fine.
- [x] Did not edit any file other than this report and `logs/`. (The test script itself deletes and regenerates `logs/*` and `results.json`; `results.json` content is unchanged from HEAD.)
- [x] Did not rerun failing steps to obtain a pass.

## Commands executed
| # | Command | Exit code | Duration | Log file |
|---|---|---|---|---|
| 0 | `scripts/sim build` | NOT-RUN | — | — |
| 1 | `scripts/test_wp.sh WP-04` | 0 | 104 s | `logs/h3_test_wp_output.log`, `logs/h3_exit.log` |
| 2 | `docker ps --filter name=drone-swarm-sim -q` | printed nothing | — | `logs/h3_exit.log` |

Environment record: `logs/h3_env.log`.

## Acceptance criteria
All paths are under `handoffs/WP-04/logs/`.

| AC # | Result | Evidence (log file:line) |
|---|---|---|
| AC1 | PASS | `ac1_directed_addressing.log:1-2` (`AC1_OK`: telemetry ok for uav_1..3; directed arm/disarm of each with `others_armed: []`, `others_acked: []`; 3 mis-addressed commands rejected, none armed; `bare_fmu_topics: []`; cross-namespace topics empty); `ac1_manifest_unit.log:9,11` (3 tests `OK`); typed acks `sim_container.log:20-37`, `wrong_vehicle(...)` rejections `sim_container.log:38-40`; `runner.log:2`. See anomaly 1. |
| AC2 | PASS | `ac2_takeoff_bands.log:1-2` (`AC2_OK`: uav_1 34.99 m in [30,40]; uav_2 15.0 m and uav_3 15.02 m in [10,20]; all `completed_ack: true`); `sim_container.log:41-49`; `runner.log:3` |
| AC3 | PASS | `ac3_setpoint_reached.log:1-2` (`AC3_OK`: max error 0.14 / 0.18 / 0.10 m, tolerance 1.0 m); `runner.log:4` |
| AC4 | PASS | `ac4_offboard_loss.log:1-2` (`AC4_OK`: victim uav_3, `offboard_left_after_s` 1.01, nav_state 14 → 2, `failsafe_active` true, `offboard_control_signal_lost_flag` true, uav_1 and uav_2 still Offboard); `px4_2.log:98` (`Failsafe activated`); `sim_container.log:50` (uav_3 adapter process died, exit -9); params `px4_failsafe_params.log:1-35`; `runner.log:5` |
| AC5 | PASS | `ac5_frames_unit.log:1-5,8,10` (5 tests `OK`); `runner.log:1` |

### Requested checks
- **Battery / arming:** no `Battery unhealthy` and no `Arming denied` line in any `px4_0.log`, `px4_1.log`, `px4_2.log` (or any other log of this run). A case-insensitive search for `arming denied` does match two **`Disarming denied`** lines (anomaly 1).
- **Failsafe params vs WP-01:** on all 3 vehicles COM_DL_LOSS_T=10, COM_FAIL_ACT_T=5.0, COM_LOW_BAT_ACT=3, COM_OBL_RC_ACT=0, COM_OF_LOSS_T=1.0, COM_POSCTL_NAVL=0, COM_RC_LOSS_T=0.5, GF_ACTION=2, NAV_DLL_ACT=2, NAV_RCL_ACT=2 (`px4_failsafe_params.log:2-9,11-12,15-24,26-35`). These equal the values in `handoffs/WP-01/logs/px4_failsafe_defaults.log` and `handoffs/WP-01/02-impl-report.md:26`. Other params listed in the WP-01 impl report (e.g. COM_HLDL_LOSS_T, COM_ARM_WO_GPS) are not in this log and were not compared.
- **Sim battery overrides present on all 3:** `SIM_BAT_MIN_PCT: curr: 50.0000 -> new: 100.0000`, `SIM_BAT_DRAIN: curr: 60.0000 -> new: 86400.0000` (`px4_0.log`, `px4_1.log`, `px4_2.log`, lines 17-18).

## Anomalies observed (raw, no diagnosis)
1. uav_1 and uav_2, between the first arm and the second arm in their PX4 logs (`px4_0.log:90-100`, `px4_1.log:91-100`):
   ```
   INFO  [commander] Armed by external command
   INFO  [commander] Takeoff detected
   WARN  [commander] Disarming denied: not landed
   WARN  [failsafe] Failsafe activated
   INFO  [tone_alarm] battery warning (fast)
   ERROR [flight_mode_manager] Matching flight task was not able to run, Nav state: 2, Task: 1
   INFO  [commander] Landing detected
   INFO  [commander] Disarmed by landing
   ```
   uav_3 at the same stage shows `Disarmed by external command` (`px4_2.log:89`). Matching adapter acks (`sim_container.log:24-25,30-31`; completion about 4.5 s after the PX4 ack, versus about 0.1 s for uav_3 at lines 36-37):
   ```
   ack cmd=disarm id=ac1-disarm-uav_1 stage=px4_ack detail=px4_command=400 result=1
   ack cmd=disarm id=ac1-disarm-uav_1 stage=completed detail=disarmed
   ack cmd=disarm id=ac1-disarm-uav_2 stage=px4_ack detail=px4_command=400 result=1
   ack cmd=disarm id=ac1-disarm-uav_2 stage=completed detail=disarmed
   ```
   `ac1_directed_addressing.log:1` reports `disarm_completed: true, disarmed: true` for all three.
2. uav_3 after the intentional adapter kill (`px4_2.log:98-100`):
   ```
   WARN  [failsafe] Failsafe activated
   INFO  [tone_alarm] battery warning (fast)
   ERROR [flight_mode_manager] Matching flight task was not able to run, Nav state: 2, Task: 1
   ```
3. `sim_container.log:50` (the test kills this process in AC4):
   ```
   [ERROR] [adapter_node-10]: process has died [pid 1541, exit code -9, cmd '/work/ws/install/swarm_px4_adapter/lib/swarm_px4_adapter/adapter_node --ros-args -r __node:=px4_adapter -r __ns:=/uav_3 --params-file /tmp/launch_params_6csusbcz'].
   ```
4. `ac4_offboard_loss.log:1` `px4_log_lines` includes, besides `Failsafe activated`, an unrelated match: `successfully created rt/uav_3/fmu/out/failsafe_flags data writer, topic id: 91`.
5. Takeoff `completed` acks report altitudes below the later AC2 readings (`sim_container.log:47-49`): `alt=14.07`, `alt=14.04`, `alt=34.03`.
6. Startup warnings in PX4 logs (not all in every vehicle):
   ```
   WARN  [health_and_arming_checks] Preflight Fail: ekf2 missing data
   WARN  [health_and_arming_checks] Preflight Fail: system power unavailable      (px4_0.log:42)
   WARN  [health_and_arming_checks] Preflight Fail: No connection to the ground control station
   INFO  [commander] LED: open /dev/led0 failed (22)
   WARN  [timesync] time jump detected. Resetting time synchroniser.             (px4_0.log:85, px4_1.log:88)
   WARN  [uxrce_dds_client] time sync no longer converged                        (px4_0.log:86, px4_1.log:89)
   ```
7. `ac1_manifest_unit.log:1-3`: `ResourceWarning: unclosed file <_io.TextIOWrapper name='/repo/config/vehicles.yaml' mode='r' encoding='UTF-8'>`
8. `px4_failsafe_params.log`: `MAV_SYS_ID` appears only in the uav_1 block (lines 10, 13 for `MAV_SYS_ID`, `UXRCE_DDS_KEY`); the uav_2 and uav_3 blocks have neither line.
9. The whole command took 104 s; `02-impl-report.md` states "~10 min".
10. `up.log:1`: `http=8080 ws=9091` (WS port is not the default 9090).

## Attachments
- `logs/` (all stdout/stderr; `h3_*.log` added by the runner) · `results.json` (from test script, identical to the committed copy)
