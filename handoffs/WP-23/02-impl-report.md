# H2 Implementation Report — WP-23 SITL test-harness hardening (brief r0)

- **Implementer:** Claude Sonnet 5.5 · **Branch/SHA:** `t3/wp-23-sitl-harness-hardening` @ `d1327f7` (code + logs; this report is the commit after it)
- **Base:** `b491351` (master). The brief names `wp/23-sitl-hardening` / `1a8eb05`; the worktree was already on this branch, one docs commit later.
- Simulation infrastructure only. No autonomy, safety, adapter flight logic, `swarm_interfaces` or PX4 failsafe param was changed.

## Result
| AC | Result | Evidence (`handoffs/WP-23/logs/`) |
|---|---|---|
| AC1 smoke 5x | PASS, 5/5 consecutive; 0 battery stalls and 0 recoveries during the 5 runs | `run1..run5/steps.log`, `../results.json` |
| AC2 DDS | PASS, 15 shared-memory checks, 0 with Fast DDS files | `run*/shm.log`, `dds_control.log` |
| AC3 detector | PASS forced; also one unforced stall recovered during the WP-04 run | `forced/`, `wp04/battery_*` |
| AC4 WP-04 | PASS (all RESULT lines) | `wp04/runner.log` |
| AC4 WP-05 | PASS (exit 0; FALLBACK-GAP stays INFO, as before) | `wp05/runner.log` |

## Changes
| Path | Change |
|---|---|
| `scripts/sim` | `FASTDDS_BUILTIN_TRANSPORTS` passed to the sim container (`SIM_DDS_TRANSPORTS` overrides); detached `up` no longer exits 1 on success |
| `docker/Dockerfile` | same env baked in; detector copied to `/opt/swarm_scripts/`. **Needs `scripts/sim build`** |
| `docker/scripts/sim_up.sh` | starts the detector (`--drones N` path) |
| `src/swarm_bringup/launch/swarm_sim.launch.py` | starts the detector (`--swarm` path) |
| `.../swarm_bringup/battery_stall_detector.py`, `test/test_battery_stall.py` | detector + unit tests |
| `.../swarm_bringup/sitl_smoke.py` | smoke flight driver (arm, takeoff, land; no command retry) |
| `scripts/tests/lib_wait.sh`, `swarm_wait.py` | shared host and in-container waits |
| `scripts/tests/wp-23.sh` | smoke + forced detector test |
| `scripts/tests/wp-04.sh`, `wp-05.sh` | use the helpers; add DDS_SHM and BATTERY result lines; logs follow `WP_LOGDIR` |
| `src/swarm_bringup/README.md` | documents the above |

## DDS transport
**Choice:** `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. No XML profile is needed.

**Verification**
- Documented for Fast DDS 2.14: <https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/env_vars/env_vars.html> ("Only a UDPv4 transport will be instantiated"; applies only when builtin transports are in use).
- The image has Fast DDS 2.14.7 both for ROS (`ros-jazzy-fastrtps 2.14.7`) and for the XRCE agent (`/usr/local/lib/libfastrtps.so.2.14.7`); both libraries contain the variable name.
- Throwaway container, rclpy node + agent, `kill -9`: default left `fastrtps_*` and `sem.fastrtps_*` files; with UDPv4 there were none.
- Live swarm (`dds_control.log`): default had 51 fastrtps files before killing the uav_3 adapter and 45 after its lease expired; UDPv4 had 0 and 0.
- PX4 to agent stays on `udp4 :8888`; all flights ran over it.

**Limit:** the control run with the default transport still passed its discovery wait. I showed that the leftover files exist and that UDPv4 removes them; I did not reproduce the discovery failure itself, so the causal link rests on the brief's observation `[OPEN]`.

No cleanup of `/dev/shm` was added, since nothing is created. The tests assert it stays empty of Fast DDS files.

## Waits
- `swarm_wait.py` uses its own rclpy node (no `ros2` daemon cache). Conditions: nodes present or gone, a message received, publisher/subscriber counts, and `--swarm` (adapters up, PX4 topics and `battery_status` flowing, position estimate, command subscriptions). On timeout it prints each unmet condition.
- `lib_wait.sh`: `wait_until`, `sim_wait_log` (fails at once if the container exits), `sim_wait_file`, `sim_wait_graph`, `sim_wait_swarm`, `sim_shm_leftovers`, `sim_battery_report`.
- Replaced: both `READY` polling loops (the line is echoed on a timer, before nodes are proven usable), WP-04's `sleep 3` log flush, WP-05's stand-in `sleep 3` / `sleep 2`; added waits after the WP-04 adapter kill and for the WP-05 safety chain.
- Not changed: fixed spins inside `wp04_acceptance.py`, `sitl_ac5_check.py` and `inros_climb_check.py` (the last two are outside the file scope), and `wp-01.sh`'s poll loops.

## Battery-stall detector
One process per sim container. It reads each instance's uORB `battery_status` age through `px4-listener`, so DDS is not involved.

| Setting `[ENG]` | Value |
|---|---|
| stale age (PX4 time) / consecutive polls / poll period | 2 s / 2 / 1 s |
| boot grace before "never published" counts | 60 s |
| wait for fresh data after module / vehicle restart | 10 s / 90 s |
| module restarts, then vehicle restarts | 2, then 1 per instance |

Recovery: `battery_simulator stop` + `start`; if still stale, `kill -9` that PX4 and relaunch it with the same argv, env, cwd and log, attached to the existing Gazebo model (`PX4_GZ_MODEL_NAME`, per `px4-rc.gzsim` in the image). Records go to `/work/logs/battery_detector.log`, `battery_stall_events.jsonl` and container stdout. A new PX4 process gets boot grace again. The smoke fails a run on `vehicle_restart`, `recovery_failed`, `poll_error`, `instance_down`, or `Battery unhealthy` / `Arming denied` in a PX4 log.

### Evidence
- **Unforced stall** (WP-04 run, instance 1, disarmed): `module_status='running'`, age 3.884 s. Module restart: `stop` returned 255 with `timeout, forcing stop`, `start` returned 0, fresh data 6.5 s after detection. `wp04/px4_1.log` shows one `Preflight Fail: Battery unhealthy` before the next arm, which succeeded; all WP-04 ACs then passed.
- **Forced stall** (`battery_simulator stop`, instance 1): detected, restarted, fresh; uav_2 flew afterwards. Same on the `--drones 1` path (`single_vehicle/`). This produces `not_running`, unlike the real fault.
- **Vehicle restart:** the real function was invoked directly (`--restart-vehicle 2`, grounded); the swarm became usable again and uav_3 flew. The automatic escalation to it is covered only by unit tests with a fake console.
- Root cause of the PX4 stall was not investigated `[OPEN]`.

## The smoke scenario
`scripts/tests/wp-23.sh`, per run: fresh 3-vehicle swarm; arm, takeoff to 8 m `[ENG]`, land on all 3; `kill -9` the uav_3 adapter; wait for it to leave the graph; fly uav_1 and uav_2 again from new processes; check shared memory; tear down; fresh swarm; fly all 3. About 160 s per run on this host.

One dry run failed because of the new driver, not the infrastructure: after a landing PX4 rests in Offboard with no stream, so `pre_flight_checks_pass` is false although the adapter's arm works. The driver now requires the flag only when the vehicle is not in Offboard. The 5-run evidence was produced after this fix. `wp-04.sh` and `wp-05.sh` were edited while or after those runs; the sim, bringup and `wp-23.sh` files were not.

## Deviations from brief
| Item | Deviation | REQ id | Reason |
|---|---|---|---|
| Branch/base | see header | — | pre-created worktree |
| WP-04/05 logs | written to `handoffs/WP-23/logs/wp04`, `wp05` | — | avoids overwriting earlier WPs' evidence (outside file scope). WP-04 was run directly, not via `test_wp.sh` |

## Known gaps / risks
- A stall still blocks arming for about 10 s until recovered. A command sent in that window can still fail, and the tests do not retry.
- Five green runs are a small sample for an intermittent fault.
- Containers on Docker's default bridge can discover each other (ROS domain 0). `wp-23.sh` refuses to start while another container from this image runs; other scripts do not check.
- `scripts/sim build` was run, so the shared `drone-swarm-sim:dev` tag on this host now holds this branch's image (existing layers reused).
- `--drones 1` was flown (`hover_check.py`, HOVER_OK); `--drones 2` was checked for topics and the detector only. WP-01 and WP-06 test scripts were not run.
- WP-04b (unmerged) also edits `wp-04.sh`, `swarm_sim.launch.py` and the bringup README; expect merge conflicts. Its new scenarios do not use these helpers yet.

## Test instructions for the test runner
From the repo root:
```bash
scripts/sim build
scripts/test_wp.sh WP-23                       # ~17 min; WP23_RUNS, WP23_SKIP_FORCED
mkdir -p handoffs/WP-23/logs/wp04 handoffs/WP-23/logs/wp05   # run after WP-23, which clears its log dir
WP_ROOT=$PWD WP_LOGDIR=$PWD/handoffs/WP-23/logs/wp04 scripts/tests/wp-04.sh   # exits 0 always: read the RESULT lines
WP_LOGDIR=$PWD/handoffs/WP-23/logs/wp05 scripts/tests/wp-05.sh
```
The control and `--drones` checks were run by hand: `SIM_DDS_TRANSPORTS=DEFAULT|UDPv4 scripts/sim up --swarm`, count `/dev/shm/fastrtps*`, `pkill -9 -f -- '__ns:=/uav_3'`, count again; `scripts/sim up --drones 1|2`.

| AC # | How it is checked | Expected evidence |
|---|---|---|
| 1 | `wp-23.sh` runs | `RESULT AC1 PASS ... 5/5` |
| 2 | `shm_clean` in each run | `RESULT AC2 PASS ... 15 shm checks, 0` |
| 3 | `forced()` | `RESULT AC3 PASS`; events in `forced/battery_stall_events.jsonl` |
| 4 | the two scripts | no `FAIL` lines |
