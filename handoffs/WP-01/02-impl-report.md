# H2 Implementation Report — WP-01 (brief r1)

- **Implementer:** Claude Sonnet 5.5 (medium), continuing a cancelled earlier implementer's work · **Branch/SHA:** `t3/implement-wp-01-1` (SHA in the commit; see git log)

## Changes
| Path | Change |
|---|---|
| `docker/Dockerfile` | Ubuntu 24.04 + ROS 2 Jazzy (ros-base, ros_gz, joy, rosbridge_suite, foxglove_bridge) + Gazebo Harmonic + Micro-XRCE-DDS Agent + px4_msgs + PX4 SITL built |
| `docker/versions.env` | all pins (ROS_DISTRO, GZ_DISTRO, PX4_TAG, PX4_MSGS_REF, XRCE_AGENT_REF, image name) |
| `docker/scripts/sim_up.sh` | in-container bringup: gz server, /clock bridge, XRCE agent, N PX4 instances as `uav_N`, HUD bridge, :8080 placeholder page |
| `docker/scripts/hover_check.py` | PX4-native arm + takeoff, verifies stable hover (no swarm logic) |
| `docker/scripts/gcs_heartbeat.py` | stand-in GCS heartbeat (PX4 refuses to arm without a GCS link; failsafe params left at defaults) |
| `docker/hud/index.html`, `docker/worlds/gpu_probe.sdf` | :8080 placeholder; camera-sensor world for gate (a) |
| `scripts/sim` | `build [--no-cache]`, `up [--drones N] [--world W] [--hud-bridge rosbridge\|foxglove] [--gpu dri\|nvidia\|none] [--input]`, `down/status/logs/shell/exec` |
| `scripts/test_wp.sh`, `scripts/tests/wp-01.sh` | non-interactive AC1–AC5 test, writes `handoffs/WP-01/logs/*` and `results.json` |
| `.dockerignore` | build context trimmed |

Changes made this round to the prior work: host port auto-fallback in `sim up` (host :9090 is Prometheus; the previous run failed to start for that reason), `/dev/input` is now opt-in via `--input` (read-only `js*` nodes only, no rw mount of `/dev/input`), stale PX4-tag rationale corrected, spike-2 wait made a poll, failsafe-param query fixed.

## Design notes
- **Namespace (REQ-ID-2):** `PX4_UXRCE_DDS_NS=uav_<N>` set for every instance, including instance 0 → topics are `/uav_1/fmu/{in,out}/*`; no bare `/fmu/*` (checked in AC3). Verified empirically.
- **PX4 tag — PROVISIONAL: `v1.16.2`**, `px4_msgs` `release/1.16`. Reason: the line validated end to end in this container. Upstream (`git ls-remote`, 2026-11-24) also has stable `v1.17.0` and `v1.18.0` and px4_msgs `release/1.17`, `release/1.18`; the earlier comment saying v1.17 had only rc tags was stale and is fixed. Moving up = edit `docker/versions.env` + re-run tests. WP-00 ADR-9 / doc 04 V1 decides. `[OPEN]`
- **XRCE agent `v2.4.3`**: tag exists upstream (`git ls-remote https://github.com/eProsima/Micro-XRCE-DDS-Agent.git`). Whether PX4 v1.16 docs recommend it is **unverified `[OPEN]`**: the Vane query returned only unrelated sources (Wikipedia/Beretta; log `logs/vane_xrce.log`), so it was not relied on.
- **HUD bridge (ADR-4 open):** both `rosbridge_suite` and `foxglove_bridge` installed. `--hud-bridge` selects one, both on container :9090 (host port auto-chosen if busy; `up` prints `http=… ws=…`). rosbridge websocket upgrade checked by the test; foxglove_bridge was started manually and advertised channels (checked by hand, not in the script).
- **Sim time (input to ADR-1):** the Gazebo server (`gz sim -s`, `--headless-rendering`) owns the clock. PX4 gz_bridge runs standalone (`PX4_GZ_STANDALONE=1`) in lockstep against that clock. `ros_gz_bridge` publishes Gazebo `/clock` → ROS `/clock` (seen in `ros2 topic list`). ROS nodes of later WPs must use `use_sim_time:=true`. `hover_check.py` uses wall time and has no `use_sim_time` handling. Lockstep behaviour under load was not measured. `[OPEN]`
- **PX4 failsafe params untouched.** Values read from the running instance (x500, SYS_AUTOSTART 4001), `logs/px4_failsafe_defaults.log`: NAV_DLL_ACT=2, COM_DL_LOSS_T=10, COM_RC_LOSS_T=0.5, NAV_RCL_ACT=2, COM_OBL_RC_ACT=0, COM_OF_LOSS_T=1.0, COM_LOW_BAT_ACT=3, COM_FAIL_ACT_T=5.0, COM_HLDL_LOSS_T=120, COM_POSCTL_NAVL=0, GF_ACTION=2, GF_MAX_HOR_DIST=0, GF_MAX_VER_DIST=0, MIS_TAKEOFF_ALT=2.5, COM_ARM_WO_GPS=1, SYS_FAILURE_EN=1. These are effective values for this airframe/tag, not source-verified defaults.
- **GCS heartbeat:** PX4 will not arm without a GCS link ("No connection to the ground control station"). Rather than changing `NAV_DLL_ACT` / COM params, a simulated MAVLink heartbeat is sent to the local GCS port. Note for WP-04: the real data-link-loss behaviour is masked while this runs.

## Deviations from brief
| Item | Deviation | REQ id | Reason |
|---|---|---|---|
| Hover altitude | hover is at ~2.4 m (PX4 default MIS_TAKEOFF_ALT 2.5), not a mission altitude | — | AC2 only requires stable hover; failsafe/takeoff params must stay default |
| Hover check | arm/takeoff goes straight to PX4 via XRCE, not through arbiter/safety_gate | AGENTS rule 3 | test helper only; those nodes do not exist before later WPs; no autonomy |

## Known gaps / risks
- **Gate (c) controller: SKIPPED, not tested for real.** The caller said an Xbox controller was at `/dev/input/js0`. During this run no `/dev/input/js*` existed on the host (only a keyboard-class event device); the earlier js0 node had disappeared. The test auto-SKIPs in that case and runs `jstest` in the container if a js node exists at run time. **Re-run with the controller plugged in.**
- Gate (a): a headless camera renders frames (`width: 320`, in `gate_a_gpu.log`), but the log has `libEGL warning: egl: failed to create dri2 screen` for the NVIDIA device (pci 10de:2d04). It may be on software (llvmpipe) rendering. I did not check which renderer was used. `--gpu nvidia` is untested.
- Second vehicle's XRCE topics appear ~60–90 s after `up` (instances start sequentially, 8 s apart, then DDS client creation). Spike only, informative.
- Hover check margin is tight (span ≈ 0.50 m threshold).
- AC1 uses a prior `scripts/sim build --no-cache` run (log `ac1_build.log`, EXIT 0 on this branch at the time of testing); the test script does not rebuild (~15+ min).

## Test instructions for the test runner
Run exactly, from repo root, in order (no sim containers may be left running; host :8080 must be free):
```bash
scripts/sim build --no-cache > handoffs/WP-01/logs/ac1_build.log 2>&1; echo "EXIT $?" >> handoffs/WP-01/logs/ac1_build.log
scripts/test_wp.sh WP-01
# optional, with controller attached:  ls /dev/input/js*  before the test, expect AC5c PASS instead of SKIPPED
# optional manual foxglove check:  scripts/sim up --hud-bridge foxglove ; scripts/sim exec "ros2 topic list | head" ; scripts/sim down
docker ps --filter name=drone-swarm-sim -q   # must print nothing
```
| AC # | How it is checked (script step / log file) | Expected evidence |
|---|---|---|
| AC1 | last line of `logs/ac1_build.log` is `EXIT 0` | PASS |
| AC2 | `hover_check.py /uav_1` → `logs/ac2_hover.log` | `HOVER_OK` |
| AC3 | `ros2 topic list` → `logs/ac3_topics.log` | `/uav_1/fmu/out/*` present, no `/fmu/*` |
| AC4 | `curl -i localhost:8080` → `logs/ac4_http.log` | `200 OK` |
| AC5a | headless camera world in a probe container → `logs/gate_a_gpu.log` | frame with `width: 320` |
| AC5b | host curl of :8080 + websocket upgrade on the printed ws port → `logs/gate_b_network.log` | HTTP 200 and `101` |
| AC5c | `jstest` on `/dev/input/js0` in the container → `logs/gate_c_controller.log` | PASS if a js node exists, else SKIPPED |
| SPIKE2 (info) | 2 drones → `logs/spike2_topics.log` | both `/uav_1`, `/uav_2` out topics |

Results of my run (`handoffs/WP-01/results.json`): AC1 PASS, AC2 PASS, AC3 PASS, AC4 PASS, AC5a PASS, AC5b PASS, AC5c SKIPPED, SPIKE2 INFO (both namespaces present).
