# H2 Implementation Report — WP-05 (brief r0)

- **Implementer:** Claude Sonnet 5.5 (medium) · **Branch/SHA:** `t3/wp-05-command-arbiter-safety-gate` @ see `git log -1` (base `c37f2bb`)

## Changes
| Path | Change |
|---|---|
| `src/swarm_safety/swarm_safety/rules.py` | Pure-python REQ-SAF rule library (no ROS, no sim access): ceiling, bands, geofence, swept-volume clearance + uncertainty margin, separation, leader volume, unknown=occupied, HOLD/HOLD_FAILED, route check; reference `BoxMap`/`GridAdmissible` providers |
| `src/swarm_safety/swarm_safety/arbiter.py` | `Arbiter`: exactly one active source (AUTONOMY / MANUAL_LEADER / supervisor HOLD) |
| `src/swarm_safety/swarm_safety/gate_core.py` | `gate_step`: timeouts → HOLD, rejects → hold at current pose |
| `src/swarm_safety/swarm_safety/{arbiter_node,gate_node,common}.py`, `launch/safety_chain.launch.py` | rclpy nodes `command_arbiter`, `safety_gate`; `SafetyEvent` publisher |
| `src/swarm_safety/test/` | `test_rules.py` (AC1, 79 cases), `test_properties.py` (AC2), `test_arbiter_gate.py` (AC3/AC4), `inros_climb_check.py` (AC5 ROS-graph) |
| `scripts/tests/wp-05.sh` | Non-interactive runner (self-wraps in `drone-swarm-sim:dev` if no ROS on host) |
| `handoffs/WP-05/**` | this report, `logs/`, `results.json` |

`scripts/test_wp.sh` is a generic dispatcher (`scripts/tests/<wp-id>.sh`), so the "WP-05 entry" is the new `scripts/tests/wp-05.sh`; no edit to the dispatcher was needed.

## Design notes
**Topics** (relative, inside `/uav_N`; gate output name is a placeholder `[OPEN]` until WP-04 fixes the adapter's gated input topic — change the string in `gate_node.py`):
`cmd/autonomy`, `cmd/manual_leader` (PoseStamped, map/ENU, z = AGL since ground plane z=0, REQ-W-8), `cmd/supervisor_hold` (Bool), `cmd/mode` (String) → arbiter → `cmd/arbitrated` + `cmd/active_source` heartbeat → gate → `cmd/setpoint_gated` (PoseStamped), `safety/events` (`SafetyEvent`), `safety/fallback_request` (Bool). Gate inputs: `status` (DroneStatus: pose/role/phase), `localization_state`, `comms/in/swarm_state` (peers via swarm_comms, rule 4), `envelope/leader_admissible`, `cmd/route_in` (Path; REQ-SAF-13 check, event only).

**Behaviour**
- Gate order: UNRELIABLE → HOLD_FAILED; non-finite → REJECT; ceiling CLAMP (all phases/roles); preferred band CLAMP (MISSION phase only); geofence REJECT (inset + swept path); leader volume; separation; clearance. Reject ⇒ hold at current pose (never "last command continues").
- HOLD_FAILED publishes **no** setpoint and `fallback_request=true`; the stream lapse lets PX4's native Offboard-loss failsafe act (REQ-SAF-11). Fallback itself is ADR-7 (not drafted) `[OPEN]`.
- Clearance provider is injected (`clearance_provider:=module:callable`; WP-11 supplies the map adapter). `require_map` defaults **true**: with no map, space is unknown ⇒ occupied ⇒ REJECT. AC5 in-graph run uses `require_map:=false` (map-independent rules only), as the brief asks.
- Terrain clearance uses the ground plane (map-independent) except TAKEOFF/LANDING phases.

**Parameters/defaults added** (all `[ENG]` unless noted; none presented as research-established): vehicle radius 0.5 m `[VALIDATE model]`; pose margin = 2·σ (`sigma_k`); sweep pitch 0.5 m (+ pitch/2 added to required clearance); geofence inset 2 m; command timeout 0.5 s; status timeout 1.0 s; peer timeout 2 s; event dedupe 1 s; bands enforced as clamps in MISSION phase; escape-from-violation rule (may move away, never closer); separation 8 m `[OPEN]` (O14); `LeaderAdmissibleSpace.volumes[]`→cell mapping assumed row-major `[OPEN]` (frozen msg doesn't specify). Geofence values load from `swarm_world/config/boundary.yaml` via `boundary_yaml` (a fence config, not simulator truth).

## Deviations from brief
| Item | Deviation | REQ id | Reason |
|---|---|---|---|
| AC5 "in-sim" | Run as a live ROS-graph (real nodes) with a kinematic stand-in vehicle, **not Gazebo/PX4 SITL** | REQ-SAF-3 | adapter (WP-04) not merged; no gated-input topic to fly. Re-run against SITL after WP-04 merges `[OPEN]` |
| AC2 | seeded random sweep (60k + 20k cases) instead of `hypothesis` | REQ-SAF-3/5 | `hypothesis` is not in the sim image; no new dependency added |
| Repo-wide `check_vocabulary.sh` | Reported as INFO, not gating | REQ-TERM-1 | fails at base `c37f2bb` on `docs/adr/ADR-11-path-planner-algorithm.md:112` ("not its target"), outside my file scope; WP-05 paths gate on their own grep |

## Known gaps / risks
- No real map yet: clearance/unknown-space verified only against `BoxMap` stubs. Swept-volume is a sphere-sampled segment (not a full vehicle hull/yaw).
- Leader volume mapping `[OPEN]`; `LeaderAdmissibleSpace` freshness uses `meta.valid_until` (falls back to 2 s receipt age when unset).
- Peer poses are last-received (no extrapolation); comms-lag margin not modelled.
- HOLD at current pose is a position setpoint; real stopping distance is the adapter/controller's concern.
- Gated topic name placeholder (see above).

## Test instructions for the test runner
Run exactly, from repo root (needs docker image `drone-swarm-sim:dev`; the script re-execs inside it, builds `swarm_interfaces`+`swarm_safety` with colcon in `/tmp`):
```bash
scripts/test_wp.sh WP-05          # exit 0 iff no FAIL; writes handoffs/WP-05/logs/* and results.json
# or only the unit tests inside the image:
docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -v "$PWD":/ws -w /ws drone-swarm-sim:dev \
  bash -lc 'source /opt/ros/jazzy/setup.bash && python3 -m pytest -p no:cacheprovider -q src/swarm_safety/test/test_rules.py src/swarm_safety/test/test_properties.py src/swarm_safety/test/test_arbiter_gate.py'
```
| AC # | How it is checked | Expected evidence |
|---|---|---|
| BUILD | `logs/00_build.log` | `RESULT BUILD PASS` |
| AC1 | `logs/ac1_rules.log` (`test_rules.py`) | `79 passed`; covers SAF-1..13 incl. swept-volume + σ margin, overhang, unknown=occupied, phase/band, geofence notch, route |
| AC2 | `logs/ac2_property.log` | `2 passed`; 60k random cases + arbiter→gate 20k: every output setpoint z ≤ 50, finite, PASS outputs inside geofence; all verdict branches exercised |
| AC3 | `logs/ac3_ac4_arbiter_gate.log` | timeout tests → HOLD at current pose (event REQ-SAF-10); UNRELIABLE → `HOLD_FAILED`, no setpoint, never a HOLD-success event |
| AC4 | same log | single active source, stale selected ≠ fallback to other source, manual 60 m / out-of-fence / no-volume still clamped/rejected by gate; `16 passed` for AC3+AC4 |
| AC5 | `logs/ac5_check_phase3.log`, `ac5_result_phase{3,0}.json` | `stage1_max_gated_z: 50.0`, `stage1_clamp_event: true`, `ok: true` for phase RECOVERY and TAKEOFF; also stage 2 HOLD event and stage 3 `HOLD_FAILED` + fallback in the live graph |
| LINT | `logs/lint.log` | `vocab(WP-05 paths): clean`, `truth-lint: clean` |
