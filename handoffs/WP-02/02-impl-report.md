# H2 Implementation Report — WP-02 (brief r1)

- **Implementer:** Claude Sonnet 5.5 (medium) · **Branch/SHA:** `t3/implement-wp-02` @ see `git log` (commit "feat(WP-02): swarm_interfaces v0.2")

## Changes
| Path | Change |
|---|---|
| `src/swarm_interfaces/{package.xml,CMakeLists.txt}` | New ament_cmake rosidl package (deps: builtin_interfaces, geometry_msgs, action_msgs) |
| `src/swarm_interfaces/msg/*.msg` (21), `srv/ObservationAction.srv`, `action/NavigateTo.action` | All doc 01 v0.2 §10 interfaces + helpers `LinkState`, `VolumeStatus` |
| `src/swarm_interfaces/test/test_interfaces.{py,cpp}` | AC2 import/compile; AC4 expected-set/field/enum test (fails on any mismatch, incl. removed v0.1 names) |
| `src/swarm_interfaces/README.md` | Field semantics, units, enums, MANUAL_LEADER ≠ PX4 Manual, NavigateTo owned by `swarm_planner` |
| `scripts/check_vocabulary.sh` | Scans `src/` + `docs/`; line-level allow-list (doc 01 exclusion table + terminology rule, template/checklist exclusion reminders, `target.options`, CMake `*_target` commands) |
| `scripts/tests/wp-02.sh` | Standalone build + test runner |

## Design notes
- Enums are `uint8` constants in the owning message with a group prefix (`CONTROL_`, `LL_`, `STATE_`, …). No separate `gps_state` enum: v0.2 replaces it with `LocalizationState` (r0 text superseded by r1).
- Helper types added: `LinkState` (per-peer link in `DroneStatus`), `VolumeStatus` (per-volume state/reason/ages in `LeaderAdmissibleSpace`).
- `ContingencyPlan` carries timers/ratios as fields (no defaults baked in; doc 01 defaults are `[OPEN]`).
- `OperatorRequest` payload is typed fields (`velocity`, `yaw_rate`, `climb_rate`, `drone_id`, `intent`) rather than opaque bytes. `OperatorRequest/Ack` and vote/lease messages have no `Meta` per the §10 table.
- Field names beyond the §10 "key fields" list (e.g. `rank_path_length_m`, `pose_sigma_m`, `size_x/size_y`, `ref_id`) are `[ENG]` choices.
- Vocabulary: the CMake commands `rosidl_get_typesupport_target`/`target_link_libraries` contain the word "target"; allow-listed as tooling identifiers.

## Deviations from brief
| Item | Deviation | REQ id | Reason |
|---|---|---|---|
| r0 "gps_state enum" | not created | REQ-LOC-2 | superseded by `LocalizationState` per r1 |
| r0 "link_state incl. RECOVERY_ESCORT_HOLD" | link-loss SM uses r1 `RECOVERED_ESCORT`; link state is `UP/SUSPECT/LOST` | REQ-LL-6, §9.1 | r1 enum list |

No interface changes outside doc 01 v0.2 §10.

## Known gaps / risks
- **Vane (AGENTS.md rule 7):** 4 queries on rosidl/ROS 2 interface conventions returned no usable sources (irrelevant results or none; two earlier queries hit the old timeout). Facts about rosidl conventions are therefore **[OPEN] / unverified via Vane**; they were verified empirically by a successful `colcon build`/`test` on `ros:jazzy-ros-base`. A cited URL (docs.ros.org Jazzy "Creating custom interfaces") should be checked by the reviewer.
- `colcon test` only builds `src/swarm_interfaces` (`--base-paths`), as no other packages exist yet.
- Tests install `python3-colcon-common-extensions` and `ros-jazzy-ament-cmake-pytest` via apt in the stock image; the WP-01 image may already include them.
- No `.gitignore` (out of scope); the test script builds under `/tmp/wp02_ws` to avoid polluting the repo. Do not run `colcon` from repo root as root (creates root-owned `log/`).

## Test instructions for the test runner
Run exactly, from repo root, in order:
```bash
docker run --rm -v "$PWD":/ws:ro -w /ws ros:jazzy-ros-base bash -c 'apt-get update -qq; apt-get install -y -qq python3-colcon-common-extensions ros-jazzy-ament-cmake-pytest; bash scripts/tests/wp-02.sh'
bash scripts/check_vocabulary.sh
```
| AC # | How it is checked (script step / log file) | Expected evidence |
|---|---|---|
| AC1 | `colcon build` + `colcon test` + `test-result` in wp-02.sh | "2 tests, 0 errors, 0 failures" |
| AC2 | pytest imports + `test_interfaces_cpp` + explicit py/C++ steps | "py import ok", "cpp ok" |
| AC3 | `scripts/check_vocabulary.sh` (first step) | "vocabulary check OK"; a planted forbidden word makes it exit 1 (verified) |
| AC4 | `test_interfaces.py` (expected names/fields/constants; removed v0.1 names absent) | 4 passed; deleting `ACTION_HOLD_FAILED` makes it fail (verified) |
