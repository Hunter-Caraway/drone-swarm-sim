# H2 Implementation Report — WP-02a (amend-1, brief r0)

- **Implementer:** Claude Sonnet 5.5 · **Branch:** `t3/wp-02a-control-chain-interfaces` (base `ee6b592`) · **SHA:** see `git log` (the commit that adds this file)

## Changes
| Path | Change |
|---|---|
| `src/swarm_interfaces/msg/Setpoint.msg` | new, verbatim from brief |
| `src/swarm_interfaces/msg/VehicleCommand.msg` | new, verbatim from brief |
| `src/swarm_interfaces/msg/VehicleCommandAck.msg` | new, verbatim from brief |
| `src/swarm_interfaces/CMakeLists.txt` | 3 msgs appended to `MSGS` (end of list; nothing reordered) |
| `src/swarm_interfaces/test/test_interfaces.py` | 3 entries added to `EXPECTED` (fields + constants); new `test_control_chain_amend1_exact_constant_sets` |
| `src/swarm_interfaces/README.md` | 3 rows in Interfaces table |
| `docs/01-architecture-requirements.md` | 3 rows in §10 table |
| `handoffs/WP-02/02-impl-report.amend-1.md` | this report |

## Design notes
- `geometry_msgs` was already a dependency in `package.xml` and in `find_package` / `DEPENDENCIES` in CMakeLists, so no wiring change was needed.
- No new defaults/thresholds introduced (no `[ENG]`/`[OPEN]` tags needed). Field comments copied from the brief.

## Deviations from brief
none. (`scripts/tests/wp-02.sh` unchanged; it already covers the new messages via the extended pytest.)

## Known gaps / risks
- `test_interfaces.cpp` not extended (outside the brief's file scope); C++ generation verified by header presence (below).

## Test instructions for the test runner
```bash
docker run --rm -v "$PWD":/ws:ro -w /ws ros:jazzy-ros-base bash -c 'apt-get update -qq; apt-get install -y -qq python3-colcon-common-extensions ros-jazzy-ament-cmake-pytest; bash scripts/tests/wp-02.sh'
bash scripts/check_vocabulary.sh
git diff ee6b592 -- . ':!handoffs' | grep '^-' | grep -v '^---'   # expect no output
```
| AC # | How checked | Evidence (observed) |
|---|---|---|
| AC1 | wp-02.sh colcon build + test | pytest 5 passed; ctest 2/2 passed; "WP-02 ALL OK". Install contains `setpoint.hpp`, `vehicle_command.hpp`, `vehicle_command_ack.hpp` and Python `_setpoint.py`, `_vehicle_command.py`, `_vehicle_command_ack.py` |
| AC2 | `EXPECTED` + exact-constant test; negative check: deleted installed `VehicleCommandAck.msg`, reran pytest | `test_interface_set_matches_v02` FAILED (1 failed, 4 passed) as required |
| AC3 | diff of removed lines; `check_vocabulary.sh` | no removed lines (30 insertions in existing files, 0 deletions); "vocabulary check OK" |
| AC4 | grep doc 01 §10 and README | 3 new rows in each |
