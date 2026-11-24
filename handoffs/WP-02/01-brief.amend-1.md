# H1 Amendment Brief — WP-02a: control-chain interfaces (amends frozen `swarm_interfaces`)

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/02a-control-interfaces` (worktree) · **Base:** `b8326e4` (master)
- **Revision:** r0 · **Why:** WP-04 found the frozen interface has no typed message for the control chain's setpoint or the adapter's command/ack (it used JSON-in-`std_msgs/String` as a stopgap). Hard rule 5 permits amending `swarm_interfaces` via this brief. This re-opens the package, adds the messages, and re-freezes on merge.

## Goal
Add three typed messages to `swarm_interfaces` for the safety-critical control chain (command_arbiter → safety_gate → swarm_px4_adapter → PX4), register them in doc 01 §10, and extend the interface test. Do NOT change any existing message. After this merges, WP-04 and WP-05 drop their stopgaps and use these types.

## New messages (create exactly these; reuse the existing `Meta.msg`)
```
# msg/Setpoint.msg  — gated flight setpoint (arbiter→gate→adapter). Frame in meta.frame_id (ENU 'map' for now).
Meta meta
uint8 TYPE_POSITION=0
uint8 TYPE_VELOCITY=1
uint8 type
geometry_msgs/Point position          # ENU, meters (used when type=POSITION)
float32 yaw                           # rad, ENU; NaN = unset
geometry_msgs/Vector3 velocity        # m/s, heading-relative body (used when type=VELOCITY)
float32 yaw_rate                      # rad/s; NaN = unset
float32 max_speed_mps                 # 0 = unset
```
```
# msg/VehicleCommand.msg — directed discrete command (arbiter/supervisor→adapter)
Meta meta
string vehicle_id                     # must match the addressed /uav_N; adapter rejects a mismatch (REQ-ID-4)
uint8 CMD_ARM=0
uint8 CMD_DISARM=1
uint8 CMD_TAKEOFF=2
uint8 CMD_LAND=3
uint8 CMD_HOLD=4
uint8 command
string command_id                     # opaque correlation id echoed in the ack
float32 altitude_m                    # for TAKEOFF; 0/NaN otherwise
```
```
# msg/VehicleCommandAck.msg — adapter→caller progress/result
Meta meta
string vehicle_id
uint8 command                         # mirrors VehicleCommand.command
string command_id
uint8 STAGE_RECEIVED=0
uint8 STAGE_REJECTED=1
uint8 STAGE_PX4_ACK=2
uint8 STAGE_COMPLETED=3
uint8 STAGE_FAILED=4
uint8 stage
string detail                         # free text, e.g. "wrong_vehicle", "busy_with=takeoff"
```

## Requirements / constraints
- `geometry_msgs` dependency: add to `package.xml` and `CMakeLists.txt` (`rosidl_generate_interfaces` deps) if not present.
- Do NOT modify or reorder any existing message/enum. Only add the three files + build wiring + the doc/test registration.
- Keep the vocabulary rule (no target/engage/eliminate/neutralize). Standard field names are fine.

## File scope
- Create/modify: `src/swarm_interfaces/msg/Setpoint.msg`, `VehicleCommand.msg`, `VehicleCommandAck.msg`; `src/swarm_interfaces/CMakeLists.txt`, `package.xml`; `src/swarm_interfaces/test/test_interfaces.py` (add the 3 names + their constants/fields to the expected set; the test must fail if any is missing); `src/swarm_interfaces/README.md`; the §10 table in `docs/01-architecture-requirements.md` (add 3 rows); `handoffs/WP-02/**` (amendment impl report).
- Read-only: everything else.

## Acceptance criteria
1. AC1 `colcon build` + `colcon test` pass for `swarm_interfaces`; the 3 messages generate in Python and C++.
2. AC2 the interface test enumerates the 3 new messages with their fields + constants and fails if any is missing or renamed (extend the existing v0.2 §10 conformance test).
3. AC3 no existing message changed (diff shows only additions); vocabulary check clean.
4. AC4 doc 01 §10 has the 3 new rows; README updated.

## Test command skeleton (reuse the WP-02 runner pattern)
```bash
docker run --rm -v "$PWD":/ws:ro -w /ws ros:jazzy-ros-base bash -c 'apt-get update -qq; apt-get install -y -qq python3-colcon-common-extensions ros-jazzy-ament-cmake-pytest; bash scripts/tests/wp-02.sh'
bash scripts/check_vocabulary.sh
```
(Extend `scripts/tests/wp-02.sh` only if needed to cover the new messages.)

## Exclusions
EXC-1..4. REQ-TERM-1 vocabulary.

## Deliverables
Code + updated tests + `handoffs/WP-02/02-impl-report.amend-1.md` with exact test commands. Commit on the branch; do not merge.
