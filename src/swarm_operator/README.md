# swarm_operator — operator command gateway (WP-10)

`/operator/request` (OperatorRequest) → `operator_gateway` → leader only: `cmd/mode`, `cmd/supervisor_hold`, `cmd/manual_velocity`
→ `velocity_shaper` → `cmd/manual_leader` → `command_arbiter` → `safety_gate` → `swarm_px4_adapter` → PX4.
Acks on `/operator/ack`. Nothing here talks to PX4. Sim only.

## Run (inside the sim container, swarm up, workspace built)
```bash
ros2 launch swarm_operator p0_manual.launch.py use_sim_time:=true require_map:=false \
  boundary_yaml:=/opt/swarm_repo/src/swarm_world/config/boundary.yaml enforce_leader_admissible:=false
```
`enforce_leader_admissible:=false` is a PROTOTYPE relaxation of REQ-SAF-7 [ENG]. With the default (`true`) the gate rejects all
horizontal leader motion, because nothing publishes a leader-admissible volume yet.

## Drive without a controller
```bash
T="/operator/request swarm_interfaces/msg/OperatorRequest"
ros2 topic pub -1 $T "{seq: 1, type: 0}"                                  # toggle AUTONOMY <-> MANUAL_LEADER
ros2 topic pub -r 10 $T "{seq: 2, type: 1, velocity: {x: 2.0}}"           # deadman: moves while this runs; Ctrl-C = release
ros2 topic pub -r 10 $T "{seq: 3, type: 1, yaw_rate: 0.5}"                # +yaw = left; climb_rate, velocity.y (left) likewise
ros2 topic pub -1 $T "{seq: 4, type: 2}"                                  # HOLD (latched until a fresh press or a toggle)
```
Limits [ENG]: 3 m/s horizontal, 1.5 m/s climb, 1 rad/s yaw; over-limit requests are rejected. The vehicle must be airborne
(directed takeoff via `adapter/command`; takeoff is not an operator request type).

## Gamepad
Started only if `/dev/input/js*` exists (`scripts/sim up --swarm --input`): `joy/game_controller_node` + `gamepad_mapper`.
LB+RB 3 s = toggle; hold LB = move (left stick horizontal, right X yaw, right Y climb) [OPEN]; release = HOLD.
Not yet exercised on a physical controller.
