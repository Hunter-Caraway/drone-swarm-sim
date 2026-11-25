# swarm_agent (WP-P1, PROTOTYPE, sim only)

Per-vehicle supervisor and a deterministic open-space patrol. Not exploration, not mapping, no sensors, no obstacle avoidance.
Simulation results are not real-world flight validation.

## Run (host)
```bash
scripts/sim build                       # once
scripts/sim up --swarm
scripts/sim exec 'python3 /opt/swarm_repo/scripts/tests/swarm_wait.py --swarm /opt/swarm_repo/config/vehicles.yaml --timeout 300'
scripts/sim exec 'cd /work/ws && colcon build --packages-select swarm_safety swarm_operator swarm_agent'
scripts/sim exec 'ros2 launch swarm_agent p0_demo.launch.py'
```
Land one vehicle: publish `swarm_interfaces/VehicleCommand` (`command: 3`, `vehicle_id: uav_N`) on `/uav_N/agent/command`.
Manual takeover: `/operator/request` (see `swarm_operator`). The patrol pauses in MANUAL_LEADER and rejoins on AUTONOMY.

## Nodes (per vehicle, in /uav_N)
| node | does |
|---|---|
| `agent` | arm, takeoff, mission phase, patrol setpoints on `cmd/autonomy`; land on request |
| `phase_relay` | adapter `status` + mission phase -> `agent/status` (the gate's pose input in this launch) |

Setpoint path: agent -> command_arbiter -> safety_gate -> swarm_px4_adapter -> PX4.

## Launches
`p0_patrol.launch.py` keeps the gate's safe defaults (patrol setpoints are rejected: there is no map). `p0_demo.launch.py` switches off
`require_map` (D-P0-7) and `enforce_leader_admissible` (D-P0-6); see its docstring for what that removes.
