# swarm_bringup (WP-04)
`config/vehicles.yaml` (repo root) is the single source of vehicle identity. `scripts/sim up --swarm [--manifest PATH]` mounts the repo read-only
in the container, colcon-builds this workspace into /work/ws, and runs `launch/swarm_sim.launch.py`:
Gazebo server (WP-03 world) -> /clock bridge (sim clock) -> XRCE agent -> one PX4 SITL instance per vehicle (spawned by PX4 standalone mode as
`<model>_<instance>` at the manifest pose, `PX4_UXRCE_DDS_NS=uav_N`) -> stand-in GCS heartbeat -> one `swarm_px4_adapter` per vehicle in `/uav_N`.
PX4 px4_rootfs is wiped at start, so native failsafe params are the airframe defaults except the configured `COM_OBL_RC_ACT=5` (Offboard loss -> Hold, ADR-7; set via `PX4_PARAM_` env in `swarm_sim.launch.py`) (REQ-SAF-11).
