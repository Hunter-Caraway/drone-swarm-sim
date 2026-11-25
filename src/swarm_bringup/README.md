# swarm_bringup (WP-04)
`config/vehicles.yaml` (repo root) is the single source of vehicle identity. `scripts/sim up --swarm [--manifest PATH]` mounts the repo read-only
in the container, colcon-builds this workspace into /work/ws, and runs `launch/swarm_sim.launch.py`:
Gazebo server (WP-03 world) -> /clock bridge (sim clock) -> XRCE agent -> one PX4 SITL instance per vehicle (spawned by PX4 standalone mode as
`<model>_<instance>` at the manifest pose, `PX4_UXRCE_DDS_NS=uav_N`) -> stand-in GCS heartbeat -> one `swarm_px4_adapter` per vehicle in `/uav_N`.
PX4 px4_rootfs is wiped at start, so native failsafe params are the airframe defaults except the configured `COM_OBL_RC_ACT=5` (Offboard loss -> Hold, ADR-7; set via `PX4_PARAM_` env in `swarm_sim.launch.py`) (REQ-SAF-11).

## Sim infrastructure (WP-23)
- **DDS transport:** `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` for every process in sim/test containers (set by `scripts/sim up`, baked into the
  image, and passed to throwaway test containers by `scripts/tests/lib_wait.sh`). No Fast DDS shared memory, so a killed node leaves nothing
  in `/dev/shm`. PX4 <-> XRCE agent (`udp4 :8888`) is unchanged. `SIM_DDS_TRANSPORTS=DEFAULT scripts/sim up ...` restores the default.
- **Battery stall detector:** `swarm_bringup.battery_stall_detector` runs in both bringup paths. It logs every stall and recovery to
  `/work/logs/battery_detector.log` and `/work/logs/battery_stall_events.jsonl` (and container stdout). Recovery: restart the
  `battery_simulator` module; if that fails, restart that vehicle's PX4 (a run that needed this is not clean).
- **Waits:** `scripts/tests/lib_wait.sh` (host) and `scripts/tests/swarm_wait.py` (inside a container) replace fixed sleeps.
- **Smoke:** `scripts/test_wp.sh WP-23` (see `scripts/tests/wp-23.sh`).
