# Agent guide — drone-swarm-sim

A **proof/portfolio project**: a drone swarm autonomously explores a simulated building in Gazebo
Harmonic (ROS 2 Jazzy), with frontier-based exploration and **D\* Lite** planning, shown as a live
2-D map in a browser. Not a product — the goal is to demonstrate a working swarm algorithm in sim.

(The earlier PX4 + safety-product prototype was retired; it lives in tag `v0-safety-prototype` /
branch `archive/safety-prototype`. Ignore it unless asked.)

## Read first
`README.md` (quick start + architecture). Then the package you're touching under `src/`.

## Run it
```bash
scripts/sim build      # ROS 2 Jazzy + Gazebo Harmonic + ros_gz image (no PX4)
scripts/sim up         # 8 drones, apartment world, D* Lite, live viewer at :8088
scripts/sim down
```

## Layout
- `src/swarm_world` — Gazebo worlds (`apartment` [default], `building`, `arena`), the `search_drone`
  model template, `launch/swarm.launch.py`, `tools/gen_apartment.py` / `tools/gen_building.py`
  (regenerate the world SDFs; gen_apartment runs a flood-fill connectivity check).
- `src/swarm_search` — `mapping_node` (occupancy grid), `explore_node` (frontier + room-aware
  assignment + control), `dstar_lite` (planner), `web_viewer` (browser 2-D map), and SLAM mode
  (`odom_sim_node` drifting odometry + `slam_node` correlative scan matching).
- `src/swarm_interfaces` — legacy messages, not used by the current pipeline.
- `scripts/sim` — the only entry point (build / up / down / logs / shell / exec).

## Things worth knowing
- **Wayland-only host (Hyprland):** RViz and the Gazebo GUI can't open (X11/GLX, no auth). The viewer
  is a browser canvas page; `scripts/sim up` opens it in a dedicated software-rendered Chromium.
  `hyprctl dispatch` is unreliable on this build (lua IPC), so window auto-placement is best-effort.
- **GPU:** Gazebo's GPU lidar needs the AMD card (card0/renderD129); the NVIDIA card has no
  in-container driver. `scripts/sim` auto-selects AMD; `SIM_SOFTWARE_GL=1` forces llvmpipe.
- **Drones have no collision** (kinematic point robots — collision + velocity control ejected them).
  Walls are respected by the planner, not physics: D\* avoids occupied cells and penalises unknown
  cells (`unknown_cost`), plus lidar repulsion.
- **Mapping is bounded** to the building footprint (cells outside = permanent wall → no exterior
  frontiers; coverage is interior-only). Confirmed walls are locked against erosion, world walls are
  >= 1 grid cell thick, and mapping **waits for every drone's pose** before integrating (else a drone
  gets painted as a wall at startup). Teammate lidar returns are masked.
- **Assignment is room-aware** (`explore_node`): segment free-space into rooms (erode + label) and
  penalise a frontier whose room another drone already claimed → one drone per room when possible.
- **Pose source:** by default `mapping_node` uses ground-truth pose (deterministic exploration demo).
  `scripts/sim up --slam` switches to real SLAM: `odom_sim_node` makes drifting odometry (the only
  thing that reads truth), and `slam_node` estimates each drone's pose by correlative scan matching on
  a per-drone fine (0.15 m) likelihood field, publishing the estimated `/<d>/pose`. Ground truth is
  bridged to `/<d>/pose_true` for evaluation only. Per-drone (not shared) fine maps are essential —
  a shared fine map couples drones and destabilises localization.
- Occupancy grid frame is `map`, ENU metres; drones never yaw (scan angle == world angle).

## Verify external facts
Confirm ROS 2 / Gazebo / ros_gz params, topics and message types against primary sources (docs, or
by running them in the container) before relying on them; tag anything unverified `[OPEN]`.
