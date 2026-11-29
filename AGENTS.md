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
scripts/sim up         # 8 drones, building world, D* Lite, live viewer at :8088
scripts/sim down
```

## Layout
- `src/swarm_world` — Gazebo worlds (`building`, `arena`), the `search_drone` model template,
  `launch/swarm.launch.py`, `tools/gen_building.py` (regenerates `worlds/building.sdf`).
- `src/swarm_search` — `mapping_node` (occupancy grid), `explore_node` (frontier + assignment +
  control), `dstar_lite` (planner), `web_viewer` (browser 2-D map).
- `src/swarm_interfaces` — legacy messages, not used by the current pipeline.
- `scripts/sim` — the only entry point (build / up / down / logs / shell / exec).

## Things worth knowing
- **Wayland-only host (Hyprland):** RViz and the Gazebo GUI can't open (X11/GLX, no auth). The viewer
  is a browser canvas page; `scripts/sim up` opens it in a dedicated software-rendered Chromium.
  `hyprctl dispatch` is unreliable on this build (lua IPC), so window auto-placement is best-effort.
- **GPU:** Gazebo's GPU lidar needs the AMD card (card0/renderD129); the NVIDIA card has no
  in-container driver. `scripts/sim` auto-selects AMD; `SIM_SOFTWARE_GL=1` forces llvmpipe.
- **Drones have no collision** (kinematic point robots); never map teammates (mapper masks lidar
  beams that end on another drone), and don't let thin walls erode — confirmed walls are locked and
  world walls are >= 1 grid cell thick.
- **No simulator-truth rule is dropped** for this proof project: the mapper uses ground-truth pose
  directly (the focus is the search algorithm, not localization/SLAM).
- Occupancy grid frame is `map`, ENU metres; drones never yaw (scan angle == world angle).

## Verify external facts
Confirm ROS 2 / Gazebo / ros_gz params, topics and message types against primary sources (docs, or
by running them in the container) before relying on them; tag anything unverified `[OPEN]`.
