# drone-swarm-sim — multi-robot frontier search in Gazebo

A proof/portfolio project: a swarm of simple drones autonomously explores a simulated building in
**Gazebo Harmonic**, building a shared 2-D occupancy map with **frontier-based exploration** and
**D\* Lite** path planning. The revealed map is shown live in a browser.

![swarm search demo](docs/img/swarm-demo.gif)

*8 drones revealing a building with D\* Lite paths (live 2-D viewer).*

## Quick start

```bash
scripts/sim build        # one-time: builds the ROS 2 Jazzy + Gazebo Harmonic image (no PX4)
scripts/sim up           # 8 drones, building world, D* Lite; opens the live 2-D map viewer
scripts/sim down         # stop
```

`scripts/sim up` runs Gazebo headless and serves the live map at <http://localhost:8088/>; it opens
that in a browser automatically. Options:

```bash
scripts/sim up --drones 4 --world arena      # fewer drones / the simpler open arena
scripts/sim up --no-browser                  # just run; open http://localhost:8088/ yourself
scripts/sim logs -f                          # follow logs
```

The viewer shows the occupancy grid filling in (grey = unknown, white = free, black = wall), each
drone (numbered, coloured), the cyan frontier boundary, cluster goals, and each drone's D\* path.
Coverage climbs to "area explored" once no frontiers remain.

## How it works

```
Gazebo (building world, N kinematic lidar drones)
  └─ /uav_i/scan (2-D lidar)  +  /uav_i/pose (ground truth)
      └─ mapping_node ── shared /map (occupancy grid, teammates masked out)
          └─ explore_node ── frontier detection → assignment → D* Lite path → potential-field control
              └─ /uav_i/cmd_vel  ─────────────────────────────────────────────┐
                                                                               ▼
                                                                   back to Gazebo (VelocityControl)
  web_viewer ── /map + /swarm/state → http://localhost:8088/ (browser 2-D map)
```

- **Drones** (`swarm_world/models/search_drone`): kinematic hover-bots moved directly by Gazebo's
  VelocityControl (no flight controller), each with a 2-D GPU lidar. No collision — a point robot;
  obstacle avoidance is done in software.
- **Mapping** (`swarm_search/mapping_node.py`): log-odds occupancy grid from all lidars. Confirmed
  walls are locked so grazing beams can't erode them; beams that hit a teammate are ignored.
- **Search** (`swarm_search/explore_node.py`): frontier cells (known-free next to unknown) are
  clustered; goals are assigned greedily so drones spread out; each drone plans to its goal with
  **D\* Lite** (`swarm_search/dstar_lite.py`), which repairs the path incrementally as the map is
  revealed; a potential field (goal attraction + lidar repulsion + inter-drone separation) drives it.
- **Viewer** (`swarm_search/web_viewer.py`): a dependency-free HTTP server + canvas page.

## Packages

| Package | What |
|---|---|
| `swarm_world` | Gazebo worlds (`building`, `arena`), drone model, launch, `tools/gen_building.py` |
| `swarm_search` | mapping, frontier exploration, D\* Lite, web viewer |
| `swarm_interfaces` | (legacy messages; not used by the current pipeline) |

## Notes / environment

- **This host is Wayland-only (Hyprland).** RViz and the Gazebo GUI need X11/GLX, which has no usable
  auth here, so the visualization is a browser 2-D map (not RViz). The simulation still runs in Gazebo.
- **GPU:** `scripts/sim` auto-selects the AMD card for Gazebo's lidar rendering (the NVIDIA card has
  no in-container driver). `SIM_SOFTWARE_GL=1` forces software rendering.
- The earlier PX4/safety-product prototype is preserved in git tag `v0-safety-prototype` and branch
  `archive/safety-prototype`.
