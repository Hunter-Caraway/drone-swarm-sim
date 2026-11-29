# drone-swarm-sim — multi-robot frontier search in Gazebo

A proof/portfolio project: a swarm of drones autonomously explores a simulated **apartment building**
in **Gazebo Harmonic** (one entrance, central corridor, 8 units, 2 stairwell cores), building a shared
2-D occupancy map with **frontier-based exploration**, **dispersion-weighted multi-robot coordination**
and **D\* Lite** path planning. Exploration is bounded to the building footprint, the drones have real
collision bodies (no flying through walls), and the revealed map is shown live in a browser.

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
scripts/sim up --drones 4                     # fewer drones
scripts/sim up --world building               # the 3x3-room building, or --world arena (open)
scripts/sim up --no-browser                   # just run; open http://localhost:8088/ yourself
scripts/sim logs -f                           # follow logs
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

- **Drones** (`swarm_world/models/search_drone`): hover-bots moved by Gazebo's VelocityControl (no
  flight controller), each with a 2-D GPU lidar and a **collision body** so they cannot pass through
  walls; the potential-field controller normally keeps them clear and collision is the backstop.
- **Mapping** (`swarm_search/mapping_node.py`): log-odds occupancy grid from all lidars, **bounded to
  the building footprint** (cells outside are permanent wall, so no exterior frontiers). Confirmed
  walls are locked against erosion; lidar beams that hit a teammate are ignored.
- **Search** (`swarm_search/explore_node.py`): frontier cells (known-free next to unknown) are
  clustered into goals; the revealed free-space is **segmented into rooms** (erode to pinch doorways,
  then label). Each drone is assigned a goal by a **room-aware, dispersion-weighted rule** — reward
  big frontiers (information gain), subtract travel cost, penalise a target near one another drone
  already claimed, and add a **room penalty** when a target's room is already claimed, with hysteresis.
  This gives one-drone-per-room (a drone enters a room, the next drone takes the next — the exploration
  "chains" down the building) while keeping every drone productive when drones outnumber rooms. Each
  drone plans to its goal with **D\* Lite** (`swarm_search/dstar_lite.py`),
  repaired incrementally as the map is revealed; a potential field (goal attraction + lidar repulsion
  + inter-drone separation) drives it.
- **Viewer** (`swarm_search/web_viewer.py`): a dependency-free HTTP server + canvas page.

## Packages

| Package | What |
|---|---|
| `swarm_world` | Gazebo worlds (`apartment`, `building`, `arena`), drone model, launch, `tools/gen_apartment.py` (connectivity-checked) |
| `swarm_search` | mapping, frontier exploration, D\* Lite, web viewer |
| `swarm_interfaces` | (legacy messages; not used by the current pipeline) |

## Notes / environment

- **This host is Wayland-only (Hyprland).** RViz and the Gazebo GUI need X11/GLX, which has no usable
  auth here, so the visualization is a browser 2-D map (not RViz). The simulation still runs in Gazebo.
- **GPU:** `scripts/sim` auto-selects the AMD card for Gazebo's lidar rendering (the NVIDIA card has
  no in-container driver). `SIM_SOFTWARE_GL=1` forces software rendering.
- The earlier PX4/safety-product prototype is preserved in git tag `v0-safety-prototype` and branch
  `archive/safety-prototype`.
