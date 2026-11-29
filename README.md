# Drone Swarm Concept Check

A swarm of 8 drones autonomously searches a simulated apartment building in **Gazebo Harmonic**
(ROS 2 Jazzy), with no map given up front. Each drone carries a 2-D lidar; together they build one
shared occupancy map with **frontier-based exploration**, coordinate so they don't re-cover ground
(**room-aware assignment**), and plan their way through corridors and doorways with **D\* Lite**. The
revealed map is shown live in a browser. On a 46 × 34 m, 8-unit floor the swarm maps the whole
interior in about **20–30 s** with no two drones wasting time in the same room.

This is a concept check, not a flight-dynamics simulator: the drones are kinematic (direct velocity
control, no autopilot) and the mapper uses ground-truth pose, so the focus is the swarm *algorithm* —
exploration, multi-robot coordination, and planning — running in a real Gazebo world.

![swarm search demo](docs/img/swarm-demo.gif)

*8 drones revealing the apartment; coloured lines are each drone's current D\* path, cyan is the
known/unknown frontier.*

## What it does

- **Explores with no prior map.** A shared log-odds occupancy grid is built from all 8 lidars
  (grey = unknown, white = free, black = wall). Drones drive to *frontiers* — known-free cells next to
  unknown space — until none remain and the floor reads "area explored".
- **Coordinates to avoid redundancy.** Assignment scores each (drone, frontier) by
  `travel_cost − information_gain + dispersion + room_penalty`. The revealed space is segmented into
  rooms (erode to pinch doorways, then connected-component label), and a drone is penalised for
  targeting a room another drone already claimed. The result is **one drone per room** — a drone takes
  a room, the next drone takes the next, the search *chains* down the building — while still keeping
  every drone busy when drones outnumber open rooms.
- **Plans around walls with D\* Lite.** Each drone runs its own incremental D\* Lite search to its goal,
  repaired cheaply as the map is revealed and as the drone moves (no full replan per tick). Entering
  an *unknown* cell carries extra cost, so paths prefer known corridors and doorways over shortcutting
  through unmapped walls.
- **Stays inside the building.** Exploration is bounded to the building footprint — everything outside
  is treated as permanent wall — so drones never chase "unknown" space outside the walls, and coverage
  is measured over the interior (reaches a true 100 %).
- **Shows it live.** A dependency-free web viewer serves a top-down 2-D map at `localhost:8088`: the
  grid filling in, each numbered drone, its D\* path, the frontier boundary, and coverage.

Measured on the default run (8 drones, apartment world): 100 % interior coverage in ~20–30 s, every
room entered through a doorway (no tunnelling), and peak "clumping" of ~3 drones (vs 5–6 for a naive
nearest-frontier rule).

## Quick start

Needs Docker and a browser. First build is slow (pulls ROS 2 Jazzy + Gazebo Harmonic); there is no
PX4 or autopilot to compile.

```bash
scripts/sim build        # one-time: build the ROS 2 Jazzy + Gazebo Harmonic image
scripts/sim up           # 8 drones, apartment world; opens the live map at localhost:8088
scripts/sim down         # stop
```

```bash
scripts/sim up --drones 4                 # fewer drones
scripts/sim up --world building           # a 3x3-room building, or --world arena (open space)
scripts/sim up --no-browser               # run headless; open http://localhost:8088/ yourself
scripts/sim logs -f                       # follow logs
```

Gazebo itself runs headless (the simulation, physics and lidars are real); the visualization is the
browser map rather than RViz, which keeps it portable. `SIM_SOFTWARE_GL=1` forces software rendering
if the container can't reach a usable GPU for the lidar sensors.

## How it works

```
Gazebo (apartment world, 8 kinematic lidar drones)
  │   /uav_i/scan (2-D lidar)   /uav_i/pose (ground truth)
  ▼
mapping_node ──► shared /map (log-odds occupancy grid, bounded to the footprint, teammates masked)
  │
  ▼
explore_node ──► frontiers → room segmentation → room-aware assignment → D* Lite path → potential field
  │   /uav_i/cmd_vel
  ▼
Gazebo (VelocityControl moves each drone)          web_viewer ──► localhost:8088 (live 2-D map)
```

| Component | File | What it does |
|---|---|---|
| Drones | `swarm_world/models/search_drone/model.sdf.in` | Kinematic hover-bots (Gazebo VelocityControl, no autopilot), each with a 2-D GPU lidar. No collision body — a point robot; wall avoidance is done in software (D\* avoids occupied cells and is penalised for routing through unknown space; a lidar potential field adds short-range repulsion). |
| Mapping | `swarm_search/mapping_node.py` | Log-odds occupancy grid from all lidars, bounded to the footprint. Confirmed walls are locked so grazing beams can't erode them; beams ending on a teammate are ignored (and mapping waits for every drone's pose first, so a drone is never painted as a wall). |
| Exploration + coordination | `swarm_search/explore_node.py` | Frontier detection and clustering, room segmentation, room-aware dispersion assignment, and a potential-field controller (goal attraction + lidar repulsion + inter-drone separation). |
| Planner | `swarm_search/dstar_lite.py` | Incremental D\* Lite (Koenig & Likhachev) on the occupancy grid, with an unknown-cell cost penalty. Unit-tested. |
| Viewer | `swarm_search/web_viewer.py` | Dependency-free HTTP server + canvas page; the 2-D map. |
| Worlds | `swarm_world/tools/gen_apartment.py` | Generates the apartment SDF with a flood-fill **connectivity check** — it refuses to emit a world where any room is unreachable. |

Coordination design follows the multi-robot literature: segmentation-based assignment (Burgard &
Moors; Wurm et al.) sends robots to distinct regions, and frontiers are scored by travel cost minus
expected information gain with hysteresis to avoid target flip-flopping.

## Tests

```bash
scripts/sim up --no-browser                                  # (or any running container)
scripts/sim exec 'PYTHONPATH=/ws/src/swarm_search:$PYTHONPATH python3 -m pytest /ws/src/swarm_search/test/ -q'
```

13 tests cover D\* Lite (routing around walls, incremental repair on map change, unreachable goals)
and the frontier/clustering helpers.

## Scope and caveats

- **Kinematic, not aerodynamic.** Drones are moved by direct velocity control at a fixed altitude;
  there is no flight controller, no 3-D dynamics, and a 2-D lidar. Collision was tried for realism but
  removed — contacts fought the velocity controller and ejected drones — so walls are respected by the
  planner, not physics. A drone can clip a wall corner briefly (~0–1 transient cells per run).
- **Ground-truth pose, no SLAM/localization.** The mapper reads each drone's true pose from Gazebo;
  the project is about search and coordination, not state estimation.
- **Single floor.** The apartment has one floor with two stairwell cores as rooms; drones do not go
  between floors.

## Repository

```
scripts/sim                  build / up / down / logs / shell / exec — the only entry point
docker/                      lean ROS 2 Jazzy + Gazebo Harmonic image
src/swarm_world/             worlds (apartment, building, arena), drone model, launch, generators
src/swarm_search/            mapping, exploration + coordination, D* Lite, web viewer, tests
src/swarm_interfaces/        legacy messages (not used by the current pipeline)
```
