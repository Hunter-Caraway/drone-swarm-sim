# ADR-3 — Map backend (per-vehicle 3D occupancy + visibility)

- **Status:** ACCEPTED (owner, 2026-11-24) — primary adopted: OctoMap substrate + thin custom `swarm_mapping` wrapper; custom-grid fallback retained.
- **Deciders:** project owner (decider); research/architecture agent (draft)
- **Requirements:** REQ-MAP-1 (per-vehicle 3D occupancy + visibility, export 2.5D
  occupancy/height/explored/visibility), REQ-MAP-2/3/4 (deltas, merge, provenance,
  degraded-localization tagging), REQ-SAF-4/8 (clearance on swept volume; unknown =
  occupied), REQ-ENV-1/2/7 (LiDAR free-space evidence, distant-leader voxel coverage),
  REQ-EXP-1/6 (frontier exploration, coverage denominator), NFR-4 (false-free rate)
- **Related:** ADR-8 (performance budgets — this ADR feeds it), ADR-6 (localization
  that poses the map), ADR-11 (planner that consumes clearance), WP-11, doc 01 §8.1,
  doc 02 R5 (RTF at 12)

## Context

`swarm_mapping` must build, **per vehicle**, a 3D occupancy map and a visibility
map from LiDAR, then export four 2.5-D layers for the planner, envelope, mission,
HUD and evaluator: **occupancy**, **height**, **explored**, **visibility**
(REQ-MAP-1). Three properties make the choice non-trivial:

1. **Unknown must be distinguishable from free** (REQ-SAF-8 treats unknown space as
   occupied; the planner routes only through *verified* free space, REQ-SAF-13). A
   backend that only stores occupied/free is insufficient; three-state
   (free / occupied / unknown) is mandatory.
2. **Visibility / explored is a first-class output**, not a by-product. It drives
   the distant-leader evidence (REQ-ENV-7: LiDAR rays traverse a volume, ≥ 50 %
   voxel coverage), frontier detection (REQ-EXP-1), the coverage denominator
   (REQ-EXP-6), and the false-free-rate metric (NFR-4).
3. **It runs 1→12 times concurrently** (one instance per vehicle, REQ-S-2), and the
   leader additionally merges deltas (REQ-MAP-2). Per-vehicle cost and merge cost at
   6/12 vehicles are the dominant scaling risk (doc 02 R5). Numeric budgets are
   fixed in ADR-8 **before** WP-11/WP-19 test; this ADR only picks the substrate.

**Hard rule (AGENTS.md 3a / REQ-TRUTH-1):** the backend consumes only sensed LiDAR
point clouds in `uav_N/*` frames posed by `swarm_localization` — never Gazebo model
poses, `/sim/*`, or truth YAMLs. All candidates below satisfy this equally; it is a
constraint on how the backend is *wired*, not on which backend is chosen.

## Decision drivers

- **ROS 2 Jazzy / Ubuntu 24.04 compatibility** (buildable in the `drone-swarm-sim:dev`
  container without a GPU hard-dependency — the GPU path is itself an open gate,
  ADR-10 / doc 02 R2).
- **Three-state 3D occupancy** (free / occupied / **unknown**) from LiDAR ray insertion.
- **Native or cheap derivation of all four export layers**, especially visibility.
- **Performance / memory at 1/3/6/12 vehicles** (CPU-bound container, headless).
- **Maintenance health** (actively maintained, not a stale research fork).
- **No simulator-truth coupling** (satisfied by all; see Context).

## Options considered

### Option A — OctoMap (`octomap` core + a ROS 2 `octomap_server` port), wrapped by a thin custom layer
- **What it is:** An octree-based **probabilistic** 3D occupancy grid. Point-cloud
  insertion raycasts each beam, marking traversed voxels *free* and endpoints
  *occupied*; never-traversed voxels stay *unknown*. Resolution and clamping are
  tunable. The free/unknown distinction and the ray-traversal are exactly the
  substrate the visibility/explored and distant-leader-coverage requirements need.
- **Pros:**
  - Three-state occupancy with explicit unknown — directly serves REQ-SAF-8 and the
    false-free metric. [SRC OctoMap]
  - Ray insertion already produces the *explored* set and per-ray traversal that the
    visibility layer and REQ-ENV-7 voxel-coverage check are built on. [SRC OctoMap]
  - 2.5-D export is straightforward: project the octree to a grid for occupancy,
    take per-column max occupied z for height, known-mask for explored. [ENG]
  - CPU-only, mature (used widely since 2013), well-understood memory/perf behaviour;
    resolution is the main scaling knob. [SRC OctoMap paper]
  - No GPU dependency, so it is independent of the unresolved GPU gate (ADR-10). [ENG]
- **Cons:**
  - Core `octomap_server` is a ROS 1 package; **ROS 2 / Jazzy support lives in
    community ports** whose Jazzy build must be confirmed (e.g. `octomap_server2`).
    [VALIDATE] [OPEN]
  - "Visibility" beyond explored/unknown (per-voxel observer coverage, occlusion
    provenance for REQ-ENV-4) is **not** native — it is the custom wrapper's job. [ENG]
  - Octree memory grows with mapped volume; 6/12 concurrent instances + leader merge
    need a resolution/pruning budget (→ ADR-8). [ENG]
- **Sources:** https://octomap.github.io/ (project, raycasting, three-state model);
  https://doi.org/10.1007/s10514-012-9321-0 (Hornung et al., *OctoMap*, Autonomous
  Robots 2013); https://github.com/OctoMap/octomap_mapping (ROS `octomap_server`);
  https://github.com/iory/octomap_server2 (community ROS 2 port — Jazzy build
  **unverified**, [VALIDATE]).

### Option B — nvblox (NVIDIA Isaac ROS)
- **What it is:** GPU (CUDA) TSDF + ESDF + occupancy mapping with mesh output. The
  ESDF gives Euclidean distance-to-obstacle directly, which is attractive for the
  5 m clearance check (REQ-SAF-4).
- **Pros:** Very fast on an NVIDIA GPU; ESDF is a near-ideal input for clearance
  queries and the planner (ADR-11). [SRC nvblox]
- **Cons:**
  - **Hard CUDA / NVIDIA-GPU dependency.** The container GPU path is an *open* gate
    (ADR-10, doc 02 R2 — host is Omarchy; GPU/EGL in-container is unproven). Making
    the map backend depend on it couples two risks. [ENG]
  - Isaac ROS has historically tracked specific ROS 2 distros/JetPack combos; **Jazzy
    support is unconfirmed** here. [VALIDATE] [OPEN]
  - GPU memory for 6/12 concurrent per-vehicle instances is a real constraint. [ENG]
- **Sources:** https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox (Isaac ROS
  package); https://github.com/nvidia-isaac/nvblox (core library).

### Option C — voxblox / voxfield
- **What it is:** Incremental TSDF + ESDF mapping aimed at on-board MAV planning;
  voxfield is a research fork improving ESDF accuracy.
- **Pros:** ESDF is excellent for clearance/planning; designed for MAVs. [SRC voxblox]
- **Cons:**
  - Primarily **ROS 1**; ROS 2 / Jazzy support is partial / community-forked —
    maintenance and build risk are high. [VALIDATE] [OPEN]
  - TSDF/ESDF centres on surfaces and distances; the **unknown-vs-free** bookkeeping
    and the four-layer export still need custom work — similar wrapper cost to
    OctoMap but on a less-maintained ROS 2 base. [ENG]
- **Sources:** https://github.com/ethz-asl/voxblox (voxblox); https://arxiv.org/abs/1611.03631
  (Oleynikova et al., *Voxblox*, IROS 2017); https://github.com/VIS4ROB-lab/voxfield (voxfield).

### Option D — `spatio_temporal_voxel_layer` (STVL, a Nav2 costmap plugin)
- **What it is:** A maintained ROS 2 Nav2 costmap-2d layer that keeps a sparse 3D
  voxel grid with temporal decay and projects it to a 2D costmap.
- **Pros:** Actively maintained for ROS 2; sensor-source handling and decay are solid;
  good if we only needed a 2D navigation costmap. [SRC STVL]
- **Cons:**
  - Its output is a **2D costmap for Nav2**, not a three-state 3D map with an
    unknown layer and a four-layer 2.5-D export; it does not meet REQ-MAP-1 as the
    primary backend. [ENG]
  - Temporal **decay** can erase "explored"/evidence we must retain and tag by age
    ourselves (REQ-MAP-4, REQ-ENV). [ENG]
- **Sources:** https://github.com/SteveMacenski/spatio_temporal_voxel_layer (repo &
  README); https://docs.nav2.org/ (Nav2 costmap context).

### Option E — Fully custom occupancy + visibility grid in `swarm_mapping`
- **What it is:** Our own probabilistic voxel grid with log-odds updates, ray
  insertion, visibility bookkeeping, and the four-layer export.
- **Pros:** Exact fit to REQ-MAP-1 and the envelope/eval needs; no external Jazzy
  build risk; full control of provenance, age tagging, and delta format. [ENG]
- **Cons:** We re-implement and must validate probabilistic update, efficient
  raycasting, and memory management that OctoMap already provides — more code and
  more test surface for the same substrate. [ENG]
- **Sources:** none external (by definition).

## Recommendation

**Primary: Option A — OctoMap as the three-state 3D occupancy substrate, wrapped by a
thin custom `swarm_mapping` layer** that (a) tracks visibility / observer coverage and
occlusion provenance, and (b) exports the four 2.5-D layers (occupancy, height,
explored, visibility) and the delta format. OctoMap uniquely gives us free/occupied/
**unknown** plus ray-traversal for free with no GPU dependency, and the parts it does
not provide (visibility coverage, provenance, age tagging per REQ-MAP-4 / REQ-ENV-4)
are custom in any option.

**Fallback: Option E — fully custom grid**, to be adopted if the ROS 2 / Jazzy
OctoMap port cannot be built or maintained in the container, or if its memory/perf at
6/12 vehicles misses the ADR-8 budget. The wrapper in the primary plan is deliberately
designed so that swapping OctoMap for a custom grid underneath it changes only the
substrate, not the exported layers or interfaces.

**Rejected as primary:** nvblox (couples the backend to the unresolved GPU gate,
ADR-10) and voxblox/voxfield (ROS 2 / Jazzy maturity risk). The **ESDF idea** from
nvblox/voxblox is worth revisiting later as an *optimisation* for clearance queries in
ADR-11 if OctoMap distance lookups become a bottleneck — tracked as an open question,
not adopted now.

All numeric choices (voxel resolution, max range, pruning, delta rate) are declared in
ADR-8 before WP-11/WP-19 run; none is presented as research-established here. [ENG]

## Consequences

- **Easier:** three-state occupancy, explored mask, and ray-traversal for distant-leader
  coverage come from the substrate; no GPU dependency, so WP-11 is independent of the
  GPU gate.
- **Harder / to build:** the custom wrapper for visibility coverage, occlusion
  provenance, age/degraded tagging (REQ-MAP-4), and the compressed delta format
  (REQ-MAP-2). This is WP-11 work regardless of backend.
- **Feeds ADR-8:** per-vehicle map build time, memory per instance, and leader merge
  time at 1/3/6/12 must be measured and budgeted (doc 02 R5); resolution is the main
  knob.
- **Interface:** export layers map onto `MapDelta` (layer field) and the 2.5-D layer
  consumers (planner, envelope, mission, HUD, `swarm_eval`); no interface change needed.
- **A WP-00 / doc 04 verification task** is created: confirm a ROS 2 **Jazzy** build of
  the chosen OctoMap port (risk R13 / R1-style version check).

## Open questions

- `[OPEN]/[VALIDATE]` Which ROS 2 Jazzy OctoMap port builds cleanly in the container
  (`octomap_server2` or another), and at what maintenance level? (doc 04 row.)
- `[OPEN]` Voxel resolution, max LiDAR range, and pruning policy — set in ADR-8 from
  WP-07 sensor rates and WP-11/WP-19 measurements.
- `[OPEN]` Whether an ESDF side-structure is worth adding for ADR-11 clearance queries,
  or whether OctoMap distance/box queries suffice.
- `[OPEN]` Leader merge strategy cost at 12 vehicles (versioned merge + rebroadcast,
  REQ-MAP-2) — measured in WP-19.

## Sources

| ID | Title | URL | Backs |
|---|---|---|---|
| A1 | OctoMap project | https://octomap.github.io/ | Octree three-state occupancy, raycasting, tunable resolution |
| A2 | Hornung et al., *OctoMap* (Autonomous Robots 2013) | https://doi.org/10.1007/s10514-012-9321-0 | Probabilistic octree mapping framework |
| A3 | `octomap_mapping` (ROS `octomap_server`) | https://github.com/OctoMap/octomap_mapping | Occupancy server + 2D projection (ROS 1 base) |
| A4 | `octomap_server2` (community ROS 2 port) | https://github.com/iory/octomap_server2 | Candidate Jazzy port — build **unverified**, [VALIDATE] |
| A5 | Isaac ROS nvblox | https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox | GPU TSDF/ESDF/occupancy; CUDA dependency |
| A6 | nvblox core | https://github.com/nvidia-isaac/nvblox | nvblox library |
| A7 | voxblox | https://github.com/ethz-asl/voxblox | TSDF/ESDF MAV mapping (ROS 1 base) |
| A8 | Oleynikova et al., *Voxblox* (IROS 2017) | https://arxiv.org/abs/1611.03631 | ESDF for on-board MAV planning |
| A9 | voxfield | https://github.com/VIS4ROB-lab/voxfield | Improved-ESDF research fork |
| A10 | `spatio_temporal_voxel_layer` | https://github.com/SteveMacenski/spatio_temporal_voxel_layer | ROS 2 3D voxel costmap layer with decay |
| A11 | Nav2 documentation | https://docs.nav2.org/ | Nav2 costmap context |

> **Research note (AGENTS.md 7/8):** The local Vane engine was queried for OctoMap /
> nvblox / voxblox Jazzy support; its general web search (CAPTCHA-limited) returned no
> usable sources. The citations above are canonical project pages and peer-reviewed
> papers identified directly; they are **source-cited, not re-verified against the
> pinned ROS 2 Jazzy container** (doc 01 basis-tag convention; risk R13).
