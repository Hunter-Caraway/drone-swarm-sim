# R2 — Vane research log for ADR-3 / ADR-6 / ADR-11

- **Origin:** local Vane engine (`gemma4:12b` via Ollama, http://127.0.0.1:3001),
  queried via `scripts/research/vane_query.py`, 2026-11-24, per AGENTS.md rules 7/8.
- **Status:** Vane was **up (HTTP 200)** but its general web search (CAPTCHA-limited to
  Bing/GitHub/arXiv; Google/DDG blocked) returned **no usable sources** on these topics;
  two `quality`/`academic` runs **timed out** at 240 s. This log records the attempts so
  the gap is explicit rather than silent (rule 7).
- **Consequence:** ADR-3/6/11 citations are to **canonical official docs and
  peer-reviewed papers** identified directly by the drafting agent. They are
  "source-cited", **not re-verified against the pinned Jazzy/PX4 container versions**
  (doc 01 basis-tag convention; risks R13/R18). Version-specific confirmation is a
  WP-00 / doc 04 task.

## Queries attempted and outcomes

| # | Query (abridged) | Mode / sources | Outcome |
|---|---|---|---|
| 1 | OctoMap / octomap_server ROS 2 Jazzy, 3D occupancy + 2D projection | balanced / web | "no relevant information"; **0 sources** |
| 2 | octomap_server2 ROS 2 github occupancy grid | balanced / web academic | **0 usable**; only a bare `docs.ros.org/` link |
| 3 | FAST-LIO / LIO-SAM ROS 2 + PX4 EKF2 external odometry integration | balanced / web academic | "no relevant information"; **0 sources** |
| 4 | D\* Lite vs A\* incremental replanning on dynamic occupancy grid | quality / web academic | **timed out** (240 s, retried once, failed) |
| 5 | FAST-LIO2 direct lidar-inertial odometry package | academic | **timed out** (240 s, retried once, failed) |

## Points left [OPEN] because Vane/sources were thin

- **ADR-3:** which ROS 2 **Jazzy** OctoMap port builds cleanly (`octomap_server2` is the
  candidate; build unverified) — `[VALIDATE]/[OPEN]`; Jazzy status of nvblox (Isaac ROS)
  and voxblox ROS 2 — `[VALIDATE]/[OPEN]`.
- **ADR-6:** which LIO front-end actually runs on the pinned Jazzy+PX4 combo and whether
  its rate/covariance suit EKF2 fusion (R18) — `[VALIDATE]/[OPEN]`; EKF2 external-vision +
  GNSS-control parameter names/semantics for the pinned PX4 version — `[VALIDATE]`.
- **ADR-11:** nothing algorithmic left open (the D\* Lite / A\* / RRT\* / Nav2 trade-offs
  rest on primary papers + Nav2 docs); open items are numeric budgets (ADR-8) and whether
  to depend on Nav2's inflation layer on Jazzy — `[VALIDATE]/[OPEN]`.

## Canonical sources used instead (full lists in each ADR's Sources table)

- OctoMap: https://octomap.github.io/ · https://doi.org/10.1007/s10514-012-9321-0 ·
  https://github.com/OctoMap/octomap_mapping · https://github.com/iory/octomap_server2
- nvblox / voxblox: https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_nvblox ·
  https://github.com/ethz-asl/voxblox · https://arxiv.org/abs/1611.03631 ·
  https://github.com/SteveMacenski/spatio_temporal_voxel_layer
- PX4 / LIO: https://docs.px4.io/main/en/ros2/user_guide ·
  https://docs.px4.io/main/en/computer_vision/visual_inertial_odometry.html ·
  https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf ·
  https://github.com/hku-mars/FAST_LIO · https://arxiv.org/abs/2107.06829 ·
  https://github.com/TixiaoShan/LIO-SAM · https://arxiv.org/abs/2007.00258
- Planning: http://idm-lab.org/bib/abstracts/papers/aaai02b.pdf (D\* Lite) ·
  https://doi.org/10.1109/TSSC.1968.300136 (A\*) · https://arxiv.org/abs/1105.1186 (RRT\*) ·
  https://arxiv.org/abs/1404.2334 (Informed RRT\*) · https://docs.nav2.org/

## Coordinator verification via GitHub `git ls-remote` (2026-11-24)
Because Vane's web search returned nothing, the coordinator (Opus) verified package
availability directly against GitHub refs — the method that worked for the WP-01 XRCE pin.
This is primary-source verification of *existence of a ROS 2 port*, NOT of a clean build on
the pinned Jazzy+PX4 container (that remains a WP-00 / WP-20 spike; R13/R18).

| Package | Finding (refs) | Effect on ADR |
|---|---|---|
| Nav2 `ros-navigation/navigation2` | **`jazzy` branch exists** (+ humble/iron) | ADR-11: borrowing Nav2's inflation-layer concept is viable on Jazzy. [VALIDATE]→supported |
| FAST_LIO `hku-mars/FAST_LIO` | **`ROS2` branch exists** | ADR-6: a FAST-LIO2 ROS 2 port exists; Jazzy+PX4 fusion still a WP-20 spike (R18). [VALIDATE] stands |
| LIO-SAM `TixiaoShan/LIO-SAM` | **`ros2` branch exists** | ADR-6: alternative LIO has a ROS 2 port. [VALIDATE] stands for Jazzy+PX4 |
| OctoMap `OctoMap/octomap_mapping` | generic **`ros2` branch** (no jazzy-tagged branch) | ADR-3: OctoMap ROS 2 support exists; exact Jazzy packaging/build unconfirmed. [VALIDATE] stands |
| `iory/octomap_server2` | no matching heads returned (repo/branch unconfirmed) | ADR-3: this specific port stays [OPEN]; prefer verifying `ros-jazzy-octomap*` binaries in WP-00 |
| nvblox `NVIDIA-ISAAC-ROS/isaac_ros_nvblox` | `main` + Isaac-ROS version tags only; Isaac-ROS/GPU-coupled | ADR-3: supports rejecting nvblox as primary (couples to GPU gate ADR-10) |
| voxblox `ethz-asl/voxblox` | only `devel/*` branches, **no ros2/jazzy** | ADR-3: supports rejecting voxblox as primary (ROS 2/Jazzy maturity) |

**Net:** the two *rejections* in ADR-3 (nvblox, voxblox) are now empirically supported; Nav2's
Jazzy availability for ADR-11 is confirmed; the LIO ROS 2 ports for ADR-6 exist. The remaining
[VALIDATE] items are all "builds/fuses cleanly on the pinned versions", which are WP-00/WP-20
spikes by design — not guesswork in the ADR.
