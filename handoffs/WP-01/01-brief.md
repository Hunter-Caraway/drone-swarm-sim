# H1 Task Brief — WP-01 Container & toolchain

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/01-container` (worktree) · **Base:** `master` after docs commit
- **Revision:** r0 · **Batch:** B1 (parallel with WP-02, WP-03)

## Goal
Reproducible Ubuntu 24.04 dev/sim image with ROS 2 Jazzy, Gazebo Harmonic, PX4 SITL, Micro XRCE-DDS Agent and rosbridge, plus a `scripts/sim` CLI that brings up a headless single-drone SITL on the Omarchy host.

## Requirements
- NFR-1 one-command bringup (headless default).
- doc 01 §2 platform stack; host↔container boundary (ports 9090 rosbridge, 8080 static HUD).
- Version pins are **PROVISIONAL** (doc 04 V1, V2, V5, V13 not yet validated). Put every pin in one file `docker/versions.env` so WP-00 can change them in one place.
- Include a 2-instance smoke spike (two PX4 instances, distinct namespaces) to surface risk R4 early; report its result even if it fails (it is informative, not an AC).

## File scope
- Create/modify: `docker/**`, `scripts/sim`, `scripts/test_wp.sh`, `.dockerignore`, `handoffs/WP-01/**`
- Read-only: everything else

## Acceptance criteria
1. Image builds from clean cache (`scripts/sim build --no-cache`).
2. `scripts/sim up --drones 1 --world empty` gives a PX4 instance that reaches hover in SITL headless.
3. `ros2 topic list` in the container shows `/fmu/out/*` for the instance.
4. Host browser can reach a test page on `:8080`.

## Test command skeleton
```bash
scripts/sim build --no-cache
scripts/test_wp.sh WP-01   # build check, up, wait-for-hover (vehicle_local_position z), topic list, curl :8080, down
```
`scripts/test_wp.sh` is the shared dispatcher: `scripts/test_wp.sh <WP-ID>` → runs `scripts/tests/<wp-id>.sh`, writes `handoffs/<WP-ID>/logs/*.log` and `results.json` (`{"ac":[{"id":1,"result":"PASS","log":"..."}]}`), exits non-zero on any FAIL.

## Notes
- GPU: support `/dev/dri` (AMD/Intel) by default and an NVIDIA option via flag; document which was tested.
- Gamepad: pass `/dev/input` through (used from WP-10), harmless now.
- Do not add any swarm logic.

## Exclusions (mandatory)
EXC-1..4, REQ-TERM-1 (see doc 01 §1).

## Deliverables
Code + `handoffs/WP-01/02-impl-report.md` (template `docs/templates/02-impl-report.md`). Commit on branch; do not merge.
