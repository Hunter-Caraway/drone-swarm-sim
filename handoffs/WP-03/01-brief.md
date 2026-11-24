# H1 Task Brief — WP-03 Fictional rubble district world

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/03-world` (worktree) · **Base:** `master` after docs commit
- **Revision:** r0 · **Batch:** B1 (parallel with WP-01, WP-02)

## Goal
A fixed, fictional, compact Gazebo Harmonic world for the swarm: 2–3 damaged buildings, rubble, landmarks, thermal sources, launch pad, boundary, plus a GPS-zone config file.

## Requirements
REQ-W-1..7 (doc 01 §3). Key numbers: origin = district center (ENU); max structure height ≤ 25 m; ≥ 4 named landmarks; `R_bound` default 120 m; GPS zones in `config/gps_zones.yaml` (≥ 1 each of weak/denied/compromised), not in SDF.

Thermal sources: model temperature properties are **PROVISIONAL** (doc 04 V4). Add them per best current understanding, and also list every thermal source in `config/thermal_sources.yaml` (id, pose, kind ∈ {warm_poi, hot_hazard}, temperature) so tests and a fallback synthetic thermal path (risk R3) can use ground truth.

## File scope
- Create/modify: `src/swarm_world/**`, `scripts/tests/wp-03.sh`, `handoffs/WP-03/**`
- Read-only: everything else

## Acceptance criteria
1. World loads headless with no errors (`gz sim -s -r --iterations 1000 <world>` exits cleanly; log has no `[Err]`).
2. A script reports max structure height ≤ 25 m (parse SDF/collision bounds).
3. Landmark list and zone/thermal files validate against a JSON-schema (schemas committed in the package).

## Test command skeleton
```bash
# Until the WP-01 image exists, use an upstream image with Gazebo Harmonic, e.g.:
docker run --rm -v "$PWD":/ws -w /ws <harmonic-capable image> bash scripts/tests/wp-03.sh
```
Record which image was used in the impl report.

## Notes
- Primitive/meshed geometry authored in-repo; no third-party assets with unclear licences; no real-place likeness.
- Keep the district compact (fits inside `R_bound`) and leave open lanes ≥ 12 m wide so scouts at 5 m clearance can traverse.
- Landmark names are generic and fictional.

## Exclusions (mandatory)
EXC-1..4, REQ-TERM-1.

## Deliverables
World + configs + schemas + `handoffs/WP-03/02-impl-report.md`. Commit on branch; do not merge.
