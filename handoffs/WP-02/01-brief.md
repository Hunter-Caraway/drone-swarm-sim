# H1 Task Brief — WP-02 `swarm_interfaces`

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/02-interfaces` (worktree) · **Base:** `master` after docs commit
- **Revision:** r0 · **Batch:** B1 (parallel with WP-01, WP-03)

## Goal
Create the `swarm_interfaces` ROS 2 package with every message, service, and action in doc 01 §10, documented well enough that later WPs can build against it without asking.

## Requirements
- doc 01 §10 interface table (all rows).
- REQ-S-2: arrays dynamically sized; no fixed drone count anywhere.
- REQ-OBS-2/3: observation status enum and `ObservationAction` actions exactly MARK, DISMISS, REQUEST_REOBSERVE.
- REQ-TERM-1: forbidden vocabulary absent from identifiers and comments.
- Enum constants for: role, link_state (incl. L1/L2/L3/RECOVERY_ESCORT_HOLD per §9.2), gps_state, control_mode (AUTO/MANUAL), task types, envelope cell states (§7 REQ-ENV-5).

## File scope
- Create/modify: `src/swarm_interfaces/**`, `scripts/check_vocabulary.sh`, `scripts/tests/wp-02.sh`, `handoffs/WP-02/**`
- Read-only: everything else. If `scripts/test_wp.sh` does not exist yet (WP-01 in flight), provide `scripts/tests/wp-02.sh` that runs standalone.

## Acceptance criteria
1. `colcon build` + `colcon test` pass.
2. Generated Python/C++ types import (a tiny py import test + a C++ compile test).
3. No forbidden vocabulary in identifiers (`scripts/check_vocabulary.sh` added and passing; it must scan `src/` and `docs/`, allow-listing the exclusions table in doc 01, AGENTS.md hard rules, and tooling identifiers such as `target.options`).

## Test command skeleton
```bash
# Until the WP-01 image exists, run in the upstream image:
docker run --rm -v "$PWD":/ws -w /ws ros:jazzy-ros-base bash scripts/tests/wp-02.sh
```

## Notes
- Include `src/swarm_interfaces/README.md` with field semantics, units (SI, ENU `map` frame), and enum meanings.
- Interface freeze: after ACCEPT, changes need an amendment brief.

## Exclusions (mandatory)
EXC-1..4, REQ-TERM-1.

## Deliverables
Code + `handoffs/WP-02/02-impl-report.md`. Commit on branch; do not merge.
