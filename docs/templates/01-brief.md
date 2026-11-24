# H1 Task Brief — <WP-ID> <title>

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/<NN>-<slug>` (worktree) · **Base:** `<sha>`
- **Revision:** r0 (increment on REVISE loops)

## Goal
<one paragraph>

## Requirements
<REQ ids from docs/01-architecture-requirements.md, each with a one-line restatement>

## File scope
- Allowed to create/modify: `<paths>`
- Read-only: everything else (`swarm_interfaces/` is read-only unless stated)

## Interfaces consumed / produced
<msg/srv/action names, topics, params>

## Acceptance criteria (copied verbatim from docs/02-execution-plan.md)
1. …

## Test command skeleton (make these real in `scripts/test_wp.sh <WP-ID>`)
```bash
scripts/sim build
scripts/test_wp.sh <WP-ID>   # must exit non-zero on any AC failure; write handoffs/<WP-ID>/logs/ + results.json
```

## Exclusions (mandatory)
EXC-1..4 (no payload, no targeting/engagement, no real hardware, no real GNSS/radio attack techniques). REQ-TERM-1 vocabulary: observations are marked / dismissed / re-observation requested.

## Deliverables
Code + tests + `handoffs/<WP-ID>/02-impl-report.md` (template: docs/templates/02-impl-report.md). Commit on the WP branch. Do not merge.
