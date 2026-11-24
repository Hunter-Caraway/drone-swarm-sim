# H1 Task Brief — WP-06 HUD skeleton (mock data)

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/06-hud` (worktree) · **Base:** `e3e9c76` (master)
- **Revision:** r0

## Goal
Build the `swarm_dashboard` browser HUD skeleton driven by MOCK data: a north-up local metric top-down map with leader chevron and role icons, per-vehicle cards, and explicit stale/unknown badges derived from `Meta` ages. It renders smoothly at 3 and 12 vehicles. It must NEVER publish to drone topics — all operator input goes to the `swarm_operator` gateway as typed requests (stub the gateway request topics; no live drone path in this WP). Transport per ADR-4 is undecided; WP-01 installed both rosbridge and foxglove_bridge — default to **rosbridge**, but the skeleton may run off a mock data source.

## Requirements (docs/01 §12)
- **REQ-HUD-1** local metric top-down map, north-up default, compass strip, leader chevron, role icons. Original look (style mood only: docs/assets/hud-style-reference.png).
- **REQ-HUD-5** per-vehicle cards: role, phase, alt AGL, energy, localization state + reasons, link states, link-loss SM state, task, term.
- **REQ-HUD-6** stale and unknown data shown explicitly (age badges, greyed) — computed from `Meta` measurement/publication ages.
- **REQ-HUD-10** default HUD path carries downsampled state + map deltas only, no raw sensor streams; all inputs go to the `swarm_operator` gateway as typed, acknowledged requests, never to PX4 setpoints.
- Skeleton stubs acceptable for REQ-HUD-2/3/4/7/8/9 (boundary/fog/overlays/mode/observation/intent panels) — structure the components so later WPs fill them.

## File scope
- Create/modify: `src/swarm_dashboard/**` (TS app, components, mock data generator, tests), `scripts/tests/wp-06.sh`, the `WP-06` entry in `scripts/test_wp.sh`, `handoffs/WP-06/**`.
- Read-only: everything else. `src/swarm_interfaces/` is FROZEN — mirror the `DroneStatus`/`SwarmState`/`Meta` shapes for the mock, don't edit them.

## Interfaces consumed / produced
- Consume (mock, shaped like the frozen msgs): `SwarmState`/`DroneStatus` (+ `Meta` ages), `SafetyEvent`, `MapDelta`.
- Produce: only `OperatorRequest` to the gateway request topic (stub). No other publishes (REQ-HUD-10 / `swarm_dashboard` is forbidden any direct drone topic publish).

## Acceptance criteria (verbatim from docs/02-execution-plan.md, WP-06)
1. AC1 renders mock 3/12-vehicle states ≥ 30 fps.
2. AC2 stale/unknown badges render from `Meta` ages.
3. AC3 no publish path except gateway request topics.

## Test command skeleton (make real in scripts/test_wp.sh WP-06)
```bash
scripts/test_wp.sh WP-06   # non-interactive; exits non-zero on any AC failure; writes handoffs/WP-06/logs/ + results.json. (fps via headless perf check; AC3 via a static/lint assertion that no drone-topic publisher exists.)
```

## Exclusions (mandatory)
EXC-1..4. REQ-TERM-1 vocabulary: observation actions are marked / dismissed / re-observation requested. Never target/engage/eliminate/neutralize in UI, labels, or code.

## Deliverables
Code + tests + `handoffs/WP-06/02-impl-report.md` with exact test commands. Commit on the branch; do not merge.
