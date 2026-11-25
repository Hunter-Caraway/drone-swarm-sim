# H1 Task Brief — WP-06-live HUD on live data

- **From:** Opus (orchestrator, owner away) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/06l-hud-live` (worktree) · **Base:** `a432c34` (master)
- **Revision:** r0 · **Context:** P0 prototype. Upgrade the `swarm_dashboard` HUD skeleton from mock data to LIVE data so the owner can watch the autonomous patrol + manual takeover.

## Goal
Connect the existing `swarm_dashboard` HUD to a running SITL swarm over **rosbridge** (installed by WP-01; started by bringup) and render live per-vehicle state, mode, and safety events — keeping the skeleton's look and the no-publish rule. Must show the P0 demo clearly: 3 vehicles patrolling, roles, phase, altitude, mode (AUTONOMY vs MANUAL LEADER), and safety events.

## Requirements
- **Live transport:** rosbridge websocket (ADR-4 default). Subscribe (the HUD is the ground/operator view, not a drone node, so subscribing per-vehicle is allowed): per vehicle `/uav_N/agent/status` (swarm_interfaces/DroneStatus — **use agent/status, NOT /status**, since the adapter still reports TAKEOFF; phase_relay publishes the real phase), `/uav_N/safety/events` (SafetyEvent), `/uav_N/cmd/active_source` (String mode). Vehicle list from config/vehicles.yaml or a configured list.
- **Render (live):** REQ-HUD-1 north-up top-down map with the vehicles at their live positions, leader chevron + scout icons; REQ-HUD-5 per-vehicle cards (role, phase, alt AGL, energy if present, loc state, link, task, term); REQ-HUD-6 stale/unknown badges from Meta ages on live data; a **mode indicator** (requested vs active AUTONOMY/MANUAL LEADER from active_source) and a **safety-event feed** (rule_id + action). Keep REQ-HUD-2/3/4/7/8/9 as the existing stubs.
- **No-publish rule (REQ-HUD-10 / swarm_dashboard forbidden any direct drone topic publish):** the ONLY thing the HUD may publish is `OperatorRequest` to `/operator/request`. Add the **runtime topic guard** the WP-06 review asked for: the live transport must reject/throw on any publish to a non-`/operator/request` topic (not just a static lint).
- Keep a **mock/offline mode** (the existing skeleton) as a fallback and for the headless perf test.
- Vocabulary (rule 2); frozen interfaces consumed-only (rule 5); no sim truth read by the HUD (it shows only what drones publish).

## File scope
- Create/modify: `src/swarm_dashboard/**` (live rosbridge client, subscriptions, live rendering, runtime guard, tests), `scripts/tests/wp-06l.sh`, `handoffs/WP-06L/**`. May add a HUD launch include to bringup. Do not edit other packages.
- Read-only: everything else.

## Acceptance criteria
1. AC1 (SITL + headless browser): with a live 3-vehicle patrol running, the HUD connects over rosbridge and renders all 3 vehicles' live positions + cards updating at the configured rate (≥ the skeleton's fps bar); evidence = captured DOM/screenshots showing 3 moving vehicles with correct roles/phase=MISSION.
2. AC2: stale/unknown badges appear when a feed goes stale (e.g. kill one vehicle's status) — driven by live Meta ages.
3. AC3: mode indicator flips AUTONOMY→MANUAL LEADER→AUTONOMY during a scripted takeover (OperatorRequest), and a safety event (e.g. a clamp) shows in the feed.
4. AC4: runtime no-publish guard — attempting to publish any topic other than /operator/request throws/refuses (unit + the live transport), and a scan shows no other publisher. Keep the static lint too.

## Test command skeleton
```bash
scripts/sim build   # if needed
scripts/test_wp.sh WP-06L   # non-interactive; exits non-zero on any AC failure; writes handoffs/WP-06L/logs/ + results.json
```

## Exclusions
EXC-1..4. REQ-TERM-1 vocabulary (marked/dismissed/re-observation requested; never target/engage/eliminate/neutralize in UI).

## Deliverables
Code + tests + `handoffs/WP-06L/02-impl-report.md` with exact commands + per-AC evidence (esp. AC1 live 3-vehicle render + AC3 mode flip). Commit on the branch; do not merge.
