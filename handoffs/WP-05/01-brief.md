# H1 Task Brief — WP-05 Command arbiter + safety gate

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/05-safety` (worktree) · **Base:** `e3e9c76` (master)
- **Revision:** r0

## Goal
Implement `swarm_safety`: `command_arbiter` (selects exactly one source — autonomy vs manual-leader vs supervisor HOLD) → `safety_gate` (enforces every REQ-SAF rule, clamps/rejects, emits `SafetyEvent`). The gate sits between the arbiter and `swarm_px4_adapter` (WP-04). Clearance (REQ-SAF-4) is evaluated against a pluggable occupancy/obstacle input (wired to the map in WP-11+); for this WP, unit-test it with injected geometry and run the map-independent rules (ceiling, geofence, timeout→HOLD) in-sim.

## Requirements (docs/01 §6)
- **REQ-SAF-3** hard ceiling 50 m AGL, all phases/modes. **REQ-SAF-1/2** preferred bands (leader 30–40, scout 10–20) in mission phases.
- **REQ-SAF-4** hard min clearance 5 m, evaluated on swept vehicle volume + pose-uncertainty margin.
- **REQ-SAF-5** geofence: inside R_bound and district polygon. **REQ-SAF-6** inter-vehicle separation ≥ 8 m 3D `[OPEN]`.
- **REQ-SAF-7** leader horizontal motion only inside fresh leader-admissible volume (≥ 5 m margin) — accept the admissible volume as input (stub for now).
- **REQ-SAF-8** unknown space = occupied. **REQ-SAF-9** all setpoints pass arbiter+gate; rejects/clamps logged as `SafetyEvent`.
- **REQ-SAF-10** gate/arbiter failure or input timeout ⇒ HOLD request; never "last command continues".
- **REQ-SAF-12** a HOLD that cannot be supported (localization UNRELIABLE, from `LocalizationState`) invokes fallback and is reported as `HOLD_FAILED`, never success.
- **REQ-SAF-13** infeasible routes rejected with reason, not approximated.
- **AGL** = height above the terrain ground plane (REQ-W-8); roofs/rubble/overhangs are obstacles under REQ-SAF-4, not AGL.
- **REQ-TRUTH-1 (rule 3a):** the gate is autonomy — it must not read Gazebo truth; obstacle/clearance data comes from a map input, not `/sim/*`.

## File scope
- Create/modify: `src/swarm_safety/**` (arbiter + gate nodes, rule library, tests), `scripts/tests/wp-05.sh`, the `WP-05` entry in `scripts/test_wp.sh`, `handoffs/WP-05/**`.
- Read-only: everything else. `src/swarm_interfaces/` is FROZEN — consume only.

## Interfaces consumed / produced
- Consume: autonomy setpoints, manual-leader setpoints, supervisor HOLD; `LocalizationState` (REQ-SAF-12); a pluggable occupancy/clearance input and `LeaderAdmissibleSpace` (stubs OK). 
- Produce: a single gated setpoint on the adapter input topic (WP-04); `SafetyEvent` (rule_id, action REJECT/CLAMP/HOLD/HOLD_FAILED, detail) on the safety-event topic for the HUD.

## Acceptance criteria (verbatim from docs/02-execution-plan.md, WP-05)
1. AC1 table-driven unit tests for every REQ-SAF rule incl. swept-volume clearance with uncertainty margin, overhang, phase/band rules.
2. AC2 property test: no output above 50 m AGL or outside geofence.
3. AC3 HOLD on input timeout; `HOLD_FAILED` emitted when localization UNRELIABLE (REQ-SAF-12).
4. AC4 arbiter: exactly one source active; manual cannot bypass envelope (stub).
5. AC5 in-sim: commanded 60 m climb clamped.

## Test command skeleton (make real in scripts/test_wp.sh WP-05)
```bash
scripts/sim build
scripts/test_wp.sh WP-05   # non-interactive; exits non-zero on any AC failure; writes handoffs/WP-05/logs/ + results.json
```

## Exclusions (mandatory)
EXC-1..4. REQ-TERM-1 vocabulary: marked / dismissed / re-observation requested. Never target/engage/eliminate/neutralize.

## Deliverables
Code + tests + `handoffs/WP-05/02-impl-report.md` with exact test commands. Commit on the branch; do not merge.
