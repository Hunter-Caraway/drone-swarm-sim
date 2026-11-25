# H1 Task Brief — WP-P1 Prototype autonomy (coordinated patrol)

- **From:** Opus (orchestrator, owner away) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/p1-proto-autonomy` (worktree) · **Base:** `0150059` (master)
- **Revision:** r0 · **Context:** P0 prototype (docs/05-prototype-plan.md). Delivers the "drones fly autonomously" half. Deliberately prototype-grade (D-P0-1/2): a coordinated **patrol in open space**, NOT real exploration/mapping/sensors.

## Goal
A per-vehicle supervisor (`swarm_agent`) + a prototype patrol behavior that makes the leader + 2 scouts autonomously **arm → takeoff → fly a coordinated patrol** within the geofence and altitude bands, entirely through the safety chain (autonomy setpoints → command_arbiter(AUTONOMY) → safety_gate → swarm_px4_adapter → PX4). Must coexist with WP-10 manual takeover: when the leader is switched to MANUAL_LEADER, the leader follows the operator while scouts keep patrolling autonomously; switching back resumes the leader's patrol.

## Behaviour
- **`swarm_agent` (per vehicle, in /uav_N):** sequences arm → takeoff (via swarm_interfaces/VehicleCommand to the adapter; sequence arm→takeoff promptly so PX4 COM_DISARM_PRFLT ~10 s does not auto-disarm) → sets **phase = MISSION** (fixes F2 so the gate applies bands) → streams patrol waypoints as swarm_interfaces/Setpoint(TYPE_POSITION) on `cmd/autonomy` at a steady rate. Publishes phase so the gate/HUD see it. On landing/stop command, lands via the adapter.
- **Prototype patrol pattern [ENG]:** deterministic, open-space, within R_bound + district polygon and bands: **leader** a slow orbit at ~35 m AGL (leader band 30–40) over the district center; **each scout** a distinct patrol (orbit or lawnmower) at ~15 m AGL (scout band 10–20) in its own sector. Keep ≥8 m inter-vehicle separation by construction. No live map/sensors — clearance is met by flying in open space above/clear of structures.
- **Manual coexistence:** the leader's `swarm_agent` stops streaming `cmd/autonomy` (or the arbiter mode handles it) when mode = MANUAL_LEADER, so it doesn't fight the operator; scouts unaffected. Resume on AUTONOMY.
- **Rules:** autonomy reads NO Gazebo truth (rule 3a) — waypoints are generated from the mission geometry + the vehicle's own pose estimate, not `/sim/*` or truth YAMLs. Vocabulary (rule 2). Frozen interfaces consumed-only (rule 5). Only the adapter talks to PX4 (rule 3).

## Config / decisions to apply
- The P0 demo launch runs with `enforce_leader_admissible:=false` (D-P0-6) and the gate's `require_map:=false` (D-P0-7, new — no live map in P0; patrol is in open space; ceiling/band/geofence stay enforced). Keep both defaulting to the safe value in the non-demo launch; the P0 demo launch sets them off and documents why.

## File scope
- Create/modify: `src/swarm_agent/**` (supervisor + prototype patrol behavior + patrol-geometry generator + tests), a P0 demo/patrol launch (in swarm_agent or swarm_bringup includes), `scripts/tests/wp-p1.sh` (+ reuse WP-23 wait helpers), `handoffs/WP-P1/**`. If a `require_map` demo flag/param needs adding to the gate launch wiring, do it via launch args only — do NOT change safety_gate rule logic.
- Read-only: everything else. Frozen `swarm_interfaces`.

## Acceptance criteria
1. AC1 (unit): patrol-geometry generator produces waypoints inside R_bound + polygon and inside the correct band per role; ≥8 m separation between vehicles' patterns; supervisor state machine (idle→arm→takeoff→MISSION→patrol; land) unit-tested without SITL.
2. AC2 (SITL): 3 vehicles autonomously arm, take off to their bands (leader ~35 m, scouts ~15 m), and fly their patrol for ≥60 s; all setpoints pass arbiter+gate (no gate rejects of in-band in-fence waypoints); 0 ceiling/geofence violations; phase reported MISSION.
3. AC3 (SITL): manual coexistence — toggle the leader to MANUAL_LEADER (inject OperatorRequest), confirm the leader stops autonomous patrol and follows manual while a scout keeps patrolling; toggle back → leader resumes patrol.
4. AC4 (SITL): the make-safe floor still holds in autonomy — kill the leader's autonomy stream (or gate) and confirm the adapter watchdog → PX4 Hold (make-safe floor intact under autonomy).

## Test command skeleton
```bash
scripts/sim build   # if needed
scripts/test_wp.sh WP-P1   # non-interactive; exits non-zero on any AC failure; writes handoffs/WP-P1/logs/ + results.json
```

## Exclusions
EXC-1..4. REQ-TERM-1 vocabulary. No targeting/engagement. No mapping/exploration/sensors (out of P0).

## Deliverables
Code + tests + `handoffs/WP-P1/02-impl-report.md` with exact commands + per-AC evidence (esp. AC2 autonomous-patrol traces and AC3 manual-coexistence). Commit on the branch; do not merge.
