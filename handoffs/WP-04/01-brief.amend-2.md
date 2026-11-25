# H1 Amendment Brief — WP-04b: adapter safety watchdog + fallback consumer (closes F1 / REQ-SAF-10/12)

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/04b-safety-watchdog` (worktree) · **Base:** `ac6237e` (master)
- **Revision:** r0 · **Why:** WP-05 integration showed the chain does not stop the vehicle on gate loss / HOLD_FAILED. Per **ADR-7 (ACCEPTED, Option A)**: the adapter stops streaming so PX4's native failsafes make the vehicle safe.

## Goal
Add a gated-input **watchdog** and a **fallback-request consumer** to swarm_px4_adapter so REQ-SAF-10 ("never last-command-continues") and REQ-SAF-12 hold END TO END, using PX4's native Offboard-loss/position-loss failsafes (REQ-SAF-11, left untouched).

## Behaviour
1. When the adapter is FOLLOWING gated setpoints (post-takeoff gated-follow state), track the age of the last fresh `cmd/setpoint_gated` (swarm_interfaces/Setpoint, by Meta/header time, sim clock). If no fresh setpoint within a timeout `[ENG]` (default ~0.5 s, must be < PX4 COM_OF_LOSS_T so PX4's Offboard-loss then fires), the adapter STOPS sending TrajectorySetpoint to PX4 — it must NOT re-stream the last goal. PX4's native Offboard-loss failsafe then engages (AC4 showed → nav_state 2 position-hold in ~1 s); if the position estimate is bad, PX4's position-loss failsafe handles descend/land.
2. Consume `safety/fallback_request` (std_msgs/Bool from the gate). When true (HOLD_FAILED), the adapter likewise stops streaming (same make-safe path) and latches a failed state.
3. Latch + surface the event: publish a VehicleCommandAck or a status field / SafetyEvent-style notice so the supervisor/HUD/operator sees "fallback engaged" (do not invent a new interface — reuse DroneStatus health/phase or an existing msg; swarm_interfaces is FROZEN).
4. Do NOT apply the watchdog during legitimate adapter-owned streaming (takeoff/land own their goals). Only gated-follow is watched. Keep takeoff/land/arm/disarm behaviour from WP-04 r1 intact.
5. Do NOT touch PX4 failsafe params (REQ-SAF-11). The make-safe reaction is PX4's, not re-implemented.

## File scope
- Create/modify: `src/swarm_px4_adapter/**` (watchdog in flight_logic.py + adapter_node.py wiring; unit tests), `scripts/tests/wp-04.sh` (add the watchdog checks), `handoffs/WP-04/**`. Optionally a small addition to `src/swarm_safety` ONLY if the fallback_request topic/type needs aligning — prefer not to.
- Read-only: everything else. `src/swarm_interfaces` FROZEN.

## Acceptance criteria
1. AC-W1 (unit): in gated-follow, a stale/absent gated setpoint past the timeout makes the adapter stop emitting setpoints (assert no TrajectorySetpoint published after timeout); last goal is NOT re-streamed. Fresh setpoints resume normal following.
2. AC-W2 (unit): `fallback_request=true` stops streaming + latches failed state; ack/status reflects it.
3. AC-W3 (SITL integration): takeoff, follow gated setpoints, then STOP the gate output → within (timeout + COM_OF_LOSS_T) the vehicle LEAVES Offboard (nav_state change in px4 log), HOLDS position (does not continue to the old goal; horizontal drift toward old goal bounded `[ENG]`), and the failed state is latched. Assert the vehicle did not reach the stale goal.
4. AC-W4: the existing WP-04 ACs (AC1–AC5) still pass (no regression); PX4 failsafe params still == WP-01 defaults.

## Test command
```bash
scripts/sim build   # only if image changes
scripts/test_wp.sh WP-04   # extended with the watchdog checks; non-interactive, exits non-zero on any AC failure
```

## Exclusions
EXC-1..4. REQ-TERM-1 vocabulary.

## Deliverables
Code + tests + `handoffs/WP-04/02-impl-report.amend-2.md` with exact commands + per-AC evidence (esp. AC-W3 showing the vehicle stops and does not reach the stale goal). Commit on the branch; do not merge.
