# H1 Task Brief — WP-10 Manual Leader takeover (operator gateway)

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/10-manual-leader` (worktree) · **Base:** `4a15b02` (master)
- **Revision:** r0 · **Context:** P0 prototype (docs/05-prototype-plan.md). Delivers the "take over the leader manually" half of the prototype.

## Goal
Build `swarm_operator` — the command gateway — so an operator can toggle **Manual Leader** and fly the leader by velocity, with scouts staying autonomous and manual input still passing the safety chain. The gateway's canonical input is a typed **`swarm_interfaces/OperatorRequest`** on `/operator/request` (the HUD already publishes there); a **gamepad mapper** (joy → OperatorRequest) feeds the same path when a controller is attached. All operator input goes through this gateway as typed, validated, acknowledged requests — never direct to PX4 (REQ-HUD-10, rule 3).

## Requirements
- **Gateway (`swarm_operator`, doc 01 §4.1/§11):** subscribe `/operator/request` (OperatorRequest); validate; act; publish `/operator/ack` (OperatorAck accepted/reason). Handle these request types for P0: **TOGGLE_MODE**, **MANUAL_VELOCITY**, **HOLD**. (RELEASE_DRONE/SET_INTENT/APPOINT_LEADER may be stubbed/acked-unsupported for P0.)
  - TOGGLE_MODE → publish `String` on the **leader's** `cmd/mode` ("MANUAL_LEADER"/"AUTONOMY"); ack requested-vs-applied. Manual applies to the **leader only** (REQ-PAD-7); scouts untouched.
  - MANUAL_VELOCITY → publish `swarm_interfaces/Setpoint` (TYPE_VELOCITY, heading-relative; left-stick horizontal, right-X yaw rate, right-Y climb rate per REQ-PAD-5 `[OPEN]` axes) on the leader's `cmd/manual_leader`. Populate Meta (measurement_time = now, valid_until short). The arbiter forwards it only in MANUAL_LEADER mode and the gate still clamps ceiling/band/geofence/clearance — **manual cannot bypass** (verify).
  - HOLD → `Bool` true on the leader's `cmd/supervisor_hold`.
- **Deadman (REQ-PAD-3/4):** MANUAL_VELOCITY only takes effect while a deadman is active and fresh; stale (> 0.5 s `[ENG]`), release, or disconnect ⇒ gateway stops commanding (zero-velocity / stop) so the arbiter's own timeout → HOLD engages. Movement requires an explicit active deadman, not just mode.
- **Gamepad mapper (REQ-PAD-1/2/3):** optional node: `joy_node` → map LB+RB-held-3s chord → one TOGGLE_MODE (consumed; both bumpers released before re-arming); LB-held → MANUAL_VELOCITY from axes; buttons → the observation/ack requests (may stub for P0). Launch it only if `/dev/input/js*` exists; the whole manual path MUST also be drivable by publishing OperatorRequest directly (HUD/keyboard/test) so it is verifiable with no controller attached.
- **Vocabulary (rule 2), no-sim-truth (rule 3a), frozen interfaces (rule 5):** OperatorRequest/OperatorAck/Setpoint are frozen — consume only.

## File scope
- Create/modify: `src/swarm_operator/**` (gateway node, gamepad mapper, launch, tests), `scripts/tests/wp-10.sh` + `scripts/tests/` helpers (reuse WP-23 `lib_wait.sh`/`swarm_wait.py`), `handoffs/WP-10/**`. May add a small operator launch to `swarm_bringup` launch includes if needed (don't break existing bringup).
- Read-only: everything else.

## Acceptance criteria
1. AC1 (unit): OperatorRequest validation + mapping — TOGGLE_MODE→cmd/mode string; MANUAL_VELOCITY→Setpoint(TYPE_VELOCITY) with Meta; HOLD→supervisor_hold; bad/unsupported → OperatorAck rejected with reason. Deadman: stale/released ⇒ no manual setpoint emitted.
2. AC2 (SITL): bring up the swarm, **takeoff the leader**, send TOGGLE_MODE→MANUAL_LEADER via /operator/request, stream MANUAL_VELOCITY, and show the **leader moves under manual control** (position changes in the commanded direction) through arbiter→gate→adapter; a scout receives no manual command and stays put/autonomous-idle. Toggle back to AUTONOMY acked.
3. AC3 (SITL safety): a MANUAL_VELOCITY that would exceed the 50 m ceiling (or leave the geofence) is **clamped/rejected by the gate** (SafetyEvent), proving manual cannot bypass envelope. Deadman release / stale input ⇒ leader stops (HOLD), does not continue.
4. AC4: if `/dev/input/js*` is present, the gamepad mapper produces the same OperatorRequests (chord toggle, LB-held velocity); if absent, document SKIPPED and rely on the direct-OperatorRequest path (AC1–AC3 cover the gateway).

## Test command skeleton
```bash
scripts/sim build   # if needed
scripts/test_wp.sh WP-10   # non-interactive; exits non-zero on any AC failure; writes handoffs/WP-10/logs/ + results.json
```

## Exclusions
EXC-1..4. REQ-TERM-1 vocabulary (observations marked/dismissed/re-observation requested; never target/engage/eliminate/neutralize).

## Deliverables
Code + tests + `handoffs/WP-10/02-impl-report.md` with exact commands + per-AC evidence (esp. AC2 leader-moved-under-manual and AC3 gate-clamps-manual). Commit on the branch; do not merge.
