# ADR-7 — Fallback when a HOLD cannot be supported / control input is lost

- **Status:** ACCEPTED (owner, 2026-11-24) — **Option A: lean on PX4 native failsafes.** Adapter gated-input watchdog stops streaming on timeout → PX4 Offboard-loss (position-hold) / position-loss (descend-land) failsafe; supervisor latches + alerts. Richer RTL deferred to recovery WPs.
- **Deciders:** Opus (coordinator) + owner.
- **Context:** WP-05 integration (SITL) showed REQ-SAF-10/12 are not met end-to-end. The safety_gate correctly emits a `HOLD_FAILED` SafetyEvent + `safety/fallback_request` and stops output, but the swarm_px4_adapter re-streams its LAST goal at 20 Hz with no gated-input watchdog, so PX4 Offboard-loss never triggers and the vehicle flies on. Two gaps: (1) adapter continues last command on gate loss (REQ-SAF-10 "never last-command-continues" — a hard-rule violation); (2) nothing consumes the fallback request (REQ-SAF-12).

## Decision drivers
- REQ-SAF-10: gate/arbiter failure or input timeout ⇒ HOLD; never last-command-continues.
- REQ-SAF-12: a HOLD that cannot be supported (localization UNRELIABLE) invokes the configured fallback and is reported as a failed hold, never success.
- REQ-SAF-11: PX4 native Offboard-loss + position-loss failsafes are configured and left active (verified at WP-01 defaults; AC4 showed killing the Offboard stream → PX4 nav_state 2 position-hold in ~1.0 s).
- Scope EXC-4: the project is detection + fallback, not sustained GNSS-denied autonomy. ADR-6 already chose EKF2-local baseline.
- Keep the safety reaction simple, tested, and not dependent on unbuilt packages (planner/mission are later WPs).

## Options
- **A. Lean on PX4 native failsafes (recommended).** The adapter runs a gated-input **watchdog**: if no fresh gated setpoint within a timeout `[ENG]`, it STOPS streaming to PX4 (does not re-send the stale goal). PX4's native Offboard-loss failsafe then activates — position-hold if the estimate is good, PX4 position-loss failsafe (descend/land) if not. A supervisor latches the failed state and alerts the operator; the `safety/fallback_request` consumer lives in the adapter/supervisor and simply ceases Offboard. Reuses tested PX4 behaviour; minimal new code; correct for REQ-SAF-10 and REQ-SAF-12 at the "make-safe" level.
- **B. App-level active hold/land.** On fallback, the adapter actively commands a controlled in-place hold, then a timed descent/land, in Offboard. More control over the trajectory but more safety-critical code to get right, and it must itself degrade correctly when localization is UNRELIABLE (the very condition that triggered it).
- **C. RTL to verified safe area.** Return along a verified-free corridor to the initial safe volume / rendezvous. The richest behaviour but depends on the planner + ContingencyPlan (later WPs); not available now.

## Recommendation
**Option A for the immediate safety-closure**, with a declared watchdog timeout `[ENG]` and operator alert + state latch. Defer the richer **Option C** (RTL to verified safe area) to the link-loss/recovery WPs, which already own ContingencyPlan / return corridors. Rationale: A satisfies the hard rules now using PX4's already-active, already-tested failsafes, adds the least safety-critical new code, and behaves correctly precisely when localization is UNRELIABLE (it hands off to PX4's position-loss failsafe instead of trying to hold on a bad estimate).

## Configured failsafe value (the make-safe fix)
WP-04b (SITL) showed that with `COM_OBL_RC_ACT=0` (Position mode, the WP-01 default) and no RC in SITL, Offboard loss degrades to PX4's **Descend** task, which does NOT hold horizontal position — the vehicle drifts through the old goal while sinking. (WP-04 AC4 only checked the nav-state number, not actual position hold.) REQ-SAF-11 says the native failsafes are **configured** and left active; this ADR sets that configuration:
- **`COM_OBL_RC_ACT = 5` (Hold mode / loiter)** `[ENG]` — on Offboard loss PX4 loiters at the current position using the estimate (no RC needed), a true hold. Verified enum against the pinned v1.16.2 source (`commander_params.c`: 0 Position,1 Altitude,2 Stabilized,3 Return,4 Land,5 Hold,6 Terminate,7 Disarm).
- When the position estimate is unusable (REQ-SAF-12 HOLD_FAILED / localization UNRELIABLE), Hold cannot hold → PX4's **position-loss failsafe** (`COM_POSCTL_NAVL`) takes over with descend/land. This layering is exactly why Option A is correct under UNRELIABLE localization.
- `COM_OF_LOSS_T` stays at 1.0 s; the adapter watchdog timeout (0.5 s `[ENG]`) is shorter so the adapter goes silent before PX4's Offboard-loss timer. Both thresholds are recorded in doc 01 §6 basis tags.
- This is a deliberate, documented change from the WP-01-recorded default (0→5); it is a *configuration* of an active failsafe, not a disabling of one. The WP-04 AC that asserted "params == WP-01 defaults" is updated to assert the configured value.

## Open corrections / limits (2026-11-25) `[OPEN]`
WP-04b SITL verification revealed limits in the "lean on PX4 native failsafes" claim; these are tracked, not yet closed, and gate integrated autonomous flight:
1. **Stopping distance ~45 m.** On gate loss at ~11 m/s the vehicle Holds, but coasts/brakes ~45 m before settling, with NO speed limit or obstacle/geofence check during braking — unsafe near structures (5 m clearance rule). Needs a speed cap in the gated chain (planner/mission WP) and/or a tighter brake. The hold-radius bound in the test is 50 m `[ENG]`, far above the 5 m clearance rule — a placeholder, not an accepted safety value.
2. **Degraded-localization fallback UNVERIFIED and possibly mis-stated.** PX4 v1.16.2 source indicates Hold (loiter) requires a valid global position estimate; without one it falls back Return→Land→Descend, and `COM_POSCTL_NAVL` applies to *manual* Position mode, not this Offboard-loss path. The earlier claim that the position-loss failsafe cleanly covers REQ-SAF-12's UNRELIABLE case is NOT confirmed. The fallback test injects app-level UNRELIABLE while PX4's own estimate stays healthy, so the truly-degraded path was never exercised. REQ-SAF-12 is therefore only partially met and ADR-7 must be revisited (possibly a hybrid: adapter commands Hold before going silent, + an explicit degraded-estimate behaviour) before relying on it.

These do not block banking the make-safe FLOOR (vehicle stops instead of flying on, REQ-SAF-10), per owner decision 2026-11-25.

## Consequences
- The swarm_px4_adapter gains a gated-input watchdog + fallback-request handling (a WP-04 amendment / dedicated safety-closure WP). REQ-SAF-10/12 then hold end-to-end; an integration test asserts: gate stops → within the timeout PX4 leaves Offboard and holds/descends, and the vehicle does NOT continue to the old goal.
- The exact PX4 reaction (position-hold vs land) depends on the native failsafe params (WP-01 defaults), which stay untouched (REQ-SAF-11).
- Later WPs may layer Option C on top for a nicer recovery without changing this make-safe floor.

## Sources
- PX4 Offboard mode / COM_OF_LOSS_T, COM_OBL_RC_ACT: https://docs.px4.io/main/en/flight_modes/offboard.html ; PX4 safety/failsafe config: https://docs.px4.io/main/en/config/safety.html (verify against the pinned v1.16.2). Empirical: WP-04 AC4 (killed Offboard stream → nav_state 2 in ~1.0 s) and px4_failsafe_params.log.
