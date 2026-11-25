# H5 Decision — WP-04 (brief r1)

- **Decider:** Opus (coordinator) · **Date:** 2026-11-24
- **Decision:** MERGE (after REVISE loop 1)
- **Rationale:** r0 review (packet 64db1df) was REVISE on F1 — a bare `arm` entered Offboard and lifted off, so AC1's disarm was accomplished by the Offboard-loss failsafe (latent safety-chain bug). r1 (da4d5dd) extracted the state machine into flight_logic.py (ROS-free) with 20 unit tests: `arm` arms-on-ground only (no Offboard/liftoff), `takeoff` is the sole Offboard entry, `disarm` is clean (rejects airborne with `airborne_use_land`, never drops the stream to force it), and a sibling `land` race was fixed. r1 re-review (6239cb1) ACCEPT: F1 + F2 closed, AC1 logs show only commanded arm/disarm (test now fails AC1 if the failsafe sequence reappears), all 5 ACs + unit + airborne-disarm + land pass in 2 SITL runs, no regressions, failsafe params == WP-01 defaults.
- **Merge SHA:** 6239cb1.
- **Carry-forwards (not gating):**
  - **[OPEN] COM_DISARM_PRFLT:** PX4 auto-disarms a bare-armed vehicle after ~10 s with no takeoff — WP-05's arbiter must sequence arm→takeoff so a vehicle doesn't auto-disarm between them.
  - F3: the single-vehicle `sim_up.sh` SIM_BAT_* change is baked into the image and unverified (needs `scripts/sim build`); exercise in a WP-01 smoke check.
  - F4, F5, DroneStatus.phase polish: deferred.
  - world_derived.sdf (adds non-render sensor systems the WP-03 world omits) is a **WP-07 (sensors) carry-forward** — that WP should own folding those systems into the world.
- **Unblocks:** WP-05 (gate→adapter integration), WP-22 (eval, needs 03+04), and all later flight WPs.

---
## Amendment WP-04b decision (make-safe floor) — 2026-11-25
- **Decision:** MERGE (review ACCEPT, packet 3f120c0).
- **Rationale:** REQ-SAF-10 ("never last-command-continues") closed end-to-end: on gate loss / fallback_request the adapter watchdog stops streaming → PX4 enters Hold (nav_state 4, not Descend) in 1.24–1.46 s, vehicle stops short of the stale goal (min 22.8–27.1 m, ≥15 required); 3/3 deterministic runs on the hardened harness, 45/45 unit + 5/5 node tests. COM_OBL_RC_ACT=5 is a deliberate documented failsafe config (ADR-7); all other WP-01 failsafe params unchanged.
- **Merge SHA:** 3f120c0.
- **[OPEN] carry-forwards (tracked; gate PRODUCTION integrated autonomous flight, not the sim prototype):** 45 m stopping distance / no speed cap; PX4-side position-loss path untested so **REQ-SAF-12 only partially met**; possible WP-05 missed-takeoff-ack gate bug; a short soak should precede relying on the chain; re-run WP-05 against the new adapter. See [[safety-closure-followups]] / ADR-7 opens.
