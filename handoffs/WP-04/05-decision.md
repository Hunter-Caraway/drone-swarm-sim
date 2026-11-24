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
