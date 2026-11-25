# H5 Decision — WP-10 Manual Leader takeover

- **Decider:** Opus (coordinator, owner away) · **Date:** 2026-11-25
- **Decision:** MERGE (review ACCEPT, packet 9912c0f)
- **Rationale:** Manual-takeover path works and — critically — **manual cannot bypass the safety gate** (confirmed: gateway/shaper/mapper publish no PX4 or gated topics; a direct injection to cmd/manual_leader at x=200 is gate-rejected). AC1 (39 unit tests), AC2 (leader +11.56 m under manual, scout 0.055 m drift, toggle-back OK), AC3 (ceiling clamp 51.5→50.00, geofence reject, deadman→HOLD 0.508 s) PASS from logs; AC4 (physical gamepad) SKIPPED acceptable (no controller; direct-OperatorRequest path proves the gateway).
- **Merge SHA:** e7d0cf5.
- **P0 accommodations accepted ([ENG], in docs/05):** D-P0-5 velocity_shaper (velocity→short-lead position; gate clamps); D-P0-6 REQ-SAF-7 off for the demo (only that check short-circuits; ceiling/geofence/clearance/bands stay on).
- **[OPEN] follow-ups (production):** native TYPE_VELOCITY through gate+adapter; timestamped operator heartbeat for the deadman (currently arrival-time, ~0.5 s vs REQ-PAD-4 100 ms); OperatorAck forwarded-not-applied; gateway/supervisor shared hold topic. **Ceiling transient overshoot** (vehicle ~50.07–50.18 m vs clamped 50.00 setpoint — bounded PX4 tracking, not a bypass) → ties to the existing ceiling-inset [OPEN] (WP-05 F6): the gate should clamp with a small inset so the actual vehicle stays ≤50 m.
- **Unblocks:** the P0 manual-takeover demo; combined with WP-P1 autonomy → full prototype.
