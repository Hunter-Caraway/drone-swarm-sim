# H5 Decision — P0 prototype COMPLETE

- **Decider:** Opus (coordinator, owner away) · **Date:** 2026-11-25
- **Decision:** MERGE P0 demo; **P0 prototype goal ACHIEVED.**
- **Merge SHA:** b29962e.
- **What's delivered (sim only):** drones patrol autonomously through the full safety chain (planner/agent→arbiter→gate→adapter→PX4); operator can take over the leader (keyboard in-browser, or Xbox gamepad if attached) while scouts keep patrolling; live HUD; make-safe floor holds (vehicle Holds on gate loss). Recording: handoffs/P0-demo/p0_demo.mp4 + .gif + p0_trace.png; launch via handoffs/P0-demo/RUN-ME.md (HUD at 127.0.0.1:8080).
- **Verified:** P0-demo AC1–AC4 pass; scope clean (no autonomy/safety/adapter/interface code changed); publish guard untouched; ports bound to 127.0.0.1.
- **New open item (track for WP-05 gate owner):** gates log a spurious REQ-SAF-12 HOLD_FAILED ("no valid pose") at patrol-stack startup before the first pose arrives — the gate should treat "no pose yet at startup" as not-ready, not HOLD_FAILED (risk: masks/clutters real HOLD_FAILED). [OPEN]
- **Carry-forwards still gating PRODUCTION autonomous flight (NOT the sim prototype):** 45 m stopping distance / no speed cap; degraded-localization fallback untested + ADR-7 correction; no runtime obstacle check with require_map off (open-space only); no runtime separation enforcement; HUD/rosbridge reachable by other containers on the Docker network (localhost-bound to the host); gamepad path untested (no controller attached); startup HOLD_FAILED above. See docs/05-prototype-plan.md + memory safety-closure-followups.
