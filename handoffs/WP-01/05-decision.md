# H5 Decision — WP-01 (brief r1)

- **Decider:** Opus (coordinator) · **Date:** 2026-11-24
- **Decision:** MERGE
- **Rationale:** Review packet `3a87f7a` returned ACCEPT. All four ACs and host gates (a) GPU/EGL and (b) networking re-derived PASS from raw logs; gate (c) controller SKIPPED (no controller attached), which r1 permits. XRCE `v2.4.3` / PX4 `v1.16.2` / px4_msgs `release/1.16` pairing validated end-to-end (24 topics bridged + hover). No blocking findings.
- **Merge SHA:** merged into master at `b1673b5` (branch HEAD 3a87f7a / code fa0b606).
- **Doc updates made:** none (reviewer/tester identity updates already on master: f20b167, 6d6b162).
- **Follow-ups / new WPs:**
  - **F1 (major, carry-forward):** GPU renderer unconfirmed — may be llvmpipe software fallback (NVIDIA EGL dri2 failure in logs). **Confirm the render device before ADR-8 (performance budgets) and any gpu_lidar/thermal WP.**
  - **F5:** controller gate (c) must be re-run with an Xbox controller attached before WP-10 (gamepad) relies on it.
  - XRCE "PX4 recommends v2.4.3" doc provenance remains [OPEN]; pin is PROVISIONAL in docker/versions.env.
  - GCS-heartbeat stub present and wired; masks real data-link-loss behaviour — input to WP-04 / REQ-SAF-11.
- **Unblocks:** WP-04 (safety chain), and container baseline for all later sim WPs.
