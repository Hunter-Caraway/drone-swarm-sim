# H5 Decision — WP-06 (brief r0)

- **Decider:** Opus (coordinator) · **Date:** 2026-11-24
- **Decision:** MERGE
- **Rationale:** Review packet `dbb093f` returned ACCEPT. All three ACs re-derived PASS from raw logs + source read. REQ-HUD-10 confirmed (only output is OperatorRequest→/operator/request; no /uav_N, /fmu, setpoint, or cmd_vel publishers — rule 4 clean); vocabulary clean; REQ-HUD-2/3/4/7/8/9 present as structured stubs; scope clean; swarm_interfaces untouched. Findings are non-gating carry-forwards for a mock-data skeleton.
- **Merge SHA:** merged into master at `9bed639` (branch HEAD 34c7fe5 / code c60e4f4).
- **Doc updates made:** none.
- **Follow-ups / new WPs:**
  - **AC3 is a static text lint, not runtime enforcement** (necessary-not-sufficient for REQ-HUD-10): non-recursive, html/.mjs scanned for vocabulary only, evadable by aliasing/dynamic forms. When the real rosbridge transport lands (ADR-4), it must carry its OWN runtime topic guard (the mock gateway's throw is mock-only).
  - **Add a committed negative fixture** for the AC3 lint (inject a rogue publish → expect exit 1) so CI proves the lint fails on a violation. Most actionable test-adequacy item.
  - **Re-validate ≥30 fps with the real renderer + GPU path** (ADR-10) and with REQ-HUD-3/4 fog/overlays rendering — current 60 fps is software-rendered headless (meanWorkMs 0.24/0.48 ms is the real evidence). Ties to the open GPU-renderer question and ADR-8 budgets.
  - Move staleness thresholds (1.5 s / 5 s, [ENG]) into YAML per NFR-5.
- **Unblocks:** later HUD WPs (fog/overlays, observation/intent panels, gamepad WP-10) build on this skeleton.
