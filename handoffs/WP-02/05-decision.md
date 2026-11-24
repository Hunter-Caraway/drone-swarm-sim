# H5 Decision — WP-02 (brief r1)

- **Decider:** Opus (coordinator) · **Date:** 2026-11-24
- **Decision:** MERGE
- **Rationale:** Review packet `42158c2` returned ACCEPT. All ACs PASS; exact doc 01 v0.2 §10 conformance confirmed; `[OPEN]` rosidl facts confirmed by building all 21 msgs + srv + action in the real Jazzy generator; vocabulary and exclusions clean. The one review finding (MapDelta layer enum vs REQ-MAP-1) was resolved pre-freeze per owner decision: extended to LAYER_OCCUPANCY/HEIGHT/EXPLORED/VISIBILITY (REQ-MAP-1) + LAYER_THERMAL_HAZARD ([ENG]); full test re-run green.
- **Merge SHA:** merged into master at `b1673b5` (branch HEAD e359308).
- **Doc updates made:** none to doc 01 §10 (interface matches as written). MapDelta layer constants now realize REQ-MAP-1's four export layers.
- **Follow-ups / new WPs:**
  - **`src/swarm_interfaces` is now FROZEN** (hard rule 5). Any change needs an amendment brief.
  - MapDelta LAYER_THERMAL_HAZARD is [ENG] beyond REQ-MAP-1 — note for the mapping WP.
- **Unblocks:** every package that depends on the interfaces (mapping, localization, planner, mission, authority, HUD, adapter).

---
## Amendment WP-02a decision (2026-11-24)
- **Decision:** MERGE (coordinator-verified; additive-only interface amendment, not a separate review cycle).
- **Rationale:** WP-04 exposed the missing control-chain messages. WP-02a adds Setpoint, VehicleCommand, VehicleCommandAck — 101 insertions, 0 deletions, no existing message changed; colcon build+test green; conformance test fails-on-missing (verified). Diff matches the amendment brief verbatim.
- **Merge SHA:** 958117d.
- **swarm_interfaces is RE-FROZEN** with the three new messages. Further changes need another amendment brief.
- **Follow-up (nit):** test_interfaces.cpp not extended to instantiate the new types (C++ generation confirmed via generated headers + Python tests only). Low risk; add when the C++ consumers (adapter is Python; a future C++ node) land.
