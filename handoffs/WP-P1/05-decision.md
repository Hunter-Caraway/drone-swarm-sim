# H5 Decision — WP-P1 Prototype autonomy (coordinated patrol)

- **Decider:** Opus (coordinator, owner away) · **Date:** 2026-11-25
- **Decision:** MERGE (review ACCEPT, packet f0c7921)
- **Rationale:** Autonomous coordinated patrol delivered entirely through the safety chain. **Rule 3a PASS** (autonomy reads only the plan, the geofence, and the vehicle's own pose estimate — no /sim/*, world SDF, or truth YAMLs; clearance-check script is eval-only, not imported by any runtime node). AC1 28 unit tests; AC2 75 s patrol, leader ~35 m/scouts ~15 m, 1500→1500 gated PASS/vehicle, 0 safety events, 0 gate rejects in MISSION, phase MISSION, separation ≥24.7 m, only px4_adapter on fmu/in/*; AC3 manual coexistence; AC4 both make-safe layers (gate HOLD on autonomy loss, adapter watchdog on gate loss). Gate rule logic untouched (D-P0-6/7 via launch args only).
- **Merge SHA:** a432c34.
- **Carry-forward for WP-06-live:** the HUD must read **/uav_N/agent/status** (phase relay), not /status (adapter still reports TAKEOFF, F2).
- **Top residual risk to foreground before any witnessed demo:** with require_map off (D-P0-7), there is NO runtime obstacle protection even in manual flight — the patrol is clear only because its areas were chosen clear. Keep the demo in open space; a production clearance check needs a live map (WP-11).
- **[OPEN] (prototype limits):** no runtime separation enforcement (no peer feed); no recovery after a fallback latch; landing in place; safe-default launch not flown. Manual leader now band-clamped 30–40 m in MISSION (intentional).
- **Unblocks:** WP-06-live HUD, then the P0 demo + recording.
