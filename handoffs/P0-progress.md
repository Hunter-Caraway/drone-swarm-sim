# P0 prototype — progress log (coordinator, owner away)

Target: autonomous patrol + manual leader takeover + live HUD + recording. Plan: docs/05-prototype-plan.md.

## Status
- 2026-11-25: owner handed over; plan written. Pipeline: WP-23 (SITL hardening) running → WP-04b make-safe floor → WP-10a/WP-10 (gateway + manual) → WP-P1 (prototype autonomy) → WP-06-live → P0 integration + recording.

## Done
- B1, B2 merged. ADR-3/6/7/11 decided.
- P0 DEMO MERGED (b29962e): recorded autonomous patrol → manual takeover → back; browser keyboard controls; localhost binding; RUN-ME. **P0 PROTOTYPE COMPLETE.**
- WP-06-live HUD MERGED (b8052af): live rosbridge render of the 3-vehicle patrol, mode indicator, safety-event feed, runtime publish guard + bridge allowlist. rosbridge host port 9091, web 8080.
- WP-P1 prototype autonomy MERGED (a432c34): swarm_agent supervisor + coordinated patrol; 75 s autonomous flight, 1500/1500 gated PASS/vehicle, 0 safety events; manual coexistence; both make-safe layers. Rule 3a PASS.
- WP-10 Manual Leader takeover MERGED (e7d0cf5): swarm_operator gateway + velocity_shaper + gamepad mapper; manual flies the leader through the gate, cannot bypass; keyboard/OperatorRequest path verified (no controller on host).
- WP-04b make-safe floor MERGED (3f120c0): adapter watchdog + COM_OBL_RC_ACT=5 Hold; REQ-SAF-10 closed end-to-end (3/3 green). REQ-SAF-12 partial (opens tracked).
- WP-23 SITL hardening MERGED (aaf1787): FASTDDS UDPv4 (no leftover /dev/shm), wait helpers, PX4 battery-stall detector (recovered a real stall); 5/5 smoke runs green; WP-04/05 scripts pass.

## P0 COMPLETE (2026-11-25)
- All steps merged. Deliverable: handoffs/P0-demo/ (p0_demo.mp4/.gif, p0_trace.png, RUN-ME.md). Autonomous backstop DISABLED (goal met; conserving owner's shared usage; re-enable or say 'continue' to proceed to the safety-closure follow-ups / next batch).

## Decisions taken (owner away)
- P0 scope D-P0-1..4 (see plan). More as they arise.

## Open/blocked
- Controller: manual takeover built with gamepad-if-present + keyboard/browser fallback (owner's physical pad state unknown while away).
