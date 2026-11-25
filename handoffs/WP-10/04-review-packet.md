# H4 Review Packet (S3) — WP-10 Manual Leader takeover (operator gateway)

- **Reviewer:** Opus 4.8 (high), independent S3 — reviewer does not edit code (rule 6).
- **Branch:** `t3/wp-10-manual-leader-takeover` @ `22bdb7a` · **Base:** `e55e849`
- **Inputs read:** AGENTS.md (rules 2/3/3a/5), docs/05-prototype-plan.md (D-P0-5/6, master), docs/01 §11 (REQ-PAD, REQ-HUD-10), WP-10 01-brief / 02-impl-report, `src/swarm_operator/**`, `src/swarm_safety/{rules,gate_node,arbiter_node}.py`, `scripts/tests/wp-10.sh`, and `handoffs/WP-10/logs/**` (both runs). Evidence re-derived from the committed logs/CSVs; I did **not** re-run SITL — the committed evidence is internally consistent and sufficient.
- Simulation results only; not real-world flight validation.

---

## Verdict: **ACCEPT** (for P0)

No blocking (important) findings. The critical safety property holds, all ACs are satisfied, the two P0 accommodations (D-P0-5, D-P0-6) are sound and correctly scoped, and the manual-path gaps are bounded, fail-safe, and documented as `[OPEN]`. Findings below are nits / production follow-ups.

## Critical property — **Manual CANNOT bypass the safety gate: CONFIRMED**

Traced end to end in code and corroborated in logs:

- **swarm_operator publishes no PX4 topic and no gated setpoint.** By direct read of every publisher:
  - `gateway_node.py` → `/operator/ack`, `/<leader>/cmd/mode` (String), `/<leader>/cmd/supervisor_hold` (Bool), `/<leader>/cmd/manual_velocity` (Setpoint `TYPE_VELOCITY`). All arbiter *inputs* or mode/hold controls — none is `/fmu/*`, `cmd/arbitrated`, or `cmd/setpoint_gated`.
  - `shaper_node.py` → `cmd/manual_leader` only (an arbiter input), in the leader's own namespace (relative topics, rule 4).
  - `mapper_node.py` → `/operator/request` only.
  - No node in the package touches `/sim/*`, `/fmu/*`, truth, or another drone's namespace.
- **Full chain:** gateway → `cmd/manual_velocity` → velocity_shaper → `cmd/manual_leader` → `command_arbiter` (forwards only in MANUAL_LEADER) → `cmd/arbitrated` → `safety_gate` → `cmd/setpoint_gated` → `swarm_px4_adapter` → PX4. Only the adapter talks to PX4 (rule 3 intact).
- **The shaper enforces nothing itself** (`shaping.py`): it latches zero axes and never clamps to ceiling/fence — the gate does. Confirmed against D-P0-5's requirement.
- **Logs prove the gate is the authority:** gated-from-manual provenance `MANUAL_LEADER … velocity_shaper … safety_gate` (flight.log `manual_forward`); a manual setpoint z 51.51 → **gated z max 50.00** (REQ-SAF-3 CLAMP); manual setpoint x 79.5 → **gated x max 77.73** (REQ-SAF-5 REJECT); a **direct** `Setpoint` injected onto `cmd/manual_leader` at (200, y, z) is REJECTed by the gate (REQ-SAF-5), i.e. even bypassing the gateway cannot bypass the gate.

## AC matrix

| AC | Verdict | Evidence (re-derived) |
|---|---|---|
| **AC1** unit (validation/mapping/deadman) | **PASS** | `ac1_unit_node.log`: `Ran 39 tests … OK`. Covers mode strings, velocity payload + Meta (`valid_until − measurement_time` = 0.5 s), HOLD→Bool, over-limit/non-finite/unsupported rejections, deadman expiry + fresh-press, nothing to `/uav_2`, synthetic `Joy`→mapper→gateway. |
| **AC2** SITL leader-under-manual | **PASS** | `flight.log`: `manual_forward` +11.56 m along heading / 0.04 m cross, 154/154 accepted, 140/140 gated, source MANUAL_LEADER; yaw 88.4°, forward-after-turn 8.45 m, strafe 6.92 m; toggle-back acked, autonomy then flies, velocity rejected "not in MANUAL_LEADER"; **scout** max drift 0.055 m / 907 samples, 0 operator msgs, no manual publisher. Positions are adapter `status` (PX4 estimator), not truth. |
| **AC3** SITL safety (can't bypass) | **PASS** | `flight.log`: ceiling — gated z 50.00, 10× REQ-SAF-3; geofence — gated x 77.73, vehicle max x 76.35 stationary while pushed, 22× REQ-SAF-5; direct-injection REJECT; over-limit 25 m/s rejected at gateway; **deadman release → HOLD 0.508 s, 0 manual setpoints after, max travel 2.15 m**; operator HOLD refuses the held stream (0/135) then fresh press moves 5.15 m; no adapter fallback. `wp10_safety_events_flight.csv`: 58×SAF-3, 26×SAF-5, 26×SAF-9, 420×SAF-10. |
| **AC4** gamepad | **SKIPPED (acceptable)** | `ac4_gamepad.log`: no `/dev/input/js*`; launch correctly started no gamepad nodes. Mapper covered by unit + synthetic `Joy`. The direct-OperatorRequest path exercises the whole gateway, so the AC4 skip does not leave the gateway unverified. |
| default-chain probe | PASS | `probe.log`: with REQ-SAF-7 **enforced** the chain rejects velocity-type (REQ-SAF-9) and leader horizontal motion (REQ-SAF-7) → both proves the default is safe/strict and why the P0 relaxation is needed. |
| LINT / REPO_VOCAB | PASS | `lint.log`: vocab clean, truth-lint clean, px4-lint clean, **interfaces unchanged since e55e849**. |

Two full runs (run1_* and unprefixed) agree. AC1–AC3 PASS both runs.

## D-P0-5 (velocity_shaper) — **SOUND**

- **Conversion:** setpoint = own estimated pose + heading-relative velocity × lead (`shaping.py`), leads 1.05 s XY / 1.0 s Z / 0.4 s yaw `[ENG]`, basis PX4 `MPC_XY_P 0.95` / `MPC_Z_P 1.0` (cited to image PX4 source). Lead is **bounded**: ≤ 3 m/s × 1.05 s ≈ 3.15 m horizontal, ≤ 1.5 m vertical ahead of the current estimate — recomputed from the live pose each tick, so it **cannot integrate/run away**.
- **No runaway if input stops:** the shaper is event-driven (one output per fresh input); silence upstream → silence downstream → arbiter `cmd_timeout` (0.5 s, REQ-SAF-10) → HOLD. Observed: 420 REQ-SAF-10 timeout events and HOLD 0.508 s after the last request. Ties correctly to the deadman.
- **Gate still clamps the result:** confirmed in code (shaper clamps nothing) and logs (gated z/x clamped/rejected).
- **~20% low speed is cosmetic:** steady ≈1.6 m/s for a 2.0 command (position-loop tracking of a short lead). It only *under*-drives, never over-drives, and the envelope is enforced on position regardless — not a safety issue. Documented `[OPEN]` for production (native `TYPE_VELOCITY` through gate+adapter).
- Stale/expired/unstamped velocity, missing own-pose, or `no_position_estimate` → shaper drops the command (`shaper_node.py::_velocity`), failing safe.

## D-P0-6 (REQ-SAF-7 OFF for demo) — **CORRECTLY SCOPED**

- **Default ON:** `p0_manual.launch.py` declares `enforce_leader_admissible` default `'true'`; only the test/README pass `false`, and the launch logs a `PROTOTYPE (sim only)` line when disabled. Matches D-P0-6.
- **Off disables REQ-SAF-7 only — verified in `rules.py`:** `check_leader_admissible` returns early iff `not cfg.enforce_leader_admissible` (line 266). Ceiling (REQ-SAF-3, 294), bands (298), **geofence (REQ-SAF-5, 307)**, clearance (REQ-SAF-4/8, 310), separation (REQ-SAF-6) are independent and stay active. AC3 confirms ceiling and geofence still clamp/reject with the flag off. The relaxation does **not** open the envelope.
- **Documented:** raised in impl-report §0 as a coordinator decision; now recorded as accepted in master `docs/05` D-P0-6 `[ENG]` with the swarm_envelope re-enable follow-up `[OPEN]`. (The branch's own `docs/05` predates the entry; the merge target carries it — loop closed.)

## Deadman adequacy for P0 — **ACCEPTABLE as `[OPEN]`, not a finding**

`OperatorRequest` has no timestamp/sender (frozen interface), so freshness is arrival time at the gateway and the MANUAL_VELOCITY stream *is* the deadman. A silent/disconnected sender → arbiter timeout → HOLD in ≈0.5 s (measured 0.508 s). This is **above REQ-PAD-4's 100 ms command-response target**, but it is bounded, deterministic, and fails to HOLD. For a labeled sim prototype with an operator actively holding the deadman, acceptable. Documented `[OPEN]` in impl-report §4(1,5) and master `docs/05` manual-path follow-ups (production needs a timestamped operator heartbeat). Confirmed documented.

## Rule compliance

- **Rule 2 (vocabulary):** clean — grep of `src/swarm_operator/` finds no target/engage/eliminate/neutralize/pursuit; truth-lint/vocab-lint clean.
- **Rule 3a (no sim truth):** gateway/shaper/SITL test read own `status` (estimator) and `active_source` only; no `/sim/*`, `/clock`, model/pose truth. "truth" appears only in comments asserting its absence.
- **Rule 5 (frozen interfaces):** `lint.log` = "interfaces: unchanged since e55e849"; OperatorRequest/OperatorAck/Setpoint/DroneStatus consumed only.
- **Rule 6:** reviewer edits only this packet.

## Findings

| # | Sev | Where | Finding / disposition |
|---|---|---|---|
| F1 | nit | `handoffs/WP-10/02-impl-report.md` AC3 ("estimator max 50.01 m"); PX4 tracking | The **setpoint** clamp to 50.00 m is solid, but the **vehicle** transiently overshoots the ceiling: `wp10_trace_flight.csv` shows uav_1 z peaks ≈50.07 m during the manual ceiling test (~t 220) and **≈50.18 m at t≈269 under the AUTONOMY stand-in** — above the report's stated 50.01 m. This is bounded PX4 position-tracking overshoot of a clamped setpoint (ceiling is a setpoint clamp, not a hard barrier; PX4 native failsafes remain underneath), not a gate bypass. Recommend the report state the ceiling as "setpoint clamped to 50.00 m; small tracking overshoot (~0.1–0.2 m) in aggressive climb-into-ceiling." No code change required for P0. |
| F2 | nit `[OPEN]` | gateway/shaper deadman | Stop latency ≈0.5 s vs REQ-PAD-4 100 ms; release overshoot ≈2.15 m @2.5 m/s. Already documented `[OPEN]` (impl §4, docs/05). Accepted for P0; production needs a timestamped heartbeat + stopping-distance budget. |
| F3 | nit | `gateway_node.py` / `mapper_node.py` use `time.monotonic()`; arbiter `cmd_timeout_s` uses sim time | Mixed clocks: the operator-side deadman is wall-clock (intentional — a real device ignores sim time) while the arbiter timeout is sim time. Under RTF < 1 the effective stop could stretch relative to sim seconds. Not observed to misbehave (measured 0.508 s). Note for production / real-time demos. |
| F4 | nit `[OPEN]` | `gateway_node.py` ack | Ack = "forwarded", not "applied" (arbiter publishes no mode); mode can diverge on restart. Documented `[OPEN]` (impl §4(2), docs/05). Acceptable for P0. |

No important or pre-existing-blocking findings.

## New concern

None beyond F1–F4. One observation for the P0 integrator (not a WP-10 defect): the test harness publishes a raw `cmd/manual_leader` for the bypass probe (testers/harness may write topics); in the live demo nothing but the shaper should publish that topic — the WP-06-live topic guard the HUD review asked for covers the operator side.

## Disposition summary

- **ACCEPT** WP-10 for P0. Manual input is validated, typed, acked, and **cannot bypass the safety gate** (confirmed in code + logs).
- **D-P0-5** sound (bounded lead, fail-safe on input loss, gate clamps result, slow-speed cosmetic). **D-P0-6** correctly scoped (default ON; off disables REQ-SAF-7 only; ceiling/geofence/clearance intact). Both accepted-for-P0; production follow-ups tracked `[OPEN]`.
- Manual-path `[OPEN]` items (no request timestamp/heartbeat, ack-not-applied, shared hold topic, ~0.5 s stop vs 100 ms, speed ~20% low) are documented and acceptable for a labeled sim prototype.
- Suggest the coordinator fold F1's wording into the impl report at merge; not merge-blocking.
