# H4 Review Packet — WP-05 (command_arbiter + safety_gate), typed + SITL-integrated

- **Reviewer:** Claude Opus (independent S3) · effort high · **does not edit code/tests**
- **Branch:** `t3/wp-05-command-arbiter-safety-gate` @ `53a75b6` (merge-base `c1c7df1`)
- **Basis:** `git diff master..HEAD` (WP-05-authored files only); re-derived AC verdicts from the two committed
  `scripts/test_wp.sh WP-05` runs + `results.json`/`logs/`. SITL **not** re-run — the committed evidence is internally
  consistent, reproducible (seeds/commands recorded), and the second full run is the one committed; I relied on it and say so.

## Verdict: **ACCEPT**

All five ACs pass with reproducible evidence. The gate's and arbiter's own REQ-SAF behaviour is correct and well-tested;
no-sim-truth (rule 3a), frozen-interface, scope and vocabulary are all clean. The headline `HOLD_FAILED` end-to-end gap
(blocker #1) is a **genuine, serious system-level safety hole but is a cross-WP carry-forward, not a WP-05 defect** — it is
unfixable from WP-05's allowed paths (`src/swarm_safety/**`) and is honestly disclosed.

**ACCEPT is conditional on an explicit BLOCKING tracker (F1):** the end-to-end `HOLD_FAILED`/REQ-SAF-10/12 safety-closure
gap — and the REQ-SAF-11 native failsafe being defeated by the adapter's unconditional streaming — **must be closed before
any integrated autonomous flight is enabled.** This is a release gate on the *system*, not a change to WP-05.

---

## AC matrix (re-derived)

| AC | Requirement | Verdict | Evidence re-derived |
|---|---|---|---|
| **AC1** | Table-driven unit tests for every REQ-SAF rule incl. swept-volume clearance + uncertainty margin, overhang, phase/band | **PASS** | `test_rules.py`: 79 passed (`ac1_rules.log`). Genuinely covers SAF-3 (all phases×roles), SAF-1/2 bands (mission-only), SAF-4 swept volume + σ margin + overhang + tunnel-through + escape-not-closer, SAF-8 unknown=occupied + no-map-fail-safe, SAF-5 geofence incl. non-convex notch + R_bound, SAF-6 separation sweep, SAF-7 leader admissible (fresh/margin/hole), SAF-9 non-finite, SAF-12/10 HOLD_FAILED/HOLD, SAF-13 whole-route reject, and `test_enum_values_match_interfaces` against the frozen msgs. |
| **AC2** | Property test: no output > 50 m AGL or outside geofence | **PASS** | `test_properties.py`: 2 passed, 60k + 20k seeded cases (`ac2_property.log`); asserts `z ≤ 50`, PASS ⇒ inside fence, HOLD_FAILED ⇒ no setpoint, and that all branches were exercised (>100 each). Seeded sweep (no `hypothesis` in image) — reproducible, acceptable. |
| **AC3** | HOLD on input timeout; HOLD_FAILED when localization UNRELIABLE | **PASS** | `test_arbiter_gate.py` + `test_rules.py` (16 + rule tests): timeout ⇒ HOLD at **current** pose (not stale cmd); own-pose/loc timeout ⇒ HOLD_FAILED; UNRELIABLE ⇒ HOLD_FAILED even with fresh setpoint, never an ACT_HOLD event. Confirmed live in SITL (below). |
| **AC4** | Arbiter: exactly one source; manual cannot bypass envelope | **PASS** | `test_arbiter_gate.py`: exactly-one-source, supervisor HOLD outranks, **stale selected source ⇒ HOLD (never silent fallback to the other source)**, manual refused on scout, manual still clamped/rejected by the gate (SAF-3/5/7). |
| **AC5** | In-sim: commanded 60 m climb clamped | **PASS** | PX4 SITL `uav_2`, `ac5_sitl_check.log`/`ac5_sitl_result.json`: commanded 60 m ⇒ gated max **50.000 m**, adapter→PX4 `TrajectorySetpoint` max **50.0000008 m** (float32), **26 REQ-SAF-3 CLAMP** events; flown peak 50.017 m (1.7 cm controller overshoot, bound +0.5 m `[ENG]`). HOLD on timeout: latched **43.12 m, spread 0**, vehicle 43.12–43.14 m. HOLD_FAILED on UNRELIABLE: 9 SAF-12 events, `fallback_request=true`, **0 gated setpoints, 0 HOLD-success events**. Recovery + directed land + disarm OK. Two full runs exited 0 with no code change between them. |

Supporting: `TYPED-CHAIN` 20 passed (real nodes, controlled clock), `AC5-STANDIN` phases 0 & 3, `LINT` vocab + truth clean, `BUILD` clean.

---

## Blocker #1 adjudication — `HOLD_FAILED` has no end-to-end effect (REQ-SAF-10/12)

**Observed in SITL** (`ac5_sitl_result.json` → `hold_failed`): after UNRELIABLE is injected at z=39.86 m, the gate stops output
and `fallback_request` goes true, but over the next ~9 s the vehicle flies on to **30.06 m**, the adapter emits 159 more
`TrajectorySetpoint`s at its own last goal (30 m), **PX4 stays in Offboard and no failsafe fires**.

### (a) Is the GATE's own behaviour correct? — **YES.**
On `HOLD_FAILED` the gate (`gate_node.py:161-176`, `gate_core.py:23-42`, `rules.py:286-289/323-330`):
- emits a `REQ-SAF-12 / ACT_HOLD_FAILED` `SafetyEvent` (9 seen), publishes **no** gated setpoint, sets
  `safety/fallback_request = true`, and never reports a successful HOLD (0 HOLD-success events).
- does **not** "last-command-continue" at its own output boundary. In the *supportable*-HOLD case it actively publishes a
  hold-at-current-pose setpoint (SITL: held 43.12 m, spread 0), which is the correct REQ-SAF-10 behaviour.

This is exactly what the gate can do: when the pose estimate is untrustworthy it must not emit a position setpoint, so going
silent + requesting fallback is the correct and only safe gate action. Confirmed by `test_rules.py::test_hold_failed_*`,
`test_arbiter_gate.py::test_hold_failed_on_unreliable_*`, and the AC5 SITL HOLD_FAILED check.

### (b) Is the end-to-end failure WP-05's? — **NO. Cross-WP carry-forward (WP-04 adapter + ADR-7).**
Verified directly against the merged WP-04 adapter source (not just the implementer's claim):
- `swarm_px4_adapter/adapter_node.py:160-173` `_on_setpoint` updates `self.logic.goal` **only on arrival**; there is **no
  freshness/timeout watchdog** on `cmd/setpoint_gated`.
- `swarm_px4_adapter/flight_logic.py:199-204` `stream_goal()` re-publishes that **last** `self.goal` at 20 Hz regardless of
  gated-input staleness. So the Offboard proof-of-life never lapses ⇒ PX4's Offboard-loss failsafe (**REQ-SAF-11**, left
  active) is never triggered, and the vehicle continues to the last goal. The earlier report's "stream lapses ⇒ PX4 failsafe"
  was wrong for the merged adapter; the implementer corrected it honestly.
- `grep fallback_request` across `src/` outside `swarm_safety`: **nothing subscribes.** The ADR-7 "HOLD-unsupported
  fallback" policy is undrafted `[OPEN]`.

Both remediations live outside WP-05's file scope (`src/swarm_safety/**` only): the watchdog is a WP-04 adapter amendment,
and the fallback consumer is an ADR-7 decision. **WP-05 cannot close this gap from its allowed paths, and nothing in WP-05
itself needs to change** to do so — the gate already produces the HOLD request and the fallback signal; the system has no
consumer for them.

**Net:** gate = correct (REQ-SAF-10/12 met *at the gate*); end-to-end guarantee = **not met**, attributable to WP-04 +
ADR-7. ACCEPT WP-05 with F1 as a **blocking cross-WP carry-forward**.

---

## Findings

| # | Sev | REQ | File:line | Finding | WP-05 or carry-forward |
|---|---|---|---|---|---|
| **F1** | **important** | SAF-10/12 (end-to-end), SAF-11 | `swarm_px4_adapter/flight_logic.py:199-204`, `adapter_node.py:160-173`; signal produced at `swarm_safety/gate_node.py:176` | `HOLD_FAILED` stops the gated stream but the adapter keeps streaming its last goal with no watchdog, and no node consumes `safety/fallback_request`; PX4 stays in Offboard, vehicle flies on, native failsafe defeated. | **Carry-forward** (WP-04 + ADR-7). Blocking before integrated flight. |
| **F2** | medium | SAF-1/2, SAF-4 (terrain) | `swarm_safety/rules.py:298` (mission-only bands), `:229` (terrain-exempt phases) — correct; trigger absent | Adapter always reports `PHASE_TAKEOFF`, so the live chain never enters MISSION ⇒ preferred bands and ground-plane terrain clearance are **never active** in-flight. Ceiling/geofence/obstacle-clearance still apply in all phases. Covered by unit/stand-in only. | **Carry-forward** — needs a mission-phase owner (future WP). Gate logic is correct. |
| **F3** | medium | SAF-9 | adapter directed takeoff (does not transit the gate); gate yields at `gate_core.py:70-87` | Adapter's takeoff goal bypasses the gate (adapter self-limits 1–50 m only; no geofence/clearance check). Mitigated by WP-03 initial safe volume. Gate's `TakeoffYield` correctly stands down during takeoff. | **Carry-forward** — adapter/gate integration design (REQ-SAF-9 "all setpoints"). |
| **F4** | medium | SAF-9 (fleet choke point) | `swarm_bringup` (out of WP-05 scope); `swarm_safety/launch/safety_chain.launch.py` exists | Safety chain is not built/launched by the swarm bringup; the test wires it for `uav_2` only. The rule-3 choke point is therefore not yet enforced fleet-wide. | **Carry-forward** — bringup amendment. WP-05 provided the launch file. |
| **F5** | nit | SAF-9 | `swarm_safety/gate_node.py:168-173` | Outside takeoff the gate publishes HOLD setpoints (and emits HOLD events) even while grounded / when the adapter isn't accepting; adapter logs a warning per tick (log spam in `sitl_container.log`). Cosmetic, no unsafe effect. | WP-05-adjacent (minor). |
| **F6** | nit `[OPEN]` | SAF-3 | `swarm_safety/rules.py:294-296` | Ceiling clamps the **setpoint** exactly to 50.0 (correct); physical controller overshoot adds ~1.7 cm above 50 m in flight. Whether the setpoint ceiling needs an inset margin is `[OPEN]`. | WP-05 consideration; setpoint behaviour is per-spec. |
| **F7** | nit | SAF-9 | `swarm_safety/gate_core.py:80-87` | A gate restarted mid-takeoff (after the vehicle is armed-in-Offboard) misses the `RECEIVED` ack, won't yield, and could overwrite the takeoff goal with a HOLD. Operationally rare, takeoff is short. | WP-05 robustness edge (low). |

No **important** finding is attributable to WP-05 code.

---

## Confirmations requested

- **Fixed-hold-point:** `HoldLatch` (`gate_core.py:51-67`) latches the pose at HOLD/REJECT entry and reuses it until PASS or
  HOLD_FAILED — not re-sampled per tick. SITL: `held_z_spread = 0`. **Correct.**
- **Freshness / stale handling:** unstamped (`measurement_time=0`) ⇒ `-inf` ⇒ stale (`common.py:28-33`); expired (past
  `valid_until`) ⇒ stale (`gate_node.py:86-89`); once-seen-then-stalled localization folds into ctx age ⇒ HOLD_FAILED
  (`gate_node.py:150-151`); sim clock shared via `use_sim_time`. Fail-safe and **sound**.
- **No-sim-truth (rule 3a):** clean — the gate reads only DroneStatus (estimator), LocalizationState, peer poses **via
  `comms/in/swarm_state` (swarm_comms, satisfies rule 4)**, LeaderAdmissibleSpace, and an injected map provider. No `/sim/*`,
  no Gazebo truth. `rules.py` is ROS-free.
- **Frozen interfaces:** `src/swarm_interfaces` untouched in the diff; consumed only. **OK (rule 5).**
- **Vocabulary:** clean; no target/engage/eliminate/neutralize/pursuit in `src/swarm_safety/**` (the only hits are the brief's
  exclusion note and allow-listed PX4 `target_system`/`target_component`, which do not appear in swarm_safety). **OK.**
- **`require_map` default + map-off AC5:** default **true** = fail-safe (no map ⇒ unknown ⇒ REJECT, per REQ-SAF-8). SITL runs
  with `require_map:=false` exercise only map-independent rules; clearance-vs-real-map is a **WP-11** item. **Acceptable as
  documented.**
- Minor interpretation note (not a defect): doc 01 §6 line 157 says clearance applies "in every phase"; WP-05 exempts only the
  **ground-plane terrain floor** in TAKEOFF/LANDING (`terrain_exempt_phases`, tagged `[ENG]`) while obstacle/map clearance
  still applies. Reasonable reading of "climbing off / settling onto the pad"; flag for the §6 owner to confirm.

---

## Recommended follow-ups / new WPs (safety-closure)

1. **BLOCKING — WP-04 adapter amendment (gated-input watchdog):** when `cmd/setpoint_gated` goes stale > T, stop the Offboard
   proof-of-life stream (or command a supported hold) so PX4's Offboard-loss failsafe (REQ-SAF-11) can fire; and subscribe to
   `safety/fallback_request`. Closes the F1 end-to-end gap for REQ-SAF-10.
2. **BLOCKING — ADR-7:** decide the HOLD-unsupported fallback policy (land / RTL / let-Offboard-lapse to PX4 failsafe) and wire
   a consumer of `safety/fallback_request`. Closes REQ-SAF-12 end-to-end. Currently `[OPEN]`.
3. **Mission/phase owner WP:** publish real `DroneStatus.phase` so preferred bands (SAF-1/2) and terrain clearance activate in
   flight (F2), then add a SITL check that observes band clamping in MISSION.
4. **Bringup amendment:** build + launch `swarm_safety` for every vehicle so the rule-3 choke point is enforced fleet-wide (F4).
5. **WP-11 map integration:** supply a real occupancy/clearance provider, run with `require_map:=true`, and exercise
   clearance/geofence/separation/leader-admissible in SITL (currently unit/stand-in only; see impl-report gaps #7, #9).
6. **REQ-SAF-9 takeoff-through-gate decision (F3):** confirm the directed-takeoff-bypasses-gate design or route it through the
   gate; harden the gate's mid-takeoff restart yield (F7).

## Scope / process
Within file scope; testers-don't-edit-code and reviewer-doesn't-edit-code respected (this packet is the only artifact).
Do **not** merge on this packet alone — ACCEPT is a reviewer recommendation; the H5 merge decision owns tracking F1/#2 as
blocking carry-forwards.
