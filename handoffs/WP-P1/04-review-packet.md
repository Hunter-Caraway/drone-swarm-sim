# H3 Review Packet — WP-P1 prototype autonomy (coordinated patrol)

- **Reviewer:** Opus 4.8 (S3, independent) · **Branch:** `t3/wp-p1-coordinated-patrol-autonomy` @ `2123d70` · **Base:** `e7a4323`
- **Inputs read:** AGENTS.md (rules 2, 3, 3a, 3b, 4, 5), `docs/05-prototype-plan.md`, doc 01 §6, brief `01-brief.md`, impl report `02-impl-report.md`, `src/swarm_agent/**`, `scripts/tests/wp-p1.sh`, `scripts/tests/wp_p1_clearance_check.py`, and both committed runs' logs (`logs/run{1,2}_*`, `flight.log`, `ac1_unit.log`, `lint.log`).
- **Method:** static read + targeted greps of the autonomy package; verdict from the committed evidence of two clean `scripts/test_wp.sh WP-P1` runs (not re-run — evidence is detailed, internally consistent across both runs, and the harness carries its own rule-3a/3/4/5 lint which passed).

## Verdict: **ACCEPT**

Prototype-grade coordinated patrol (D-P0-1/2) delivered entirely through the safety chain. All ACs pass in both committed runs; all hard rules hold; opens are documented and correctly scoped as prototype limitations. Reviewed as prototype autonomy per the owner-away P0 directive — not blocked on "not real exploration." No code changes requested. Not merged (per task).

## RULE 3a verdict (the critical check): **PASS — autonomy reads NO simulator truth.**

The runtime autonomy nodes read only (a) the declared patrol plan `config/p0_patrol.yaml`, (b) the geofence `swarm_world/config/boundary.yaml` (a fence/mission-geometry file, not world truth — consumed via `patrol.load_fence` into a `rules.Config`), and (c) the vehicle's **own** pose estimate from the adapter's `DroneStatus` on the relative `status` topic.

- `patrol.py` (geometry/follower): inputs are plan + fence + supplied pose. No ROS, no file I/O beyond the plan/fence YAMLs.
- `supervisor.py` (state machine): pose is passed in; no I/O at all.
- `agent_node.py`: subscribes `status`, `adapter/ack`, `cmd/mode`, `cmd/active_source`, `agent/command` — all **relative** to `/uav_N` (rule 4). No `/sim/*`, no world SDF, no truth YAML.
- `relay_node.py`: republishes the adapter `status` with phase/mode; no new source.

Confirmed by grep: the only `world`/`truth`/`sdf` strings under `src/swarm_agent/{swarm_agent,launch,config}` are comments asserting that no world model is read, plus the `boundary_yaml` geofence path. The harness's own **`truth-lint: clean`** (`lint.log`, scanning for `/sim/`, `gazebo_msgs`, `ground_truth`, `.sdf`, `swarm_world/worlds`, `gps_zones`, `thermal_sources`, `landmarks.yaml`) passed in both runs.

`scripts/tests/wp_p1_clearance_check.py` **does** read the world SDF — but it is an EVALUATION-only tool (like `swarm_eval`): grep for importers/callers returns **NONE** in `src/`; it is invoked only as a separate harness step (`wp-p1.sh` lines 29, 66), header and `p0_patrol.yaml` both document it as non-autonomy. Confirmed clean.

## AC matrix (both committed runs, exit 0)

| AC | Result | Key evidence (run 1 / run 2) |
|---|---|---|
| AC1 unit | PASS / PASS | 28 tests, **0 skipped**, OK (`ac1_unit.log`): geofence/R_bound/band-per-role/≥8 m route+column separation, validator rejects bad plans, follower laps vs the real `swarm_safety.rules` (every setpoint PASS, no event), supervisor transitions incl. airborne-arm-refusal-reports-no-phase, no-setpoint-without-pose, manual-pauses-leader-only. Plan clearance 18.2/10.1/9.0 m. |
| AC2 SITL | PASS / PASS | 3 vehicles arm→takeoff→patrol 75 s (≥60); leader 34.98–35.02 m (band 30–40), scouts ~15 m (band 10–20); **1500→1500→1500** autonomy→gated→gated-PASS per vehicle; **0** safety events, 0 outside-fence, 0 ceiling events, **0 gate rejects in MISSION**; phase=MISSION(1); min airborne separation 24.7/25.2 m. Topic graph: `cmd/autonomy`←swarm_agent only, `cmd/setpoint_gated`←safety_gate only, `fmu/in/*`←px4_adapter only. |
| AC3 SITL | PASS / PASS | MANUAL_LEADER → leader autonomy setpoints after toggle = **0**, source HOLD, state `PATROL MANUAL_PAUSED`; manual drives leader 16.7 m along heading, 160/160 gated; scouts keep patrolling (0 events); toggle back → rejoin in 10.3/10.1 s; separation held ≥23.3/24.1 m. |
| AC4 SITL | PASS / PASS | (a) leader `agent` kill → autonomy stops 0.008 s, gate REQ-SAF-10 HOLD, **PX4 stays Offboard**, phase still MISSION. (b) then leader `gate` kill → adapter `fallback_active reason=gated_setpoint_stale`, PX4 nav_state 4 Hold, failsafe, span 0.05/0.06 m. (c) scout `phase_relay` kill **mid-patrol at 2.26 m/s** → gate REQ-SAF-12 failed-hold → adapter `reason=fallback_request` → PX4 Hold; last setpoint +1.048 s, 5.4/5.5 m travel. Other scout unaffected. |
| LAND | PASS / PASS | all three land/disarm; agent land-path reaches LANDED. |
| EVAL clearance | PASS / PASS | flown samples >9 m AGL: min 9.67/9.88/8.07 (r1), 8.71/9.89/7.93 (r2), all ≥5.5 m (eval-only). |

**AC4 wording note (not a defect):** the brief's "kill autonomy stream → adapter watchdog → PX4 Hold" is split correctly by the implementer: killing autonomy alone does *not* trip the adapter watchdog — the **gate holds first** and PX4 stays Offboard (the make-safe floor's upper layer). The watchdog trips when the **gate** is lost. Both layers are exercised and reported. The make-safe floor is intact under autonomy. This is the honest, correct behaviour of the merged chain.

## Brief verification points

3. **Phase relay — SOUND.** `phase_relay` is a separate process republishing the adapter `DroneStatus` with the supervisor's real phase and control mode; pose/health/meta-times copied unchanged, event-driven (one out per adapter status) so a stalled adapter stays stalled downstream (REQ-ENV-4). The gate's `status` input is remapped to `agent/status` by `p0_patrol.launch.py` (launch wiring only). Separation of the relay from the agent is deliberate and tested (AC4: if the agent dies the gate keeps its pose feed and holds; if the relay dies the gate loses pose → HOLD_FAILED → adapter watchdog → PX4). **Downstream caveat confirmed and flagged:** the adapter's own `status` still reports TAKEOFF (F2); the HUD (WP-06-live) and any other phase consumer MUST read `/uav_N/agent/status`, or they will show the wrong phase. This is documented in `02-impl-report.md` and `README.md`. → Carry-forward note for WP-06-live.

4. **D-P0-6/7 via launch args only — CONFIRMED.** `safety_gate` rule logic unchanged: `git diff master...HEAD -- src/swarm_safety` is empty; `require_map` and `enforce_leader_admissible` are **pre-existing** gate params (`rules.py` defaults True fail-safe; `gate_node.py`). `p0_patrol.launch.py` defaults both **true** (safe); `p0_demo.launch.py` is the only place they go **false**, and it does nothing else. Ceiling (50 m), mission-phase bands, geofence, command timeouts and PX4 failsafes remain enforced.

5. **Opens — documented and correctly scoped (none mis-filed).** All six are [OPEN] in `02-impl-report.md §Known gaps`:
   - No runtime obstacle/clearance check with `require_map:=false` — approved D-P0-7; clearance by construction + eval-checked. **Top residual risk (see below).**
   - No runtime separation enforcement (no peer feed; `swarm_comms` unbuilt) — by-plan only; bands keep ≥10 m vertical leader↔scout. Prototype limitation.
   - No recovery after fallback latch — prototype limitation.
   - Landing in place (not via operator gateway); a land in transit could be over rubble — prototype limitation.
   - Relay-death ~1 s residual-motion window (measured 1.048 s, 5.4–5.5 m) — consistent with the AC4(c) evidence; prototype limitation, within the existing stopping-distance envelope.
   - Safe-default launch not flown in SITL — covered by AC1 (defaults + real gate rejecting a no-map setpoint). Acceptable.

6. **Vocabulary / interfaces / PX4 — CLEAN.** Rule 2: no target/engage/eliminate/neutralize/pursuit in `src/swarm_agent` or the new scripts (grep clean; the only hits are the exclusion line in the brief and the vocab-check regex itself). Rule 5: `src/swarm_interfaces` unchanged since base (`interfaces: unchanged`); all message types consumed read-only. Rule 3: `px4-lint: clean` and the AC2 topic graph show only `px4_adapter` on `fmu/in/*`. Rule 4: `namespace-lint: clean` — every pub/sub is relative; inter-drone traffic is not touched.

## Findings

| # | Sev | File:line | Finding | Disposition |
|---|---|---|---|---|
| 1 | info | `src/swarm_agent/launch/p0_demo.launch.py` (D-P0-7 effect) | With `require_map:=false`, **nothing checks obstacle clearance at runtime for manual flight either** — the operator in MANUAL_LEADER is unprotected from structures (terrain clearance only). This is the single largest residual risk in the demo. It is an approved P0 decision and is explicitly documented in the launch docstring and report; raising it here so the owner weighs it before any crewed/witnessed demo. | ACCEPT as documented [OPEN]; recommend WP-06-live HUD surface a prominent "no obstacle protection" banner when `require_map` is off. |
| 2 | info | `02-impl-report.md:60` / AC3 clamp evidence | **Behaviour change vs WP-10:** because phase is now MISSION, manual-leader altitude is clamped to the 30–40 m band (REQ-SAF-1), so the operator can no longer reach the 50 m ceiling or descend below 30 m during a mission. This is a *tightening* (more conservative), intentional, and documented — not a regression. | ACCEPT; note for the operator/HUD docs so pilots aren't surprised by the clamp. |
| 3 | info | repo-wide (`lint_repo_vocab.log`) | `check_vocabulary.sh` flags `docs/05-prototype-plan.md:22` ("…100 ms **target**"), outside WP-P1 scope. Reported INFO by the harness. Already fixed on `master` HEAD `32deb82` ("target → response budget"); this branch is based on `e7a4323` (behind that commit). | No action for WP-P1; resolves on merge/rebase. |

No correctness, safety, or rule findings against WP-P1 code. Merge is clean: `git diff master...HEAD` is **all additions** (17,591 insertions, 0 deletions, no shared-file edits), so a merge/rebase onto current `master` picks up the vocab fix without conflict.

## New concerns

None beyond the documented opens. For the next WP (toward P0 demo readiness), the priority ordering of the opens is unchanged from the report; the obstacle-protection gap (Finding 1) is the one to foreground operationally since it extends to manual flight.

## Rule-3a confirmation (restated for the final answer)
**Autonomy reads no simulator truth.** Waypoints come from mission geometry (plan + geofence) and the vehicle's own pose estimate; the world-file reader is the eval-only `wp_p1_clearance_check.py`, imported by nothing in `src/swarm_agent`.
