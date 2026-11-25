# H4 Review & Feedback Packet — WP-04 (brief r0) → Opus

- **Reviewer:** Opus 4.8 (S3 independent reviewer) · **Reviewed SHA:** `7980ce9` (code under test `61d6ba1`) · branch `t3/wp-04-multi-vehicle-px4-adapter`
- Re-derived from raw logs under `handoffs/WP-04/logs/`, not from the test summary. Simulation result, not flight validation.

## Verdict: REVISE
All five ACs genuinely pass and the real REQ-ID-1..4 / REQ-SAF-11 / REQ-TRUTH-1 requirements are met cleanly — identity, directed addressing, telemetry isolation, native Offboard-loss failsafe, and the sim-only battery fix all check out. The single blocking issue is **Finding F1**: the adapter's bare `arm` command enters Offboard and streams a ground setpoint, which makes PX4 detect takeoff and then *deny* the follow-up disarm; the adapter drops the Offboard stream and the disarm only "completes" because the **Offboard-loss failsafe lands and auto-disarms the vehicle** (`px4_0.log:90-99`, `px4_1.log:91-100`). This is a latent defect in the safety choke point's bottom link — uncommanded liftoff on a bare arm, disarm by failsafe, and a timing race — and should be fixed before WP-05 builds on this adapter.

## AC matrix
| AC # | Tester said | Reviewer verdict (from raw logs) | Agree? | Note |
|---|---|---|---|---|
| AC1 | PASS | PASS (requirement met) — **but see F1** | Yes | Addressing/isolation/mis-addressed rejection all clean (`ac1_directed_addressing.log:1`: `bare_fmu_topics: []`, `cross_namespace_topics` empty, `others_armed/others_acked` empty, 3 mis-addressed rejected). `disarm_completed:true` is **real but achieved via failsafe landing** for uav_1/uav_2. Manifest unit tests OK (`ac1_manifest_unit.log:9,11`). |
| AC2 | PASS | PASS | Yes | `ac2_takeoff_bands.log:1`: uav_1 34.99 m ∈[30,40]; uav_2 15.0, uav_3 15.02 ∈[10,20]; all `completed_ack:true`. |
| AC3 | PASS | PASS | Yes | `ac3_setpoint_reached.log:1`: max err 0.14/0.18/0.10 m ≤ 1.0 m tol; gated setpoints on `cmd/setpoint_gated`. |
| AC4 | PASS | PASS | Yes | `ac4_offboard_loss.log:1`: victim uav_3 nav_state 14→2 after 1.01 s, `failsafe_active:true`, `offboard_control_signal_lost_flag:true`, uav_1/uav_2 stay Offboard; `px4_2.log:98` `Failsafe activated`; test asserts failsafe params ==3 (`wp-04.sh`). |
| AC5 | PASS | PASS | Yes | `ac5_frames_unit.log`: 5 round-trip tests OK (position/yaw/quaternion/axes, 500 random each). |

## Findings
| # | Severity | File:line | REQ id | Finding | Suggested fix |
|---|---|---|---|---|---|
| **F1** | **major (gates merge)** | `src/swarm_px4_adapter/swarm_px4_adapter/adapter_node.py:144,171-177,162-167` | REQ-ID-4 / rule 3 | A bare `arm` calls `_begin_offboard`, which sets `streaming=True` + a ground-level position goal. PX4 spins up to hover-hold → **"Takeoff detected"** (`px4_0.log:92`, `px4_1.log:93`). The follow-up `disarm` is then **denied by PX4 ("Disarming denied: not landed", `px4_0.log:93`)**; the adapter has already set `streaming=False` (line 165), so the Offboard proof-of-life stops → **Offboard-loss failsafe fires** (`px4_0.log:95`) → land → "Disarmed by landing" (`px4_0.log:99`). So disarm "completes" via a safety failsafe, not a commanded disarm. uav_3 disarmed cleanly (`px4_2.log:89`) only because its disarm arrived before takeoff was detected — pure timing. | A bare `arm` should NOT enter Offboard / stream a setpoint that lifts the vehicle (e.g. arm without streaming; enter Offboard only on `takeoff`). OR make `disarm` of an armed vehicle command `NAV_LAND`/clean Offboard exit first rather than dropping the stream and relying on the Offboard-loss failsafe. Either removes the uncommanded liftoff and the race. |
| F2 | minor | `adapter_node.py:163` | — | The `disarm` airborne guard (`pose z − origin z > 0.5` → reject "airborne") is racy against PX4's land detector: a vehicle that lifted <0.5 m but is already "takeoff detected" passes the guard, gets its disarm denied by PX4, and is recovered by the failsafe (the F1 path). If it lifts >0.5 m before disarm arrives, the adapter returns `disarm_completed:false` → **AC1 would FAIL**. Same root cause as F1. | Fixed by F1's remedy; alternatively gate on PX4 land-detector / landed state, not a fixed 0.5 m. |
| F3 | minor | `docker/scripts/sim_up.sh:24` | REQ-SAF-11 | WP-01 single-vehicle path gained `PX4_PARAM_SIM_BAT_*` but is **baked into the image and was not rebuilt/exercised** in the WP-04 runs (impl report §Fix, and `03-test-report.md` ran no `scripts/sim build`). Change is sim-only and mirrors the verified multi-vehicle override, so risk is low, but it is unverified. | Rebuild image and smoke-test the WP-01 `--drones 1` path, or note explicitly as deferred. |
| F4 | nit | `src/swarm_bringup/test/test_manifest.py:12` | — | `yaml.safe_load(open(PATH))` leaks the file handle → `ResourceWarning` (`ac1_manifest_unit.log:1-3`). Test-only, harmless. | `with open(PATH) as f: yaml.safe_load(f)`. |
| F5 | nit (test evidence) | `handoffs/WP-04/logs/px4_failsafe_params.log:10,13` | REQ-ID-1 | `MAV_SYS_ID`/`UXRCE_DDS_KEY` appear only in the uav_1 block (the `px4-param --instance N` quirk); per-vehicle sysid/key are not evidenced for uav_2/uav_3 in this log. Identity is otherwise enforced in the manifest loader + namespace isolation (AC1), so this is an evidence gap, not a defect. | Query each instance's params in its own rootfs for the next run. |

## Compliance checks
- [x] **Diff within brief file scope** — two justified additions beyond the explicit list: `scripts/check_vocabulary.sh` (allow-list, required by the typed-interface px4 field names — and explicitly in this review's remit) and `docker/scripts/sim_up.sh` (+1 line, WP-01 path, see F3). `src/swarm_interfaces` **untouched** (rule 5 — frozen interface consumed only; the control-chain msgs came from the already-merged WP-02a amendment). WP-01 `scripts/sim up` path preserved (else-branch unchanged).
- [x] **Only the adapter talks to PX4 (rule 3)** — `adapter_node.py` is the sole publisher to `fmu/in/*`. The acceptance driver (`wp04_acceptance.py`) only *reads* `fmu/out/*` for verification and publishes to `adapter/command` + `cmd/setpoint_gated`; it never commands PX4. Acceptable for a test/stand-in gate (akin to `swarm_eval`).
- [x] **No simulator truth in autonomy (rule 3a / REQ-TRUTH-1)** — adapter state comes only from EKF topics (`vehicle_local_position`, `vehicle_attitude`, `vehicle_status_v1`, `failsafe_flags`, `vehicle_land_detected`); `alt_agl_m` is estimator-derived (`adapter_node.py:269`); `spawn_enu` is manifest *configuration*, not `/sim/*` or a truth YAML. Driver reads no `/sim/*` either.
- [x] **Exclusions EXC-1..4 respected** — no payload/effector, no targeting/engagement/pursuit, no real hardware, no real GNSS/radio attack. Simulated battery is sim fidelity only.
- [x] **Vocabulary check (REQ-TERM-1) clean** — ran `scripts/check_vocabulary.sh` → `vocabulary check OK`. The `target_system`/`target_component` allow-list entries are **file-scoped to `adapter_node.py` and fragment-scoped** to the two `m.target_* = ` assignment lines (standard px4_msgs/MAVLink `VehicleCommand` addressing fields, `adapter_node.py:129`). Not a blanket allow of "target" — not a loophole.
- [x] **Params documented, defaults match doc 01 / deviations recorded** — all REQ-SAF-11 failsafe params equal WP-01 defaults on all 3 vehicles (`px4_failsafe_params.log`: COM_OF_LOSS_T=1.0, COM_OBL_RC_ACT=0, NAV_DLL_ACT=2, COM_DL_LOSS_T=10, COM_RC_LOSS_T=0.5, etc.); rootfs is wiped each launch so params are airframe defaults (`swarm_sim.launch.py:45`); all new thresholds tagged `[ENG]`.

### REQ-SAF-11 / battery-fix result (scrutinized per review brief)
**Sim-fidelity only; does NOT touch or mask the real failsafes.** `SIM_BAT_MIN_PCT=100` and `SIM_BAT_DRAIN=86400` are PX4 `battery_simulator` params (`SIM_` prefix) set via `PX4_PARAM_*` env in `swarm_sim.launch.py:28,62`. They pin the *simulated* battery level; they do not change the real low-battery failsafe (`COM_LOW_BAT_ACT`, `BAT_*_THR`) or the Offboard/position-loss failsafes, which remain at WP-01 defaults (confirmed in `px4_failsafe_params.log`, all 3 vehicles, AC4 asserts ==3). Root cause of the pre-fix AC2/AC3 flake is corroborated by the before/after logs the impl report cites (repeated arm/disarm cycles latched `Preflight Fail: Battery unhealthy` → `Arming denied`; none present in this run). Caveat (not blocking): this does mask the *simulated* low-battery depletion path, but REQ-SAF-11 scope is Offboard-loss + position-loss, both untouched and demonstrated in AC4.

### Typed interface (scrutinized)
Correct. `VehicleCommand`/`VehicleCommandAck` on `adapter/command`/`adapter/ack`, `Setpoint` on `cmd/setpoint_gated` (canonical topics, `adapter_node.py:61,69,70`). `Meta` populated via `_meta()` (schema_version, vehicle_id, frame_id, measurement/publication time, sequence; `:111-114`). Wrong-vehicle rejection works (REQ-ID-4): `vehicle_id != self.vid` → `STAGE_REJECTED` `wrong_vehicle(...)` (`:138-139`), observed in `sim_container.log:38-40` and the AC1 mis-addressed block. Double safety: namespace topic + `vehicle_id` field. Ack `Meta` omits `provenance`/`valid_until` (set only on `DroneStatus`) — acceptable.

## Test adequacy
- **Strong:** AC4 is well-evidenced — it checks nav_state transition, `failsafe` flag, `offboard_control_signal_lost` flag, others-stay-Offboard, *and* asserts the three failsafe params appear exactly 3× (all vehicles) in `wp-04.sh`. AC5/AC1-manifest are deterministic unit tests. AC1 isolation checks (bare `/fmu/*`, cross-namespace leak, `others_acked`) are meaningful.
- **Weak / would miss a regression:**
  - AC1's directed arm/disarm **passes despite the F1 defect** — because it only asserts the end state (`disarm_completed`, `disarmed`), not *how* disarm happened. A reviewer-grade check would assert no `Disarming denied` / `Failsafe activated` occurs during a bare arm/disarm. As written, AC1 is also **non-deterministic** (F2): a slightly faster liftoff flips it to the "airborne" rejection branch and FAIL.
  - AC2/AC3 readings are taken ~5 s / ~3 s after the "reached" wait; the takeoff `completed` acks report lower altitudes (`sim_container.log:47-49`: 14.07/14.04/34.03 vs AC2's 15.0/15.02/34.99) — benign settle, but altitude "reached" and "held" are not separated.
  - Adapter state machine has **no unit tests** beyond `frames` (impl report acknowledges); arm/takeoff/hold/land/disarm logic is only exercised in-sim. F1 would have been caught earlier by a state-machine test.
  - `DroneStatus.phase` is hard-coded `PHASE_TAKEOFF` and link-loss phase is unset (impl report) — telemetry field not meaningfully tested.

## Interpretation of failures / anomalies
1. **Anomaly #1 (F1) — deterministic given timing, not flaky-random.** Confirmed root cause above: arm → Offboard hover → takeoff detected → disarm denied → stream dropped → Offboard-loss failsafe → land → auto-disarm. uav_1/uav_2 took the failsafe path; uav_3 disarmed cleanly only by winning the race. **Not acceptable as-is** for the safety bottom link; see F1 fix.
2. **Anomaly #2 (uav_3 AC4 failsafe)** — expected: intentional adapter kill → Offboard-loss failsafe. Correct behaviour.
3. **Anomaly #3 (exit code -9)** — expected: AC4's `pkill -9` of the victim adapter.
4. **Anomaly #4 (`failsafe_flags data writer` log match)** — benign substring match in the AC4 log grep; the real evidence (`Failsafe activated`) is present.
5. **Anomaly #5 (takeoff ack alt < AC2 alt)** — benign settle-time difference; vehicle climbs the last ~1 m within tolerance after the `reached` ack.
6. **Anomaly #6 (startup warnings: ekf2 missing data, system power unavailable, no GCS, LED open fail, timesync jump)** — normal PX4 SITL startup/bring-up noise; all clear before arming.
7. **Anomaly #7 (ResourceWarning)** — F4, test-only.
8. **Anomaly #8 (MAV_SYS_ID only in uav_1 block)** — F5, `px4-param --instance` evidence quirk, not a defect.
9. **Anomaly #9 (104 s vs "~10 min")** — the impl report's estimate was pessimistic; not a defect.
10. **Anomaly #10 (ws=9091)** — `scripts/sim` `freeport` picked the next free port (9090 busy); benign.
- **`battery warning (fast)` tone** after each `Failsafe activated` is the tone-alarm tune, not a battery fault (appears after the intentional AC4 failsafe too) — agrees with impl report.
- **`world_derived.sdf` (non-render sensor plugins appended at launch)** — known carry-forward: the WP-03 world is read-only and lacks the baro/mag systems needed for EKF; launch writes a derived SDF. Impl report flags "Sensor WPs must own this" → **WP-07 handoff**, not a WP-04 finding.

## Recommended revision items (REVISE)
1. **(must-fix, F1/F2)** Remove the uncommanded liftoff + failsafe-disarm path. Either: (a) a bare `arm` arms without entering Offboard/streaming (enter Offboard only on `takeoff`), or (b) `disarm` of an armed vehicle commands a clean land / Offboard-exit before disarming instead of dropping the stream and relying on the Offboard-loss failsafe. Make AC1's disarm deterministic and assert **no** `Disarming denied` / `Failsafe activated` occurs during a bare arm→disarm.
2. **(should) ** Add adapter state-machine unit tests (arm/takeoff/hold/land/disarm, wrong-vehicle, busy-reject) so F1-class regressions are caught off-sim.
3. **(should, F3)** Rebuild the image and smoke-test the WP-01 single-vehicle path with the new `SIM_BAT_*` env, or record it as explicitly deferred.
4. **(nice)** F4 file-handle fix; F5 per-instance param evidence next run; populate `DroneStatus.phase` from real state.

## Questions for Opus / user
- Is a bare `arm` intended to leave the vehicle *armed and in Offboard* (hence lifting off), or *armed on the ground*? The AC only requires directed arm/disarm addressing, which argues for ground-arm. Confirm the intended contract before the F1 fix, since WP-05's arbiter/gate will depend on it.
- Accept the simulated-battery pin as permanent sim config, or prefer a per-arm battery reset so the simulated low-battery path stays exercisable in later WPs?

---

# r1 re-review (REVISE loop 1) — WP-04

- **Reviewer:** Opus 4.8 (S3 independent reviewer) · **Re-reviewed SHA:** `da4d5dd` · branch `t3/wp-04-multi-vehicle-px4-adapter`
- **Scope of loop:** verify blocking finding **F1** is fixed and the refactor is sound. F3/F4/F5 were explicitly deferred (carry-forward, not in this loop).
- **Evidence basis:** committed r1 logs — run 2 in `handoffs/WP-04/logs/`, run 1 in `handoffs/WP-04/logs/r1_run1/`. I did **not** re-run SITL; the two committed runs are internally consistent, both exit 0, and now include deterministic off-SITL state-machine unit tests (20) plus per-vehicle PX4-log snapshots that make the F1 claim directly checkable. The arm/takeoff/disarm/land logic was also read directly in `flight_logic.py`. Simulation result, not flight validation.

## Verdict: **ACCEPT**
F1 is **closed**. The command state machine was extracted into `flight_logic.py` (no ROS imports) and now enforces the intended contract: a bare `arm` arms on the ground only; `takeoff` is the sole Offboard entry; `disarm` is a clean commanded disarm that is sent only while landed and never forces itself by dropping the stream; an airborne disarm is rejected. The sibling `land` defect is fixed the same way. The refactor keeps the adapter the sole PX4 talker, reads no simulator truth, leaves REQ-SAF-11 failsafe params untouched, and is covered by 20 real unit tests that would now catch an F1-class regression. All five ACs plus the three new r1 checks PASS in both committed runs.

## F1 disposition — CLOSED

**Code (`src/swarm_px4_adapter/swarm_px4_adapter/flight_logic.py`):**
- `arm` (`_arm`, `_drive_arm`): rejects if land state is stale/unknown (`land_state_unknown`) or not landed (`airborne`); requests PX4 Hold (`DO_SET_MODE 1,4,3`) and sends ARM only once Hold is confirmed; completes `armed_on_ground`. **No `_begin_offboard`, no stream, no setpoint, no liftoff** — the r0 defect path is gone. `set_mode_offboard()` is never called on the arm path.
- `takeoff` (`_takeoff`, `_drive_takeoff`): the **only** command that sets `streaming=True` and calls `set_mode_offboard()`. Works from disarmed and after a bare arm (unit-tested).
- `disarm` (`_disarm`, `_drive_disarm`): rejects airborne with `airborne_use_land` and **no state change**; when landed, sends DISARM and retries every 2 s while a fresh land sample still says landed; completes only when PX4 reports disarmed; the stream is dropped only *after* PX4 confirms disarm, never to force it. On timeout it fails and leaves the stream running.
- `land` (`_land`, `_drive_land`): keeps the stream running (goal = current pose) and resends `NAV_LAND` until PX4 reports it has left Offboard — removes the r0 race where a lost NAV_LAND fell through to the Offboard-loss failsafe.

**AC1 log evidence (both runs):** each `logs/px4_{0,1,2}_ac1.log` and `logs/r1_run1/px4_{0,1,2}_ac1.log` snapshot of the AC1 window contains exactly `Armed by external command` and `Disarmed by external command`, with **no** `Takeoff detected`, `Disarming denied`, `Failsafe activated`, `Disarmed by landing`, or preflight auto-disarm. `ac1_directed_addressing.log` corroborates per vehicle: `arm_detail=armed_on_ground`, `ever_offboard=ever_streaming=ever_not_landed=ever_failsafe=false`, `max_climb_m ≤ 0.02 m`, `disarm_detail=disarmed`. **The test now enforces this:** `scripts/tests/wp-04.sh:47-48` sets `cyc=0` (→ AC1 FAIL) if either positive line is missing *or* any of `Takeoff detected|Disarming denied|Failsafe activated|Disarmed by landing|auto preflight` appears in the snapshot. Confirmed the forbidden-line grep is wired into the AC1 PASS gate (`:50`).

## AC / check matrix (re-derived from committed r1 logs)
| Check | Result | Evidence (both runs consistent) |
|---|---|---|
| AC1 — directed addressing + **clean commanded arm/disarm** | PASS | `ac1_directed_addressing.log` `AC1_OK`; `bare_fmu_topics: []`, `cross_namespace_topics` empty, 3 mis-addressed rejected; PX4 snapshots show only external arm/disarm (see F1). |
| AC2 — takeoff bands | PASS | `ac2_takeoff_bands.log`: uav_1 34.99 m ∈[30,40]; uav_2 14.99, uav_3 15.01 ∈[10,20]; all `completed_ack:true`. |
| AC3 — gated setpoint reached | PASS | `ac3_setpoint_reached.log`: max err 0.16/0.16/0.10 m ≤ 1.0 m; gated on `cmd/setpoint_gated`. |
| AC4 — Offboard-loss failsafe | PASS | `ac4_offboard_loss.log`: victim uav_3 nav_state 14→2 after 1.08 s, `failsafe_active`, `offboard_control_signal_lost`; uav_1/uav_2 stay Offboard; `px4_2.log` `Failsafe activated`; `wp-04.sh:55-59` asserts the 5 failsafe params == WP-01 defaults on all 3. |
| AC5 — frame round-trips | PASS | `ac5_frames_unit.log`: 5 tests OK. |
| STATE_UNIT — adapter state machine (new) | PASS | `adapter_state_unit.log`: **20 tests OK** (real assertions, fake clock + fake PX4; see below). |
| AIRBORNE_DISARM (new) | PASS | `airborne_disarm.log`: all 3 rejected `airborne_use_land`, still armed/Offboard/streaming, altitude held, no failsafe. |
| LAND (new) | PASS | `land_after_ac4.log`: uav_1/uav_2 land with `disarmed_after_land`, no failsafe; then uav_1 bare-arm (grounded) → takeoff 4.02 m → land. |

## Unit-test adequacy (F1-class regressions now caught off-SITL)
`src/swarm_px4_adapter/test/test_state_machine.py` — 20 genuine assertion tests, not stubs:
- **arm (5):** `arm_only_armed_and_grounded_never_offboard` asserts `io.sent == ["mode_hold","arm"]`, `mode_offboard` never sent, `streaming` False, `goal` None, `streamed == 0`, `accepts_setpoint()` False — **this directly fails on the r0 defect**. Plus timeout-never-arms, reject-without-land-state, arm-while-flying-no-mode-change, busy-reject.
- **takeoff (5):** disarmed and after-bare-arm climb (pre-stream → Offboard+arm → goal rises to alt → completion → proof-of-life continues), alt-out-of-range, failed-takeoff-stops-stream, hold.
- **disarm (7):** landed commanded+confirmed, grounded-in-Offboard keeps stream until confirmed, denied→timeout keeps stream, airborne rejected with no side effects, low-altitude uses land-detector not height (F2), stale land state rejected, already-disarmed.
- **land (3):** stream stays on until PX4 leaves Offboard, land preempts takeoff, external disarm stops stream.

## Prior findings — disposition
| # | r0 severity | r1 disposition |
|---|---|---|
| **F1** | major (gated merge) | **CLOSED** — see above. Code + AC1 PX4-log evidence (both runs) + enforcing test gate + 20 unit tests. |
| **F2** | minor | **CLOSED** — the fixed 0.5 m height guard is replaced by a land-detector gate (`landed_state()` with 3 s freshness; `flight_logic.py:53-57,84-88,125-129`). Unit test `test_low_altitude_airborne_uses_land_detector_not_height` confirms a 0.2 m-but-airborne vehicle is rejected `airborne_use_land`. |
| F3 | minor | **Carry-forward** (out of loop) — WP-01 `--drones 1` path + `docker/scripts/sim_up.sh` `SIM_BAT_*` still not rebuilt/smoke-tested. Unchanged in this diff. Verify or formally defer before the WP-01 path is relied on. |
| F4 | nit | **Carry-forward** (out of loop) — `test_manifest.py` file-handle leak. |
| F5 | nit | **Carry-forward** (out of loop) — per-instance sysid/key evidence (`px4-param --instance` quirk). |

## Regression / compliance re-checks (all pass)
- **Only-adapter-talks-to-PX4 (rule 3):** `adapter_node.py` remains the sole publisher to `fmu/in/*` (`pub_ocm`/`pub_sp`/`pub_cmd`). The extracted `flight_logic.py` has no ROS/PX4 I/O — it calls back through the `io` object. The new Hold request is `set_mode_hold()` on the adapter. ✔
- **No sim truth (rule 3a / REQ-TRUTH-1):** `flight_logic.py` imports nothing; adapter state still comes only from EKF `fmu/out/*` topics; the only `truth`/`Gazebo` strings are comments asserting the opposite. ✔
- **REQ-SAF-11 failsafe params untouched:** `px4_failsafe_params.log` is byte-identical between run 1 and run 2 and equals WP-01 defaults on all 3 vehicles (COM_OF_LOSS_T=1.0, COM_OBL_RC_ACT=0, NAV_DLL_ACT=2, COM_DL_LOSS_T=10, COM_RC_LOSS_T=0.5, …); AC4 asserts them. No param writes added. ✔
- **Typed interface intact / frozen `swarm_interfaces`:** diff `7980ce9..da4d5dd` touches no `src/swarm_interfaces`; command/ack/setpoint types unchanged. ✔
- **Vocabulary (REQ-TERM-1):** `scripts/check_vocabulary.sh` → `vocabulary check OK`. ✔
- **Diff scope:** code changes limited to `swarm_px4_adapter` (flight_logic.py new, adapter_node.py refactor, README, test_state_machine.py new), `swarm_bringup/wp04_acceptance.py`, `scripts/tests/wp-04.sh`, and handoffs docs/logs. ✔

## Carry-forwards into WP-05 / later
- **[OPEN]** PX4 `COM_DISARM_PRFLT` (default ~10 s) auto-disarms a bare-armed vehicle that never gets a `takeoff`. Documented in the impl report; the auto-disarm itself was **not exercised** in these runs. WP-05's arbiter must account for this when it sequences arm→takeoff.
- **F3** (WP-01 single-vehicle `SIM_BAT_*` smoke test), **F4**, **F5**, and `DroneStatus.phase` hard-coded to `PHASE_TAKEOFF` / unset link-loss phase remain open.
- Simulated-battery pin (`SIM_BAT_MIN_PCT=100`) masks the *simulated* low-battery path; decide per-arm reset vs permanent pin before that path matters in a later WP.
- Not re-run here: SITL. Relied on the two committed, consistent r1 runs + deterministic unit tests.

---

# WP-04b floor re-review — adapter gated-input watchdog + fallback consumer (REQ-SAF-10, partial REQ-SAF-12)

- **Reviewer:** Opus 4.8 (S3 independent reviewer) · **Reviewed SHA:** `ac49199` (docs/logs) · **code under test:** `07e2eb2` · branch `t3/wp-04b-gated-watchdog-fallback`
- **Scope of this re-review:** the ADR-7 Option A make-safe FLOOR. Per owner/coordinator decision 2026-11-25 (docs/05-prototype-plan.md D-P0-4, "bank the floor, track the rest") the deeper items are accepted as [OPEN] carry-forwards and do **not** block merge; this review verifies the floor is correct and the opens are honestly documented.
- Re-derived from the committed raw logs under `handoffs/WP-04/logs/` and from reading the sources + unit tests; the 45 off-SITL unit tests were re-run locally (`test_watchdog` + `test_state_machine` + node tests, all green). SITL not re-run — relied on the 3 committed reconciled runs (root causes of earlier flakiness identified and fixed, see §4); evidence was internally consistent on inspection so a re-run was not needed.

## Verdict: ACCEPT (make-safe floor)

The make-safe floor (REQ-SAF-10 "never last-command-continues") is **genuinely closed end-to-end** in SITL: on gate loss or `fallback_request` the adapter stops streaming, PX4 leaves Offboard into Hold (not Descend), and the vehicle stops well short of the stale goal. Watchdog logic is correct and well-tested; the COM_OBL_RC_ACT=5 change is a deliberate, documented failsafe *configuration* (not a disabling) with every other failsafe param at WP-01 defaults; and the known limits are honestly recorded as [OPEN] in both ADR-7 and the impl report. Partial REQ-SAF-12 is correctly scoped (the truly-degraded PX4-estimate path is untested and flagged). No new blocking concern found. Merge the floor; the opens below gate *integrated autonomous flight*, not this merge.

## 1. Watchdog correctness (code read + unit tests) — CONFIRMED
`flight_logic.py:249-262` (`_watchdog`): only acts in `following` with no `pending` (so takeoff/land/arm/disarm are unaffected — their stream is adapter-owned). Past `fresh_until` it sets `self.goal = None` — the last goal is **dropped, never re-streamed** — and `stream_goal()` (`:265-271`) then returns `None`, so the adapter emits nothing (every stream cycle re-runs the watchdog, so the stale goal is caught within one 50 ms cycle, far inside COM_OF_LOSS_T). A fresh setpoint inside `RESUME_GRACE_S` resumes following (`on_gated_setpoint`, `:229-242`); past grace, or if PX4 has already left Offboard, it **latches** (`_latch_fallback` → `_stop_stream` + `fault` + `io.fallback_latched`). `fallback_request=true` while streaming with no directed command pending latches at once (`:244-247`), and is correctly deferred during takeoff/land/disarm (the gate repeats it). The timing chain is sound: last streamed msg at age 0.5 s → latch at age 1.0 s → PX4 Offboard-loss only at 1.5 s, so the adapter can never restart a stream under an already-active PX4 failsafe.
- **AC-W1 / AC-W2:** `test_watchdog.py` directly asserts this — `test_absent_input_stops_stream_after_timeout_and_never_restreams` asserts `[g for g in after if g is not None] == []` (nothing, ever, after timeout), `goal is None`, `fault == "gated_setpoint_stale"`, `streaming False`; plus grace-resume, latched-ignores-fresh, late-setpoint-can't-revive, takeoff/land/hold-own-their-stream, and the full `TestFallbackRequest` class. **45/45 unit tests green** on re-run; node-level `watchdog_node_unit.log` 5/5 green. `COM_OBL_RC_ACT=5`-stop and `fallback_request`-stop both appear in `adapter_fallback_lines.log` for uav_3 (`gated_setpoint_stale`) and uav_2 (`fallback_request`).

## 2. Make-safe floor end-to-end (AC-W3) — CONFIRMED, numbers re-derived from the 3 committed runs
From `wp04b_reconciled_run{1,2,3}/w{2,3}_result.json` (top-level logs = run 3), all three runs identical within noise:

| | w2 (fallback_request) run1/2/3 | w3 (gate killed) run1/2/3 | Limit | Floor meaning |
|---|---|---|---|---|
| Offboard left (s after fault) | 1.244 / 1.244 / 1.24 | 1.464 / 1.46 / 1.46 | ≤2.0 | leaves Offboard promptly |
| nav_state before → after | 14 (OFFBOARD) → **4** | 14 → **4** | only 4 (AUTO_LOITER/Hold) | Hold, **not** Descend |
| PX4 flight task mid/end | 0 / 0 (Auto) | 0 / 0 (Auto) | 0, never 1 | no Descend task |
| Max radius from fault pos (m) | 42.49 / 42.99 / 42.87 | 45.73 / 45.41 / 45.56 | ≤50 [ENG] | bounded drift |
| Min remaining to stale goal (m) | 27.07 / 25.64 / 25.83 | 22.80 / 24.06 / 24.09 | ≥15 [ENG] | **stale goal not reached** |

All 3 runs: 17 PASS / 0 FAIL; `CHECK w2_adapter/w2_vehicle/w3_adapter/w3_vehicle OK`. The checks are real assertions (`sitl_wp04b.py:316-346`): `px4_stream_stopped_in_time`, `left_offboard_in_time`, `stayed_out_of_offboard`, `px4_entered_hold` (every post-exit nav transition == AUTO_LOITER), `px4_flight_task_auto_not_descend` (incl. no "Matching flight task was not able to run"), `stale_goal_not_reached`, `within_radius`, `holding_position` (≤1.5 m span over last 8 s, armed, alt in band), `no_resume_after_latch` (0 PX4 stream msgs after good input returns), `latched_in_status`, `failed_hold_ack_once`, `land_after_latch`. **This is the floor: the vehicle stops instead of flying on to the old goal.**

## 3. COM_OBL_RC_ACT=5 — CONFIRMED a deliberate, documented configuration
`px4_failsafe_compare.log`: 16 WP-01 baseline params compared; `COM_OBL_RC_ACT=5` and `COM_OF_LOSS_T=1.0000` on **all 3 vehicles in both swarms**, before *and* after the fault flights, with **no other mismatch** (`PARAMS_OK`). Applied via `FAILSAFE_PARAMS = {"PX4_PARAM_COM_OBL_RC_ACT": "5"}` in `swarm_sim.launch.py` (same mechanism as the sim-battery params), not written by the adapter. ADR-7 records it with the v1.16.2 enum verified against pinned source, and explains it is a *configuration* of an active failsafe, not a disabling (REQ-SAF-11 honoured). AC4/AC-W4 now assert the whole 16-param set rather than only the nav-state number — this closes the original WP-04 AC4 gap that let the Position-mode Descend behaviour hide. Disposition: **correct and well-evidenced.**

## 4. Determinism judgement — ADEQUATE to bank the floor; residual risk noted
3/3 green is a small sample, and the report says so plainly. What raises it above "3 lucky runs" is that the earlier flakiness was **root-caused and fixed**, not just papered over: (a) the `graph_not_ready` AC-W3 failures were the test driver's own sim-clock readiness bug (`Safety.ready()` taking a sim-time deadline before the first `/clock`), fixed in `07e2eb2` with a wall-clock budget + non-zero-clock gate — probe went 1/8 → 8/8 (`wp04b_ready_bug/`); (b) DDS discovery and battery-stall flakiness were handled by WP-23. The report also honestly withdraws its earlier claim that these were a DDS fault. **Judgement:** adequate evidence for the make-safe FLOOR under owner's decision. **Residual risk to note (not blocking):** 3 runs is thin for intermittent faults; a short soak (e.g. 10–20 runs) should precede *relying* on this chain for integrated autonomous flight. The SITL flakiness history is a real carry-forward, now mostly attributable to fixed causes.

## 5. [OPEN] carry-forwards — all honestly documented; severities judged
| Open | Documented? | Reviewer severity judgement |
|---|---|---|
| **45 m stopping distance / no speed cap** | ADR-7 "Open corrections" 1 + impl report follow-up 1; test bound 50 m explicitly called a placeholder, "not an accepted safety value" | Correctly [OPEN]. Real and important for flight near structures (vs the 5 m clearance rule), but it is **not a floor defect** — the vehicle *does* stop (bounded coast/brake), it just takes ~45 m. No structures in the test. Gates integrated flight; needs a speed cap / setpoint horizon in the gated chain (planner/arbiter WP). Honestly characterized. |
| **Degraded-localization / PX4 position-loss path UNVERIFIED (REQ-SAF-12)** | ADR-7 "Open corrections" 2 + impl report follow-up 2 | Correctly [OPEN] and the most important truthfulness point. The w2 test injects *app-level* UNRELIABLE while PX4's own estimate stays healthy, so Hold works; the truly-degraded path (Hold can't hold → PX4 Return/Land/Descend) is **untested**, and the prior claim that `COM_POSCTL_NAVL` cleanly covers it may be wrong (that param is the *manual* Position-mode response). So **REQ-SAF-12 is only PARTIALLY met** — exactly as the task framed it ("partially REQ-SAF-12"). Does not affect the REQ-SAF-10 floor. ADR-7 flags it must be revisited before relying on it. Honest. |
| **Possible WP-05 gate bug: missed takeoff ack** | impl report follow-up 3 (ties to WP-05 review F7) | Correctly [OPEN], WP-05 scope. Observed once in an early Position-mode run, not reproduced; later tests wait for the gate's ack subscription first. **Mitigant found:** even if the gate misbehaves, the *adapter* ignores gated setpoints during takeoff (unit test `test_takeoff_ignores_gated_input_and_is_not_watched`; `gated_setpoints_during_takeoff` evidence = 0 in all runs), so the adapter is robust to it. Not more severe than "tracked" for this WP. |
| **WP-05 / WP-23 suites not re-run on this branch after merge** | impl report follow-up 7 | Correctly [OPEN]. Low risk (the merge was clean and the WP-04 suite exercises the shared harness), but should be run before the batch is relied on. |
| Single-vehicle path (`sim_up.sh`) lacks COM_OBL_RC_ACT=5; swarm_safety not launched by bringup (WP-05 F4); [ENG] resume-grace/test limits not in doc 01 §6 | impl report follow-ups 4,5,6 | All correctly [OPEN], out of this WP's loop. |

No [OPEN] is mis-filed as "tracked" when it is actually a floor defect. The one to watch hardest is the degraded-localization gap — but it is a REQ-SAF-12 completeness gap, not a REQ-SAF-10 floor gap, and it is clearly flagged.

## 6. Regression / compliance re-checks — all pass
- **Rule 3 (only the adapter talks to PX4):** `adapter_node.py` remains the sole publisher to `fmu/in/*`. The SITL drivers publish only to ROS-side adapter inputs (`cmd/setpoint_gated`, `cmd/autonomy`, `adapter/command`) and *read* `fmu/out/*` for verification. The new make-safe path is `set_mode_hold` config + stream-stop, no new PX4 writer. ✔
- **Rule 3a / REQ-TRUTH-1 (no sim truth in autonomy):** `lint.log` `truth-lint: clean`; `sitl_wp04b.py` reads no `/sim`, Gazebo, or ground-truth (it is test/eval code reading PX4 estimator topics + px4 console). ✔
- **Frozen `swarm_interfaces` (rule 5):** diff touches no `src/swarm_interfaces`; latch surfaced by reusing `DroneStatus` health/flags + a `VehicleCommandAck` CMD_HOLD/FAILED, no new interface. ✔
- **Vocabulary (REQ-TERM-1):** `lint.log` `vocab(adapter): clean`; `lint_repo_vocab.log` `vocabulary check OK`. ✔
- **Scope (rule 5):** code limited to `src/swarm_px4_adapter/**`, `scripts/tests/wp-04.sh`, `src/swarm_bringup/**` (COM_OBL_RC_ACT launch param + README + wp04_acceptance params grep — authorized by the orchestrator ADR-7 follow-up and WP-23 reconciliation), and `handoffs/WP-04/**`. ✔

## Decision
**ACCEPT the make-safe FLOOR** (REQ-SAF-10 closed end-to-end; REQ-SAF-12 partial, honestly scoped). No revisions required to merge. The [OPEN] items above are correctly tracked and gate integrated autonomous flight, not this merge. Recommend a short SITL soak before relying on the chain for integrated flight.
