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
