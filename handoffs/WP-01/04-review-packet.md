# H4 Review & Feedback Packet — WP-01 (brief r1) → Opus

- **Reviewer:** Opus (high) — substituting for Codex Luna per owner decision 2026-11-24 (doc 03 §5)
- **Reviewed SHA:** code under test `fa0b606` (feat); test report at HEAD `138a357`. Branch `t3/implement-wp-01-1`.
- **Method:** verdicts re-derived from the raw logs under `handoffs/WP-01/logs/`, not from the tester's summary. Branch is behind master (WP-02/03 merged there); only the WP-01-authored commits (`docker/`, `scripts/`, `.dockerignore`, `handoffs/WP-01/`) were judged.

## Verdict: ACCEPT
All four ACs and both reportable host gates (a)(b) re-derive as PASS from the raw logs; gate (c) is SKIPPED, which r1 explicitly treats as neither PASS nor FAIL. No finding rises to blocker or merge-gating major: the version pins all exist upstream and the XRCE↔PX4 pairing is validated end-to-end, so WP-01 is accepted with the follow-ups below tracked to WP-00/WP-04/WP-10 (none block this WP).

## AC matrix
| AC # | Tester said | Reviewer verdict (from raw logs) | Agree? | Note |
|---|---|---|---|---|
| AC1 clean no-cache build | PASS | **PASS** — `ac1_build.log:13510` `EXIT 0`; image manifest exported `ac1_build.log:13504-13505` | ✅ | `grep EXIT` returns exactly one hit at :13510. |
| AC2 one vehicle hovers headless | PASS | **PASS** — `ac2_hover.log:1` `HOVER_OK alt~2.61 m span=0.50` | ✅ | Alt ≈ `MIS_TAKEOFF_ALT` 2.5 default; margin tight (F6). |
| AC3 `/uav_1/fmu/out/*`, no bare `/fmu/*` | PASS | **PASS** — `ac3_topics.log:33-56` (24 `/uav_1/fmu/out/*`); no `^/fmu/` line in 1-56 | ✅ | REQ-ID-2 satisfied incl. instance 0. |
| AC4 host reaches :8080 | PASS | **PASS** — `ac4_http.log:1` `HTTP/1.0 200 OK` (python http.server, host port 8080 per `up1.log:1`) | ✅ | HTTP/1.0 is SimpleHTTP, fine. |
| AC5a GPU/EGL headless camera | PASS | **PASS (gate as defined)** — `gate_a_gpu.log:15-16` `width: 320`/`height: 240`, frame bytes :18 | ✅ (qualified) | Frame rendered, but **renderer identity unconfirmed** — see F1. |
| AC5b networking (:8080 + ws) | PASS | **PASS** — `gate_b_network.log:2` `200`; :5 `HTTP/1.1 101 Switching Protocols` | ✅ | `(28)` timeout at :4 is benign — see F7. |
| AC5c controller | SKIPPED | **SKIPPED** — `gate_c_controller.log:1` `no /dev/input/js* on host`; `host_js_check.log:1`, `gate_c_pre.log:1-2` | ✅ | Allowed by r1; not yet validated — F5. |
| SPIKE2 (info) 2 instances | INFO | **INFO / PASS-like** — `spike2_topics.log:108` `uav_1 out topics=24 uav_2 out topics=24`; both namespaces :6-107 | ✅ | Informative only. |

## r1 delta verification
| r1 delta | Result | Evidence |
|---|---|---|
| 1. `/uav_1` namespace for instance 0 (REQ-ID-2) | ✅ | `PX4_UXRCE_DDS_NS="uav_$N"` set for every instance incl. i=0 (`sim_up.sh:22`); topics `/uav_1/fmu/...`, no bare `/fmu/` (`ac3_topics.log`). |
| 2. Gates (a)(b)(c) reported separately | ✅ | Three distinct RESULT lines `runner.log:5,6,7`; separate logs. |
| 3. Version pins in `versions.env` | ✅ | `PX4_TAG`, `PX4_MSGS_REF`, `XRCE_AGENT_REF`, `GZ_DISTRO=harmonic`, `ROS_DISTRO=jazzy` (`versions.env:2-12`). All exist upstream (reviewer `git ls-remote`, see F2). |
| 4. Both rosbridge + foxglove installed, `--hud-bridge` selects | ✅ | Dockerfile:25 installs both; `sim_up.sh:31-35` case-selects; `--hud-bridge` in `scripts/sim:22`. foxglove path checked only by hand (impl report), not in script (test-adequacy gap below). |
| 5. Sim-time documented | ✅ | `sim_up.sh:11-13` comment; impl report §Design notes. Gazebo owns clock; PX4 lockstep `PX4_GZ_STANDALONE=1`; ROS `/clock` bridge. Lockstep-under-load unmeasured, tagged `[OPEN]`. |
| 6. Failsafe params left at defaults + recorded | ✅ | `px4_failsafe_defaults.log:1-18` (NAV_DLL_ACT=2, COM_DL_LOSS_T=10, etc.); none changed. Recorded as effective-values input to WP-04/REQ-SAF-11. |

## Findings
| # | Severity | File:line | REQ id | Finding | Suggested fix |
|---|---|---|---|---|---|
| F1 | major (non-gating) | `handoffs/WP-01/logs/gate_a_gpu.log:27-39` | doc 01 §2 headless EGL `[VALIDATE]`; ADR-8 input | **Headless renderer unconfirmed — possible `llvmpipe` software fallback.** The probe forces `ogre2` (`gpu_probe.sdf:7`) and a frame rendered (`:15`), so the gate passes *as defined*. But the NVIDIA device's Mesa EGL path failed twice (`egl: failed to create dri2 screen`, :33/:38; `driver (null)` for pci `10de:2d04`), both NVIDIA and amdgpu DRM nodes are in `/dev/dri`, and the runner "did not check which renderer was used." If Gazebo silently fell back to `llvmpipe`, the ADR-8 performance budgets for gpu_lidar/thermal are invalid. | Before relying on gate (a) for ADR-8 or any gpu_lidar/thermal WP: re-run the probe and confirm the render device — grep the gz sensors-system/server log for `llvmpipe`/`NVIDIA`/`AMD`, or run `eglinfo`/`es2_info` in the probe container, and record the result. Also exercise the `--gpu nvidia` path (untested). Does **not** gate WP-01 merge. |
| F2 | minor | `docker/versions.env:11-12` | doc 01 §2 PX4↔ROS `[SRC S2]`; doc 04 V1/V2 | **XRCE-agent "recommended version" provenance is `[OPEN]`** (Vane returned only unrelated sources, `vane_xrce.log:3,23-26`; Vane was down again at review time — one query, not blocked). Reviewer confirmed via `git ls-remote` that `v2.4.3`, PX4 `v1.16.2`, and `px4_msgs release/1.16` all exist upstream (and `v1.17.0`/`v1.18.0`, `release/1.17-1.18` exist — the impl report's "stale rc-only" correction is verified). **The pairing is validated end-to-end**: 24 `/uav_1/fmu/out/*` topics bridged (`ac3_topics.log:33-56`) + hover (`ac2_hover.log:1`). So there is **no evidence of a wrong pairing** — the opposite; only the "docs recommend v2.4.3" claim is unverified and is correctly tagged `[OPEN]`. | Keep `[OPEN]`. WP-00 (doc 04 V1/V2) to confirm the PX4-recommended agent version against PX4 release notes / `Tools/setup`. |
| F3 | minor (disclosed) | `hover_check.py:15,20-24` | AGENTS rule 3 (§4.2) | **Arm/takeoff goes straight to PX4 via XRCE `vehicle_command`, bypassing `command_arbiter`/`safety_gate`.** Acceptable: this is a WP-01 SITL *test helper*, `swarm_safety`/adapter do not exist yet, and the deviation is explicitly recorded in the impl report. | No change for WP-01. Flag so this helper is **not** reused as a template for motion code once the safety chain exists; later motion must go through the arbiter→gate→adapter path. |
| F4 | minor (disclosed) | `gcs_heartbeat.py:1-19`; wired `sim_up.sh:28` | REQ-SAF-11 (WP-04 input) | **GCS-heartbeat stub confirmed present and wired.** Diff contains `gcs_heartbeat.py` (MAVLink2 GCS HEARTBEAT → UDP 18570+i @1 Hz) launched in `sim_up.sh:28`. "heartbeat" being absent from the handoffs logs is **expected** — its log is container-internal `/work/logs/gcs_heartbeat.log`, not copied to `handoffs/`; the runner did not inspect in-container processes. Indirect proof it ran: arming+hover succeeded and the impl states PX4 refuses to arm without a GCS link. The stub **masks real data-link-loss behaviour.** | WP-04 (REQ-SAF-11) must be able to disable/parameterize the stub to exercise NAV_DLL_ACT/COM_DL_LOSS_T failsafes for real. Non-gating. |
| F5 | minor | `gate_c_controller.log:1` | doc 01 §2 gamepad; WP-10 | **Controller path not validated (SKIPPED).** Allowed by r1, but the `/dev/input/js*` passthrough + joy path is unexercised. The `--input` read-only passthrough design (`scripts/sim:33-35`) looks sound but is untested. | Re-run `scripts/test_wp.sh WP-01` with an Xbox controller attached (expect AC5c PASS) **before WP-01 is considered fully validated for the Xbox-control path / before WP-10 depends on it.** Non-gating for WP-01 per r1. |
| F6 | nit | `hover_check.py:36`; `ac2_hover.log:1` | AC2 | **Hover pass margin razor-thin:** success needs `span < 0.5 m`; the run printed `span=0.50` (2-dp rounding of a sub-0.50 value, so it genuinely passed strict `<`). Vulnerable to flaking on rerun. | Widen the span threshold (e.g. 0.75 m) or lengthen the settle window / require more consecutive in-band samples. |
| F7 | nit | `gate_b_network.log:4-5` | AC5b | **The `curl: (28) Operation timed out` immediately before the `101` is NOT a startup race.** It is the single `-N --max-time 5` curl (`wp-01.sh:28`) holding the *already-upgraded* websocket open until max-time; stderr `(28)` flushes before the piped-through-`head` stdout `101`, so it merely prints first. The upgrade succeeded. Gate correctly PASS. | Cosmetic: drop `--max-time` to ~2 s for the ws probe, or close after headers, to remove the misleading error line. |
| F8 | nit | `scripts/tests/wp-01.sh` | brief r0 file scope | `scripts/tests/wp-01.sh` is added though the r0 scope lists only `scripts/sim` and `scripts/test_wp.sh`. It is the per-WP script the shared dispatcher requires (brief test skeleton), so it is within intent — **no real scope violation**. | None; consider listing `scripts/tests/**` in future briefs. |

## Compliance checks
- [x] Diff within brief file scope — `docker/**`, `scripts/sim`, `scripts/test_wp.sh`, `scripts/tests/wp-01.sh` (intended, F8), `.dockerignore`, `handoffs/WP-01/**`. No stray edits; `docs/research/wp01-xrce.md` mentioned by Vane was **not** committed.
- [N/A] All motion paths through `swarm_safety`; PX4 only via adapter — no production motion path or adapter exists in WP-01; the only direct-to-PX4 access is the disclosed test helper (F3). No autonomy present.
- [x] Exclusions EXC-1..4 respected — no payload/effector, no targeting/pursuit, no real-hardware/firmware, no GNSS/radio-attack code. `COM_ARM_WO_GPS`/failsafe params only *read*, not modified.
- [x] Vocabulary (REQ-TERM-1) clean — grep over authored files hits only `target_system`/`target_component` (`hover_check.py:23`), which are standard MAVLink/`px4_msgs` `VehicleCommand` field names, not engagement vocabulary. No target/engage/eliminate/neutralize.
- [x] Params documented; defaults match doc 01 or deviation recorded — 18 failsafe/identity params recorded (`px4_failsafe_defaults.log`), left at defaults per r1 delta 6. Caveat: these are *effective values for this airframe (SYS_AUTOSTART 4001)/tag*, not source-verified doc-01 defaults (doc 01 marks them `[VALIDATE]`); recorded as input to WP-04. REQ-TRUTH-1 respected (hover_check reads PX4 estimator `vehicle_local_position`, not `/sim/*` truth).

## Test adequacy
- **Strong:** AC1 (explicit `EXIT 0` tail-check), AC3 (positive `/uav_1/fmu/out/` + negative no-`/fmu/` assertion — would fail if instance-0 namespacing regressed), AC2 (real arm→takeoff→altitude-stability loop; would fail if XRCE bridge or SITL broke). These would catch a broken feature.
- **Weak / gaps:**
  - **AC5a is the weakest gate.** `grep 'width: 320'` proves *a* frame but not hardware rendering; a software/`llvmpipe` fallback would still PASS (F1). The gate under-tests what it exists to prove (headless GPU viability).
  - **foxglove bridge path is not covered by the script** — only rosbridge's `101` is asserted (`wp-01.sh:28-29`); foxglove was checked by hand per the impl report. If the default flips or foxglove regresses, the suite won't catch it.
  - **Gate (c) entirely unexercised** (no controller) — F5.
  - **AC2 margin** (F6) makes the suite mildly flake-prone.
  - AC1 is verified from a pre-produced build log, not rebuilt by the test script (by design, ~15 min); acceptable but means a stale `ac1_build.log` could mislead — the tail `EXIT 0` + image-inspect guard (`wp-01.sh:15`) mitigate this.

## Interpretation of failures / anomalies
- **EGL warnings (`gate_a_gpu.log:27-39`):** deterministic, driver-topology artefact — Mesa EGL cannot drive the NVIDIA `10de:2d04` (needs the proprietary EGL), repeatedly failing `dri2`. Fallback target (amdgpu HW vs `llvmpipe`) is undetermined from the truncated log → F1. The uniform `\332` (0xDA) pixel fill (`:18`) is consistent with the camera seeing only ground/ambient, not a render failure.
- **`curl (28)` before `101` (`gate_b_network.log:4-5`):** deterministic and benign (F7) — websocket held open to max-time; not a race, the upgrade completed.
- **`uav_2` topics appear 60-90 s after `up`:** expected — instances start sequentially 8 s apart (`sim_up.sh:25`) then DDS client creation; the spike poll (`wp-01.sh:50`, 60×3 s) accommodates it. Informative only.

## Recommended revision items (none block merge; tracked to later WPs)
1. **F1 — confirm the headless render engine** (not `llvmpipe`) and record it; exercise `--gpu nvidia`. Prerequisite for trusting gate (a) in ADR-8 and any gpu_lidar/thermal WP.
2. **F5 — re-run WP-01 tests with an Xbox controller attached** to turn AC5c from SKIPPED to PASS before the WP-10 input path depends on it.
3. **F4 — make the GCS-heartbeat stub disablable/parameterized** so WP-04 can test real data-link-loss failsafes (REQ-SAF-11).
4. **Test hardening:** assert the foxglove bridge in the script; make AC5a prove the renderer; widen the AC2 hover margin (F6).
5. **F2 — WP-00 (doc 04 V1/V2)** to confirm the PX4-recommended XRCE-agent version against PX4 release notes; keep `[OPEN]` until then.

## Questions for Opus / user
- Accept gate (a) as-is for WP-01 (frame rendered) with F1 as a mandatory follow-up before ADR-8, or require the renderer confirmation *inside* WP-01 before acceptance? (Recommendation: accept now, resolve F1 before any gpu_lidar/thermal work.)
- Is there a host with `/dev/input/js*` available to close F5 before WP-10, or should controller validation be folded into WP-10?
