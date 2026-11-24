# 02 — Execution Plan (v0.2)

Milestones, dependencies, acceptance criteria (ACs), and risks. Work packages (`WP-xx`) map 1:1 to delegate tasks in [`03-agent-schedule.md`](03-agent-schedule.md). REQ ids → [`01-architecture-requirements.md`](01-architecture-requirements.md) v0.2.
v0.2 changes: research input [R1](research/R1-perplexity-reference.md) adopted; new WP-20 (localization), WP-21 (planner), WP-22 (evaluation); operator input moved earlier; ACs strengthened per R1 §7. WP ids are stable (WP-01..03 in flight).

**Rule:** numeric budgets (timing, RTF, error) are fixed in ADRs **before** the WP that tests them runs. No threshold is presented as research-established.

## 1. Milestones

| MS | Name | WPs | Exit gate (summary) |
|---|---|---|---|
| M0 | Prerequisites & decisions | WP-00 | ADR-1..10 recorded; doc 04 rows resolved or accepted-provisional |
| M1 | Toolchain & contracts | WP-01, WP-02, WP-03 | Image builds; host gates pass; 1 vehicle hovers; interfaces v0.2 build; world loads |
| M2 | Identity, control chain, eval | WP-04, WP-05, WP-06, WP-22 | 3 vehicles isolated + addressable; arbiter/gate proven; native failsafes observable; HUD on mocks; truth recorder |
| M3 | Sensing, comms, localization, operator | WP-07, WP-08, WP-10, WP-20, WP-09 | Sensors bridged; link emulator; Manual Leader/deadman safe; LIO + gated GNSS; confidence states vs truth |
| M4 | Mapping, observations, planning | WP-11, WP-12, WP-21 | Shared map with provenance; observation lifecycle; clearance-respecting planner |
| M5 | Autonomy | WP-13, WP-14 | Admissible space (3-category conjunction); exploration with fan-out + structure-led |
| M6 | Resilience | WP-15, WP-16 | Contingency-based link-loss recovery + escort latch; election/fencing/transition |
| M7 | Operator integration & E2E | WP-17, WP-18 | Full HUD on live sim; E2E suite green ×3 |
| M8 | Scale | WP-19 | 1/3/6/12 matrix within ADR-8 budgets |

### Dependency graph
```
WP-00 ─► WP-01 ─┬─► WP-04 ─┬─► WP-07 ─► WP-20 ─► WP-09 ─┐
WP-02 ──────────┤          ├─► WP-08 ───────────────────┤
WP-03 ──────────┘          ├─► WP-10 (needs WP-05)      ├─► WP-11 ─┬─► WP-21 ─┬─► WP-13 ─► WP-14 ─┬─► WP-15 ─┐
WP-02 ─► WP-05 ────────────┤                            │          └─► WP-12 ─┘                    └─► WP-16 ─┼─► WP-17 ─► WP-18 ─► WP-19
WP-02 ─► WP-06 (mock HUD)  └─► WP-22 (eval, needs 03+04)┘                                                     │
                                                                                         WP-06, WP-10 ────────┘
```
Critical path: 00 → 01 → 04 → 07 → 20 → 09 → 11 → 21 → 13 → 14 → 15/16 → 17 → 18 → 19.

---

## 2. Work packages (scope · REQs · ACs)

### M0
**WP-00 Research closure & ADRs** (Opus + user)
- Inputs: R1 (received 2026-11-24, citations unverified here), doc 04.
- AC: ADR-1..10 exist in `docs/adr/`; every doc 04 row is `CONFIRMED`, `PROVISIONAL (accepted risk)`, or `REPLACED`; §14 open decisions in doc 01 either confirmed or explicitly left at default by the owner.

### M1
**WP-01 Container & toolchain** — `docker/`, `scripts/sim`, `scripts/test_wp.sh`, pins in `docker/versions.env`.
- AC1 image builds from clean cache. AC2 `scripts/sim up --drones 1 --world empty` → hover in headless SITL. AC3 `/fmu/out/*` visible under an **explicit** namespace for instance 0 (REQ-ID-2). AC4 host browser reaches :8080. AC5 **host gates reported separately**: GPU/EGL rendering of a sensor in headless mode, container↔host networking, `/dev/input` controller visibility (`jstest`/`joy` echo) — each PASS/FAIL. Informative (not AC): 2-instance smoke spike result.

**WP-02 `swarm_interfaces` v0.2** — all of doc 01 §10 incl. `Meta`.
- AC1 `colcon build/test` pass. AC2 Python + C++ type import/compile tests. AC3 vocabulary check passes. AC4 enums match doc 01 v0.2 (localization states + reasons, link-loss SM states, phases, evidence categories, task types).

**WP-03 District world v0.2**
- AC1 loads headless, no `[Err]`. AC2 max structure height ≤ 25 m; flat ground plane at z = 0 (REQ-W-8). AC3 schema-valid landmark/zone/thermal truth files; zone kinds weak/denied/inconsistent. AC4 contains ≥ 1 overhang, ≥ 1 low-contrast POI, ≥ 1 occluded POI; manifest-ready declared safe volume over the pad.

### M2
**WP-04 Multi-vehicle SITL, identity, PX4 adapter** — `vehicles.yaml` manifest, spawning, adapter (setpoints, arm/takeoff/land/hold, acks, proof-of-life), PX4 failsafe params.
- AC1 3 vehicles spawn from manifest; **directed command to uav_2 affects only uav_2** (and same for each); telemetry isolated (REQ-ID-1..4). AC2 takeoff to preferred bands. AC3 position setpoint reached in open air within tolerance. AC4 killing the companion setpoint stream triggers the **PX4 native** Offboard-loss failsafe, observable in logs (REQ-SAF-11). AC5 frames: NED↔ENU round-trip unit tests.

**WP-05 Command arbiter + safety gate**
- AC1 table-driven unit tests for every REQ-SAF rule incl. swept-volume clearance with uncertainty margin, overhang, phase/band rules. AC2 property test: no output above 50 m AGL or outside geofence. AC3 HOLD on input timeout; `HOLD_FAILED` emitted when localization UNRELIABLE (REQ-SAF-12). AC4 arbiter: exactly one source active; manual cannot bypass envelope (stub). AC5 in-sim: commanded 60 m climb clamped.

**WP-06 HUD skeleton (mock data)** — transport per ADR-4.
- AC1 renders mock 3/12-vehicle states ≥ 30 fps. AC2 stale/unknown badges render from `Meta` ages. AC3 no publish path except gateway request topics.

**WP-22 Evaluation recorder** (`swarm_eval`)
- AC1 records truth poses, sensor/command ages, safety events per run into a metrics JSON. AC2 lint/test: no autonomy package subscribes to `/sim/*` or `/eval/*` or reads truth files (REQ-TRUTH-1). AC3 coverage denominator computed from truth per REQ-EXP-6 on WP-03 world.

### M3
**WP-07 Sensors & bridge** — LiDAR, thermal, IMU, GPS on airframe; bridge config.
- AC1 per-vehicle topics at configured rates headless. AC2 timestamps/extrinsics match manifest (TF test). AC3 occluded POI not visible from blocked viewpoint (thermal); low-contrast POI quantization documented. AC4 baseline RTF recorded for 3 vehicles with sensors (input to ADR-8).

**WP-08 Comms emulator** — range, LOS, loss, latency, asymmetry, bandwidth, duplication; heartbeats; leader relay; injection. The operator communicates only with the current leader by default.
- AC1 unit tests for each link-model dimension. AC2 LOS block lowers ratio. AC3 asymmetric drop detected per direction. AC4 relayed messages keep original `measurement_time`. AC5 cross-namespace subscription lint passes.

**WP-10 Operator gateway + gamepad (Manual Leader)** — moved earlier per R1 §8 step 4.
- AC1 synthetic `Joy` tests: 2.9 s chord cancels; 3.0 s toggles once; **chord never produces movement**; re-arm requires release; **fresh LB press required** after entering Manual Leader; LB release/stale/disconnect ⇒ HOLD request within budget. AC2 in sim: bumper release → braking begins within declared budget; stopping distance measured separately. AC3 manual commands cannot exceed band/ceiling/envelope stub. AC4 PX4 remains in Offboard throughout (Manual Leader ≠ PX4 Manual). AC5 typed requests acknowledged; unacknowledged shown as pending.

**WP-20 Localization pipeline** — per ADR-6 (ACCEPTED): **EKF2-local + gated GNSS baseline** (no external LIO initially); LIO→EKF2 is a later enhancement WP. Confidence monitor still implements REQ-LOC-2 states.
- AC1 drift vs truth over scripted 3-vehicle flight within ADR budget. AC2 GNSS gated out under inconsistent zone without estimate jump beyond budget. AC3 reset events published and counted.

**WP-09 Localization confidence + GPS faults** — per ADR-5.
- AC1 separate scenarios: absent, noisy/intermittent, biased/drifting/jump, reacquisition → expected state + reason codes within budget. AC2 recovery requires dwell (no flapping). AC3 reported confidence compared with truth error by `swarm_eval`. AC4 false UNRELIABLE rate in nominal flight within budget.

### M4
**WP-11 Mapping, merge, frontiers** — occupancy + visibility + provenance; deltas; merge; frontiers; coverage layers.
- AC1 occupancy accuracy and **false-free rate** vs truth within budget. AC2 provenance + measurement time survive exchange. AC3 localization reset triggers repair/invalidation. AC4 occluded/unreachable not counted as mapped. AC5 backlog sync after outage.

**WP-12 Observations** — detection → lifecycle → actions.
- AC1 recall on placed POIs (visible ones) ≥ budget; occluded POI not reported until line of sight. AC2 de-dup. AC3 action service enforces lifecycle; dismissal does not alter occupancy. AC4 vocabulary check.

**WP-21 Planner** — clearance-respecting paths, `NavigateTo`, corridors, escort station geometry. Algorithm per **ADR-11** (ACCEPTED: D\* Lite on a bounded 3-D occupancy grid; A\* replan-from-scratch fallback; exploration frontier/viewpoint selection is a separate greedy layer, REQ-EXP, not this WP).
- AC1 paths keep ≥ 5 m swept clearance incl. overhang. AC2 INFEASIBLE returned when no path (REQ-SAF-13). AC3 escort station keeps separation while leader moves.

### M5
**WP-13 Leader-admissible space** — 3 categories, conjunction, independent decay, provenance, reset invalidation, bootstrap, expiry under leader.
- AC1 volume with any one or two categories is **not** admissible (fault tests for each missing category). AC2 relayed evidence does not refresh age. AC3 localization reset invalidates affected evidence. AC4 bootstrap: only declared volume admissible at t0; leader ascends there. AC5 expiry-under-leader path: refresh → retreat → hold (REQ-ENV-8). AC6 leader never enters non-admissible volume (auto or manual).

**WP-14 Mission** — intent, scoring, two dynamic sectors, adaptive fan-out, structure-led, re-observation, snapshot replication, contingency plan generation.
- AC1 `explore_basic`: coverage vs REQ-EXP-6 denominator ≥ ADR budget, 0 safety violations; occluded/unreachable/deferred reported. AC2 fan-out narrows under degraded link / localization (scripted). AC3 structure-led facade coverage. AC4 contingency plans refreshed ≤ 10 s. AC5 comparison run fixed vs dynamic sectors recorded (informative).

### M6
**WP-15 Link-loss SM + contingency** (REQ-LL-1..8)
- AC1 recovery never requires messages over the failed link (inject drop at L1 start; scout completes L2/L3 from preloaded plan). AC2 each transition + timer ± 1 s. AC3 mapping stops at recovery limit. AC4 rendezvous/holding slots stay separated. AC5 escort latch holds across reconnects until operator release. AC6 asymmetric, leader-only, scout-only, operator-only, delay, duplication, bandwidth cases. AC7 `CONTINGENCY_FAILED` exit exercised.

**WP-16 Authority: election, fencing, transition** (REQ-SUC-1..10)
- AC1 leader-loss simulation: closest eligible (shortest clearance-respecting path metric) wins within `T_leader + 3 s`. AC2 **no interval with two accepted authorities** (eval metric = 0). AC3 partition with no quorum ⇒ no leader; scouts recover to their preloaded safe-area slots and await recovery. AC4 terms never regress; old leader rejoins as scout; stale-term commands rejected; lease expiry stops assignments. AC5 transition climbs only inside admissible column; unreachable column ⇒ hold-only leader.

### M7
**WP-17 Full HUD** — all REQ-HUD-1..10 on live sim.
- AC1 recorded session checklist per REQ-HUD item. AC2 ≥ 30 fps live 3-vehicle. AC3 no raw sensor streams on default path.

**WP-18 E2E suite** — `explore_basic`, `gps_faults`, `link_loss_*`, `leader_loss`, `no_quorum`, `manual_leader`, `reobserve`, `expiry_under_leader`.
- AC1 green 3 consecutive runs. AC2 all violation counters 0. AC3 metrics archived.

### M8
**WP-19 Scale** — 1/3/6/12 × incremental workloads (doc 01 §12).
- AC1 matrix recorded; interactive vs batch separated; reduced-fidelity labelled. AC2 no identity/routing errors, no unexpected control-link loss at supported load. AC3 `explore_basic` and `leader_loss` correctness tests repeated at 12 under full sensor load.

---

## 3. Risk register

| ID | Risk | L | I | Mitigation | WP |
|---|---|---|---|---|---|
| R1 | PX4 ↔ Harmonic ↔ Jazzy / `px4_msgs` mismatch | M | H | ADR-9 pin; CI check `px4_msgs` vs PX4 tag | 00/01 |
| R2 | Headless GPU rendering in container on Omarchy | M | H | Host gate AC in WP-01; CPU-lidar fallback; web HUD | 01/07 |
| R3 | Thermal fidelity (presence ≠ realism, S6/S7) | H | M | Treat thermal as observation evidence only; document limitations; never infer clearance | 07/12/13 |
| R4 | Instance-0 namespace / multi-client XRCE quirks | M | M | REQ-ID-2; identity isolation AC before motion | 01/04 |
| R5 | RTF collapse at 12 | H | M | Incremental matrix, rate params, ADR-8 budgets | 19 |
| R6 | Envelope too strict ⇒ leader never advances (bootstrap/expiry deadlock) | M | H | Declared seed volume; T_grace; "leader advance rate" metric | 13 |
| R7 | Split brain / flapping election | M | H | Terms + majority + leases; dual-authority metric = 0 | 16 |
| R8 | Frontier oscillation / clustering | M | M | Exclusive claims, hold time, redundancy penalty | 14 |
| R9 | Gamepad indices (USB/BT) | H | L | Config mapping; host gate in WP-01 | 10 |
| R10 | Emulator bypass via shared DDS | M | H | Cross-namespace lint + test | 08 |
| R11 | Agent scope creep / forbidden vocabulary | L | H | AGENTS.md, vocabulary CI, reviewer checklist | all |
| R12 | gpt-oss:20b misreports results | M | M | Scripted runs, raw logs, reviewer re-derives | schedule |
| R13 | R1 citations wrong for pinned version | M | M | WP-00 version-specific verification; WP-01 spike | 00/01 |
| R14 | Disconnected scout waits for instructions it cannot receive | M | H | Preloaded `ContingencyPlan` (REQ-LL-1); AC1 of WP-15 | 15 |
| R15 | Operator cannot reach scouts after leader loss | M | H | Operator route is restored only through elected leader relay; no-quorum recovery returns scouts to safe-area slots | 08/16 |
| R16 | Hold reported as success while localization failed | M | H | REQ-SAF-12 `HOLD_FAILED`; ADR-7 fallback | 05/09 |
| R17 | Truth leakage into autonomy inflates results | M | H | REQ-TRUTH-1 lint in WP-22 | 22 |
| R18 | LIO integration effort underestimated (no drop-in Jazzy/PX4 package) | H | M | **Mitigated: ADR-6 adopts EKF2-local baseline first; LIO deferred to a later enhancement WP** | 20 |

## 4. Definition of done (every WP)
1. ACs demonstrated in `03-test-report.md` with raw logs. 2. Review verdict `ACCEPT` (or Opus override with rationale). 3. Unit tests without Gazebo; integration headless. 4. No forbidden vocabulary, no excluded functionality, no truth leakage. 5. Doc 01 updated for any changed default (with REQ id and basis tag).
