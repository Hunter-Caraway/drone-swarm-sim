# 02 — Execution Plan

Milestones, dependencies, acceptance criteria, and risks. Work packages (`WP-xx`) map 1:1 to delegate tasks in [`03-agent-schedule.md`](03-agent-schedule.md). Requirement IDs refer to [`01-architecture-requirements.md`](01-architecture-requirements.md).

## 1. Milestone overview

| MS | Name | WPs | Depends on | Exit gate (summary) |
|---|---|---|---|---|
| M0 | Prerequisites & decisions | WP-00 | — | Research checklist closed or provisional pins accepted; ADRs recorded |
| M1 | Toolchain & contracts | WP-01, WP-02, WP-03 | M0 (WP-01 only) | Container builds; 1 PX4 drone hovers headless; interfaces build; world loads |
| M2 | Multi-vehicle + safety core | WP-04, WP-05, WP-06 | M1 | 3 drones in bands; safety gate rejects all violations; HUD skeleton on mock data |
| M3 | Sensing, comms, operator input | WP-07, WP-08, WP-09, WP-10 | M2 | LiDAR+thermal in ROS; link emulation + fault injection; GPS confidence; pad → OperatorCommand |
| M4 | Mapping & observations | WP-11, WP-12 | M3 | Shared map + frontiers; observation reports with mark/dismiss/re-observe |
| M5 | Autonomy | WP-13, WP-14 | M4 | Envelope verify-then-advance; greedy frontier exploration with fan-out + structure-led |
| M6 | Resilience | WP-15, WP-16 | M5 | Link-loss SM and leader succession pass fault scenarios |
| M7 | Operator integration & E2E | WP-17, WP-18 | M6 | Full HUD + pad on live sim; E2E scenario suite green with 3 drones |
| M8 | Scale to 12 | WP-19 | M7 | 12-drone scenarios green within performance budget |

### Dependency graph
```
WP-00 ─► WP-01 ─┬─► WP-04 ─┬─► WP-07 ─┬─► WP-11 ─┬─► WP-13 ─► WP-14 ─┬─► WP-15 ─┐
                │          │          │          │                  └─► WP-16 ─┼─► WP-17 ─► WP-18 ─► WP-19
WP-02 ──────────┼─► WP-05 ─┤          └─► WP-12 ─┘                             │      ▲
WP-03 ──────────┘          ├─► WP-08 ─────────────(feeds 11,13,14,15,16)       │      │
WP-02 ─► WP-06 (mock HUD) ─┼─► WP-09 (GPS conf; needs 07 for odom fusion)      │      │
                           └─► WP-10 (pad/operator) ──────────────────────────┴──────┘
```
Critical path: WP-00 → 01 → 04 → 07 → 11 → 13 → 14 → 15/16 → 17 → 18 → 19.
Off-critical (good for parallel batches): WP-02, WP-03, WP-05, WP-06, WP-08, WP-10, WP-12.

---

## 2. Work packages

Each WP lists: scope · key REQs · acceptance criteria (AC) · test commands the tester will run. ACs are binary and must be demonstrated in the test report.

### M0 — Prerequisites
**WP-00 Research validation & ADRs** (Opus + user; external Perplexity input)
- Scope: close [`04-research-validation-checklist.md`](04-research-validation-checklist.md); record ADRs in `docs/adr/` for: PX4 version pin, map backend (OctoMap vs voxel), dashboard stack (rosbridge + TS canvas lib), GPS injection method, container runtime (Docker vs Podman) + GPU path.
- AC: every checklist item is `CONFIRMED`, `PROVISIONAL (accepted risk)`, or `REPLACED`; ADRs exist for the 5 decisions.

### M1 — Toolchain & contracts
**WP-01 Container & toolchain**
- Scope: `docker/Dockerfile` (Ubuntu 24.04, Jazzy, Harmonic, PX4 SITL at pinned tag, XRCE-DDS agent, rosbridge), `scripts/sim` CLI (`build`, `up`, `down`, `shell`, `test`), device passthrough (`/dev/dri` or NVIDIA, `/dev/input`), headless default.
- REQs: NFR-1, §2.
- AC: (1) image builds from clean cache; (2) `scripts/sim up --drones 1 --world empty` gives a PX4 instance that reaches hover in SITL headless; (3) `ros2 topic list` in container shows `/fmu/out/*` for the instance; (4) host browser reaches a test page on :8080.

**WP-02 `swarm_interfaces`**
- Scope: all msgs/srvs/actions in §10 of doc 01; README with field semantics.
- AC: `colcon build` + `colcon test` pass; generated Python/C++ types import; no forbidden vocabulary (REQ-TERM-1) in identifiers (grep check script added).

**WP-03 District world**
- Scope: `swarm_world` SDF + models: 2–3 buildings ≤ 25 m, rubble, ≥ 4 landmarks, thermal sources, pad, boundary markers; `config/gps_zones.yaml` with ≥ 1 zone per kind.
- REQs: REQ-W-1..7.
- AC: world loads headless with no errors; a script reports max structure height ≤ 25 m; landmark list + zone file validated against schema.

### M2 — Multi-vehicle + safety core
**WP-04 Multi-vehicle SITL + PX4 adapter**
- Scope: launch N PX4 instances with namespaces `/uav_N`; `swarm_px4_adapter` (offboard stream, arm/takeoff/hold/land, `NavigateTo`, `ManualVelocity`, NED↔ENU).
- AC: 3 drones take off; leader stabilizes 30–40 m AGL, scouts 10–20 m; `NavigateTo` reaches a goal within tolerance; loss of setpoint stream ⇒ PX4 hold (not drift).

**WP-05 Safety gate** (unit-testable without sim; integrates with WP-04)
- Scope: `swarm_safety` implementing REQ-SAF-1..10 and envelope check hook (REQ-SAF-7) against a stub envelope.
- AC: table-driven unit tests cover every REQ-SAF rule with reject/clamp cases; property test: no output setpoint ever exceeds 50 m or leaves geofence; `SafetyEvent` emitted per rejection; integration: commanded 60 m climb is clamped in sim.

**WP-06 HUD skeleton + mock publisher**
- Scope: `swarm_dashboard` (TS) rendering coarse boundary, compass strip, drone icons/cards from a mock `SwarmState` publisher; rosbridge wiring.
- AC: HUD renders mock 3- and 12-drone states at ≥ 30 fps on host browser; fog layer placeholder; no direct publish to drone topics.

### M3 — Sensing, comms, operator input
**WP-07 Sensors & bridge** — LiDAR + thermal on airframe model, `ros_gz_bridge` config, downward range for AGL.
- AC: per-drone `PointCloud2` and thermal image topics at configured rates in headless mode; AGL estimate within 0.5 m of ground truth over flat ground.

**WP-08 Comms emulator** — link model (range/LOS/loss/latency), heartbeats, leader relay, `/sim/comms/inject`.
- AC: LOS blocked by building lowers `q`; injected drop yields no heartbeat delivery within 100 ms; relay path scout→leader→operator measured; unit tests for link model.

**WP-09 GPS zones & confidence** — zone injector per ADR; confidence estimator (REQ-GPS-1..4).
- AC: scripted flight through each zone kind yields expected state transitions (NOMINAL→DEGRADED/DENIED/SUSPECT) within 3 s; false SUSPECT rate in nominal flight < 1 per 10 min.

**WP-10 Operator input** — `joy` config, `swarm_operator` (chord timer, deadman, suppression, disconnect handling, observation action dispatch).
- AC: unit tests with synthetic `Joy` sequences for REQ-PAD-1..6 (incl. 2.9 s release cancels, 3.0 s toggles, re-arm requires release, LB release ⇒ HOLD within 1 tick, staleness ⇒ HOLD); bag replay test.

### M4 — Mapping & observations
**WP-11 Mapping, merge, frontiers** — local map, 2.5D layers, deltas, leader merge, frontier extraction within `R_explore`, explored mask for fog.
- AC: 3 drones on scripted paths produce merged map with < 2% cell disagreement vs ground-truth raster over observed area; frontier list correct on a synthetic grid fixture; backlog sync after simulated outage.

**WP-12 Observation reports** — thermal/structure/landmark detection → `ObservationReport`, de-dup, lifecycle, `ObservationAction` service.
- AC: all placed thermal POIs detected when overflown (recall ≥ 0.9 in scenario); de-dup merges cross-drone duplicates; action service enforces lifecycle; vocabulary check passes.

### M5 — Autonomy
**WP-13 Leader-safe envelope** — evidence fusion (scout pass + distant leader obs), TTL, connected component, publish states; wire into safety gate.
- AC: leader cannot be commanded (auto or manual) into a cell lacking either evidence type (fault test with only one evidence type); stale cells block entry; envelope grows only via verify-then-advance.

**WP-14 Mission brain** — intent handling, greedy frontier allocation, adaptive fan-out, structure-led scouting, re-observation tasks, snapshot replication.
- AC: `explore_basic` scenario reaches ≥ 90% coverage of `R_explore` disk (reachable area) with 0 safety violations; fan-out narrows when link quality is degraded (scripted); structure-led mode yields facade coverage of a chosen building; re-observation request dispatched within 5 s.

### M6 — Resilience
**WP-15 Link-loss state machine** — per §9.2 on scouts and leader side.
- AC: scenario per transition (L1 reconnect, L2 reconnect, L3 return → AWAITING RELEASE → operator release); timers honoured ±1 s; no task resumes before release; leader converges to envelope center in L2.

**WP-16 Leader succession** — election with term, snapshot handoff, verified-column climb, mode reset.
- AC: kill-leader scenario: successor is the closest healthy scout, elected within `T_leader + 3 s`, resumes intent from snapshot, climbs only in verified column; returning old leader rejoins as scout; no dual-leader interval in logs.

### M7 — Operator integration & E2E
**WP-17 Full HUD integration** — fog-of-war, landmarks, envelope/frontier/GPS/link overlays, observation panel, intent panel, AWAITING RELEASE, mode ring, safety log.
- AC: every REQ-HUD item demonstrated in a recorded session checklist; HUD stays ≥ 30 fps with live 3-drone sim.

**WP-18 E2E scenario suite** — `swarm_tests` scenarios + metrics (NFR-4): `explore_basic`, `gps_zones`, `link_loss_l1/l2/l3`, `leader_loss`, `manual_leader`, `reobserve`.
- AC: full suite green 3 consecutive runs; metrics JSON archived; all violation counters 0.

### M8 — Scale
**WP-19 Scale to 12** — launch scaling, rate limits, merge performance, HUD at 12.
- AC: `explore_basic --drones 12` and `leader_loss --drones 12` green; RTF ≥ budget from ADR; leader merge latency p95 < 1 s.

---

## 3. Risk register

| ID | Risk | L | I | Mitigation | Owner/WP |
|---|---|---|---|---|---|
| R1 | PX4 ↔ Harmonic ↔ Jazzy version mismatch (`px4_msgs` drift) | M | H | Pin all three in WP-00; CI check that `px4_msgs` matches PX4 tag | WP-00/01 |
| R2 | GPU rendering in container on Omarchy (EGL headless for gpu_lidar/thermal) | M | H | Headless EGL first; CPU-lidar fallback; web HUD avoids gz GUI | WP-01/07 |
| R3 | Thermal sensor/temperature model gaps in Harmonic | M | M | Validate early; fallback: synthetic thermal from model temperature tags via ground-truth pose + noise (sim-only) | WP-07/12 |
| R4 | Multi-instance XRCE namespacing quirks | M | M | Validate with 2 instances in WP-01 spike | WP-01/04 |
| R5 | RTF collapse at 12 drones | H | M | Sensor rate params, headless, reduced LiDAR beams, profiling budget in ADR | WP-19 |
| R6 | Envelope evidence too strict ⇒ leader never moves | M | M | Tunable TTL/coverage thresholds; scenario metric "leader advance rate" | WP-13 |
| R7 | Succession split-brain / flapping | M | H | Term numbers, deterministic rule, hysteresis, dedicated fault tests | WP-16 |
| R8 | Frontier oscillation / scouts clustering | M | M | Exclusive claims, overlap penalty, claim hold time | WP-14 |
| R9 | Gamepad indices differ (USB/BT, xpad/xone) | H | L | Config-driven mapping, calibration script, HUD button test page | WP-10 |
| R10 | Link emulator doesn't reflect real DDS traffic (bypass) | M | H | Lint rule + test: drone nodes must not subscribe to other drones' namespaces directly | WP-08 |
| R11 | LLM agent scope creep into excluded functions (EXC-1..4) or forbidden vocabulary | L | H | Guardrails in AGENTS.md; vocabulary grep in CI; reviewer checklist item | all |
| R12 | Small local tester model (gpt-oss:20b) misreports results | M | M | Tester runs scripted commands only; raw logs + exit codes archived; reviewer re-derives verdict from logs | schedule |
| R13 | External research not done ⇒ provisional pins wrong | M | M | WP-01 includes a 2-instance smoke spike; failures re-open WP-00 | WP-00/01 |

## 4. Definition of done (every WP)
1. ACs demonstrated in `03-test-report.md` with raw logs.
2. Review packet verdict `ACCEPT` (or Opus override with rationale).
3. Unit tests runnable without Gazebo; integration tests headless.
4. No forbidden vocabulary; no excluded functionality; params documented.
5. Doc 01 updated if a requirement default changed (with REQ id).
