# 04 — External Research Validation Checklist (prerequisite input to WP-00)

Perplexity is unavailable in this workspace; research arrives as user-supplied input.
- **R1** received 2026-11-24 → [`research/R1-perplexity-reference.md`](research/R1-perplexity-reference.md). Its citations were **not** re-fetched or re-verified here.

Status values:
- `NOT STARTED`: no evidence received.
- `SOURCE CITED`: R1 names a relevant source, but the check against the pinned version is still pending.
- `CONFIRMED`: checked against the pinned versions, with the evidence recorded.
- `PROVISIONAL`: accepted risk.
- `REPLACED`: superseded by another approach.

WP-00 exits when no row is `NOT STARTED` or `SOURCE CITED`.

| # | Question | Gates | Status | Evidence / what is still needed |
|---|---|---|---|---|
| V1 | PX4 release tag supporting Harmonic SITL + Jazzy `px4_msgs`; matching `px4_msgs` branch | WP-01, WP-04 | SOURCE CITED | S1, S2 (v1.17), S3 (v1.18), S16 (v1.16) show the docs exist for those releases. Still needed: choose the tag and confirm `px4_msgs` branch + Harmonic support for that tag → ADR-9 |
| V2 | XRCE-DDS Agent version; multi-client namespacing; instance-0 default namespace | WP-01, WP-04 | SOURCE CITED | S2: shared agent, unique client keys, namespaces, system IDs, directed commands; instance-0 default differs. Still needed: exact env vars/params for the chosen tag |
| V3 | Multi-vehicle Gazebo spawn procedure into a custom world | WP-04 | SOURCE CITED | S3 (v1.18). Still needed: confirm for the chosen tag; standalone-gz mode with a custom world |
| V4 | Harmonic thermal camera: setup, temperature on models, formats, bridge mapping | WP-03, WP-07 | SOURCE CITED | S6 (support exists), S7 (Sensors 6 API: temperature, formats, quantization; **older API generation**). Still needed: Harmonic-era API + bridge type. Fidelity is **not** established (R3) |
| V5 | `gpu_lidar`/cameras headless (EGL/ogre2) in container on host GPU | WP-01, WP-07 | NOT STARTED | Not covered by R1; becomes the WP-01 AC5 host gate |
| V6 | PX4 SITL GPS degradation: failure injection, noise params, bias/drift support | WP-09 | SOURCE CITED | S15 (SITL GPS-loss), S16 (`failure` cmd, `SYS_FAILURE_EN`; dev-stage, v1.16). Still needed: which of absent/noisy/biased/jump the chosen tag supports; the rest goes in a custom fault layer → ADR-5 |
| V7 | Offboard requirements: proof-of-life rate, `OffboardControlMode`, Offboard-loss behaviour | WP-04 | SOURCE CITED | S13. Still needed: exact rate/timeout params for the tag |
| V8 | PX4 failsafe/geofence/max-altitude params as a second layer | WP-04, WP-05 | SOURCE CITED | S14 (position-loss, Offboard-loss). Geofence/max-alt specifics not covered |
| V9 | 3D occupancy backend on Jazzy (OctoMap or alternative) | WP-11 | NOT STARTED | Not covered by R1 → ADR-3 |
| V10 | Frontier exploration / multi-robot exploration references | WP-14 | SOURCE CITED | S8 FUEL, S9 RACER, S17 rendezvous: **method baselines only**; not Jazzy/PX4 dependencies |
| V11 | HUD transport: `rosbridge_suite` vs `foxglove_bridge` on Jazzy; TS client; binary map transfer | WP-06, WP-17 | SOURCE CITED (partial) | S19, S20 (Foxglove typed WS; S20 is historical). rosbridge not covered. Still needed: Jazzy package status for both → ADR-4 |
| V12 | Xbox controller on Linux: driver, `joy` indices, `/dev/input` passthrough | WP-10 | NOT STARTED | Not covered; WP-01 AC5 host gate covers visibility |
| V13 | Container runtime + GPU on Arch/Omarchy; Wayland for optional gz GUI | WP-01 | NOT STARTED | Not covered; R1 only says it is unvalidated → ADR-10 |
| V14 | Realistic RTF for N vehicles with LiDAR/thermal | WP-19 | SOURCE CITED (method) | S6 has sensor perf metrics; no capacity data. Measure via WP-07 AC4 + WP-19 → ADR-8 |
| V15 | Ollama `gpt-oss:20b` shell reliability; Codex Luna availability | Schedule | NOT STARTED | Check via `orchestrator_capabilities` at dispatch |
| V16 | **New:** LiDAR–IMU odometry on Jazzy (LIO-SAM ROS 2 port or alternatives) and EKF2 external-vision fusion for the tag | WP-20 | SOURCE CITED (method) | S10 (method), S12 (EKF2 external estimation, GNSS gating). Still needed: maintained Jazzy package + licence → ADR-6 |
| V17 | **New:** sim-time scheme across Gazebo/ROS/PX4 | WP-01, all | SOURCE CITED | S1 covers sim time. Still needed: concrete config for the tag → ADR-1 |
| V18 | **New:** PX4 SITL battery/energy model usable for recovery reserve | WP-15 | NOT STARTED | Needed for REQ-LL-4 |

Research scope reminder: simulation tooling only. Do not research real-world GNSS spoofing or jamming techniques, payloads, or targeting (EXC-1..4).
