# R1 — External research input: Multi-UAV civilian research simulator reference

- **Origin:** Perplexity output, pasted by the project owner into the planning thread on 2026-11-24.
- **Status:** Input received. Citations are as supplied; **this workspace has not re-fetched or re-verified the URLs**. Treat claims as "source-cited", not "confirmed against the pinned versions".
- **Use:** supporting context for doc 01 v0.2 and doc 04. Project-owner requirements override suggestions here. Simulation results are never real-world flight validation.

## Sources (as supplied)
| ID | Source | URL | Supports | Stated limitation |
|---|---|---|---|---|
| S1 | PX4 ROS 2 User Guide (rolling main) | https://docs.px4.io/main/en/ros2/user_guide | Jazzy/Ubuntu guidance, ROS/PX4 interfaces, frames, QoS, sim time | Version-sensitive |
| S2 | PX4 v1.17 Multi-Vehicle Simulation with ROS 2 | https://docs.px4.io/v1.17/en/ros2/multi_vehicle | Shared XRCE agent, unique clients, namespaces, system IDs, directed commands | No coordination/collision avoidance |
| S3 | PX4 v1.18 Multi-Vehicle Simulation with Gazebo | https://docs.px4.io/v1.18/en/sim_gazebo_gz/multi_vehicle_simulation | Multi-vehicle spawning | No capacity guarantee |
| S4 | Gazebo: Installing Gazebo with ROS | https://gazebosim.org/docs/latest/ros_installation/ | Jazzy–Harmonic pairing | Rolling page |
| S5 | Gazebo Harmonic: ROS 2 integration | https://gazebosim.org/docs/harmonic/ros2_integration/ | `ros_gz_bridge` | Not all messages bridged |
| S6 | Gazebo Harmonic feature comparison | https://gazebosim.org/docs/harmonic/comparison/ | Thermal camera support; sensor perf metrics | Presence ≠ fidelity |
| S7 | Gazebo Sensors 6 thermal camera | https://gazebosim.org/api/sensors/6/thermalcameraigngazebo.html | Temperature rendering, formats, quantization | Older API generation |
| S8 | FUEL (Zhou et al., RA-L 2021) | https://researchportal.hkust.edu.hk/en/publications/fuel-fast-uav-exploration-using-incremental-frontier-structure-an/ | Incremental frontiers, hierarchical planning | Method reference only |
| S9 | RACER (Zhou, Xu, Shen, 2022) | https://arxiv.org/abs/2209.08533 | Decentralized multi-UAV allocation | Verify code/version |
| S10 | LIO-SAM (Shan et al., IROS 2020) | https://arxiv.org/abs/2007.00258 | LiDAR–IMU factor graph, absolute constraints | No thermal fusion |
| S11 | Edge-based thermal-inertial odometry (Wang et al., 2022) | https://arxiv.org/abs/2210.10033 | Thermal–inertial localization | Needs reproduction |
| S12 | PX4 EKF2 tuning (rolling main) | https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf | GNSS gating, external estimation, diagnostics | Params vary by version |
| S13 | PX4 Offboard mode (rolling main) | https://docs.px4.io/main/en/flight_modes/offboard | Proof-of-life, setpoints, Offboard-loss handling | Not a planner |
| S14 | PX4 Safety (failsafe) configuration | https://docs.px4.io/main/en/config/safety | Native position-loss / Offboard-loss responses | No rendezvous/escort/election |
| S15 | PX4 Simulate Failsafes | https://docs.px4.io/main/en/simulation/failsafes | SITL GPS-loss experiments | Check against release |
| S16 | PX4 v1.16 System Failure Injection | https://docs.px4.io/v1.16/en/debug/failure_injection | Console/MAVSDK injection, `SYS_FAILURE_EN` | Development-stage |
| S17 | Intermittent Rendezvous (da Silva et al., 2023/2024) | https://arxiv.org/abs/2309.13494 | Communication-aware exploration, map exchange | Sim + ROS PoC only |
| S18 | Raft (Ongaro & Ousterhout, 2014) | https://www.usenix.org/system/files/conference/atc14/atc14-paper-ongaro.pdf | Terms, voting, election timers | Not aerial eligibility |
| S19 | Foxglove 3D panel | https://docs.foxglove.dev/docs/visualization/panels/3d | Overlays, transforms, markers | Not a HUD spec |
| S20 | Foxglove WebSocket protocol announcement (2021) | https://foxglove.dev/blog/announcing-the-foxglove-websocket-protocol | Typed WebSocket visualization | Historical; verify current |

## Findings adopted into doc 01 v0.2
| # | Finding | Basis | Where adopted |
|---|---|---|---|
| F1 | Explicit per-vehicle identity manifest; instance-0 default namespace differs, so namespace every vehicle explicitly; role ≠ identity ≠ authority term | S2, S3 + ENG | doc 01 §4.3, REQ-ID-* |
| F2 | One authoritative setpoint path per vehicle; PX4 native Offboard-loss and position-loss failsafes stay underneath mission behaviour | S13, S14 | REQ-SAF-10/11, §9.1 |
| F3 | Distinguish mission-link loss, operator-link loss, PX4 control-interface loss, localization failure, vehicle failure | S13, S14 + ENG | §9.1 failure taxonomy |
| F4 | Localization: LiDAR–IMU + gated GNSS first; thermal for observations/verification only; thermal localization a later experiment | S10, S12, S11 + ENG | §8.4 |
| F5 | Confidence states with reason codes, hysteresis, recovery dwell; multiple signals; no simulator truth in autonomy | S12, S15 + ENG | REQ-LOC-*, REQ-TRUTH-1 |
| F6 | Leader-admissible evidence: separate categories, conjunction, applied to 3D flight volume, independent decay, relay does not refresh, invalidate on localization reset, thermal absence ≠ clearance | ENG (project policy) | §7 |
| F7 | A disconnected scout cannot receive a new convergence plan → contingency plans must be preloaded | S17 + ENG | §9.2 REQ-LL-* |
| F8 | Recovered scout **escorts the leader** until operator release (owner phrasing in research §1.4) | OWNER | §9.2 (corrects v0.1 reading) |
| F9 | Succession = candidate ranking + agreement (terms, majority, stale-leader fencing) + physical transition, as separate problems | S18 + ENG | §9.3 |
| F10 | Controller: consume chord; fresh LB press after entering Manual; release/stale/disconnect/focus loss ⇒ brake + hold; failed hold invokes fallback, never reported as success; "Manual Leader" ≠ PX4 Manual mode | ENG | §11.2 |
| F11 | HUD via typed command gateway; no browser input to PX4 setpoints; stale/unknown shown explicitly; dismissal separate from occupancy | S19, S20 + ENG | §11.1 |
| F12 | Common message metadata with separate measurement/publication/validity times and authority term | ENG | §10 |
| F13 | Exploration scoring includes localization uncertainty and comm/recovery cost; coverage denominator defined; occluded/unreachable/deferred reported separately; FUEL/RACER as baselines, not deps | S8, S9 + ENG | §8.2 |
| F14 | Performance tested at 1/3/6/12 with incremental workloads; budgets declared before testing; interactive vs batch reported separately | S6 + ENG | §12, WP-19 |

## Open questions raised (tracked in doc 01 §14)
Closest-scout metric; leader-loss definition; electorate and no-quorum behaviour; "distant leader observation" definition; envelope expiry under the leader; AGL definition; comms simulation parameters; relay enforcement; recovery reserve; performance budgets; exact repositories/releases.
