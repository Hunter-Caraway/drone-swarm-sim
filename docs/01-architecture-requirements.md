# 01 — Architecture & Requirements Reference

Status: **Design baseline v0.2** (2026-11-24) — v0.1 plus external research input [R1](research/R1-perplexity-reference.md). Planning only; no code exists yet.
Audience: implementation, test, and review agents. Requirement IDs (`REQ-*`) are stable — cite them in briefs, reports, and reviews.

**Basis tags** (end of a requirement): `[OWNER]` project-owner requirement · `[SRC Sx]` supported by an R1 source (cited, not re-verified here) · `[ENG]` engineering inference · `[OPEN]` unresolved — proposed default in force, tracked in §14 · `[VALIDATE]` needs version-specific check (doc 04).
Untagged rows are `[OWNER]` restated or direct consequences of them.

> This is a simulator. Passing scenarios here is **not** real-world flight validation. [ENG]

---

## 1. Purpose and scope

A Gazebo simulation of a small cooperative drone swarm that **maps a fictional rubble district**, raises **observation reports** for an operator, explores **autonomously**, **recovers from communication loss**, and stays under **operator supervision** through a browser tactical HUD and an Xbox controller. Priority: a reproducible, observable simulator with bounded behaviour and falsifiable tests.

### In scope
- Simulation only (SITL): mapping, localization confidence, observation reports, exploration, leader-admissible space, link-loss recovery, leader succession, operator HUD and gamepad.
- Motion only via PX4's position/velocity setpoint interface, through one arbiter + safety gate per vehicle (§6).

### Out of scope (hard exclusions)
| ID | Exclusion |
|---|---|
| EXC-1 | Any payload, release mechanism, or effector modelling or control. |
| EXC-2 | Any targeting, tracking-for-engagement, pursuit, or "engage/strike/eliminate" logic or vocabulary. |
| EXC-3 | Real-hardware deployment, real radio stacks, flashing firmware to physical vehicles. |
| EXC-4 | Techniques to defeat, jam, or spoof real GNSS/radio systems. GPS degradation exists only as *simulated input* to a *detection/fallback* monitor. |

### Terminology rule (REQ-TERM-1)
Observations are **marked**, **dismissed**, or **re-observation requested**. Use "observation", "anomaly", "point of interest (POI)", "hazard", "landmark". Never target / engage / eliminate / neutralize in code, UI, logs, or docs.

### Simulator-truth rule (REQ-TRUTH-1) `[SRC R1 §4.5, ENG]`
Ground truth (Gazebo model poses, `gps_zones.yaml`, `thermal_sources.yaml`, link-model internals) may be read **only** by simulation emulators (sensor/comms/GPS injection) and `swarm_eval`. Autonomy, mapping, localization, mission, and HUD consume only what drones could sense or receive.

---

## 2. Platform stack

| Layer | Choice | Notes |
|---|---|---|
| Host | Omarchy (Arch Linux, Hyprland/Wayland) | Container, browser HUD, Xbox controller. Host graphics, networking, controller passthrough are **independent acceptance gates** `[ENG]`. |
| Container | Ubuntu 24.04 (Noble) | Docker or Podman; image `drone-swarm-sim:dev`. |
| Middleware | ROS 2 **Jazzy** | Jazzy↔Ubuntu 24.04 and Jazzy↔Harmonic pairing documented `[SRC S1, S4]`. |
| Simulator | Gazebo **Harmonic** | Headless server default. Thermal camera supported `[SRC S6, S7]`; headless EGL for gpu_lidar/thermal `[VALIDATE]`. |
| Autopilot | **PX4 SITL**, multi-instance | Release pin `[VALIDATE]` — candidates documented at v1.16–v1.18 `[SRC S2, S3, S16]`. |
| PX4↔ROS | Micro XRCE-DDS Agent (one shared) + `px4_msgs` | Unique client key + namespace per vehicle `[SRC S2]`; `px4_msgs` must match the PX4 tag. |
| Sensors bridge | `ros_gz_bridge` / `ros_gz_image` | Not every message/field bridges automatically `[SRC S5]`. |
| HUD transport | `rosbridge_suite` **or** `foxglove_bridge` — ADR-4 `[OPEN]` | Typed WebSocket pattern `[SRC S19, S20]`. Either way, commands go through the command gateway (§11). |
| Gamepad | ROS `joy` node in container (`/dev/input` passthrough) | Canonical input path; browser Gamepad API is fallback only. Button indices `[VALIDATE]`. |
| Time | One sim-time scheme across Gazebo, ROS, PX4 `[SRC S1]` | `use_sim_time: true` for ROS nodes; scheme recorded in ADR-1. |

```
┌──────────── Omarchy host ────────────┐      ┌──────────────── Ubuntu 24.04 container ────────────────┐
│ Browser: tactical HUD (:8080)  ◄─────┼─ ws ─┤ rosbridge|foxglove_bridge   static HUD server (:8080) │
│ Xbox controller (/dev/input/js*) ────┼──────► joy_node → swarm_operator (command gateway)           │
│ (optional) gz GUI via XWayland       │      │ gz sim -s ◄─► PX4 SITL ×N ◄─► XRCE-DDS agent (shared)    │
│ GPU (/dev/dri or nvidia runtime) ────┼──────► ROS 2 Jazzy swarm nodes (§4)                          │
└──────────────────────────────────────┘      └─────────────────────────────────────────────────────────┘
```

---

## 3. World: fictional rubble district

| ID | Requirement |
|---|---|
| REQ-W-1 | Fixed, fictional, compact district (no real location or real-map import). Origin `(0,0)` = district/mission center, ENU `map` frame. |
| REQ-W-2 | 2–3 damaged buildings, max structure height **≤ 25 m** (leader at 30 m keeps ≥ 5 m clearance). |
| REQ-W-3 | Rubble, debris piles, partial walls, ≥ 4 named fictional **landmarks**; include at least one overhang (partially collapsed floor/canopy) to exercise clearance checks `[SRC R1 §7.7]`. |
| REQ-W-4 | Thermal sources (Gazebo temperature properties): warm POIs and hot hazards; include at least one low-contrast POI and one POI occluded from some viewpoints `[SRC R1 §7.2]`. Setup `[VALIDATE]`. |
| REQ-W-5 | GPS zones in `config/gps_zones.yaml` (truth file, REQ-TRUTH-1): `id`, polygon, `kind ∈ {weak, denied, inconsistent}`, effect params. (`inconsistent` = simulated bias/drift/jumps; replaces v0.1 "compromised".) |
| REQ-W-6 | Hard boundary: circle `R_bound` (default 120 m) plus district polygon. |
| REQ-W-7 | Launch/recovery pad with an **explicitly declared initial safe volume** in the scenario manifest (bootstrap of §7) `[ENG]`. |
| REQ-W-8 | Base terrain is a **flat ground plane at z = 0**; buildings, rubble, overhangs are obstacles. Thus AGL (terrain) = height above z = 0 (§6) `[ENG; confirm]`. |

---

## 4. Software architecture

### 4.1 Components → ROS 2 packages
| Package | Owns | Must not own |
|---|---|---|
| `swarm_interfaces` | All msgs/srvs/actions (§10) | Logic |
| `swarm_bringup` | Scenario manifest (`vehicles.yaml`, `mission.yaml`), launch, spawning, bridges, sim clock, emulator launch | Live decisions |
| `swarm_world` | SDF world, models, truth files | — |
| `swarm_px4_adapter` | NED↔ENU, timestamps, directed commands/acks, Offboard proof-of-life, arm/takeoff/land/hold | Exploration semantics |
| `swarm_safety` | `command_arbiter` (autonomy vs manual-leader vs hold) → `safety_gate` (§6) | Mapping, mission logic |
| `swarm_localization` | LiDAR–IMU odometry + gated GNSS, uncertainty, estimator health, reset events, confidence state (§8.4) | Simulator truth |
| `swarm_mapping` | Occupancy/visibility, provenance, deltas, merge, frontiers, coverage layers | Operator permissions |
| `swarm_perception` | LiDAR/thermal detection → observation candidates | Movement authority |
| `swarm_observations` | Observation lifecycle, de-dup, operator actions, re-observation requests | Movement authority |
| `swarm_envelope` | Leader-admissible evidence, conjunction, decay, admissible volumes (§7) | Flight setpoints |
| `swarm_planner` | Clearance-respecting paths/trajectories, `NavigateTo`, return corridors, escort geometry | Election |
| `swarm_mission` | Intent, region/frontier allocation, fan-out, structure-led scouting, contingency plan generation, aggregation | Safety bypass |
| `swarm_authority` | Election, terms, leases/fencing, rejoin (§9.3) | Trajectory generation |
| `swarm_agent` | Per-vehicle supervisor: health arbitration, link-loss SM (§9.2), phase management | Presentation |
| `swarm_comms` | Link emulator, heartbeats, relay, fault injection | Mission logic |
| `swarm_operator` | Command gateway: joystick mapping, typed/acknowledged requests, validation | Direct PX4 control |
| `swarm_dashboard` | Browser HUD (TS) | Any direct drone topic publish |
| `swarm_eval` | Truth comparisons, metrics, logs, scenario verdicts | Autonomy inputs |
| `swarm_tests` | `launch_testing` scenarios, fault scripts | — |

### 4.2 Per-vehicle control chain (one authoritative setpoint path) `[SRC S13, ENG]`
```
swarm_planner (auto) ─┐
manual-leader input ──┼─► command_arbiter ─► safety_gate ─► px4_adapter ─► PX4 (Offboard)
supervisor HOLD ──────┘                                          ▲ native failsafes stay active underneath
```
```
per vehicle:   localization ; mapping(local) ; perception ; planner ; arbiter+gate ; adapter ; agent(supervisor) ; authority
leader role:   mission ; mapping(merge) ; envelope ; observations ; relay        (inactive lifecycle on scouts; snapshot replicated)
global (sim):  comms_emulator ; gps_injector ; operator gateway ; HUD bridge ; swarm_eval ; scenario_runner
```

### 4.3 Identity, role, authority `[SRC S2, ENG]`
| ID | Requirement |
|---|---|
| REQ-ID-1 | `config/vehicles.yaml` lists per vehicle: logical ID, PX4 instance, MAV system ID, DDS client key, ROS namespace, Gazebo model name, sensor/TF frame names, spawn pose, comms endpoints. |
| REQ-ID-2 | Every vehicle gets an **explicit** namespace `/uav_N`, including PX4 instance 0 (whose default differs). |
| REQ-ID-3 | Identity (`uav_N`), role (leader/scout), and authority term are independent fields; role never changes identity or topics. |
| REQ-ID-4 | Directed-command addressing is tested on 3 vehicles before any autonomous motion (WP-04 gate). |
- Frames: `map` (ENU), `uav_N/odom`, `uav_N/base_link`, sensor frames from manifest. NED↔ENU only in the adapter.
- Topic roots: `/uav_N/*`, `/swarm/*`, `/operator/*`, `/sim/*` (emulators + eval only), `/eval/*`.

---

## 5. Swarm composition and roles

| ID | Requirement |
|---|---|
| REQ-S-1 | Initial: **3 quadcopters** — 1 leader + 2 scouts. |
| REQ-S-2 | Scale to **12** without interface changes. |
| REQ-S-3 | **Leader**: coordinates mission, aggregates observations and map, relays comms near the center, stays in leader-admissible space. Coordination, aggregation, and relay have separate interfaces even when co-hosted `[SRC R1 §4.3]`. |
| REQ-S-4 | **Scouts**: fan out into unknown sectors, map, adapt paths around obstacles, return observations; supply envelope evidence. Each scout keeps **local safety and recovery authority** and does not depend on the leader for immediate safety `[ENG]`. |
| REQ-S-5 | Same airframe for all (PX4 x500-class + LiDAR + thermal + GPS + IMU) `[VALIDATE model]`. |

---

## 6. Safety constraints (`swarm_safety`)

| ID | Constraint | Default |
|---|---|---|
| REQ-SAF-1 | Leader **preferred** band (mission phases) | 30–40 m AGL |
| REQ-SAF-2 | Scout **preferred** band (mission phases) | 10–20 m AGL |
| REQ-SAF-3 | **Hard** ceiling, all phases/modes | 50 m AGL |
| REQ-SAF-4 | **Hard** min clearance to obstacles/terrain, evaluated on swept vehicle volume + pose-uncertainty margin `[SRC R1 §7.7]` | 5 m |
| REQ-SAF-5 | Geofence | inside `R_bound` and district polygon |
| REQ-SAF-6 | Inter-vehicle separation | ≥ 8 m 3D `[OPEN]` |
| REQ-SAF-7 | Leader horizontal motion only inside fresh leader-admissible volume (§7) | ≥ 5 m margin to edge |
| REQ-SAF-8 | Unknown space = occupied | — |
| REQ-SAF-9 | All setpoints pass arbiter + gate; rejects/clamps logged as `SafetyEvent` and shown on HUD | — |
| REQ-SAF-10 | Gate/arbiter failure or input timeout ⇒ HOLD request; never "last command continues" | — |
| REQ-SAF-11 | PX4 native Offboard-loss and position-loss failsafes configured and **left active** beneath mission behaviour; they are observable and tested `[SRC S13, S14]` | params `[VALIDATE]` |
| REQ-SAF-12 | A HOLD that cannot be supported (localization UNRELIABLE) invokes the configured fallback (ADR-7) and is **reported as failed hold**, never as success `[SRC R1 §5.2]` | — |
| REQ-SAF-13 | Infeasible routes (no clearance-respecting path) are rejected with reason, not approximated | — |

**Phases and bands** `[ENG; confirm]`: bands are enforced in `MISSION` phase. `TAKEOFF`, `LANDING`, `ROLE_TRANSITION` (scout↔leader altitude), and `RECOVERY` allow vertical transit outside the band **only inside a fresh leader-admissible or declared-safe column**; ceiling, clearance, geofence apply in every phase.
**AGL** `[ENG; confirm]`: height above the terrain ground plane (REQ-W-8). Roofs, rubble and overhangs are obstacles handled by REQ-SAF-4, not by AGL.
**Fallback config (ADR-7)** `[ENG]`: on gate loss / input timeout the adapter stops streaming (watchdog **0.5 s**, < `COM_OF_LOSS_T`=1.0 s); PX4 Offboard-loss reaction configured to **`COM_OBL_RC_ACT=5` (Hold/loiter)**, with the position-loss failsafe handling the UNRELIABLE-localization case. Satisfies REQ-SAF-10/12 end-to-end.

---

## 7. Leader-admissible space (leader-safe envelope)

Representation `[ENG]`: 3D voxel columns on a 2 m horizontal grid spanning the leader band + clearance (25–45 m AGL), per-category evidence per voxel column.

| ID | Requirement |
|---|---|
| REQ-ENV-1 | Three **separate evidence categories**: `LIDAR_SCOUT` (scout LiDAR free-space evidence through the volume), `THERMAL_SCOUT` (scout thermal sweep of the volume and its clearance shell with no unresolved hot hazard), `LEADER_DISTANT` (leader observation of the volume from outside it). `[OWNER]` |
| REQ-ENV-2 | A volume is **admissible** only with the **conjunction** of all three, each fresh. Geometry clearance comes only from LiDAR; **thermal absence never implies clearance** `[SRC R1 §7.2]`. |
| REQ-ENV-3 | Each category decays independently (default TTL: LiDAR 300 s, thermal 300 s, leader 300 s `[OPEN]`). Score is a **policy score**, not a calibrated probability. |
| REQ-ENV-4 | Evidence carries provenance: source vehicle, measurement time, pose uncertainty, sensor footprint, occlusion. **Relay never refreshes evidence**; original measurement time is preserved. |
| REQ-ENV-5 | Evidence collected under localization confidence `UNRELIABLE` is rejected; a localization **reset** invalidates (or requires re-registration of) that vehicle's evidence since the last stable epoch. |
| REQ-ENV-6 | Bootstrap: only the manifest-declared initial safe volume (REQ-W-7) is admissible at start; the leader ascends inside it, then the envelope grows by verify-then-advance. |
| REQ-ENV-7 | "Distant leader observation" default: leader LiDAR rays traverse the volume with line of sight, from range ≥ 15 m and ≤ 60 m, ≥ 50 % voxel coverage `[OPEN]`. |
| REQ-ENV-8 | Expiry under the leader: if the leader's current volume goes stale, request priority refresh; after `T_grace` (60 s) without refresh, move to the freshest connected admissible volume; if none, hold and alert operator `[OPEN]`. |
| REQ-ENV-9 | Published states per volume: admissible / missing-{lidar,thermal,leader} / stale / rejected (with reason). Rendered on HUD. |

---

## 8. Perception, mapping, exploration, localization

### 8.1 Mapping
| ID | Requirement |
|---|---|
| REQ-MAP-1 | Per-vehicle 3D occupancy + visibility map from LiDAR (backend ADR-3 **ACCEPTED: OctoMap + custom wrapper** `[VALIDATE build-on-Jazzy]`); export 2.5D layers: occupancy, height, explored, visibility. |
| REQ-MAP-2 | Scouts send map deltas (with provenance + measurement time) to the leader; the leader merges into a versioned shared map and rebroadcasts compressed deltas. |
| REQ-MAP-3 | During link loss vehicles keep mapping locally (until the recovery limit, REQ-LL-4) and sync backlog on reconnect. |
| REQ-MAP-4 | Cells observed under degraded localization are tagged and down-weighted; localization resets trigger repair/invalidation `[SRC R1 §7.6]`. |
| REQ-MAP-5 | Observation dismissal never edits occupancy evidence `[SRC R1 §4.8]`. |

### 8.2 Exploration (mission, hub-and-spoke initially) `[OWNER + SRC S8, S9, S17 as baselines]`
| ID | Requirement |
|---|---|
| REQ-EXP-1 | **Center-origin, bounded-radius, greedy frontier** exploration within `R_explore`. |
| REQ-EXP-2 | Greedy assignment of viewpoints/frontiers by a transparent score: `gain − α·travel − β·r_center − γ·loc_uncertainty − δ·comm/recovery_cost − ε·redundant_coverage`; exclusive claims with hold time. Start with **two dynamically reassigned scout sectors** `[ENG]`. |
| REQ-EXP-3 | **Adaptive fan-out**: dispatched count and angular spread adapt to link quality, frontier distribution, localization confidence, and energy reserve. |
| REQ-EXP-4 | **Structure-led scouting**: perimeter/facade passes at ≥ 5 m clearance. |
| REQ-EXP-5 | **Autonomous intent** (operator-set, §11.3) bounds everything; never exceeds `R_explore`/`R_bound`. |
| REQ-EXP-6 | Not every point must be visited. Report **mapped**, **occluded**, **unreachable**, and **deferred** regions separately. Coverage denominator (evaluation only): truth-observable free/surface area within `R_explore` reachable under clearance rules `[SRC R1 §7.6]`. |
| REQ-EXP-7 | Completion: no reachable frontier remains → swarm converges to admissible holding volumes and reports coverage. |
| Method refs | FUEL `[S8]`, RACER `[S9]`, intermittent rendezvous `[S17]` are comparison baselines, **not** dependencies. |

### 8.3 Observations (non-blocking alerts)
| ID | Requirement |
|---|---|
| REQ-OBS-1 | Kinds: THERMAL_ANOMALY, HOT_HAZARD, STRUCTURE, LANDMARK; fields: id, position + covariance, confidence, sources, first/last measurement time, status. |
| REQ-OBS-2 | Lifecycle: `NEW → MARKED | DISMISSED | REOBSERVE_REQUESTED → REOBSERVED → (MARKED | DISMISSED)`. |
| REQ-OBS-3 | Operator actions exactly: **mark**, **dismiss**, **request re-observation**; re-observation becomes a scout task. Alerts never block the HUD or autonomy. |
| REQ-OBS-4 | Spatial de-dup (3 m) across vehicles at the leader. No observation through occluding geometry (eval check). |

### 8.4 Localization and confidence `[SRC S10, S12 + ENG]`
| ID | Requirement |
|---|---|
| REQ-LOC-1 | Baseline: LiDAR–IMU odometry + **gated** GNSS. Integration pattern is ADR-6 **ACCEPTED: EKF2-local (gated GNSS) baseline first; external LIO→EKF2 deferred** to a later enhancement WP (owner, 2026-11-24). Thermal is **not** a localization input initially (S11 is a later experiment). |
| REQ-LOC-2 | Confidence state: `NOMINAL | DEGRADED | UNRELIABLE | RECOVERING`, each with reason codes (e.g., `GNSS_ABSENT`, `GNSS_NOISY`, `GNSS_INCONSISTENT`, `ODOM_STALE`, `ESTIMATOR_RESET`, `COVARIANCE_HIGH`). Replaces v0.1 NOMINAL/DEGRADED/DENIED/SUSPECT. |
| REQ-LOC-3 | Inputs: estimate validity, covariance/diagnostics, measurement age, GNSS quality, external-odometry freshness, reset events, GNSS-vs-odometry residual. Never satellite count alone. Hysteresis + recovery dwell (default 10 s `[OPEN]`). |
| REQ-LOC-4 | Responses: DEGRADED → reduce speed, tag map; UNRELIABLE → stop exploration, HOLD if supported else fallback (REQ-SAF-12), reject envelope evidence; RECOVERING → no new evidence until NOMINAL/DEGRADED dwell passes. |
| REQ-LOC-5 | GPS faults tested separately: absent, noisy/intermittent, plausibly biased/drifting/jumping, reacquisition — via PX4 SITL failure injection `[SRC S15, S16]` where supported, else an explicitly identified custom fault layer (ADR-5). Detection + fallback only (EXC-4). |
| REQ-LOC-6 | Correlated estimate paths are documented (e.g., GNSS used in both EKF2 and residual check) rather than treated as independent. |

---

## 9. Communication, failure handling, recovery

### 9.1 Link emulation and failure taxonomy
Links are emulated (one DDS domain): vehicles publish on `/uav_N/comms/out`; `comms_emulator` forwards per link model: range, LOS raycast vs world geometry, loss, latency, **asymmetry**, **bandwidth**, **duplication** `[SRC R1 §7.4]`. Fault injection: `/sim/comms/inject`. Relay enforcement: drone nodes never subscribe across namespaces (lint + test).
Topology `[CONFIRMED]`: scouts ↔ leader ↔ operator. The operator communicates only with the current leader; scouts have no default direct operator link. After leader loss, only the elected replacement leader restores the operator path.

| Failure | Detected by | Handled by | Not confused with |
|---|---|---|---|
| Scout↔leader mission link loss | heartbeat freshness, per direction | link-loss SM (§9.2) | PX4 interface loss |
| Leader↔operator link loss | gateway heartbeat | REQ-LL-7 | — |
| Companion↔PX4 control-interface loss | Offboard proof-of-life | **PX4 native failsafe** (REQ-SAF-11) | mission link loss |
| Localization failure | REQ-LOC-2 | REQ-LOC-4 / REQ-SAF-12 | link loss |
| Vehicle failure (health, battery) | supervisor | land/return per ADR-7; succession if leader | link loss |

Defaults `[OPEN]`: link `SUSPECT` when heartbeat RX ratio < 0.6 over 3 s; `LOST` when no heartbeat for 3 s.

### 9.2 Scout link-loss state machine `[OWNER sequence; SRC S17 + ENG detail]`
```
EXPLORE ──ratio<0.6──► LINK_SUSPECT ──no HB 3 s──► L1_LOCAL_MAP_RECONNECT ──T1 (10 s)──► L2_RENDEZVOUS
   ▲                        │ recovers                    │ reconnect                        │ reconnect / T2 (30 s)
   │                        ▼                             ▼                                  ▼
   │                     EXPLORE                 sync ► EXPLORE                     L3_RETURN_TO_VERIFIED_SAFE_AREA
   │                                                                                         │ arrives or reconnects
   │                                                                                         ▼
   └──────────────── operator RELEASE ◄──────────────── RECOVERED_ESCORT (latched)
Any state ──(no valid corridor | reserve below limit | localization UNRELIABLE)──► CONTINGENCY_FAILED → ADR-7 fallback + alert
```
| ID | Requirement |
|---|---|
| REQ-LL-1 | **Contingency plan preloaded**: while connected, the leader sends each scout a `ContingencyPlan` (rendezvous holding slot, return corridor through verified free space, safe-area holding slot, timers, reserve limit), refreshed ≥ every 10 s and on change. A disconnected scout acts only on its last plan + local map; recovery never requires new instructions over the failed link. |
| REQ-LL-2 | L1: stop task progress; bounded local mapping (≤ 10 m back-track toward last good-link point); attempt reconnect. |
| REQ-LL-3 | L2 (owner: "leader safe-envelope convergence / scout retreat"): scout retreats to its preassigned rendezvous slot near the leader's planned convergence point; the leader, independently, converges toward the envelope center to maximize relay coverage. Slots are spatially separated. |
| REQ-LL-4 | Optional mapping stops when energy reserve reaches the recovery limit (default: energy to reach safe area + 30 % `[OPEN]`). |
| REQ-LL-5 | L3: return via the preloaded corridor to the verified safe-area holding slot (this is **not** PX4 Return mode). |
| REQ-LL-6 | **RECOVERED_ESCORT**: on reconnect/arrival, the scout **escorts the leader** — holds an independently planned, separated relative station near the leader inside verified space (no blind trajectory copying) — and takes no new tasks until **operator release**. Latched across reconnects. `[OWNER per R1 §1.4; corrects v0.1 "escorted-hold" reading]` |
| REQ-LL-7 | Leader↔operator loss: leader converges to envelope center; swarm continues current intent only in already-verified space; no envelope expansion until restored `[OPEN]`. |
| REQ-LL-8 | All transitions, guards, timeouts and failure exits are explicit params and logged events. |

### 9.3 Leader succession — three separate problems `[OWNER rule; SRC S18 for agreement; ENG]`
**(a) Eligibility and ranking**
| ID | Requirement |
|---|---|
| REQ-SUC-1 | Leader loss = leader heartbeat absent `T_leader` (5 s) **at a majority of the electorate**, or leader self-reports critical health. Partitions where only some scouts lose the leader are handled by link-loss SM, not election. `[OPEN]` |
| REQ-SUC-2 | Eligible = healthy (no critical faults, energy ≥ role-transition reserve) **and** localized (NOMINAL or DEGRADED) **and** connected (heartbeats to a majority within window). |
| REQ-SUC-3 | "Closest" = shortest **clearance-respecting path length** through known-free space from the candidate to the leader's last known position. Tie-break: health score, then lower logical ID `[OPEN]`. |

**(b) Agreement and fencing**
| ID | Requirement |
|---|---|
| REQ-SUC-4 | Raft-style terms: monotonically increasing; candidate requests votes; voters grant one vote per term only to the top-ranked eligible candidate by their view; win = majority of the **membership** recorded in the last replicated snapshot (initially 3 → needs 2). |
| REQ-SUC-5 | No quorum ⇒ **no new leader**; scouts run the link-loss SM toward their preloaded safe-area slots and await recovery. The operator has no direct scout-control fallback. `[CONFIRMED]` |
| REQ-SUC-6 | Fencing: leader authority is a **lease** (3 s) renewed by majority acks; an unrenewed leader stops issuing assignments; all vehicles reject commands with stale term or expired lease. A returning old leader rejoins as scout; terms never regress. |
| REQ-SUC-7 | Mission snapshot (intent, map version, envelope, claims, observations, contingency plans, membership) replicated every 5 s; successor resumes from it. |

**(c) Physical role transition**
| ID | Requirement |
|---|---|
| REQ-SUC-8 | Winner enters `ROLE_TRANSITION`: travels by validated corridor to the nearest fresh admissible column, then climbs inside it. Election never bypasses transition safety; if no admissible column is reachable, it leads from scout altitude, hold-only, no envelope expansion. |
| REQ-SUC-9 | Control mode after succession = AUTO; if previous was Manual Leader, new leader holds and HUD prompts operator `[OPEN]`. |
| REQ-SUC-10 | One vehicle left: acts as leader, hold-only within envelope, no expansion. |

---

## 10. Interfaces (`swarm_interfaces`, draft v0.2)

**Common metadata** `Meta` (embedded where applicable) `[ENG]`: `schema_version, vehicle_id, mission_id, frame_id, measurement_time, publication_time, sequence, valid_until, provenance (source ids), quality (uncertainty/score + reason codes), authority_term`. Units SI; clock = sim time; evidence freshness, command freshness, sensor freshness, and authority validity are **separate** fields.

| Interface | Kind | Key fields |
|---|---|---|
| `DroneStatus` | msg | Meta, role, phase, pose, alt_agl, energy, loc_state + reasons, link states, link-loss SM state, control_mode, health |
| `SwarmState` | msg | Meta, leader_id, term, lease_expiry, membership[], `DroneStatus[]` |
| `Heartbeat` | msg | Meta, role, term, seq |
| `MissionIntent` | msg | Meta, explore_radius_m, mode, priority_structure_ids[], seq |
| `TaskAssignment` | msg | Meta, task_id, drone_id, type (FRONTIER, STRUCTURE_PERIMETER, ENVELOPE_VERIFY, REOBSERVE, HOLD, RENDEZVOUS, RETURN_SAFE_AREA, ESCORT_LEADER), goal, constraints |
| `ContingencyPlan` | msg | Meta, drone_id, rendezvous_slot, return_corridor[], safe_area_slot, timers, reserve_limit |
| `EvidenceUpdate` | msg | Meta, category (LIDAR_SCOUT, THERMAL_SCOUT, LEADER_DISTANT), voxel ids, coverage, occlusion |
| `LeaderAdmissibleSpace` | msg | Meta, version, grid meta, per-volume state + reason + per-category age |
| `MapDelta` | msg | Meta, base_version, layer, compressed cells |
| `ObservationReport` | msg | Meta, id, kind, position, covariance, confidence, status |
| `ObservationAction` | srv | observation_id, action ∈ {MARK, DISMISS, REQUEST_REOBSERVE}, note → accepted, reason |
| `LocalizationState` | msg | Meta, state, reasons[], covariance summary, residual_m, reset_count |
| `LinkQuality` | msg | Meta, from, to, ratio, latency_ms, state |
| `OperatorRequest` / `OperatorAck` | msg | seq, type (TOGGLE_MODE, MANUAL_VELOCITY, HOLD, RELEASE_DRONE, SET_INTENT, APPOINT_LEADER), payload / accepted, reason |
| `VoteRequest` / `VoteReply` / `LeaseRenew` | msg | term, candidate, rank evidence / granted / ack |
| `NavigateTo` | action (planner) | goal, max speed, tolerance → feedback; result incl. INFEASIBLE |
| `SafetyEvent` | msg | Meta, rule_id, action (REJECT/CLAMP/HOLD/HOLD_FAILED), detail |
| `Setpoint` | msg | Meta, type (POSITION, VELOCITY), position, yaw, velocity, yaw_rate, max_speed_mps — gated setpoint on the control chain (WP-02a amend-1) |
| `VehicleCommand` | msg | Meta, vehicle_id, command (ARM, DISARM, TAKEOFF, LAND, HOLD), command_id, altitude_m (WP-02a amend-1) |
| `VehicleCommandAck` | msg | Meta, vehicle_id, command, command_id, stage (RECEIVED, REJECTED, PX4_ACK, COMPLETED, FAILED), detail (WP-02a amend-1) |

---

## 11. Operator interface

### 11.1 Browser HUD (2D tactical top-down)
| ID | Requirement |
|---|---|
| REQ-HUD-1 | Local metric top-down map, north-up default, compass strip, leader chevron, role icons. Style mood: `docs/assets/hud-style-reference.png` — original look. |
| REQ-HUD-2 | Initially only the **coarse mission boundary** (R_bound, district outline, R_explore ring). |
| REQ-HUD-3 | Progressive **fog-of-war** from explored mask; structures outlined as mapped; **landmarks** labelled once observed; **coverage** summary incl. occluded/unreachable/deferred. |
| REQ-HUD-4 | Overlays: admissible space (+ missing category), frontiers + claims, paths, detected GPS-degraded regions, links, observations, rendezvous/safe-area slots. |
| REQ-HUD-5 | Per-vehicle cards: role, phase, alt AGL, energy, localization state + reasons, link states, link-loss SM state, task, term. |
| REQ-HUD-6 | **Stale and unknown data shown explicitly** (age badges, greyed). |
| REQ-HUD-7 | Mode indicator: requested vs acknowledged AUTO/MANUAL LEADER; 3 s chord ring; deadman state. |
| REQ-HUD-8 | **Non-blocking** observation panel: mark / dismiss / request re-observation. |
| REQ-HUD-9 | Intent panel; `AWAITING RELEASE` (escort latch) with release; appoint-leader when no quorum. |
| REQ-HUD-10 | Default HUD path carries downsampled state and map deltas only — no raw sensor streams. All inputs go to the `swarm_operator` gateway as typed, acknowledged requests; never to PX4 setpoints `[SRC R1 §4.8]`. |

### 11.2 Xbox controller — "Manual Leader" is an application mode, **not PX4 Manual** (PX4 stays in Offboard) `[OWNER + ENG]`
| ID | Requirement |
|---|---|
| REQ-PAD-1 | **LB + RB held continuously 3 s** → one Auto ↔ Manual Leader toggle request. Early release cancels. |
| REQ-PAD-2 | The chord is **consumed**: it can never produce movement; both bumpers must be released before another toggle can arm. |
| REQ-PAD-3 | After entering Manual Leader, movement requires a **fresh LB press** (the chord's LB does not count). |
| REQ-PAD-4 | Movement only while LB held. LB release, stale `joy` (> 0.5 s), disconnect, or (browser fallback) focus loss ⇒ braking + HOLD request within a declared budget (default 100 ms command response; stopping distance evaluated separately). |
| REQ-PAD-5 | Axes `[OPEN]`: left stick horizontal velocity (heading-relative), right X yaw rate, right Y climb rate; all through arbiter + gate; cannot bypass envelope, band, ceiling, clearance. |
| REQ-PAD-6 | Buttons `[OPEN]`: D-pad cycle observation; A mark, B dismiss, X request re-observation, Y acknowledge/release (hold-to-confirm). |
| REQ-PAD-7 | Manual applies to the leader only; scouts stay autonomous. |

### 11.3 Autonomous intent
`explore_radius_m` (≤ R_bound − margin), `mode` (frontier / structure-led / hold), priority structures/landmarks. Sequenced, acknowledged; HUD shows pending vs active.

---

## 12. Performance and scaling `[SRC S6 + ENG]`
- Test at **1, 3, 6, 12** vehicles, adding workloads incrementally: flight → LiDAR → thermal → localization → mapping → coordination → HUD → logging.
- Measure RTF, CPU/GPU, memory, sensor age/rate, control jitter, map latency, unexpected failsafes. **Numeric budgets are declared in ADR-8 before tests run**; interactive and batch results reported separately; reduced-fidelity runs labelled.
- No hard-coded fleet sizes; map deltas rate-limited; hierarchical fan-out deferred but not precluded.

## 13. Non-functional requirements
| ID | Requirement |
|---|---|
| NFR-1 | One-command bringup `scripts/sim up --drones N --scenario <name>` (headless default). |
| NFR-2 | Seeded noise, scripted faults, recorded rosbags. |
| NFR-3 | Unit tests without Gazebo; integration via headless `launch_testing`. |
| NFR-4 | Per-run metrics from `swarm_eval`: coverage (with denominator), occupancy accuracy + false-free rate, safety/envelope/ceiling violations (0), min clearance, loc-confidence vs truth error, link-loss recoveries, succession time, conflicting-authority intervals (0). |
| NFR-5 | Tunables in YAML under `swarm_bringup/config/`; defaults documented here. No threshold is claimed as research-established. |

## 14. Open decisions (defaults in force until confirmed)
| # | Question | Default in force | Ref |
|---|---|---|---|
| O1 | AGL definition / terrain | Flat ground plane z = 0; obstacles via clearance | REQ-W-8 |
| O2 | Band vs phase interaction | Bands in MISSION only; vertical transit in verified columns | §6 |
| O3 | "Distant leader observation" | LiDAR rays, LOS, 15–60 m, ≥ 50 % coverage | REQ-ENV-7 |
| O4 | Evidence TTLs; expiry under leader | 300 s each; T_grace 60 s → retreat → hold | REQ-ENV-3/8 |
| O5 | Recovered-escort meaning | Scout escorts leader until release (corrected) | REQ-LL-6 |
| O6 | Recovery reserve | Energy to safe area + 30 % | REQ-LL-4 |
| O7 | Operator reachability after leader loss | Restored only after an elected replacement leader establishes the relay path; no direct scout fallback | §9.1 |
| O8 | Leader-loss definition | Majority-observed HB loss or self-report | REQ-SUC-1 |
| O9 | "Closest" metric | Clearance-respecting path length to last leader pose | REQ-SUC-3 |
| O10 | Electorate / no-quorum | Snapshot membership majority; no quorum ⇒ no leader and scouts recover to safe-area slots | REQ-SUC-4/5 |
| O11 | Mode after succession | AUTO; hold + prompt if was Manual | REQ-SUC-9 |
| O12 | Comms parameters | 3 s windows/timeouts; range/LOS/loss/latency/asym/bandwidth per ADR-2 | §9.1 |
| O13 | Gamepad axes/buttons | As REQ-PAD-5/6 | §11.2 |
| O14 | Inter-vehicle separation | 8 m | REQ-SAF-6 |

## 15. ADRs required (WP-00)
ADR-1 sim-time scheme · ADR-2 comms model params · ADR-3 map backend · ADR-4 HUD transport (rosbridge vs foxglove_bridge) · ADR-5 GPS fault injection method · ADR-6 localization integration (external LIO→EKF2 vs separate) · ADR-7 fallback when hold unsupported / vehicle failure · ADR-8 performance budgets · ADR-9 PX4/XRCE/`px4_msgs` version pin · ADR-10 container runtime + GPU path · ADR-11 path planner algorithm (`swarm_planner`; D\* Lite vs A\* vs sampling vs Nav2).

Decided (owner, 2026-11-24): [ADR-7](adr/ADR-7-hold-fallback.md) ACCEPTED (Option A, PX4 native failsafes); [ADR-3](adr/ADR-3-map-backend.md) OctoMap + wrapper; [ADR-6](adr/ADR-6-localization-integration.md) EKF2-local baseline first (LIO→EKF2 deferred); [ADR-11](adr/ADR-11-path-planner-algorithm.md) D\* Lite. All ACCEPTED. Index + format: [docs/adr/](adr/README.md).
