# 01 — Architecture & Requirements Reference

Status: **Agreed design baseline v0.1** (2026-11-24). Planning only; no code exists yet.
Audience: implementation, test, and review agents. Requirement IDs (`REQ-*`) are stable — cite them in briefs, reports, and reviews.

> Items marked **[VALIDATE]** depend on the external research checklist in
> [`04-research-validation-checklist.md`](04-research-validation-checklist.md). That research has **not** been performed
> (Perplexity is unavailable in this workspace). Treat these values as provisional until the checklist is closed.

---

## 1. Purpose and scope

A Gazebo simulation of a small cooperative drone swarm that **maps a fictional rubble district**, raises **perception alerts** for an operator, explores **autonomously**, **recovers from communication loss**, and stays under **operator control** through a tactical dashboard and an Xbox controller.

### In scope
- Simulation only (SITL). Mapping, perception observation reports, autonomy (exploration, envelope management, succession), link-loss recovery, operator dashboard and gamepad control.
- Motion is commanded only through PX4's standard position/velocity setpoint interface, behind a single safety layer (§6).

### Out of scope (hard exclusions — agents must not add these)
| ID | Exclusion |
|---|---|
| EXC-1 | Any payload, release mechanism, or effector modelling or control. |
| EXC-2 | Any targeting, tracking-for-engagement, pursuit, or "engage/strike/eliminate" logic or vocabulary. |
| EXC-3 | Real-hardware deployment, real radio stacks, flashing firmware to physical vehicles. |
| EXC-4 | Techniques to defeat, jam, or spoof real GNSS/radio systems. GPS degradation exists only as *simulated input* to a *detection/fallback* monitor. |

### Terminology rule (REQ-TERM-1)
Observation reports are things the operator can **mark**, **dismiss**, or **request re-observation** of. Use "observation", "point of interest (POI)", "thermal anomaly", "hazard", "landmark". Never use target / engage / eliminate / neutralize in code identifiers, UI text, logs, or docs.

---

## 2. Platform stack

| Layer | Choice | Notes |
|---|---|---|
| Host | Omarchy (Arch Linux, Hyprland/Wayland) | Runs the container, browser dashboard, Xbox controller. |
| Container | Ubuntu 24.04 (Noble) | Docker or Podman; single image `drone-swarm-sim:dev`. |
| Middleware | ROS 2 **Jazzy** | `rclpy` default; `rclcpp` where performance needs it (mapping, comms emulator). |
| Simulator | Gazebo **Harmonic** (gz-sim 8) | Run headless server in container (`gz sim -s`); GUI optional. **[VALIDATE]** headless EGL rendering for gpu_lidar/thermal. |
| Autopilot | **PX4 SITL** (gz bridge, multi-instance) | Version pin **[VALIDATE]** (must support Harmonic + Jazzy `px4_msgs`). |
| PX4↔ROS | Micro XRCE-DDS Agent + `px4_msgs` | One agent, multiple clients, per-instance namespaces **[VALIDATE]**. |
| Sensors bridge | `ros_gz_bridge` / `ros_gz_image` | LiDAR, thermal, IMU/odom as needed. |
| Dashboard | Browser HUD on host ↔ `rosbridge_suite` (WebSocket) in container | Avoids Wayland GUI passthrough for the primary operator view. |
| Gamepad | ROS `joy` node in container (`/dev/input` passthrough) | Canonical input path so commands are logged/testable. Browser Gamepad API is a fallback only. **[VALIDATE]** button indices (USB vs Bluetooth differ). |

### Host ↔ container boundary
```
┌──────────── Omarchy host ────────────┐      ┌──────────────── Ubuntu 24.04 container ────────────────┐
│ Browser: tactical HUD (:8080)  ◄─────┼─ ws ─┤ rosbridge_server (:9090)  static HUD server (:8080)    │
│ Xbox controller (/dev/input/js*) ────┼──────► joy_node → operator_input                             │
│ (optional) gz GUI via XWayland       │      │ gz sim -s (world) ◄─► PX4 SITL ×N ◄─► XRCE-DDS agent    │
│ GPU (/dev/dri or nvidia runtime) ────┼──────► ROS 2 Jazzy swarm nodes (§4)                          │
└──────────────────────────────────────┘      └─────────────────────────────────────────────────────────┘
```

---

## 3. World: fictional rubble district

| ID | Requirement |
|---|---|
| REQ-W-1 | Fixed, fictional, compact district (no real location, no real-world map import). Origin `(0,0)` = district center, ENU `map` frame. |
| REQ-W-2 | 2–3 damaged buildings, max structure height **≤ 25 m** (so leader at 30 m keeps ≥ 5 m clearance). |
| REQ-W-3 | Rubble fields, debris piles, partial walls, at least 4 named **landmarks** (e.g., water tower stub, crane, plaza fountain, collapsed bridge) for HUD orientation. |
| REQ-W-4 | Thermal sources with Gazebo temperature properties: warm POIs (observation candidates) and hot hazards (e.g., smouldering debris). **[VALIDATE]** thermal sensor setup in Harmonic. |
| REQ-W-5 | GPS zones defined in `config/gps_zones.yaml` (not in SDF), each: `id`, polygon, `kind ∈ {weak, denied, compromised}`, effect params. Zones are invisible to the swarm until detected (§8). |
| REQ-W-6 | Hard boundary: circle radius `R_bound` around origin plus district polygon. Default `R_bound = 120 m` **[tune after world built]**. |
| REQ-W-7 | Launch/recovery pad near (but not at) origin; doubles as the initial leader-safe seed (§7). |

---

## 4. Software architecture

### 4.1 ROS 2 packages (planned)
| Package | Lang | Responsibility |
|---|---|---|
| `swarm_interfaces` | msg/srv/action | All custom interfaces (§10). Frozen early; changes need a brief. |
| `swarm_bringup` | launch/py | Container entrypoints, multi-vehicle launch, params, scenario loader. |
| `swarm_world` | SDF/models | District world, models, landmarks, thermal sources, GPS zone config. |
| `swarm_px4_adapter` | py/cpp | Per-drone bridge to `px4_msgs`: arm/takeoff/land/hold/offboard setpoint stream; exposes `NavigateTo` action and `ManualVelocity` input. **No other node talks to PX4.** |
| `swarm_safety` | py/cpp | Single choke point that validates/clamps every setpoint: geofence, altitude bands, ceiling, clearance, separation, leader-safe envelope (§6). |
| `swarm_perception` | py/cpp | LiDAR + thermal processing → `ObservationReport`; GPS confidence estimator (§8). |
| `swarm_mapping` | cpp | Per-drone local 3D map → 2.5D layers; leader-side merge; frontier extraction; coverage/fog layer. |
| `swarm_comms` | cpp | Link emulator (range + LOS + loss + latency), heartbeats, leader relay, fault injection. |
| `swarm_agent` | py | Per-drone role runtime (leader/scout), link-loss state machine (§9), succession participant (§9.3). |
| `swarm_mission` | py | Leader mission brain: intent handling, envelope maintenance, frontier allocation, fan-out, structure-led scouting, re-observation tasks. Active only on the current leader. |
| `swarm_operator` | py | Gamepad mapping, mode arbitration (Auto/Manual), operator command validation, observation actions. |
| `swarm_dashboard` | TS (web) | Tactical top-down HUD served statically; talks via rosbridge. |
| `swarm_tests` | py | `launch_testing` scenarios, metrics, fault-injection scripts. |

### 4.2 Per-drone vs. leader-only nodes
```
per drone (uav_N):  px4_adapter → safety_gate → (agent) ; perception ; local_mapper ; comms endpoint
leader only:        mission_brain ; map_merger ; envelope_manager ; relay
global (sim):       comms_emulator ; gps_zone_injector ; rosbridge ; operator_input ; scenario_runner
```
The leader role is a **runtime role**, not a separate binary: every drone runs the same stack; `swarm_mission` nodes on non-leaders stay inactive (lifecycle `inactive`) and hold a replicated mission snapshot for succession.

### 4.3 Naming
- Namespaces: `/uav_1` … `/uav_12`. PX4 instance `i` ↔ `/uav_{i+1}`. Initial: `uav_1` leader, `uav_2`, `uav_3` scouts.
- Swarm-level topics under `/swarm/*`; operator under `/operator/*`; sim-only control under `/sim/*` (never consumed by drone logic except the emulators).
- Frames: `map` (ENU, origin district center), `uav_N/odom`, `uav_N/base_link`. PX4 NED↔ENU conversion lives **only** in `swarm_px4_adapter`.
- Use `use_sim_time: true` everywhere.

---

## 5. Swarm composition and roles

| ID | Requirement |
|---|---|
| REQ-S-1 | Initial swarm: **3 drones** — 1 leader + 2 scouts. |
| REQ-S-2 | Design must scale to **12 drones** without interface changes (IDs, namespaces, message arrays sized dynamically). |
| REQ-S-3 | **Leader** = mission brain + communications relay between scouts and operator. Holds high, observes broadly, moves only within the leader-safe envelope. |
| REQ-S-4 | **Scouts** fly low, carry LiDAR + thermal, explore frontiers, verify envelope cells, perform structure-led scouting and re-observation tasks. |
| REQ-S-5 | Same airframe model for all (PX4 `x500`-class with added sensors) **[VALIDATE model name]**; role does not change hardware. |

---

## 6. Safety constraints (enforced in `swarm_safety`)

| ID | Constraint | Default |
|---|---|---|
| REQ-SAF-1 | Leader altitude band (AGL) | **30–40 m** |
| REQ-SAF-2 | Scout altitude band (AGL) | **10–20 m** |
| REQ-SAF-3 | Absolute ceiling (above district datum) | **50 m**, never exceeded by any drone in any mode |
| REQ-SAF-4 | Minimum clearance to any mapped obstacle (3D) | **5 m** |
| REQ-SAF-5 | Horizontal geofence | inside `R_bound` and district polygon |
| REQ-SAF-6 | Inter-drone separation | ≥ 8 m 3D **[tunable]** |
| REQ-SAF-7 | Leader horizontal motion | only within current leader-safe envelope (§7), with ≥ 5 m margin to envelope edge |
| REQ-SAF-8 | Unknown space | treated as occupied for clearance checks |
| REQ-SAF-9 | Every setpoint from autonomy **or** manual input passes the safety gate; rejected/clamped commands are logged with reason and surfaced on HUD |
| REQ-SAF-10 | Safety gate failure/timeout ⇒ drone holds position (PX4 hold), never "last command continues" |

AGL definition: height above the mapped ground/rubble surface directly below the drone (downward LiDAR ray + 2.5D map). Ceiling uses the fixed district datum. Altitude-band transitions (e.g., scout promoted to leader) are vertical-only moves performed inside a verified column (§9.3).

---

## 7. Leader-safe envelope

The set of airspace the leader may occupy. Represented as a 2D grid (cell size default 2 m) with the leader band (30–40 m) as its vertical extent.

| ID | Requirement |
|---|---|
| REQ-ENV-1 | A cell becomes **leader-safe** only with **both**: (a) a **scout pass** — LiDAR free-space evidence over the column up to 40 m + clearance, and a thermal sweep with no unresolved hot hazard within clearance; and (b) a **distant leader observation** — the leader's own sensors observed the cell volume from outside it, consistent with (a). |
| REQ-ENV-2 | Evidence has a freshness TTL (default 300 s **[tunable]**); expired cells drop to `stale` and need re-verification before the leader enters. |
| REQ-ENV-3 | Envelope = connected component of leader-safe cells containing the leader's current cell. Seeded at startup by the verified launch-pad column (REQ-W-7). |
| REQ-ENV-4 | Mission brain plans scout verification passes ahead of desired leader moves ("verify-then-advance"). |
| REQ-ENV-5 | Envelope state (safe / pending-scout / pending-leader / stale / unsafe) is published and rendered on the HUD. |

---

## 8. Perception, mapping, exploration

### 8.1 Mapping
| ID | Requirement |
|---|---|
| REQ-MAP-1 | Each drone builds a local 3D occupancy map from LiDAR (OctoMap or voxel grid **[VALIDATE Jazzy package availability]**) and exports 2.5D layers: occupancy, height, explored mask. |
| REQ-MAP-2 | Scouts send incremental map updates to the leader (via comms emulator); the leader merges into the **shared map** (versioned) and rebroadcasts compressed deltas. |
| REQ-MAP-3 | During link loss a drone keeps mapping locally and syncs the backlog on reconnect (§9). |
| REQ-MAP-4 | Map cells observed while GPS confidence < threshold are tagged `low_confidence_pose` and down-weighted in merge. |

### 8.2 Exploration (leader mission brain)
| ID | Requirement |
|---|---|
| REQ-EXP-1 | **Center-origin, bounded-radius, greedy frontier** exploration: frontiers = known-free cells adjacent to unknown, restricted to `r ≤ R_explore` from origin. |
| REQ-EXP-2 | Greedy assignment each replan tick: for each idle scout pick max `score = gain − α·travel_dist − β·r_from_center − γ·overlap_with_other_claims`, so coverage grows outward from the center. Claims are exclusive. |
| REQ-EXP-3 | **Adaptive fan-out**: number of concurrently dispatched scouts and their angular spread adapt to link quality to the leader (keep scouts within relay range), frontier distribution, GPS confidence (avoid sending scouts deep into degraded zones), and battery. |
| REQ-EXP-4 | **Structure-led scouting**: when a structure is detected, the brain may assign a perimeter/facade pass at ≥ 5 m clearance before continuing frontier work. |
| REQ-EXP-5 | **Autonomous intent** (operator-set, §11.3): `explore_radius_m`, `mode ∈ {frontier, structure_led, hold}`, optional priority structures/landmarks. The brain never exceeds `R_explore` or `R_bound`. |
| REQ-EXP-6 | Exploration completes when no reachable frontier remains within `R_explore`; swarm converges to leader-safe holding pattern and reports coverage %. |

### 8.3 Observation reports (perception alerts)
| ID | Requirement |
|---|---|
| REQ-OBS-1 | Thermal anomalies, hot hazards, structures, and landmarks produce `ObservationReport` with id, kind, position + covariance, confidence, source drones, first/last seen, status. |
| REQ-OBS-2 | Status lifecycle: `NEW → MARKED | DISMISSED | REOBSERVE_REQUESTED → REOBSERVED → (MARKED | DISMISSED)`. |
| REQ-OBS-3 | Operator actions are exactly: **mark**, **dismiss**, **request re-observation**. Re-observation becomes a scout task with clearance constraints. |
| REQ-OBS-4 | Reports are de-duplicated by spatial gating (default 3 m) and merged across drones at the leader. |

### 8.4 GPS confidence monitoring
| ID | Requirement |
|---|---|
| REQ-GPS-1 | Simulated zones (REQ-W-5): **weak** (added noise / reduced satellites), **denied** (no fix), **compromised** (simulated offset/drift injected into the measurement stream). Injection mechanism **[VALIDATE]** (PX4 SITL failure injection / sensor noise params / adapter-side perturbation). |
| REQ-GPS-2 | Each drone computes `gps_confidence ∈ [0,1]` and state `NOMINAL | DEGRADED | DENIED | SUSPECT` from fix quality, consistency with LiDAR/IMU odometry, and inter-drone relative-position checks. |
| REQ-GPS-3 | On DEGRADED/SUSPECT/DENIED: reduce speed, prefer LiDAR-odometry/leader-relative localization, tag map data (REQ-MAP-4), inform mission brain (REQ-EXP-3), render detected zone extent on HUD. |
| REQ-GPS-4 | Compromised-zone handling is detection + fallback only (EXC-4). |

---

## 9. Communication model and recovery

### 9.1 Link emulation
All drones share one DDS domain, so links are emulated: drones publish outbound traffic on `/uav_N/comms/out`; `comms_emulator` forwards to recipients per a link model (range, LOS raycast against world geometry, loss %, latency). Fault injection via `/sim/comms/inject` (drop link, degrade, partition, kill leader radio). Topology: scouts ↔ leader ↔ operator (leader relays).

Link quality `q ∈ [0,1]` from heartbeat RX ratio over a window. Thresholds (defaults **[tunable]**): degraded `q < 0.6`, lost = no heartbeat for `T_lost = 3 s`.

### 9.2 Link-loss state machine (per scout; leader runs the mirrored side)

```
             q<0.6                 no HB ≥ T_lost
CONNECTED ─────────► DEGRADED ─────────────────────► L1_LOCAL_MAP_RECONNECT
    ▲   ◄────────────   │                                │  (0..T1, default 10 s)
    │      q≥0.7        └──────── no HB ≥ T_lost ────────┤
    │                                                     ▼ T1 elapsed
    │  reconnect (L1/L2): map sync, resume        L2_CONVERGE_RETREAT
    ├◄────────────────────────────────────────────    │  (T1..T2, default 30 s)
    │                                                  ▼ T2 elapsed
    │                                          L3_AUTONOMOUS_RETURN
    │                                                  │ reaches recovery point or reconnects
    │                                                  ▼
    └──────── operator RELEASE ─────────────── RECOVERY_ESCORT_HOLD
```

| State | Scout behaviour | Leader behaviour (toward that scout / swarm) |
|---|---|---|
| L1 Local map & reconnect | Stop task progress, keep mapping locally, hover or back-track ≤ 10 m along known-free path toward last good-link point, attempt reconnect. | Mark scout `link_lost`, freeze its claims, keep relay listening. |
| L2 Converge / retreat | Retreat toward leader's last known position along known-free path at scout altitude band. | **Converge to leader-safe envelope** center (or most central verified cell), stop advancing, maximize relay coverage. |
| L3 Autonomous return | Return to recovery point (launch pad) via known-free path, respecting all safety constraints; land or hold per config. | Release scout's claims; redistribute frontiers; continue with remaining scouts. |
| Recovery escort hold | On reconnect after L3: hold at recovery point (or be escorted by leader/healthy scout overwatch within envelope); **no new tasks until operator releases**. | HUD shows `AWAITING RELEASE`; release is an explicit operator command. |

Rules: any reconnect during L1/L2 → CONNECTED with backlog map sync. Leader↔operator loss: leader converges to envelope center, swarm continues current intent within already-verified space only, no envelope expansion until operator link restored **[default; confirm]**. All timers are params.

### 9.3 Leader succession
| ID | Requirement |
|---|---|
| REQ-SUC-1 | Leader loss = no leader heartbeat for `T_leader = 5 s` on all reachable scouts, or leader self-reports critical health. |
| REQ-SUC-2 | Successor = **closest healthy scout** to leader's last known position. Tie-break: higher health score, then lower ID. Each scout computes this deterministically from the last gossiped swarm state. |
| REQ-SUC-3 | Election uses a monotonically increasing `term`; claims carry term; higher term wins; a returning old leader rejoins as scout (no split brain). |
| REQ-SUC-4 | Leader replicates a mission snapshot (intent, shared-map version, envelope, claims, observation list) to all scouts every 5 s; successor resumes from it. |
| REQ-SUC-5 | Successor climbs to leader band only through a verified leader-safe column; if not in one, first moves via known-free path to the nearest one. |
| REQ-SUC-6 | Control mode after succession resets to **AUTO**; if the previous mode was MANUAL the new leader holds position and HUD prompts the operator **[default; confirm]**. |
| REQ-SUC-7 | With one drone remaining, it acts as leader with no scouts: holds within envelope, no envelope expansion. |

---

## 10. Interfaces (`swarm_interfaces`, draft)

| Interface | Kind | Key fields |
|---|---|---|
| `DroneStatus` | msg | id, role, term, pose, alt_agl, battery, gps_confidence, gps_state, link_quality, link_state, autonomy_state, control_mode, health |
| `SwarmState` | msg | stamp, leader_id, term, `DroneStatus[]` |
| `Heartbeat` | msg | id, role, term, seq, stamp |
| `MissionIntent` | msg | explore_radius_m, mode, priority_structure_ids[], issued_by, seq |
| `TaskAssignment` | msg | task_id, drone_id, type (FRONTIER, STRUCTURE_PERIMETER, ENVELOPE_VERIFY, REOBSERVE, HOLD, RETREAT, RETURN, ESCORT_HOLD), goal, constraints, term |
| `LeaderSafeEnvelope` | msg | version, grid meta, cell states[], polygon |
| `MapDelta` | msg | source_id, base_version, layer, compressed cells |
| `ObservationReport` | msg | id, kind (THERMAL_ANOMALY, HOT_HAZARD, STRUCTURE, LANDMARK), position, covariance, confidence, sources[], status, timestamps |
| `ObservationAction` | srv | observation_id, action ∈ {MARK, DISMISS, REQUEST_REOBSERVE}, note → accepted, reason |
| `GpsConfidence` | msg | drone_id, value, state, residual_m, zone_hint |
| `LinkQuality` | msg | a, b, q, latency_ms, state |
| `OperatorCommand` | msg | seq, type (TOGGLE_MODE, MANUAL_VELOCITY, HOLD, RELEASE_DRONE, SET_INTENT), payload |
| `NavigateTo` | action | goal pose, max speed, tolerance → feedback distance/state; result reason |
| `SafetyEvent` | msg | drone_id, rule_id (REQ-SAF-*), action (REJECT/CLAMP/HOLD), detail |

---

## 11. Operator interface

### 11.1 Dashboard (tactical top-down HUD)
| ID | Requirement |
|---|---|
| REQ-HUD-1 | Full-screen top-down tactical map, north-up default (heading-up optional), compass/heading strip along the top, own-leader chevron, drone icons by role. Style reference: dark background, outlined structures, high-contrast markers (see `docs/assets/hud-style-reference.png`) — **original look, not a copy of any game UI**. |
| REQ-HUD-2 | Initially shows only a **coarse boundary** (R_bound circle, district outline, R_explore ring). |
| REQ-HUD-3 | **Progressive fog-of-war**: unrevealed area dark; revealed from the shared map explored mask; structures drawn as outlines as mapped; **landmarks** labelled once observed. |
| REQ-HUD-4 | Overlays (toggleable): leader-safe envelope states, frontiers + scout claims, scout paths, detected GPS zones with confidence, link lines with quality, observation markers by status. |
| REQ-HUD-5 | Per-drone cards: role, alt AGL, battery, GPS state, link state, link-loss SM state, current task. |
| REQ-HUD-6 | Mode indicator AUTO/MANUAL with 3 s hold-progress ring for the bumper chord; deadman indicator in MANUAL. |
| REQ-HUD-7 | Observation panel: select → mark / dismiss / request re-observation (mouse and gamepad). |
| REQ-HUD-8 | Intent panel: set explore radius, mode (frontier / structure-led / hold), priority structures. |
| REQ-HUD-9 | Event log + safety events (REQ-SAF-9) + `AWAITING RELEASE` prompts with release buttons. |
| REQ-HUD-10 | Dashboard is read-mostly; every command goes through `swarm_operator` validation, never directly to drones. |

### 11.2 Xbox controller mapping
| ID | Requirement |
|---|---|
| REQ-PAD-1 | **LB + RB held together for 3 s** toggles leader control **Auto ↔ Manual**. Releasing either before 3 s cancels. Both must be released before another toggle can arm. |
| REQ-PAD-2 | In MANUAL, leader moves **only while LB is held** (deadman). Releasing LB ⇒ immediate hold position. |
| REQ-PAD-3 | While RB is also held (chord in progress), movement input is suppressed. |
| REQ-PAD-4 | Proposed axes (confirm): left stick = horizontal velocity (heading-relative), right stick X = yaw rate, right stick Y = climb rate. All clamped by safety gate (leader band, ceiling, clearance, envelope). Pushing past envelope edge ⇒ velocity projected to zero + HUD warning. |
| REQ-PAD-5 | Proposed buttons (confirm): D-pad cycles observation selection; A = mark, B = dismiss, X = request re-observation, Y = acknowledge/release prompt (with confirm hold). |
| REQ-PAD-6 | Controller disconnect or `joy` staleness > 0.5 s ⇒ treated as LB released (hold) + HUD alert. |
| REQ-PAD-7 | Manual control applies to the **leader only**; scouts continue autonomous work in MANUAL leader mode, constrained by the (now operator-positioned) relay range. |

### 11.3 Autonomous intent
Operator-set via HUD (or future gamepad shortcut): `explore_radius_m` (≤ R_bound − margin), `mode` (frontier / structure-led / hold), priority structures/landmarks. Intents are sequenced (`seq`) and acknowledged by the leader; the HUD shows pending vs. active intent.

---

## 12. Scaling to 12 drones (design constraints now, implementation later)
- No hard-coded drone counts; all lists dynamic; namespaces generated.
- Map deltas compressed and rate-limited; leader merge must handle 11 producers at ≥ 1 Hz.
- Optional hierarchical fan-out (scout squads) is a later decision; current interfaces must not preclude it.
- Performance budget: RTF ≥ 0.5 with 12 drones on the reference host **[VALIDATE hardware]**; sensor rates are params to trade fidelity for RTF.

## 13. Non-functional requirements
| ID | Requirement |
|---|---|
| NFR-1 | One-command bringup: `scripts/sim up --drones 3 --scenario <name>` (headless default). |
| NFR-2 | Deterministic-enough scenarios: seeded noise, scripted fault injections, recorded rosbags. |
| NFR-3 | Every package has unit tests runnable without Gazebo; integration via `launch_testing` headless. |
| NFR-4 | Metrics emitted per run: coverage %, time-to-coverage, safety violations (must be 0), envelope violations (0), ceiling violations (0), min clearance observed, link-loss recoveries, succession time. |
| NFR-5 | All tunables in YAML under `swarm_bringup/config/`; defaults documented in this file. |
