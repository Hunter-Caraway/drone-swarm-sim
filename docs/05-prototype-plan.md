# P0 Prototype plan — autonomous flight + manual takeover (owner away 2026-11-25 → ~few days)

**Owner directive (2026-11-25):** owner is away and cannot approve. Coordinator (Opus) takes over all decisions, resolving design choices by research + documented best-recommendation, and drives to a runnable prototype: **see drones fly autonomously AND take over the leader manually.**

## P0 scope (coordinator decision — deliberately minimal but demonstrable)
A sim demo in the WP-03 rubble-district world where:
1. **Autonomous:** leader + 2 scouts take off and fly a **coordinated patrol/orbit pattern in open space** within the geofence (R_bound + district polygon) and preferred altitude bands, driven by a **prototype mission + waypoint planner** through the full safety chain (planner→command_arbiter→safety_gate→swarm_px4_adapter→PX4). Labeled PROTOTYPE; sim-only.
2. **Manual takeover:** operator toggles **Manual Leader** and flies the leader by velocity commands; scouts stay autonomous; manual input is validated by the `swarm_operator` gateway and still passes arbiter+gate (cannot bypass ceiling/band/geofence). Input via Xbox gamepad if `/dev/input/js*` is present, else a **keyboard/browser fallback** through the HUD/gateway (so manual takeover is verifiable headless while the owner is away).
3. **Visible:** `swarm_dashboard` HUD fed **live** (rosbridge) showing per-vehicle positions/roles/mode/safety events; a **recorded run** (video/GIF/screenshots) the owner can watch.

### Explicitly OUT of P0 (deferred, tracked)
Sensors (WP-07), live mapping/occupancy (WP-11), real exploration/frontiers (FUEL/RACER-style), observations/perception, link-loss recovery, leader succession, LIO localization. The prototype autonomy is a patrol in known-open space, so it needs **no live map or sensors** and clearance is satisfied by construction (open volume, gate enforces limits).

## Coordinator design decisions for P0 (all [ENG], prototype-grade; revisit for production)
- **D-P0-1 Autonomy = patrol/orbit in open space,** not exploration. Rationale: delivers visible autonomous coordinated flight without the mapping/sensor stack; clearance trivially met in open space + enforced by the gate.
- **D-P0-2 Planner = waypoint/line-follow with the gate enforcing ceiling/band/geofence;** full D* Lite (ADR-11) deferred (no obstacle field in the patrol volume). 
- **D-P0-3 Manual input has a keyboard/browser fallback** via the gateway alongside the gamepad, so the manual path is testable without physical hardware. Gamepad (REQ-PAD) remains the primary when a controller is attached.
- **D-P0-4 Fly autonomously in the prototype with the WP-04b make-safe floor in place** (vehicle holds on gate loss). The deeper safety items (45 m stopping distance / speed cap, degraded-localization fallback, ADR-7 correction) stay OPEN and gate PRODUCTION integrated autonomous flight, not this labeled sim prototype. Risk accepted for P0 by the coordinator per the owner's directive; patrol stays in open space well clear of structures.

- **D-P0-5 Manual velocity via a `velocity_shaper`** (velocity Setpoint → short-lead position Setpoint on `cmd/manual_leader`) `[ENG]`, because the gate/adapter handle `TYPE_POSITION` only. The gate still clamps the resulting position (ceiling/geofence verified). Follow-up [OPEN]: native `TYPE_VELOCITY` through gate+adapter for production (proper velocity limiting; current manual speed ~20% low, shaper clamps nothing).
- **D-P0-6 REQ-SAF-7 (leader-admissible space) enforcement OFF for the P0 demo** (`enforce_leader_admissible:=false`) `[ENG]`, because `swarm_envelope` (publisher of the admissible volume) is out of P0 scope and the gate otherwise rejects all leader horizontal motion. Default stays ON in the launch; leader flies in open patrol space clear of structures. Follow-up [OPEN]: re-enable when swarm_envelope lands.
- **Manual-path [OPEN] follow-ups:** OperatorRequest has no timestamp/sender field, so the deadman uses arrival time (a silent sender gets HOLD in ~0.5 s, slower than REQ-PAD-4's 100 ms response budget; queued requests look fresh) — production needs a timestamped operator heartbeat; OperatorAck confirms forwarded-not-applied (mode divergence possible on restart); gateway + supervisor share the hold topic (future conflict).

## WP sequence to P0
1. **WP-23** SITL harness hardening (deterministic multi-vehicle runs) — in progress → merge.
2. **WP-04b** adapter make-safe floor (watchdog + COM_OBL_RC_ACT=5) — re-run on WP-23 → test → review → merge.
3. **WP-10a** `swarm_operator` command gateway (typed OperatorRequest validation + input mapping + mode toggle), with keyboard/browser fallback input.
4. **WP-10** Manual Leader path end-to-end (gateway → arbiter MANUAL_LEADER → gate → adapter); scouts stay AUTO; manual respects the gate.
5. **WP-P1** prototype autonomy: `swarm_agent` supervisor (phase mgmt; fixes the F2 stuck-in-TAKEOFF so bands apply) + prototype mission/planner emitting patrol waypoints via the chain.
6. **WP-06-live** HUD on live rosbridge data (+ the runtime topic guard the WP-06 review asked for).
7. **P0 integration + recording:** a demo scenario script that launches the swarm, runs the autonomous patrol, performs a scripted (and gamepad, if present) manual takeover of the leader, and records the HUD; plus a short RUN-ME note.

## Governance while owner is away
- Each WP keeps impl (Sonnet 5.5) → test (Sonnet) → review (Opus 4.8 high) → coordinator decides/merges. Coordinator owns ACCEPT/REVISE and all design choices (researched, documented here or in ADRs/decision records).
- Hard rules (safety choke point, no-sim-truth, vocabulary, frozen interfaces via amendment) remain in force. Nothing claims real-world validation; all results are simulation.
- Sub-agents run full-access (no approval prompts). Usage limits (5-hour window) pause work; a recurring resume keeps the pipeline advancing across resets.
- A running progress log is kept in `handoffs/P0-progress.md`.
