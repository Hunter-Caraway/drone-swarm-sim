# H1 Task Brief — WP-04 Multi-vehicle SITL, identity, PX4 adapter

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/04-adapter` (worktree) · **Base:** `e3e9c76` (master)
- **Revision:** r0

## Goal
Spawn N PX4 SITL vehicles (default 3) in the WP-03 world from a single `vehicles.yaml` manifest, each under an explicit `/uav_N` namespace, and implement `swarm_px4_adapter` — the ONLY node that talks to PX4. The adapter takes setpoints on a ROS topic and performs arm / takeoff / land / hold with directed addressing and acks, does NED↔ENU conversion and timestamping, maintains Offboard proof-of-life, and leaves PX4 native failsafes active beneath it. This is the safety choke point's bottom link; WP-05 feeds it, but for this WP a direct test publisher stands in for the gate.

## Requirements
- **REQ-ID-1** `config/vehicles.yaml` lists per vehicle: logical ID, PX4 instance, MAV system ID, DDS client key, ROS namespace, Gazebo model name, sensor/TF frame names, spawn pose, comms endpoints.
- **REQ-ID-2** every vehicle gets an explicit `/uav_N` namespace, including PX4 instance 0.
- **REQ-ID-3** identity / role / authority term are independent fields; role never changes identity or topics.
- **REQ-ID-4** directed-command addressing tested on 3 vehicles before any autonomous motion (this WP is that gate).
- **REQ-SAF-11** PX4 native Offboard-loss and position-loss failsafes configured and left active; observable and tested. (Use the defaults recorded by WP-01; do not retune.)
- **REQ-TRUTH-1 (rule 3a)** the adapter and bringup must NOT read Gazebo truth / `/sim/*` / truth YAMLs for control.
- **Hard limits** still apply downstream (ceiling 50 m, clearance 5 m) but the gate is WP-05; the adapter must not fly setpoints that bypass the (future) gate — accept setpoints only on the gated input topic.

## File scope
- Create/modify: `src/swarm_bringup/**` (package: manifest loader, multi-vehicle launch, spawning, bridge wiring, sim clock), `src/swarm_px4_adapter/**` (adapter node, NED↔ENU, acks, proof-of-life), `config/vehicles.yaml`, `scripts/tests/wp-04.sh`, the `WP-04` entry in `scripts/test_wp.sh`, `handoffs/WP-04/**`. You may add a multi-vehicle launch path to `scripts/sim` but must not break the WP-01 single-vehicle bringup.
- Read-only: everything else. `src/swarm_interfaces/` is FROZEN — consume only, never edit.

## Interfaces consumed / produced
- Produce per-vehicle `swarm_interfaces/DroneStatus` on `/uav_N/status` (pose, alt_agl from estimator not truth, control_mode, health) and command acks.
- Consume setpoints on a single gated input topic per vehicle (the future `safety_gate` output); for this WP drive it with a test publisher.
- Talk to PX4 via `px4_msgs` (external, pinned by WP-01) over the XRCE agent. Only the adapter touches PX4.

## Acceptance criteria (verbatim from docs/02-execution-plan.md, WP-04)
1. AC1 3 vehicles spawn from manifest; **directed command to uav_2 affects only uav_2** (and same for each); telemetry isolated (REQ-ID-1..4).
2. AC2 takeoff to preferred bands.
3. AC3 position setpoint reached in open air within tolerance.
4. AC4 killing the companion setpoint stream triggers the **PX4 native** Offboard-loss failsafe, observable in logs (REQ-SAF-11).
5. AC5 frames: NED↔ENU round-trip unit tests.

## Test command skeleton (make real in scripts/test_wp.sh WP-04)
```bash
scripts/sim build
scripts/test_wp.sh WP-04   # non-interactive; exits non-zero on any AC failure; writes handoffs/WP-04/logs/ + results.json
```

## Exclusions (mandatory)
EXC-1..4 (no payload, no targeting/engagement, no real hardware, no real GNSS/radio attack). REQ-TERM-1 vocabulary: marked / dismissed / re-observation requested.

## Deliverables
Code + tests + `handoffs/WP-04/02-impl-report.md` (docs/templates/02-impl-report.md) with exact test commands. Commit on the branch; do not merge.
