# H1 Task Brief — WP-23 SITL test-harness hardening (infra)

- **From:** Opus (orchestrator) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/23-sitl-hardening` (worktree) · **Base:** `1a8eb05` (master)
- **Revision:** r0 · **Why:** multi-vehicle SITL is non-deterministic (WP-04b: only 2/6 runs fully green). Two infra causes, plus a PX4 sim quirk, destabilize every flight test. Fix them once in the shared bringup/test harness so all flight-test WPs inherit reliable runs.

## Goal
Make `scripts/test_wp.sh`-driven multi-vehicle SITL runs deterministic. Target: a flight-test smoke scenario passes ~5 consecutive runs with no infra flake.

## Problems to fix (root-cause, don't paper over)
1. **DDS node-discovery failures after node kills.** Leftover FastDDS shared-memory segments after AC4-style node kills cause "not ready"/discovery failures, sometimes even without a kill. Fix options (verify in-container, rule 7): configure FastDDS **UDP-only transport** (disable SHM) for the ROS/test processes via a FastDDS profile XML + `FASTRTPS_DEFAULT_PROFILES_FILE` (or `FASTDDS_*`/`RMW_FASTRTPS_*`), and/or clean `/dev/shm/fastrtps_*` reliably between scenarios. Keep the PX4↔XRCE agent link working (it uses UDP already).
2. **Node-discovery races.** Replace fixed `sleep`s in the test harness with robust wait-for-node / wait-for-topic / wait-for-subscription loops with timeouts and clear failure messages. Provide a small shared helper (e.g. `scripts/tests/lib_wait.sh` or a py module) the WP test scripts can reuse.
3. **PX4 simulated-battery stall.** The `battery_simulator` sometimes stops publishing `battery_status` while reporting running, so PX4 refuses to arm or trips a failsafe (seen with and without the param change; owner approved a logged detector). Add a **logged** detector: if `battery_status` goes stale > N s `[ENG]` while the instance is up, log it loudly and recover (restart the module via the PX4 console if possible, else restart that vehicle), and record occurrences in the run log. It must LOG the fault, never silently hide it.

## Constraints
- Infra/test-harness + bringup only. Do NOT change autonomy, safety, adapter flight logic, or `swarm_interfaces` (frozen). Do NOT change PX4 **failsafe** params; the SIM battery params + DDS transport config are infra.
- Rule 3a: nothing you add reads Gazebo truth for autonomy.
- Keep the existing single-vehicle (`--drones N`) and `--swarm` bringup paths working.

## File scope
- Create/modify: `src/swarm_bringup/**` (DDS profile wiring, battery-stall detector in the sim bringup), `scripts/sim`, `scripts/tests/**` (shared wait/cleanup helpers), `docker/**` (FastDDS profile file + env if baked into the image — note `scripts/sim build` needed), `handoffs/WP-23/**`.
- Read-only: everything else.

## Acceptance criteria
1. AC1: a documented multi-vehicle SITL smoke scenario (bring up 3 vehicles, arm→takeoff→land, kill one adapter, bring a fresh swarm) runs **5x consecutively green** with no discovery/battery flake; the script reports any detector-logged recoveries.
2. AC2: FastDDS transport for ROS/test processes is UDP-only (or SHM reliably cleaned); demonstrate no leftover `/dev/shm/fastrtps_*` causes a failure across the 5 runs.
3. AC3: the battery-stall detector logs and recovers at least in a forced/synthetic test, or document that it did not recur across the 5 runs and the detector is wired + logging.
4. AC4: existing WP-04 and WP-05 test scripts still pass using the shared helpers (run each once).

## Test command skeleton
```bash
scripts/sim build   # if docker/ changes
scripts/tests/<smoke>.sh   # 5x; non-interactive; writes handoffs/WP-23/logs/ + results.json
```

## Exclusions
EXC-1..4. REQ-TERM-1 vocabulary.

## Deliverables
Code + `handoffs/WP-23/02-impl-report.md` with exact commands, the 5x-run evidence, and the detector behaviour. Commit on the branch; do not merge.
