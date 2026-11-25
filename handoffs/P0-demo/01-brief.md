# H1 Task Brief — P0 demo + polish (the deliverable)

- **From:** Opus (orchestrator, owner away) → **To:** Claude Sonnet 5.5, effort medium
- **Branch:** `wp/p0-demo` (worktree) · **Base:** `047aefb` (master)
- **Revision:** r0 · **Context:** final step of the P0 prototype (docs/05-prototype-plan.md). Everything is merged (autonomous patrol + manual takeover + live HUD). This produces the watchable deliverable + two usability/safety fixes so the owner can run and fly it on return.

## Goal
Deliver: (1) a **recorded demo** the owner can watch — autonomous coordinated patrol → manual leader takeover → back to autonomous — captured from the live HUD; (2) **browser keyboard flying controls** so the owner can take over manually with no gamepad; (3) **localhost port binding** so the sim isn't network-exposed; (4) a short **RUN-ME** note.

## Tasks
1. **Browser flying controls (D-P0-3)** in `src/swarm_dashboard`: keyboard → `OperatorRequest` to `/operator/request` only (respect the existing publish guard). Mapping [ENG]: a mode-toggle control → TOGGLE_MODE; hold-to-move deadman (keydown active / keyup stop) with arrows or WASD → MANUAL_VELOCITY (heading-relative horizontal), Q/E → yaw rate, R/F → climb rate; a HOLD button and a HOLD-release control. On keyup / focus loss / no key, stop sending velocity (deadman → arbiter timeout → HOLD), matching REQ-PAD-4 intent. Unit-test the key→OperatorRequest mapping + deadman; the publish guard must still pass (only /operator/request leaves).
2. **Localhost binding** in `scripts/sim`: bind the web (8080) and rosbridge host ports to `127.0.0.1` (not 0.0.0.0). Keep it overridable by an explicit env for anyone who needs LAN access, defaulting to localhost. Note the single-vehicle path too if trivial.
3. **Demo scenario + recording** (`scripts/demo/p0_demo.sh` or similar, non-interactive): bring up the swarm + WP-P1 patrol (p0_demo.launch) + HUD + rosbridge; let the autonomous patrol run; then drive a **scripted** manual takeover via OperatorRequest (TOGGLE_MODE→MANUAL_LEADER, a short MANUAL_VELOCITY sequence that the gate clamps if it nears a limit, then TOGGLE_MODE→AUTONOMY); record the **live HUD** headlessly (Chromium screenshot sequence or screencast → assemble a GIF and/or MP4 with ffmpeg — verify ffmpeg availability, rule 7) into `handoffs/P0-demo/`; also save a position/event trace + a simple top-down plot as a backup visual. Keep it deterministic on the hardened harness.
4. **RUN-ME** (`handoffs/P0-demo/RUN-ME.md`): exactly how to launch the demo **interactively** so the owner can watch in a browser (localhost:8080) and take over the leader with the keyboard (and with a gamepad if /dev/input/js* is attached — note WP-10's mapper); what each HUD element means; and the P0 caveats (sim-only; no runtime obstacle check with require_map off so it flies open space; bands clamp the leader 30-40 m; deeper safety items still open per docs/05 + safety-closure-followups).

## Constraints
- Only the adapter talks to PX4 (rule 3); HUD publishes only /operator/request (keep the guard); no sim truth in autonomy/HUD (rule 3a); vocabulary (rule 2); frozen interfaces (rule 5).
- File scope: `src/swarm_dashboard/**`, `scripts/sim`, `scripts/demo/**`, `scripts/tests/` (a p0-demo smoke check), `handoffs/P0-demo/**`. Avoid changing autonomy/safety/adapter logic; if the scenario needs a tweak there, flag it instead.

## Acceptance criteria
1. AC1: browser keyboard controls — unit tests for key→OperatorRequest mapping + deadman; publish guard still passes (only /operator/request).
2. AC2: ports bound to 127.0.0.1 by default (show `ss -ltnp`/`docker ps` evidence: no 0.0.0.0 for 8080/rosbridge); override env works.
3. AC3: the demo scenario runs end-to-end non-interactively and produces a HUD recording (GIF/MP4) + a trace plot in handoffs/P0-demo/ showing: 3 vehicles patrolling in MISSION, the mode flipping to MANUAL LEADER and the leader moving under the scripted input while scouts continue, any gate clamp shown, then back to AUTONOMY.
4. AC4: RUN-ME.md present with the interactive launch + takeover steps and the caveats.

## Test command skeleton
```bash
scripts/sim build   # if needed
scripts/tests/wp-p0demo.sh   # non-interactive; exits non-zero on any AC failure; writes handoffs/P0-demo/logs/ + the recording
```

## Exclusions
EXC-1..4. REQ-TERM-1 vocabulary. Simulation only; never claim real-world validation.

## Deliverables
Code + the recording + RUN-ME + `handoffs/P0-demo/02-impl-report.md`. Commit on the branch; do not merge.
