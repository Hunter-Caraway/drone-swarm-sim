# swarm_dashboard — operator HUD (WP-06 skeleton, WP-06L live data). Sim only.

Browser HUD. Only output: `OperatorRequest` → `/operator/request` (runtime guard in `src/rosbridge.ts`, static lint, and the
bridge's own allow-list). Live mode reads, per vehicle, `agent/status`, `safety/events`, `cmd/active_source`, plus `/operator/ack`.

## Watch a patrol (host, repo root; needs node, npm, docker image `drone-swarm-sim:dev`)
```bash
scripts/sim up --swarm                       # wait for "READY swarm vehicles=3" in `scripts/sim logs`
scripts/sim exec "cd /work/ws && colcon build --packages-select swarm_safety swarm_operator swarm_agent"
src/swarm_dashboard/scripts/hud_up.sh        # builds, starts rosbridge + web server, prints HUD_URL=...
scripts/sim exec "ros2 launch swarm_agent p0_demo.launch.py"     # autonomous patrol (keep running)
```
Open the printed `HUD_URL`. The page reads `config.json` (vehicle list from `config/vehicles.yaml`, host websocket port).

Manual takeover (second shell):
```bash
T="/operator/request swarm_interfaces/msg/OperatorRequest"
scripts/sim exec "ros2 topic pub -1 $T '{seq: 1, type: 0}'"                    # toggle AUTONOMY <-> MANUAL LEADER
scripts/sim exec "ros2 topic pub -r 10 $T '{seq: 2, type: 1, velocity: {x: 2.0}}'"   # moves while running
```
## Fly the leader from the browser (keyboard)
Click the page, press **M** (or "Toggle mode"), then hold a key. Keys use physical positions (`KeyboardEvent.code`).

| Key | Action [ENG speeds] |
|---|---|
| W / S or Up / Down | forward / back, 2 m/s, relative to the leader's heading |
| A / D or Left / Right | left / right, 2 m/s |
| Q / E | turn left / right, 0.5 rad/s |
| R / F | up / down, 1 m/s |
| M | toggle AUTONOMY <-> MANUAL LEADER |
| H or Space | HOLD (latched) |
| G | release HOLD (MANUAL LEADER: stays manual; AUTONOMY: resumes the patrol) |

Hold-to-move deadman: velocity requests are sent at 20 Hz only while a motion key is held. Key release, window focus loss, a
hidden tab or a lost bridge stop them; the command arbiter then times out (0.5 s) to HOLD. After M, H or G a key has to be
released and pressed again.

HOLD stays latched until G, a toggle, or a fresh manual press in MANUAL LEADER. Code: `src/keyboard.ts` (mapping, deadman),
`src/controls.ts` (wiring); unit tests `tests/unit_controls.ts`.

The sim publishes the web and rosbridge ports on 127.0.0.1 only (`SIM_BIND_ADDR` overrides).

## URL parameters
`?mode=mock` offline skeleton (also the default when no `config.json` is served) · `?ws=ws://host:port` · `?vehicles=uav_1,uav_2` ·
`?range=80` map half-width in metres · `?n=12` mock vehicle count · `?perf=4` frame-rate report.

## What "not reported" means
Energy, localization state, links, link-loss state, task and leader term have no publisher yet. The HUD says so instead of showing
the message defaults.

## Tests
`scripts/test_wp.sh WP-06L` (unit, lint, frame rate, 3-vehicle SITL + headless Chromium). See `handoffs/WP-06L/02-impl-report.md`.
