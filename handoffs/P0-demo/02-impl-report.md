# H2 Implementation report: P0 demo + polish

- **From:** Claude Sonnet 5.5 · **Branch:** `t3/p0-demo-controls-recording` · **Base:** `32c4798` · not merged
- **Result:** AC1-AC4 PASS on the second full run of the test script. Simulation only; nothing here is flight validation.

## Commands
```bash
scripts/tests/wp-p0demo.sh              # AC1-AC4, about 7 min; logs -> handoffs/P0-demo/logs/
scripts/demo/p0_demo.sh                 # record only (swarm, patrol, HUD, scripted takeover, recording, trace, plot)
scripts/demo/p0_demo.sh interactive     # leave running for a human; scripts/demo/p0_demo.sh down
```

## Artifacts (`handoffs/P0-demo/`)
`p0_demo.mp4` (1200 px, 38.7 s, 3x) · `p0_demo.gif` · `stills/1..4_*.png` · `p0_trace.png` · `p0_trace.csv` · `p0_events.json` ·
`p0_summary.json` · `RUN-ME.md` · `logs/`. **ffmpeg was available** (host n9.0.2, libx264 and gif encoders). The no-ffmpeg
fallback (screenshot sequence + plot) is implemented but was not exercised. Recording and trace are from run 2; `p0_trace.png`
was re-rendered from the same trace afterwards to move two labels.

## What changed
| Path | Change |
|---|---|
| `src/swarm_dashboard/src/keyboard.ts`, `controls.ts` | key mapping + deadman (pure), DOM wiring; M / H / Space / G, WASD / arrows, Q E, R F; three buttons |
| `src/swarm_dashboard/src/gateway.ts` | `stream()` for repeated requests (nothing pends), bounded history |
| `main.ts`, `public/index.html`, `panels.ts`, `README.md`, `build.mjs` | controls panel, docs, test bundle |
| `tests/unit_controls.ts`, `tests/lint_publish.mjs` | 56 checks; vocabulary lint now covers README. The guard (`rosbridge.ts`) is unchanged |
| `scripts/sim` | both host ports publish on `${SIM_BIND_ADDR:-127.0.0.1}` (swarm and single-vehicle) |
| `src/swarm_dashboard/scripts/hud_up.sh` | health check and URL follow the bind address |
| `scripts/demo/` | `p0_demo.sh`, `p0_record.mjs`, `p0_trace.py`, `p0_eval.py`, `p0_plot.py` |
| `scripts/tests/wp-p0demo.sh` | test script |

## Design choices [ENG]
- Speeds 2 m/s, 1 m/s climb, 0.5 rad/s yaw; 20 Hz while held; 400 ms quiet after M / H / G before a new press (gateway rearm 0.25 s).
- Release sends nothing (no HOLD request): the arbiter's 0.5 s timeout holds.
- "Release HOLD" uses frozen request types only: MANUAL LEADER = one zero-velocity fresh press; AUTONOMY = toggle twice (the
  supervisor then replans its rejoin from the current position); mode unknown = nothing sent.
- The scripted operator presses real keys in headless Chromium (CDP), so the takeover exercises the browser controls end to end;
  the demo script itself creates no ROS publisher. A caption bar injected by the script labels each phase.

## Evidence per AC (run 2, `logs/run2_runner.log`)
| AC | Result | Evidence |
|---|---|---|
| AC1 | PASS | `ac1_unit_controls.log` 56, `ac1_unit_live.log` 81, `ac1_unit.log` 17 checks; publish lint + 3 injected violations caught; offline frame rate >= 30; live: `record.log` shows 630 non-subscribe frames, all on `/operator/request` (types 0: 2, 1: 626, 2: 1) |
| AC2 | PASS | `ac2_bind.log`: `docker ps` / `ss -ltnp` show `127.0.0.1:8080` and `:9091` (swarm and single), `SIM_BIND_ADDR=127.0.0.2` moves both; `ports.log` (HUD up): localhost 200, LAN address refused. 9091 because host 9090 is in use |
| AC3 | PASS | `record.log` 17 live checks; `eval.log`: all MISSION; leader 22.8 m while MANUAL_LEADER active; scouts 111 / 116 m during the 51.8 s manual window; no rejected requests; release to HOLD 0.51-0.53 s; 4 `REQ-SAF-1` CLAMP events, leader max 39.95 m; back in AUTONOMY, 44 m in the last 20 s. Evaluation-only clearance >= 7.99 m (`eval_clearance_trace.log`); battery stalls 0; no Fast DDS shm files |
| AC4 | PASS | `ac4_runme.log`; `ac4_interactive.log`: the documented interactive command serves the HUD with a live graph, `down` removes it |

## Run history
1. Demo run by hand (before the test script existed): all live and trace checks passed.
2. Test run 1 (`run1_runner.log`): **FAIL** on AC3_DEMO / AC3_TRACE (one cause). `deadman_alternates_HOLD_and_MANUAL` counted the
   arbiter's switch back to AUTONOMY (t=174.1) inside the manual window, whose end came from the ~5 Hz status (t=174.2).
   Evaluator bug, fixed by ending that window 0.5 s early; run-1 data then passes (`run1_eval.log` holds the original failure).
3. Test run 2: all PASS. Afterwards, with no rerun: two plot labels moved; a redundant vocabulary scan removed from the test's
   lint block (it listed `node_modules` hits in the log; `lint_repo.log` trimmed to its four checked lines); the LAN address
   redacted in `ports.log` and in the script that writes it.

## Observations and open items
- Gate events outside the manual window: `REQ-SAF-12 HOLD_FAILED` ("no valid pose") from the gates at patrol-stack start, before
  the first pose (`p0_demo_launch.log`), and `REQ-SAF-10 HOLD` while vehicles await takeoff and the patrol. Leader HOLDs during
  manual flight are the deadman. No autonomy / safety / adapter code was changed. Worth a look by the gate owner [OPEN].
- Gamepad untested (no `/dev/input/js*`). `scripts/sim --input` passes only `js*` nodes although its comment says `js* + event*`;
  SDL-based `game_controller_node` may need `event*` [OPEN, not changed: exposing event devices is a separate decision].
- rosbridge has no authentication. Loopback publishing limits exposure; Docker < 28.0.0 had a same-L2 caveat
  (<https://docs.docker.com/engine/network/port-publishing/>; host server 29.9.2). Containers on the same bridge can still connect.
- Keyboard deadman relies on the gateway's arrival-time check (no timestamp in `OperatorRequest`), as in D-P0 follow-ups.
- WP-06L's SITL script was not rerun; its unit tests and offline frame-rate test pass here, and the live HUD paths are covered by
  the demo run. Its stale/unknown and bridge allow-list live checks were not repeated.
- matplotlib in the sim image fails with the pip NumPy 2; `p0_plot.py` uses the distro packages. Image unchanged.
