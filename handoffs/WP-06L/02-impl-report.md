# H2 Implementation Report — WP-06-live HUD on live data (brief r0)

- **Implementer:** Claude Sonnet 5.5 · **Branch:** `t3/wp-06l-live-hud` · **Base:** `f6cf84f` (the commit that carries this report is the deliverable; not merged)
- **Result:** `scripts/test_wp.sh WP-06L` run twice on the final code, exit 0 both times, 13/13 result lines PASS in each (`logs/run1_results.json`, `logs/run2_results.json`). One earlier full run on a previous revision also passed.
- **rosbridge port:** `9090` inside the container; **host `9091`** in these runs, because host `9090` was already in use (`scripts/sim` picks the next free port). Web page: host `8080` (`logs/hud_up.log`).
- Simulation only. Not real-world flight validation.

## Changes
| Path | Change |
|---|---|
| `src/swarm_dashboard/src/rosbridge.ts` (new) | rosbridge websocket client; the only socket owner; runtime publish guard; reconnect; probe helper for tests |
| `src/swarm_dashboard/src/live.ts` (new) | per-vehicle subscriptions, ROS → view model, trails, mode, event feed |
| `src/.../clock.ts`, `config.ts`, `mode.ts`, `events.ts` (new) | sim-clock estimate, runtime config, mode indicator, repeat folding |
| `src/.../main.ts`, `source.ts`, `render.ts`, `types.ts`, `gateway.ts`, `panels.ts`, `public/index.html`, `build.mjs` | live/mock selection, connection banner, mode box, event feed, "not reported" values, seq base for acks |
| `src/swarm_dashboard/scripts/hud_up.sh` (new) | host helper: build the HUD and start it in the running sim container; prints the URL |
| `src/swarm_bringup/launch/hud.launch.py` (new) | rosbridge (restricted) + static web server + `config.json` from the manifest. Not auto-included by `swarm_sim.launch.py` |
| `src/swarm_dashboard/tests/` | `unit_live.ts`, `live.mjs`, `live_operator.py` (new); `lint_publish.mjs`, `run.mjs` updated |
| `scripts/tests/wp-06l.sh` (new), `handoffs/WP-06L/` | runner, this report, logs, screenshots |

No change to `swarm_interfaces`, `swarm_safety`, `swarm_px4_adapter`, `swarm_operator`, `swarm_agent`, `swarm_world`, `config/`, `docker/`, `docs/` (`logs/lint_repo.log`).

## Design notes
- **Subscriptions** (per vehicle from the manifest): `agent/status` (≤ 10 Hz throttle; published at 5 Hz), `safety/events` (unthrottled), `cmd/active_source` (≤ 5 Hz); plus `/operator/ack`. The adapter's `status` is never subscribed. No `/clock`, `/sim/*` or truth topic.
- **Runtime guard (AC4):** `checkOutbound()` parses the exact string about to be written. Allowed: `subscribe`, `unsubscribe`, and `advertise` / `publish` on exactly `/operator/request` with the `OperatorRequest` type. Everything else (other topics, service and action ops) throws `PublishBlocked`, connected or not. Requests are never queued: with the bridge down a request fails at once and is not replayed.
- **Bridge allow-list (extra, beyond the brief):** `hud.launch.py` sets `topics_pub_glob` / `topics_sub_glob`, empties services / actions / params and starts no `rosapi` node. Parameters verified in the installed `ros-jazzy-rosbridge-server 2.7.1` (its `rosbridge_websocket_launch.xml` and `rosbridge_library/capabilities/{publish,advertise,subscribe}.py`) and exercised live.
- **Ages (REQ-HUD-6):** the HUD clock is the newest `publication_time` received plus wall time since it arrived. One dead feed ages against the live ones; if all stop, everything ages to UNKNOWN. A time more than 30 s behind the estimate resets it (sim restart).
- **Not reported:** the adapter leaves energy, localization, links and link-loss at message defaults, `authority_term` is 0 and no task feed exists. The cards say `not reported` / `n/a` instead of showing `0 %`, `NOMINAL` or `EXPLORE`. An energy value of exactly 0 is therefore also shown as not reported.
- **Mode:** requested = leader `agent/status.control_mode`; active = leader `cmd/active_source` (stale after 1.5 s without arrival → UNKNOWN).
- **Event feed:** same vehicle + rule + action within 3 s folds into one row with `×N`. Added after the first run: about 70 takeoff-time REQ-SAF-10 repeats filled the feed.
- **New values, all [ENG]** (tagged in code, not added to doc 01): `STALE_MEAS_AGE_S 1.5` / `UNKNOWN_AGE_S 5` (existing), `SOURCE_STALE_S 1.5`, `CLOCK_RESET_S 30`, `REPEAT_GAP_S 3`, `MAX_EVENTS 100`, `TRAIL_S 45`, status throttle 100 ms, source throttle 200 ms, reconnect 1 s, ack wait 2 s, map half-width 80 m, test thresholds in `live.mjs`.
- **Mock mode** stays: default when no `config.json` is served, or `?mode=mock`.

## Run it (repo root)
```bash
scripts/sim up --swarm                       # wait for "READY swarm vehicles=3" in `scripts/sim logs`
scripts/sim exec "cd /work/ws && colcon build --packages-select swarm_safety swarm_operator swarm_agent"
src/swarm_dashboard/scripts/hud_up.sh        # prints HUD_URL=http://localhost:8080/
scripts/sim exec "ros2 launch swarm_agent p0_demo.launch.py"
```
Takeover commands are in `src/swarm_dashboard/README.md`.

## Test instructions for the test runner
```bash
scripts/test_wp.sh WP-06L      # needs image drone-swarm-sim:dev, node >= 22, npm + network, Chromium; about 5 min
```
The runner uses its own container (`drone-swarm-sim-wp06l`) and removes `node_modules` / `dist` on exit. SITL order in `live.mjs`: AC1 → AC3 → AC4 → AC2 (destructive, last). `scripts/tests/wp-06.sh` was also run against the new code (log dir outside the repo): AC1–AC3 PASS. `scripts/check_vocabulary.sh`: OK.

## Per-AC evidence (final code, run 2; `logs/live.log`, `logs/live_evidence.json`)

### AC1 — live 3-vehicle patrol rendered: PASS
Screenshots `logs/ac1_live_t0.png`, `logs/ac1_live_t1.png` (12 s apart); DOM `logs/ac1_dom.html`; samples `logs/ac1_samples.json`.

| Vehicle | Role / phase | Position E,N,U at t0 → t1 (m) | Path in 12 s | Status updates | HUD vs ROS, same sequence number |
|---|---|---|---|---|---|
| uav_1 | LEADER / MISSION | −15.3, 11.1, 35.0 → −13.6, −13.3, 35.0 | 26.6 m | 4.97 Hz | 53 matches, worst 0.0005 m |
| uav_2 | SCOUT / MISSION | 24.1, −19.1, 11.0 → 32.0, −1.6, 15.0 | 22.9 m | 4.97 Hz | 53 matches, worst 0.0005 m |
| uav_3 | SCOUT / MISSION | −29.1, −15.5, 17.0 → −44.5, −1.3, 15.0 | 24.4 m | 4.97 Hz | 53 matches, worst 0.0005 m |

- Render rate 60.2 fps (bar 30). Headless Chromium, software rendering; rAF is capped near 60, so this shows the bar is met, not the headroom. Offline mode: 60.2 fps at 3 and 12 vehicles (`logs/mock_perf.log`).
- All samples fresh, in band; cards show phase, alt AGL, energy, loc, link, link-loss, task, term, source, health; no page errors.

### AC3 — takeover and safety event: PASS
Scripted `OperatorRequest`s from `live_operator.py` through the real gateway (TOGGLE_MODE, 10 sim-s of climb at 1.5 m/s, 193/193 accepted, TOGGLE_MODE).

| Step | Indicator (requested / active) | Screenshot |
|---|---|---|
| start | AUTONOMY / AUTONOMY | `ac3_1_autonomy.png` |
| toggle | MANUAL LEADER / HOLD | `ac3_2_manual_hold.png` |
| velocity stream | MANUAL LEADER / MANUAL LEADER | `ac3_3_manual_active_clamp.png` |
| toggle back | AUTONOMY / AUTONOMY | `ac3_4_autonomy_again.png` |

- Feed: `115.9s uav_1 REQ-SAF-1 CLAMP  z 40.07 m clamped into preferred band [30,40] m AGL`.
- The DOM mutation history (`mode_history_*` in `live.log`) records the whole sequence. Brief intermediate pairs (e.g. MANUAL LEADER / AUTONOMY for about 0.1 s) occur because requested and active come from separate topics.
- Scouts stayed MISSION / AUTONOMY during manual control.

### AC2 — stale / unknown from live Meta ages: PASS
`phase_relay` of uav_3 killed (`pkill -9`).
- STALE badge `STALE 1.1s` 1.4 s (wall, including the kill command) after the kill (`ac2_1_stale.png`); uav_1 / uav_2 stayed fresh.
- UNKNOWN after 5.3 s: card greyed, values `—` (`ac2_2_unknown.png`). The `source` row keeps showing AUTONOMY because uav_3's arbiter feed was still alive.
- The feed also showed uav_3 `REQ-SAF-12 HOLD_FAILED ×5` (the gate lost its pose feed, as in WP-P1 AC4).
- Extra: rosbridge killed → banner disconnected, all cards UNKNOWN, mode UNKNOWN (`ac2_3_bridge_lost.png`).

### AC4 — publish guard: PASS
| Check | Evidence |
|---|---|
| Unit: 13 bad topic strings × publish / advertise / gateway send, wrong type, object-with-`toJSON` topic, 10 other ops; nothing written to the socket | `logs/unit_live.log` (81 checks) |
| Live: 21 probes through the real transport all throw `PublishBlocked`; 0 frames sent during them | `logs/live.log` |
| Live: HOLD button → exactly one HOLD on ROS `/operator/request`, ack shown, leader source HOLD | `ac4_hold_ack.png` |
| Every frame the HUD sent (CDP capture): 10 subscribe, 1 advertise + 1 publish, both `/operator/request` | `logs/ac4_sent_frames.jsonl` |
| Client bypassing the HUD (publish to `cmd/mode`, `cmd/manual_leader`, a service call, a PX4 topic subscribe) refused by the bridge; bridge publishes only `/operator/request` plus its own housekeeping topics | `logs/hud.log`, `logs/live.log` |
| Static lint clean; catches 3 injected publish paths and removal of the guard | `logs/lint_publish.log`, `logs/lint_negative.log` |

## Deviations from brief
| Item | Deviation | REQ id | Reason |
|---|---|---|---|
| Branch / base | `t3/wp-06l-live-hud` on `f6cf84f` (brief: `wp/06l-hud-live` on `a432c34`) | — | assigned worktree and task instruction |
| Added | bridge allow-list, `hud_up.sh`, trails, event folding, bridge-loss check | REQ-HUD-10 / 6 | defence in depth and making the demo watchable |
| REQ-HUD-7 | requested vs active indicator is live; the panel stub is retitled to the remaining chord ring / deadman state | REQ-HUD-7 | avoid a stub claiming the indicator is missing |
| Mock map ring | the placeholder 100 m ring is drawn in mock mode only | REQ-HUD-2 | in live mode it would look like a real boundary (R_bound is 120 m) |

Interface changes: none.

## Known gaps / risks
- **[OPEN] No authentication.** `scripts/sim` publishes the bridge and web ports on all host interfaces, so anyone who can reach the host can send an `OperatorRequest` and command the leader. The allow-list limits what can be sent, not who sends it. Binding to localhost is a `scripts/sim` change (outside this scope).
- **[OPEN]** The single-vehicle path (`docker/scripts/sim_up.sh`) still starts an unrestricted rosbridge. Unchanged here.
- **[OPEN] No browser flying controls.** The HUD only has the HOLD button; the keyboard / browser fallback of D-P0-3 for velocity input is not built. Takeover uses `ros2 topic pub` or a gamepad. Relevant to P0 integration.
- **[OPEN]** HOLD latches the leader until a toggle or a fresh manual press; the HUD has no release control.
- **[OPEN]** HUD acks mean "forwarded", not "applied" (WP-10 limitation).
- The mode indicator and takeover were scripted; no gamepad or human operator was involved, and no real display / GPU was measured.
- The map has a fixed range (`?range=`), no pan or zoom.
- `hud_up.sh` needs node and npm on the host (the image has none).
