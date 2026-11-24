# WP-06 Implementation Report — HUD skeleton (mock data)

- **Branch:** `t3/wp-06-hud-skeleton` · **Base:** `c37f2bb` · **Status:** implemented, ready for H3 test / review (not merged)

## What was built (`src/swarm_dashboard/`)
| File | Purpose |
|---|---|
| `src/types.ts` | TS mirrors of frozen `Meta`/`DroneStatus`/`SwarmState`/`SafetyEvent`/`MapDelta`/`OperatorRequest`/`OperatorAck` (swarm_interfaces untouched). |
| `src/staleness.ts` | REQ-HUD-6: `badgeFor(meta, now)` → fresh / stale / unknown from `measurement_time`, `valid_until`; publication age reported separately (a relayed old measurement stays stale). Thresholds `STALE_MEAS_AGE_S=1.5`, `UNKNOWN_AGE_S=5.0` are **[ENG]**, not research-established. |
| `src/mock.ts` | Deterministic mock `SwarmState` for N vehicles with deliberately stale (`uav_3`) and unknown (`uav_6`) vehicles. |
| `src/source.ts` | Subscribe-only `DataSource`; `MockSource`; rosbridge subscription topic list as placeholder (ADR-4 undecided, default rosbridge). |
| `src/render.ts` | REQ-HUD-1 north-up top-down canvas map (grid, placeholder boundary ring, leader chevron, scout ring icons), compass strip; REQ-HUD-5 per-vehicle cards (role, phase, alt AGL, energy, loc state+reasons, link states, link-loss SM, task, term, health); stale/unknown badges + greyed cards. |
| `src/panels.ts` | Structured stubs for REQ-HUD-2/3/4/7/8/9 (rendered as labelled placeholders). |
| `src/gateway.ts` | **Only output path** (REQ-HUD-10): `OperatorGateway.request()` → `/operator/request`; mock transport throws on any other topic and mock-acks. |
| `src/main.ts`, `public/index.html` | Wiring, 3/12 vehicle selector, HOLD request button, `?n=` and `?perf=` hooks. |
| `tests/` | `unit.ts` (AC2), `lint_publish.mjs` (AC3), `perf.mjs` (AC1), `run.mjs`. |
| `package.json`, `build.mjs`, `tsconfig.json` | TypeScript 7.0.2 + esbuild 0.28.2 (versions verified via `npm view`). |

Vocabulary: no target/engage/eliminate/neutralize anywhere (incl. tests; `scripts/check_vocabulary.sh` reports only the pre-existing `docs/adr/ADR-11` hit, unrelated to WP-06).

## Test commands
```bash
scripts/test_wp.sh WP-06          # full run; exit 0 iff all ACs pass; writes handoffs/WP-06/logs/*.log + results.json
# env overrides: WP06_MIN_FPS=30  WP06_PERF_SECS=4  CHROMIUM_BIN=/usr/bin/chromium
```
Requirements: node ≥ 22, npm + network (first run `npm ci`/`install`), Chromium. The script removes `src/swarm_dashboard/node_modules` and `dist` on exit so `scripts/check_vocabulary.sh` (which scans `src/`) is not tripped by third-party files.

`scripts/test_wp.sh` is a generic dispatcher; the "WP-06 entry" is `scripts/tests/wp-06.sh` (no edit to the dispatcher was needed).

## Per-AC evidence (last run: all PASS, exit 0)
| AC | Result | Evidence log | Expected content |
|---|---|---|---|
| AC1 ≥30 fps at 3 and 12 vehicles | PASS | `logs/ac1-perf.log` | Headless Chromium (software GL, real-time rAF over CDP), 4 s each: `3 vehicles fps=60.1`, `12 vehicles fps=60.1`, `meanWorkMs` 0.24 / 0.32 per frame. Note: headless rAF is capped at 60, so `meanWorkMs` (≪ 33 ms) is the headroom indicator. |
| AC2 stale/unknown badges from Meta ages | PASS | `logs/ac2-badges.log` | 17 `ok:` lines: fresh/stale/unknown thresholds, no-Meta and zero-time → unknown, `valid_until` expiry → stale, relayed-old-measurement stays stale, and rendered card HTML for 3 and 12 vehicles contains `data-badge="stale"` / `"unknown"` + `class="card unknown"` + one card per vehicle. |
| AC3 no publish path except gateway request topic | PASS | `logs/ac3-lint.log` | Per-file: no publish primitive (`advertise/publish/.send(/WebSocket/fetch/postMessage/ROSLIB/callService`) outside `gateway.ts`; gateway topic literals limited to `/operator/request` (+ subscribe-only `/operator/ack`); transport guard present; no `/uav_N/`, `/fmu/`, setpoint, `cmd_vel` patterns; vocabulary clean. Negative check done manually: injecting `ws.send("/uav_1/cmd")` makes the lint exit 1. |

## Caveats / carry-forwards
1. **Static-lint limits (AC3):** it is a text assertion, not a proof. When the real rosbridge transport lands (ADR-4), the one allowed publisher must stay in `gateway.ts` and the lint's allow-list must be revisited (it will need a `roslib` import in that file only).
2. **fps measure** is software-rendered headless Chromium on the host; not a GPU/real-display measurement.
3. **Stub panels** (REQ-HUD-2/3/4/7/8/9) are placeholders only; map shows a placeholder boundary ring and no fog/overlays/observations.
4. `task` on cards is a view-model field (would come from `TaskAssignment`); `DroneStatus` has no task field.
5. The system Chromium force-loads a browser extension (opens claude.ai tabs); `perf.mjs` passes `--disable-extensions`.
6. Pre-existing: `scripts/check_vocabulary.sh` fails on `docs/adr/ADR-11-path-planner-algorithm.md:112` ("is not its target") — outside WP-06 scope.
7. No Docker/ROS needed for this WP; not run inside the `drone-swarm-sim:dev` image.
