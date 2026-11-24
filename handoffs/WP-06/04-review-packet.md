# H4 Review & Feedback Packet — WP-06 (brief r0) → Opus

- **Reviewer:** Opus 5.5 (high) — substituting for Codex Luna per approved reviewer substitution · **Reviewed SHA:** `34c7fe5` (code under test `c60e4f4`)
- **Branch:** `t3/wp-06-hud-skeleton` · **Base:** `c37f2bb` · merge-base with master `c37f2bb`

## Verdict: ACCEPT
All three ACs re-derive to PASS from the raw logs and from an independent read of the source: the HUD skeleton renders mock 3/12-vehicle states with large CPU headroom, badges are genuinely computed from `Meta` ages (not arrival), and the only output path is the `OperatorRequest` → `/operator/request` gateway stub. The two headline caveats — AC3 is a static text lint (not a runtime proof) and AC1's `fps=60` is a software-rendered, rAF-capped number whose load-bearing evidence is `meanWorkMs` — are real but are correctly disclosed and are inherent to a mock-data skeleton; they become mandatory re-validation items when real transport (ADR-4) and the real renderer + GPU path (ADR-8/ADR-10) land, not merge blockers now.

## AC matrix
| AC # | Tester said | Reviewer verdict (from raw logs) | Agree? | Note |
|---|---|---|---|---|
| AC1 — mock 3/12-veh render ≥30 fps | PASS | **PASS** — `ac1-perf.log:1` (3 veh fps=60.0, meanWorkMs=0.24, maxFrameMs=33.4), `ac1-perf.log:2` (12 veh fps=60.0, meanWorkMs=0.48), `:3` RESULT PASS | ✔ | `fps=60.0` is the headless rAF cap, **not** proof; the real evidence is `meanWorkMs` 0.24/0.48 ms — ~70–140× under the 33.3 ms/30fps frame budget. Software GL, `--disable-gpu`, placeholder map. See Finding #2. |
| AC2 — stale/unknown badges from `Meta` ages | PASS | **PASS** — `ac2-badges.log:1-7` (fresh/stale/unknown by meas age, no-Meta→unknown, zero-time→unknown, valid_until→stale, relayed-old→stale), `:8-17` rendered stale+unknown badges, greyed `card unknown`, one `<article>` per vehicle at 3 & 12, `:18` RESULT PASS | ✔ | Logic in `staleness.ts:15-26` computes from `measurement_time`/`valid_until`, never from arrival — satisfies REQ-HUD-6 intent for the skeleton. |
| AC3 — no publish path except gateway request topic | PASS | **PASS** — `ac3-lint.log:1-7` no publish primitive outside `gateway.ts`, `:8` gateway literals = `/operator/request` (+subscribe `/operator/ack`), `:9` transport guard present, `:10-17` no drone/PX4 topic pattern, `:18-29` vocab clean, `:30` RESULT PASS | ✔ (with qualification) | Static text lint, **necessary-not-sufficient** for REQ-HUD-10. Allow-list sound for a flat `src/*.ts` skeleton; evadable and scope-limited. See Finding #1. |

## Findings
| # | Severity | File:line | REQ id | Finding | Suggested fix |
|---|---|---|---|---|---|
| 1 | minor (does **not** gate merge) | `tests/lint_publish.mjs:9,15-19,29` | REQ-HUD-10 | **AC3 is a static text lint, not a runtime proof, and its allow-list has latent gaps.** (a) It scans only top-level `src/*.ts` (`readdirSync` non-recursive) — a future `src/transport/*.ts` is unscanned. (b) It checks `public/index.html` (and any `.js/.mjs`) for *vocabulary* only, not for publish primitives — an inline `<script>` publisher would pass (none exists today: `index.html:22` loads only `app.js`). (c) Evadable by aliasing/dynamic forms (`const f=fetch`, `window["fetch"]`, `import()`, `EventSource`, `new Image().src`, `WebSocket` via alias — regex needs `new\s+WebSocket`). The genuine runtime enforcement is only `MockGatewayTransport.send` throwing on non-`/operator/request` (`gateway.ts:30`), and that is mock-only. **It therefore does not *guarantee* "swarm_dashboard never publishes a direct drone topic"; it is an appropriate skeleton-stage gate.** | Carry-forward to ADR-4: keep the sole publisher in `gateway.ts`; give the *real* rosbridge transport its own runtime topic allow-list guard (not just the mock); make the lint recursive + scan HTML/JS; revisit the allow-list when `roslib` is imported in `gateway.ts`. |
| 2 | minor (does **not** gate merge) | `src/main.ts:43`, `ac1-perf.log:1-2` | REQ-HUD-1 / §12 | **`fps=60` is a software-rendered, rAF-capped headless number.** `--disable-gpu` (perf.mjs:20) = software GL; headless `requestAnimationFrame` caps at 60 Hz, so `fps` cannot exceed 60 regardless of capacity. `meanWorkMs` (0.24/0.48 ms) is the correct and adequate ≥30 fps evidence **for a skeleton** (CPU/JS work only), but GPU rasterization/compositing, real-display vsync, and REQ-HUD-3/4 content (fog, overlays, map-delta raster) are not exercised — the map is grid + a placeholder ring + N small vector glyphs (`render.ts:7-27`). | Re-validate ≥30 fps with the real renderer and GPU path once fog/overlays land; tie to the open GPU-renderer question (ADR-10) and perf budgets (ADR-8). Report GPU vs software runs separately per §12. |
| 3 | nit | `src/staleness.ts:8-9` | REQ-HUD-6 / NFR-5 | Thresholds `STALE_MEAS_AGE_S=1.5` / `UNKNOWN_AGE_S=5.0` are correctly tagged `[ENG]` (rule 3b ✔) and are reasonable for a ~10 Hz mock (valid_until = meas+3 s). But they are hard-coded TS consts; NFR-5 wants tunables in YAML under `swarm_bringup/config/`. | Move to config when a live source is wired (ADR-4); keep `[ENG]` tag until tuned against real rates. |
| 4 | nit | impl-report AC1 row vs `ac1-perf.log:2` | — | **Artifact inconsistency:** impl report states 12-veh `meanWorkMs=0.32`; committed `ac1-perf.log` and the H3 test report say `0.48`. Immaterial (both ≪ budget), but the impl-report table was not updated to the final run. | Sync the impl-report number to the committed log. |
| 5 | nit | `src/main.ts:18`, `src/source.ts:20` | AC2 | Runtime vehicle selector (`setVehicles`) changes only `vehicles` count, not `staleIds`/`unknownIds`; toggling 3→12 live would **not** mark `uav_6` unknown. AC2 evidence used fresh `?n=12` loads (`main.ts:8`) so it is valid, but the interactive path has lower fidelity than the tested path. | Recompute stale/unknown id sets in `setVehicles`, or drive them from `Meta` so the selector path matches. |
| 6 | nit | `ac1-perf.log:1` | — | `maxFrameMs=33.4` on the 3-veh run = one ~30 fps frame (startup/navigation hitch); steady-state fine (12-veh `maxFrameMs=16.8`). | None; note only. |

## Compliance checks
- [x] Diff within brief file scope — only `src/swarm_dashboard/**`, `scripts/tests/wp-06.sh`, `handoffs/WP-06/**` (verified `git diff c37f2bb..HEAD`). The `docs/adr/ADR-11-*.md` line that appears in `git diff master..HEAD` is **master-ahead** (the vocab-fix commit `12369e8` the branch lacks), **not** a WP-06 edit — it vanishes on rebase.
- [x] All motion paths go through `swarm_safety`; PX4 accessed only via adapter — N/A here (no motion path); the HUD's only output is `OperatorRequest` to the `swarm_operator` gateway stub; no `/uav_N`, `/fmu`, setpoint, `cmd_vel`, `trajectory_setpoint`, or `offboard_control` publishers (REQ-HUD-10 ✔, rule 3 choke point respected).
- [x] Exclusions EXC-1..4 respected — no payload/effector/targeting/engagement; mock-only, no real hardware/GNSS/radio.
- [x] Vocabulary check (REQ-TERM-1) clean — independent grep of all WP-06 files: no target/engage/eliminate/neutralize; observation panel uses "mark / dismiss / re-observation requested" (`panels.ts:8`).
- [x] Params documented, defaults match doc 01 or deviation recorded — staleness thresholds `[ENG]`-tagged in `staleness.ts` and impl report (Finding #3 for the YAML carry-forward).
- [x] `src/swarm_interfaces` FROZEN (rule 5) — untouched; `types.ts` are mock mirrors only, commented as such (`types.ts:1`).
- [x] Comms realism (rule 4) — data sources subscribe-only; `ROSBRIDGE_SUBSCRIPTIONS` are swarm-level aggregated topics (`/swarm/state`, `/swarm/safety_events`, `/swarm/map_delta`), not another drone's namespace.
- [x] REQ-HUD-2/3/4/7/8/9 placeholders structured, not silently missing — `PANEL_STUBS` (`panels.ts:3-10`) enumerates all six with stable ids + owning REQ ids, rendered as labelled "not yet implemented" stubs (`render.ts:64-66`); REQ-HUD-2 boundary also stubbed on the map (`render.ts:13`).

## Test adequacy
Would the tests catch a broken feature?
- **AC2 — strong.** `tests/unit.ts` exercises the threshold boundaries, no-Meta, zero-time, `valid_until` expiry, the relayed-old-measurement case, and asserts rendered-HTML structure (badge attrs, greyed card, one article per vehicle) at both fleet sizes. A regression in `badgeFor` or `cardHtml` would fail it.
- **AC1 — adequate for a skeleton, weakly generalizable.** It proves CPU-side headroom only (software GL, 60 Hz cap). It would **not** catch a GPU/compositing regression or the cost of real fog/overlay rendering. Flagged (Finding #2) as re-validate-later, not a gap in the delivered scope.
- **AC3 — the weakest link, and the test-of-the-test is missing.** The lint passes, but **there is no committed negative fixture**: the impl report (caveat 1) states the "inject `ws.send(...)` → exit 1" check was done *manually*. Nothing in CI proves the lint actually fails on a violation, so a future refactor could silently neuter it (e.g. a glob that matches nothing → always-pass). This is the single most actionable test-adequacy improvement; it is non-blocking for a skeleton because the brief explicitly permits AC3 as "a static/lint assertion."

## Interpretation of failures / anomalies
- No failures. All steps exit 0 (`h3-run.log:1-3`, `runner.log`, `results.json`). Run is deterministic (pure mock state; fixed seeds).
- `setup.log:5-8` esbuild postinstall `allowScripts` warning — benign npm advisory; build and typecheck still succeed (`build.log:1-2`).
- Test report notes `ac1-perf.log`/`setup.log` pre-existed from the implementer's commit and were overwritten by the H3 run — consistent with the committed logs; not a concern.

## Recommended revision items (non-blocking; carry-forward to WP that wires live transport / ADR-4)
1. Add a committed **negative fixture** for the AC3 lint (a sample module containing a forbidden publish/topic that the lint must flag), so the gate is self-verifying. *(addresses Finding #1d / test adequacy)*
2. When real rosbridge transport lands (ADR-4): keep the single publisher in `gateway.ts`; add a **runtime** topic allow-list guard to the real transport (not just the mock); make `lint_publish.mjs` recursive and extend it to scan `public/index.html` + bundled JS. *(Finding #1a-c)*
3. Re-validate AC1 ≥30 fps with the **real renderer + GPU path** (ADR-10) once REQ-HUD-3/4 content exists; report against ADR-8 budgets, GPU vs software separately. *(Finding #2)*
4. Move staleness thresholds to YAML (NFR-5); keep `[ENG]` until tuned. *(Finding #3)*
5. Fix the runtime vehicle-selector to recompute stale/unknown sets; sync the impl-report `meanWorkMs` value to the committed log. *(Findings #4, #5)*

## Questions for Opus / user
- None blocking. Confirm the carry-forward items (esp. #1 negative fixture and #2 runtime transport guard) are booked against the ADR-4 live-transport WP rather than a WP-06 revision — this packet treats them as next-WP work, consistent with the skeleton scope of brief r0.
