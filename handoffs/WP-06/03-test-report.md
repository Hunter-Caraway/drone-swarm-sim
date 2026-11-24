# H3 Test Run Report — WP-06 (brief r1)

- **Runner:** Claude Sonnet 5.5 · **Date:** 2026-11-24
- **Git SHA:** `c60e4f455bc32e14e9f4af96d1fd2acab871e6f8` · **Image digest:** n/a (no Docker image; run on host, per impl report caveat 7) · **Host:** Omarchy Linux 7.2.15 host, Node v26.12.0, system Chromium `/usr/bin/chromium`, no GPU/display (headless, software GL)

## Rules followed
- [x] Ran the commands from `02-impl-report.md` verbatim, in order, once.
- [x] Did not edit any file other than this report and `logs/`.
- [x] Did not rerun failing steps to obtain a pass. (No step failed.)

## Commands executed
| # | Command | Exit code | Duration | Log file |
|---|---|---|---|---|
| 1 | `scripts/test_wp.sh WP-06` (stdout+stderr) | 0 | 9 s | `handoffs/WP-06/logs/h3-run.log` |

The script itself writes per-step logs: `setup.log`, `build.log`, `ac1-perf.log`, `ac2-badges.log`, `ac3-lint.log`, `runner.log`.

## Acceptance criteria
| AC # | Result (PASS / FAIL / NOT-RUN) | Evidence (log file:line) |
|---|---|---|
| AC1 — mock 3/12-vehicle states render ≥30 fps | PASS | `ac1-perf.log:1` (3 vehicles fps=60.0, meanWorkMs=0.24), `ac1-perf.log:2` (12 vehicles fps=60.0, meanWorkMs=0.48), `ac1-perf.log:3` RESULT: PASS; `h3-run.log:1`. fps is from software-rendered headless Chromium (no GPU/display); headless rAF is capped at 60, so `meanWorkMs` is the headroom indicator. Not a GPU/real-display measurement. |
| AC2 — stale/unknown badges from Meta ages | PASS | `ac2-badges.log:1-7` (fresh/stale/unknown thresholds, no-Meta, zero-time, valid_until, relayed-old), `:10,:15` rendered stale badge, `:14,:16` unknown badge + greyed card, `:11,:17` one card per vehicle, `:18` RESULT: PASS; `h3-run.log:2` |
| AC3 — no publish path except gateway request topic | PASS | `ac3-lint.log:1-7` no publish primitive outside gateway, `:8` gateway publishes only /operator/request, `:9` transport rejects other topics, `:10-17` no drone/PX4 topic pattern, `:30` RESULT: PASS; `h3-run.log:3`. Note: static text lint, per impl report caveat 1. |

## Anomalies observed (raw, no diagnosis)
- `setup.log:5-8`:
  ```
  npm warn install-scripts 1 package has install scripts not yet covered by allowScripts:
  npm warn install-scripts   esbuild@0.28.2 (postinstall: node install.js)
  npm warn install-scripts
  npm warn install-scripts Run `npm install-scripts ls` to review, or `npm install-scripts approve <pkg>` to allow.
  ```
- `ac1-perf.log:1`: `maxFrameMs=33.4` for the 3-vehicle run (12-vehicle run: `maxFrameMs=16.8`).
- Logs `ac1-perf.log` and `setup.log` already existed in the checkout (from the implementer's commit) and were overwritten by this run.

## Attachments
- `logs/` (all stdout/stderr) · `results.json` (from test script)
