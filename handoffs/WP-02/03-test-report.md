# H3 Test Run Report — WP-02 (brief r1)

- **Runner:** Ollama gpt-oss:20b · **Date:** 2026-11-24T12:27:36-05:00
- **Git SHA:** 77bc7f0e060bf297e26fd38210d3d18e2fad421c · **Image digest:** sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6 · **Host:** battleroyale

## Rules followed
- [x] Ran the commands from `02-impl-report.md` verbatim, in order, once.
- [x] Did not edit any file other than this report and `logs/`.
- [x] Did not rerun failing steps to obtain a pass.

## Commands executed
| # | Command | Exit code | Duration | Log file |
|---|---|---|---|---|
| 1 | `docker run --rm -v "$PWD":/ws:ro -w /ws ros:jazzy-ros-base bash -c 'apt-get update -qq; apt-get install -y -qq python3-colcon-common-extensions ros-jazzy-ament-cmake-pytest; bash scripts/tests/wp-02.sh'` | 0 |  | /home/fortnite/.t3/worktrees/drone-swarm-sim/t3-2b64fe51-250021ab852d06e3/handoffs/WP-02/logs/01-wp02-script.log |
| 2 | `bash scripts/check_vocabulary.sh` | 0 |  | /home/fortnite/.t3/worktrees/drone-swarm-sim/t3-2b64fe51-250021ab852d06e3/handoffs/WP-02/logs/02-vocabulary.log |

## Acceptance criteria
| AC # | Result (PASS / FAIL / NOT-RUN) | Evidence (log file:line) |
|---|---|---|
| AC1 | PASS | handoffs/WP-02/logs/01-wp02-script.log:65 |
| AC2 | PASS | handoffs/WP-02/logs/01-wp02-script.log:69 |
| AC3 | PASS | handoffs/WP-02/logs/02-vocabulary.log:1 |
| AC4 | PASS | handoffs/WP-02/logs/01-wp02-script.log:43 |

## Anomalies observed (raw, no diagnosis)

## Attachments
- `logs/` (all stdout/stderr) · `results.json` (from test script)
