# H3 Test Run Report — WP-03 (brief r1)

- **Runner:** Claude Sonnet 5.5 · **Date:** 2026-11-24T12:35:53-05:00
- **Git SHA:** `fe40242507f0a862a6b37bc09a84437efe006569` · **Image digest:** `ros:jazzy-ros-base` id `sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6` (+ gz-harmonic 1.0.0-1~noble installed in container) · **Host:** Omarchy Linux host, Docker

## Rules followed
- [x] Ran the commands from `02-impl-report.md` verbatim, in order, once.
- [x] Did not edit any file other than this report and `logs/`.
- [x] Did not rerun failing steps to obtain a pass.

## Commands executed
| # | Command | Exit code | Duration | Log file |
|---|---|---|---|---|
| 1 | `docker run --rm -v "$PWD":/ws -w /ws ros:jazzy-ros-base bash -c '<apt install gz-harmonic + python3-yaml; LOG_DIR=/tmp/wp03 bash scripts/tests/wp-03.sh>'` (verbatim from impl report) | 0 | 127 s | logs/wp03_docker.log (exit in logs/wp03_docker.exit) |

## Acceptance criteria
| AC # | Result (PASS / FAIL / NOT-RUN) | Evidence (log file:line) |
|---|---|---|
| 1 | PASS | wp03_docker.log:2748 `Valid.`; :2749 `gz sim exit code: 0`; :2750 `ok: no [Err] in gz sim log` |
| 2 | PASS | :2722 `max structure height 24.00 m <= 25.0 m`; :2723 `ground is a flat plane at z = 0 (normal +Z), no heightmap` |
| 3 | PASS | :2711-2715 five configs validate against schemas; :2716 kinds weak, denied, inconsistent; :2717-2719 three SIMULATION TRUTH headers |
| 4 | PASS | :2724 overhang; :2725 low-contrast POI th_poi_05; :2727 occluded POI th_poi_06 (39/72 bearings blocked, :2726); :2729 initial safe volume clear (>= 5.0 m) |

Overall script: `RESULT: PASS` (:2751).

## Anomalies observed (raw, no diagnosis)
- `update-alternatives: warning: skip creation of /usr/share/man/man1/automake.1.gz because associated file /usr/share/man/man1/automake-1.16.1.gz (of link group automake) doesn't exist` (wp03_docker.log:2317, similar at :2318)
- The gz sim log itself (`$LOG_DIR=/tmp/wp03/gz_sim.log`) was inside the `--rm` container and was not captured; AC1 evidence is from the script's echoed lines only.

## Attachments
- `logs/` (wp03_docker.log, wp03_docker.exit, env.txt)
