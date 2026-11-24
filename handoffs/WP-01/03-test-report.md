# H3 Test Run Report — WP-01 (brief r1)

- **Runner:** Claude Sonnet 5.5 · **Date:** 2026-11-24 (build started 12:39 -05:00; test_wp.sh finished ~12:54)
- **Git SHA:** `fa0b6062b1abfe00328994471fdfb2e92af90fb0` (branch `t3/implement-wp-01-1`)
- **Image:** `drone-swarm-sim:dev` id/manifest-list digest `sha256:b2e46307d193f7462d27fa62799d4a8c4d09143af224f17a68accda8c459588c` (manifest `sha256:b461b4f206e46791117448396bec3ab1ef4be9449e42fb8b4bca27109940bac2`, config `sha256:b1bb52e2f6bb1f4e972b85f636ba4357f613a858057f197ccbab3bfb60efceb7`; ac1_build.log:13501-13505). Replaced previous local image `42ec9706d637`.
- **Host:** Omarchy (Linux 7.2.15-4-omarchy), NVIDIA GPU (pci 10de:2d04) + amdgpu DRM node visible; no `/dev/input/js*`.

## Rules followed
- [x] Ran the commands from `02-impl-report.md` verbatim, in order, once.
- [x] Did not edit any file other than this report and `logs/` (`results.json` was rewritten by `scripts/test_wp.sh` itself).
- [x] Did not rerun failing steps to obtain a pass (no step failed).

## Commands executed
| # | Command | Exit code | Duration | Log file |
|---|---|---|---|---|
| 0 | `ls -l /dev/input/js*` (controller pre-check) | 2 (no such file) | <1 s | logs/host_js_check.log |
| 1 | `scripts/sim build --no-cache > logs/ac1_build.log 2>&1; echo "EXIT $?" >> ...` | 0 (`EXIT 0` at ac1_build.log:13510) | 817 s | logs/ac1_build.log |
| 2 | `scripts/test_wp.sh WP-01` (stdout/stderr → logs/test_wp.log) | 0 | 90 s | logs/test_wp.log, logs/runner.log, results.json |
| 3 | `docker ps --filter name=drone-swarm-sim -q` | 0, printed nothing (no containers left) | — | (terminal output) |

Optional manual foxglove check from the impl report: not run (marked optional).

## Acceptance criteria
| AC # | Result (PASS / FAIL / NOT-RUN) | Evidence (log file:line) |
|---|---|---|
| AC1 clean no-cache build | PASS | ac1_build.log:13510 `EXIT 0`; image exported ac1_build.log:13505 |
| AC2 one vehicle hovers headless | PASS | ac2_hover.log:1 `HOVER_OK alt~2.61 m span=0.50` |
| AC3 `/uav_1/fmu/out/*` present, no bare `/fmu/*` | PASS | ac3_topics.log:33-56 (24 `/uav_1/fmu/out/*` topics); no line starting `/fmu/` in lines 1-56 |
| AC4 host reaches :8080 | PASS | ac4_http.log:1 `HTTP/1.0 200 OK` |

## Host gates (reported separately)
| Gate | Result | Evidence (log file:line) |
|---|---|---|
| (a) GPU / EGL headless camera | PASS (frame rendered; see anomalies on EGL warnings) | gate_a_gpu.log:15 `width: 320`, :16 `height: 240` |
| (b) Networking (:8080 + websocket) | PASS | gate_b_network.log:2 `200`; :5 `HTTP/1.1 101 Switching Protocols` |
| (c) Controller | **SKIPPED** — neither PASS nor FAIL. No `/dev/input/js*` on host (host_js_check.log:1; gate_c_controller.log:1 `no /dev/input/js* on host`; gate_c_pre.log:1-2). Not tested; must be re-run with a controller attached. | logs/gate_c_controller.log:1 |

## Informative
| Item | Result | Evidence |
|---|---|---|
| SPIKE2 two-instance | INFO: both namespaces present | spike2_topics.log:6-56 (`/uav_1/...`), :57-107 (`/uav_2/...`); :108 `uav_1 out topics=24 uav_2 out topics=24` |

## Anomalies observed (raw, no diagnosis)
- gate_a_gpu.log:27-28:
  ```
  amdgpu: os_same_file_description couldn't determine if two DRM fds reference the same file description.
  If they do, bad things may happen!
  ```
- gate_a_gpu.log:29, 33, 34, 38, 39 (EGL/dri2, verbatim):
  ```
  libEGL warning: pci id for fd 29: 10de:2d04, driver (null)
  pci id for fd 30: 10de:2d04, driver (null)
  pci id for fd 31: 10de:2d04, driver (null)
  libEGL warning: egl: failed to create dri2 screen
  ```
  (the `egl: failed to create dri2 screen` line appears twice, :33 and :38). Which renderer was used was not checked by the runner.
- gate_b_network.log:4: `curl: (28) Operation timed out after 5001 milliseconds with 0 bytes received` (appears immediately before the `101 Switching Protocols` response, :5).
- GCS-heartbeat stub: the string "heartbeat" appears in none of the logs (`grep -ci heartbeat` = 0 for every file under logs/ checked, including ac1_build.log). Runner did not inspect in-container processes, so it cannot say whether the stub ran.
- ac2_hover.log: hover altitude 2.61 m, span=0.50 (impl report noted a ~0.50 m threshold margin).
- `up1.log`/`up2.log`: `started drone-swarm-sim (drones=N world=empty hud=rosbridge gpu=dri) http=8080 ws=9091`.
- Pre-existing logs `iter_build.log`, `vane_xrce.log` (from implementer) were left unchanged; other logs were overwritten by this run (git shows them modified).

## Attachments
- `logs/` (all stdout/stderr) · `results.json` (from test script)
