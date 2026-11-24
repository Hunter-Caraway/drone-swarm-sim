# 04 — External Research Validation Checklist (prerequisite input)

**Status: NOT PERFORMED.** Perplexity research is unavailable in this workspace. Nothing below has been externally validated. This checklist is an **input** to WP-00; the user (or an agent with Perplexity access) fills it in and commits the results here. Until then, every `[VALIDATE]` item in doc 01 is provisional.

How to record: for each item set `Status` to `CONFIRMED`, `PROVISIONAL` (accepted risk, note why), or `REPLACED` (note the replacement), and add source URL(s), version/tag, and access date.

| # | Question | Why it matters | Gates | Status | Evidence (URL · version · date) |
|---|---|---|---|---|---|
| V1 | Which PX4 release tag officially supports Gazebo Harmonic SITL **and** ROS 2 Jazzy via `px4_msgs`? Matching `px4_msgs` branch? | Version drift breaks the bridge | WP-01, WP-04 | NOT STARTED | |
| V2 | Micro XRCE-DDS Agent version for that PX4 tag; multi-instance namespacing (`-i`, `PX4_UXRCE_DDS_NS`) behaviour | Per-drone `/uav_N` topics | WP-01, WP-04 | NOT STARTED | |
| V3 | PX4 multi-vehicle Gazebo launch procedure (env vars such as `PX4_SYS_AUTOSTART`, `PX4_GZ_MODEL_POSE`, standalone gz mode) | Spawning N drones into a custom world | WP-04 | NOT STARTED | |
| V4 | Gazebo Harmonic `thermal_camera` sensor: setup, temperature components on models, 8/16-bit output, `ros_gz_bridge` mapping | Thermal observations + envelope hazard checks | WP-03, WP-07 | NOT STARTED | |
| V5 | `gpu_lidar` and cameras in headless container (EGL / ogre2) on AMD/Intel/NVIDIA; required devices/env | Sensors without GUI | WP-01, WP-07 | NOT STARTED | |
| V6 | PX4 SITL GPS degradation options: failure injection (`failure gps off`), noise params, other supported methods | REQ-GPS-1 injection ADR | WP-09 | NOT STARTED | |
| V7 | PX4 offboard requirements (setpoint stream rate, `OffboardControlMode`, failsafe on stream loss) | Adapter behaviour + REQ-SAF-10 | WP-04 | NOT STARTED | |
| V8 | PX4 geofence / max altitude params usable as a second safety layer in SITL | Defence in depth for ceiling/geofence | WP-04, WP-05 | NOT STARTED | |
| V9 | OctoMap (`octomap_server`/`octomap_ros`) or alternative voxel mapping availability on Jazzy | Map backend ADR | WP-11 | NOT STARTED | |
| V10 | Existing ROS 2 frontier exploration / multi-robot map merge packages on Jazzy (for reference, not dependency) | Avoid reinventing; compare algorithms | WP-11, WP-14 | NOT STARTED | |
| V11 | `rosbridge_suite` Jazzy status; recommended TS client (roslibjs or alternative); binary/CBOR support for maps | Dashboard bandwidth | WP-06, WP-17 | NOT STARTED | |
| V12 | Xbox controller on Linux: `xpad` vs `xone`/`xpadneo` (BT), button/axis indices in ROS `joy`, container `/dev/input` passthrough | REQ-PAD mapping | WP-10 | NOT STARTED | |
| V13 | Container GPU on Arch/Omarchy: Docker vs Podman, `nvidia-container-toolkit` or `/dev/dri` for AMD/Intel; Wayland/XWayland for optional gz GUI | Runtime ADR | WP-01 | NOT STARTED | |
| V14 | Realistic RTF for N PX4 SITL + Harmonic with LiDAR on the reference host class | 12-drone budget | WP-19 | NOT STARTED | |
| V15 | Ollama `gpt-oss:20b` tool-calling reliability for shell execution; Codex Luna availability in T3 orchestration | Agent pipeline viability | Schedule | NOT STARTED | |

Exit criterion for WP-00: all rows non-`NOT STARTED`; any `PROVISIONAL` rows listed in `docs/adr/0000-provisional-risks.md`.

Research scope reminder: simulation tooling only. Do not research real-world GNSS spoofing/jamming techniques, payloads, or targeting (EXC-1..4).
