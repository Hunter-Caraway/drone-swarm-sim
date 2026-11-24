# H1 Task Brief — WP-01 Container & toolchain — **r1 (supersedes r0)**

- **From:** Opus → **To:** Claude Sonnet 5.5, effort medium · **Branch:** `wp/01-container` / existing `t3/implement-wp-01` worktree
- **Why r1:** doc 01 v0.2 adopted research input R1. r0 remains valid except for the deltas below. Read `01-brief.md` (r0) first, then apply these.

## Deltas
1. **Explicit namespace for instance 0** (REQ-ID-2): the single-vehicle bringup must publish under `/uav_1/fmu/...`, not PX4's instance-0 default.
2. **Host gates reported separately** (doc 02 WP-01 AC5), each PASS/FAIL with logs:
   - (a) GPU/EGL: a headless camera or gpu_lidar sensor renders frames in the container;
   - (b) container↔host networking: rosbridge/foxglove port and :8080 reachable from the host;
   - (c) controller: `/dev/input/js*` is visible in the container (`jstest` or `ros2 run joy joy_node` echo). Mark it "SKIPPED – no controller attached" if none is attached; that counts as neither PASS nor FAIL.
3. **Version pins** stay in `docker/versions.env`. Add `PX4_TAG`, `PX4_MSGS_REF`, `XRCE_AGENT_REF`, `GZ_DISTRO=harmonic`, `ROS_DISTRO=jazzy`. Candidate PX4 tags documented by R1: v1.16–v1.18 (doc 04 V1). Pick one, state why in the impl report, and mark it PROVISIONAL.
4. **HUD transport is undecided** (ADR-4): install **both** `rosbridge_suite` and `foxglove_bridge` if both are available for Jazzy; `scripts/sim up --hud-bridge {rosbridge|foxglove}` (default rosbridge).
5. **Sim time:** document how Gazebo clock, ROS `use_sim_time`, and PX4 SITL lockstep are configured (input to ADR-1).
6. **Do not change PX4 failsafe parameters** in this WP. Leave them at defaults and record their values in the impl report (input to WP-04 / REQ-SAF-11).

## Acceptance criteria (r1)
AC1 clean build · AC2 1 vehicle hovers headless · AC3 `/uav_1/fmu/out/*` present · AC4 host browser reaches :8080 · AC5 host gates (a)(b)(c) reported separately. Informative: 2-instance spike (`/uav_1`, `/uav_2`).

Exclusions EXC-1..4 and REQ-TERM-1 unchanged.
