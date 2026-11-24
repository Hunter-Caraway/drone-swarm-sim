# ADR-6 — Localization integration (external LIO → EKF2 vs separate estimator)

- **Status:** ACCEPTED (owner, 2026-11-24) — **adopted: EKF2-local (gated GNSS) baseline FIRST** (the draft's Option C fallback), consistent with EXC-4 (detection + fallback only, not sustained GNSS-denied flight). External LIO→EKF2 (the draft's recommended primary) is **DEFERRED** to a later enhancement WP, not the initial WP-20 build.
- **Deciders:** project owner (decider); research/architecture agent (draft)
- **Requirements:** REQ-LOC-1 (LiDAR–IMU odometry + gated GNSS; integration pattern is
  this ADR), REQ-LOC-2/3/4 (confidence states, inputs, responses), REQ-LOC-5/6 (GPS
  faults tested separately; correlated estimate paths documented), REQ-SAF-11 (PX4
  native position-loss / Offboard-loss failsafes stay active underneath),
  REQ-SAF-12 (HOLD that cannot be supported → fallback)
- **Related:** ADR-5 (GPS fault injection), ADR-7 (fallback when hold unsupported),
  ADR-9 (`px4_msgs` pin), ADR-3 (map is posed by this estimate), WP-20, WP-09,
  doc 01 §8.4, doc 02 **R18** (no drop-in Jazzy/PX4 LIO package)

## Context

Baseline localization (REQ-LOC-1) is **LiDAR–IMU odometry (LIO) + gated GNSS**. Thermal
is explicitly *not* a localization input initially (a later experiment, R1/S11). The
open question is the **integration pattern**: run an external LIO node and **fuse its
output into PX4's EKF2**, so a single flight-controller estimate serves both PX4 and
autonomy; **or** run a **separate** ROS-side estimator as the authoritative pose for
autonomy while EKF2 runs its own.

Four forces shape the choice:

1. **PX4 must fly on a good estimate regardless** (REQ-SAF-11). All setpoints go through
   the adapter to PX4 in **Offboard**; PX4 needs a valid local position to hold and to
   track setpoints, and its **native** position-loss failsafe must stay active beneath
   the mission. In GNSS-degraded/denied zones (REQ-W-5, the whole point of the GPS
   scenarios), PX4 keeps a usable estimate **only** if it is given external odometry.
   This pulls strongly toward getting LIO *into* EKF2 in some form.
2. **Confidence monitoring is a first-class ROS-side product** (REQ-LOC-2/3/4): states
   `NOMINAL | DEGRADED | UNRELIABLE | RECOVERING` with reason codes, hysteresis,
   recovery dwell, residual checks, reset events — displayed on the HUD and testable
   **without Gazebo** (NFR-3). This logic lives in `swarm_localization` whatever the
   estimate source.
3. **No simulator truth** (AGENTS.md 3a / REQ-TRUTH-1): the estimator and the confidence
   monitor consume only sensed LiDAR/IMU/GNSS, never Gazebo poses or `/sim/*`.
4. **Risk R18:** there is **no drop-in Jazzy + PX4 LIO package**; the real work is glue
   (frames, time sync on sim clock, covariance, `px4_msgs` match). doc 02 records the
   fallback as "EKF2 local estimate with documented limits".

**Exclusion check (EXC-4):** simulated GNSS degradation feeds detection + fallback only;
nothing here defeats, jams, or spoofs real GNSS.

## Decision drivers

- **One estimate shared by PX4 and autonomy** (native failsafe and mission reason about
  the *same* pose) vs. the risk of two estimates diverging.
- **GNSS-denied flight capability** (can PX4 hold/track in a denied zone?).
- **Introspectability** for the REQ-LOC-2 confidence states and reason codes.
- **Integration effort / risk on Jazzy** (R18), including `px4_msgs` coupling (ADR-9).
- **Reuse of PX4's mature GNSS gating and health checks** (EKF2 GNSS control + checks).
- **Testability without Gazebo** (NFR-3).

## Options considered

### Option A — External LIO fused **into** PX4 EKF2 (external vision/odometry interface)
- **What it is:** A LIO node (e.g. FAST-LIO2 / LIO-SAM / DLIO) publishes odometry that is
  forwarded to PX4 as external vision/odometry (`px4_msgs/VehicleOdometry` on the
  `/fmu/in/vehicle_visual_odometry` topic over XRCE-DDS). EKF2 fuses it (external-vision
  control parameter) alongside **gated** GNSS (EKF2 GNSS-control + GNSS health checks).
  Autonomy reads EKF2's `vehicle_local_position` via the adapter; `swarm_localization`
  runs a **confidence monitor** over EKF2 status flags, GNSS quality, LIO freshness,
  innovations/residuals, and reset events to produce the REQ-LOC-2 states.
- **Pros:**
  - **Single authoritative estimate** for PX4 and autonomy → the native position-loss
    failsafe (REQ-SAF-11) and the mission reason about the same pose; no divergence. [ENG]
  - **GNSS-denied flight works**: with LIO feeding EKF2, PX4 can hold/track setpoints in
    denied zones. [SRC PX4-EV, PX4-EKF2]
  - **Reuses PX4's GNSS gating + health checks** (EKF2 GNSS-control bitmask, GNSS checks),
    which also underpins ADR-5/REQ-LOC-5 fault scenarios. [SRC PX4-EKF2]
  - Documents the correlated path cleanly (GNSS enters both EKF2 and the residual check),
    as REQ-LOC-6 requires. [ENG]
- **Cons:**
  - **EKF2 external-vision tuning is finicky**: frame convention (FRD/NED), time sync on
    sim clock, and covariance scaling must all line up, and parameters vary by PX4
    version. [VALIDATE] [SRC PX4-EKF2]
  - EKF2 internals are **less introspectable** than a ROS estimator for fine-grained
    reason codes — the monitor must infer state from EKF2 status/innovation outputs. [ENG]
  - Couples to the `px4_msgs`/PX4 version pin (ADR-9); `VehicleOdometry` fields must match
    the tag. [VALIDATE]
- **Sources:** https://docs.px4.io/main/en/ros2/user_guide (ROS 2 interface, topics,
  sim time, QoS); https://docs.px4.io/main/en/computer_vision/visual_inertial_odometry.html
  (external vision/odometry into EKF2); https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf
  (EKF2 external estimation, GNSS gating/checks, diagnostics).

### Option B — **Separate** ROS-side estimator as the authoritative autonomy pose
- **What it is:** LIO (optionally plus a ROS fusion/GNSS-gating node) is the authoritative
  pose for autonomy and mapping; PX4 EKF2 runs independently (GNSS + baro + IMU) only for
  its own failsafes. Confidence states are computed entirely in ROS.
- **Pros:**
  - **Maximum introspectability**: all of REQ-LOC-2/3/4 (states, reason codes, residuals,
    gating, dwell) is ROS code, unit-testable without Gazebo (NFR-3). [ENG]
  - Decoupled from EKF2 external-vision tuning. [ENG]
- **Cons:**
  - **Two estimates can diverge**: the mission flies on the ROS pose while PX4 holds on a
    *different* EKF2 pose; the native position-loss failsafe then reasons about a pose the
    mission does not use — directly in tension with REQ-SAF-11. [ENG]
  - **GNSS-denied flight is weaker**: if EKF2 is not given external odometry, PX4 loses
    position in denied zones and its failsafe fires, so controlled GNSS-denied mission
    flight is limited. [SRC PX4-EKF2]
  - More glue to reconcile the two estimates and to still feed PX4 *something* usable. [ENG]
- **Sources:** https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf;
  https://github.com/TixiaoShan/LIO-SAM; https://arxiv.org/abs/2007.00258 (LIO-SAM, S10).

### Option C — **EKF2-local only** (no external odometry) — the documented R18 fallback
- **What it is:** PX4 EKF2 with GNSS + baro + IMU; no LIO. `swarm_localization` monitors
  EKF2 outputs and marks DEGRADED/UNRELIABLE as GNSS degrades.
- **Pros:** Minimal integration risk; everything is stock PX4; fastest path to *something*
  that flies and produces confidence states for WP-09. [ENG]
- **Cons:** **No LIO means heavy drift / position loss in GNSS-denied zones** — the
  mission cannot do sustained controlled GNSS-denied flight; the confidence monitor will
  (correctly) mark UNRELIABLE sooner and more often, shrinking the usable mission. Does
  not meet REQ-LOC-1's "LiDAR–IMU odometry" baseline on its own. [ENG]
- **Sources:** https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf (GNSS-only
  EKF2 behaviour); doc 02 R18.

## Recommendation

**Primary: Option A — external LIO fused into PX4 EKF2**, with `swarm_localization`
running the REQ-LOC-2 **confidence monitor** over EKF2 status + GNSS quality + LIO health
+ residuals + reset events. This gives one estimate shared by PX4 and autonomy (keeping
REQ-SAF-11 consistent), real GNSS-denied capability, and reuse of PX4's GNSS gating/checks
for ADR-5. **Candidate LIO front-end: FAST-LIO2** (efficient iterated-EKF LIO with active
ROS 2 ports), with **LIO-SAM** (S10, factor-graph, GPS-factor support) and **DLIO** as
alternatives; the final pick is a WP-20 spike, since none is a drop-in Jazzy+PX4
package (R18). [VALIDATE]

**Fallback (R18, matches doc 02): Option C — EKF2-local**, adopted if the external-vision
integration cannot be made stable on the pinned Jazzy/PX4 combo within WP-20. Documented
limit: no sustained GNSS-denied flight; confidence monitor marks UNRELIABLE earlier, and
REQ-SAF-12 fallback (ADR-7) carries the safety case.

**Option B (separate estimator)** is held as a contingency if EKF2 external-vision tuning
proves too brittle *and* GNSS-denied flight is still required — accepting the divergence
risk and the extra glue. It is **not** the primary because it puts the native failsafe and
the mission on different estimates.

All thresholds (recovery dwell default 10 s, GNSS residual gates, covariance limits) are
`[OPEN]` here and fixed with budgets in WP-20/WP-09 against measured drift; PX4 parameter
names vary by version and are `[VALIDATE]` against the ADR-9 pin. No threshold is presented
as research-established.

## Consequences

- **Easier:** one estimate for control + mission; PX4's GNSS gating and checks are reused;
  the confidence monitor has rich EKF2 diagnostics to read.
- **Harder / to build (WP-20):** the LIO→EKF2 bridge (frames, sim-time stamping, covariance,
  `px4_msgs/VehicleOdometry`), EKF2 external-vision + GNSS-control parameter tuning, and the
  confidence monitor that infers reason codes from EKF2 + GNSS + LIO + residuals.
- **Depends on ADR-9** (`px4_msgs`/PX4 tag) and **ADR-5** (how GNSS faults are injected so
  EKF2 gating is exercised). Feeds **ADR-7** (what happens when a HOLD can't be supported).
- **R18 is partly retired early** by making the fallback explicit and by running a WP-20
  LIO spike before committing.
- **No-truth compliance:** the confidence monitor compares against EKF2/GNSS/LIO only;
  truth-vs-estimate error is computed by `swarm_eval` (REQ-TRUTH-1), never fed back.

## Open questions

- `[OPEN]/[VALIDATE]` Which LIO front-end builds and runs on the pinned ROS 2 Jazzy +
  PX4 combo, and whether its odometry rate/covariance suit EKF2 fusion (WP-20 spike, R18).
- `[OPEN]/[VALIDATE]` EKF2 external-vision + GNSS-control parameter set for the pinned PX4
  version (names/semantics vary by version — ADR-9, doc 04).
- `[OPEN]` Recovery dwell (default 10 s), GNSS-vs-odometry residual gate, covariance
  thresholds for DEGRADED/UNRELIABLE — set with budgets in WP-20/WP-09.
- `[OPEN]` Exact split of reason-code inference between EKF2 status flags and ROS-side
  logic.

## Sources

| ID | Title | URL | Backs |
|---|---|---|---|
| L1 | PX4 ROS 2 User Guide | https://docs.px4.io/main/en/ros2/user_guide | ROS 2 interface, topics, sim time, QoS (S1) |
| L2 | PX4 Visual-Inertial Odometry / external vision | https://docs.px4.io/main/en/computer_vision/visual_inertial_odometry.html | Feeding external odometry into EKF2 |
| L3 | PX4 EKF2 tuning (ecl EKF) | https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf | External estimation, GNSS gating/checks, diagnostics (S12) |
| L4 | FAST-LIO | https://github.com/hku-mars/FAST_LIO | Candidate LIO front-end (efficient iterated-EKF LIO) |
| L5 | FAST-LIO2 paper | https://arxiv.org/abs/2107.06829 | FAST-LIO2 method |
| L6 | LIO-SAM | https://github.com/TixiaoShan/LIO-SAM | Factor-graph LIO with GPS factors (alt) |
| L7 | LIO-SAM paper | https://arxiv.org/abs/2007.00258 | LiDAR–IMU factor graph (S10) |
| L8 | Direct LiDAR-Inertial Odometry (DLIO) | https://github.com/vectr-ucla/direct_lidar_inertial_odometry | Alternative ROS 2 LIO front-end |

> **Research note (AGENTS.md 7/8):** Vane was queried for LIO front-ends and PX4-EKF2
> external-odometry integration on Jazzy; its CAPTCHA-limited web search returned no usable
> sources (one query timed out, others returned none). Citations are canonical PX4 docs and
> the project repos/papers; they are **source-cited, not re-verified against the pinned
> versions** (risk R13/R18). Parameter names are version-sensitive — `[VALIDATE]`.
