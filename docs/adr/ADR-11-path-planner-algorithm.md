# ADR-11 — Path planner algorithm (`swarm_planner`)

- **Status:** ACCEPTED (owner, 2026-11-24) — primary adopted: D\* Lite on a bounded 3D occupancy grid; A\* replan-from-scratch fallback retained.
- **Deciders:** project owner (decider); research/architecture agent (draft)
- **Requirements:** REQ-SAF-4 (hard 5 m clearance on **swept vehicle volume +
  pose-uncertainty margin**), REQ-SAF-8 (unknown = occupied), REQ-SAF-13 (infeasible
  routes rejected with reason, not approximated), `NavigateTo` action incl.
  **INFEASIBLE** result (§10), REQ-LL-1/5 (preloaded **return corridors** through
  verified free space), REQ-LL-6 (escort station geometry), REQ-SUC-3 (shortest
  clearance-respecting path metric for succession)
- **Related:** ADR-3 (map backend this planner consumes), ADR-8 (replan-latency budget),
  WP-21, doc 01 §4.1 (`swarm_planner`), doc 02 M4
- **New ADR:** registered in doc 01 §15 and noted at doc 02 WP-21.

## Context

`swarm_planner` turns a goal (from mission/exploration, succession, or link-loss
recovery) into a **clearance-respecting path and a verified-free-space corridor**, and
answers the `NavigateTo` action — including a definitive **INFEASIBLE** when no such path
exists (REQ-SAF-13). Three properties dominate the choice:

1. **Cheap, frequent replanning on a map that updates as the swarm senses.** The
   occupancy map grows and changes continuously (ADR-3; REQ-MAP-1/2), and **return
   corridors change** as the leader/envelope move (REQ-LL-1). Re-solving from scratch on
   every delta is the thing to avoid.
2. **Definitive infeasibility.** REQ-SAF-13 / `NavigateTo.INFEASIBLE` require a *reject*,
   not a best-effort approximation. This favours a **resolution-complete** search (a grid
   search reports "no path" definitively) over a sampling planner (which only reports
   "no solution found within budget").
3. **True 3-D clearance, including overhangs.** The world has at least one overhang
   (REQ-W-3): free space *below* a collapsed floor with occupied space *above* it. A
   single-height 2.5-D column cannot represent "free below / occupied above", so clearance
   and search must be genuinely 3-D (even if coarse), and clearance is evaluated on the
   **swept volume + pose-uncertainty margin** to 5 m (REQ-SAF-4), with **unknown treated as
   occupied** (REQ-SAF-8).

**Out of scope for this ADR:** exploration **viewpoint / frontier selection** (REQ-EXP) is
a **separate greedy layer** (doc 01 §8.2) that *chooses goals*; this ADR covers only how a
goal is turned into a safe path/corridor. **No simulator truth** (AGENTS.md 3a): the planner
consumes only the sensed occupancy map, never truth.

## Decision drivers

- **Incremental replanning cost** when occupancy deltas arrive and when the goal/corridor
  changes (the headline requirement).
- **Resolution-completeness** → definitive INFEASIBLE (REQ-SAF-13).
- **3-D clearance incl. overhangs**, swept volume + uncertainty margin, unknown = occupied.
- **Corridor output** (a tube of verified-free cells, not just a centre-line) for
  REQ-LL-1/5 and the safety gate.
- **Determinism / testability** without Gazebo (NFR-3), and a stable path metric for
  succession "closest" (REQ-SUC-3).
- **ROS 2 Jazzy availability / integration effort.**

## Options considered

### Option A — **D\* Lite** on a bounded 3-D occupancy graph
- **What it is:** Incremental heuristic search (Koenig & Likhachev) that **repairs** the
  previous solution when edge costs change, re-expanding only affected nodes — designed for
  a robot moving through partially-known terrain that updates as it senses. Run on a bounded
  3-D grid (horizontal extent = district / `R_bound`, vertical = clearance band up to the
  50 m ceiling), with obstacle inflation = (half swept volume + pose-uncertainty margin) so
  the 5 m clearance (REQ-SAF-4) is baked into edge costs; unknown cells = occupied
  (REQ-SAF-8).
- **Pros:**
  - **Incremental replanning is its entire purpose** — exactly the headline requirement;
    map deltas and goal/corridor changes are cheap to absorb. [SRC D*Lite]
  - **Resolution-complete → definitive INFEASIBLE** when the open list empties with the goal
    unreached (REQ-SAF-13, `NavigateTo.INFEASIBLE`). [SRC D*Lite, A*]
  - Deterministic → stable, testable paths and a well-defined "clearance-respecting path
    length" metric for succession (REQ-SUC-3). [ENG]
  - Corridor falls out naturally: inflate the solution path to a tube of verified-free cells
    for REQ-LL-1/5 and the gate. [ENG]
- **Cons:**
  - **3-D grid memory/time** must be bounded (resolution + altitude band + `R_bound`); a
    compact district at ~1–2 m resolution over a ~45 m band is tractable but is an ADR-8
    budget item. [ENG] [OPEN]
  - Grid-restricted motion → paths benefit from post-smoothing before execution. [ENG]
  - More incremental-bookkeeping code than plain A\*. [ENG]
- **Sources:** http://idm-lab.org/bib/abstracts/papers/aaai02b.pdf (Koenig & Likhachev,
  *D\* Lite*, AAAI 2002); https://doi.org/10.1109/TSSC.1968.300136 (Hart, Nilsson, Raphael,
  A\* admissibility, 1968).

### Option B — **A\*** / weighted-A\* on the same grid, **replan from scratch**
- **What it is:** Classic grid A\*, re-solved whenever the map or goal changes.
- **Pros:** Simplest; resolution-complete (definitive INFEASIBLE); trivial to test; same
  cost-grid / clearance / corridor machinery as Option A. [SRC A*]
- **Cons:** **Throws away prior work on every update** — wasteful at the required replan
  frequency; weighted-A\* trades optimality for speed. Fine as a baseline/fallback. [ENG]
- **Sources:** https://doi.org/10.1109/TSSC.1968.300136 (A\*, 1968).

### Option C — **Sampling-based** (RRT\*, informed-RRT\*)
- **What it is:** Random-tree planners; RRT\* is asymptotically optimal, informed-RRT\*
  focuses sampling in an ellipsoid after a first solution.
- **Pros:** Scale to continuous 3-D without a dense grid; handle high-DOF naturally. [SRC RRT*]
- **Cons:**
  - **Replanning on map updates is their weakness** — the tree invalidates when obstacles
    change; dynamic variants (RRT^X, etc.) add complexity and are less mature on ROS 2. [ENG]
  - **No definitive INFEASIBLE** — only "no solution within budget", which clashes with
    REQ-SAF-13's reject-don't-approximate rule. [ENG]
  - **Non-deterministic** paths complicate the succession path metric and testing. [ENG]
- **Sources:** https://arxiv.org/abs/1105.1186 (Karaman & Frazzoli, RRT\*, 2011);
  https://arxiv.org/abs/1404.2334 (Gammell et al., Informed RRT\*, IROS 2014).

### Option D — **Nav2 planner components** (Smac Planner + costmap inflation)
- **What it is:** Reuse the maintained ROS 2 Jazzy Nav2 stack: a costmap with an
  **inflation layer** (clearance for free), a grid planner plugin (2D A\*, Hybrid-A\*,
  State Lattice via Smac), smoother, lifecycle.
- **Pros:** Mature, Jazzy-maintained; the **inflation-layer concept** is exactly the
  clearance-margin mechanism we need; well-tested grid planners and smoothers. [SRC Nav2]
- **Cons:**
  - Nav2 is **2D / 2.5-D ground-robot oriented**; full multirotor **3-D** planning with
    overhangs, altitude bands, swept-volume + uncertainty margin is not its design focus — heavy
    to bend into this shape. [ENG]
  - Adopting the whole framework (lifecycle, behaviour trees, recovery) conflicts with the
    project's own arbiter → gate → adapter chain and the `NavigateTo`/corridor/escort
    interfaces; integration cost is high. [ENG]
- **Sources:** https://docs.nav2.org/ (Nav2); https://docs.nav2.org/configuration/packages/configuring-smac-planner.html
  (Smac planners); https://docs.nav2.org/configuration/packages/costmap-plugins/inflation.html
  (inflation layer); https://arxiv.org/abs/2003.00368 (Macenski et al., *Marathon 2* / Nav2).

## Recommendation

**Primary: Option A — D\* Lite on a bounded 3-D occupancy graph** derived from ADR-3's
map, with obstacle **inflation = half-swept-volume + pose-uncertainty margin** to enforce
the 5 m clearance (REQ-SAF-4), **unknown = occupied** (REQ-SAF-8), the solution path
inflated to a **verified-free corridor** (REQ-LL-1/5), a definitive **INFEASIBLE** when no
path exists (REQ-SAF-13), and a deterministic path-length metric for succession
(REQ-SUC-3). D\* Lite is chosen because *incremental replanning on an updating map* is the
dominant requirement and its native strength, while resolution-completeness gives the
definitive infeasibility the safety rules demand. **Borrow Nav2's inflation-layer concept**
(Option D) for the clearance cost field, but keep planning in our own D\* Lite so it fits
the `NavigateTo` / corridor / escort interfaces and the safety chain.

**Fallback: Option B — A\* / weighted-A\* replan-from-scratch** on the identical cost grid,
adopted if D\* Lite's incremental bookkeeping proves unreliable or if measured replan
frequency/map size make from-scratch search cheap enough (ADR-8). The cost-grid, clearance
inflation, corridor extraction, and INFEASIBLE logic are shared, so this swap changes only
the search core, not the interface.

**Rejected as primary:** sampling-based planners (Option C) — poor incremental replanning
and no definitive INFEASIBLE; and full Nav2 adoption (Option D) — 2-D orientation and
framework weight. **Open:** if coarse 3-D grid resolution cannot represent the overhang
geometry safely, revisit a hybrid (grid for global replan + a short-horizon sampling/
kinodynamic refinement under the overhang) — tracked below, not adopted now.

**Escort station geometry** (REQ-LL-6) and **path smoothing** are layers *on top* of the
search core (geometry + optimisation), independent of which search wins. All numeric
choices — grid resolution, altitude bounds, replan-latency budget, uncertainty-margin
value — are `[OPEN]` here and fixed in ADR-8 before WP-21 runs; none is presented as
research-established.

## Consequences

- **Easier:** cheap replanning on deltas and goal/corridor changes; definitive INFEASIBLE;
  deterministic metric for succession; corridor output for link-loss recovery and the gate.
- **Harder / to build (WP-21):** the 3-D cost grid from ADR-3 layers, inflation =
  swept-volume + uncertainty margin, D\* Lite incremental core, corridor extraction, path
  smoothing, and the `NavigateTo` action wiring.
- **Depends on ADR-3** (occupancy + unknown state) and **feeds ADR-8** (replan-latency and
  grid-size budgets) and **REQ-SUC-3** (path metric). Shares machinery with the A\* fallback.
- **No-truth compliance:** planner consumes only the sensed map; truth comparisons stay in
  `swarm_eval`.

## Open questions

- `[OPEN]` Grid resolution, altitude bounds, and replan-latency budget (ADR-8 / WP-21).
- `[OPEN]` Pose-uncertainty margin model (fixed vs localization-confidence-scaled) feeding
  the inflation radius (ties to ADR-6 confidence state).
- `[OPEN]` Whether coarse 3-D grid resolution is sufficient under the overhang, or a
  short-horizon kinodynamic/sampling refinement is needed there.
- `[OPEN]/[VALIDATE]` Whether to pull Nav2's `inflation_layer`/costmap as a library
  dependency on Jazzy or re-implement the small inflation we need.

## Sources

| ID | Title | URL | Backs |
|---|---|---|---|
| P1 | Koenig & Likhachev, *D\* Lite* (AAAI 2002) | http://idm-lab.org/bib/abstracts/papers/aaai02b.pdf | Incremental replanning on changing edge costs |
| P2 | Hart, Nilsson, Raphael, A\* (1968) | https://doi.org/10.1109/TSSC.1968.300136 | Admissible heuristic grid search; completeness |
| P3 | Karaman & Frazzoli, RRT\* (2011) | https://arxiv.org/abs/1105.1186 | Asymptotically optimal sampling planning |
| P4 | Gammell et al., Informed RRT\* (IROS 2014) | https://arxiv.org/abs/1404.2334 | Focused sampling after first solution |
| P5 | Nav2 documentation | https://docs.nav2.org/ | ROS 2 Jazzy navigation stack |
| P6 | Nav2 Smac Planner | https://docs.nav2.org/configuration/packages/configuring-smac-planner.html | 2D A\*/Hybrid-A\*/State-Lattice grid planners |
| P7 | Nav2 inflation layer | https://docs.nav2.org/configuration/packages/costmap-plugins/inflation.html | Clearance via costmap inflation |
| P8 | Macenski et al., *Marathon 2* (Nav2) | https://arxiv.org/abs/2003.00368 | Nav2 architecture/maturity |

> **Research note (AGENTS.md 7/8):** Vane was queried for D\* Lite vs A\* vs sampling
> replanning; its CAPTCHA-limited web search returned no usable sources (the query timed
> out in quality mode). Citations are the primary papers and Nav2 docs identified directly;
> they are **source-cited, not re-verified against the pinned Jazzy container** (risk R13).
