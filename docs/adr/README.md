# Architecture Decision Records (ADRs)

This directory holds the architecture decision records for drone-swarm-sim. ADRs
capture a single significant decision each: the context, the options weighed, the
choice, and the consequences. They are the durable record behind the `ADR-n`
references scattered through [`docs/01-architecture-requirements.md`](../01-architecture-requirements.md)
(see §15) and [`docs/02-execution-plan.md`](../02-execution-plan.md).

## Status lifecycle

`PROPOSED` → `ACCEPTED` → (`DEPRECATED` | `SUPERSEDED by ADR-n`).

The project **owner is the decider**. Research/architecture agents draft ADRs in
`PROPOSED` state; an ADR only moves to `ACCEPTED` by owner decision (recorded as
an H5 decision record per the agent schedule). A `PROPOSED` ADR documents a
recommendation and its evidence — it does **not** authorise implementation.

## Format

ADRs here use a MADR-ish layout (see [`template.md`](template.md)):

1. **Title** — `ADR-n — <decision>`
2. **Status** — one of the lifecycle values above, plus date.
3. **Context** — the forces at play: requirements (cite `REQ-*`), constraints,
   the hard rules from `AGENTS.md` that bind the decision (esp. rule 3a
   no-simulator-truth, exclusions §1).
4. **Decision drivers** — the criteria options are judged against.
5. **Options considered** — each with pros, cons, and **cited source URLs**.
6. **Recommendation** — the proposed choice **and a fallback**.
7. **Consequences** — what becomes easier/harder; follow-on work; links to WPs.
8. **Open questions** — what is still unresolved, tagged `[OPEN]`.
9. **Sources** — the URLs actually used, with one line on what each backs.

## Evidence discipline (AGENTS.md rules 3b, 7, 8)

Every default, threshold, or factual claim is either backed by a **cited source
URL** or tagged `[ENG]` (engineering inference) / `[OPEN]` (unresolved). Nothing
unsourced is presented as research-established. Simulation results are never
real-world flight validation.

Research for these ADRs was attempted through the local Vane engine
(`scripts/research/vane_query.py`, rule 8). Vane's general web search is
CAPTCHA-limited (Bing/GitHub/arXiv only) and returned little usable material on
these topics, so most citations are to **canonical official documentation and
peer-reviewed papers** that the author could identify and reason about directly.
These URLs are cited but **not independently re-verified against the pinned tool
versions** — treat them as "source-cited", not "confirmed", exactly as doc 01's
basis-tag convention requires. Version-specific confirmation is a WP-00 / doc 04
task (risk R13).

## Index

| ADR | Title | Status | Owns decision for |
|---|---|---|---|
| ADR-1 | Sim-time scheme | _not yet drafted_ | ROS/Gazebo/PX4 clock |
| ADR-2 | Comms model parameters | _not yet drafted_ | §9.1 link model |
| ADR-3 | [Map backend](ADR-3-map-backend.md) | **PROPOSED** | REQ-MAP-1 |
| ADR-4 | HUD transport (rosbridge vs foxglove_bridge) | _not yet drafted_ | §2, REQ-HUD-10 |
| ADR-5 | GPS fault injection method | _not yet drafted_ | REQ-LOC-5 |
| ADR-6 | [Localization integration](ADR-6-localization-integration.md) | **PROPOSED** | REQ-LOC-1 |
| ADR-7 | Fallback when hold unsupported / vehicle failure | _not yet drafted_ | REQ-SAF-12 |
| ADR-8 | Performance budgets | _not yet drafted_ | §12 |
| ADR-9 | PX4 / XRCE / `px4_msgs` version pin | _not yet drafted_ | §2 |
| ADR-10 | Container runtime + GPU path | _not yet drafted_ | §2 |
| ADR-11 | [Path planner algorithm](ADR-11-path-planner-algorithm.md) | **PROPOSED** | REQ-SAF-4, REQ-SAF-13, `swarm_planner` |

ADR-11 is new (added with this batch); it is registered in doc 01 §15 and noted
in doc 02 (WP-21).
