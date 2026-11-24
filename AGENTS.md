# Agent guide — drone-swarm-sim

Gazebo Harmonic + PX4 SITL + ROS 2 Jazzy drone-swarm **simulation** (Ubuntu 24.04 container on an Omarchy host). Mapping, perception observation reports, autonomy, link-loss recovery, operator HUD + Xbox control.

## Read first
`docs/README.md` → `docs/01-architecture-requirements.md` (REQ ids) → your WP brief in `handoffs/<WP-ID>/01-brief.md`.

## Hard rules
1. **Exclusions (doc 01 §1):** no payload/effector, no targeting/engagement/pursuit logic, no real-hardware deployment, no real GNSS/radio attack techniques. Simulated GPS degradation exists only to exercise detection + fallback.
2. **Vocabulary:** observations are *marked*, *dismissed*, or *re-observation requested*. Never use target/engage/eliminate/neutralize in code, UI, logs, or docs (outside the exclusion table).
3. **Safety choke point:** every setpoint (autonomy or manual) goes planner/manual → `command_arbiter` → `safety_gate` → `swarm_px4_adapter` → PX4; only the adapter talks to PX4. PX4 native failsafes stay enabled underneath. Hard: ceiling 50 m AGL, clearance 5 m. Preferred bands: leader 30–40 m, scouts 10–20 m AGL. "Manual Leader" is an app mode; PX4 stays in Offboard.
3a. **No simulator truth in autonomy** (REQ-TRUTH-1): only emulators and `swarm_eval` read Gazebo truth, `/sim/*`, or truth YAMLs.
3b. **Basis tags:** new defaults/thresholds are tagged `[ENG]` or `[OPEN]` in doc 01. Never present them as research-established. Simulation results are not real-world flight validation.
4. **Comms realism:** drone nodes never subscribe to another drone's namespace directly; inter-drone traffic goes through `swarm_comms`.
5. **Scope:** edit only the paths your brief allows. `src/swarm_interfaces` is frozen once WP-02 is accepted; changes need an amendment brief.
6. **Handoffs:** produce the artifact your stage owns (docs/templates/) in `handoffs/<WP-ID>/`. Testers don't edit code; reviewers don't edit code.

## Research & verification (anti-hallucination)
7. **Check facts against Vane before relying on them.** Before you state or build on an external fact (PX4/Gazebo/ROS 2 params, defaults, APIs, topic/message names, version behaviour, papers), check it with the local Vane engine: `python3 scripts/research/vane_query.py "<question>"` (Vane at http://127.0.0.1:3001, backed by Ollama).
   - Open at least one cited URL and confirm it backs the claim. Vane's answer alone is a lead, not proof.
   - If Vane returns no sources or contradicts you, say the fact is unverified and tag it `[OPEN]`. Don't guess.
   - In handoffs, cite the source URL for each verified fact. Use `--save docs/research/<id>.md` for research notes you want to keep.
   - If Vane is down, say so and mark the facts unverified. Don't skip the check silently.
8. **Planner (Opus) sources its planning with Vane.** Before an ADR, a work-package brief, a requirement change, or any architecture/design recommendation, the coordinator queries Vane for supporting sources (`python3 scripts/research/vane_query.py "<question>"`, default model `gemma4:12b`) rather than guiding from memory.
   - Save substantive planning research with `--save docs/research/<id>.md` and cite those source URLs in the ADR/brief that uses them.
   - Every recommendation, default, and threshold in a planning artifact is either backed by a cited source or tagged `[ENG]`/`[OPEN]`; never present an unsourced claim as research-established (ties to rule 3b).
   - Vane is a lead, not proof: open the cited URLs and confirm they support the point. If Vane returns nothing usable, say the guidance is unsourced and tag it `[OPEN]`; do not invent citations.

## Layout (planned)
- `src/<package>` — colcon workspace packages (see doc 01 §4.1)
- `docker/`, `scripts/sim`, `scripts/test_wp.sh <WP-ID>`, `scripts/tests/<wp-id>.sh`
- `docs/` planning package · `handoffs/` per-WP artifacts · `docs/adr/` decisions (WP-00)
