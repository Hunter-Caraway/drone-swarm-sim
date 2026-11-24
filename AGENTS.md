# Agent guide — drone-swarm-sim

Gazebo Harmonic + PX4 SITL + ROS 2 Jazzy drone-swarm **simulation** (Ubuntu 24.04 container on an Omarchy host). Mapping, perception observation reports, autonomy, link-loss recovery, operator HUD + Xbox control.

## Read first
`docs/README.md` → `docs/01-architecture-requirements.md` (REQ ids) → your WP brief in `handoffs/<WP-ID>/01-brief.md`.

## Hard rules
1. **Exclusions (doc 01 §1):** no payload/effector, no targeting/engagement/pursuit logic, no real-hardware deployment, no real GNSS/radio attack techniques. Simulated GPS degradation exists only to exercise detection + fallback.
2. **Vocabulary:** observations are *marked*, *dismissed*, or *re-observation requested*. Never use target/engage/eliminate/neutralize in code, UI, logs, or docs (outside the exclusion table).
3. **Safety choke point:** every setpoint (autonomy or manual) goes through `swarm_safety`; only `swarm_px4_adapter` talks to PX4. Ceiling 50 m, clearance 5 m, leader 30–40 m AGL, scouts 10–20 m AGL.
4. **Comms realism:** drone nodes never subscribe to another drone's namespace directly; inter-drone traffic goes through `swarm_comms`.
5. **Scope:** edit only the paths your brief allows. `src/swarm_interfaces` is frozen once WP-02 is accepted; changes need an amendment brief.
6. **Handoffs:** produce the artifact your stage owns (docs/templates/) in `handoffs/<WP-ID>/`. Testers don't edit code; reviewers don't edit code.

## Layout (planned)
- `src/<package>` — colcon workspace packages (see doc 01 §4.1)
- `docker/`, `scripts/sim`, `scripts/test_wp.sh <WP-ID>`, `scripts/tests/<wp-id>.sh`
- `docs/` planning package · `handoffs/` per-WP artifacts · `docs/adr/` decisions (WP-00)
