# H1 Task Brief — WP-03 District world — **r1 (supersedes r0)**

- **From:** Opus → **To:** Claude Sonnet 5.5, effort medium · **Branch:** `wp/03-world` / existing `t3/implement-wp03` worktree
- **Why r1:** doc 01 v0.2 §3 changes. Read r0 for scope/process; apply these deltas.

## Deltas
1. **Flat ground plane at z = 0** (REQ-W-8). Rubble, buildings and overhangs are separate obstacle models; no terrain heightmap.
2. **GPS zone kinds:** `weak | denied | inconsistent`. `inconsistent` replaces `compromised` and covers simulated bias/drift/jumps; params `bias_m`, `drift_m_per_s`, `jump_m`, `jump_period_s`. At least one zone of each kind.
3. **Test features** (REQ-W-3/4): at least 1 **overhang** (partially collapsed floor/canopy) at a height that matters for 5 m clearance; at least 1 **low-contrast** warm POI; at least 1 POI **occluded** from some approach directions.
4. **Declared initial safe volume** (REQ-W-7): `config/initial_safe_volume.yaml` with a column over the pad spanning 0–45 m AGL, radius ≥ 6 m. It must be obstacle-free with ≥ 5 m clearance, and the test script checks this.
5. **Truth-file labelling** (REQ-TRUTH-1): put a header comment in `gps_zones.yaml` and `thermal_sources.yaml`: "SIMULATION TRUTH — emulators and swarm_eval only". `landmarks.yaml` is truth as well; the HUD learns landmarks only via observations.

## Acceptance criteria (r1)
- AC1 loads headless, no `[Err]`.
- AC2 max structure height ≤ 25 m and the ground plane is at z = 0.
- AC3 truth files and the safe-volume file are schema-valid; zone kinds are as in delta 2.
- AC4 overhang, low-contrast POI, occluded POI, and a clear safe volume are present and checked by the script.
