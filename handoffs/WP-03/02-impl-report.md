# H2 Implementation Report — WP-03 (**r1**, brief r1 supersedes r0)

- **Implementer:** Claude Sonnet 5.5 (medium) · **Branch/SHA:** `t3/implement-wp03` (r1 commit: see `git log -1`; r0 was 5a0403e)

## Changes
| Path | Change |
|---|---|
| `src/swarm_world/package.xml`, `CMakeLists.txt`, `README.md` | new ament_cmake package, installs worlds/config/schemas/tools |
| `src/swarm_world/tools/gen_world.py` | deterministic generator for the SDF (primitives only) |
| `src/swarm_world/worlds/rubble_district.sdf` | generated world `rubble_district` |
| `src/swarm_world/config/{boundary,landmarks,thermal_sources,gps_zones}.yaml` | ground-truth configs |
| `src/swarm_world/schemas/*.schema.json` | JSON-schemas (draft-07) for each config |
| `src/swarm_world/tools/check_world.py` | schema + height + lane + SDF/config consistency checks |
| `scripts/tests/wp-03.sh` | test script (static checks, generator freshness, headless gz load) |

## Design notes
- World: 3 buildings (`bld_north_block` 22 m, `bld_east_hall` 24 m, `bld_south_depot` 14 m), 4 landmarks (water tower stub, tower crane, plaza fountain, collapsed bridge), launch pad at (14,-22), ~37 rubble pieces, 24 visual-only boundary posts at R=120. Max structure height 24.0 m (≤ 25). Narrowest structure gap 16.3 m (≥ 12).
- `R_bound = 120 m` and the district polygon (±80 × ±85 m) live in `config/boundary.yaml`. Landmark/structure list in `config/landmarks.yaml`.
- Thermal: 4 `warm_poi` (308–312 K) and 3 `hot_hazard` (450–520 K). Modelled with `gz-sim-thermal-system` plugin + `<temperature>` inside each source's visual — **PROVISIONAL** (doc 04 V4). Ground truth in `config/thermal_sources.yaml`; checker verifies it matches the SDF.
- GPS zones (r0 text; superseded by r1: weak / denied / inconsistent), only in `config/gps_zones.yaml` (effect params provisional: `noise_scale`, `satellites_max`, `offset_m`, `drift_mps`).
- World plugins: Physics, UserCommands, SceneBroadcaster, Imu, NavSat. The **Sensors system is deliberately not loaded** (no sensors in this world; avoids EGL/render init errors headless). Drone/sensor WPs must add it.
- Spherical datum is fictional lat 0 / lon 0 (no real location). PX4 SITL home config is a later WP's concern.
- The SDF is generated; edit `gen_world.py` and regenerate (the test checks freshness).

## r1 deltas (brief r1) — how met → which check verifies
| Delta | How met | Verified by (`check_world.py` line in `check_world.log`) |
|---|---|---|
| 1 Flat ground plane z=0 | `ground` model is now an SDF `<plane>` (normal 0 0 1, pose 0) instead of a thick box; no heightmap; rubble/buildings/overhang are separate obstacle models | AC2 "ground is a flat plane at z = 0 (normal +Z), no heightmap" |
| 2 GPS kinds | `compromised` → `inconsistent` (params `bias_m` [e,n], `drift_m_per_s` [e,n], `jump_m`, `jump_period_s`); one zone each of weak/denied/inconsistent; schema enum + params updated | AC3 schema validation + "gps_zones have all kinds weak, denied, inconsistent" (kinds must be exactly that set; required params per kind) |
| 3a Overhang | new `ovh_collapsed_canopy` at (-24,-14): main slab soffit 8.5 m / top 9.0 m (+ a dropped chunk soffit 6 m). Nothing fits beneath with 5 m margins; a scout at 10 m AGL clears the top by 1 m (<5 m). Declared in `landmarks.yaml:overhangs` | AC4 "overhang … forces 5 m clearance reasoning" (soffit ≤ 10 m, top < 15 m; config vs SDF within 0.3 m) |
| 3b Low-contrast POI | `th_poi_05` 297 K (4 K over `ambient_reference_k` 293 K **[OPEN]**), `contrast: low`; others ≥ 15 K | AC4 "low-contrast warm POI present" (0<dT≤5 for low, ≥12 for normal) |
| 3c Occluded POI | `th_poi_06` under the canopy (walls W and N, open S/E), `visibility: partially_occluded`, `occluder: ovh_collapsed_canopy` | AC4 line-of-sight ray test from 72 bearings on a 25 m ring at 15 m AGL against all collision boxes: blocked from 39/72, must be 15–85 % |
| 4 Initial safe volume | `config/initial_safe_volume.yaml` + schema: cylinder over pad (14,-22), r = 8 m, 0–45 m AGL, clearance 5 m. Rubble keep-out around pad raised 10→18 m so nearest obstacle is 9.1 m outside the column | AC3 schema; AC4 "initial safe volume … obstacle-free with >= 5.0 m clearance" (every obstacle's AABB, thermal sources, no GPS-zone overlap, inside R_bound, ≤ 50 m ceiling) |
| 5 Truth labels | first line of `gps_zones.yaml`, `thermal_sources.yaml`, `landmarks.yaml`: "SIMULATION TRUTH — emulators and swarm_eval only (REQ-TRUTH-1)…" | AC3 "…yaml carries the SIMULATION TRUTH header" ×3 |

`scripts/tests/wp-03.sh` additionally greps the checker output for each of these evidence lines, so a silently skipped check fails the script. Other r1 edits: `thermal_sources.yaml` gained `ambient_reference_k`, `contrast`, `visibility`, `occluder`; `landmarks.yaml` gained `overhangs`; 2 new thermal sources (now 6 warm POI + 3 hazards); generated SDF regenerated.

### r1 AC results (Docker, `ros:jazzy-ros-base` + gz-harmonic, `bash scripts/tests/wp-03.sh`) — RESULT: PASS
- AC1: `gz sdf -k` Valid; `gz sim -s -r --iterations 1000` exit 0, no `[Err]`.
- AC2: max structure height 24.00 m ≤ 25; ground plane at z=0.
- AC3: 5/5 configs schema-valid; zone kinds weak/denied/inconsistent; 3 truth headers present.
- AC4: overhang, low-contrast POI, occluded POI (39/72 bearings blocked), safe volume clear — all PASS.

### Verification notes (AGENTS rule 7)
Vane was queried for the SDF `<plane>` ground geometry; the query timed out (no answer, no sources), so that fact is **unverified [OPEN]** from Vane. Empirically, `gz sdf -k` reports Valid and gz sim loads with no `[Err]` in Harmonic. Occlusion ray test is a geometric proxy on collision AABBs (exact for the unrotated boxes used), not a thermal-camera render; thermal `<temperature>` semantics remain PROVISIONAL (doc 04 V4). Thresholds (low ≤ 5 K, normal ≥ 12 K, 25 m/15 m AGL ring, 15–85 %) and the 293 K ambient are `[ENG]`/`[OPEN]` choices, not research-established.

## Deviations from brief
none.

## Known gaps / risks
- Thermal rendering (`<temperature>` semantics, thermal camera response) not exercised; needs a rendering/sensors run (doc 04 V4, risk R3). Only verified that the Thermal system loads for the thermal models.
- `jsonschema` was not installed in the test image; `check_world.py` falls back to a built-in subset validator (uses `jsonschema` if present). Schemas use only type/required/enum/pattern/min/max/items/additionalProperties.
- Rubble and collapsed slabs are static primitives; no mesh detail.
- Height check uses axis-aligned bounds of rotated collision shapes (slightly conservative).

## Test instructions for the test runner
Image used by me: `ros:jazzy-ros-base` + `gz-harmonic` (8.15.0 / Harmonic) from packages.osrfoundation.org, plus `python3-yaml`. Run exactly, from repo root, in a container with that setup:
```bash
docker run --rm -v "$PWD":/ws -w /ws ros:jazzy-ros-base bash -c '
  apt-get update -qq && apt-get install -y -qq wget gnupg python3-yaml &&
  wget -q https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg &&
  echo "deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable noble main" > /etc/apt/sources.list.d/gazebo-stable.list &&
  apt-get update -qq && apt-get install -y -qq gz-harmonic &&
  LOG_DIR=/tmp/wp03 bash scripts/tests/wp-03.sh'
```
Result observed: `RESULT: PASS`, `gz sim exit code: 0`, no `[Err]`, `Valid.` from `gz sdf -k`, Thermal system loaded per thermal model.

| AC # | How it is checked (script step / log file) | Expected evidence |
|---|---|---|
| 1 | `gz sim -v 4 -s -r --iterations 1000` → `$LOG_DIR/gz_sim.log` | exit 0; "ok: no [Err] in gz sim log" |
| 2 | `check_world.py` → `check_world.log` | "max structure height 24.00 m <= 25.0 m" |
| 3 | `check_world.py` schema step | 5× "validates against schemas/..."; kinds; truth headers |
| 4 | `check_world.py` AC4 section | see r1 table above |
