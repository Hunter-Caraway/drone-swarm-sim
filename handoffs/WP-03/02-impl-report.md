# H2 Implementation Report — WP-03 (brief r0)

- **Implementer:** Claude Sonnet 5.5 (medium) · **Branch/SHA:** `t3/implement-wp03` (SHA in commit; see `git log -1`)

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
- GPS zones: weak / denied / compromised, only in `config/gps_zones.yaml` (effect params provisional: `noise_scale`, `satellites_max`, `offset_m`, `drift_mps`).
- World plugins: Physics, UserCommands, SceneBroadcaster, Imu, NavSat. The **Sensors system is deliberately not loaded** (no sensors in this world; avoids EGL/render init errors headless). Drone/sensor WPs must add it.
- Spherical datum is fictional lat 0 / lon 0 (no real location). PX4 SITL home config is a later WP's concern.
- The SDF is generated; edit `gen_world.py` and regenerate (the test checks freshness).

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
| 3 | `check_world.py` schema step | 4× "validates against schemas/..." |
