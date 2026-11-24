# H4 Review & Feedback Packet — WP-03 (brief r1) → Opus

- **Reviewer:** Claude Opus (high) — substituting for Codex Luna per owner decision (`f20b167`) · **Reviewed SHA:** `2769464` (impl at `fe40242`, test report + logs at `2769464`)

## Verdict: ACCEPT
All four r1 acceptance criteria re-derive to PASS from the raw log, the diff stays inside the WP-03 file scope, and exclusions/vocabulary/REQ-TRUTH-1/basis-tags are clean. Only nits remain (uncaptured gz-sim log, a dead variable, branch-behind-master housekeeping); none block merge.

## AC matrix
| AC # | Tester said | Reviewer verdict (from raw logs) | Agree? | Note |
|---|---|---|---|---|
| AC1 loads headless, no `[Err]` | PASS | **PASS** | ✓ | `wp03_docker.log:2748` `Valid.` (gz sdf -k); `:2749` `gz sim exit code: 0`; `:2750` `ok: no [Err] in gz sim log`. Evidence is the script's own echoed grep result — the verbose `gz_sim.log` was written inside the `--rm` container and not captured, so the sim log lines are not independently inspectable. Exit code + deterministic grep make PASS sound; see finding #1. |
| AC2 max height ≤ 25 m & ground z = 0 | PASS | **PASS** | ✓ | `:2721` `max structure height: 24.00 m (bld_east_hall)`; `:2722` `… 24.00 m <= 25.0 m`; `:2723` `ground is a flat plane at z = 0 (normal +Z), no heightmap`. Confirmed in SDF: `ground` model has `<plane><normal>0 0 1</normal>`, no `<pose>` (→ z=0), 0 `<heightmap>` elements. |
| AC3 truth + safe-volume schema-valid; zone kinds | PASS | **PASS** | ✓ | `:2711–2715` all five configs validate; `:2716` kinds exactly `weak/denied/inconsistent` (no `compromised`); `:2717–2719` three SIMULATION TRUTH headers. Per-kind effect params present (schema + semantic check): `weak`→`noise_scale`,`satellites_max`; `denied`→`{}`; `inconsistent`→`bias_m`,`drift_m_per_s`,`jump_m`,`jump_period_s`. One zone of each kind. |
| AC4 overhang + low-contrast POI + occluded POI + clear safe volume | PASS | **PASS** | ✓ | `:2724` overhang soffit 8.5 m / top 9.0 m; `:2725` low-contrast `th_poi_05` (297 K, dT=4 K); `:2726` `th_poi_06` blocked 39/72 bearings; `:2727` occluded OK; `:2728` nearest obstacle 9.1 m (rubble_20); `:2729` safe volume r=8 m, 0–45 m AGL clear ≥ 5 m. |

**Overall:** 4/4 PASS; reviewer agrees with tester on every AC.

## r1 delta verification (brief r1 §Deltas)
| Delta | Implemented? | Evidence |
|---|---|---|
| 1 Flat ground plane z=0, separate obstacle models | ✓ | SDF `ground` = `<plane>` normal `0 0 1`, no pose, no heightmap; buildings/rubble/overhang are separate `<model>`s. |
| 2 GPS kinds `weak/denied/inconsistent` + `bias_m`/`drift_m_per_s`/`jump_m`/`jump_period_s`, ≥1 each | ✓ | `gps_zones.yaml`: `gz_weak_north`, `gz_denied_south`, `gz_inconsistent_east` (all four params on the inconsistent zone); schema enum + semantic per-kind check. |
| 3a Overhang relevant to 5 m clearance | ✓ | `ovh_collapsed_canopy` at (-24,-14): principal slab soffit 8.5 m / top 9.0 m; nothing fits beneath with 5 m margins, overflight at 10 m scout band clears top by only 1 m. |
| 3b Low-contrast warm POI | ✓ | `th_poi_05` 297 K, dT=4 K over 293 K ambient, `contrast: low`. |
| 3c Occluded POI | ✓ | `th_poi_06` under canopy (walls W + N), `visibility: partially_occluded`, `occluder: ovh_collapsed_canopy`; 39/72 bearings blocked (54 %, in [15,85] %). |
| 4 `initial_safe_volume.yaml` column over pad, 0–45 m AGL, r ≥ 6 m, obstacle-free ≥ 5 m + schema | ✓ | Cylinder at pad (14,-22), r=8 m, 0–45 m AGL, min_clearance 5 m; nearest obstacle 9.1 m; schema `initial_safe_volume.schema.json` present and valid. |
| 5 SIMULATION TRUTH headers on gps_zones / thermal_sources / landmarks | ✓ | First-line header on all three (`:2717–2719`). |

## Findings
| # | Severity | File:line | REQ id | Finding | Suggested fix |
|---|---|---|---|---|---|
| 1 | minor (test-adequacy) | `scripts/tests/wp-03.sh:34` | AC1 / REQ-W (loads) | `gz sim` verbose output is redirected to `$LOG_DIR/gz_sim.log` inside the `--rm` container and never copied to `handoffs/WP-03/logs/`. AC1 "no `[Err]`" therefore rests only on the script's own echoed grep line, not on an independently inspectable sim log. The grep is deterministic and exit code was 0, so the verdict stands, but a reviewer cannot audit the sim log content. | Point `LOG_DIR` at `handoffs/WP-03/logs/` (or `docker cp` the log out / mount it) so `gz_sim.log` is committed with the run. |
| 2 | nit | `src/swarm_world/tools/check_world.py:352` | — | `blockers = [b for b in models[occ]["boxes"]]` is a dead variable; the occlusion test actually ray-casts against `others` (all obstacle boxes), which is the correct, more realistic behaviour. Harmless but misleading. | Remove the unused `blockers` line. |
| 3 | nit (housekeeping) | branch `t3/implement-wp03` | — | Branch is behind `master` (master has `6d6b162`, `e1784ec` not merged). Consequently `git diff master..HEAD` shows unrelated deltas in `docs/03-agent-schedule.md` and `handoffs/WP-02/03-test-report.md` that WP-03 did **not** author — they are purely the master-ahead gap. The WP-03 authored commits (`5a0403e`, `fe40242`, `2769464`) touch only in-scope paths. | Opus: update the branch from master (or merge) before/at merge; no implementer action. |
| 4 | nit (doc) | `docs/01-architecture-requirements.md` REQ-W-8 | REQ-W-8 | REQ-W-8 ground plane carries `[ENG; confirm]`; this WP empirically confirms the `<plane>` ground loads (`gz sdf -k` → `Valid.`, clean 1000-iter sim). | Opus may flip REQ-W-8 to confirmed-empirically. |

No blocker or major findings.

## Compliance checks
- [x] **Diff within brief file scope** — authored commits touch only `src/swarm_world/**`, `scripts/tests/wp-03.sh`, `handoffs/WP-03/**`. `src/swarm_interfaces` (frozen) untouched. (The out-of-scope paths in `git diff master..HEAD` are the master-ahead artifact of finding #3, not WP-03 edits.)
- [x] **All motion paths go through `swarm_safety`; PX4 only via adapter** — N/A for this WP (world assets + configs only; no nodes, no setpoints, no PX4 access).
- [x] **Exclusions EXC-1..4 respected** — no payload/effector, no targeting/pursuit, no real-hardware/radio, no real GNSS attack; GPS zones are simulated detection/fallback input only (`gps_zones.yaml` header states EXC-4 intent).
- [x] **Vocabulary check (REQ-TERM-1) clean** — `grep -niE "target|engage|eliminate|neutralize"` over authored files: no hits in code/config/docs (only matches are systemd `*.target` paths inside the apt-install portion of `logs/wp03_docker.log`, not project vocabulary).
- [x] **REQ-TRUTH-1** — truth confined to truth YAMLs: `gps_zones.yaml`, `thermal_sources.yaml`, `landmarks.yaml` all carry the header; model poses/temperatures live in the SDF (the simulator's own input) and the headered YAMLs. `boundary.yaml` and `initial_safe_volume.yaml` correctly carry **no** truth header — boundary/pad/initial safe volume are manifest-declared operational knowledge admissible to autonomy (REQ-ENV-6), not sensed truth. No autonomy/HUD code exists in this WP to read truth.
- [x] **Params documented, defaults match doc 01 or deviation recorded** — `R_bound=120`, max height ≤25, pad near origin, kinds set all match doc 01 §3. Impl report "Deviations: none"; confirmed.

## Basis-tag result — PASS
- Thermal temperatures (warm_poi 308–312 K, low POI 297 K, hazards 450–520 K) flagged **PROVISIONAL (doc 04 V4)** in `thermal_sources.yaml` and impl report — not presented as research-established. ✓
- 293 K ambient reference tagged **[OPEN]** in `thermal_sources.yaml` comment and impl report. ✓
- Contrast/occlusion/clearance thresholds (low ≤5 K, normal ≥12 K, 25 m ring @ 15 m AGL, 15–85 % blocked band, overhang soffit/top gates) flagged **[ENG]/[OPEN]** in the impl report verification notes. ✓
- No simulation result is presented as real-world flight validation. ✓

## Known-gap adjudication (from impl report §Known gaps)
1. **Occlusion = geometric AABB ray proxy, not a thermal render** — *Acceptable, not a finding.* This is a world-authoring WP; thermal-camera response is explicitly deferred (doc 04 V4, risk R3). The proxy is deterministic and discriminating (removing occluders drops below the 15 % floor → FAIL). Disclosed.
2. **SDF `<plane>` / ground-plane fact was `[OPEN]` (Vane timed out)** — *Resolved to **CONFIRMED**; not a finding.* I re-queried Vane (AGENTS rule 7): it again returned **no sources**, so Vane cannot corroborate from docs. However `gz sdf -k` returns `Valid.` (`:2748`) and a full 1000-iteration headless `gz sim` run exits 0 with no `[Err]` (`:2749–2750`) in Harmonic 8.15.0 — `gz sdf -k` behaviour empirically confirms `<plane>` is a valid `<geometry>` type and that the normal `0 0 1`, zero-pose plane loads as flat ground at z=0. Recommend REQ-W-8 be marked confirmed-empirically (finding #4).
3. **`gz_sim.log` not saved; AC1 rests on echoed lines** — *Minor finding #1* (test-adequacy). Verdict stands but capture it next run.
4. **`jsonschema` absent in test image → mini_validate subset used** — *Acceptable, disclosed.* Schemas use only type/required/enum/pattern/min-max/items/additionalProperties, all covered by the fallback. Optionally install `jsonschema` in the WP-01 image for full draft-07 coverage.

## Test adequacy
Strong overall. The checker would fail if a feature were broken: height check reads SDF collision bounds (spot-checked: bld_east_hall top=24.00 m matches config within 0.6 m); occlusion requires blocked fraction in [0.15,0.85] (full-enclose or removed-occluder both fail); low-contrast enforces 0<dT≤5 for `low` and ≥12 for `normal` (consistency, not just a flag); overhang cross-checks config vs SDF within 0.3 m; safe-volume checks every obstacle AABB, thermal sources, GPS-zone overlap, R_bound and 50 m ceiling; generator-freshness (`diff gen_world.py | SDF`) guards drift; and `wp-03.sh`'s `need()` greps assert each evidence line so a silently-skipped check fails the script. **Weakest point:** AC1 — the only AC resting on an uncaptured log (finding #1); and AC1 does not exercise sensors/rendering (correctly out of scope here).

## Interpretation of failures / anomalies
- Run is deterministic (single run, exit 0, `RESULT: PASS` at `:2730` and `:2751`). No flakiness indicators.
- Tester anomaly `update-alternatives: … automake.1.gz …` (`:2317–2318`) is a benign apt man-page symlink warning during install; no bearing on any AC.
- Tester's own note that `gz_sim.log` was not captured is accurate and is the basis for finding #1.

## Recommended revision items (if REVISE)
N/A — verdict is ACCEPT. The nits above (findings #1–#4) are optional cleanups; none require a revision loop. If Opus wants them folded in before merge they are small, but they do not gate acceptance.

## Questions for Opus / user
- Confirm it is acceptable to merge with AC1's `gz_sim.log` uncaptured this round (finding #1), with capture added as a standing requirement for later sim-running WPs (where a verbose log matters more).
- REQ-W-8 `[ENG; confirm]` → confirmed-empirically: your call to update doc 01.
