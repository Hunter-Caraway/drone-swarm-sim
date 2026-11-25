#!/usr/bin/env bash
# WP-P1 tests: prototype autonomy (supervisor + coordinated patrol). Non-interactive. Run via `scripts/test_wp.sh WP-P1`
# (needs docker image drone-swarm-sim:dev: `scripts/sim build`). Prints RESULT lines; exits 0 (the dispatcher fails on any FAIL).
set -uo pipefail
ROOT="${WP_ROOT:?}"; L="${WP_LOGDIR:?}"; REL="${L#"$ROOT"/}"
export SIM_CONTAINER="${SIM_CONTAINER:-drone-swarm-sim-wpp1}"
export SIM_WORK; SIM_WORK="$(mktemp -d "${TMPDIR:-/tmp}/wpp1-sim.XXXXXX")"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"; C="$SIM_CONTAINER"; BASE=e7a4323
. "$ROOT/scripts/tests/lib_wait.sh"     # WP-23 shared waits + DDS transport args
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; }
cleanup() {
  docker run --rm -v "$SIM_WORK:/w" "$IMG" bash -c 'rm -rf /w/* /w/.[!.]*' >/dev/null 2>&1
  "$SIM" down >/dev/null 2>&1; rmdir "$SIM_WORK" 2>/dev/null
}
trap cleanup EXIT
find "$L" -maxdepth 1 -type f ! -name runner.log ! -name 'run*_*' -delete 2>/dev/null; true
docker image inspect "$IMG" >/dev/null 2>&1 || { for a in AC1 AC2 AC3 AC4; do r $a FAIL none "no image $IMG; run scripts/sim build"; done; exit 0; }
"$SIM" down >/dev/null 2>&1

# --- AC1: unit + node tests (no simulator), then the evaluation-side clearance check of the planned patrol -----------------------------
docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'source /opt/ros/jazzy/setup.bash
   colcon --log-base /tmp/l build --base-paths /repo/src/swarm_interfaces --build-base /tmp/b --install-base /tmp/i || exit 1
   source /tmp/i/setup.bash; cd /repo/src/swarm_agent && python3 -m unittest discover -s test -v' >"$L/ac1_unit.log" 2>&1
URC=$?
[ $URC = 0 ] && grep -q '^OK' "$L/ac1_unit.log" && ! grep -qE 'skipped|FAILED' "$L/ac1_unit.log" \
  && r AC1 PASS ac1_unit.log "$(grep -E '^Ran ' "$L/ac1_unit.log"): geometry fence/band/8 m, follower vs gate rules, supervisor, nodes, launch defaults" \
  || r AC1 FAIL ac1_unit.log "rc=$URC"
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" python3 /repo/scripts/tests/wp_p1_clearance_check.py plan \
  >"$L/eval_clearance_plan.log" 2>&1 && grep -qx CLEARANCE_OK "$L/eval_clearance_plan.log" \
  && r EVAL_PLAN_CLEARANCE PASS eval_clearance_plan.log "planned routes >= 5.5 m from every world collision box (evaluation only)" \
  || r EVAL_PLAN_CLEARANCE FAIL eval_clearance_plan.log

# --- static rules: vocabulary (rule 2), no sim truth (3a), frozen interfaces (5), no PX4 access (3), gate logic untouched --------------
A="$ROOT/src/swarm_agent"
{ if grep -rniE "target|engag|eliminat|neutraliz" "$A" -I --exclude-dir=__pycache__; then echo "vocab: HITS"; else echo "vocab: clean"; fi
  if grep -rnE "/sim/|/eval/|gazebo_msgs|ground_truth|gz\.msgs|\.sdf|swarm_world/worlds|gps_zones|thermal_sources|landmarks\.yaml" "$A/swarm_agent" "$A/launch" "$A/config"; then echo "truth-lint: HITS"; else echo "truth-lint: clean"; fi
  if grep -rnE "px4_msgs|fmu/|cmd/setpoint_gated" "$A/swarm_agent" "$A/launch"; then echo "px4-lint: HITS"; else echo "px4-lint: clean"; fi
  if grep -rnE "create_(publisher|subscription)\([^)]*['\"]/" "$A/swarm_agent"; then echo "namespace-lint: HITS"; else echo "namespace-lint: clean"; fi
  if [ -z "$(git -C "$ROOT" status --porcelain -- src/swarm_interfaces)" ] && git -C "$ROOT" diff --quiet $BASE -- src/swarm_interfaces; then echo "interfaces: unchanged since $BASE"; else echo "interfaces: CHANGED"; fi
  RO="src/swarm_safety src/swarm_px4_adapter src/swarm_operator src/swarm_bringup src/swarm_world config"
  if [ -z "$(git -C "$ROOT" status --porcelain -- $RO)" ] && git -C "$ROOT" diff --quiet $BASE -- $RO; then echo "read-only packages: unchanged since $BASE"; else echo "read-only packages: CHANGED"; fi
} >"$L/lint.log" 2>&1
[ "$(grep -cE '^(vocab: clean|truth-lint: clean|px4-lint: clean|namespace-lint: clean|interfaces: unchanged.*|read-only packages: unchanged.*)$' "$L/lint.log")" = 6 ] \
  && r LINT PASS lint.log || r LINT FAIL lint.log
# repo-wide scan is informational (as in WP-10): docs/ is outside this package's scope; FAIL only if a hit is in a file this package owns
if bash "$ROOT/scripts/check_vocabulary.sh" >"$L/lint_repo_vocab.log" 2>&1; then r REPO_VOCAB INFO lint_repo_vocab.log "clean"
elif grep -qE '^FORBIDDEN: (src/swarm_agent|scripts/)' "$L/lint_repo_vocab.log"; then r REPO_VOCAB FAIL lint_repo_vocab.log "hit in WP-P1 files"
else r REPO_VOCAB INFO lint_repo_vocab.log "hit(s) outside WP-P1 scope; see log"; fi

# --- SITL: 3 vehicles; the driver launches swarm_agent p0_demo and runs AC2, AC3, AC4, LAND in one flight -----------------------------
fail_all() { docker logs "$C" >"$L/sim_container.log" 2>&1; for a in AC2 AC3 AC4; do r $a FAIL "$1" "$2"; done; exit 0; }
"$SIM" up --swarm >"$L/up.log" 2>&1 || fail_all up.log "sim up failed"
sim_wait_swarm 300 >"$L/wait_swarm.log" 2>&1 || fail_all wait_swarm.log "swarm did not become usable"
"$SIM" exec "cd /work/ws && colcon build --packages-select swarm_safety swarm_operator swarm_agent" >"$L/build.log" 2>&1 \
  || fail_all build.log "package build failed"
timeout 1200 "$SIM" exec "PYTHONUNBUFFERED=1 python3 -B /opt/swarm_repo/src/swarm_agent/test/sitl_wp_p1.py /work/logs" >"$L/flight.log" 2>&1; FRC=$?
for f in p0_demo_launch.log wp_p1_trace.csv wp_p1_safety_events.csv wp_p1_evidence.json px4_0.log px4_1.log px4_2.log; do
  docker cp "$C:/work/logs/$f" "$L/$f" 2>/dev/null; done
docker logs "$C" >"$L/sim_container.log" 2>&1
ac() { grep -qx "$1_OK" "$L/flight.log"; }
ac AC2 && r AC2 PASS flight.log "3 vehicles armed/took off/patrolled >= 60 s in band, MISSION, all gated setpoints PASS (wp_p1_trace.csv)" || r AC2 FAIL flight.log "driver_rc=$FRC"
ac AC3 && r AC3 PASS flight.log "MANUAL_LEADER pauses leader patrol, manual flies it through the gate, scouts continue, resume rejoins" || r AC3 FAIL flight.log "driver_rc=$FRC"
ac AC4 && r AC4 PASS flight.log "leader: agent killed -> gate HOLD, gate killed -> watchdog -> PX4 Hold; scout mid-patrol: relay killed -> HOLD_FAILED -> adapter latch -> PX4 Hold" || r AC4 FAIL flight.log "driver_rc=$FRC"
ac LAND && r LAND PASS flight.log || r LAND FAIL flight.log
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" python3 /repo/scripts/tests/wp_p1_clearance_check.py trace "/repo/$REL/wp_p1_trace.csv" \
  >"$L/eval_clearance_trace.log" 2>&1 && grep -qx CLEARANCE_OK "$L/eval_clearance_trace.log" \
  && r EVAL_FLOWN_CLEARANCE PASS eval_clearance_trace.log "every flown sample above 9 m AGL >= 5.5 m from world collision boxes (evaluation only)" \
  || r EVAL_FLOWN_CLEARANCE FAIL eval_clearance_trace.log
shm="$(sim_shm_leftovers)"; echo "fastdds shm files: ${shm:-none}" >"$L/dds_shm.log"
[ -z "$shm" ] && r DDS_SHM PASS dds_shm.log || r DDS_SHM FAIL dds_shm.log
sim_battery_report "$L" >"$L/battery_report.log"; BRC=$?
[ $BRC = 0 ] && grep -qE 'vehicle_restarts=0 recovery_failed=0 ' "$L/battery_report.log" \
  && r BATTERY_CLEAN PASS battery_report.log "$(head -1 "$L/battery_report.log")" || r BATTERY_CLEAN FAIL battery_report.log
exit 0
