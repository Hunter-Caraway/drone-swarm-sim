#!/usr/bin/env bash
# WP-05 test: swarm_safety (arbiter + gate). Non-interactive; exits non-zero on any AC failure.
# Prints `RESULT <id> <PASS|FAIL|SKIPPED|INFO> <log> [note]` lines consumed by scripts/test_wp.sh.
# Runs on the docker host (image drone-swarm-sim:dev: `scripts/sim build`):
#   1. `wp-05.sh --unit` inside a throwaway container: build, AC1-AC4, typed chain, lint, AC5 stand-in ROS graph.
#   2. AC5 against PX4 SITL: `scripts/sim up --swarm`, swarm_safety chain on uav_2, test/sitl_ac5_check.py.
#      WP05_SKIP_SITL=1 skips step 2 (reported SKIPPED, never PASS).
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOGDIR="${WP_LOGDIR:-$ROOT/handoffs/WP-05/logs}"; mkdir -p "$LOGDIR"
rel() { echo "${1#$ROOT/}"; }
FAILED=0
emit() { echo "$@"; [ "$3" != FAIL ] || FAILED=1; }
export SIM_CONTAINER="${SIM_CONTAINER:-drone-swarm-sim-wp05}"
. "$ROOT/scripts/tests/lib_wait.sh"     # WP-23 shared waits + DDS transport args
group_gone() { ! kill -0 -- "-$1" 2>/dev/null; }

unit() {
  cd "$ROOT"
  export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
  set +u; source /opt/ros/jazzy/setup.bash; set -u
  WS=/tmp/wp05_ws; rm -rf "$WS"; mkdir -p "$WS"
  L="$LOGDIR/00_build.log"
  if ! colcon --log-base "$WS/log" build --base-paths src/swarm_interfaces src/swarm_safety \
        --build-base "$WS/build" --install-base "$WS/install" >"$L" 2>&1; then
    emit RESULT BUILD FAIL "$(rel "$L")" colcon build failed; return
  fi
  emit RESULT BUILD PASS "$(rel "$L")"
  set +u; source "$WS/install/setup.bash"; set -u

  pt() { # id logfile pytest-args...
    local id="$1" log="$2"; shift 2
    python3 -m pytest -p no:cacheprovider -q -rs "$@" >"$log" 2>&1
    local rc=$?; local sum; sum="$(tail -n1 "$log")"
    if [ $rc -eq 0 ] && ! grep -q 'skipped' <<<"$sum"; then emit RESULT "$id" PASS "$(rel "$log")" "$sum"
    else emit RESULT "$id" FAIL "$(rel "$log")" "$sum"; fi
  }
  T=src/swarm_safety/test
  pt AC1 "$LOGDIR/ac1_rules.log" $T/test_rules.py
  pt AC2 "$LOGDIR/ac2_property.log" $T/test_properties.py
  pt AC3-AC4 "$LOGDIR/ac3_ac4_arbiter_gate.log" $T/test_arbiter_gate.py
  pt TYPED-CHAIN "$LOGDIR/typed_chain.log" $T/test_typed_chain.py

  # lint: REQ-TERM-1 vocabulary (this WP's paths + repo-wide) and rule 3a (no truth) on this WP's paths.
  L="$LOGDIR/lint.log"
  { if grep -rniE "target|engag|eliminat|neutraliz" src/swarm_safety -I; then echo "vocab(WP-05 paths): HITS"; else echo "vocab(WP-05 paths): clean"; fi
    if grep -rnE "/sim/|/eval/|gz\.|gazebo_msgs|truth" src/swarm_safety --include=*.py | grep -vE "rule 3a|REQ-TRUTH|Gazebo truth|no Gazebo|# "; then echo "truth-lint: HITS"; else echo "truth-lint: clean"; fi
    bash scripts/check_vocabulary.sh
  } >"$L" 2>&1
  if grep -q "vocab(WP-05 paths): clean" "$L" && grep -q "truth-lint: clean" "$L" && grep -q "vocabulary check OK" "$L"; then
    emit RESULT LINT PASS "$(rel "$L")"; else emit RESULT LINT FAIL "$(rel "$L")"; fi

  # AC5 stand-in: live nodes + kinematic vehicle, phases RECOVERY (3) and TAKEOFF (0). Complements the SITL run.
  local st=PASS
  for ph in 3 0; do
    L="$LOGDIR/ac5_standin_nodes_phase$ph.log"; R="$LOGDIR/ac5_standin_result_phase$ph.json"; rm -f "$R"
    setsid ros2 launch swarm_safety safety_chain.launch.py vehicle_ns:=uav_1 role:=scout require_map:=false >"$L" 2>&1 &
    LP=$!
    if python3 scripts/tests/swarm_wait.py --node /uav_1/command_arbiter --node /uav_1/safety_gate --timeout 60 >"$LOGDIR/ac5_standin_wait_phase$ph.log" 2>&1; then
      python3 $T/inros_climb_check.py "$R" $ph >"$LOGDIR/ac5_standin_check_phase$ph.log" 2>&1 || st=FAIL
    else st=FAIL; fi
    # stop the chain and confirm it is gone before the next phase starts a second one on the same names
    kill -INT -- -$LP 2>/dev/null; wait_until 10 "safety chain process group to exit" group_gone $LP || kill -9 -- -$LP 2>/dev/null; wait $LP 2>/dev/null
    python3 scripts/tests/swarm_wait.py --no-node /uav_1/command_arbiter --no-node /uav_1/safety_gate --timeout 60 >>"$LOGDIR/ac5_standin_wait_phase$ph.log" 2>&1 || st=FAIL
  done
  emit RESULT AC5-STANDIN $st "$(rel "$LOGDIR/ac5_standin_check_phase3.log")" "ROS graph with kinematic stand-in vehicle, not SITL"
}

if [ "${1:-}" = "--unit" ]; then unit; exit $FAILED; fi

find "$LOGDIR" -type f ! -name runner.log -delete
. "$ROOT/docker/versions.env"; IMG="${IMAGE_NAME}:${IMAGE_TAG}"
if ! docker image inspect "$IMG" >/dev/null 2>&1; then
  emit RESULT BUILD FAIL none "no image $IMG; run scripts/sim build"; exit 1
fi
docker run --rm "${DDS_DOCKER_ARGS[@]}" --user "$(id -u):$(id -g)" -e HOME=/tmp -e WP_LOGDIR="/ws/$(rel "$LOGDIR")" \
  -v "$ROOT":/ws -w /ws "$IMG" bash scripts/tests/wp-05.sh --unit || FAILED=1

# ---- AC5 against PX4 SITL ------------------------------------------------------------------------------------------------------
if [ "${WP05_SKIP_SITL:-0}" = 1 ]; then emit RESULT AC5 SKIPPED none "WP05_SKIP_SITL=1"; exit $FAILED; fi
export SIM_WORK="$(mktemp -d "${TMPDIR:-/tmp}/wp05-sim.XXXXXX")"
SIM="$ROOT/scripts/sim"
cleanup() {
  docker exec "$SIM_CONTAINER" bash -c 'rm -rf /work/* /work/.[!.]*' >/dev/null 2>&1
  "$SIM" down >/dev/null 2>&1; rmdir "$SIM_WORK" 2>/dev/null
}
trap cleanup EXIT INT TERM
grab() { docker cp "$SIM_CONTAINER:/work/logs/$1" "$LOGDIR/$2" 2>/dev/null; }
sitl_logs() {
  docker logs "$SIM_CONTAINER" >"$LOGDIR/sitl_container.log" 2>&1
  grab px4_1.log sitl_px4_uav_2.log; grab safety_chain.log sitl_safety_chain.log; grab ac5_sitl_result.json ac5_sitl_result.json
}
sitl_fail() { sitl_logs; emit RESULT AC5 FAIL "$(rel "$LOGDIR/$1")" "$2"; exit 1; }

"$SIM" up --swarm >"$LOGDIR/sitl_up.log" 2>&1
sim_wait_swarm 300 >"$LOGDIR/sitl_wait_swarm.log" 2>&1 || sitl_fail sitl_wait_swarm.log "swarm did not become usable"
"$SIM" exec "cd /work/ws && colcon build --packages-select swarm_safety" >"$LOGDIR/sitl_build.log" 2>&1 \
  || sitl_fail sitl_build.log "swarm_safety build in sim container failed"
# Map requirement OFF: only map-independent rules (ceiling, geofence, timeout/HOLD) are exercised; clearance vs a real map is WP-11.
docker exec -d "$SIM_CONTAINER" bash -c "source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; source /work/ws/install/setup.bash; \
  exec ros2 launch swarm_safety safety_chain.launch.py vehicle_ns:=uav_2 role:=scout use_sim_time:=true require_map:=false \
  boundary_yaml:=/opt/swarm_repo/src/swarm_world/config/boundary.yaml >/work/logs/safety_chain.log 2>&1"
sim_wait_graph "--node /uav_2/command_arbiter --node /uav_2/safety_gate --publishers /uav_2/cmd/setpoint_gated:1 --subscribers /uav_2/cmd/autonomy:1 --timeout 60" \
  >"$LOGDIR/sitl_wait_chain.log" 2>&1 || sitl_fail sitl_wait_chain.log "safety chain nodes did not appear"
L="$LOGDIR/ac5_sitl_check.log"
timeout 480 "$SIM" exec "PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 python3 /work/ws/src/swarm_safety/test/sitl_ac5_check.py /work/logs/ac5_sitl_result.json" >"$L" 2>&1
rc=$?
sitl_logs
shm="$(sim_shm_leftovers)"; echo "fastdds shm files after SITL AC5: ${shm:-none}" >"$LOGDIR/dds_shm.log"
[ -z "$shm" ] && emit RESULT DDS-SHM PASS "$(rel "$LOGDIR/dds_shm.log")" "no Fast DDS shared-memory files (UDPv4-only)" || emit RESULT DDS-SHM FAIL "$(rel "$LOGDIR/dds_shm.log")"
sim_battery_report "$LOGDIR" >"$LOGDIR/battery_report.log"; emit RESULT BATTERY INFO "$(rel "$LOGDIR/battery_report.log")" "$(head -1 "$LOGDIR/battery_report.log")"
res() { # id check note
  if grep -q "^CHECK $2 OK" "$L"; then emit RESULT "$1" PASS "$(rel "$L")" "$3"; else emit RESULT "$1" FAIL "$(rel "$L")" "$3"; fi
}
res AC5 climb "PX4 SITL: commanded 60 m clamped to 50 m through arbiter->gate->adapter; REQ-SAF-3 CLAMP event"
res AC5-SITL-HOLD hold "PX4 SITL: input timeout -> latched HOLD (REQ-SAF-10)"
res AC5-SITL-HOLDFAILED hold_failed "PX4 SITL, localization UNRELIABLE injected: HOLD_FAILED, no gated output (gate side only; see FALLBACK-GAP)"
res AC5-SITL-LAND land "PX4 SITL: recovery + directed land; ceiling held for the whole flight"
[ $rc -eq 0 ] || emit RESULT AC5-SITL-EXIT FAIL "$(rel "$L")" "driver exit code $rc"
emit RESULT FALLBACK-GAP INFO "$(rel "$LOGDIR/ac5_sitl_result.json")" "after HOLD_FAILED the adapter keeps streaming its last goal; no fallback consumer (ADR-7 [OPEN])"
exit $FAILED
