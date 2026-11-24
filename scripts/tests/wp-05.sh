#!/usr/bin/env bash
# WP-05 test: swarm_safety (arbiter + gate). Non-interactive; exits non-zero on any AC failure.
# Prints `RESULT <id> <PASS|FAIL|SKIPPED|INFO> <log> [note]` lines consumed by scripts/test_wp.sh.
# If ROS is not available on the host it re-runs itself inside the sim image (drone-swarm-sim:dev).
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
LOGDIR="${WP_LOGDIR:-$ROOT/handoffs/WP-05/logs}"; mkdir -p "$LOGDIR"
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  . "$ROOT/docker/versions.env"
  IMG="${IMAGE_NAME}:${IMAGE_TAG}"
  exec docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e WP_LOGDIR=/ws/handoffs/WP-05/logs \
       -v "$ROOT":/ws -w /ws "$IMG" bash scripts/tests/wp-05.sh
fi
cd "$ROOT"
export PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1
set +u; source /opt/ros/jazzy/setup.bash; set -u
rel() { echo "${1#$ROOT/}"; }
: > "$LOGDIR/.results"; emit() { echo "$@" | tee -a "$LOGDIR/.results"; }
WS=/tmp/wp05_ws; rm -rf "$WS"; mkdir -p "$WS"

L="$LOGDIR/00_build.log"
if ! colcon --log-base "$WS/log" build --base-paths src/swarm_interfaces src/swarm_safety \
      --build-base "$WS/build" --install-base "$WS/install" >"$L" 2>&1; then
  emit "RESULT BUILD FAIL $(rel $L) colcon build failed"; exit 1
fi
emit "RESULT BUILD PASS $(rel $L)"
set +u; source "$WS/install/setup.bash"; set -u

pt() { # id logfile pytest-args...
  local id="$1" log="$2"; shift 2
  python3 -m pytest -p no:cacheprovider -q "$@" >"$log" 2>&1
  local rc=$?; local sum; sum="$(tail -n1 "$log")"
  [ $rc -eq 0 ] && emit "RESULT $id PASS $(rel $log) $sum" || emit "RESULT $id FAIL $(rel $log) $sum"
}
T=src/swarm_safety/test
pt AC1 "$LOGDIR/ac1_rules.log" $T/test_rules.py
pt AC2 "$LOGDIR/ac2_property.log" $T/test_properties.py
pt AC3-AC4 "$LOGDIR/ac3_ac4_arbiter_gate.log" $T/test_arbiter_gate.py

# lint: REQ-TERM-1 vocabulary + rule 3a (no truth) on THIS WP's paths. The repo-wide check is run as INFO only:
# at base c37f2bb it already fails on docs/adr/ADR-11 (outside this WP's file scope).
L="$LOGDIR/lint.log"
{ if grep -rniE "target|engag|eliminat|neutraliz" src/swarm_safety -I; then echo "vocab(WP-05 paths): HITS"; else echo "vocab(WP-05 paths): clean"; fi
  if grep -rnE "/sim/|/eval/|gz\.|gazebo_msgs|truth" src/swarm_safety --include=*.py | grep -vE "rule 3a|REQ-TRUTH|Gazebo truth|no Gazebo|# "; then echo "truth-lint: HITS"; else echo "truth-lint: clean"; fi
} >"$L" 2>&1
if grep -q "vocab(WP-05 paths): clean" "$L" && grep -q "truth-lint: clean" "$L"; then emit "RESULT LINT PASS $(rel $L)"; else emit "RESULT LINT FAIL $(rel $L)"; fi
L="$LOGDIR/lint_repo_vocab.log"; bash scripts/check_vocabulary.sh >"$L" 2>&1; vrc=$?; emit "RESULT LINT-REPO-VOCAB INFO $(rel $L) rc=$vrc (pre-existing at base: ADR-11 'target' hit; not in WP-05 scope)"

# AC5 ROS-graph: live nodes + kinematic stand-in vehicle (no Gazebo/PX4: adapter is WP-04) -- two phases
ac5=PASS
for ph in 3 0; do   # 3=RECOVERY (bands off), 0=TAKEOFF
  L="$LOGDIR/ac5_nodes_phase$ph.log"; R="$LOGDIR/ac5_result_phase$ph.json"
  ros2 launch swarm_safety safety_chain.launch.py vehicle_ns:=uav_1 role:=scout require_map:=false >"$L" 2>&1 &
  LP=$!; sleep 3
  python3 src/swarm_safety/test/inros_climb_check.py "$R" $ph >"$LOGDIR/ac5_check_phase$ph.log" 2>&1 || ac5=FAIL
  kill -INT $LP 2>/dev/null; sleep 1; kill -9 $LP 2>/dev/null; pkill -f "swarm_safety" 2>/dev/null; wait $LP 2>/dev/null
done
emit "RESULT AC5 $ac5 $(rel $LOGDIR/ac5_check_phase3.log) ROS-graph closed loop with kinematic stand-in; PX4/Gazebo SITL variant pending WP-04 merge [OPEN]"
! grep -q "^RESULT .* FAIL" "$LOGDIR/.results"
