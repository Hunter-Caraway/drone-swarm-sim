#!/usr/bin/env bash
# WP-10 tests: Manual Leader takeover via swarm_operator. Non-interactive. Run via `scripts/test_wp.sh WP-10`
# (needs docker image drone-swarm-sim:dev: `scripts/sim build`). Prints RESULT lines; exits 0 (the dispatcher fails on any FAIL).
set -uo pipefail
ROOT="${WP_ROOT:?}"; L="${WP_LOGDIR:?}"; REL="${L#"$ROOT"/}"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"; C="${SIM_CONTAINER:-drone-swarm-sim}"; BASE=e55e849
. "$ROOT/scripts/tests/lib_wait.sh"     # WP-23 shared waits + DDS transport args
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; }
trap '"$SIM" down >/dev/null 2>&1' EXIT
find "$L" -maxdepth 1 -type f ! -name runner.log ! -name 'run*_*' -delete 2>/dev/null; true
docker image inspect "$IMG" >/dev/null 2>&1 || { for a in AC1 AC2 AC3 AC4; do r $a FAIL none "no image $IMG; run scripts/sim build"; done; exit 0; }
"$SIM" down >/dev/null 2>&1

# --- AC1: unit + node tests (no simulator) ------------------------------------------------------------------------------------------
docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'source /opt/ros/jazzy/setup.bash
   colcon --log-base /tmp/l build --base-paths /repo/src/swarm_interfaces --build-base /tmp/b --install-base /tmp/i || exit 1
   source /tmp/i/setup.bash; cd /repo/src/swarm_operator && python3 -m unittest discover -s test -v' >"$L/ac1_unit_node.log" 2>&1
URC=$?
[ $URC = 0 ] && grep -q '^OK' "$L/ac1_unit_node.log" && ! grep -qE 'skipped|FAILED' "$L/ac1_unit_node.log" \
  && r AC1 PASS ac1_unit_node.log "$(grep -E '^Ran ' "$L/ac1_unit_node.log"): validation, mapping, Meta, deadman, node topics" \
  || r AC1 FAIL ac1_unit_node.log "rc=$URC"
grep -q 'test_synthetic_joy_chord_then_lb_velocity.*' "$L/ac1_unit_node.log" && [ $URC = 0 ] \
  && r MAPPER_SYNTHETIC PASS ac1_unit_node.log "synthetic sensor_msgs/Joy -> mapper -> gateway (no controller)" || r MAPPER_SYNTHETIC FAIL ac1_unit_node.log

# --- static rules: vocabulary (rule 2), no sim truth (3a), frozen interfaces (5), no PX4 access (3) ------------------------------------
{ if grep -rniE "target|engag|eliminat|neutraliz" "$ROOT/src/swarm_operator" -I --exclude-dir=__pycache__; then echo "vocab: HITS"; else echo "vocab: clean"; fi
  if grep -rnE "/sim/|/eval/|gazebo_msgs|ground_truth|gz\.msgs" "$ROOT/src/swarm_operator" --include=*.py; then echo "truth-lint: HITS"; else echo "truth-lint: clean"; fi
  if grep -rnE "px4_msgs|fmu/|setpoint_gated.*create_publisher" "$ROOT/src/swarm_operator/swarm_operator" "$ROOT/src/swarm_operator/launch"; then echo "px4-lint: HITS"; else echo "px4-lint: clean"; fi
  if [ -z "$(git -C "$ROOT" status --porcelain -- src/swarm_interfaces)" ] && git -C "$ROOT" diff --quiet $BASE -- src/swarm_interfaces; then echo "interfaces: unchanged since $BASE"; else echo "interfaces: CHANGED"; fi
} >"$L/lint.log" 2>&1
[ "$(grep -cE '^(vocab: clean|truth-lint: clean|px4-lint: clean|interfaces: unchanged.*)$' "$L/lint.log")" = 4 ] && r LINT PASS lint.log || r LINT FAIL lint.log
bash "$ROOT/scripts/check_vocabulary.sh" >"$L/lint_repo_vocab.log" 2>&1 && r REPO_VOCAB INFO lint_repo_vocab.log "clean" || r REPO_VOCAB INFO lint_repo_vocab.log "hit(s); see log"

# --- SITL: 3 vehicles; leader chain from swarm_operator, scout chain from swarm_safety ---------------------------------------------------
PADS=$(ls /dev/input/js* 2>/dev/null | tr '\n' ' '); INPUT=(); [ -n "$PADS" ] && INPUT=(--input)
"$SIM" up --swarm "${INPUT[@]}" >"$L/up.log" 2>&1
fail_all() { docker logs "$C" >"$L/sim_container.log" 2>&1; for a in AC2 AC3 AC4; do r $a FAIL "$1" "$2"; done; exit 0; }
sim_wait_swarm 300 >"$L/wait_swarm.log" 2>&1 || fail_all wait_swarm.log "swarm did not become usable"
"$SIM" exec "cd /work/ws && colcon build --packages-select swarm_safety swarm_operator" >"$L/build.log" 2>&1 || fail_all build.log "package build failed"
SRC="source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; source /work/ws/install/setup.bash"
B=boundary_yaml:=/opt/swarm_repo/src/swarm_world/config/boundary.yaml
T=/opt/swarm_repo/src/swarm_operator/test
leader_chain() { # leader_chain <logname> <extra launch args...>
  local log="$1"; shift
  docker exec -d "$C" bash -c "$SRC; exec ros2 launch swarm_operator p0_manual.launch.py leader_id:=uav_1 use_sim_time:=true require_map:=false $B $* >/work/logs/$log 2>&1"
  sim_wait_graph "--node /operator_gateway --node /uav_1/velocity_shaper --node /uav_1/command_arbiter --node /uav_1/safety_gate --publishers /uav_1/cmd/setpoint_gated:1 --subscribers /operator/request:1 --subscribers /uav_1/cmd/manual_leader:1 --timeout 90"
}
# probe: DEFAULT launch (REQ-SAF-7 enforced), vehicle on the ground
leader_chain chain_probe.log >"$L/wait_chain_probe.log" 2>&1 || fail_all wait_chain_probe.log "leader chain (default) did not come up"
timeout 400 "$SIM" exec "PYTHONUNBUFFERED=1 python3 -B $T/sitl_wp10.py probe /work/logs" >"$L/probe.log" 2>&1
grep -qx 'PROBE_OK' "$L/probe.log" && r GATE_PROBE PASS probe.log "default chain: velocity-type rejected (REQ-SAF-9); leader horizontal motion rejected (REQ-SAF-7)" || r GATE_PROBE FAIL probe.log
docker exec "$C" pkill -INT -f p0_manual.launch.py
sim_wait_graph "--no-node /operator_gateway --no-node /uav_1/safety_gate --no-node /uav_1/command_arbiter --no-node /uav_1/velocity_shaper --timeout 90" \
  >"$L/wait_chain_down.log" 2>&1 || fail_all wait_chain_down.log "probe chain did not stop"
# flight: P0 prototype setting, REQ-SAF-7 explicitly disabled for the leader (no envelope publisher exists yet)
leader_chain chain_flight.log enforce_leader_admissible:=false >"$L/wait_chain_flight.log" 2>&1 || fail_all wait_chain_flight.log "leader chain did not come up"
docker exec -d "$C" bash -c "$SRC; exec ros2 launch swarm_safety safety_chain.launch.py vehicle_ns:=uav_2 role:=scout use_sim_time:=true require_map:=false $B >/work/logs/safety_chain_uav_2.log 2>&1"
sim_wait_graph "--node /uav_2/safety_gate --node /uav_2/command_arbiter --publishers /uav_2/cmd/setpoint_gated:1 --timeout 90" \
  >"$L/wait_chain_uav_2.log" 2>&1 || fail_all wait_chain_uav_2.log "scout chain did not come up"

# --- AC4: gamepad nodes only when a controller device exists --------------------------------------------------------------------------
if [ -z "$PADS" ]; then
  { echo "host /dev/input/js*: none"; docker exec "$C" grep 'gamepad nodes not started' /work/logs/chain_flight.log; } >"$L/ac4_gamepad.log" 2>&1 \
    && r AC4 SKIPPED ac4_gamepad.log "no /dev/input/js* on host; launch correctly started no gamepad nodes; mapper covered by unit + synthetic Joy" \
    || r AC4 FAIL ac4_gamepad.log "no controller, but the launch did not report skipping the gamepad nodes"
else
  { echo "host /dev/input/js*: $PADS"; sim_wait_graph "--node /game_controller_node --node /gamepad_mapper --msg /joy --timeout 60"; } >"$L/ac4_gamepad.log" 2>&1 \
    && r AC4 PASS ac4_gamepad.log "controller present: joy + mapper up and publishing; chord / LB NOT exercised (needs a person); logic covered by synthetic Joy" \
    || r AC4 FAIL ac4_gamepad.log "controller present but gamepad path not up"
fi

timeout 560 "$SIM" exec "PYTHONUNBUFFERED=1 python3 -B $T/sitl_wp10.py flight /work/logs" >"$L/flight.log" 2>&1; FRC=$?
for f in chain_probe.log chain_flight.log safety_chain_uav_2.log wp10_trace_flight.csv wp10_safety_events_flight.csv wp10_trace_probe.csv \
         wp10_safety_events_probe.csv px4_0.log px4_1.log; do docker cp "$C:/work/logs/$f" "$L/$f" 2>/dev/null; done
docker logs "$C" >"$L/sim_container.log" 2>&1
ac() { grep -qx "$1_OK" "$L/flight.log"; }
ac AC2 && r AC2 PASS flight.log "leader flies under manual control via arbiter->gate->adapter; scout untouched; toggle back acked (wp10_trace_flight.csv)" \
  || r AC2 FAIL flight.log "driver_rc=$FRC"
ac AC3 && r AC3 PASS flight.log "ceiling clamp + geofence reject by gate; deadman release / HOLD stop the leader" || r AC3 FAIL flight.log "driver_rc=$FRC"
ac LAND && r LAND PASS flight.log || r LAND FAIL flight.log
shm="$(sim_shm_leftovers)"; echo "fastdds shm files: ${shm:-none}" >"$L/dds_shm.log"
[ -z "$shm" ] && r DDS_SHM PASS dds_shm.log || r DDS_SHM FAIL dds_shm.log
sim_battery_report "$L" >"$L/battery_report.log"; BRC=$?
[ $BRC = 0 ] && grep -qE 'vehicle_restarts=0 recovery_failed=0 ' "$L/battery_report.log" \
  && r BATTERY_CLEAN PASS battery_report.log "$(head -1 "$L/battery_report.log")" || r BATTERY_CLEAN FAIL battery_report.log
exit 0
