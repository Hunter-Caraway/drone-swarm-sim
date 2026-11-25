#!/usr/bin/env bash
# WP-04 tests (incl. the WP-04b safety closure, AC_W1..AC_W4). Non-interactive. Run via `scripts/test_wp.sh WP-04` (needs docker image drone-swarm-sim:dev: `scripts/sim build`).
# Prints RESULT lines for scripts/test_wp.sh; exits 0 always (the dispatcher turns any FAIL into a non-zero exit).
set -uo pipefail
ROOT="${WP_ROOT:?}"; L="${WP_LOGDIR:?}"; REL="${L#"$ROOT"/}"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"; C="${SIM_CONTAINER:-drone-swarm-sim}"
. "$ROOT/scripts/tests/lib_wait.sh"     # WP-23 shared waits + DDS transport args
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; }
cleanup() { "$SIM" down >/dev/null 2>&1; }
ALL="AC1 AC2 AC3 AC4 AC5 AC_W1 AC_W2 AC_W3 AC_W4"
T=/opt/swarm_repo/src/swarm_px4_adapter/test
trap cleanup EXIT
find "$L" -maxdepth 1 -type f ! -name runner.log ! -name 'h3_*' -delete 2>/dev/null; true   # keep earlier stages' evidence
docker image inspect "$IMG" >/dev/null 2>&1 || { for a in $ALL; do r $a FAIL none "no image $IMG; run scripts/sim build"; done; exit 0; }
"$SIM" down >/dev/null 2>&1

# --- static / unit (no simulator): AC5 frames round-trip, AC1 manifest rules (REQ-ID-1..3) ---------------------------------------
docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -e REPO_ROOT=/repo -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'cd /repo/src/swarm_px4_adapter && PYTHONPATH=. python3 -m unittest discover -s test -p test_frames.py -v' >"$L/ac5_frames_unit.log" 2>&1
grep -q '^OK' "$L/ac5_frames_unit.log" && ! grep -q 'FAILED' "$L/ac5_frames_unit.log" && r AC5 PASS ac5_frames_unit.log || r AC5 FAIL ac5_frames_unit.log
docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -e REPO_ROOT=/repo -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'cd /repo/src/swarm_bringup && PYTHONPATH=. python3 -m unittest discover -s test -v' >"$L/ac1_manifest_unit.log" 2>&1
grep -q '^OK' "$L/ac1_manifest_unit.log" && ! grep -q 'FAILED' "$L/ac1_manifest_unit.log" && MAN=1 || MAN=0

docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'cd /repo/src/swarm_px4_adapter && PYTHONPATH=. python3 -m unittest discover -s test -p test_state_machine.py -v' >"$L/adapter_state_unit.log" 2>&1
grep -q '^OK' "$L/adapter_state_unit.log" && ! grep -q 'FAILED' "$L/adapter_state_unit.log" && r STATE_UNIT PASS adapter_state_unit.log || r STATE_UNIT FAIL adapter_state_unit.log

# WP-04b AC_W1 / AC_W2 off-SITL: state machine (fake clock) and the ROS node's real publications.
docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'cd /repo/src/swarm_px4_adapter && PYTHONPATH=.:test python3 -m unittest -v test_watchdog' >"$L/watchdog_unit.log" 2>&1; WU=$?
docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash
   colcon --log-base /tmp/l build --base-paths /repo/src/swarm_interfaces --build-base /tmp/b --install-base /tmp/i || exit 1
   source /tmp/i/setup.bash; cd /repo/src/swarm_px4_adapter && PYTHONPATH=.:$PYTHONPATH python3 -m unittest discover -s test -p test_node_watchdog.py -v' \
  >"$L/watchdog_node_unit.log" 2>&1; WN=$?
UNIT=0; [ $WU = 0 ] && [ $WN = 0 ] && ! grep -q 'skipped' "$L/watchdog_unit.log" "$L/watchdog_node_unit.log" && UNIT=1
[ $UNIT = 1 ] && r WATCHDOG_UNIT PASS watchdog_unit.log "state machine + node tests (watchdog_node_unit.log)" || r WATCHDOG_UNIT FAIL watchdog_unit.log "state_rc=$WU node_rc=$WN"

# REQ-TERM-1 vocabulary and rule 3a (no simulator truth in the adapter). Gates on this WP's code; the repo-wide check is reported
# separately because docs/ is outside this WP's file scope.
# (This script is not scanned: it has to spell the pattern out.)
{ if grep -rniE "target|engag|eliminat|neutraliz" "$ROOT/src/swarm_px4_adapter" -I --exclude-dir=__pycache__ | grep -vE 'm\.target_(system|component) = '; then echo "vocab(adapter): HITS"; else echo "vocab(adapter): clean"; fi
  if grep -rnE "/sim/|/eval/|gazebo_msgs|ground_truth|gz\.msgs" "$ROOT/src/swarm_px4_adapter" --include=*.py; then echo "truth-lint: HITS"; else echo "truth-lint: clean"; fi
} >"$L/lint.log" 2>&1
grep -qx 'vocab(adapter): clean' "$L/lint.log" && grep -qx 'truth-lint: clean' "$L/lint.log" && r LINT PASS lint.log "src/swarm_px4_adapter" || r LINT FAIL lint.log
bash "$ROOT/scripts/check_vocabulary.sh" >"$L/lint_repo_vocab.log" 2>&1 && r REPO_VOCAB INFO lint_repo_vocab.log "clean" || r REPO_VOCAB INFO lint_repo_vocab.log "hit(s) outside this WP's file scope; see log"

# --- simulator: 3 vehicles from config/vehicles.yaml -------------------------------------------------------------------------------
"$SIM" up --swarm >"$L/up.log" 2>&1
if ! sim_wait_swarm 300 >"$L/wait_swarm.log" 2>&1; then docker logs "$C" >"$L/sim_container.log" 2>&1
  for a in AC1 AC2 AC3 AC4 AC_W1 AC_W2 AC_W3 AC_W4; do r $a FAIL wait_swarm.log "swarm did not become usable"; done; exit 0; fi
param_dump() { # param_dump <file>: read-only show of every param WP-01 recorded, per vehicle
  local keys i; keys=$(grep -oE '[A-Z][A-Z0-9_]+ \[' "$ROOT/handoffs/WP-01/logs/px4_failsafe_defaults.log" | tr -d ' [' | paste -sd'|')
  for i in 0 1 2; do echo "# uav_$((i+1)) (instance $i)"
    docker exec "$C" bash -c "cd /work/px4_rootfs/instance_$i && /opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-param --instance $i show -a 2>&1 | grep -E ' ($keys) \['"
  done >"$1"
}
# WP-23 end-of-swarm checks: no Fast DDS shared-memory files, and the battery-stall detector's record (read before the container goes).
SHM_BAD=0; BAT_BAD=0
infra_report() { # infra_report <suffix>
  local shm; shm="$(sim_shm_leftovers)"; echo "fastdds shm files at end of flight steps: ${shm:-none}" >"$L/dds_shm$1.log"
  [ -z "$shm" ] || SHM_BAD=1
  sim_battery_report "$L" "$1" >"$L/battery_report$1.log" || BAT_BAD=1
  grep -qE 'vehicle_restarts=0 recovery_failed=0 ' "$L/battery_report$1.log" || BAT_BAD=1   # a PX4 restart makes the run not clean
}
step() { # step <ac> <logname>
  timeout 420 "$SIM" exec "python3 -m swarm_bringup.wp04_acceptance $1" >"$L/$2" 2>&1
}
step ac1 ac1_directed_addressing.log
# F1: snapshot each PX4 log now, so it covers exactly the bare arm -> disarm cycles of AC1.
for i in 0 1 2; do sim_wait_file "/work/logs/px4_$i.log" 'Disarmed by external command' 15   # PX4 flushes its log asynchronously
  docker cp "$C:/work/logs/px4_$i.log" "$L/px4_${i}_ac1.log" 2>/dev/null; done
step ac2 ac2_takeoff_bands.log; step airdisarm airborne_disarm.log
# From here the adapters need a live gated stream (a single setpoint is no longer followed for ever): a stand-in gate supplies it.
docker exec -d "$C" bash -c "source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; source /work/ws/install/setup.bash; \
  exec python3 -B $T/sitl_wp04b.py standin >/work/logs/standin_gate.log 2>&1"
sim_wait_graph "--node /wp04_standin_gate --subscribers /uav_1/test/setpoint_request:1 --timeout 60" >"$L/wait_standin.log" 2>&1 \
  || r STANDIN_WAIT FAIL wait_standin.log "stand-in gate did not come up"
timeout 420 "$SIM" exec "python3 -B $T/sitl_wp04b.py ac3" >"$L/ac3_setpoint_reached.log" 2>&1; AC3RC=$?
step ac4 ac4_offboard_loss.log
# the adapter kill must not leave the next step racing discovery: the surviving vehicles are usable from a new process first
sim_wait_graph "--swarm /opt/swarm_repo/config/vehicles.yaml --skip-vehicle uav_3 --timeout 90" >"$L/wait_postkill.log" 2>&1 \
  || r POSTKILL_WAIT FAIL wait_postkill.log "surviving vehicles not usable after the adapter kill"
step land land_after_ac4.log
docker cp "$C:/work/logs/standin_gate.log" "$L/standin_gate.log" 2>/dev/null

"$SIM" exec "python3 -m swarm_bringup.wp04_acceptance params" >"$L/px4_failsafe_params.log" 2>&1
param_dump "$L/px4_failsafe_params_full.log"
docker logs "$C" >"$L/sim_container.log" 2>&1
for i in 0 1 2; do docker cp "$C:/work/logs/px4_$i.log" "$L/px4_$i.log" 2>/dev/null; done
docker cp "$C:/work/logs/colcon_build.log" "$L/colcon_build.log" 2>/dev/null
infra_report ""

# --- WP-04b AC_W2 / AC_W3: real arbiter + gate, w2 on uav_2 and w3 on uav_3 (map requirement off: clearance vs a real map is WP-11)
# Fresh swarm: independent of the kills above, and every vehicle starts on its pad.
"$SIM" down >/dev/null 2>&1
"$SIM" up --swarm >"$L/up_wp04b.log" 2>&1
ok=1; sim_wait_swarm 300 >"$L/wait_swarm_wp04b.log" 2>&1 || ok=0
SRC="source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; source /work/ws/install/setup.bash"
W="$L/w_safety_check.log"; : >"$W"
if [ $ok = 1 ] && "$SIM" exec "cd /work/ws && rm -f /work/logs/safety_chain_*.log /work/logs/w?_result.json && colcon build --packages-select swarm_safety" >"$L/safety_build.log" 2>&1; then
  for run in "w2 uav_2 1" "w3 uav_3 2"; do read -r w v i <<<"$run"
    docker exec -d "$C" bash -c "$SRC; exec ros2 launch swarm_safety safety_chain.launch.py vehicle_ns:=$v role:=scout \
      use_sim_time:=true require_map:=false boundary_yaml:=/opt/swarm_repo/src/swarm_world/config/boundary.yaml >/work/logs/safety_chain_$v.log 2>&1"
    sim_wait_graph "--node /$v/safety_gate --node /$v/command_arbiter --publishers /$v/cmd/setpoint_gated:1 --timeout 90" \
      >"$L/wait_chain_$v.log" 2>&1 || r CHAIN_WAIT FAIL wait_chain_$v.log "safety chain of $v did not come up"
    timeout 420 "$SIM" exec "PYTHONUNBUFFERED=1 python3 -B $T/sitl_wp04b.py safety $w $v /work/logs/${w}_result.json" >>"$W" 2>&1
    docker cp "$C:/work/logs/safety_chain_$v.log" "$L/safety_chain_$v.log" 2>/dev/null
    docker cp "$C:/work/logs/${w}_result.json" "$L/${w}_result.json" 2>/dev/null
    docker cp "$C:/work/logs/px4_$i.log" "$L/px4_${v}_wp04b.log" 2>/dev/null
  done
  docker exec "$C" bash -c 'grep -rhE "fallback active" /root/.ros/log "$HOME/.ros/log" 2>/dev/null | sort -u' >"$L/adapter_fallback_lines.log" 2>&1
  "$SIM" exec "python3 -m swarm_bringup.wp04_acceptance params" >"$L/px4_failsafe_params_wp04b.log" 2>&1   # after the fault flights
  param_dump "$L/px4_failsafe_params_full_wp04b.log"
  docker logs "$C" >"$L/sim_container_wp04b.log" 2>&1
  infra_report _wp04b
else echo "second swarm bring-up or swarm_safety build failed (ready=$ok)" >"$W"; SHM_BAD=1; BAT_BAD=1; fi

[ $SHM_BAD = 0 ] && r DDS_SHM PASS dds_shm.log "no Fast DDS shared-memory files in either swarm (UDPv4-only)" || r DDS_SHM FAIL dds_shm.log
BNOTE="first swarm: $(head -1 "$L/battery_report.log") | second: $(head -1 "$L/battery_report_wp04b.log" 2>/dev/null)"
[ $BAT_BAD = 0 ] && r BATTERY_CLEAN PASS battery_report.log "$BNOTE" || r BATTERY_CLEAN FAIL battery_report.log "$BNOTE"
# AC1 also requires a clean commanded arm -> disarm in PX4's own log (positive lines guard against an empty/truncated snapshot).
cyc=1
for i in 0 1 2; do F="$L/px4_${i}_ac1.log"
  grep -q 'Armed by external command' "$F" && grep -q 'Disarmed by external command' "$F" || cyc=0
  grep -qE 'Takeoff detected|Disarming denied|Failsafe activated|Disarmed by landing|auto preflight' "$F" && cyc=0
done
grep -q '^AC1_OK' "$L/ac1_directed_addressing.log" && [ $MAN = 1 ] && [ $cyc = 1 ] && r AC1 PASS ac1_directed_addressing.log "manifest unit tests + 3-vehicle directed addressing; clean commanded arm/disarm in PX4 logs" || r AC1 FAIL ac1_directed_addressing.log "manifest_unit_ok=$MAN clean_arm_disarm=$cyc"
grep -q '^AIRDISARM_OK' "$L/airborne_disarm.log" && r AIRBORNE_DISARM PASS airborne_disarm.log "rejected airborne_use_land; flight unaffected" || r AIRBORNE_DISARM FAIL airborne_disarm.log
grep -q '^LAND_OK' "$L/land_after_ac4.log" && r LAND PASS land_after_ac4.log "commanded land without failsafe; arm->takeoff->land" || r LAND FAIL land_after_ac4.log
grep -q '^AC2_OK' "$L/ac2_takeoff_bands.log" && r AC2 PASS ac2_takeoff_bands.log || r AC2 FAIL ac2_takeoff_bands.log
grep -q '^AC3_OK' "$L/ac3_setpoint_reached.log" && [ $AC3RC = 0 ] && AC3OK=1 || AC3OK=0
[ $AC3OK = 1 ] && r AC3 PASS ac3_setpoint_reached.log "gated stream from the stand-in gate" || r AC3 FAIL ac3_setpoint_reached.log
# AC4 / AC_W4 also require the configured failsafe set (REQ-SAF-11) on every vehicle in both swarms: every param recorded at WP-01
# still has its WP-01 value, except the one deliberate ADR-7 change COM_OBL_RC_ACT 0 -> 5 (Hold). Identity params are per instance.
pok=1; python3 - "$ROOT/handoffs/WP-01/logs/px4_failsafe_defaults.log" "$L/px4_failsafe_params_full.log" \
  "$L/px4_failsafe_params_full_wp04b.log" >"$L/px4_failsafe_compare.log" 2>&1 <<'PY' || pok=0
import re, sys
ROW = re.compile(r"^.{1,4}?\b([A-Z][A-Z0-9_]+) \[\d+,\d+\] : (\S+)")
base = {m[1]: m[2] for m in map(ROW.match, open(sys.argv[1])) if m and m[1] not in ("MAV_SYS_ID", "UXRCE_DDS_KEY")}
want = {**base, "COM_OBL_RC_ACT": "5"}                     # ADR-7: the only deliberate change
bad = not (base.get("COM_OBL_RC_ACT") == "0" and base.get("COM_OF_LOSS_T") == "1.0000" and len(base) >= 12)
print(f"WP-01 baseline params compared: {len(base)}; deliberate change: COM_OBL_RC_ACT {base.get('COM_OBL_RC_ACT')} -> 5")
for path in sys.argv[2:]:
    got, vid = {}, None
    for line in open(path):
        if line.startswith("# "):
            vid = line.split()[1]; got[vid] = {}
        elif (m := ROW.match(line)) and vid:
            got[vid][m[1]] = m[2]
    bad |= len(got) != 3
    for vid, p in got.items():
        diff = {k: (v, p.get(k)) for k, v in want.items() if p.get(k) != v}
        bad |= bool(diff)
        print(f"{path.rsplit('/', 1)[-1]} {vid}: COM_OBL_RC_ACT={p.get('COM_OBL_RC_ACT')} COM_OF_LOSS_T={p.get('COM_OF_LOSS_T')} "
              f"mismatches (expected, got): {diff or 'none'}")
print("PARAMS_FAIL" if bad else "PARAMS_OK")
sys.exit(1 if bad else 0)
PY
grep -q '^AC4_OK' "$L/ac4_offboard_loss.log" && [ $pok = 1 ] && r AC4 PASS ac4_offboard_loss.log "PX4 native failsafe observed; configured params on all 3 (px4_failsafe_compare.log)" || r AC4 FAIL ac4_offboard_loss.log "params_match_wp01=$pok"

[ $UNIT = 1 ] && r AC_W1 PASS watchdog_unit.log "stale/absent gated input: nothing sent to PX4, goal not re-streamed, fresh input resumes (unit + node)" || r AC_W1 FAIL watchdog_unit.log
W="$L/w_safety_check.log"
ok() { grep -q "^CHECK $1 OK" "$W" && echo 1 || echo 0; }
[ $UNIT = 1 ] && [ $(ok w2_adapter) = 1 ] && r AC_W2 PASS w_safety_check.log "unit + node + SITL: gate fallback_request -> stream stopped, latched, failed-hold ack" || r AC_W2 FAIL w_safety_check.log "unit_ok=$UNIT adapter_ok=$(ok w2_adapter)"
[ $(ok w2_vehicle) = 1 ] && r W2_VEHICLE_HOLD PASS w_safety_check.log "after fallback_request PX4 enters Hold; bounded radius; goal not reached" || r W2_VEHICLE_HOLD FAIL w_safety_check.log "after fallback_request the vehicle did not meet the hold checks"
[ $(ok w3_adapter) = 1 ] && [ $(ok w3_vehicle) = 1 ] && r AC_W3 PASS w_safety_check.log "SITL: gate killed -> Offboard left, PX4 Hold, bounded radius, stale goal not reached, latched" || r AC_W3 FAIL w_safety_check.log "adapter_side_ok=$(ok w3_adapter) vehicle_holds=$(ok w3_vehicle)"
# AC_W4: no regression in WP-04 AC1-AC5 (re-derived from the same logs) and failsafe params unmodified after all flights.
if grep -q '^AC1_OK' "$L/ac1_directed_addressing.log" && [ $MAN = 1 ] && [ $cyc = 1 ] && grep -q '^AC2_OK' "$L/ac2_takeoff_bands.log" && [ $AC3OK = 1 ] \
   && grep -q '^AC4_OK' "$L/ac4_offboard_loss.log" && grep -q '^OK' "$L/ac5_frames_unit.log" && grep -q '^OK' "$L/adapter_state_unit.log" \
   && grep -q '^AIRDISARM_OK' "$L/airborne_disarm.log" && grep -q '^LAND_OK' "$L/land_after_ac4.log" && [ $pok = 1 ]; then
  r AC_W4 PASS px4_failsafe_params.log "AC1-AC5 + airborne disarm + land pass; params == WP-01 except COM_OBL_RC_ACT=5 (px4_failsafe_compare.log)"
else r AC_W4 FAIL px4_failsafe_params.log "see AC1-AC5; params_match_wp01=$pok"; fi
exit 0
