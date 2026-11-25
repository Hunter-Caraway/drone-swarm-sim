#!/usr/bin/env bash
# WP-04 tests. Non-interactive. Run via `scripts/test_wp.sh WP-04` (needs docker image drone-swarm-sim:dev: `scripts/sim build`).
# Prints RESULT lines for scripts/test_wp.sh; exits 0 always (the dispatcher turns any FAIL into a non-zero exit).
set -uo pipefail
ROOT="${WP_ROOT:?}"; L="${WP_LOGDIR:?}"; REL="${L#"$ROOT"/}"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"; C="${SIM_CONTAINER:-drone-swarm-sim}"
. "$ROOT/scripts/tests/lib_wait.sh"     # WP-23 shared waits + DDS transport args
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; }
cleanup() { "$SIM" down >/dev/null 2>&1; }
trap cleanup EXIT
find "$L" -type f ! -name runner.log -delete 2>/dev/null; true
docker image inspect "$IMG" >/dev/null 2>&1 || { for a in AC1 AC2 AC3 AC4 AC5; do r $a FAIL none "no image $IMG; run scripts/sim build"; done; exit 0; }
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

# --- simulator: 3 vehicles from config/vehicles.yaml -------------------------------------------------------------------------------
"$SIM" up --swarm >"$L/up.log" 2>&1
if ! sim_wait_swarm 300 >"$L/wait_swarm.log" 2>&1; then docker logs "$C" >"$L/sim_container.log" 2>&1
  for a in AC1 AC2 AC3 AC4; do r $a FAIL wait_swarm.log "swarm did not become usable"; done; exit 0; fi
step() { # step <ac> <logname>
  timeout 420 "$SIM" exec "python3 -m swarm_bringup.wp04_acceptance $1" >"$L/$2" 2>&1
}
step ac1 ac1_directed_addressing.log
# F1: snapshot each PX4 log now, so it covers exactly the bare arm -> disarm cycles of AC1.
for i in 0 1 2; do sim_wait_file "/work/logs/px4_$i.log" 'Disarmed by external command' 15   # PX4 flushes its log asynchronously
  docker cp "$C:/work/logs/px4_$i.log" "$L/px4_${i}_ac1.log" 2>/dev/null; done
step ac2 ac2_takeoff_bands.log; step airdisarm airborne_disarm.log; step ac3 ac3_setpoint_reached.log; step ac4 ac4_offboard_loss.log
# the adapter kill must not leave the next step racing discovery: the surviving vehicles are usable from a new process first
sim_wait_graph "--swarm /opt/swarm_repo/config/vehicles.yaml --skip-vehicle uav_3 --timeout 90" >"$L/wait_postkill.log" 2>&1 \
  || r POSTKILL_WAIT FAIL wait_postkill.log "surviving vehicles not usable after the adapter kill"
step land land_after_ac4.log
"$SIM" exec "python3 -m swarm_bringup.wp04_acceptance params" >"$L/px4_failsafe_params.log" 2>&1
docker logs "$C" >"$L/sim_container.log" 2>&1
for i in 0 1 2; do docker cp "$C:/work/logs/px4_$i.log" "$L/px4_$i.log" 2>/dev/null; done
docker cp "$C:/work/logs/colcon_build.log" "$L/colcon_build.log" 2>/dev/null

shm="$(sim_shm_leftovers)"; echo "fastdds shm files at end of flight steps: ${shm:-none}" >"$L/dds_shm.log"
[ -z "$shm" ] && r DDS_SHM PASS dds_shm.log "no Fast DDS shared-memory files (UDPv4-only)" || r DDS_SHM FAIL dds_shm.log
sim_battery_report "$L" >"$L/battery_report.log"; r BATTERY INFO battery_report.log "$(head -1 "$L/battery_report.log")"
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
grep -q '^AC3_OK' "$L/ac3_setpoint_reached.log" && r AC3 PASS ac3_setpoint_reached.log || r AC3 FAIL ac3_setpoint_reached.log
# AC4 also requires that failsafe params are the unmodified WP-01 values (REQ-SAF-11: configured/left active, not retuned).
P="$L/px4_failsafe_params.log"; pok=1
for kv in "COM_OF_LOSS_T:1.0000" "COM_OBL_RC_ACT:0" "NAV_DLL_ACT:2" "COM_DL_LOSS_T:10" "COM_RC_LOSS_T:0.5000"; do
  k=${kv%%:*}; v=${kv#*:}; [ "$(grep -c "${k} .*: ${v}\$" "$P")" = 3 ] || pok=0; done
grep -q '^AC4_OK' "$L/ac4_offboard_loss.log" && [ $pok = 1 ] && r AC4 PASS ac4_offboard_loss.log "PX4 native failsafe observed; params == WP-01 defaults on all 3" || r AC4 FAIL ac4_offboard_loss.log "params_match_wp01=$pok"
exit 0
