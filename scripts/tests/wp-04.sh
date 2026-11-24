#!/usr/bin/env bash
# WP-04 tests. Non-interactive. Run via `scripts/test_wp.sh WP-04` (needs docker image drone-swarm-sim:dev: `scripts/sim build`).
# Prints RESULT lines for scripts/test_wp.sh; exits 0 always (the dispatcher turns any FAIL into a non-zero exit).
set -uo pipefail
ROOT="${WP_ROOT:?}"; L="${WP_LOGDIR:?}"; REL="handoffs/WP-04/logs"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; }
cleanup() { "$SIM" down >/dev/null 2>&1; }
trap cleanup EXIT
find "$L" -type f ! -name runner.log -delete 2>/dev/null; true
docker image inspect "$IMG" >/dev/null 2>&1 || { for a in AC1 AC2 AC3 AC4 AC5; do r $a FAIL none "no image $IMG; run scripts/sim build"; done; exit 0; }
"$SIM" down >/dev/null 2>&1

# --- static / unit (no simulator): AC5 frames round-trip, AC1 manifest rules (REQ-ID-1..3) ---------------------------------------
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -e REPO_ROOT=/repo -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'cd /repo/src/swarm_px4_adapter && PYTHONPATH=. python3 -m unittest discover -s test -v' >"$L/ac5_frames_unit.log" 2>&1
grep -q '^OK' "$L/ac5_frames_unit.log" && ! grep -q 'FAILED' "$L/ac5_frames_unit.log" && r AC5 PASS ac5_frames_unit.log || r AC5 FAIL ac5_frames_unit.log
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -e REPO_ROOT=/repo -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'cd /repo/src/swarm_bringup && PYTHONPATH=. python3 -m unittest discover -s test -v' >"$L/ac1_manifest_unit.log" 2>&1
grep -q '^OK' "$L/ac1_manifest_unit.log" && ! grep -q 'FAILED' "$L/ac1_manifest_unit.log" && MAN=1 || MAN=0

# --- simulator: 3 vehicles from config/vehicles.yaml -------------------------------------------------------------------------------
"$SIM" up --swarm >"$L/up.log" 2>&1
ok=0; for t in $(seq 1 100); do docker logs drone-swarm-sim 2>&1 | grep -q 'READY swarm vehicles=3' && { ok=1; break; }; docker ps -q --filter name=drone-swarm-sim | grep -q . || break; sleep 3; done
if [ $ok = 0 ]; then docker logs drone-swarm-sim >"$L/sim_container.log" 2>&1
  for a in AC1 AC2 AC3 AC4; do r $a FAIL sim_container.log "swarm did not reach READY"; done; exit 0; fi
step() { # step <ac> <logname>
  timeout 420 "$SIM" exec "python3 -m swarm_bringup.wp04_acceptance $1" >"$L/$2" 2>&1
}
step ac1 ac1_directed_addressing.log; step ac2 ac2_takeoff_bands.log; step ac3 ac3_setpoint_reached.log; step ac4 ac4_offboard_loss.log
"$SIM" exec "python3 -m swarm_bringup.wp04_acceptance params" >"$L/px4_failsafe_params.log" 2>&1
docker logs drone-swarm-sim >"$L/sim_container.log" 2>&1
for i in 0 1 2; do docker cp drone-swarm-sim:/work/logs/px4_$i.log "$L/px4_$i.log" 2>/dev/null; done
docker cp drone-swarm-sim:/work/logs/colcon_build.log "$L/colcon_build.log" 2>/dev/null

grep -q '^AC1_OK' "$L/ac1_directed_addressing.log" && [ $MAN = 1 ] && r AC1 PASS ac1_directed_addressing.log "manifest unit tests + 3-vehicle directed addressing" || r AC1 FAIL ac1_directed_addressing.log "manifest_unit_ok=$MAN"
grep -q '^AC2_OK' "$L/ac2_takeoff_bands.log" && r AC2 PASS ac2_takeoff_bands.log || r AC2 FAIL ac2_takeoff_bands.log
grep -q '^AC3_OK' "$L/ac3_setpoint_reached.log" && r AC3 PASS ac3_setpoint_reached.log || r AC3 FAIL ac3_setpoint_reached.log
# AC4 also requires that failsafe params are the unmodified WP-01 values (REQ-SAF-11: configured/left active, not retuned).
P="$L/px4_failsafe_params.log"; pok=1
for kv in "COM_OF_LOSS_T:1.0000" "COM_OBL_RC_ACT:0" "NAV_DLL_ACT:2" "COM_DL_LOSS_T:10" "COM_RC_LOSS_T:0.5000"; do
  k=${kv%%:*}; v=${kv#*:}; [ "$(grep -c "${k} .*: ${v}\$" "$P")" = 3 ] || pok=0; done
grep -q '^AC4_OK' "$L/ac4_offboard_loss.log" && [ $pok = 1 ] && r AC4 PASS ac4_offboard_loss.log "PX4 native failsafe observed; params == WP-01 defaults on all 3" || r AC4 FAIL ac4_offboard_loss.log "params_match_wp01=$pok"
exit 0
