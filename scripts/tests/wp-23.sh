#!/usr/bin/env bash
# WP-23 multi-vehicle SITL smoke + infra checks. Non-interactive. Run: `scripts/test_wp.sh WP-23` (image: `scripts/sim build`).
#
# One smoke run (WP23_RUNS consecutive runs, default 5; no step is retried):
#   A. fresh 3-vehicle swarm (`sim up --swarm`), wait until the graph is usable
#   B. arm -> takeoff -> land on all 3
#   C. kill -9 the uav_3 adapter; wait until it has left the graph and uav_1/uav_2 are still usable from NEW processes; fly those two again
#   D. no Fast DDS shared-memory file in the container (checked after bring-up and after the kill)
#   E. down; bring up a fresh swarm, wait, fly all 3 again
# A run fails on any failed step, a shared-memory leftover, "Battery unhealthy"/"Arming denied" in a PX4 log, or a battery stall that needed
# a vehicle restart or was not recovered. Stalls recovered by a module restart are REPORTED (BATTERY_* lines), never hidden.
# After the runs, AC3 forces a stall (module stopped under the detector) and exercises the vehicle-restart fallback; WP23_SKIP_FORCED=1
# skips it. All timeouts are [ENG]. Observes adapter status / PX4 topics only (no simulator truth).
set -uo pipefail
ROOT="${WP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
L="${WP_LOGDIR:-$ROOT/handoffs/WP-23/logs}"; mkdir -p "$L"; REL="handoffs/WP-23/logs"
RUNS="${WP23_RUNS:-5}"
export SIM_CONTAINER="${SIM_CONTAINER:-drone-swarm-sim-wp23}"
export SIM_WORK; SIM_WORK="$(mktemp -d "${TMPDIR:-/tmp}/wp23-sim.XXXXXX")"
SIM="$ROOT/scripts/sim"; . "$ROOT/docker/versions.env"; IMG="${IMAGE_NAME}:${IMAGE_TAG}"
. "$ROOT/scripts/tests/lib_wait.sh"
r() { echo "RESULT $1 $2 $3 ${4:-}"; }
cleanup() {
  docker run --rm -v "$SIM_WORK:/w" "$IMG" bash -c 'rm -rf /w/* /w/.[!.]*' >/dev/null 2>&1
  "$SIM" down >/dev/null 2>&1; rmdir "$SIM_WORK" 2>/dev/null
}
find "$L" -mindepth 1 ! -name runner.log -delete 2>/dev/null
docker image inspect "$IMG" >/dev/null 2>&1 || { r AC1 FAIL none "no image $IMG; run scripts/sim build"; exit 1; }
"$SIM" down >/dev/null 2>&1
# Containers on Docker's default bridge share DDS discovery (domain 0): another sim running at the same time would pollute the graph.
others="$(docker ps --filter "ancestor=$IMG" --format '{{.Names}}')"
[ -z "$others" ] || { r PREFLIGHT FAIL none "other containers from $IMG are running: $others"; exit 1; }
trap cleanup EXIT INT TERM

docker run --rm "${DDS_DOCKER_ARGS[@]}" -e PYTHONDONTWRITEBYTECODE=1 -e REPO_ROOT=/repo -v "$ROOT:/repo:ro" "$IMG" bash -lc \
  'cd /repo/src/swarm_bringup && PYTHONPATH=. python3 -m unittest discover -s test -v' >"$L/unit.log" 2>&1 \
  && r UNIT PASS $REL/unit.log "manifest + battery detector logic" || r UNIT FAIL $REL/unit.log

up_swarm() { # up_swarm <dir> <suffix>
  "$SIM" up --swarm >"$1/up$2.log" 2>&1 || { echo "sim up failed"; cat "$1/up$2.log"; return 1; }
  sim_wait_swarm 300 >"$1/wait$2.log" 2>&1 || { cat "$1/wait$2.log"; return 1; }
}
fly() { # fly <logfile> [sitl_smoke args]
  local f="$1"; shift
  timeout 420 "$SIM" exec "PYTHONUNBUFFERED=1 python3 -m swarm_bringup.sitl_smoke $*" >"$f" 2>&1
  grep -q '^SMOKE_OK' "$f" || { grep -E '^(SMOKE_|EVIDENCE)' "$f" || tail -5 "$f"; return 1; }
}
shm_clean() { # shm_clean <dir> <label>
  local x; x="$(sim_shm_leftovers)" || return 1
  echo "$2: fastdds shm files: ${x:-none} | /dev/shm: $(docker exec "$SIM_CONTAINER" ls /dev/shm | tr '\n' ' ')" >>"$1/shm.log"
  [ -z "$x" ] || { echo "Fast DDS shm leftover ($2): $x"; return 1; }
}
collect() { # collect <dir> <suffix> ; returns 1 on a battery fault the run may not pass with
  local d="$1" s="$2" i bad=0
  docker logs "$SIM_CONTAINER" >"$d/sim_container$s.log" 2>&1
  for i in 0 1 2; do docker cp "$SIM_CONTAINER:/work/logs/px4_$i.log" "$d/px4_$i$s.log" 2>/dev/null || bad=1; done
  sim_battery_report "$d" "$s" >"$d/battery_report$s.log" || bad=1
  cat "$d/battery_report$s.log"
  grep -qE '"(vehicle_restart|recovery_failed|poll_error|instance_down)"' "$d/battery_stall_events$s.jsonl" 2>/dev/null && bad=1
  if grep -HE 'Battery unhealthy|Arming denied' "$d"/px4_?"$s".log; then bad=1; fi
  [ "$(grep -c 'battery_status fresh; monitoring' "$d/battery_detector$s.log" 2>/dev/null)" = 3 ] \
    || { echo "detector did not reach monitoring on all 3 instances"; bad=1; }
  return $bad
}

smoke_run() { # smoke_run <dir> ; prints STEP lines, returns non-zero at the first failed step
  local d="$1" ok=0
  up_swarm "$d" _a || { echo "STEP A up FAIL"; return 1; }; echo "STEP A up ok: $(tail -1 "$d/wait_a.log")"
  shm_clean "$d" "swarm A up" || return 1
  fly "$d/flight_all.log" || { echo "STEP B flight FAIL"; return 1; }; echo "STEP B arm/takeoff/land x3 ok"
  docker exec "$SIM_CONTAINER" pkill -9 -f -- '__ns:=/uav_3' || { echo "STEP C kill FAIL: no adapter process matched"; return 1; }
  sim_wait_graph "--swarm /opt/swarm_repo/config/vehicles.yaml --skip-vehicle uav_3 --no-node /uav_3/px4_adapter --timeout 90" \
    >"$d/wait_postkill.log" 2>&1 || { cat "$d/wait_postkill.log"; echo "STEP C discovery after kill FAIL"; return 1; }
  fly "$d/flight_postkill.log" --vehicles uav_1,uav_2 || { echo "STEP C flight after kill FAIL"; return 1; }
  echo "STEP C kill uav_3 adapter -> rediscovery ($(tail -1 "$d/wait_postkill.log")) + flight uav_1,uav_2 ok"
  shm_clean "$d" "after adapter kill" || return 1; echo "STEP D no Fast DDS shm files (up, after kill)"
  collect "$d" _a || { echo "STEP D battery/PX4 check on swarm A FAIL"; ok=1; }
  "$SIM" down >/dev/null 2>&1
  up_swarm "$d" _b || { echo "STEP E fresh swarm FAIL"; return 1; }
  shm_clean "$d" "fresh swarm B up" || return 1
  fly "$d/flight_fresh.log" || { echo "STEP E fresh swarm flight FAIL"; return 1; }
  echo "STEP E fresh swarm: $(tail -1 "$d/wait_b.log"), arm/takeoff/land x3 ok"
  collect "$d" _b || { echo "STEP E battery/PX4 check on swarm B FAIL"; ok=1; }
  return $ok
}

green=0
for n in $(seq 1 "$RUNS"); do
  d="$L/run$n"; mkdir -p "$d"; t0=$SECONDS
  echo "=== smoke run $n/$RUNS $(date -Is)"
  if smoke_run "$d" 2>&1 | tee "$d/steps.log"; then res=PASS; green=$((green + 1)); else
    res=FAIL
    docker ps -aq --filter "name=^${SIM_CONTAINER}\$" | grep -q . && collect "$d" _failed >>"$d/steps.log" 2>&1
  fi
  "$SIM" down >/dev/null 2>&1
  rec=$(cat "$d"/battery_stall_events*.jsonl 2>/dev/null | grep -c '"event": "recovered"')
  r "RUN$n" $res "$REL/run$n/steps.log" "$((SECONDS - t0))s, battery recoveries=$rec"
done
total=$(cat "$L"/run*/battery_stall_events*.jsonl 2>/dev/null | grep -c '"stall_detected"')
leftovers=$(grep -h 'fastdds shm files' "$L"/run*/shm.log 2>/dev/null | grep -vc 'shm files: none')
checks=$(cat "$L"/run*/shm.log 2>/dev/null | wc -l)
if [ $green = "$RUNS" ] && [ "$RUNS" -ge 5 ]; then r AC1 PASS $REL "$green/$RUNS consecutive green; battery stalls detected=$total"
else r AC1 FAIL $REL "$green/$RUNS green (needs 5 of 5); battery stalls detected=$total"; fi
if [ $green = "$RUNS" ] && [ "$leftovers" = 0 ] && [ "$checks" = $((RUNS * 3)) ]; then r AC2 PASS $REL/run1/shm.log "UDPv4-only; $checks shm checks, 0 with Fast DDS files"
else r AC2 FAIL $REL "shm checks=$checks (expected $((RUNS * 3))), with leftovers=$leftovers"; fi

# --- AC3: forced stall + forced vehicle restart ------------------------------------------------------------------------------------
forced() {
  local d="$L/forced" ev=/work/logs/battery_stall_events.jsonl px4=/opt/PX4-Autopilot/build/px4_sitl_default/bin
  mkdir -p "$d"
  up_swarm "$d" "" || return 1
  wait_until 90 "detector monitoring all 3" docker exec "$SIM_CONTAINER" bash -c \
    '[ "$(grep -c "battery_status fresh; monitoring" /work/logs/battery_detector.log)" -ge 3 ]' || return 1
  echo "forcing: battery_simulator stop on PX4 instance 1"
  docker exec "$SIM_CONTAINER" "$px4/px4-battery_simulator" --instance 1 stop || return 1
  sim_wait_file $ev '"event": "recovered", "instance": 1' 60 || return 1
  docker exec "$SIM_CONTAINER" "$px4/px4-listener" --instance 1 battery_status -n 1 >"$d/battery_status_after.log" 2>&1
  grep -qE 'timestamp: [0-9]+ \(0\.[0-9]+ seconds ago\)' "$d/battery_status_after.log" || { echo "battery_status not fresh after recovery"; return 1; }
  fly "$d/flight_after_module_restart.log" --vehicles uav_2 || return 1
  echo "module-restart recovery ok; uav_2 flew afterwards"
  echo "forcing: vehicle restart (fallback step) on PX4 instance 2, grounded"
  "$SIM" exec "python3 -m swarm_bringup.battery_stall_detector --restart-vehicle 2" >"$d/vehicle_restart.log" 2>&1 || { cat "$d/vehicle_restart.log"; return 1; }
  sim_wait_file $ev '"event": "instance_restarted", "instance": 2' 30 || return 1
  sim_wait_graph "--swarm /opt/swarm_repo/config/vehicles.yaml --timeout 180" >"$d/wait_after_vehicle_restart.log" 2>&1 || { cat "$d/wait_after_vehicle_restart.log"; return 1; }
  fly "$d/flight_after_vehicle_restart.log" --vehicles uav_3 || return 1
  echo "vehicle restart ok; uav_3 flew afterwards"
}
if [ "${WP23_SKIP_FORCED:-0}" = 1 ]; then r AC3 SKIPPED none "WP23_SKIP_FORCED=1"; else
  mkdir -p "$L/forced"
  if forced 2>&1 | tee "$L/forced/steps.log"; then res=PASS; else res=FAIL; fi
  docker logs "$SIM_CONTAINER" >"$L/forced/sim_container.log" 2>&1
  sim_battery_report "$L/forced" | tee "$L/forced/battery_report.log"
  docker cp "$SIM_CONTAINER:/work/logs/px4_2.log" "$L/forced/px4_2.log" 2>/dev/null
  r AC3 $res $REL/forced/steps.log "forced stall: detected, logged, recovered by module restart; vehicle-restart fallback invoked directly"
fi
exit 0
