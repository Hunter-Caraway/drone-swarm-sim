# shellcheck shell=bash
# WP-23 shared test-harness helpers (host side). Source it; do not execute. Every wait has a timeout and says what it waited for.
# Container name comes from SIM_CONTAINER (same default as scripts/sim). All timeouts are [ENG].

# Fast DDS transport for throwaway test containers; scripts/sim passes the same to the sim container.
DDS_DOCKER_ARGS=(-e FASTDDS_BUILTIN_TRANSPORTS="${SIM_DDS_TRANSPORTS:-UDPv4}")

_sim_cname() { echo "${SIM_CONTAINER:-drone-swarm-sim}"; }

# wait_until <timeout_s> <description> <command...> : retry every second until the command succeeds.
wait_until() {
  local t="$1" what="$2"; shift 2
  local end=$((SECONDS + t))
  until "$@" >/dev/null 2>&1; do
    if [ $SECONDS -ge $end ]; then echo "WAIT_FAIL timeout after ${t}s waiting for: $what"; return 1; fi
    sleep 1
  done
}

sim_running() { [ -n "$(docker ps -q --filter "name=^$(_sim_cname)\$")" ]; }

_log_has() { docker logs "$(_sim_cname)" 2>&1 | grep -E -- "$1" >/dev/null; }

# sim_wait_log <regex> [timeout_s] : wait for a line in the sim container's stdout; fails at once if the container exits.
sim_wait_log() {
  local re="$1" t="${2:-300}" end
  end=$((SECONDS + t))
  until _log_has "$re"; do
    if ! sim_running; then echo "WAIT_FAIL container $(_sim_cname) exited while waiting for '$re'"; docker logs --tail 30 "$(_sim_cname)" 2>&1; return 1; fi
    if [ $SECONDS -ge $end ]; then echo "WAIT_FAIL timeout after ${t}s waiting for '$re' in $(_sim_cname) logs"; docker logs --tail 30 "$(_sim_cname)" 2>&1; return 1; fi
    sleep 2
  done
}

# sim_wait_file <path in container> <extended regex> [timeout_s] : e.g. wait for PX4 to have flushed a log line.
sim_wait_file() {
  wait_until "${3:-30}" "'$2' in $(_sim_cname):$1" docker exec "$(_sim_cname)" grep -qE -- "$2" "$1"
}

# sim_wait_graph <swarm_wait.py args...> : ROS graph condition inside the --swarm sim container (repo mounted at /opt/swarm_repo).
sim_wait_graph() {
  "$WAIT_SIM" exec "python3 /opt/swarm_repo/scripts/tests/swarm_wait.py $*"
}
WAIT_SIM="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/sim"

# sim_wait_swarm [ready_timeout_s] [manifest-in-container] : launch finished AND the graph is actually usable (not just "READY" echoed).
sim_wait_swarm() {
  sim_wait_log 'READY swarm vehicles=' "${1:-300}" || return 1
  sim_wait_graph "--swarm ${2:-/opt/swarm_repo/config/vehicles.yaml} --timeout 240"
}

# sim_shm_leftovers : Fast DDS shared-memory files present in the sim container (expected: none with UDP-only transport).
sim_shm_leftovers() { docker exec "$(_sim_cname)" bash -c 'ls /dev/shm | grep -i -E "fastrtps|fastdds|^sem\.fast" || true'; }

# sim_battery_report <outdir> [suffix] : copy the detector's records out and print a one-line count (never hides a stall).
sim_battery_report() {
  local d="$1" s="${2:-}" c f
  c="$(_sim_cname)"; f="$d/battery_stall_events$s.jsonl"
  docker cp "$c:/work/logs/battery_detector.log" "$d/battery_detector$s.log" 2>/dev/null
  if ! docker cp "$c:/work/logs/battery_stall_events.jsonl" "$f" 2>/dev/null; then echo "BATTERY_REPORT detector record MISSING"; return 1; fi
  echo "BATTERY_REPORT stalls=$(grep -c '"stall_detected"' "$f") recovered=$(grep -c '"event": "recovered"' "$f")" \
       "vehicle_restarts=$(grep -c '"event": "vehicle_restart"' "$f") recovery_failed=$(grep -c '"recovery_failed"' "$f") events=$(wc -l <"$f")"
  [ ! -s "$f" ] || sed 's/^/BATTERY_EVENT /' "$f"
}
