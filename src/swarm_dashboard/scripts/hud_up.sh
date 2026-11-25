#!/usr/bin/env bash
# Host helper: build the HUD and start it (rosbridge + static server) inside a running `scripts/sim up --swarm` container.
# Usage: src/swarm_dashboard/scripts/hud_up.sh     (env SIM_CONTAINER as for scripts/sim). Prints "HUD_URL=...". Sim only.
set -euo pipefail
D="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; ROOT="$(cd "$D/../.." && pwd)"
C="${SIM_CONTAINER:-drone-swarm-sim}"
[ -n "$(docker ps -q --filter "name=^$C\$")" ] || { echo "container $C is not running: scripts/sim up --swarm" >&2; exit 2; }
hostport() { docker port "$C" "$1/tcp" | head -1 | sed 's/.*://'; }
HTTP_P="$(hostport 8080)"; WS_P="$(hostport 9090)"
# Address the web port is published on (scripts/sim: 127.0.0.1 unless SIM_BIND_ADDR was set).
ADDR="$(docker port "$C" 8080/tcp | head -1 | sed 's/:[0-9]*$//')"; [ "$ADDR" = 0.0.0.0 ] && ADDR=127.0.0.1
# node_modules under src/ would trip scripts/check_vocabulary.sh and be copied into the sim workspace: remove it after the build.
( cd "$D" && trap 'rm -rf node_modules' EXIT && npm ci --no-audit --no-fund >/dev/null && node build.mjs )
"$ROOT/scripts/sim" exec "ros2 pkg prefix swarm_bringup >/dev/null" || { echo "swarm workspace not built yet (wait for READY)" >&2; exit 2; }
docker exec "$C" pkill -INT -f 'hud\.launch\.py' 2>/dev/null && sleep 3 || true
docker exec -d "$C" bash -c "source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; source /work/ws/install/setup.bash
exec ros2 launch /opt/swarm_repo/src/swarm_bringup/launch/hud.launch.py ws_public_port:=$WS_P >/work/logs/hud.log 2>&1"
for _ in $(seq 60); do
  if curl -fsS "http://$ADDR:$HTTP_P/config.json" >/dev/null 2>&1 && docker exec "$C" grep -q 'Rosbridge WebSocket server started' /work/logs/hud.log; then
    echo "rosbridge ws port (host): $WS_P"; H="$ADDR"; [ "$H" = 127.0.0.1 ] && H=localhost
    echo "HUD_URL=http://$H:$HTTP_P/"; exit 0; fi
  sleep 1
done
echo "HUD did not come up; see /work/logs/hud.log in $C" >&2; docker exec "$C" tail -20 /work/logs/hud.log >&2 || true; exit 1
