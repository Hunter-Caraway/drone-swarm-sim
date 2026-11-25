#!/usr/bin/env bash
# P0 PROTOTYPE demo (sim only): 3-vehicle swarm + autonomous patrol + live HUD, on the WP-23 harness. Not real-world validation.
#
#   scripts/demo/p0_demo.sh                record (default, non-interactive): patrol -> scripted keyboard takeover in headless
#                                          Chromium -> autonomy; writes the recording, trace and plot into handoffs/P0-demo/
#   scripts/demo/p0_demo.sh interactive    start everything and leave it running; open the printed URL and fly (see RUN-ME.md)
#   scripts/demo/p0_demo.sh down           stop the demo container
#
# Env: SIM_CONTAINER, DEMO_OUT (record output dir), SIM_BIND_ADDR / SIM_HTTP_PORT / SIM_WS_PORT (scripts/sim), CHROMIUM_BIN.
# Needs: docker image drone-swarm-sim:dev (scripts/sim build), node >= 22, npm + network (HUD build), curl; record also
# needs Chromium. ffmpeg is used if present; without it the recording is a screenshot sequence.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
MODE="${1:-record}"
export SIM_CONTAINER="${SIM_CONTAINER:-drone-swarm-sim-p0demo}"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"; C="$SIM_CONTAINER"; D="$ROOT/src/swarm_dashboard"
OUT="${DEMO_OUT:-$ROOT/handoffs/P0-demo}"
. "$ROOT/scripts/tests/lib_wait.sh"
step() { echo "== $(date +%H:%M:%S) $*"; }
die() { echo "DEMO_FAIL $*" >&2; exit 1; }
# sources for a detached in-container process
ENVS="source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; source /work/ws/install/setup.bash"

case "$MODE" in
  down) "$SIM" down; exit 0 ;;
  record|interactive) ;;
  *) sed -n '2,13p' "$0"; exit 2 ;;
esac
for c in docker node npm curl; do command -v "$c" >/dev/null || die "$c not installed"; done
docker image inspect "$IMG" >/dev/null 2>&1 || die "no image $IMG; run: scripts/sim build"

if [ "$MODE" = record ]; then
  CHROMIUM="${CHROMIUM_BIN:-$(command -v chromium || command -v chromium-browser || command -v google-chrome || true)}"
  [ -n "$CHROMIUM" ] || die "chromium not installed"
  mkdir -p "$OUT/logs"; LOG="$OUT/logs"
  rm -rf "$OUT/stills" "$OUT/frames" "$OUT"/p0_demo.{mp4,gif} "$OUT"/p0_{trace.csv,trace.png,events.json,summary.json}
  export SIM_WORK; SIM_WORK="$(mktemp -d "${TMPDIR:-/tmp}/p0demo-sim.XXXXXX")"
  FRAMES="$(mktemp -d "${TMPDIR:-/tmp}/p0demo-frames.XXXXXX")"
else
  LOG="$(mktemp -d "${TMPDIR:-/tmp}/p0demo-logs.XXXXXX")"
fi
cleanup() {
  rm -rf "$D/node_modules" "$D/dist"       # under src/: would trip scripts/check_vocabulary.sh (the bridge serves a copy)
  [ "$MODE" = record ] || return 0
  docker run --rm -v "$SIM_WORK:/w" "$IMG" bash -c 'rm -rf /w/* /w/.[!.]*' >/dev/null 2>&1
  "$SIM" down >/dev/null 2>&1; rmdir "$SIM_WORK" 2>/dev/null; rm -rf "$FRAMES"
}
trap cleanup EXIT
keep_logs() {
  [ "$MODE" = record ] || return 0
  for f in hud.log p0_demo_launch.log p0_trace.log px4_0.log px4_1.log px4_2.log; do docker cp "$C:/work/logs/$f" "$LOG/$f" >/dev/null 2>&1; done
  docker logs "$C" >"$LOG/sim_container.log" 2>&1
}
fail() { keep_logs; die "$* (logs: $LOG)"; }

step "starting the 3-vehicle swarm (container $C)"
"$SIM" up --swarm $([ "$MODE" = interactive ] && ls /dev/input/js* >/dev/null 2>&1 && echo --input) >"$LOG/up.log" 2>&1 || fail "sim up failed: $(cat "$LOG/up.log")"
cat "$LOG/up.log"
docker port "$C" >"$LOG/docker_port.log" 2>&1
sim_wait_swarm 300 >"$LOG/wait_swarm.log" 2>&1 || fail "swarm did not become usable"
step "building the autonomy / operator packages"
"$SIM" exec "cd /work/ws && colcon build --packages-select swarm_safety swarm_operator swarm_agent" >"$LOG/build.log" 2>&1 || fail "package build failed"
step "starting the HUD (rosbridge + web server)"
bash "$D/scripts/hud_up.sh" >"$LOG/hud_up.log" 2>&1 || fail "HUD did not come up"
URL="$(sed -n 's/^HUD_URL=//p' "$LOG/hud_up.log")"
# evidence of where the two published ports listen, taken while web server and rosbridge are up
{ echo "\$ docker ps"; docker ps --filter "name=^$C\$" --format '{{.Names}}  {{.Ports}}'
  echo "\$ docker port $C"; docker port "$C"
  echo "\$ ss -ltnp (published ports)"; for p in $(docker port "$C" | sed 's/.*://' | sort -u); do ss -ltnp | awk -v p=":$p\$" '$4 ~ p'; done
  H="$(docker port "$C" 8080/tcp | head -1 | sed 's/.*://')"
  for ip in $(ip -4 -o addr show scope global | awk '$2 !~ /^(docker|br-|veth)/ {sub(/\/.*/, "", $4); print $4}'); do
    if curl -s -m 3 -o /dev/null "http://$ip:$H/config.json"; then echo "non-loopback (LAN address):$H REACHABLE"; else echo "non-loopback (LAN address):$H refused"; fi
  done
  curl -s -m 3 -o /dev/null -w "http://localhost:$H/config.json -> %{http_code}\n" "http://localhost:$H/config.json"
} >"$LOG/ports.log" 2>&1
if [ "$MODE" = record ]; then
  docker exec -d "$C" bash -c "$ENVS; exec python3 -B -u /opt/swarm_repo/scripts/demo/p0_trace.py /work/logs >/work/logs/p0_trace.log 2>&1"
  sim_wait_file /work/logs/p0_trace.log 'TRACE_READY' 60 || fail "trace recorder did not start"
fi
step "starting the autonomous patrol (p0_demo.launch)"
docker exec -d "$C" bash -c "$ENVS; exec ros2 launch swarm_agent p0_demo.launch.py >/work/logs/p0_demo_launch.log 2>&1"
sim_wait_graph --timeout 90 --node /operator_gateway --subscribers /operator/request:1 \
  --node /uav_1/safety_gate --node /uav_2/safety_gate --node /uav_3/safety_gate >"$LOG/wait_patrol.log" 2>&1 || fail "patrol stack did not appear"

if [ "$MODE" = interactive ]; then
  cat <<U

  HUD:  $URL      (sim only, prototype)
  Takeoffs are staggered; wait until all three cards say MISSION (about 1-3 minutes).
  Then click the page, press M, hold W/S/A/D (arrows), Q/E, R/F. H = HOLD, G = release, M = back to autonomy.
  Stop: scripts/demo/p0_demo.sh down
  Details: handoffs/P0-demo/RUN-ME.md
U
  exit 0
fi

step "recording the HUD: patrol, scripted takeover, autonomy"
timeout 1200 node "$ROOT/scripts/demo/p0_record.mjs" "$URL" "$FRAMES" "$OUT" "$CHROMIUM" 2>&1 | tee "$LOG/record.log"; RRC=${PIPESTATUS[0]}
step "stopping the trace recorder"
docker exec "$C" pkill -INT -f 'p0_trace\.py' >/dev/null 2>&1
sim_wait_file /work/logs/p0_trace.log 'TRACE_DONE' 60 >/dev/null || echo "WARN trace recorder did not confirm shutdown"
docker cp "$C:/work/logs/p0_trace.csv" "$OUT/p0_trace.csv" >/dev/null 2>&1
docker cp "$C:/work/logs/p0_events.json" "$OUT/p0_events.json" >/dev/null 2>&1
keep_logs
sim_battery_report "$LOG" >"$LOG/battery_report.log" 2>&1; cat "$LOG/battery_report.log"
echo "fastdds shm files: $(sim_shm_leftovers)" >"$LOG/dds_shm.log"
[ -s "$OUT/p0_trace.csv" ] && [ -s "$OUT/p0_events.json" ] || die "no trace from the recorder"

step "assembling the recording"
if command -v ffmpeg >/dev/null 2>&1; then
  { ffmpeg -version | head -1
    ffmpeg -y -loglevel error -f concat -safe 0 -i "$FRAMES/frames.txt" -vf "fps=15,scale=1200:-2:flags=lanczos,format=yuv420p" \
      -c:v libx264 -crf 28 -preset slow -movflags +faststart "$OUT/p0_demo.mp4" && echo "mp4 ok"
    ffmpeg -y -loglevel error -f concat -safe 0 -i "$FRAMES/frames.txt" \
      -filter_complex "fps=5,scale=900:-2:flags=lanczos,split[a][b];[a]palettegen=max_colors=96:stats_mode=diff[p];[b][p]paletteuse=dither=none:diff_mode=rectangle" \
      "$OUT/p0_demo.gif" && echo "gif ok"
  } >"$LOG/ffmpeg.log" 2>&1
  [ -s "$OUT/p0_demo.mp4" ] || [ -s "$OUT/p0_demo.gif" ] || die "ffmpeg produced no recording ($LOG/ffmpeg.log)"
else
  echo "ffmpeg not available: keeping a screenshot sequence" | tee "$LOG/ffmpeg.log"
  mkdir -p "$OUT/frames"; n=0
  for f in "$FRAMES"/f*.png; do [ $((n % 4)) = 0 ] && cp "$f" "$OUT/frames/"; n=$((n+1)); done
fi
step "plot + trace evaluation"
docker run --rm --user "$(id -u):$(id -g)" -e MPLCONFIGDIR=/tmp -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" -v "$OUT:/out" "$IMG" \
  python3 /repo/scripts/demo/p0_plot.py /out /repo/src/swarm_world/config/boundary.yaml >"$LOG/plot.log" 2>&1 || die "plot failed ($LOG/plot.log)"
python3 -I -B "$ROOT/scripts/demo/p0_eval.py" "$OUT" 2>&1 | tee "$LOG/eval.log"; ERC=${PIPESTATUS[0]}
ls -l "$OUT"
[ "$RRC" = 0 ] || die "recording driver reported failures ($LOG/record.log)"
[ "$ERC" = 0 ] || die "trace evaluation failed ($LOG/eval.log)"
echo "DEMO_OK $OUT"
