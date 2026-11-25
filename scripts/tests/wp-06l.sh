#!/usr/bin/env bash
# WP-06L tests: HUD on live rosbridge data. Non-interactive; run via `scripts/test_wp.sh WP-06L`
# (needs docker image drone-swarm-sim:dev, node >= 22, npm + network, Chromium). Prints RESULT lines.
set -uo pipefail
ROOT="${WP_ROOT:?}"; L="${WP_LOGDIR:?}"; REL="${L#"$ROOT"/}"
export SIM_CONTAINER="${SIM_CONTAINER:-drone-swarm-sim-wp06l}"
export SIM_WORK; SIM_WORK="$(mktemp -d "${TMPDIR:-/tmp}/wp06l-sim.XXXXXX")"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"; C="$SIM_CONTAINER"; BASE=f6cf84f
D="$ROOT/src/swarm_dashboard"
CHROMIUM="${CHROMIUM_BIN:-$(command -v chromium || command -v chromium-browser || command -v google-chrome || true)}"
. "$ROOT/scripts/tests/lib_wait.sh"     # WP-23 shared waits
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; }
cleanup() {
  docker run --rm -v "$SIM_WORK:/w" "$IMG" bash -c 'rm -rf /w/* /w/.[!.]*' >/dev/null 2>&1
  "$SIM" down >/dev/null 2>&1; rmdir "$SIM_WORK" 2>/dev/null
  rm -rf "$D/node_modules" "$D/dist"    # under src/: would trip scripts/check_vocabulary.sh
}
trap cleanup EXIT
find "$L" -maxdepth 1 -type f ! -name runner.log ! -name 'run*_*' -delete 2>/dev/null; true
[ -n "$CHROMIUM" ] || { for a in AC1 AC2 AC3 AC4; do r $a FAIL none "chromium not installed"; done; exit 0; }
cd "$D" || exit 2
{ npm ci --no-audit --no-fund 2>&1; } >"$L/setup.log"; [ -x node_modules/.bin/tsc ] || { r SETUP FAIL setup.log "npm ci failed"; exit 0; }
{ npx tsc --noEmit && echo "typecheck ok" && node build.mjs --tests && echo "build ok"; } >"$L/build_hud.log" 2>&1 || { r BUILD FAIL build_hud.log; exit 0; }

# --- no simulator: skeleton regression, live unit tests (AC2/3/4), static lint (AC4), mock-mode frame rate ---------------------
node tests/run.mjs unit >"$L/unit_skeleton.log" 2>&1 && r UNIT_SKELETON PASS unit_skeleton.log || r UNIT_SKELETON FAIL unit_skeleton.log
node tests/run.mjs unit_live >"$L/unit_live.log" 2>&1 && r AC4_UNIT PASS unit_live.log "$(grep -c '^ok:' "$L/unit_live.log") checks: guard, live model, stale/unknown, mode, events" \
  || r AC4_UNIT FAIL unit_live.log
node tests/lint_publish.mjs >"$L/lint_publish.log" 2>&1 && r AC4_LINT PASS lint_publish.log "static publish-path lint clean" || r AC4_LINT FAIL lint_publish.log
# the lint must still catch an injected publish path (checked on a throwaway copy)
{ T="$(mktemp -d)"; mkdir -p "$T/swarm_bringup/launch" "$T/d"; cp -r src tests public scripts "$T/d/"; cp "$ROOT/src/swarm_bringup/launch/hud.launch.py" "$T/swarm_bringup/launch/"
  caught=0
  for inj in 'ws.send("/uav_1/cmd")' 'client.publish(t, {})' 'new WebSocket(u)'; do
    cp src/live.ts "$T/d/src/live.ts"; echo "export const x = (ws: any, client: any, t: string, u: string) => { $inj; };" >>"$T/d/src/live.ts"
    if node "$T/d/tests/lint_publish.mjs" >"$T/out" 2>&1; then echo "NOT caught: $inj"; else echo "caught: $inj"; caught=$((caught+1)); fi
  done
  cp src/live.ts "$T/d/src/live.ts"; sed -i 's/^    checkOutbound(text);.*$//' "$T/d/src/rosbridge.ts"
  if node "$T/d/tests/lint_publish.mjs" >"$T/out" 2>&1; then echo "NOT caught: guard removed"; else echo "caught: guard removed"; caught=$((caught+1)); fi
  rm -rf "$T"; [ $caught = 4 ]; } >"$L/lint_negative.log" 2>&1 && r AC4_LINT_NEGATIVE PASS lint_negative.log || r AC4_LINT_NEGATIVE FAIL lint_negative.log
timeout 150 node tests/perf.mjs 4 30 "$CHROMIUM" >"$L/mock_perf.log" 2>&1 && r MOCK_PERF PASS mock_perf.log "offline mode: 3 and 12 vehicles >= 30 fps" || r MOCK_PERF FAIL mock_perf.log

# --- repo rules -----------------------------------------------------------------------------------------------------------------
cd "$ROOT"
{ if [ -z "$(git status --porcelain -- src/swarm_interfaces)" ] && git diff --quiet $BASE -- src/swarm_interfaces; then echo "interfaces: unchanged since $BASE"; else echo "interfaces: CHANGED"; fi
  RO="src/swarm_safety src/swarm_px4_adapter src/swarm_operator src/swarm_agent src/swarm_world config docker docs"
  if [ -z "$(git status --porcelain -- $RO)" ] && git diff --quiet $BASE -- $RO; then echo "read-only paths: unchanged since $BASE"; else echo "read-only paths: CHANGED"; fi
  if grep -rniE "target|engag|eliminat|neutraliz" src/swarm_dashboard/src src/swarm_dashboard/public src/swarm_dashboard/tests src/swarm_dashboard/scripts src/swarm_dashboard/README.md src/swarm_bringup/launch/hud.launch.py --exclude=lint_publish.mjs; then echo "vocab: HITS"; else echo "vocab: clean"; fi
} >"$L/lint_repo.log" 2>&1
[ "$(grep -cE '^(interfaces: unchanged.*|read-only paths: unchanged.*|vocab: clean)$' "$L/lint_repo.log")" = 3 ] && r LINT PASS lint_repo.log || r LINT FAIL lint_repo.log

# --- SITL: 3 vehicles + WP-P1 patrol (p0_demo) + HUD; tests/live.mjs drives headless Chromium ------------------------------------
docker image inspect "$IMG" >/dev/null 2>&1 || { for a in AC1 AC2 AC3 AC4; do r $a FAIL none "no image $IMG; run scripts/sim build"; done; exit 0; }
"$SIM" down >/dev/null 2>&1
fail_all() { docker logs "$C" >"$L/sim_container.log" 2>&1; for a in AC1 AC2 AC3 AC4; do r $a FAIL "$1" "$2"; done; exit 0; }
"$SIM" up --swarm >"$L/up.log" 2>&1 || fail_all up.log "sim up failed"
sim_wait_swarm 300 >"$L/wait_swarm.log" 2>&1 || fail_all wait_swarm.log "swarm did not become usable"
"$SIM" exec "cd /work/ws && colcon build --packages-select swarm_safety swarm_operator swarm_agent" >"$L/build.log" 2>&1 || fail_all build.log "package build failed"
bash "$D/scripts/hud_up.sh" >"$L/hud_up.log" 2>&1 || fail_all hud_up.log "HUD did not come up"
URL="$(sed -n 's/^HUD_URL=//p' "$L/hud_up.log")"; WS_P="$(sed -n 's/^rosbridge ws port (host): //p' "$L/hud_up.log")"
docker exec -d "$C" bash -c "source /opt/ros/jazzy/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; source /work/ws/install/setup.bash; exec ros2 launch swarm_agent p0_demo.launch.py >/work/logs/p0_demo_launch.log 2>&1"
echo "url=$URL ws=ws://localhost:$WS_P container ws=9090" >"$L/ports.log"
timeout 1200 node "$D/tests/live.mjs" "$URL" "ws://localhost:$WS_P" "$L" "$CHROMIUM" "$SIM" >"$L/live.log" 2>&1; LRC=$?
for f in hud.log p0_demo_launch.log px4_0.log; do docker cp "$C:/work/logs/$f" "$L/$f" 2>/dev/null; done
docker logs "$C" >"$L/sim_container.log" 2>&1
note() { case "$1" in
  AC1) echo "live 3-vehicle patrol rendered over rosbridge (host ws $WS_P); ac1_live_t0/t1.png";;
  AC2) echo "killed uav_3 status feed: STALE then UNKNOWN; bridge loss: all UNKNOWN; ac2_*.png";;
  AC3) echo "AUTONOMY -> MANUAL LEADER -> AUTONOMY with REQ-SAF-1 clamp in feed; ac3_*.png";;
  AC4) echo "live guard throws, HUD frames only subscribe + /operator/request, bridge allow-list holds";; esac; }
for a in AC1 AC2 AC3 AC4; do
  if grep -qx "${a}_OK" "$L/live.log"; then r $a PASS live.log "$(note $a)"; else r $a FAIL live.log "driver_rc=$LRC"; fi
done
grep -c 'No match found for topic' "$L/hud.log" >"$L/bridge_refusals.log" 2>/dev/null \
  && r AC4_BRIDGE_REFUSALS PASS bridge_refusals.log "bridge logged refused topics from the bypass client" || r AC4_BRIDGE_REFUSALS FAIL bridge_refusals.log
shm="$(sim_shm_leftovers)"; echo "fastdds shm files: ${shm:-none}" >"$L/dds_shm.log"
[ -z "$shm" ] && r DDS_SHM PASS dds_shm.log || r DDS_SHM FAIL dds_shm.log
sim_battery_report "$L" >"$L/battery_report.log"; BRC=$?
[ $BRC = 0 ] && grep -qE 'vehicle_restarts=0 recovery_failed=0 ' "$L/battery_report.log" \
  && r BATTERY_CLEAN PASS battery_report.log "$(head -1 "$L/battery_report.log")" || r BATTERY_CLEAN FAIL battery_report.log
exit 0
