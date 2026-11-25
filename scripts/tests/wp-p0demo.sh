#!/usr/bin/env bash
# P0 demo tests (AC1-AC4). Non-interactive: `scripts/tests/wp-p0demo.sh`; exits non-zero on any failure.
# Needs docker image drone-swarm-sim:dev, node >= 22, npm + network, Chromium (ffmpeg optional). Writes handoffs/P0-demo/logs/
# and (through scripts/demo/p0_demo.sh) the recording and trace in handoffs/P0-demo/. About 7 minutes. Simulation only.
set -uo pipefail
ROOT="${WP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
OUT="$ROOT/handoffs/P0-demo"; L="$OUT/logs"; REL=handoffs/P0-demo/logs; mkdir -p "$L"
SIM="$ROOT/scripts/sim"; IMG="drone-swarm-sim:dev"; D="$ROOT/src/swarm_dashboard"; BASE=32c4798
export SIM_CONTAINER="${SIM_CONTAINER:-drone-swarm-sim-p0demo}"; C="$SIM_CONTAINER"
. "$ROOT/scripts/tests/lib_wait.sh"
CHROMIUM="${CHROMIUM_BIN:-$(command -v chromium || command -v chromium-browser || command -v google-chrome || true)}"
FAILS=0
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; [ "$2" != FAIL ] || FAILS=$((FAILS+1)); }
cleanup() { "$SIM" down >/dev/null 2>&1; rm -rf "$D/node_modules" "$D/dist"; [ -z "${PWORK:-}" ] || { docker run --rm -v "$PWORK:/w" "$IMG" bash -c 'rm -rf /w/* /w/.[!.]*' >/dev/null 2>&1; rmdir "$PWORK" 2>/dev/null; }; }
trap cleanup EXIT
find "$L" -maxdepth 1 -type f ! -name 'run*_*' -delete 2>/dev/null; true
docker image inspect "$IMG" >/dev/null 2>&1 || { r SETUP FAIL none "no image $IMG; run scripts/sim build"; exit 1; }
[ -n "$CHROMIUM" ] || { r SETUP FAIL none "chromium not installed"; exit 1; }

# --- AC1: keyboard controls (unit + wiring through the real guarded transport), publish guard + lint, frame rate -------------------
cd "$D" || exit 2
{ npm ci --no-audit --no-fund && npx tsc --noEmit && echo "typecheck ok" && node build.mjs --tests && echo "build ok"; } >"$L/ac1_build.log" 2>&1 \
  || { r AC1 FAIL ac1_build.log "build failed"; exit 1; }
for t in unit_controls unit_live unit; do
  node tests/run.mjs "$t" >"$L/ac1_$t.log" 2>&1 && ! grep -q '^FAIL' "$L/ac1_$t.log" \
    && r "AC1_$t" PASS "ac1_$t.log" "$(grep -c '^ok:' "$L/ac1_$t.log") checks" || r "AC1_$t" FAIL "ac1_$t.log"
done
node tests/lint_publish.mjs >"$L/ac1_lint_publish.log" 2>&1 && r AC1_GUARD_LINT PASS ac1_lint_publish.log "only gateway.ts / rosbridge.ts can send" || r AC1_GUARD_LINT FAIL ac1_lint_publish.log
{ T="$(mktemp -d)"; mkdir -p "$T/swarm_bringup/launch" "$T/d"; cp -r src tests public scripts "$T/d/"; cp "$ROOT/src/swarm_bringup/launch/hud.launch.py" "$T/swarm_bringup/launch/"
  caught=0
  for inj in 'ws.send("/uav_1/cmd")' 'client.publish(t, {})' 'new WebSocket(u)'; do
    cp src/controls.ts "$T/d/src/controls.ts"; echo "export const x = (ws: any, client: any, t: string, u: string) => { $inj; };" >>"$T/d/src/controls.ts"
    if node "$T/d/tests/lint_publish.mjs" >"$T/out" 2>&1; then echo "NOT caught: $inj"; else echo "caught: $inj"; caught=$((caught+1)); fi
  done
  rm -rf "$T"; [ $caught = 3 ]; } >"$L/ac1_lint_negative.log" 2>&1 && r AC1_LINT_NEGATIVE PASS ac1_lint_negative.log || r AC1_LINT_NEGATIVE FAIL ac1_lint_negative.log
timeout 150 node tests/perf.mjs 4 30 "$CHROMIUM" >"$L/ac1_mock_perf.log" 2>&1 && r AC1_MOCK_PERF PASS ac1_mock_perf.log "HUD still >= 30 fps (offline mode)" || r AC1_MOCK_PERF FAIL ac1_mock_perf.log
cd "$ROOT" || exit 2

# --- repo rules -----------------------------------------------------------------------------------------------------------------
{ RO="src/swarm_interfaces src/swarm_safety src/swarm_px4_adapter src/swarm_operator src/swarm_agent src/swarm_bringup src/swarm_world config docker docs"
  if [ -z "$(git status --porcelain -- $RO)" ] && git diff --quiet $BASE -- $RO; then echo "out-of-scope paths: unchanged since $BASE"; else echo "out-of-scope paths: CHANGED"; fi
  if grep -rniE "target|engag|eliminat|neutraliz" -I src/swarm_dashboard scripts/demo handoffs/P0-demo/RUN-ME.md --exclude=lint_publish.mjs --exclude=package-lock.json --exclude-dir=node_modules --exclude-dir=dist --exclude-dir=__pycache__; then echo "vocab: HITS"; else echo "vocab: clean"; fi
  if grep -rnE "/sim/|/eval/|gazebo_msgs|ground_truth|gz\.msgs|\.sdf|swarm_world/worlds|gps_zones|thermal_sources|landmarks\.yaml" src/swarm_dashboard/src scripts/demo; then echo "truth-lint: HITS"; else echo "truth-lint: clean"; fi
  if grep -rnE "px4_msgs/msg|fmu/|create_publisher" scripts/demo src/swarm_dashboard/src; then echo "output-lint: HITS"; else echo "output-lint: clean (demo + HUD create no ROS publisher, no PX4 topic)"; fi
} >"$L/lint_repo.log" 2>&1
rm -rf "$D/node_modules" "$D/dist"
bash scripts/check_vocabulary.sh >"$L/lint_vocab_tree.log" 2>&1; V=$?
[ "$(grep -cE '^(out-of-scope paths: unchanged.*|vocab: clean|truth-lint: clean|output-lint: clean.*)$' "$L/lint_repo.log")" = 4 ] && r LINT PASS lint_repo.log || r LINT FAIL lint_repo.log
[ $V = 0 ] && r REPO_VOCAB PASS lint_vocab_tree.log || r REPO_VOCAB INFO lint_vocab_tree.log "hits outside this package's files (see log); own files checked by LINT"

# --- AC2: published ports, default and override (127.0.0.2 = loopback alias, proves the env without exposing anything) ----------
"$SIM" down >/dev/null 2>&1
PWORK="$(mktemp -d "${TMPDIR:-/tmp}/p0ports.XXXXXX")"
ports_of() { docker port "$C" | awk '{print $3}' | sed 's/:[0-9]*$//' | sort -u | tr '\n' ' '; }
ac2_ok=1
for case_ in "swarm:default:127.0.0.1" "single:default:127.0.0.1" "swarm:127.0.0.2:127.0.0.2"; do
  IFS=: read -r path env want <<<"$case_"
  flag=(); [ "$path" = swarm ] && flag=(--swarm)
  echo "### path=$path SIM_BIND_ADDR=$env"
  if [ "$env" = default ]; then env -u SIM_BIND_ADDR SIM_WORK="$PWORK" "$SIM" up "${flag[@]}"; else SIM_BIND_ADDR="$env" SIM_WORK="$PWORK" "$SIM" up "${flag[@]}"; fi
  docker ps --filter "name=^$C\$" --format 'docker ps: {{.Names}}  {{.Ports}}'; docker port "$C"
  for p in $(docker port "$C" | sed 's/.*://' | sort -u); do ss -ltnp | awk -v p=":$p\$" '$4 ~ p {print "ss: " $0}'; done
  got="$(ports_of)"; [ "$got" = "$want " ] && [ "$(docker port "$C" | wc -l)" = 2 ] && echo "bind ok: $got" || { echo "bind BAD: '$got' want '$want'"; ac2_ok=0; }
  "$SIM" down
done >"$L/ac2_bind.log" 2>&1
[ "$(grep -c '^bind ok:' "$L/ac2_bind.log")" = 3 ] && ! grep -q '^bind BAD' "$L/ac2_bind.log" && ! grep -E '^(ss|docker ps):' "$L/ac2_bind.log" | grep -qE '0\.0\.0\.0:[0-9]+->|\[::\]:[0-9]+->' \
  && r AC2 PASS ac2_bind.log "web + rosbridge on 127.0.0.1 by default (swarm and single-vehicle), SIM_BIND_ADDR overrides" || r AC2 FAIL ac2_bind.log

# --- AC3: the demo end to end (swarm, patrol, HUD, scripted keyboard takeover, recording, trace, plot) --------------------------
timeout 900 scripts/demo/p0_demo.sh record >"$L/ac3_demo.log" 2>&1; DRC=$?
[ $DRC = 0 ] && grep -q '^DEMO_OK' "$L/ac3_demo.log" && r AC3_DEMO PASS ac3_demo.log || r AC3_DEMO FAIL ac3_demo.log "rc=$DRC"
grep -q '^RECORD_OK' "$L/record.log" 2>/dev/null && r AC3_HUD PASS record.log "$(grep -c ' OK ' "$L/record.log") live HUD checks" || r AC3_HUD FAIL record.log
grep -qx EVAL_OK "$L/eval.log" 2>/dev/null && r AC3_TRACE PASS eval.log "patrol -> MANUAL LEADER (leader moves, scouts continue, clamp) -> AUTONOMY" || r AC3_TRACE FAIL eval.log
if command -v ffprobe >/dev/null; then
  for f in p0_demo.mp4 p0_demo.gif; do echo "$f $(ffprobe -v error -show_entries format=duration:stream=width,height -of default=nw=1 "$OUT/$f" | tr '\n' ' ') bytes=$(stat -c %s "$OUT/$f")"; done >"$L/ac3_media.log" 2>&1
  [ "$(grep -cE '^p0_demo\.(mp4|gif) .*duration=([1-9][0-9]+)\.' "$L/ac3_media.log")" = 2 ] && [ -s "$OUT/p0_trace.png" ] && [ "$(ls "$OUT/stills" | wc -l)" -ge 4 ] \
    && r AC3_MEDIA PASS ac3_media.log "MP4 + GIF + trace plot + stills" || r AC3_MEDIA FAIL ac3_media.log
else
  [ "$(ls "$OUT/frames" 2>/dev/null | wc -l)" -ge 20 ] && [ -s "$OUT/p0_trace.png" ] && r AC3_MEDIA PASS ffmpeg.log "no ffmpeg: screenshot sequence + plot" || r AC3_MEDIA FAIL ffmpeg.log
fi
grep -qE 'refused$' "$L/ports.log" 2>/dev/null && grep -q -- '-> 200' "$L/ports.log" && ! grep -qE 'REACHABLE|0\.0\.0\.0:[0-9]+->' "$L/ports.log" \
  && r AC2_LIVE PASS ports.log "HUD up: localhost answers, non-loopback address refused" || r AC2_LIVE FAIL ports.log
docker run --rm -e PYTHONDONTWRITEBYTECODE=1 -v "$ROOT:/repo:ro" "$IMG" python3 /repo/scripts/tests/wp_p1_clearance_check.py trace /repo/handoffs/P0-demo/p0_trace.csv \
  >"$L/eval_clearance_trace.log" 2>&1 && grep -qx CLEARANCE_OK "$L/eval_clearance_trace.log" \
  && r EVAL_FLOWN_CLEARANCE PASS eval_clearance_trace.log "evaluation only: airborne samples >= 5.5 m from world collision boxes" || r EVAL_FLOWN_CLEARANCE FAIL eval_clearance_trace.log
grep -qE 'vehicle_restarts=0 recovery_failed=0 ' "$L/battery_report.log" 2>/dev/null && r BATTERY_CLEAN PASS battery_report.log "$(head -1 "$L/battery_report.log")" || r BATTERY_CLEAN FAIL battery_report.log
grep -qx 'fastdds shm files: ' "$L/dds_shm.log" 2>/dev/null && r DDS_SHM PASS dds_shm.log || r DDS_SHM FAIL dds_shm.log

# --- AC4: RUN-ME present, and the interactive command it documents really serves a live HUD -------------------------------------
M="$OUT/RUN-ME.md"; miss=""
for w in 'p0_demo.sh interactive' 'localhost:8080' '/dev/input/js' 'LB + RB' 'Simulation only' 'require_map' '30-40 m' 'Safety events' 'p0_demo.sh down' 'open'; do grep -qiF -- "$w" "$M" 2>/dev/null || miss="$miss [$w]"; done
{ echo "missing: ${miss:-none}"; } >"$L/ac4_runme.log"
[ -z "$miss" ] && r AC4_RUNME PASS ac4_runme.log || r AC4_RUNME FAIL ac4_runme.log "$miss"
{ scripts/demo/p0_demo.sh interactive; echo "rc=$?"; U="$(docker port "$C" 8080/tcp | head -1)"; curl -fsS "http://$U/config.json"; echo
  sim_wait_graph --timeout 60 --node /rosbridge_websocket --node /operator_gateway --msg /uav_1/agent/status; echo "graph rc=$?"; scripts/demo/p0_demo.sh down; } >"$L/ac4_interactive.log" 2>&1
grep -qx 'rc=0' "$L/ac4_interactive.log" && grep -qx 'graph rc=0' "$L/ac4_interactive.log" && grep -q '"vehicles"' "$L/ac4_interactive.log" && [ -z "$(docker ps -aq --filter "name=^$C\$")" ] \
  && r AC4_INTERACTIVE PASS ac4_interactive.log "interactive start serves the HUD with a live graph; down removes it" || r AC4_INTERACTIVE FAIL ac4_interactive.log

echo "P0DEMO failures=$FAILS"
[ $FAILS = 0 ]
