#!/usr/bin/env bash
# WP-06 test (HUD skeleton, mock data). Non-interactive; run via scripts/test_wp.sh WP-06.
# Prints "RESULT <id> <PASS|FAIL> <log> [note]" lines consumed by test_wp.sh -> results.json.
set -uo pipefail
ROOT="${WP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
LOG="${WP_LOGDIR:-$ROOT/handoffs/WP-06/logs}"; mkdir -p "$LOG"
D="$ROOT/src/swarm_dashboard"; REL="${LOG#$ROOT/}"
CHROMIUM="${CHROMIUM_BIN:-$(command -v chromium || command -v chromium-browser || command -v google-chrome || true)}"
MIN_FPS="${WP06_MIN_FPS:-30}"; PERF_SECS="${WP06_PERF_SECS:-4}"
res() { echo "RESULT $1 $2 $REL/$3 $4"; }

# node_modules/dist live under src/ and would trip scripts/check_vocabulary.sh (scans src/), so clean up on exit.
trap 'rm -rf "$D/node_modules" "$D/dist"' EXIT
cd "$D" || { res SETUP FAIL setup.log "no $D"; exit 1; }
{ npm ci 2>&1 || npm install 2>&1; } > "$LOG/setup.log"; [ -x node_modules/.bin/tsc ] || { res SETUP FAIL setup.log "npm install failed (needs network)"; exit 1; }
{ npx tsc --noEmit && echo "typecheck ok" && node build.mjs --tests && echo "build ok"; } > "$LOG/build.log" 2>&1 \
  || { res BUILD FAIL build.log "typecheck/build failed"; exit 1; }

# AC1: render mock 3/12-vehicle states >= 30 fps in headless Chromium (real-time rAF).
if [ -z "$CHROMIUM" ]; then echo "no chromium found" > "$LOG/ac1-perf.log"; res AC1 FAIL ac1-perf.log "chromium not installed"
elif timeout 150 node tests/perf.mjs "$PERF_SECS" "$MIN_FPS" "$CHROMIUM" > "$LOG/ac1-perf.log" 2>&1; then res AC1 PASS ac1-perf.log "3 and 12 vehicles >= ${MIN_FPS} fps"
else res AC1 FAIL ac1-perf.log "fps below ${MIN_FPS} or perf run failed"; fi

# AC2: stale/unknown badges computed from Meta ages and rendered into cards.
node tests/run.mjs > "$LOG/ac2-badges.log" 2>&1 && res AC2 PASS ac2-badges.log "stale/unknown badges from Meta ages" || res AC2 FAIL ac2-badges.log "badge assertions failed"

# AC3: static lint: no publish path except the gateway request topic; no drone/PX4 topics; vocabulary clean.
node tests/lint_publish.mjs > "$LOG/ac3-lint.log" 2>&1 && res AC3 PASS ac3-lint.log "only /operator/request publisher" || res AC3 FAIL ac3-lint.log "publish-path lint failed"
