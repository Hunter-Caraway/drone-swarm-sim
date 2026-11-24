#!/usr/bin/env bash
# Shared dispatcher: scripts/test_wp.sh <WP-ID> -> scripts/tests/<wp-id>.sh ; writes handoffs/<WP-ID>/logs/*.log + results.json.
# The per-WP script prints lines:  RESULT <id> <PASS|FAIL|SKIPPED|INFO> <logfile-relative-to-repo> [note...]
set -uo pipefail
WP="${1:?usage: test_wp.sh <WP-ID>}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCRIPT="$ROOT/scripts/tests/$(echo "$WP" | tr 'A-Z' 'a-z').sh"
OUT="$ROOT/handoffs/$WP"; mkdir -p "$OUT/logs"
[ -x "$SCRIPT" ] || { echo "no test script $SCRIPT" >&2; exit 2; }
export WP_LOGDIR="$OUT/logs" WP_ROOT="$ROOT"
"$SCRIPT" 2>&1 | tee "$OUT/logs/runner.log"
python3 - "$OUT" <<'PY'
import json, re, sys
out = sys.argv[1]; res = []
for line in open(out + "/logs/runner.log"):
    m = re.match(r"RESULT (\S+) (PASS|FAIL|SKIPPED|INFO) (\S+)\s*(.*)", line)
    if m: res.append({"id": m[1], "result": m[2], "log": m[3], "note": m[4]})
json.dump({"ac": res}, open(out + "/results.json", "w"), indent=2)
print(json.dumps({"ac": res}, indent=2))
sys.exit(1 if any(r["result"] == "FAIL" for r in res) or not res else 0)
PY
