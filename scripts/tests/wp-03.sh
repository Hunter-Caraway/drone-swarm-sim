#!/usr/bin/env bash
# WP-03 test: static checks + headless Gazebo load. Run from repo root inside an image with gz Harmonic.
set -uo pipefail
PKG=src/swarm_world
WORLD=$PKG/worlds/rubble_district.sdf
LOGDIR=${LOG_DIR:-/tmp/wp-03}
mkdir -p "$LOGDIR"
rc=0

echo "== AC2/AC3: static checks"
python3 -I -c "import yaml" 2>/dev/null || { echo "pyyaml missing"; exit 2; }
python3 $PKG/tools/check_world.py $PKG | tee "$LOGDIR/check_world.log" || rc=1

echo "== generator reproducibility"
python3 $PKG/tools/gen_world.py | diff -q - $WORLD >/dev/null && echo "ok: SDF matches generator" || { echo "FAIL: SDF stale vs generator"; rc=1; }

echo "== AC1: headless load"
if ! command -v gz >/dev/null; then echo "FAIL: gz not found (need Gazebo Harmonic image)"; exit 2; fi
gz sdf -k $WORLD 2>&1 | tee "$LOGDIR/gz_sdf_check.log"; [ "${PIPESTATUS[0]}" -eq 0 ] || rc=1
timeout 300 gz sim -v 4 -s -r --iterations 1000 $WORLD > "$LOGDIR/gz_sim.log" 2>&1
sim_rc=$?
echo "gz sim exit code: $sim_rc"
[ $sim_rc -eq 0 ] || rc=1
if grep -q '\[Err\]' "$LOGDIR/gz_sim.log"; then echo "FAIL: [Err] in log"; grep '\[Err\]' "$LOGDIR/gz_sim.log" | head; rc=1; else echo "ok: no [Err] in gz sim log"; fi
echo "RESULT: $([ $rc -eq 0 ] && echo PASS || echo FAIL)"
exit $rc
