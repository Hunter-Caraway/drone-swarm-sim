#!/usr/bin/env bash
# WP-01 tests (r1). AC1 is verified from the build log produced by `scripts/sim build --no-cache` (run it first).
set -uo pipefail
ROOT="${WP_ROOT:?}"; L="${WP_LOGDIR:?}"; REL="handoffs/WP-01/logs"
SIM="$ROOT/scripts/sim"
# Host :9090 may be taken (e.g. Prometheus); override via SIM_WS_PORT. Default test port 9091 if 9090 busy.
# Host ports are auto-selected by `scripts/sim up` (it prints http=/ws=); parsed after each `up`.
ports() { HTP=$(sed -n 's/.* http=\([0-9]*\) ws=.*/\1/p' "$1"); WSP=$(sed -n 's/.* ws=\([0-9]*\).*/\1/p' "$1"); }
r() { echo "RESULT $1 $2 $REL/$3 ${4:-}"; }
cleanup() { "$SIM" down >/dev/null 2>&1; docker rm -f wp01-gpu-probe >/dev/null 2>&1; }
trap cleanup EXIT

# AC1 clean build (from log written by `scripts/sim build --no-cache`)
if [ -f "$L/ac1_build.log" ] && tail -1 "$L/ac1_build.log" | grep -q 'EXIT 0'; then r AC1 PASS ac1_build.log; else r AC1 FAIL ac1_build.log "missing or failed; run scripts/sim build --no-cache > $REL/ac1_build.log; echo EXIT \$? >> ..."; fi
docker image inspect drone-swarm-sim:dev >/dev/null 2>&1 || { r AC2 FAIL ac2_hover.log no-image; exit 0; }

# AC2/AC3/AC4/gate b: one vehicle
"$SIM" up --drones 1 --world empty --input >"$L/up1.log" 2>&1; ports "$L/up1.log"
for t in $(seq 1 90); do "$SIM" exec "ros2 topic list" 2>/dev/null | grep -q '^/uav_1/fmu/out/' && break; sleep 2; done
"$SIM" exec "ros2 topic list" >"$L/ac3_topics.log" 2>&1
if grep -q '^/uav_1/fmu/out/' "$L/ac3_topics.log" && ! grep -q '^/fmu/' "$L/ac3_topics.log"; then r AC3 PASS ac3_topics.log; else r AC3 FAIL ac3_topics.log; fi
"$SIM" exec "python3 /opt/swarm_scripts/hover_check.py /uav_1 1 150" >"$L/ac2_hover.log" 2>&1
grep -q HOVER_OK "$L/ac2_hover.log" && r AC2 PASS ac2_hover.log || r AC2 FAIL ac2_hover.log
"$SIM" exec "cd /work/px4_rootfs/instance_0 && /opt/PX4-Autopilot/build/px4_sitl_default/bin/px4-param show -a 2>&1 | grep -E '^[x+* ] +(NAV_DLL_ACT|COM_DL_LOSS_T|COM_LOSS_T|COM_OF_LOSS_T|COM_OBL_RC_ACT|COM_RC_LOSS_T|COM_POSCTL_NAVL|GF_ACTION|GF_MAX_HOR_DIST|GF_MAX_VER_DIST|COM_LOW_BAT_ACT|NAV_RCL_ACT|COM_FAIL_ACT_T|MIS_TAKEOFF_ALT|SYS_FAILURE_EN|MAV_SYS_ID|UXRCE_DDS_KEY|UXRCE_DDS_CFG|COM_ARM_WO_GPS|COM_HLDL_LOSS_T)'" >"$L/px4_failsafe_defaults.log" 2>&1
{ curl -sS -m 5 -i http://localhost:$HTP/ ; } >"$L/ac4_http.log" 2>&1
grep -q '200 OK' "$L/ac4_http.log" && r AC4 PASS ac4_http.log || r AC4 FAIL ac4_http.log
{ echo "--- :$HTP"; curl -sS -m 5 -o /dev/null -w '%{http_code}\n' http://localhost:$HTP/
  echo "--- :$WSP websocket upgrade"; curl -sS -m 5 -i -N -H 'Connection: Upgrade' -H 'Upgrade: websocket' -H 'Sec-WebSocket-Version: 13' -H 'Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==' http://localhost:$WSP/ 2>&1 | head -5; } >"$L/gate_b_network.log" 2>&1
grep -q '^200' "$L/gate_b_network.log" && grep -qi '101' "$L/gate_b_network.log" && r AC5b PASS gate_b_network.log || r AC5b FAIL gate_b_network.log
"$SIM" exec "ls /dev/input; ls /dev/input/js* 2>&1" >"$L/gate_c_pre.log" 2>&1
# gate c
ls /dev/input/js* >/dev/null 2>&1 && HOSTJS=1 || HOSTJS=0
if [ $HOSTJS = 0 ]; then echo "no /dev/input/js* on host" >"$L/gate_c_controller.log"; r AC5c SKIPPED gate_c_controller.log "SKIPPED - no controller attached"
else { echo "host:"; ls -l /dev/input/js*; echo "container:"; "$SIM" exec "ls -l /dev/input/js*; timeout 3 jstest --event /dev/input/js0 | head -5"; } >"$L/gate_c_controller.log" 2>&1
  if sed -n "/^container:/,\$p" "$L/gate_c_controller.log" | grep -q "^c.* /dev/input/js0"; then r AC5c PASS gate_c_controller.log; else r AC5c FAIL gate_c_controller.log; fi; fi
"$SIM" down >/dev/null 2>&1

# gate a: headless camera render in container via /dev/dri
GRP=(); for d in /dev/dri/*; do [ -c "$d" ] && GRP+=(--group-add "$(stat -c %g "$d")"); done
docker run -d --name wp01-gpu-probe --device /dev/dri "${GRP[@]}" -v "$ROOT/docker/worlds:/probe:ro" drone-swarm-sim:dev \
  gz sim -s -r --headless-rendering /probe/gpu_probe.sdf >"$L/gate_a_start.log" 2>&1
sleep 15
docker exec wp01-gpu-probe bash -lc 'timeout 20 gz topic -e -n 1 -t /probe_camera | head -c 300; echo; gz topic -l | grep probe' >"$L/gate_a_gpu.log" 2>&1
docker logs wp01-gpu-probe >>"$L/gate_a_gpu.log" 2>&1
grep -q 'width: 320' "$L/gate_a_gpu.log" && r AC5a PASS gate_a_gpu.log || r AC5a FAIL gate_a_gpu.log
docker rm -f wp01-gpu-probe >/dev/null 2>&1

# informative: 2-instance spike
"$SIM" up --drones 2 --world empty >"$L/up2.log" 2>&1
for t in $(seq 1 60); do "$SIM" exec "ros2 topic list" 2>/dev/null | grep -q '^/uav_2/fmu/out/vtol_vehicle_status' && break; sleep 3; done
"$SIM" exec "ros2 topic list" >"$L/spike2_topics.log" 2>&1
n1=$(grep -c '^/uav_1/fmu/out/' "$L/spike2_topics.log"); n2=$(grep -c '^/uav_2/fmu/out/' "$L/spike2_topics.log")
echo "uav_1 out topics=$n1 uav_2 out topics=$n2" >>"$L/spike2_topics.log"
[ "$n1" -gt 0 ] && [ "$n2" -gt 0 ] && r SPIKE2 INFO spike2_topics.log "PASS-like: both namespaces present" || r SPIKE2 INFO spike2_topics.log "FAIL-like: see log"
