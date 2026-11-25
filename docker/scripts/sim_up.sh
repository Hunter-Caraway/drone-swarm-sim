#!/usr/bin/env bash
# In-container bringup (WP-01). Env: DRONES, WORLD, HUD_BRIDGE, HEADLESS_RENDER. No swarm logic.
set -euo pipefail
DRONES="${DRONES:-1}"; WORLD="${WORLD:-empty}"; HUD_BRIDGE="${HUD_BRIDGE:-rosbridge}"
LOGD=/work/logs; mkdir -p "$LOGD"
set +u; source /opt/ros/${ROS_DISTRO}/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; set -u
WORLD_FILE="/opt/worlds/${WORLD}.sdf"; [ -f "$WORLD_FILE" ] || WORLD_FILE="/work/${WORLD}"
[ -f "$WORLD_FILE" ] || { echo "world '$WORLD' not found" >&2; exit 2; }
WORLD_NAME=$(grep -o '<world name="[^"]*"' "$WORLD_FILE" | head -1 | sed 's/.*name="//;s/"//')

# Sim time (ADR-1 input): Gazebo server owns the clock (/world/<w>/clock -> gz /clock); PX4 gz bridge runs lockstep against it;
# ROS nodes use use_sim_time:=true fed by ros_gz_bridge /clock.
GZ_SIM_SERVER_CONFIG_PATH="$PX4_DIR/src/modules/simulation/gz_bridge/server.config" gz sim -s -r --headless-rendering "$WORLD_FILE" >"$LOGD/gz.log" 2>&1 &
sleep 5
ros2 run ros_gz_bridge parameter_bridge '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' >"$LOGD/clock_bridge.log" 2>&1 &
MicroXRCEAgent udp4 -p 8888 >"$LOGD/xrce_agent.log" 2>&1 &
sleep 1

for ((i=0;i<DRONES;i++)); do
  N=$((i+1)); RW="/work/px4_rootfs/instance_$i"; mkdir -p "$RW"
  # REQ-ID-2: explicit namespace uav_N for every instance incl. instance 0.
  ( cd "$RW" && PX4_UXRCE_DDS_NS="uav_$N" PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$WORLD_NAME" PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
      PX4_GZ_MODEL_POSE="0,$((i*3)),0.2,0,0,0" \
      PX4_PARAM_SIM_BAT_MIN_PCT=100 PX4_PARAM_SIM_BAT_DRAIN=86400 \
      "$PX4_DIR/build/px4_sitl_default/bin/px4" -i "$i" -d "$PX4_DIR/build/px4_sitl_default/etc" >"$LOGD/px4_$i.log" 2>&1 ) &
  sleep 8
done

python3 /opt/swarm_scripts/gcs_heartbeat.py "$DRONES" >"$LOGD/gcs_heartbeat.log" 2>&1 &
# WP-23: logged battery_simulator stall detector; writes $LOGD/battery_detector.log + battery_stall_events.jsonl and to container stdout.
python3 -u /opt/swarm_scripts/battery_stall_detector.py --instances "$(seq -s, 0 $((DRONES-1)))" --log-dir "$LOGD" &

# HUD transport undecided (ADR-4): both installed, one started.
case "$HUD_BRIDGE" in
  rosbridge) ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090 >"$LOGD/hud_bridge.log" 2>&1 & ;;
  foxglove)  ros2 run foxglove_bridge foxglove_bridge --ros-args -p port:=9090 -p address:=0.0.0.0 >"$LOGD/hud_bridge.log" 2>&1 & ;;
  *) echo "bad --hud-bridge" >&2; exit 2;;
esac
python3 -m http.server 8080 --directory /opt/hud >"$LOGD/http.log" 2>&1 &
echo "READY drones=$DRONES world=$WORLD_NAME hud=$HUD_BRIDGE"
wait
