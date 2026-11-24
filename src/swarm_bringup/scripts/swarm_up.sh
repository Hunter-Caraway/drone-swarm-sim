#!/usr/bin/env bash
# In-container entry for `scripts/sim up --swarm`. Repo is mounted read-only at /opt/swarm_repo; build products live in /work/ws.
set -eo pipefail
REPO=/opt/swarm_repo; WS=/work/ws; LOGD=/work/logs; mkdir -p "$LOGD" "$WS"
set +u; source /opt/ros/${ROS_DISTRO}/setup.bash; source /opt/px4_msgs_ws/install/setup.bash; set -u
rm -rf "$WS/src" "$LOGD/ready.log"; cp -r "$REPO/src" "$WS/src"
(cd "$WS" && colcon build --packages-up-to swarm_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release >"$LOGD/colcon_build.log" 2>&1) \
  || { tail -30 "$LOGD/colcon_build.log"; exit 1; }
set +u; source "$WS/install/setup.bash"; set -u
python3 -m swarm_bringup.manifest "${MANIFEST:-$REPO/config/vehicles.yaml}"
exec ros2 launch swarm_bringup swarm_sim.launch.py manifest:="${MANIFEST:-$REPO/config/vehicles.yaml}" repo_root:="$REPO" log_dir:="$LOGD"
