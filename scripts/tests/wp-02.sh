#!/usr/bin/env bash
# WP-02 test: colcon build + test, Python/C++ checks, vocabulary check.
# Standalone:  docker run --rm -v "$PWD":/ws -w /ws ros:jazzy-ros-base bash scripts/tests/wp-02.sh
set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
if [ -f /opt/ros/jazzy/setup.bash ]; then set +u; source /opt/ros/jazzy/setup.bash; set -u; fi

echo "== AC3 vocabulary check"
bash scripts/check_vocabulary.sh

WS="${WS_DIR:-/tmp/wp02_ws}"
rm -rf "$WS"; mkdir -p "$WS"
echo "== AC1 colcon build"
colcon --log-base "$WS/log" build --base-paths src/swarm_interfaces --build-base "$WS/build" --install-base "$WS/install"
echo "== AC1/AC2/AC4 colcon test (pytest import/enums + C++ compile test)"
colcon --log-base "$WS/log" test --base-paths src/swarm_interfaces --build-base "$WS/build" --install-base "$WS/install" --test-result-base "$WS/results" --event-handlers console_direct+
colcon --log-base "$WS/log" test-result --test-result-base "$WS/results" --verbose

set +u; source "$WS/install/setup.bash"; set -u
echo "== AC2 explicit python import"
python3 - <<'P'
from swarm_interfaces.msg import DroneStatus, SwarmState, OperatorRequest
from swarm_interfaces.srv import ObservationAction
from swarm_interfaces.action import NavigateTo
print("py import ok", NavigateTo.Result.RESULT_INFEASIBLE)
P
echo "== AC2 explicit C++ run"
"$WS/build/swarm_interfaces/test_interfaces_cpp"
echo "WP-02 ALL OK"
