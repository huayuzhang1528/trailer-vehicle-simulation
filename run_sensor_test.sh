#!/usr/bin/env bash
set -e
PACKAGE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP=""
for distro in "${ROS_DISTRO:-}" humble jazzy; do
  if [ -n "$distro" ] && [ -f "/opt/ros/$distro/setup.bash" ]; then ROS_SETUP="/opt/ros/$distro/setup.bash"; break; fi
done
[ -n "$ROS_SETUP" ] || { echo "No ROS 2 Humble or Jazzy install found under /opt/ros" >&2; exit 1; }
# The VS Code snap's terminal injects snap library paths that crash RViz and the gz GUI; restore the originals.
while IFS='=' read -r name _; do
  base="${name%_VSCODE_SNAP_ORIG}"; orig="${!name}"
  if [ -n "$orig" ]; then export "$base=$orig"; else unset "$base"; fi
  unset "$name"
done < <(env | grep -o '^[A-Za-z_]*_VSCODE_SNAP_ORIG=')
source "$ROS_SETUP"
export ROS_DOMAIN_ID=67
export GAZEBO_MASTER_URI=http://127.0.0.1:11347
export GZ_PARTITION=vehicle_sensor_test
TEST_WS="${PACKAGE_DIR}/.sensor_test_ws/${ROS_DISTRO}"
mkdir -p "$TEST_WS"
colcon --log-base "$TEST_WS/log" build --base-paths "$PACKAGE_DIR" --build-base "$TEST_WS/build" --install-base "$TEST_WS/install" --packages-select trailer_vehicle_sim
source "$TEST_WS/install/setup.bash"
export ROS_LOG_DIR="$TEST_WS/ros_logs"
exec ros2 launch trailer_vehicle_sim sensors.launch.py "$@"
