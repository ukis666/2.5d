#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
WORKSPACE_DIR="${REPO_DIR}/ros2_ws"
WORKSPACE_SETUP="${WORKSPACE_DIR}/install/setup.bash"

if [[ ! -f "${ROS_SETUP}" ]]; then
  echo "Missing ROS setup file: ${ROS_SETUP}" >&2
  exit 1
fi

# shellcheck source=/dev/null
source "${ROS_SETUP}"

if [[ ! -f "${WORKSPACE_SETUP}" ]]; then
  echo "Missing workspace setup file: ${WORKSPACE_SETUP}" >&2
  echo "Build the workspace first:" >&2
  echo "  source /opt/ros/jazzy/setup.bash" >&2
  echo "  cd ${WORKSPACE_DIR}" >&2
  echo "  colcon build --symlink-install" >&2
  exit 1
fi

# shellcheck source=/dev/null
source "${WORKSPACE_SETUP}"

mkdir -p "${WORKSPACE_DIR}/bags"

cat <<EOF
Starting height_test full simulation with the explicit oracle detector.

Start recording in a second terminal with:
  source /opt/ros/jazzy/setup.bash
  cd ${WORKSPACE_DIR}
  source install/setup.bash
  ros2 launch monolidar_25d_bringup bag_record.launch.py output:=bags/height_test_oracle_01

Stop recording with Ctrl-C before stopping this simulation.
EOF

cd "${WORKSPACE_DIR}"
exec ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test \
  detector_mode:=oracle \
  use_sim_time:=true \
  rviz:=false \
  "$@"
