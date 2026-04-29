#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$REPO_ROOT/ros2_ws"

source /opt/ros/jazzy/setup.bash
cd "$WS_ROOT"

if [[ ! -f install/setup.bash ]]; then
  echo "Missing ros2_ws/install/setup.bash. Build first with: colcon build --symlink-install" >&2
  exit 2
fi

source install/setup.bash

exec ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test \
  detector_mode:=oracle \
  use_sim_time:=true \
  rviz:="${RVIZ:-true}"
