#!/usr/bin/env bash
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_ROOT="$REPO_ROOT/ros2_ws"
BAG_OUTPUT="${1:-bags/height_test_oracle_$(date -u +%Y%m%dT%H%M%SZ)}"
DETECTOR_MODE="${DETECTOR_MODE:-oracle}"
RVIZ="${RVIZ:-false}"
STORAGE="${STORAGE:-mcap}"
STARTUP_WAIT_S="${STARTUP_WAIT_S:-8}"

source /opt/ros/jazzy/setup.bash
cd "$WS_ROOT"

if [[ ! -f install/setup.bash ]]; then
  echo "Missing ros2_ws/install/setup.bash. Build first with: colcon build --symlink-install" >&2
  exit 2
fi

source install/setup.bash

pids=()

cleanup() {
  local pid
  for pid in "${pids[@]:-}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  for pid in "${pids[@]:-}"; do
    wait "$pid" 2>/dev/null || true
  done
}

trap cleanup EXIT INT TERM

echo "Starting height_test simulation with detector_mode: $DETECTOR_MODE"
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test \
  detector_mode:="$DETECTOR_MODE" \
  use_sim_time:=true \
  rviz:="$RVIZ" &
pids+=("$!")

echo "Waiting ${STARTUP_WAIT_S}s before recording."
sleep "$STARTUP_WAIT_S"

echo "Recording bag to: $BAG_OUTPUT"
ros2 launch monolidar_25d_bringup bag_record.launch.py \
  output:="$BAG_OUTPUT" \
  storage:="$STORAGE" &
pids+=("$!")

wait -n "${pids[@]}"
